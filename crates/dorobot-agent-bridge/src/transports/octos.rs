//! Octos native stdio transports (ADR 0003 D3.1):
//! 1. Primary (Hagency Desktop): `octos serve --stdio` speaking OUP (`octos-ui/v1alpha1`)
//!    via `client_hello` -> `server_hello` with isolated `--config` and `--instance-data-dir`.
//! 2. Fallback (Hagency): `octos acp --profile coding-full` speaking ACP JSON-RPC 2.0
//!    (`--profile coding-full` mandatory so MCP tools are not filtered out).

use crate::security::{
    apply_sanitized_env, write_owner_only_file, BridgeCredentials, ProcessGroupChild,
};
use crate::types::{AgentError, BridgeEvent, QuestionOption, RuntimeKind, TurnOutcome};
use serde_json::{json, Value};
use std::io::{BufRead, BufReader, Read, Write};
use std::path::{Path, PathBuf};
use std::process::Command;
use std::sync::{mpsc, Arc, Mutex};
use std::time::Duration;

pub const OUP_PROTOCOL: &str = "octos-ui/v1alpha1";

pub const OUP_FEATURES: &[&str] = &[
    "projection.envelope.v2",
    "approval.typed.v1",
    "session.workspace_cwd.v1",
    "user_question.v1",
    "runtime.host_scoped_profile.v1",
];

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum OctosMode {
    /// Primary Hagency Desktop OUP transport (`octos serve --stdio`).
    OupStdio,
    /// Fallback ACP transport (`octos acp --profile coding-full`).
    AcpCodingFull,
}

#[derive(Clone, Debug)]
pub struct OctosLaunchConfig {
    pub binary: PathBuf,
    pub mode: OctosMode,
    /// Operator-selected full access for a dedicated local stdio session.
    pub solo_full_access: bool,
    pub cwd: PathBuf,
    pub instance_data_dir: Option<PathBuf>,
    pub provider: Option<String>,
    pub model: Option<String>,
    pub ack_timeout_ms: u64,
}

impl OctosLaunchConfig {
    /// Writes isolated Octos config (`sessions_in_cwd: false`, no unintended project hooks).
    pub fn write_isolated_config(&self, dir: &Path) -> std::io::Result<PathBuf> {
        let path = dir.join("octos-isolated.json");
        let bytes = br#"{"version":1,"hooks":[],"mcp_servers":[],"appui":{"sessions_in_cwd":false}}"#;
        write_owner_only_file(&path, bytes)?;
        Ok(path)
    }

    pub fn build_args(&self, config_path: Option<&Path>) -> Vec<String> {
        match self.mode {
            OctosMode::OupStdio => {
                let mut args = vec![
                    "serve".to_owned(),
                    "--stdio".into(),
                    "--cwd".into(),
                    self.cwd.to_string_lossy().into_owned(),
                ];
                if self.solo_full_access {
                    args.push("--solo".into());
                }
                if let Some(inst) = &self.instance_data_dir {
                    args.push("--instance-data-dir".into());
                    args.push(inst.to_string_lossy().into_owned());
                }
                if let Some(cfg) = config_path {
                    args.push("--config".into());
                    args.push(cfg.to_string_lossy().into_owned());
                }
                args
            }
            OctosMode::AcpCodingFull => {
                // Mandatory `--profile coding-full` so MCP tools stay active.
                let mut args = vec![
                    "acp".to_owned(),
                    "--profile".into(),
                    "coding-full".into(),
                    "--cwd".into(),
                    self.cwd.to_string_lossy().into_owned(),
                ];
                if let Some(p) = &self.provider {
                    args.push("--provider".into());
                    args.push(p.clone());
                }
                if let Some(m) = &self.model {
                    args.push("--model".into());
                    args.push(m.clone());
                }
                if let Some(cfg) = config_path {
                    args.push("--config".into());
                    args.push(cfg.to_string_lossy().into_owned());
                }
                args
            }
        }
    }
}

/// Active Octos stdio session supporting both primary OUP (`octos serve --stdio`)
/// and fallback ACP (`octos acp --profile coding-full`).
pub struct OctosStdioSession {
    mode: OctosMode,
    solo_full_access: bool,
    child: ProcessGroupChild,
    stdin: std::process::ChildStdin,
    rx: mpsc::Receiver<Result<String, String>>,
    stderr_tail: Arc<Mutex<String>>,
    next_id: u64,
    ack_timeout: Duration,
}

impl OctosStdioSession {
    pub fn spawn(
        cfg: &OctosLaunchConfig,
        creds: Option<&BridgeCredentials>,
    ) -> Result<Self, AgentError> {
        let config_path = if let Some(inst) = &cfg.instance_data_dir {
            Some(
                cfg.write_isolated_config(inst)
                    .map_err(|e| AgentError::ProcessFailed(format!("write octos config: {e}")))?,
            )
        } else {
            None
        };
        let mut cmd = Command::new(&cfg.binary);
        cmd.args(cfg.build_args(config_path.as_deref()));
        cmd.current_dir(&cfg.cwd);
        apply_sanitized_env(&mut cmd, creds);

        let mut child = ProcessGroupChild::spawn(cmd)
            .map_err(|e| AgentError::ProcessFailed(format!("spawn octos: {e}")))?;
        let stdin = child
            .inner_mut()
            .stdin
            .take()
            .ok_or_else(|| AgentError::ProcessFailed("octos stdin unavailable".into()))?;
        let stdout = child
            .inner_mut()
            .stdout
            .take()
            .ok_or_else(|| AgentError::ProcessFailed("octos stdout unavailable".into()))?;
        let stderr_tail = Arc::new(Mutex::new(String::new()));
        if let Some(mut stderr) = child.inner_mut().stderr.take() {
            let sink = Arc::clone(&stderr_tail);
            let _ = std::thread::Builder::new()
                .name("aisle-octos-stderr".into())
                .spawn(move || {
                    let mut buf = [0u8; 4096];
                    while let Ok(n) = stderr.read(&mut buf) {
                        if n == 0 {
                            break;
                        }
                        let chunk = String::from_utf8_lossy(&buf[..n]);
                        let mut guard = sink.lock().unwrap_or_else(|e| e.into_inner());
                        guard.push_str(&chunk);
                        if guard.len() > 8192 {
                            let trim = guard.len() - 4096;
                            guard.drain(..trim);
                        }
                    }
                });
        }

        let (tx, rx) = mpsc::channel();
        std::thread::Builder::new()
            .name("aisle-octos-stdout".into())
            .spawn(move || {
                let reader = BufReader::new(stdout);
                for line in reader.lines() {
                    match line {
                        Ok(l) => {
                            if tx.send(Ok(l)).is_err() {
                                break;
                            }
                        }
                        Err(e) => {
                            let _ = tx.send(Err(e.to_string()));
                            break;
                        }
                    }
                }
            })
            .map_err(|e| AgentError::ProcessFailed(e.to_string()))?;

        Ok(Self {
            mode: cfg.mode,
            solo_full_access: cfg.solo_full_access,
            child,
            stdin,
            rx,
            stderr_tail,
            next_id: 0,
            ack_timeout: Duration::from_millis(cfg.ack_timeout_ms),
        })
    }

    pub fn stderr_snapshot(&self) -> String {
        self.stderr_tail
            .lock()
            .unwrap_or_else(|e| e.into_inner())
            .clone()
    }

    /// Performs the verified handshake for the active mode:
    /// - OUP (`octos serve --stdio`): `client_hello` -> verifies `server_hello` + `octos-ui/v1alpha1`.
    /// - ACP (`octos acp --profile coding-full`): standard ACP `initialize`.
    pub fn handshake(&mut self) -> Result<Value, AgentError> {
        match self.mode {
            OctosMode::OupStdio => {
                let answer = self.rpc_call_str_id(
                    "client_hello",
                    json!({
                        "transport": "stdio",
                        "client": "aisle-studio",
                        "supported_features": OUP_FEATURES
                    }),
                )?;
                let protocol = answer
                    .get("capabilities")
                    .and_then(|c| c.get("version"))
                    .and_then(|v| v.get("protocol"))
                    .and_then(Value::as_str);
                if answer.get("type").and_then(Value::as_str) != Some("server_hello")
                    || protocol != Some(OUP_PROTOCOL)
                {
                    return Err(AgentError::Protocol(format!(
                        "unexpected Octos OUP hello response: {answer}"
                    )));
                }
                Ok(answer)
            }
            OctosMode::AcpCodingFull => self.rpc_call_num_id(
                "initialize",
                json!({
                    "protocolVersion": 1,
                    "clientCapabilities": {}
                }),
            ),
        }
    }

    /// Opens an OUP session bound to `profile_id` and `cwd` (Hagency ADR-193 protocol):
    /// `permission/profile/set` -> `session/open`.
    pub fn open_session(&mut self, profile_id: &str, cwd: &Path) -> Result<String, AgentError> {
        let safe_profile = if is_valid_profile_id(profile_id) {
            profile_id
        } else {
            "default"
        };
        let nanos = std::time::SystemTime::now()
            .duration_since(std::time::UNIX_EPOCH)
            .unwrap_or_default()
            .as_nanos();
        let session_id = format!("{safe_profile}:local:aisle-{nanos:x}");
        let cwd_str = cwd.to_string_lossy().into_owned();
        let update = if self.solo_full_access {
            json!({ "mode": "danger_full_access", "network": "allow", "approval_policy": "never" })
        } else {
            json!({ "mode": "read_only", "network": "deny", "approval_policy": "on-request" })
        };
        let permissions = self.rpc_call_str_id(
            "permission/profile/set",
            json!({ "session_id": session_id, "update": update }),
        )?;
        if self.solo_full_access
            && (permissions["current"]["mode"] != "danger_full_access"
                || permissions["current"]["network"] != "allow")
        {
            return Err(AgentError::Protocol(
                "Octos did not grant full access for this session".into(),
            ));
        }
        let open_with_cwd = self.rpc_call_str_id(
            "session/open",
            json!({
                "session_id": session_id,
                "profile_id": safe_profile,
                "cwd": cwd_str
            }),
        );
        if let Err(err) = open_with_cwd {
            if err.to_string().contains("cwd_runtime_unavailable") {
                let _ = self.rpc_call_str_id(
                    "session/open",
                    json!({
                        "session_id": session_id,
                        "profile_id": safe_profile
                    }),
                )?;
            } else {
                return Err(err);
            }
        }
        Ok(session_id)
    }

    /// Dispatches one native turn over OUP (`turn/start` with canonical lowercase UUID) or ACP (`session/prompt`).
    pub fn send_turn(&mut self, session_id: &str, prompt: &str) -> Result<String, AgentError> {
        match self.mode {
            OctosMode::OupStdio => {
                let turn_uuid = fresh_lowercase_uuid();
                let _ = self.rpc_call_str_id(
                    "turn/start",
                    json!({
                        "session_id": session_id,
                        "turn_id": turn_uuid,
                        "input": [{ "kind": "text", "text": prompt }]
                    }),
                )?;
                Ok(turn_uuid)
            }
            OctosMode::AcpCodingFull => {
                self.next_id += 1;
                self.send_json(&json!({
                    "jsonrpc": "2.0",
                    "id": self.next_id,
                    "method": "session/prompt",
                    "params": { "prompt": [{ "type": "text", "text": prompt }] }
                }))?;
                Ok(format!("acp-{}", self.next_id))
            }
        }
    }

    pub fn next_event(&mut self, timeout: Duration) -> Result<Option<BridgeEvent>, AgentError> {
        let deadline = std::time::Instant::now() + timeout;
        loop {
            let rem = deadline.saturating_duration_since(std::time::Instant::now());
            if rem.is_zero() {
                return Err(AgentError::Timeout(timeout.as_millis() as u64));
            }
            let raw = match self.rx.recv_timeout(rem) {
                Ok(Ok(line)) => line,
                Ok(Err(e)) => return Err(AgentError::Protocol(format!("octos stdout error: {e}"))),
                Err(mpsc::RecvTimeoutError::Timeout) => {
                    return Err(AgentError::Timeout(timeout.as_millis() as u64))
                }
                Err(mpsc::RecvTimeoutError::Disconnected) => return Ok(None),
            };
            if raw.trim().is_empty() {
                continue;
            }
            let frame: Value = serde_json::from_str(&raw)
                .map_err(|e| AgentError::Protocol(format!("malformed Octos JSONL: {e}")))?;
            if let Some(ev) = parse_octos_frame(&frame) {
                return Ok(Some(ev));
            }
        }
    }

    pub fn interrupt_and_kill(&mut self) {
        self.child.kill_group();
    }

    fn rpc_call_str_id(&mut self, method: &str, params: Value) -> Result<Value, AgentError> {
        self.next_id += 1;
        let id = format!("aisle-{}", self.next_id);
        self.send_json(&json!({
            "jsonrpc": "2.0",
            "id": id,
            "method": method,
            "params": params
        }))?;
        self.await_response(&Value::String(id), method)
    }

    fn rpc_call_num_id(&mut self, method: &str, params: Value) -> Result<Value, AgentError> {
        self.next_id += 1;
        let id = self.next_id;
        self.send_json(&json!({
            "jsonrpc": "2.0",
            "id": id,
            "method": method,
            "params": params
        }))?;
        self.await_response(&json!(id), method)
    }

    fn await_response(&mut self, wanted_id: &Value, method: &str) -> Result<Value, AgentError> {
        let deadline = std::time::Instant::now() + self.ack_timeout;
        loop {
            let rem = deadline.saturating_duration_since(std::time::Instant::now());
            if rem.is_zero() {
                return Err(AgentError::Timeout(self.ack_timeout.as_millis() as u64));
            }
            let raw = match self.rx.recv_timeout(rem) {
                Ok(Ok(line)) => line,
                Ok(Err(e)) => return Err(AgentError::Protocol(format!("octos read error: {e}"))),
                Err(mpsc::RecvTimeoutError::Timeout) => {
                    return Err(AgentError::Timeout(self.ack_timeout.as_millis() as u64))
                }
                Err(mpsc::RecvTimeoutError::Disconnected) => {
                    std::thread::sleep(Duration::from_millis(50));
                    let err_tail = self.stderr_snapshot();
                    return Err(AgentError::ProcessFailed(format!(
                        "octos exited before answering `{method}`; stderr: {}",
                        err_tail.lines().rev().take(18).collect::<Vec<_>>().into_iter().rev().collect::<Vec<_>>().join(" | ")
                    )))
                }
            };
            if raw.trim().is_empty() {
                continue;
            }
            let frame: Value = serde_json::from_str(&raw)
                .map_err(|e| AgentError::Protocol(format!("malformed Octos JSONL: {e}")))?;
            if frame.get("id") == Some(wanted_id) {
                if let Some(err) = frame.get("error") {
                    return Err(AgentError::Protocol(format!("octos `{method}` error: {err}")));
                }
                return Ok(frame.get("result").cloned().unwrap_or(Value::Null));
            }
        }
    }

    fn send_json(&mut self, value: &Value) -> Result<(), AgentError> {
        let encoded = serde_json::to_string(value).map_err(|e| AgentError::Protocol(e.to_string()))?;
        writeln!(self.stdin, "{encoded}")
            .and_then(|_| self.stdin.flush())
            .map_err(|e| AgentError::ProcessFailed(format!("octos stdin write failed: {e}")))
    }
}

/// Parses both OUP notifications (`projection/envelope`, `approval/requested`, `user_question/requested`)
/// and ACP `session/update` frames into normalized `BridgeEvent`s.
pub fn parse_octos_frame(frame: &Value) -> Option<BridgeEvent> {
    let method = frame.get("method").and_then(Value::as_str)?;
    let params = frame.get("params").unwrap_or(&Value::Null);
    match method {
        "projection/envelope" => {
            let turn_id = params
                .get("turn_id")
                .and_then(Value::as_str)
                .unwrap_or("turn")
                .to_owned();
            // OUP v2 canonical envelope (`payload.type` + `payload.data`)
            if let Some(payload) = params.get("payload") {
                let ptype = payload.get("type").and_then(Value::as_str).unwrap_or("");
                let data = payload.get("data").unwrap_or(&Value::Null);
                match ptype {
                    "assistant_persisted" => {
                        let text = data.get("text").and_then(Value::as_str)?.to_owned();
                        return Some(BridgeEvent::AssistantMessage { turn_id, text });
                    }
                    "assistant_delta" | "text_delta" => {
                        let text = data
                            .get("text")
                            .or_else(|| data.get("delta"))
                            .and_then(Value::as_str)?
                            .to_owned();
                        return Some(BridgeEvent::AssistantDelta { turn_id, text });
                    }
                    "tool_start" => {
                        return Some(BridgeEvent::ToolStarted {
                            call_id: data
                                .get("tool_call_id")
                                .and_then(Value::as_str)
                                .unwrap_or("call")
                                .to_owned(),
                            name: data
                                .get("name")
                                .and_then(Value::as_str)
                                .unwrap_or("tool")
                                .to_owned(),
                            detail: "running".into(),
                        });
                    }
                    "tool_end" => {
                        return Some(BridgeEvent::ToolCompleted {
                            call_id: data
                                .get("tool_call_id")
                                .and_then(Value::as_str)
                                .unwrap_or("call")
                                .to_owned(),
                            name: data
                                .get("name")
                                .and_then(Value::as_str)
                                .unwrap_or("tool")
                                .to_owned(),
                            ok: true,
                            detail: "ok".into(),
                        });
                    }
                    "turn_terminal" => {
                        let outcome = match data.get("outcome").and_then(Value::as_str) {
                            Some("completed") => TurnOutcome::Completed,
                            Some("interrupted") => TurnOutcome::Interrupted,
                            _ => TurnOutcome::Errored,
                        };
                        return Some(BridgeEvent::TurnCompleted { turn_id, outcome });
                    }
                    _ => {}
                }
            }
            // Legacy flat envelope (`params.kind`)
            let kind = params.get("kind").and_then(Value::as_str).unwrap_or("");
            match kind {
                "assistant_delta" => Some(BridgeEvent::AssistantDelta {
                    turn_id,
                    text: params.get("text").and_then(Value::as_str)?.to_owned(),
                }),
                "tool_start" => Some(BridgeEvent::ToolStarted {
                    call_id: params.get("call_id").and_then(Value::as_str).unwrap_or("call").to_owned(),
                    name: params.get("tool").and_then(Value::as_str).unwrap_or("tool").to_owned(),
                    detail: "running".into(),
                }),
                "tool_end" => Some(BridgeEvent::ToolCompleted {
                    call_id: params.get("call_id").and_then(Value::as_str).unwrap_or("call").to_owned(),
                    name: params.get("tool").and_then(Value::as_str).unwrap_or("tool").to_owned(),
                    ok: params.get("ok").and_then(Value::as_bool).unwrap_or(true),
                    detail: params.get("detail").and_then(Value::as_str).unwrap_or("ok").to_owned(),
                }),
                "turn_complete" => Some(BridgeEvent::TurnCompleted {
                    turn_id,
                    outcome: TurnOutcome::Completed,
                }),
                _ => None,
            }
        }
        "approval/requested" => Some(BridgeEvent::ApprovalRequested {
            id: params.get("approval_id").and_then(Value::as_str).unwrap_or("appr").to_owned(),
            tool: params.get("tool").and_then(Value::as_str).unwrap_or("tool").to_owned(),
            title: params.get("title").and_then(Value::as_str).unwrap_or("Approval required").to_owned(),
            args_summary: params.get("summary").and_then(Value::as_str).unwrap_or("").to_owned(),
        }),
        "user_question/requested" => {
            let opts = params
                .get("options")
                .and_then(Value::as_array)
                .map(|arr| {
                    arr.iter()
                        .filter_map(|o| {
                            Some(QuestionOption {
                                id: o.get("id")?.as_str()?.to_owned(),
                                label: o.get("label")?.as_str()?.to_owned(),
                            })
                        })
                        .collect()
                })
                .unwrap_or_default();
            Some(BridgeEvent::QuestionRequested {
                id: params.get("question_id").and_then(Value::as_str).unwrap_or("q").to_owned(),
                turn_id: params.get("turn_id").and_then(Value::as_str).unwrap_or("turn").to_owned(),
                title: params.get("title").and_then(Value::as_str).unwrap_or("Clarification needed").to_owned(),
                options: opts,
            })
        }
        "session/update" => {
            let text = params
                .get("update")
                .and_then(|u| u.get("content"))
                .and_then(|c| c.get("text"))
                .and_then(Value::as_str)?;
            Some(BridgeEvent::AssistantDelta {
                turn_id: "acp".into(),
                text: text.to_owned(),
            })
        }
        _ => {
            let _ = RuntimeKind::Octos;
            None
        }
    }
}

/// Ask the same OUP runtime used for turns which provider each profile selects.
/// The CLI reports credential availability without revealing credential values.
pub(super) fn profiles_with_credentials(
    binary: &Path,
    cwd: &Path,
    profiles: &[String],
) -> Result<Vec<String>, AgentError> {
    if profiles.is_empty() {
        return Ok(Vec::new());
    }
    let auth_summary = |args: &[&str]| {
        let mut cmd = Command::new(binary);
        cmd.args(args).current_dir(cwd);
        apply_sanitized_env(&mut cmd, None);
        cmd.output()
            .ok()
            .filter(|out| out.status.success())
            .map(|out| String::from_utf8_lossy(&out.stdout).into_owned())
            .unwrap_or_default()
    };
    let oauth = auth_summary(&["auth", "status"]);
    let cfg = OctosLaunchConfig {
        binary: binary.to_owned(),
        mode: OctosMode::OupStdio,
        solo_full_access: false,
        cwd: cwd.to_owned(),
        instance_data_dir: None,
        provider: None,
        model: None,
        ack_timeout_ms: 15_000,
    };
    let mut session = OctosStdioSession::spawn(&cfg, None)?;
    session.handshake()?;
    let mut ready = Vec::new();
    for id in profiles {
        let status = match session.rpc_call_str_id("profile/llm/list", json!({ "profile_id": id })) {
            Ok(status) if status["profile_id"].as_str() == Some(id.as_str()) => status,
            Ok(_) | Err(AgentError::Protocol(_)) => continue,
            Err(err) => return Err(err),
        };
        let primary = &status["primary"];
        if primary["model_id"].as_str().unwrap_or_default().is_empty() {
            continue;
        }
        let key_name = primary["api_key_env"].as_str().unwrap_or_default();
        let keys = if key_name.is_empty() {
            String::new()
        } else {
            auth_summary(&["auth", "keys", "--profile", id])
        };
        if has_profile_credential(primary, &keys, &oauth) {
            ready.push(id.clone());
        }
    }
    Ok(ready)
}

fn has_profile_credential(primary: &Value, keys: &str, oauth: &str) -> bool {
    let key = primary["api_key_env"].as_str();
    let has_key = keys
        .lines()
        .filter_map(|line| line.trim().rsplit_once(": "))
        .any(|(name, status)| {
            key.is_some()
                && name.split_whitespace().next() == key
                && matches!(status, "available" | "plaintext")
        });
    has_key
        || oauth
            .lines()
            .filter_map(|line| line.trim().split_once(": "))
            .any(|(name, status)| {
                status.starts_with("active [")
                    && [primary["family_id"].as_str(), primary["route_id"].as_str()]
                        .contains(&Some(name))
            })
}

#[cfg(test)]
mod account_tests {
    use super::*;

    #[test]
    fn profile_credentials_must_match_the_selected_provider() {
        let primary = json!({"api_key_env": "TEST_API_KEY", "family_id": "test-provider"});
        assert!(has_profile_credential(
            &primary,
            "  TEST_API_KEY (work): available",
            ""
        ));
        assert!(has_profile_credential(
            &primary,
            "  TEST_API_KEY: plaintext",
            ""
        ));
        assert!(has_profile_credential(
            &primary,
            "",
            "  test-provider: active [oauth]"
        ));
        assert!(!has_profile_credential(&primary, "backend: keychain (available)\n  OTHER_KEY: available\n  TEST_API_KEY: missing from keychain!", "  other: active [oauth]\n  test-provider: expired [oauth]"));
    }

    #[test]
    fn profile_discovery_handles_manifests_without_directories_and_disabled_profiles() {
        let dir = crate::security::short_runtime_dir("octos-profiles").unwrap();
        std::fs::create_dir(dir.join("disabled")).unwrap();
        std::fs::create_dir(dir.join("legacy")).unwrap();
        std::fs::write(
            dir.join("disabled.json"),
            r#"{"id":"disabled","enabled":false}"#,
        )
        .unwrap();
        assert!(list_profiles(&dir).is_empty());
        std::fs::write(dir.join("new.json"), r#"{"id":"new","enabled":true}"#).unwrap();
        assert_eq!(list_profiles(&dir), vec!["new"]);
        std::fs::remove_dir_all(dir).unwrap();
    }
}

/// Discovers local Octos profile IDs from `$OCTOS_HOME/profiles` or `~/.octos/profiles`
/// without reading any secret credentials (`hagency-runtime/src/octos/profile_binding.rs` pattern).
pub fn discover_local_profiles() -> Vec<String> {
    let base = std::env::var_os("OCTOS_HOME")
        .map(PathBuf::from)
        .or_else(|| std::env::var_os("HOME").map(|h| PathBuf::from(h).join(".octos")));
    let Some(root) = base else {
        return Vec::new();
    };
    list_profiles(&root.join("profiles"))
}

fn list_profiles(profiles_dir: &Path) -> Vec<String> {
    #[derive(serde::Deserialize)]
    struct ProfileHeader {
        id: Option<String>,
        enabled: Option<bool>,
    }
    let mut enabled_ids = Vec::new();
    let mut fallback_ids = Vec::new();
    let mut saw_manifest = false;
    if let Ok(entries) = std::fs::read_dir(profiles_dir) {
        for entry in entries.flatten() {
            let path = entry.path();
            let Some(name) = path.file_stem().and_then(|n| n.to_str()) else { continue };
            if !is_valid_profile_id(name) || name == "skill-output" { continue; }
            if path.is_dir() && path.extension().is_none() {
                fallback_ids.push(name.to_owned());
            } else if path.extension().and_then(|ext| ext.to_str()) == Some("json") && path.is_file() {
                let header = std::fs::File::open(&path).ok()
                    .and_then(|file| serde_json::from_reader::<_, ProfileHeader>(BufReader::new(file)).ok());
                let Some(header) = header else { continue };
                if header.id.as_deref() != Some(name) && !(header.id.is_none() && profiles_dir.join(name).is_dir()) { continue; }
                saw_manifest = true;
                if header.enabled.unwrap_or(true) { enabled_ids.push(name.to_owned()); }
            }
        }
    }
    let mut ids = if saw_manifest {
        enabled_ids
    } else {
        fallback_ids
    };
    ids.sort_by(|a, b| {
        let rank = |s: &str| match s {
            "dev" => 0,
            "default" => 1,
            _ => 2,
        };
        rank(a).cmp(&rank(b)).then_with(|| a.cmp(b))
    });
    ids
}

pub fn is_valid_profile_id(value: &str) -> bool {
    !value.is_empty()
        && value.len() <= 64
        && !value.starts_with('-')
        && value
            .bytes()
            .all(|b| b.is_ascii_alphanumeric() || b == b'-' || b == b'_')
}

fn fresh_lowercase_uuid() -> String {
    let nanos = std::time::SystemTime::now()
        .duration_since(std::time::UNIX_EPOCH)
        .unwrap_or_default()
        .as_nanos();
    let pid = std::process::id() as u128;
    let hi = ((nanos >> 64) ^ (pid << 32)) as u64;
    let lo = (nanos as u64) ^ 0x4a15_1e00_0000_0000;
    format!(
        "{:08x}-{:04x}-4{:03x}-8{:03x}-{:012x}",
        (lo >> 32) as u32,
        ((lo >> 16) & 0xffff) as u16,
        (lo & 0x0fff) as u16,
        ((hi >> 48) & 0x0fff) as u16,
        hi & 0x0000_ffff_ffff_ffff
    )
}
