//! Codex native stdio transport (`codex app-server`) modeled on Hagency Desktop
//! (`crates/hagency-client/native/hagency-runtime/src/codex/`).
//!
//! Mandatory invariants:
//! - Never uses `codex exec --json` (which skips permission hooks).
//! - Injects `aisle_studio` MCP server via `-c mcp_servers.aisle_studio.*` with env_vars allowlist.
//! - Preserves exact dual-level sandbox casing: kebab-case in `thread/start`, camelCase in `turn/start`.
//! - Read-only sandbox, no network and default-deny approvals unless the operator has chosen the
//!   opt-in Full access policy: only then is the thread started with `danger-full-access` and
//!   approval policy `never` (`CodexSandbox::DangerFullAccess`). No other code path lifts the sandbox.
//! - Uses `60_000 ms` startup acknowledgement timeout (`ACKNOWLEDGEMENT_MS`).

use crate::security::{
    apply_sanitized_env, BridgeCredentials, ProcessGroupChild, ENV_AGENT_CAPABILITY,
    ENV_CONTROL_SOCK, ENV_FENCE_GEN, ENV_SESSION_ID,
};
use crate::types::{AgentError, AgentPolicy, BridgeEvent, RuntimeKind, TurnOutcome};
use serde_json::{json, Value};
use std::io::{BufRead, BufReader, Write};
use std::path::{Path, PathBuf};
use std::process::Command;
use std::sync::mpsc;
use std::time::Duration;

/// Hagency-verified acknowledgement timeout for startup RPCs carrying a required MCP server.
pub const CODEX_ACKNOWLEDGEMENT_MS: u64 = 60_000;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CodexSandbox {
    ReadOnly,
    WorkspaceWrite,
    /// No sandbox and no approval prompts: Codex may run any command, change any file the
    /// operator's account can change, and use the network. Used for the opt-in Full access policy
    /// or saved Codex YOLO runtime permissions.
    DangerFullAccess,
}

impl CodexSandbox {
    /// The sandbox a turn runs in under the operator's safety policy.
    pub fn for_policy(policy: AgentPolicy) -> Self {
        if policy.unrestricted_runtime() {
            Self::DangerFullAccess
        } else {
            Self::ReadOnly
        }
    }

    /// Kebab-case for `thread/start` (`read-only` / `workspace-write` / `danger-full-access`).
    pub fn thread_start_str(self) -> &'static str {
        match self {
            Self::ReadOnly => "read-only",
            Self::WorkspaceWrite => "workspace-write",
            Self::DangerFullAccess => "danger-full-access",
        }
    }

    /// Camel-case tagged policy for `turn/start` (`readOnly` / `workspaceWrite` / `dangerFullAccess`).
    pub fn turn_start_policy(self) -> Value {
        match self {
            Self::ReadOnly => json!({ "type": "readOnly", "networkAccess": false }),
            Self::WorkspaceWrite => json!({ "type": "workspaceWrite", "networkAccess": false }),
            Self::DangerFullAccess => json!({ "type": "dangerFullAccess" }),
        }
    }

    /// Codex's own approval policy: it asks before acting (`on-request`, and the host declines)
    /// in every sandbox except the unrestricted one, where it does not ask (`never`).
    pub fn approval_policy(self) -> &'static str {
        match self {
            Self::DangerFullAccess => "never",
            Self::ReadOnly | Self::WorkspaceWrite => "on-request",
        }
    }

    /// Whether the host answers `accept` to an approval request Codex still sends.
    pub fn accepts_runtime_approvals(self) -> bool {
        self == Self::DangerFullAccess
    }
}

#[derive(Clone, Debug)]
pub struct CodexLaunchConfig {
    pub binary: PathBuf,
    pub cwd: PathBuf,
    pub mcp_bridge_binary: PathBuf,
    pub mcp_bridge_args: Vec<String>,
    pub model: Option<String>,
    pub sandbox: CodexSandbox,
    pub ack_timeout_ms: u64,
}

impl CodexLaunchConfig {
    /// Pure-native Hagency-style Codex launch (`codex app-server --listen stdio://`) without MCP.
    pub fn native(
        binary: PathBuf,
        cwd: PathBuf,
        model: Option<String>,
        sandbox: CodexSandbox,
    ) -> Self {
        Self {
            binary,
            cwd,
            mcp_bridge_binary: PathBuf::new(),
            mcp_bridge_args: Vec::new(),
            model,
            sandbox,
            ack_timeout_ms: CODEX_ACKNOWLEDGEMENT_MS,
        }
    }

    /// Builds `codex app-server` CLI args. Uses pure-native `app-server --listen stdio://`
    /// when `mcp_bridge_binary` is empty (Hagency native bridge model), or injects optional
    /// `aisle_studio` MCP config when an explicit bridge binary path is supplied.
    pub fn build_args(&self) -> Vec<String> {
        let mut args = Vec::new();
        if self.sandbox == CodexSandbox::DangerFullAccess {
            args.push("--dangerously-bypass-approvals-and-sandbox".into());
        }
        args.push("app-server".to_owned());
        if self.mcp_bridge_binary.as_os_str().is_empty() {
            args.push("--listen".into());
            args.push("stdio://".into());
            args.push("-c".into());
            args.push("cli_auth_credentials_store=\"auto\"".into());
        } else {
            let bridge_cmd = toml_string(&self.mcp_bridge_binary.to_string_lossy());
            let bridge_args = toml_string_array(&self.mcp_bridge_args);
            let env_vars = toml_string_array(&[
                ENV_CONTROL_SOCK.to_owned(),
                ENV_AGENT_CAPABILITY.to_owned(),
                ENV_SESSION_ID.to_owned(),
                ENV_FENCE_GEN.to_owned(),
            ]);
            args.push("-c".into());
            args.push(format!("mcp_servers.aisle_studio.command={bridge_cmd}"));
            args.push("-c".into());
            args.push(format!("mcp_servers.aisle_studio.args={bridge_args}"));
            args.push("-c".into());
            args.push(format!("mcp_servers.aisle_studio.env_vars={env_vars}"));
            args.push("-c".into());
            args.push("mcp_servers.aisle_studio.required=true".into());
            args.push("-c".into());
            args.push("mcp_servers.aisle_studio.startup_timeout_sec=10".into());
        }
        if let Some(model) = &self.model {
            args.push("-c".into());
            args.push(format!("model={}", toml_string(model)));
        }
        args
    }
}

/// Active `codex app-server` JSON-RPC 2.0 session over stdin/stdout.
pub struct CodexAppServerSession {
    child: ProcessGroupChild,
    stdin: std::process::ChildStdin,
    rx: mpsc::Receiver<Result<String, String>>,
    next_id: u64,
    ack_timeout: Duration,
}

impl CodexAppServerSession {
    pub fn spawn(
        cfg: &CodexLaunchConfig,
        creds: Option<&BridgeCredentials>,
    ) -> Result<Self, AgentError> {
        let mut cmd = Command::new(&cfg.binary);
        cmd.args(cfg.build_args());
        cmd.current_dir(&cfg.cwd);
        apply_sanitized_env(&mut cmd, creds);

        let mut child = ProcessGroupChild::spawn(cmd)
            .map_err(|e| AgentError::ProcessFailed(format!("spawn codex app-server: {e}")))?;
        if let Some(mut errors) = child.inner_mut().stderr.take() {
            std::thread::spawn(move || {
                let _ = std::io::copy(&mut errors, &mut std::io::sink());
            });
        }
        let stdin = child
            .inner_mut()
            .stdin
            .take()
            .ok_or_else(|| AgentError::ProcessFailed("codex stdin unavailable".into()))?;
        let stdout = child
            .inner_mut()
            .stdout
            .take()
            .ok_or_else(|| AgentError::ProcessFailed("codex stdout unavailable".into()))?;

        let (tx, rx) = mpsc::channel();
        std::thread::Builder::new()
            .name("aisle-codex-stdout".into())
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
            child,
            stdin,
            rx,
            next_id: 0,
            ack_timeout: Duration::from_millis(cfg.ack_timeout_ms),
        })
    }

    pub fn initialize(&mut self) -> Result<Value, AgentError> {
        let result = self.rpc_call(
            "initialize",
            json!({
                "clientInfo": {
                    "name": "aisle-studio",
                    "title": "AISLE Studio",
                    "version": env!("CARGO_PKG_VERSION")
                },
                "capabilities": { "experimentalApi": true }
            }),
        )?;
        self.send_json(&json!({
            "jsonrpc": "2.0",
            "method": "initialized",
            "params": {}
        }))?;
        Ok(result)
    }

    /// Hagency-style native qualification read (`account/read` without reading credential secrets).
    pub fn account_read(&mut self) -> Result<Value, AgentError> {
        self.rpc_call("account/read", json!({ "refreshToken": false }))
    }

    /// Hagency-style live model discovery (`model/list`) directly from the native Codex session.
    pub fn model_list(&mut self) -> Result<Value, AgentError> {
        self.rpc_call("model/list", json!({}))
    }

    /// Initiates Codex provider login (`account/login/start`), returning the auth URL if provided.
    pub fn account_login_start(&mut self) -> Result<Option<String>, AgentError> {
        let res = self.rpc_call("account/login/start", json!({ "type": "chatgpt" }))?;
        Ok(res
            .get("authUrl")
            .or_else(|| res.get("url"))
            .and_then(Value::as_str)
            .map(str::to_owned))
    }

    pub fn is_running(&mut self) -> bool {
        matches!(self.child.inner_mut().try_wait(), Ok(None))
    }

    pub fn resume_thread(&mut self, id: &str, cwd: &Path, sandbox: CodexSandbox) -> Result<(), AgentError> {
        let result = self.rpc_call("thread/resume", json!({
            "threadId": id,
            "cwd": cwd.to_string_lossy(),
            "sandbox": sandbox.thread_start_str(),
            "approvalPolicy": sandbox.approval_policy()
        }))?;
        if result["thread"]["id"].as_str().or_else(|| result["threadId"].as_str()) != Some(id) {
            return Err(AgentError::Protocol("Codex resumed a different conversation".into()));
        }
        Ok(())
    }

    pub fn thread_start(&mut self, cwd: &Path, sandbox: CodexSandbox) -> Result<String, AgentError> {
        let res = self.rpc_call(
            "thread/start",
            json!({
                "cwd": cwd.to_string_lossy(),
                "sandbox": sandbox.thread_start_str(),
                "approvalPolicy": sandbox.approval_policy()
            }),
        )?;
        res.get("thread")
            .and_then(|t| t.get("id"))
            .or_else(|| res.get("threadId"))
            .and_then(Value::as_str)
            .map(str::to_owned)
            .ok_or_else(|| AgentError::Protocol(format!("thread/start missing thread id: {res}")))
    }

    pub fn turn_start(
        &mut self,
        thread_id: &str,
        prompt: &str,
        sandbox: CodexSandbox,
    ) -> Result<Value, AgentError> {
        self.turn_start_with_options(thread_id, prompt, sandbox, None, None)
    }

    pub fn turn_start_with_options(
        &mut self,
        thread_id: &str,
        prompt: &str,
        sandbox: CodexSandbox,
        model: Option<&str>,
        effort: Option<&str>,
    ) -> Result<Value, AgentError> {
        let mut params = json!({
            "threadId": thread_id,
            "input": [{ "type": "text", "text": prompt }],
            "sandboxPolicy": sandbox.turn_start_policy()
        });
        if let Some(m) = model.filter(|s| !s.trim().is_empty()) {
            params["model"] = Value::String(m.to_owned());
        }
        if let Some(e) = effort.filter(|s| !s.trim().is_empty()) {
            params["effort"] = Value::String(e.to_owned());
        }
        self.rpc_call("turn/start", params)
    }

    /// Reads JSON-RPC lines with deadline enforcement until a normalized `BridgeEvent` is produced
    /// or stdout closes (`Ok(None)`). Skips unmapped informational notifications (e.g. `thread/started`,
    /// `turn/started`, rate-limit updates). Server approval requests default-deny when `approve_cb` returns false.
    pub fn next_event<F>(
        &mut self,
        timeout: Duration,
        mut approve_cb: F,
    ) -> Result<Option<BridgeEvent>, AgentError>
    where
        F: FnMut(&str, &Value) -> bool,
    {
        let deadline = std::time::Instant::now() + timeout;
        loop {
            let rem = deadline.saturating_duration_since(std::time::Instant::now());
            if rem.is_zero() {
                return Err(AgentError::Timeout(timeout.as_millis() as u64));
            }
            let raw = match self.rx.recv_timeout(rem) {
                Ok(Ok(line)) => line,
                Ok(Err(e)) => return Err(AgentError::Protocol(format!("stdout read error: {e}"))),
                Err(mpsc::RecvTimeoutError::Timeout) => {
                    return Err(AgentError::Timeout(timeout.as_millis() as u64))
                }
                Err(mpsc::RecvTimeoutError::Disconnected) => return Ok(None),
            };
            if raw.trim().is_empty() {
                continue;
            }
            let frame: Value = serde_json::from_str(&raw)
                .map_err(|e| AgentError::Protocol(format!("malformed Codex JSONL: {e}")))?;

            // Server-initiated approval request (has both `id` and `method`).
            if let (Some(req_id), Some(method)) =
                (frame.get("id"), frame.get("method").and_then(Value::as_str))
            {
                if is_codex_approval_method(method) {
                    let params = frame.get("params").cloned().unwrap_or_else(|| json!({}));
                    let allow = approve_cb(method, &params);
                    let decision = if allow { "accept" } else { "decline" };
                    self.send_json(&json!({
                        "jsonrpc": "2.0",
                        "id": req_id,
                        "result": { "decision": decision }
                    }))?;
                    return Ok(Some(BridgeEvent::ApprovalRequested {
                        id: req_id.to_string(),
                        tool: method.to_owned(),
                        title: format!("Codex approval ({decision})"),
                        args_summary: params.to_string(),
                    }));
                }
            }

            if let Some(ev) = parse_codex_notification(&frame) {
                return Ok(Some(ev));
            }
        }
    }

    /// Hard-cancels the entire Codex process group cleanly.
    pub fn interrupt_and_kill(&mut self) {
        self.child.kill_group();
    }

    fn rpc_call(&mut self, method: &str, params: Value) -> Result<Value, AgentError> {
        self.next_id += 1;
        let id = self.next_id;
        self.send_json(&json!({
            "jsonrpc": "2.0",
            "id": id,
            "method": method,
            "params": params
        }))?;
        let deadline = std::time::Instant::now() + self.ack_timeout;
        loop {
            let rem = deadline.saturating_duration_since(std::time::Instant::now());
            if rem.is_zero() {
                return Err(AgentError::Timeout(self.ack_timeout.as_millis() as u64));
            }
            let raw = match self.rx.recv_timeout(rem) {
                Ok(Ok(line)) => line,
                Ok(Err(e)) => return Err(AgentError::Protocol(format!("codex read error: {e}"))),
                Err(mpsc::RecvTimeoutError::Timeout) => {
                    return Err(AgentError::Timeout(self.ack_timeout.as_millis() as u64))
                }
                Err(mpsc::RecvTimeoutError::Disconnected) => {
                    return Err(AgentError::ProcessFailed(format!(
                        "codex exited before answering `{method}`"
                    )))
                }
            };
            if raw.trim().is_empty() {
                continue;
            }
            let frame: Value = serde_json::from_str(&raw)
                .map_err(|e| AgentError::Protocol(format!("malformed Codex JSONL: {e}")))?;
            if frame.get("id").and_then(Value::as_u64) == Some(id) {
                if let Some(err) = frame.get("error") {
                    return Err(AgentError::Protocol(format!("codex RPC `{method}` error: {err}")));
                }
                return Ok(frame.get("result").cloned().unwrap_or(Value::Null));
            }
        }
    }

    fn send_json(&mut self, value: &Value) -> Result<(), AgentError> {
        let encoded = serde_json::to_string(value).map_err(|e| AgentError::Protocol(e.to_string()))?;
        writeln!(self.stdin, "{encoded}")
            .and_then(|_| self.stdin.flush())
            .map_err(|e| AgentError::ProcessFailed(format!("codex stdin write failed: {e}")))
    }
}

pub fn is_codex_approval_method(method: &str) -> bool {
    matches!(
        method,
        "mcpServer/elicitation/request"
            | "item/commandExecution/requestApproval"
            | "item/fileChange/requestApproval"
            | "item/permissions/requestApproval"
    )
}

/// What a runtime-side item did, in the operator's terms: the command line Codex runs or the
/// files it changes. `None` for Studio tool calls, which the feed already names.
fn runtime_item_detail(kind: &str, item: &Value) -> Option<String> {
    let text = match kind {
        "commandExecution" => match item.get("command")? {
            Value::String(s) => s.clone(),
            Value::Array(parts) => parts
                .iter()
                .filter_map(Value::as_str)
                .collect::<Vec<_>>()
                .join(" "),
            _ => return None,
        },
        "fileChange" => item
            .get("changes")?
            .as_array()?
            .iter()
            .filter_map(|c| c.get("path").and_then(Value::as_str))
            .collect::<Vec<_>>()
            .join(", "),
        _ => return None,
    };
    let text = text.trim();
    if text.is_empty() {
        return None;
    }
    let mut short: String = text.chars().take(160).collect();
    if short.len() < text.len() {
        short.push('…');
    }
    Some(short)
}

pub fn parse_codex_notification(frame: &Value) -> Option<BridgeEvent> {
    let method = frame.get("method").and_then(Value::as_str)?;
    let params = frame.get("params").unwrap_or(&Value::Null);
    match method {
        "item/started" => {
            let item = params.get("item").unwrap_or(params);
            let kind = item.get("type").and_then(Value::as_str).unwrap_or("");
            if kind == "mcpToolCall" || kind == "commandExecution" || kind == "fileChange" {
                let call_id = item.get("id").and_then(Value::as_str).unwrap_or("call").to_owned();
                let name = item
                    .get("tool")
                    .or_else(|| item.get("name"))
                    .and_then(Value::as_str)
                    .unwrap_or(kind)
                    .to_owned();
                return Some(BridgeEvent::ToolStarted {
                    call_id,
                    name,
                    detail: runtime_item_detail(kind, item).unwrap_or_else(|| "running".into()),
                });
            }
            None
        }
        "item/completed" => {
            let item = params.get("item").unwrap_or(params);
            let kind = item.get("type").and_then(Value::as_str).unwrap_or("");
            match kind {
                "agentMessage" => {
                    let text = item
                        .get("text")
                        .and_then(Value::as_str)
                        .unwrap_or("")
                        .to_owned();
                    let turn_id = params
                        .get("turnId")
                        .and_then(Value::as_str)
                        .unwrap_or("turn")
                        .to_owned();
                    Some(BridgeEvent::AssistantMessage { turn_id, text })
                }
                "mcpToolCall" | "commandExecution" | "fileChange" => {
                    let call_id = item.get("id").and_then(Value::as_str).unwrap_or("call").to_owned();
                    let name = item
                        .get("tool")
                        .or_else(|| item.get("name"))
                        .and_then(Value::as_str)
                        .unwrap_or(kind)
                        .to_owned();
                    // How it ended, in the runtime's own word: completed, failed or declined.
                    let status = item.get("status").and_then(Value::as_str);
                    let ok = !matches!(status, Some("failed" | "declined"));
                    Some(BridgeEvent::ToolCompleted {
                        call_id,
                        name,
                        ok,
                        detail: match status {
                            Some(s) if !ok => s.to_owned(),
                            _ => "ok".into(),
                        },
                    })
                }
                _ => None,
            }
        }
        "item/agentMessage/delta" => {
            let delta = params.get("delta").and_then(Value::as_str)?.to_owned();
            let turn_id = params
                .get("turnId")
                .and_then(Value::as_str)
                .unwrap_or("turn")
                .to_owned();
            Some(BridgeEvent::AssistantDelta { turn_id, text: delta })
        }
        "turn/completed" => {
            let turn_id = params
                .get("turn")
                .and_then(|t| t.get("id"))
                .or_else(|| params.get("turnId"))
                .and_then(Value::as_str)
                .unwrap_or("turn")
                .to_owned();
            let status = params
                .get("turn")
                .and_then(|t| t.get("status"))
                .and_then(Value::as_str)
                .unwrap_or("completed");
            let outcome = match status {
                "completed" => TurnOutcome::Completed,
                "interrupted" => TurnOutcome::Interrupted,
                _ => TurnOutcome::Errored,
            };
            Some(BridgeEvent::TurnCompleted { turn_id, outcome })
        }
        "error" => Some(BridgeEvent::Notice(format!(
            "Codex runtime notice: {}",
            params
                .get("message")
                .and_then(Value::as_str)
                .unwrap_or("unknown error")
        ))),
        _ => {
            let _ = RuntimeKind::Codex;
            None
        }
    }
}

fn toml_string(s: &str) -> String {
    serde_json::to_string(s).unwrap_or_else(|_| "\"\"".into())
}

fn toml_string_array(items: &[String]) -> String {
    let inner: Vec<String> = items.iter().map(|s| toml_string(s)).collect();
    format!("[{}]", inner.join(","))
}

/// Runs Hagency-style native qualification against `codex app-server --listen stdio://`:
/// `initialize` -> `account/read` -> `model/list`, returning `(auth_verified, account_label, auth_detail, live_models)`.
pub fn qualify_codex_native(
    binary: &Path,
    cwd: &Path,
) -> Result<(bool, Option<String>, Option<String>, Vec<(String, String)>), AgentError> {
    let mut cfg = CodexLaunchConfig::native(
        binary.to_path_buf(),
        cwd.to_path_buf(),
        None,
        CodexSandbox::ReadOnly,
    );
    cfg.ack_timeout_ms = 12_000;
    let mut session = CodexAppServerSession::spawn(&cfg, None)?;
    let init_res = session.initialize();
    if let Err(err) = init_res {
        session.interrupt_and_kill();
        return Err(err);
    }

    let acct = session.account_read();
    let models_res = session.model_list();
    session.interrupt_and_kill();

    let (auth_verified, account_label, auth_detail) = match acct {
        Ok(val) => {
            let account_obj = val.get("account").and_then(Value::as_object);
            let requires_auth = val.get("requiresOpenaiAuth").and_then(Value::as_bool);
            if let Some(acc) = account_obj {
                let kind = acc
                    .get("type")
                    .and_then(Value::as_str)
                    .unwrap_or("account");
                let email = acc
                    .get("email")
                    .and_then(Value::as_str)
                    .filter(|s| !s.is_empty());
                let plan = acc
                    .get("planType")
                    .or_else(|| acc.get("plan"))
                    .and_then(Value::as_str)
                    .filter(|s| !s.is_empty());
                let label = match (email, plan) {
                    (Some(e), Some(p)) => format!("{e} ({p})"),
                    (Some(e), None) => e.to_owned(),
                    (None, Some(p)) => format!("ChatGPT · {p}"),
                    (None, None) => format!("Signed in ({kind})"),
                };
                (
                    true,
                    Some(label),
                    Some("Verified via native codex app-server account/read".into()),
                )
            } else if requires_auth == Some(false) {
                (
                    true,
                    Some("Custom provider".into()),
                    Some("Verified via native codex app-server (no OpenAI auth required)".into()),
                )
            } else {
                (
                    false,
                    None,
                    Some("Not signed in — click Sign in on provider's page to authenticate Codex.".into()),
                )
            }
        }
        Err(err) => (
            false,
            None,
            Some(format!("Native account/read did not verify login: {err}")),
        ),
    };

    let mut live_models: Vec<(String, String, bool)> = Vec::new();
    if let Ok(val) = models_res {
        let arr = val
            .get("data")
            .or_else(|| val.get("models"))
            .and_then(Value::as_array)
            .cloned()
            .unwrap_or_default();
        for item in arr {
            let id = item
                .get("id")
                .or_else(|| item.get("model"))
                .and_then(Value::as_str)
                .map(str::trim)
                .filter(|s| !s.is_empty());
            if let Some(id) = id {
                let is_default = item
                    .get("isDefault")
                    .or_else(|| item.get("is_default"))
                    .and_then(Value::as_bool)
                    .unwrap_or(false);
                let display = item
                    .get("displayName")
                    .or_else(|| item.get("name"))
                    .and_then(Value::as_str)
                    .filter(|s| !s.is_empty())
                    .unwrap_or(id);
                let label = if is_default {
                    format!("{display} (Default)")
                } else if display == id {
                    id.to_owned()
                } else {
                    format!("{display} ({id})")
                };
                if !live_models.iter().any(|(m, _, _)| m == id) {
                    live_models.push((id.to_owned(), label, is_default));
                }
            }
        }
    }
    // Put the account's default general-purpose model first (matching Hagency Desktop).
    live_models.sort_by_key(|(_, _, is_default)| !*is_default);
    let live_models: Vec<(String, String)> = live_models
        .into_iter()
        .map(|(id, label, _)| (id, label))
        .collect();

    Ok((auth_verified, account_label, auth_detail, live_models))
}
