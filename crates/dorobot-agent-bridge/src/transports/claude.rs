//! Claude Code streaming JSONL transport (`claude -p --output-format stream-json --verbose`)
//! modeled on Hagency (`lib/claude-thread-runtime.js`) and Hagency Desktop (`claude.rs`).
//!
//! Mandatory invariants:
//! - Writes atomic `0600` `.mcp.json` containing NO capability tokens (inherited via spawn env only).
//! - Startup acknowledgement timeout `>= 60,000 ms` (accounting for measured 19–22 s CLI startup).

use crate::security::{
    apply_sanitized_env, write_owner_only_file, BridgeCredentials, ProcessGroupChild,
};
use crate::types::{AgentError, BridgeEvent, RuntimeKind, TurnOutcome};
use serde_json::{json, Value};
use std::io::{BufRead, BufReader, Write};
use std::path::{Path, PathBuf};
use std::process::Command;
use std::sync::mpsc;
use std::time::Duration;

/// Mandatory startup acknowledgement floor (`HAGENCY_RUNNER_ACK_MS = 60_000`).
pub const CLAUDE_MIN_ACK_MS: u64 = 60_000;

#[derive(Clone, Debug)]
pub struct ClaudeLaunchConfig {
    pub binary: PathBuf,
    pub workdir: PathBuf,
    pub mcp_bridge_binary: PathBuf,
    pub mcp_bridge_args: Vec<String>,
    pub model: Option<String>,
    pub resume_session_id: Option<String>,
    pub bypass_permissions: bool,
    pub ack_timeout_ms: u64,
}

impl ClaudeLaunchConfig {
    /// Writes isolated `0600` `.mcp.json` without embedding any secret capability tokens.
    pub fn write_mcp_config(&self) -> std::io::Result<PathBuf> {
        let path = self.workdir.join(".mcp.json");
        let payload = json!({
            "mcpServers": {
                "aisle_studio": {
                    "command": self.mcp_bridge_binary.to_string_lossy(),
                    "args": self.mcp_bridge_args
                }
            }
        });
        let bytes = serde_json::to_vec_pretty(&payload).map_err(std::io::Error::other)?;
        write_owner_only_file(&path, &bytes)?;
        Ok(path)
    }

    /// Writes `.claude/settings.json` guard rules denying silent dangerous bypasses.
    pub fn write_settings_guard(&self) -> std::io::Result<PathBuf> {
        let path = self.workdir.join(".claude").join("settings.json");
        let payload = json!({
            "permissions": {
                "ask": [
                    "mcp__aisle_studio__robot_run_hardware_preflight",
                    "mcp__aisle_studio__evidence_qualification_decision"
                ]
            }
        });
        let bytes = serde_json::to_vec_pretty(&payload).map_err(std::io::Error::other)?;
        write_owner_only_file(&path, &bytes)?;
        Ok(path)
    }

    /// Pure-native Claude Code launch (`claude -p --output-format stream-json --verbose`) without MCP.
    pub fn native(binary: PathBuf, workdir: PathBuf, model: Option<String>) -> Self {
        Self {
            binary,
            workdir,
            mcp_bridge_binary: PathBuf::new(),
            mcp_bridge_args: Vec::new(),
            model,
            resume_session_id: None,
            bypass_permissions: false,
            ack_timeout_ms: CLAUDE_MIN_ACK_MS,
        }
    }

    pub fn build_args(&self, mcp_config_path: Option<&Path>) -> Vec<String> {
        let mut args = vec![
            "-p".to_owned(),
            "--output-format".into(),
            "stream-json".into(),
            "--verbose".into(),
        ];
        if self.bypass_permissions {
            args.push("--dangerously-skip-permissions".into());
        }
        if let Some(mcp_path) = mcp_config_path {
            args.push("--mcp-config".into());
            args.push(mcp_path.to_string_lossy().into_owned());
            args.push("--strict-mcp-config".into());
        }
        if let Some(model) = &self.model {
            args.push("--model".into());
            args.push(model.clone());
        }
        if let Some(resume) = &self.resume_session_id {
            args.push("--resume".into());
            args.push(resume.clone());
        }
        args
    }
}

/// Runs one Claude Code turn over `claude -p --output-format stream-json --verbose`,
/// writing the prompt on stdin and streaming normalized `BridgeEvent`s.
pub struct ClaudeTurnRunner {
    child: ProcessGroupChild,
    rx: mpsc::Receiver<Result<String, String>>,
    ack_timeout: Duration,
}

impl ClaudeTurnRunner {
    pub fn start(
        cfg: &ClaudeLaunchConfig,
        prompt: &str,
        creds: Option<&BridgeCredentials>,
    ) -> Result<Self, AgentError> {
        let mcp_path = if cfg.mcp_bridge_binary.as_os_str().is_empty() {
            None
        } else {
            let p = cfg
                .write_mcp_config()
                .map_err(|e| AgentError::ProcessFailed(format!("write .mcp.json: {e}")))?;
            let _ = cfg.write_settings_guard();
            Some(p)
        };

        let mut cmd = Command::new(&cfg.binary);
        cmd.args(cfg.build_args(mcp_path.as_deref()));
        cmd.current_dir(&cfg.workdir);
        apply_sanitized_env(&mut cmd, creds);

        let mut child = ProcessGroupChild::spawn(cmd)
            .map_err(|e| AgentError::ProcessFailed(format!("spawn claude CLI: {e}")))?;
        if let Some(mut stdin) = child.inner_mut().stdin.take() {
            stdin
                .write_all(prompt.as_bytes())
                .and_then(|_| stdin.write_all(b"\n"))
                .and_then(|_| stdin.flush())
                .map_err(|e| AgentError::ProcessFailed(format!("write claude stdin: {e}")))?;
            // Dropping stdin closes EOF so `claude -p` begins processing the turn.
        }
        let stdout = child
            .inner_mut()
            .stdout
            .take()
            .ok_or_else(|| AgentError::ProcessFailed("claude stdout unavailable".into()))?;

        let (tx, rx) = mpsc::channel();
        std::thread::Builder::new()
            .name("aisle-claude-stdout".into())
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

        let ack_ms = cfg.ack_timeout_ms.max(100);
        Ok(Self {
            child,
            rx,
            ack_timeout: Duration::from_millis(ack_ms),
        })
    }

    pub fn next_event(&mut self) -> Result<Option<BridgeEvent>, AgentError> {
        self.next_event_within(self.ack_timeout)
    }

    /// The longest silence a turn of this runner is allowed.
    pub fn idle_allowance(&self) -> Duration {
        self.ack_timeout
    }

    /// [`Self::next_event`] with the caller's own deadline (`Err(Timeout)` when it passes).
    pub fn next_event_within(&mut self, timeout: Duration) -> Result<Option<BridgeEvent>, AgentError> {
        let deadline = std::time::Instant::now() + timeout;
        loop {
            let rem = deadline.saturating_duration_since(std::time::Instant::now());
            if rem.is_zero() {
                return Err(AgentError::Timeout(timeout.as_millis() as u64));
            }
            let raw = match self.rx.recv_timeout(rem) {
                Ok(Ok(line)) => line,
                Ok(Err(e)) => return Err(AgentError::Protocol(format!("claude stdout error: {e}"))),
                Err(mpsc::RecvTimeoutError::Timeout) => {
                    return Err(AgentError::Timeout(timeout.as_millis() as u64))
                }
                Err(mpsc::RecvTimeoutError::Disconnected) => return Ok(None),
            };
            if raw.trim().is_empty() {
                continue;
            }
            let frame: Value = serde_json::from_str(&raw)
                .map_err(|e| AgentError::Protocol(format!("malformed Claude stream-json: {e}")))?;
            if let Some(ev) = parse_claude_stream_frame(&frame) {
                return Ok(Some(ev));
            }
        }
    }

    pub fn interrupt_and_kill(&mut self) {
        self.child.kill_group();
    }
}

pub fn parse_claude_stream_frame(frame: &Value) -> Option<BridgeEvent> {
    let kind = frame.get("type").and_then(Value::as_str)?;
    match kind {
        "system" => {
            let session_id = frame
                .get("session_id")
                .and_then(Value::as_str)
                .map(str::to_owned);
            Some(BridgeEvent::SessionReady {
                runtime: RuntimeKind::ClaudeCode,
                protocol: "claude-stream-json".into(),
                session_id,
            })
        }
        "assistant" => {
            let content = frame
                .get("message")
                .and_then(|m| m.get("content"))
                .and_then(Value::as_array)?;
            let mut text_parts = Vec::new();
            for block in content {
                match block.get("type").and_then(Value::as_str) {
                    Some("text") => {
                        if let Some(t) = block.get("text").and_then(Value::as_str) {
                            text_parts.push(t);
                        }
                    }
                    Some("tool_use") => {
                        let call_id = block
                            .get("id")
                            .and_then(Value::as_str)
                            .unwrap_or("tool")
                            .to_owned();
                        let name = block
                            .get("name")
                            .and_then(Value::as_str)
                            .unwrap_or("tool")
                            .to_owned();
                        return Some(BridgeEvent::ToolStarted {
                            call_id,
                            name,
                            detail: "invoked".into(),
                        });
                    }
                    _ => {}
                }
            }
            if !text_parts.is_empty() {
                Some(BridgeEvent::AssistantMessage {
                    turn_id: frame
                        .get("session_id")
                        .and_then(Value::as_str)
                        .unwrap_or("turn")
                        .to_owned(),
                    text: text_parts.join("\n"),
                })
            } else {
                None
            }
        }
        "tool_progress" | "tool_use_summary" => {
            let call_id = frame
                .get("tool_use_id")
                .and_then(Value::as_str)
                .unwrap_or("tool")
                .to_owned();
            let name = frame
                .get("tool_name")
                .and_then(Value::as_str)
                .unwrap_or("tool")
                .to_owned();
            let detail = frame
                .get("summary")
                .and_then(Value::as_str)
                .unwrap_or("done")
                .to_owned();
            Some(BridgeEvent::ToolCompleted {
                call_id,
                name,
                ok: true,
                detail,
            })
        }
        "result" => {
            let is_err = frame
                .get("is_error")
                .and_then(Value::as_bool)
                .unwrap_or(false);
            Some(BridgeEvent::TurnCompleted {
                turn_id: frame
                    .get("session_id")
                    .and_then(Value::as_str)
                    .unwrap_or("turn")
                    .to_owned(),
                outcome: if is_err {
                    TurnOutcome::Errored
                } else {
                    TurnOutcome::Completed
                },
            })
        }
        _ => None,
    }
}
