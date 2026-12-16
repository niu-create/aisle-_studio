//! Core ADR 0003 domain types: runtimes, safety tiers, UI-decoupled control commands,
//! optimistic CAS revisions, and frame-testable ChatModel (OctoSense pattern).

use serde::{Deserialize, Serialize};
use serde_json::Value;
use std::collections::BTreeSet;

/// Supported local coding-agent runtimes configured on the dedicated Onboarding page (ADR 0003 D2b/D3).
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum RuntimeKind {
    Codex,
    ClaudeCode,
    Octos,
}

impl RuntimeKind {
    pub const ALL: [Self; 3] = [Self::Codex, Self::ClaudeCode, Self::Octos];

    pub fn display_name(self) -> &'static str {
        match self {
            Self::Codex => "Codex",
            Self::ClaudeCode => "Claude Code",
            Self::Octos => "Octos",
        }
    }

    pub fn default_binary(self) -> &'static str {
        match self {
            Self::Codex => "codex",
            Self::ClaudeCode => "claude",
            Self::Octos => "octos",
        }
    }

    pub fn transport_summary(self) -> &'static str {
        match self {
            Self::Codex => "codex app-server --listen stdio:// (native bridge)",
            Self::ClaudeCode => "claude -p --output-format stream-json (native bridge)",
            Self::Octos => "octos serve --stdio (native OUP bridge)",
        }
    }
}

/// Authoritative host-derived safety boundary per tool (ADR 0003 D4.2 & D5).
/// NEVER parsed from caller/model tool arguments.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum SafetyTier {
    /// Pure query, validation, or viewport screenshot — runs immediately.
    ReadOnly,
    /// Reversible workspace mutation — stages visual preview or auto-applies with 1-click Undo.
    DraftMutation,
    /// Long-running compute (Nexus simulation, batch sweep, controller prep).
    ComputeJob,
    /// Physical hardware / release sign-off / destructive delete — ALWAYS blocks on human Approval Sheet.
    RequiresHumanApproval,
}

/// How draft mutations apply when invoked by the agent.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
pub enum ApplyMode {
    #[default]
    PreviewOnly,
    AutoCommitWithUndo,
}

/// User-selected agent mutation policy from Local Agent Onboarding (ADR 0003 D2b).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum AgentPolicy {
    #[default]
    PreviewFirst,
    AutoApplyWithUndo,
    ReadOnlyAdvisor,
    /// Opt-in only, never a default: the agent works without per-step confirmation.
    /// Studio edits apply directly, the simulation budget does not escalate to an approval, and a
    /// Codex runtime is started without its sandbox and without its own approval prompts.
    /// Physical hardware and release sign-off (`SafetyTier::RequiresHumanApproval`) still ask.
    FullAccess,
}

impl AgentPolicy {
    /// Whether the agent may change anything at all (scenes, tasks, runs, hardware).
    pub fn allows(self, tier: SafetyTier) -> bool {
        self != Self::ReadOnlyAdvisor || tier == SafetyTier::ReadOnly
    }

    /// Whether a simulation request over the per-call / per-turn budget needs an operator approval.
    pub fn enforces_compute_budget(self) -> bool {
        self != Self::FullAccess
    }

    /// Whether a call of this tier is held for the operator on the Approval Sheet.
    /// Every policy asks for hardware and release sign-off, Full access included: lifting that
    /// gate is a separate decision, and this is the one place to make it.
    pub fn requires_human_approval(self, tier: SafetyTier) -> bool {
        tier == SafetyTier::RequiresHumanApproval
    }

    /// Whether the coding-agent runtime itself runs without sandbox and without approval prompts.
    pub fn unrestricted_runtime(self) -> bool {
        self == Self::FullAccess
    }
}

/// Provenance recorded on every agent command and persisted to `agent-audit.jsonl`.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct AgentOrigin {
    pub runtime: RuntimeKind,
    pub model: String,
    pub session_id: String,
    pub turn_id: String,
    pub prompt_sha256: String,
}

/// Static host-side registration of one Studio MCP tool.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct ToolSpec {
    pub name: String,
    pub target_page: String,
    pub description: String,
    pub input_schema: Value,
    /// Authoritative host-side safety tier — caller arguments can NEVER override this.
    pub safety_tier: SafetyTier,
    /// Optional human-readable safety impact template for the Approval Sheet.
    pub impact_summary: Option<String>,
}

/// Uniform typed command routed through `StudioControlBus` (ADR 0003 D4.2).
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct AgentCommand {
    pub tx_id: String,
    pub target_page: String,
    pub op: String,
    /// Canonicalized tool arguments ONLY — MUST NOT contain `safety_tier`.
    pub args: Value,
    pub mode: ApplyMode,
    /// Optimistic CAS revision guard. Mandatory (`Some(rev)`) for all non-`ReadOnly` commands.
    pub expected_state_rev: Option<u64>,
    pub provenance: AgentOrigin,
}

/// Tells the Makepad shell which UI surfaces need a redraw after a core-store mutation.
#[derive(Clone, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct UiInvalidation {
    pub pages: Vec<String>,
    pub refresh_pipeline_badges: bool,
    pub refresh_viewport: bool,
}

/// Result returned by a UI-decoupled `AgentControllable` store execution.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct CommandResult {
    pub payload: Value,
    pub state_rev: u64,
    pub invalidation: UiInvalidation,
}

/// Structured errors enforced by the host security boundary and CAS stores.
#[derive(Debug, Clone, PartialEq, Eq, thiserror::Error, Serialize, Deserialize)]
pub enum AgentError {
    #[error("unknown tool `{0}`")]
    UnknownTool(String),
    #[error("caller arguments must not include `safety_tier`; safety boundaries are strictly host-derived")]
    SpoofedSafetyTier,
    #[error("read-only advisor policy blocks mutating tool `{0}`")]
    ReadOnlyPolicyBlocked(String),
    #[error("stale or missing expected_state_rev (expected {expected:?}, current {current})")]
    ConflictStaleRevision { expected: Option<u64>, current: u64 },
    #[error("human approval required for `{tool}` (approval_id={approval_id})")]
    ApprovalRequired { tool: String, approval_id: String },
    #[error("compute budget exceeded: requested {requested} trials (per-call max {per_call_max}, per-turn remaining {turn_remaining})")]
    ComputeBudgetExceeded {
        requested: usize,
        per_call_max: usize,
        turn_remaining: usize,
    },
    #[error("authentication failed for local control socket")]
    Unauthorized,
    #[error("stale fence generation (received {received}, current {current})")]
    StaleFenceGeneration { received: u64, current: u64 },
    #[error("protocol error: {0}")]
    Protocol(String),
    #[error("operation timed out after {0} ms")]
    Timeout(u64),
    #[error("operation cancelled (outcome unknown if side-effecting)")]
    Cancelled { outcome_unknown: bool },
    #[error("child process failed: {0}")]
    ProcessFailed(String),
    #[error("invalid arguments: {0}")]
    InvalidArgs(String),
}

/// UI-decoupled page control contract operating strictly on lifted domain stores (ADR 0003 D4.2).
pub trait AgentControllable: Send {
    fn snapshot(&self) -> Value;
    fn state_rev(&self) -> u64;
    fn tool_specs(&self) -> Vec<ToolSpec>;
    fn execute_command(&mut self, cmd: &AgentCommand) -> Result<CommandResult, AgentError>;
    fn resolve_tx(
        &mut self,
        tx_id: &str,
        expected_state_rev: u64,
        commit: bool,
    ) -> Result<CommandResult, AgentError>;
}

/// Normalized streaming event emitted by Codex, Claude Code, and Octos stdio transports.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub enum BridgeEvent {
    SessionReady {
        runtime: RuntimeKind,
        protocol: String,
        session_id: Option<String>,
    },
    AssistantDelta {
        turn_id: String,
        text: String,
    },
    AssistantMessage {
        turn_id: String,
        text: String,
    },
    ToolStarted {
        call_id: String,
        name: String,
        detail: String,
    },
    ToolCompleted {
        call_id: String,
        name: String,
        ok: bool,
        detail: String,
    },
    QuestionRequested {
        id: String,
        turn_id: String,
        title: String,
        options: Vec<QuestionOption>,
    },
    ApprovalRequested {
        id: String,
        tool: String,
        title: String,
        args_summary: String,
    },
    TurnCompleted {
        turn_id: String,
        outcome: TurnOutcome,
    },
    Notice(String),
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum TurnOutcome {
    Completed,
    Errored,
    Interrupted,
    OutcomeUnknown,
}

#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct QuestionOption {
    pub id: String,
    pub label: String,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum ToolRunStatus {
    Running,
    Done,
    Failed,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum ApprovalState {
    Waiting,
    Approved,
    Denied,
    Cancelled,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum PreviewStatus {
    Pending,
    Applied,
    Discarded,
}

/// Pure, frame-testable ledger item matching OctoSense `system_chat::model::Item` (ADR 0003 D2).
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum ChatItem {
    Message {
        role: String,
        speaker: Option<String>,
        text: String,
        turn_id: String,
    },
    Tool {
        call_id: String,
        name: String,
        status: ToolRunStatus,
        detail: String,
    },
    Question {
        id: String,
        turn_id: String,
        title: String,
        options: Vec<QuestionOption>,
        answered: Option<String>,
    },
    Approval {
        id: String,
        tool: String,
        title: String,
        args_summary: String,
        state: ApprovalState,
    },
    StagePreview {
        tx_id: String,
        summary: String,
        affected_ids: Vec<String>,
        status: PreviewStatus,
    },
    Notice(String),
}

/// Resume only within the same workspace, model and safety policy.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct CodexThread {
    pub id: String,
    pub cwd: std::path::PathBuf,
    pub policy: AgentPolicy,
    #[serde(default)]
    pub yolo: bool,
    pub model: String,
}

/// Pure state container driving the dockable Agent Chat Panel without Makepad UI coupling.
#[derive(Clone, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct ChatModel {
    pub items: Vec<ChatItem>,
    pub active_turn_id: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub codex_thread: Option<CodexThread>,
}

impl ChatModel {
    pub fn push_user(&mut self, turn_id: impl Into<String>, text: impl Into<String>) {
        let tid = turn_id.into();
        self.active_turn_id = Some(tid.clone());
        self.items.push(ChatItem::Message {
            role: "user".into(),
            speaker: None,
            text: text.into(),
            turn_id: tid,
        });
    }

    pub fn apply_event(&mut self, event: BridgeEvent) {
        match event {
            BridgeEvent::SessionReady { .. } => {}
            BridgeEvent::AssistantDelta { turn_id, text } => {
                if let Some(ChatItem::Message {
                    role,
                    text: existing,
                    turn_id: tid,
                    ..
                }) = self.items.last_mut()
                {
                    if role == "assistant" && *tid == turn_id {
                        existing.push_str(&text);
                        return;
                    }
                }
                self.items.push(ChatItem::Message {
                    role: "assistant".into(),
                    speaker: Some("Studio Agent".into()),
                    text,
                    turn_id,
                });
            }
            BridgeEvent::AssistantMessage { turn_id, text } => {
                self.items.push(ChatItem::Message {
                    role: "assistant".into(),
                    speaker: Some("Studio Agent".into()),
                    text,
                    turn_id,
                });
            }
            BridgeEvent::ToolStarted {
                call_id,
                name,
                detail,
            } => {
                self.items.push(ChatItem::Tool {
                    call_id,
                    name,
                    status: ToolRunStatus::Running,
                    detail,
                });
            }
            BridgeEvent::ToolCompleted {
                call_id,
                name,
                ok,
                detail,
            } => {
                if let Some(ChatItem::Tool {
                    status,
                    detail: d,
                    ..
                }) = self.items.iter_mut().rev().find(|it| {
                    matches!(it, ChatItem::Tool { call_id: cid, .. } if *cid == call_id)
                }) {
                    *status = if ok {
                        ToolRunStatus::Done
                    } else {
                        ToolRunStatus::Failed
                    };
                    *d = detail;
                } else {
                    self.items.push(ChatItem::Tool {
                        call_id,
                        name,
                        status: if ok {
                            ToolRunStatus::Done
                        } else {
                            ToolRunStatus::Failed
                        },
                        detail,
                    });
                }
            }
            BridgeEvent::QuestionRequested {
                id,
                turn_id,
                title,
                options,
            } => {
                self.items.push(ChatItem::Question {
                    id,
                    turn_id,
                    title,
                    options,
                    answered: None,
                });
            }
            BridgeEvent::ApprovalRequested {
                id,
                tool,
                title,
                args_summary,
            } => {
                self.items.push(ChatItem::Approval {
                    id,
                    tool,
                    title,
                    args_summary,
                    state: ApprovalState::Waiting,
                });
            }
            BridgeEvent::TurnCompleted { outcome, .. } => {
                self.active_turn_id = None;
                if matches!(outcome, TurnOutcome::Interrupted | TurnOutcome::OutcomeUnknown) {
                    // Withdraw any pending approvals immediately on turn stop (OctoSense invariant).
                    for item in &mut self.items {
                        if let ChatItem::Approval { state, .. } = item {
                            if *state == ApprovalState::Waiting {
                                *state = ApprovalState::Cancelled;
                            }
                        }
                    }
                }
            }
            BridgeEvent::Notice(msg) => self.items.push(ChatItem::Notice(msg)),
        }
    }
}

/// Non-credential local runtime discovery & native account qualification snapshot (Hagency model).
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct ProviderProbe {
    pub runtime: RuntimeKind,
    pub installed: bool,
    pub binary_path: Option<String>,
    pub version: Option<String>,
    pub discovered_profiles: Vec<String>,
    /// True only when the native bridge verified an active local login (never inferred from `$PATH`).
    #[serde(default)]
    pub auth_verified: bool,
    /// Human-readable signed-in account summary (e.g. `ChatGPT · Plus`, `Claude account`), never a token.
    #[serde(default)]
    pub account_label: Option<String>,
    /// Diagnostic detail or sign-in guidance from the native bridge qualification handshake.
    #[serde(default)]
    pub auth_detail: Option<String>,
    /// Live models returned directly by the native bridge (`model/list` / CLI discovery).
    #[serde(default)]
    pub live_models: Vec<(String, String)>,
}

/// Which locally verified session Studio may attach after asynchronous account checks.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum AccountPreference {
    #[default]
    FirstVerified,
    Selected,
    Disconnected,
}

impl AccountPreference {
    pub fn verified_runtime(
        self,
        selected: RuntimeKind,
        probes: &[ProviderProbe],
    ) -> Option<RuntimeKind> {
        match self {
            Self::Disconnected => None,
            Self::Selected => probes
                .iter()
                .find(|p| p.runtime == selected && p.auth_verified)
                .map(|p| p.runtime),
            Self::FirstVerified => {
                for rt in RuntimeKind::ALL {
                    if let Some(p) = probes.iter().find(|p| p.runtime == rt && p.installed) {
                        if p.auth_verified {
                            return Some(rt);
                        }
                        // Wait for the preferred installed provider before choosing a fallback.
                        if p.auth_detail.is_none() {
                            break;
                        }
                    }
                }
                None
            }
        }
    }
}

#[cfg(test)]
mod account_tests {
    use super::*;

    #[test]
    fn startup_switching_and_disconnect_use_only_the_selected_verified_session() {
        use RuntimeKind::{ClaudeCode, Codex, Octos};
        let mut probes = RuntimeKind::ALL.map(|runtime| ProviderProbe {
            runtime,
            installed: true,
            auth_verified: runtime == ClaudeCode,
            account_label: None,
            auth_detail: None,
            binary_path: None,
            version: None,
            discovered_profiles: Vec::new(),
            live_models: Vec::new(),
        });
        let auto = AccountPreference::FirstVerified;
        let selected = AccountPreference::Selected;
        assert_eq!(auto.verified_runtime(Codex, &probes), None);
        probes[0].auth_detail = Some("signed out".into());
        assert_eq!(auto.verified_runtime(Codex, &probes), Some(ClaudeCode));
        assert_eq!(selected.verified_runtime(Octos, &probes), None);
        probes[2].auth_verified = true;
        assert_eq!(selected.verified_runtime(Octos, &probes), Some(Octos));
        probes[0].auth_verified = true;
        assert_eq!(auto.verified_runtime(Codex, &probes), Some(Codex));
        assert_eq!(
            selected.verified_runtime(ClaudeCode, &probes),
            Some(ClaudeCode)
        );
        assert_eq!(
            AccountPreference::Disconnected.verified_runtime(ClaudeCode, &probes),
            None
        );
        probes[1].auth_verified = false;
        assert_eq!(selected.verified_runtime(ClaudeCode, &probes), None);
    }
}

/// Persisted local agent profile (never contains API keys or tokens).
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct LocalAgentProfile {
    pub runtime: RuntimeKind,
    pub model_or_profile: String,
    pub reasoning_effort: String,
    pub policy: AgentPolicy,
    #[serde(default, skip_serializing_if = "BTreeSet::is_empty")]
    pub yolo_runtimes: BTreeSet<RuntimeKind>,
    pub connected: bool,
    pub custom_workspace: Option<String>,
}

impl Default for LocalAgentProfile {
    fn default() -> Self {
        Self {
            runtime: RuntimeKind::Codex,
            model_or_profile: "gpt-5.4".into(),
            reasoning_effort: "medium".into(),
            policy: AgentPolicy::PreviewFirst,
            yolo_runtimes: BTreeSet::new(),
            connected: false,
            custom_workspace: None,
        }
    }
}
