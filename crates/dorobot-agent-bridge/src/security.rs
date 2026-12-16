//! Host security boundaries, environment allowlisting, single-enforcement ToolRegistry,
//! ComputeJob blast-radius guard, default-deny ApprovalGate, process-group supervision,
//! and owner-only JSONL audit logging (ADR 0003 D3.2 & D5).

use crate::types::{AgentError, AgentOrigin, AgentPolicy, SafetyTier, ToolSpec};
use serde::{Deserialize, Serialize};
use serde_json::Value;
use std::collections::HashMap;
use std::fs::{self, OpenOptions};
use std::io::Write;
use std::path::{Path, PathBuf};
use std::process::{Child, Command, Stdio};
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};

/// Exact environment allowlist adopted from Hagency (`INHERITED_RUNNER_ENV_KEYS`).
/// Unrelated API keys / shell tokens are stripped before spawning any agent subprocess.
pub const INHERITED_RUNNER_ENV_KEYS: &[&str] = &[
    "PATH",
    // Codex needs this Windows system path to resolve the signed-in workspace.
    #[cfg(windows)]
    "SystemRoot",
    #[cfg(windows)]
    "USERPROFILE",
    "HOME",
    "USER",
    "LOGNAME",
    "SHELL",
    "TMPDIR",
    "TEMP",
    "TMP",
    "LANG",
    "LC_ALL",
    "LC_CTYPE",
    "TERM",
    "XDG_CONFIG_HOME",
    "XDG_DATA_HOME",
    "XDG_CACHE_HOME",
    "CODEX_HOME",
    "CLAUDE_CONFIG_DIR",
    "OCTOS_HOME",
    "HTTP_PROXY",
    "HTTPS_PROXY",
    "NO_PROXY",
    "http_proxy",
    "https_proxy",
    "no_proxy",
    "SSL_CERT_FILE",
    "SSL_CERT_DIR",
    "NODE_EXTRA_CA_CERTS",
];

pub const ENV_CONTROL_SOCK: &str = "AISLE_CONTROL_SOCK";
pub const ENV_AGENT_CAPABILITY: &str = "AISLE_AGENT_CAPABILITY";
pub const ENV_SESSION_ID: &str = "AISLE_SESSION_ID";
pub const ENV_FENCE_GEN: &str = "AISLE_FENCE_GEN";

/// Default approval deadline matching OctoSense (10 minutes, default-deny).
pub const APPROVAL_DEFAULT_DENY_SECS: u64 = 600;

/// Default ComputeJob safety limits (ADR 0003 Rev 4 D4.2 & D5).
pub const DEFAULT_MAX_AUTO_BATCH_TRIALS: usize = 8;
pub const DEFAULT_MAX_AUTO_TRIALS_PER_TURN: usize = 16;

/// Session-scoped credentials passed ONLY via subprocess spawn environment (never written to disk).
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct BridgeCredentials {
    pub socket_path: PathBuf,
    pub capability_token: String,
    pub session_id: String,
    pub fence_generation: u64,
}

impl BridgeCredentials {
    pub fn generate(socket_path: PathBuf, session_id: impl Into<String>, fence_generation: u64) -> Self {
        Self {
            socket_path,
            capability_token: random_hex_token(32),
            session_id: session_id.into(),
            fence_generation,
        }
    }

    pub fn env_pairs(&self) -> Vec<(String, String)> {
        vec![
            (ENV_CONTROL_SOCK.into(), self.socket_path.to_string_lossy().into_owned()),
            (ENV_AGENT_CAPABILITY.into(), self.capability_token.clone()),
            (ENV_SESSION_ID.into(), self.session_id.clone()),
            (ENV_FENCE_GEN.into(), self.fence_generation.to_string()),
        ]
    }
}

/// Build a sanitized environment map retaining only `INHERITED_RUNNER_ENV_KEYS` plus bridge credentials.
pub fn sanitized_env(creds: Option<&BridgeCredentials>) -> Vec<(String, String)> {
    let mut out = Vec::new();
    for key in INHERITED_RUNNER_ENV_KEYS {
        if let Ok(val) = std::env::var(key) {
            out.push(((*key).to_owned(), val));
        }
    }
    if let Some(c) = creds {
        out.extend(c.env_pairs());
    }
    out
}

/// Apply allowlisted environment to a `std::process::Command`.
pub fn apply_sanitized_env(cmd: &mut Command, creds: Option<&BridgeCredentials>) {
    // Native agent processes communicate over pipes. Never allocate a console for a chat.
    #[cfg(windows)]
    {
        use std::os::windows::process::CommandExt;
        cmd.creation_flags(0x08000000); // CREATE_NO_WINDOW
    }
    cmd.env_clear();
    for (k, v) in sanitized_env(creds) {
        cmd.env(k, v);
    }
    // CLI shims using /usr/bin/env must also be able to find their interpreter.
    cmd.env("PATH", crate::runtime_path::agent_path());
}

/// Authoritative host-side registry mapping canonical tool names to their `SafetyTier`.
#[derive(Clone, Debug, Default)]
pub struct ToolRegistry {
    specs: HashMap<String, ToolSpec>,
}

impl ToolRegistry {
    pub fn register(&mut self, spec: ToolSpec) {
        self.specs.insert(spec.name.clone(), spec);
    }

    pub fn get(&self, name: &str) -> Option<&ToolSpec> {
        self.specs.get(name)
    }

    pub fn list(&self) -> Vec<&ToolSpec> {
        let mut out: Vec<_> = self.specs.values().collect();
        out.sort_by(|a, b| a.name.cmp(&b.name));
        out
    }

    /// Strict ADR 0003 D5 validation:
    /// 1. Tool must exist in the host registry.
    /// 2. Caller arguments MUST NOT contain `safety_tier` (strict schema rejection).
    /// 3. `ReadOnlyAdvisor` policy blocks all non-`ReadOnly` tools.
    /// 4. Returns the authoritative host-derived `SafetyTier`.
    pub fn authorize_call(
        &self,
        tool_name: &str,
        args: &Value,
        policy: AgentPolicy,
    ) -> Result<&ToolSpec, AgentError> {
        let spec = self
            .specs
            .get(tool_name)
            .ok_or_else(|| AgentError::UnknownTool(tool_name.to_owned()))?;
        if contains_safety_tier_key(args) {
            return Err(AgentError::SpoofedSafetyTier);
        }
        if !policy.allows(spec.safety_tier) {
            return Err(AgentError::ReadOnlyPolicyBlocked(tool_name.to_owned()));
        }
        Ok(spec)
    }
}

fn contains_safety_tier_key(v: &Value) -> bool {
    match v {
        Value::Object(map) => {
            if map.keys().any(|k| k.eq_ignore_ascii_case("safety_tier")) {
                return true;
            }
            map.values().any(contains_safety_tier_key)
        }
        Value::Array(items) => items.iter().any(contains_safety_tier_key),
        _ => false,
    }
}

/// Enforces per-call and per-turn cumulative `ComputeJob` blast-radius limits (ADR 0003 Rev 4).
#[derive(Clone, Debug)]
pub struct ComputeGuard {
    pub max_auto_batch_trials: usize,
    pub max_auto_trials_per_turn: usize,
    used_in_turn: usize,
}

impl Default for ComputeGuard {
    fn default() -> Self {
        Self {
            max_auto_batch_trials: DEFAULT_MAX_AUTO_BATCH_TRIALS,
            max_auto_trials_per_turn: DEFAULT_MAX_AUTO_TRIALS_PER_TURN,
            used_in_turn: 0,
        }
    }
}

impl ComputeGuard {
    pub fn reset_turn(&mut self) {
        self.used_in_turn = 0;
    }

    pub fn try_consume(&mut self, requested_trials: usize, is_remote_fleet: bool) -> Result<(), AgentError> {
        let remaining = self.max_auto_trials_per_turn.saturating_sub(self.used_in_turn);
        if is_remote_fleet || requested_trials > self.max_auto_batch_trials || requested_trials > remaining {
            return Err(AgentError::ComputeBudgetExceeded {
                requested: requested_trials,
                per_call_max: self.max_auto_batch_trials,
                turn_remaining: remaining,
            });
        }
        self.used_in_turn += requested_trials;
        Ok(())
    }
}

/// Pending human approval record with 10-minute default-deny deadline.
#[derive(Clone, Debug)]
pub struct PendingApproval {
    pub id: String,
    pub tool: String,
    pub args: Value,
    pub created_at: Instant,
    pub deadline: Duration,
    pub decision: Option<bool>,
    /// Set when the approved call has been let through: an approval covers one call.
    pub redeemed: bool,
}

#[derive(Default)]
pub struct ApprovalGate {
    pending: HashMap<String, PendingApproval>,
    next_id: u64,
    /// Distinguishes this launch's ids from the ids of earlier launches, which stay visible in
    /// the saved conversation and the audit log.
    session: String,
}

impl ApprovalGate {
    pub fn request(&mut self, tool: impl Into<String>, args: Value, deadline: Duration) -> String {
        if self.session.is_empty() {
            let millis = std::time::SystemTime::now()
                .duration_since(std::time::UNIX_EPOCH)
                .map_or(0, |d| d.as_millis());
            self.session = format!("{millis:x}");
        }
        self.next_id += 1;
        let id = format!("appr-{}-{:04}", self.session, self.next_id);
        self.pending.insert(
            id.clone(),
            PendingApproval {
                id: id.clone(),
                tool: tool.into(),
                args,
                created_at: Instant::now(),
                deadline,
                decision: None,
                redeemed: false,
            },
        );
        id
    }

    /// Lets one call through on an approval. True only when the operator approved this request,
    /// it is still inside its deadline, it has not been used before, and the call is the very
    /// tool with the very arguments the operator was shown. An approval id is therefore no
    /// pass for anything else, and no pass for a second call.
    pub fn redeem(&mut self, id: &str, tool: &str, args: &Value, now: Instant) -> bool {
        let Some(entry) = self.pending.get_mut(id) else {
            return false;
        };
        if entry.decision != Some(true)
            || entry.redeemed
            || entry.tool != tool
            || entry.args != *args
            || now.saturating_duration_since(entry.created_at) >= entry.deadline
        {
            return false;
        }
        entry.redeemed = true;
        true
    }

    pub fn decide(&mut self, id: &str, approved: bool) -> bool {
        if let Some(entry) = self.pending.get_mut(id) {
            // Decided once: a request that was denied, withdrawn or has expired stays so.
            if entry.decision.is_some() {
                return false;
            }
            if entry.created_at.elapsed() >= entry.deadline {
                entry.decision = Some(false);
                return false;
            }
            entry.decision = Some(approved);
            return true;
        }
        false
    }

    /// Evaluates approval status: returns `Some(true)` ONLY if explicitly approved before deadline.
    /// Expired entries default-deny (`Some(false)`).
    pub fn check(&mut self, id: &str, now: Instant) -> Option<bool> {
        let entry = self.pending.get_mut(id)?;
        if let Some(decision) = entry.decision {
            return Some(decision);
        }
        if now.saturating_duration_since(entry.created_at) >= entry.deadline {
            entry.decision = Some(false);
            return Some(false);
        }
        None
    }

    /// Withdraws all waiting approvals on turn stop / `shell.stop_all()`.
    pub fn withdraw_all(&mut self) {
        for entry in self.pending.values_mut() {
            if entry.decision.is_none() {
                entry.decision = Some(false);
            }
        }
    }

    pub fn get(&self, id: &str) -> Option<PendingApproval> {
        self.pending.get(id).cloned()
    }

    pub fn waiting(&self) -> Vec<PendingApproval> {
        let mut out: Vec<_> = self
            .pending
            .values()
            .filter(|e| e.decision.is_none() && e.created_at.elapsed() < e.deadline)
            .cloned()
            .collect();
        out.sort_by(|a, b| a.id.cmp(&b.id));
        out
    }
}

/// Managed subprocess spawned in its own process group for clean tree cancellation on Stop All.
pub struct ProcessGroupChild {
    child: Child,
}

impl ProcessGroupChild {
    pub fn spawn(mut cmd: Command) -> std::io::Result<Self> {
        cmd.stdin(Stdio::piped())
            .stdout(Stdio::piped())
            .stderr(Stdio::piped());
        #[cfg(unix)]
        {
            use std::os::unix::process::CommandExt;
            cmd.process_group(0);
        }
        let child = cmd.spawn()?;
        Ok(Self { child })
    }

    pub fn id(&self) -> u32 {
        self.child.id()
    }

    pub fn inner_mut(&mut self) -> &mut Child {
        &mut self.child
    }

    /// Terminates the entire process group (child + any MCP or tool grandchildren) cleanly.
    pub fn kill_group(&mut self) {
        #[cfg(unix)]
        {
            let pgid = self.child.id();
            // Send SIGTERM then SIGKILL to the process group `-pgid` without needing external libc crate.
            let _ = Command::new("kill")
                .args(["-TERM", &format!("-{pgid}")])
                .stdout(Stdio::null())
                .stderr(Stdio::null())
                .status();
            std::thread::sleep(Duration::from_millis(40));
            let _ = Command::new("kill")
                .args(["-KILL", &format!("-{pgid}")])
                .stdout(Stdio::null())
                .stderr(Stdio::null())
                .status();
        }
        let _ = self.child.kill();
        let _ = self.child.wait();
    }
}

impl Drop for ProcessGroupChild {
    fn drop(&mut self) {
        if let Ok(None) = self.child.try_wait() {
            self.kill_group();
        }
    }
}

/// Owner-only (`0600`) atomic file writer for `.mcp.json` and audit logs.
pub fn write_owner_only_file(path: &Path, bytes: &[u8]) -> std::io::Result<()> {
    if let Some(parent) = path.parent() {
        fs::create_dir_all(parent)?;
        set_owner_only_dir(parent)?;
    }
    let tmp = path.with_extension("tmp");
    {
        let mut f = OpenOptions::new()
            .create(true)
            .write(true)
            .truncate(true)
            .open(&tmp)?;
        set_owner_only_file(&tmp)?;
        f.write_all(bytes)?;
        f.sync_all()?;
    }
    fs::rename(&tmp, path)?;
    set_owner_only_file(path)?;
    Ok(())
}

pub fn set_owner_only_file(path: &Path) -> std::io::Result<()> {
    #[cfg(unix)]
    {
        use std::os::unix::fs::PermissionsExt;
        fs::set_permissions(path, fs::Permissions::from_mode(0o600))?;
    }
    #[cfg(not(unix))]
    let _ = path;
    Ok(())
}

pub fn set_owner_only_dir(path: &Path) -> std::io::Result<()> {
    #[cfg(unix)]
    {
        use std::os::unix::fs::PermissionsExt;
        fs::set_permissions(path, fs::Permissions::from_mode(0o700))?;
    }
    #[cfg(not(unix))]
    let _ = path;
    Ok(())
}

/// Canonical provenance entry persisted in `<user_data>/aisle/agent-audit.jsonl`.
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct AuditRecord {
    pub tx_id: String,
    pub timestamp_ms: u128,
    pub origin: AgentOrigin,
    pub page: String,
    pub op: String,
    pub safety_tier: SafetyTier,
    pub approval_id: Option<String>,
    pub state_rev_before: u64,
    pub state_rev_after: u64,
    pub outcome: String,
    /// Safety policy in force when the entry was written (absent in logs written before it existed).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub policy: Option<AgentPolicy>,
}

pub fn append_audit_record(path: &Path, record: &AuditRecord) -> std::io::Result<()> {
    if let Some(parent) = path.parent() {
        fs::create_dir_all(parent)?;
    }
    let mut f = OpenOptions::new().create(true).append(true).open(path)?;
    set_owner_only_file(path)?;
    let line = serde_json::to_string(record).map_err(std::io::Error::other)?;
    writeln!(f, "{line}")?;
    f.sync_all()?;
    Ok(())
}

pub fn now_unix_ms() -> u128 {
    SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map_or(0, |d| d.as_millis())
}

/// Allocates a short owner-only (`0700`) runtime directory so Unix domain sockets
/// (including Octos's internal `goal-control.sock`) stay well below macOS's 104-byte `SUN_LEN`.
pub fn short_runtime_dir(prefix: &str) -> std::io::Result<PathBuf> {
    let base = if cfg!(unix) && Path::new("/tmp").is_dir() {
        PathBuf::from("/tmp")
    } else {
        std::env::temp_dir()
    };
    let dir = base.join(format!("as-{prefix}-{}", random_hex_token(4)));
    fs::create_dir_all(&dir)?;
    set_owner_only_dir(&dir)?;
    Ok(dir)
}

/// Generate a cryptographically-sourced hex token (reads `/dev/urandom` on Unix).
pub fn random_hex_token(bytes_len: usize) -> String {
    let mut buf = vec![0u8; bytes_len];
    #[cfg(unix)]
    {
        use std::io::Read;
        if let Ok(mut f) = fs::File::open("/dev/urandom") {
            let _ = f.read_exact(&mut buf);
        }
    }
    #[cfg(not(unix))]
    {
        let mut seed = now_unix_ms() as u64 ^ (std::process::id() as u64).wrapping_mul(0x9E37_79B9);
        for b in &mut buf {
            seed ^= seed << 13;
            seed ^= seed >> 7;
            seed ^= seed << 17;
            *b = (seed & 0xff) as u8;
        }
    }
    let mut out = String::with_capacity(bytes_len * 2);
    for b in buf {
        out.push_str(&format!("{b:02x}"));
    }
    out
}

/// Constant-time string comparison for capability token verification.
pub fn constant_time_eq(a: &str, b: &str) -> bool {
    let ab = a.as_bytes();
    let bb = b.as_bytes();
    if ab.len() != bb.len() {
        return false;
    }
    let mut diff = 0u8;
    for (x, y) in ab.iter().zip(bb.iter()) {
        diff |= x ^ y;
    }
    diff == 0
}
