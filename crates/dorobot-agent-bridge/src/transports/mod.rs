//! Pure-Rust native stdio transport adapters for Codex, Claude Code, and Octos (Hagency model).

pub mod claude;
pub mod codex;
pub mod octos;

pub use crate::runtime_path::which_binary;
use crate::security::apply_sanitized_env;
use crate::types::{
    AgentError, BridgeEvent, LocalAgentProfile, ProviderProbe, RuntimeKind, TurnOutcome,
};
use std::path::{Path, PathBuf};
use std::process::{Command, Stdio};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{mpsc, Arc};
use std::time::Duration;

/// Lets the owner of an agent turn end it (Stop All, a new prompt, a change of safety policy).
/// The runtime process is killed within a moment and the turn returns `AgentError::Cancelled`.
#[derive(Clone, Debug, Default)]
pub struct TurnStop(Arc<AtomicBool>);

impl TurnStop {
    pub fn stop(&self) {
        self.0.store(true, Ordering::Release);
    }
    pub fn is_stopped(&self) -> bool {
        self.0.load(Ordering::Acquire)
    }
}

/// Waits for the next event of a running turn in short slices, so that a stop request ends the
/// wait within a moment instead of after the runtime's whole idle allowance (`idle`).
fn next_turn_event(
    stop: &TurnStop,
    idle: Duration,
    mut poll: impl FnMut(Duration) -> Result<Option<BridgeEvent>, AgentError>,
) -> Result<Option<BridgeEvent>, AgentError> {
    const SLICE: Duration = Duration::from_millis(200);
    let mut quiet = Duration::ZERO;
    loop {
        if stop.is_stopped() {
            return Err(AgentError::Cancelled { outcome_unknown: true });
        }
        match poll(SLICE.min(idle)) {
            Err(AgentError::Timeout(_)) => {
                quiet += SLICE;
                if quiet >= idle {
                    return Err(AgentError::Timeout(idle.as_millis() as u64));
                }
            }
            other => return other,
        }
    }
}

/// Hands one event of a turn to its listener. A turn nobody listens to any more has been
/// abandoned by its owner: it ends, so that no runtime goes on acting unseen and unlogged.
fn forward_turn_event<F: Fn()>(
    tx: &mpsc::Sender<BridgeEvent>,
    ev: BridgeEvent,
    on_signal: &F,
) -> Result<(), AgentError> {
    tx.send(ev)
        .map_err(|_| AgentError::Cancelled { outcome_unknown: true })?;
    on_signal();
    Ok(())
}

/// Fast non-blocking CLI presence probe (`--version` + Octos profiles) without claiming auth readiness.
pub fn probe_runtime(kind: RuntimeKind) -> ProviderProbe {
    let bin = kind.default_binary();
    let path = which_binary(bin);
    let version = path.as_deref().and_then(read_binary_version);
    let discovered_profiles = if kind == RuntimeKind::Octos {
        octos::discover_local_profiles()
    } else {
        Vec::new()
    };
    ProviderProbe {
        runtime: kind,
        installed: path.is_some(),
        binary_path: path.map(|p| p.to_string_lossy().into_owned()),
        version,
        discovered_profiles,
        auth_verified: false,
        account_label: None,
        auth_detail: None,
        live_models: Vec::new(),
    }
}

pub fn probe_all_runtimes() -> Vec<ProviderProbe> {
    RuntimeKind::ALL.into_iter().map(probe_runtime).collect()
}

/// Runs real Hagency-style native account & model qualification without touching raw secrets.
pub fn qualify_runtime(kind: RuntimeKind, cwd: &Path) -> ProviderProbe {
    let mut probe = probe_runtime(kind);
    let Some(bin_str) = probe.binary_path.clone() else {
        probe.auth_detail = Some(format!(
            "`{}` CLI not found locally. Install it, then click Check local account.",
            kind.default_binary()
        ));
        return probe;
    };
    let bin = PathBuf::from(bin_str);
    match kind {
        RuntimeKind::Codex => match codex::qualify_codex_native(&bin, cwd) {
            Ok((verified, label, detail, models)) => {
                probe.auth_verified = verified;
                probe.account_label = label;
                probe.auth_detail = detail;
                probe.live_models = models;
            }
            Err(err) => {
                probe.auth_verified = false;
                probe.auth_detail = Some(format!("Codex native handshake failed: {err}"));
            }
        },
        RuntimeKind::ClaudeCode => {
            let mut cmd = Command::new(&bin);
            cmd.args(["auth", "status"]).current_dir(cwd);
            apply_sanitized_env(&mut cmd, None);
            if let Ok(out) = cmd.output() {
                let stdout = String::from_utf8_lossy(&out.stdout);
                let stderr = String::from_utf8_lossy(&out.stderr);
                if let Ok(val) = serde_json::from_str::<serde_json::Value>(stdout.trim()) {
                    let logged_in = val
                        .get("loggedIn")
                        .or_else(|| val.get("logged_in"))
                        .and_then(serde_json::Value::as_bool)
                        .unwrap_or(false);
                    if out.status.success() && logged_in {
                        probe.auth_verified = true;
                        let email = val.get("email").and_then(serde_json::Value::as_str);
                        let sub = val
                            .get("subscriptionType")
                            .or_else(|| val.get("authMethod"))
                            .and_then(serde_json::Value::as_str);
                        probe.account_label = Some(match (email, sub) {
                            (Some(e), Some(s)) if !e.is_empty() && !s.is_empty() => {
                                format!("{e} ({s})")
                            }
                            (Some(e), _) if !e.is_empty() => e.to_owned(),
                            (_, Some(s)) if !s.is_empty() => format!("Claude · {s}"),
                            _ => "Claude account".into(),
                        });
                        probe.auth_detail = Some("Verified via native `claude auth status`".into());
                    } else {
                        probe.auth_verified = false;
                        probe.auth_detail = Some(
                            "Claude Code is installed but not signed in — click Sign in on provider's page."
                                .into(),
                        );
                    }
                } else {
                    let text = format!("{stdout}\n{stderr}");
                    let lower = text.to_lowercase();
                    if out.status.success() && lower.lines().map(str::trim).any(|line|
                        line == "logged in" || line.starts_with("logged in as ") || line == "authenticated")
                    {
                        probe.auth_verified = true;
                        probe.account_label = Some("Claude account".into());
                        probe.auth_detail = Some("Verified via native `claude auth status`".into());
                    } else {
                        probe.auth_verified = false;
                        probe.auth_detail = Some(
                            "Claude Code is installed but not signed in — click Sign in on provider's page."
                                .into(),
                        );
                    }
                }
            } else {
                probe.auth_detail = Some("Unable to run `claude auth status`.".into());
            }
        }
        RuntimeKind::Octos => {
            match octos::profiles_with_credentials(&bin, cwd, &probe.discovered_profiles) {
                Ok(ready) if !ready.is_empty() => {
                    probe.auth_verified = true;
                    probe.account_label = Some(format!("{} configured Octos profile(s)", ready.len()));
                    probe.auth_detail = Some("Using provider credentials from your local Octos profile.".into());
                    probe.live_models = ready.into_iter().map(|id| (id.clone(), id)).collect();
                }
                Ok(_) => probe.auth_detail = Some("No enabled Octos profile with available provider credentials.".into()),
                Err(_) => probe.auth_detail = Some("Could not check the local Octos provider credentials.".into()),
            }
        }
    }
    probe
}

/// Launches the provider's native sign-in flow (browser OAuth) without storing credentials in Studio.
pub fn start_provider_login(kind: RuntimeKind, cwd: &Path) -> Result<String, AgentError> {
    let bin = which_binary(kind.default_binary()).ok_or_else(|| {
        AgentError::ProcessFailed(format!("`{}` CLI not found locally", kind.default_binary()))
    })?;
    match kind {
        RuntimeKind::Codex => {
            // Try native `codex login` (opens browser OAuth cleanly in Codex's own keyring/store).
            let mut cmd = Command::new(&bin);
            cmd.arg("login")
                .current_dir(cwd)
                .stdin(Stdio::null())
                .stdout(Stdio::null())
                .stderr(Stdio::null());
            apply_sanitized_env(&mut cmd, None);
            cmd.spawn()
                .map_err(|e| AgentError::ProcessFailed(format!("launch `codex login`: {e}")))?;
            Ok("Opened Codex sign-in in your browser. Finish login there, then click Check local account.".into())
        }
        RuntimeKind::ClaudeCode => {
            let mut cmd = Command::new(&bin);
            cmd.args(["auth", "login"])
                .current_dir(cwd)
                .stdin(Stdio::null())
                .stdout(Stdio::null())
                .stderr(Stdio::null());
            apply_sanitized_env(&mut cmd, None);
            cmd.spawn()
                .map_err(|e| AgentError::ProcessFailed(format!("launch `claude auth login`: {e}")))?;
            Ok("Opened Claude Code sign-in in your browser. Finish login there, then click Check local account.".into())
        }
        RuntimeKind::Octos => Ok(
            "Configure Octos locally with `octos init` in your terminal, then click Check local account."
                .into(),
        ),
    }
}

/// One Studio conversation owns an idle app-server between turns. The worker
/// takes it out while streaming so a cancelled or failed turn drops its child.
#[derive(Clone, Default)]
pub struct Conversation(Arc<std::sync::Mutex<Option<LiveCodex>>>);

struct LiveCodex {
    thread: crate::types::CodexThread,
    session: codex::CodexAppServerSession,
}

impl Conversation {
    #[allow(clippy::too_many_arguments)]
    pub fn run_turn(
        &self, profile: &LocalAgentProfile, prompt: &str, cwd: &Path, turn_id: &str,
        tx: &mpsc::Sender<BridgeEvent>, on_signal: impl Fn(), stop: &TurnStop,
        resume: Option<&str>,
    ) -> Result<String, AgentError> {
        let bin = which_binary(profile.runtime.default_binary()).ok_or_else(|| {
            AgentError::ProcessFailed(format!("{} CLI not found locally", profile.runtime.default_binary()))
        })?;
        run_turn_in_session(bin, profile, prompt, cwd, turn_id, tx, on_signal, stop, self, resume)
    }
}

/// Executes one live turn over the connected native stdio bridge (`codex app-server`,
/// `claude -p --output-format stream-json`, or `octos serve --stdio`) WITHOUT MCP,
/// streaming `BridgeEvent`s to `tx` and returning the accumulated assistant reply text.
pub fn run_native_turn<F>(
    profile: &LocalAgentProfile,
    prompt: &str,
    cwd: &Path,
    turn_id: &str,
    tx: &mpsc::Sender<BridgeEvent>,
    on_signal: F,
) -> Result<String, AgentError>
where
    F: Fn(),
{
    let bin = which_binary(profile.runtime.default_binary()).ok_or_else(|| {
        AgentError::ProcessFailed(format!(
            "`{}` CLI not found locally",
            profile.runtime.default_binary()
        ))
    })?;
    run_native_turn_with_binary(bin, profile, prompt, cwd, turn_id, tx, on_signal, &TurnStop::default())
}

/// [`run_native_turn`] for a turn its owner may have to end: see [`TurnStop`].
pub fn run_native_turn_stoppable<F>(
    profile: &LocalAgentProfile,
    prompt: &str,
    cwd: &Path,
    turn_id: &str,
    tx: &mpsc::Sender<BridgeEvent>,
    on_signal: F,
    stop: &TurnStop,
) -> Result<String, AgentError>
where
    F: Fn(),
{
    Conversation::default().run_turn(profile, prompt, cwd, turn_id, tx, on_signal, stop, None)
}

/// [`run_native_turn`] with the runtime executable given by the caller (the CLI found on PATH
/// in the app, a stand-in in tests) and the switch that ends the turn.
#[allow(clippy::too_many_arguments)]
pub fn run_native_turn_with_binary<F>(
    bin: PathBuf,
    profile: &LocalAgentProfile,
    prompt: &str,
    cwd: &Path,
    turn_id: &str,
    tx: &mpsc::Sender<BridgeEvent>,
    on_signal: F,
    stop: &TurnStop,
) -> Result<String, AgentError>
where
    F: Fn(),
{
    run_turn_in_session(bin, profile, prompt, cwd, turn_id, tx, on_signal, stop, &Conversation::default(), None)
}

#[allow(clippy::too_many_arguments)]
fn run_turn_in_session(
    bin: PathBuf, profile: &LocalAgentProfile, prompt: &str, cwd: &Path, turn_id: &str,
    tx: &mpsc::Sender<BridgeEvent>, on_signal: impl Fn(), stop: &TurnStop,
    conversation: &Conversation, resume: Option<&str>,
) -> Result<String, AgentError> {
    let model = (!profile.model_or_profile.trim().is_empty())
        .then(|| profile.model_or_profile.clone());
    let yolo = profile.yolo_runtimes.contains(&profile.runtime);

    match profile.runtime {
        RuntimeKind::Codex => {
            // Read-only sandbox with every Codex approval request declined, unless the operator
            // saved the opt-in Full access policy or Codex YOLO runtime permissions.
            let sandbox = if yolo {
                codex::CodexSandbox::DangerFullAccess
            } else {
                codex::CodexSandbox::for_policy(profile.policy)
            };
            let cfg = codex::CodexLaunchConfig::native(
                bin,
                cwd.to_path_buf(),
                model.clone(),
                sandbox,
            );
            let mut slot = conversation.0.lock().unwrap_or_else(|e| e.into_inner());
            if stop.is_stopped() {
                return Err(AgentError::Cancelled { outcome_unknown: false });
            }
            let mut thread = crate::types::CodexThread {
                id: resume.unwrap_or_default().to_owned(),
                cwd: cwd.to_path_buf(),
                policy: profile.policy,
                yolo,
                model: profile.model_or_profile.clone(),
            };
            let mut session = match slot.take().filter(|live| live.thread == thread)
                .and_then(|mut live| live.session.is_running().then_some(live)) {
                Some(live) => live.session,
                _ => {
                    let mut server = codex::CodexAppServerSession::spawn(&cfg, None)?;
                    server.initialize()?;
                    if thread.id.is_empty() {
                        thread.id = server.thread_start(cwd, sandbox)?;
                    } else {
                        // Never repeat a prompt or silently fork a chat if resume fails.
                        server.resume_thread(&thread.id, cwd, sandbox)?;
                    }
                    server
                }
            };
            let thread_id = thread.id.clone();
            if stop.is_stopped() {
                return Err(AgentError::Cancelled { outcome_unknown: false });
            }
            forward_turn_event(
                tx,
                BridgeEvent::SessionReady {
                    runtime: RuntimeKind::Codex,
                    protocol: "codex app-server --listen stdio://".into(),
                    session_id: Some(thread_id.clone()),
                },
                &on_signal,
            )?;
            session.turn_start_with_options(
                &thread_id,
                prompt,
                sandbox,
                model.as_deref(),
                (!profile.reasoning_effort.trim().is_empty())
                    .then_some(profile.reasoning_effort.as_str()),
            )?;

            let mut reply = String::new();
            let mut final_msg: Option<String> = None;
            // An unsandboxed turn may sit in one long command (a build, a test run) without output.
            let idle = Duration::from_secs(if sandbox.accepts_runtime_approvals() { 900 } else { 90 });
            let mut completed = false;
            while let Some(ev) = next_turn_event(stop, idle, |slice| {
                // A stopped turn gets no further request accepted, whatever the policy.
                session.next_event(slice, |_method, _params| {
                    sandbox.accepts_runtime_approvals() && !stop.is_stopped()
                })
            })? {
                let done = matches!(ev, BridgeEvent::TurnCompleted { .. });
                match &ev {
                    BridgeEvent::AssistantDelta { text, .. } => reply.push_str(text),
                    BridgeEvent::AssistantMessage { text, .. } => {
                        final_msg = Some(text.clone());
                    }
                    _ => {}
                }
                forward_turn_event(tx, ev, &on_signal)?;
                if done {
                    completed = true;
                    break;
                }
            }
            if completed && !stop.is_stopped() {
                *slot = Some(LiveCodex { thread, session });
            }
            Ok(final_msg.unwrap_or(reply))
        }
        RuntimeKind::ClaudeCode => {
            let mut cfg = claude::ClaudeLaunchConfig::native(bin, cwd.to_path_buf(), model);
            cfg.bypass_permissions = yolo;
            let mut runner = claude::ClaudeTurnRunner::start(&cfg, prompt, None)?;
            let mut reply = String::new();
            let mut final_msg: Option<String> = None;
            let idle = runner.idle_allowance();
            let ended = (|| {
                while let Some(ev) = next_turn_event(stop, idle, |slice| runner.next_event_within(slice))? {
                    let done = matches!(ev, BridgeEvent::TurnCompleted { .. });
                    match &ev {
                        BridgeEvent::AssistantDelta { text, .. } => reply.push_str(text),
                        BridgeEvent::AssistantMessage { text, .. } => final_msg = Some(text.clone()),
                        _ => {}
                    }
                    forward_turn_event(tx, ev, &on_signal)?;
                    if done {
                        break;
                    }
                }
                Ok(())
            })();
            runner.interrupt_and_kill();
            ended?;
            Ok(final_msg.unwrap_or(reply))
        }
        RuntimeKind::Octos => {
            let profile_name = model
                .clone()
                .filter(|s| octos::is_valid_profile_id(s))
                .unwrap_or_else(|| "default".into());
            let cfg = octos::OctosLaunchConfig {
                binary: bin,
                mode: octos::OctosMode::OupStdio,
                solo_full_access: yolo,
                cwd: cwd.to_path_buf(),
                instance_data_dir: None,
                provider: None,
                model: None,
                ack_timeout_ms: 45_000,
            };
            let mut session = octos::OctosStdioSession::spawn(&cfg, None)?;
            session.handshake()?;
            let session_id = session.open_session(&profile_name, cwd)?;
            forward_turn_event(
                tx,
                BridgeEvent::SessionReady {
                    runtime: RuntimeKind::Octos,
                    protocol: octos::OUP_PROTOCOL.into(),
                    session_id: Some(session_id.clone()),
                },
                &on_signal,
            )?;
            let _ = turn_id;
            session.send_turn(&session_id, prompt)?;
            let mut reply = String::new();
            let mut final_msg: Option<String> = None;
            let ended = (|| {
                while let Some(ev) =
                    next_turn_event(stop, Duration::from_secs(90), |slice| session.next_event(slice))?
                {
                    let done = matches!(ev, BridgeEvent::TurnCompleted { .. });
                    match &ev {
                        BridgeEvent::AssistantDelta { text, .. } => reply.push_str(text),
                        BridgeEvent::AssistantMessage { text, .. } => final_msg = Some(text.clone()),
                        _ => {}
                    }
                    forward_turn_event(tx, ev, &on_signal)?;
                    if done {
                        break;
                    }
                }
                Ok(())
            })();
            session.interrupt_and_kill();
            ended?;
            let _ = TurnOutcome::Completed;
            Ok(final_msg.unwrap_or(reply))
        }
    }
}

fn read_binary_version(path: &std::path::Path) -> Option<String> {
    let mut cmd = Command::new(path);
    cmd.arg("--version");
    apply_sanitized_env(&mut cmd, None);
    let output = cmd.output().ok()?;
    if !output.status.success() {
        return None;
    }
    let stdout = String::from_utf8_lossy(&output.stdout);
    let stderr = String::from_utf8_lossy(&output.stderr);
    stdout
        .lines()
        .chain(stderr.lines())
        .map(str::trim)
        .find(|line| !line.is_empty())
        .map(str::to_owned)
}
