//! Unified `StudioControlBus` coordinating all lifted domain stores across AISLE Studio
//! (`ShellStore`, `RobotStore`, `SceneStore`, `SurveyStore`, `TaskStore`, `RunStore`, `EvidenceStore`),
//! implementing `dorobot_agent_bridge::ToolHandler` with zero Makepad UI coupling (ADR 0003 D4 & D5).

pub mod scene_store;
pub mod workflow_stores;

pub use scene_store::{SceneStore, SceneUiExport, StagedSceneTx, SurveyStore, ViewportOverlays};
pub use workflow_stores::{
    BatchJobRecord, BatchTrialRecord, ControllerRevisionRecord, EvidenceStore, JointLimitSpec,
    PendingQuestion, RobotStore, RunStore, ShellStore, TaskStore, TrialRecord,
};

use dorobot_agent_bridge::{
    write_owner_only_file, AgentCommand, AgentControllable, AgentError, AgentOrigin, AgentPolicy,
    ApplyMode, ApprovalHook, ChatModel, HostSecurityDispatcher, RuntimeKind, ToolHandler,
    ToolRegistry, ToolSpec, UiInvalidation,
};
use serde::{Deserialize, Serialize};
use serde_json::{json, Value};
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::{Arc, Mutex};

pub type UiWakeCallback = Arc<dyn Fn() + Send + Sync>;

/// Durable session transcript + rolling summary persisted in
/// `<user_data>/aisle/agent-sessions/<session_id>.json` (owner-only `0600`, ADR 0003 D3.2).
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct AgentSessionRecord {
    pub session_id: String,
    pub runtime: RuntimeKind,
    pub model: String,
    pub rolling_summary: String,
    pub chat: ChatModel,
}

/// Central UI-decoupled control bus shared between:
/// 1. Live Makepad UI panels (`App`, `SceneEditorPane`, `AgentPane`, `ApprovalModal`, etc.)
/// 2. In-process quick agent actions & background Codex/Claude/Octos transports
/// 3. Authenticated owner-only (`0600`) local Unix control socket (`ControlSocketServer`)
pub struct StudioControlBus {
    aisle_root: PathBuf,
    pub shell: Mutex<ShellStore>,
    pub robot: Mutex<RobotStore>,
    pub scene: Mutex<SceneStore>,
    pub survey: Mutex<SurveyStore>,
    pub task: Mutex<TaskStore>,
    pub run: Mutex<RunStore>,
    pub evidence: Mutex<EvidenceStore>,
    pending_invalidation: Mutex<Option<UiInvalidation>>,
    ui_wake: Mutex<Option<UiWakeCallback>>,
    origin: Mutex<AgentOrigin>,
    policy: Mutex<AgentPolicy>,
    next_tx: AtomicU64,
}

impl StudioControlBus {
    pub fn new(aisle_root: PathBuf) -> Self {
        Self {
            shell: Mutex::new(ShellStore::default()),
            robot: Mutex::new(RobotStore::default()),
            scene: Mutex::new(SceneStore::new(aisle_root.clone())),
            survey: Mutex::new(SurveyStore::new(aisle_root.clone())),
            task: Mutex::new(TaskStore::new(aisle_root.clone())),
            run: Mutex::new(RunStore::new(aisle_root.clone())),
            evidence: Mutex::new(EvidenceStore::new(aisle_root.clone())),
            aisle_root,
            pending_invalidation: Mutex::new(None),
            ui_wake: Mutex::new(None),
            origin: Mutex::new(AgentOrigin {
                runtime: RuntimeKind::Codex,
                model: "gpt-5.4".into(),
                session_id: "studio-default".into(),
                turn_id: "turn-0".into(),
                prompt_sha256: String::new(),
            }),
            policy: Mutex::new(AgentPolicy::PreviewFirst),
            next_tx: AtomicU64::new(1),
        }
    }

    pub fn aisle_root(&self) -> &Path {
        &self.aisle_root
    }

    pub fn audit_log_path(&self) -> PathBuf {
        self.aisle_root.join("agent-audit.jsonl")
    }

    pub fn set_ui_wake(&self, cb: UiWakeCallback) {
        *self.ui_wake.lock().unwrap_or_else(|e| e.into_inner()) = Some(cb);
    }

    pub fn wake_ui(&self) {
        if let Some(cb) = self.ui_wake.lock().unwrap_or_else(|e| e.into_inner()).clone() {
            cb();
        }
    }

    pub fn set_origin(&self, origin: AgentOrigin) {
        *self.origin.lock().unwrap_or_else(|e| e.into_inner()) = origin;
    }

    pub fn set_policy(&self, policy: AgentPolicy) {
        *self.policy.lock().unwrap_or_else(|e| e.into_inner()) = policy;
    }

    /// Collect all authoritative host-side tool specs across all 7 lifted stores.
    pub fn build_registry(&self) -> ToolRegistry {
        let mut reg = ToolRegistry::default();
        for spec in self.shell.lock().unwrap_or_else(|e| e.into_inner()).tool_specs() {
            reg.register(spec);
        }
        for spec in self.robot.lock().unwrap_or_else(|e| e.into_inner()).tool_specs() {
            reg.register(spec);
        }
        for spec in self.scene.lock().unwrap_or_else(|e| e.into_inner()).tool_specs() {
            reg.register(spec);
        }
        for spec in self.survey.lock().unwrap_or_else(|e| e.into_inner()).tool_specs() {
            reg.register(spec);
        }
        for spec in self.task.lock().unwrap_or_else(|e| e.into_inner()).tool_specs() {
            reg.register(spec);
        }
        for spec in self.run.lock().unwrap_or_else(|e| e.into_inner()).tool_specs() {
            reg.register(spec);
        }
        for spec in self.evidence.lock().unwrap_or_else(|e| e.into_inner()).tool_specs() {
            reg.register(spec);
        }
        reg
    }

    /// Construct a fully configured `HostSecurityDispatcher` backed by this `StudioControlBus`,
    /// with owner-only `agent-audit.jsonl` provenance logging and UI wakeup on approval requests.
    pub fn build_dispatcher(
        bus: Arc<Self>,
        policy: AgentPolicy,
    ) -> Arc<HostSecurityDispatcher> {
        bus.set_policy(policy);
        let reg = bus.build_registry();
        let dispatcher = Arc::new(HostSecurityDispatcher::new(
            reg,
            policy,
            Arc::clone(&bus) as Arc<dyn ToolHandler>,
        ));
        dispatcher.set_audit_path(Some(bus.audit_log_path()));
        let wake_bus = Arc::clone(&bus);
        let hook: ApprovalHook = Arc::new(move |_pending, _spec| {
            wake_bus.record_invalidation(UiInvalidation {
                pages: vec!["shell".into()],
                refresh_pipeline_badges: true,
                refresh_viewport: false,
            });
        });
        dispatcher.set_approval_hook(hook);
        dispatcher
    }

    pub fn record_invalidation(&self, inv: UiInvalidation) {
        {
            let mut slot = self
                .pending_invalidation
                .lock()
                .unwrap_or_else(|e| e.into_inner());
            if let Some(existing) = slot.as_mut() {
                for p in inv.pages {
                    if !existing.pages.contains(&p) {
                        existing.pages.push(p);
                    }
                }
                existing.refresh_pipeline_badges |= inv.refresh_pipeline_badges;
                existing.refresh_viewport |= inv.refresh_viewport;
            } else {
                *slot = Some(inv);
            }
        }
        self.wake_ui();
    }

    pub fn take_invalidation(&self) -> Option<UiInvalidation> {
        self.pending_invalidation
            .lock()
            .unwrap_or_else(|e| e.into_inner())
            .take()
    }

    /// Aggregated workflow snapshot used both by `shell.get_workflow_state` and
    /// host-provisioned per-turn `TrustedGuidance` (ADR 0003 D2.4).
    pub fn workflow_snapshot(&self) -> Value {
        let shell = self.shell.lock().unwrap_or_else(|e| e.into_inner());
        let robot = self.robot.lock().unwrap_or_else(|e| e.into_inner());
        let scene = self.scene.lock().unwrap_or_else(|e| e.into_inner());
        let survey = self.survey.lock().unwrap_or_else(|e| e.into_inner());
        let task = self.task.lock().unwrap_or_else(|e| e.into_inner());
        let run = self.run.lock().unwrap_or_else(|e| e.into_inner());
        let evidence = self.evidence.lock().unwrap_or_else(|e| e.into_inner());

        let scene_snap = scene.snapshot();
        let issue_count = scene_snap["issue_count"].as_u64().unwrap_or(0);
        let scene_rev = scene.scene().revision;
        let scene_status = if issue_count > 0 {
            "warning"
        } else if scene_rev > 0 {
            "ready"
        } else {
            "unassigned"
        };
        let task_ready = task.prepared_controller_ready();
        let trial_count = evidence.trials.len();

        json!({
            "active_page": shell.active_page,
            "active_sub_mode": shell.active_sub_mode,
            "external_mcp_active": shell.external_mcp_active,
            "mission_recipe": {
                "robot": robot.robot,
                "scene_name": scene.scene().name,
                "scene_revision": scene_rev,
                "bound_task_sha": task.bound_task_sha,
                "controller_ready": task_ready,
                "trial_count": trial_count,
            },
            "workflow_readiness": {
                "robot": "ready",
                "scene": scene_status,
                "task": if task_ready { "ready" } else { "next" },
                "run": if run.sim_running { "running" } else if task_ready { "next" } else { "waiting" },
                "evidence": if trial_count > 0 { "ready" } else { "waiting" },
            },
            "state_revs": {
                "shell": shell.state_rev(),
                "robot": robot.state_rev(),
                "scene": scene.state_rev(),
                "survey": survey.state_rev(),
                "task": task.state_rev(),
                "run": run.state_rev(),
                "evidence": evidence.state_rev(),
            },
            "selected_object_id": scene_snap["selected_id"],
            "scene_instance_count": scene_snap["instance_count"],
            "scene_issue_count": issue_count,
            "pending_previews": scene_snap["staged_previews"],
            "pending_questions": shell.pending_questions,
            "running_jobs": {
                "simulation": run.sim_running,
                "batches": run.batches.len(),
            },
        })
    }

    /// Format concise host-owned `TrustedGuidance` prefix attached to every agent turn (ADR 0003 D2.4).
    pub fn trusted_guidance_prompt(&self) -> String {
        let snap = self.workflow_snapshot();
        format!(
            "[AISLE Studio Live Context — Host TrustedGuidance]\n{}\n",
            serde_json::to_string_pretty(&snap).unwrap_or_else(|_| "{}".into())
        )
    }

    /// Persist canonical session transcript + rolling summary in owner-only `0600` JSON (ADR 0003 D3.2).
    pub fn save_session_transcript(&self, record: &AgentSessionRecord) -> std::io::Result<PathBuf> {
        let safe_id: String = record
            .session_id
            .chars()
            .map(|c| if c.is_ascii_alphanumeric() || c == '-' || c == '_' { c } else { '_' })
            .collect();
        let path = self
            .aisle_root
            .join("agent-sessions")
            .join(format!("{safe_id}.json"));
        let bytes = serde_json::to_vec_pretty(record).map_err(std::io::Error::other)?;
        write_owner_only_file(&path, &bytes)?;
        Ok(path)
    }

    pub fn load_session_transcript(&self, session_id: &str) -> Option<AgentSessionRecord> {
        let safe_id: String = session_id
            .chars()
            .map(|c| if c.is_ascii_alphanumeric() || c == '-' || c == '_' { c } else { '_' })
            .collect();
        let path = self
            .aisle_root
            .join("agent-sessions")
            .join(format!("{safe_id}.json"));
        let bytes = std::fs::read(path).ok()?;
        serde_json::from_slice(&bytes).ok()
    }
}

impl ToolHandler for StudioControlBus {
    fn execute(
        &self,
        spec: &ToolSpec,
        arguments: &Value,
        expected_state_rev: Option<u64>,
    ) -> Result<(Value, u64), AgentError> {
        let tx_num = self.next_tx.fetch_add(1, Ordering::Relaxed);
        let policy = *self.policy.lock().unwrap_or_else(|e| e.into_inner());
        let mode = match policy {
            AgentPolicy::AutoApplyWithUndo => ApplyMode::AutoCommitWithUndo,
            _ => ApplyMode::AutoCommitWithUndo,
        };
        let origin = self.origin.lock().unwrap_or_else(|e| e.into_inner()).clone();
        let cmd = AgentCommand {
            tx_id: format!("tx-{tx_num:06}"),
            target_page: spec.target_page.clone(),
            op: spec.name.clone(),
            args: arguments.clone(),
            mode,
            expected_state_rev: expected_state_rev
                .or_else(|| arguments.get("expected_state_rev").and_then(Value::as_u64)),
            provenance: origin,
        };

        // Special cross-store operations
        if cmd.op == "shell.get_workflow_state" {
            let rev = self.current_state_rev("shell");
            return Ok((self.workflow_snapshot(), rev));
        }
        if cmd.op == "shell.stop_all" {
            self.run.lock().unwrap_or_else(|e| e.into_inner()).stop_all_runs();
            let res = self
                .shell
                .lock()
                .unwrap_or_else(|e| e.into_inner())
                .execute_command(&cmd)?;
            self.record_invalidation(UiInvalidation {
                pages: vec!["shell".into(), "aisle_run".into()],
                refresh_pipeline_badges: true,
                refresh_viewport: false,
            });
            return Ok((res.payload, res.state_rev));
        }

        let res = match spec.target_page.as_str() {
            "shell" => self
                .shell
                .lock()
                .unwrap_or_else(|e| e.into_inner())
                .execute_command(&cmd)?,
            "robot" => {
                let res = self
                    .robot
                    .lock()
                    .unwrap_or_else(|e| e.into_inner())
                    .execute_command(&cmd)?;
                if cmd.op == "robot.select" {
                    let (robot_name, reach_m) = {
                        let r = self.robot.lock().unwrap_or_else(|e| e.into_inner());
                        (r.robot.clone(), r.reach_m())
                    };
                    self.scene
                        .lock()
                        .unwrap_or_else(|e| e.into_inner())
                        .set_robot_reach_m(reach_m);
                    self.task
                        .lock()
                        .unwrap_or_else(|e| e.into_inner())
                        .set_robot(&robot_name);
                }
                res
            }
            "scene" => self
                .scene
                .lock()
                .unwrap_or_else(|e| e.into_inner())
                .execute_command(&cmd)?,
            "survey" => {
                let res = self
                    .survey
                    .lock()
                    .unwrap_or_else(|e| e.into_inner())
                    .execute_command(&cmd)?;
                if cmd.op == "survey.commit_asset_revision" {
                    self.scene
                        .lock()
                        .unwrap_or_else(|e| e.into_inner())
                        .reload_catalog();
                }
                res
            }
            "task" => self
                .task
                .lock()
                .unwrap_or_else(|e| e.into_inner())
                .execute_command(&cmd)?,
            "run" => self
                .run
                .lock()
                .unwrap_or_else(|e| e.into_inner())
                .execute_command(&cmd)?,
            "evidence" => {
                let res = self
                    .evidence
                    .lock()
                    .unwrap_or_else(|e| e.into_inner())
                    .execute_command(&cmd)?;
                if cmd.op == "evidence.open_in_scene_editor" {
                    let pin = self
                        .evidence
                        .lock()
                        .unwrap_or_else(|e| e.into_inner())
                        .pending_open_scene
                        .take();
                    if let Some(pin) = pin {
                        let _ = self
                            .scene
                            .lock()
                            .unwrap_or_else(|e| e.into_inner())
                            .open_scene_revision(&pin);
                    }
                    self.shell
                        .lock()
                        .unwrap_or_else(|e| e.into_inner())
                        .sync_from_ui("aisle_scene", "composer_mode");
                }
                res
            }
            other => return Err(AgentError::UnknownTool(format!("unknown target_page `{other}`"))),
        };

        if !res.invalidation.pages.is_empty()
            || res.invalidation.refresh_pipeline_badges
            || res.invalidation.refresh_viewport
        {
            self.record_invalidation(res.invalidation);
        }
        Ok((res.payload, res.state_rev))
    }

    fn current_state_rev(&self, target_page: &str) -> u64 {
        match target_page {
            "shell" => self.shell.lock().unwrap_or_else(|e| e.into_inner()).state_rev(),
            "robot" => self.robot.lock().unwrap_or_else(|e| e.into_inner()).state_rev(),
            "scene" => self.scene.lock().unwrap_or_else(|e| e.into_inner()).state_rev(),
            "survey" => self.survey.lock().unwrap_or_else(|e| e.into_inner()).state_rev(),
            "task" => self.task.lock().unwrap_or_else(|e| e.into_inner()).state_rev(),
            "run" => self.run.lock().unwrap_or_else(|e| e.into_inner()).state_rev(),
            "evidence" => self
                .evidence
                .lock()
                .unwrap_or_else(|e| e.into_inner())
                .state_rev(),
            _ => 1,
        }
    }
}
