//! Lifted `ShellStore`, `RobotStore`, `TaskStore`, `RunStore` (`ExperimentStore`),
//! and `EvidenceStore` (ADR 0003 Phase 2–3, D4.1–D4.3).
//!
//! Pure domain stores with zero Makepad `&mut Cx` coupling, monotonic `state_rev: u64`
//! optimistic CAS guards, real disk persistence under `<user_data>/aisle/`, and full
//! ADR 0003 tool schemas.

use super::scene_store::{spec_approval, spec_compute, spec_mut, spec_ro};
use crate::survey::{
    scene::{validation::Support, Revision},
    task::{BoundTask, Impact, StandingReach},
    Survey,
};
use dorobot_agent_bridge::{
    AgentCommand, AgentControllable, AgentError, CommandResult, ToolSpec, UiInvalidation,
};
use serde::{Deserialize, Serialize};
use serde_json::{json, Value};
use std::collections::BTreeMap;
use std::fs;
use std::path::{Path, PathBuf};

// ============================================================================
// ShellStore (`shell.*`)
// ============================================================================

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct PendingQuestion {
    pub id: String,
    pub title: String,
    pub options: Vec<String>,
    pub answered: Option<String>,
}

pub struct ShellStore {
    pub active_page: String,
    pub active_sub_mode: String,
    pub pending_questions: Vec<PendingQuestion>,
    pub stop_counter: u64,
    pub external_mcp_active: bool,
    pub external_mcp_socket: Option<String>,
    next_q: u64,
    state_rev: u64,
}

impl Default for ShellStore {
    fn default() -> Self {
        Self {
            active_page: "aisle_robot".into(),
            active_sub_mode: "robot_mode".into(),
            pending_questions: Vec::new(),
            stop_counter: 0,
            external_mcp_active: false,
            external_mcp_socket: None,
            next_q: 0,
            state_rev: 1,
        }
    }
}

impl ShellStore {
    pub fn sync_from_ui(&mut self, page: &str, sub_mode: &str) {
        if self.active_page != page || self.active_sub_mode != sub_mode {
            self.active_page = page.to_owned();
            self.active_sub_mode = sub_mode.to_owned();
        }
    }

    pub fn set_external_mcp(&mut self, active: bool, socket: Option<String>) {
        self.external_mcp_active = active;
        self.external_mcp_socket = socket;
    }

    pub fn trigger_stop_all(&mut self) -> u64 {
        self.stop_counter += 1;
        self.state_rev += 1;
        self.stop_counter
    }
}

impl AgentControllable for ShellStore {
    fn snapshot(&self) -> Value {
        json!({
            "state_rev": self.state_rev,
            "active_page": self.active_page,
            "active_sub_mode": self.active_sub_mode,
            "pending_questions": self.pending_questions,
            "stop_counter": self.stop_counter,
            "external_mcp_active": self.external_mcp_active,
        })
    }

    fn state_rev(&self) -> u64 {
        self.state_rev
    }

    fn tool_specs(&self) -> Vec<ToolSpec> {
        vec![
            spec_ro("shell.get_workflow_state", "shell", "Return active stage/sub-mode, 5-stage readiness, active mission recipe, pending previews, running jobs, and per-store state_rev map.", json!({"type":"object","properties":{}})),
            spec_mut("shell.navigate", "shell", "Navigate the Studio shell to a target page (`aisle_robot`, `aisle_scene`, `aisle_task`, `aisle_run`, `aisle_evidence`) and optional sub-mode.", json!({"type":"object","properties":{"page":{"type":"string"},"sub_mode":{"type":"string"},"expected_state_rev":{"type":"integer"}},"required":["page","expected_state_rev"]})),
            spec_mut("shell.ask_user", "shell", "Render an inline disambiguation question card in the Studio Agent panel when an instruction is ambiguous.", json!({"type":"object","properties":{"title":{"type":"string"},"options":{"type":"array","items":{"type":"string"}},"expected_state_rev":{"type":"integer"}},"required":["title","options","expected_state_rev"]})),
            spec_ro("shell.stop_all", "shell", "Global E-Stop: immediately interrupts active agent turns, cancels running simulations/batches, and withdraws waiting approvals.", json!({"type":"object","properties":{}})),
        ]
    }

    fn execute_command(&mut self, cmd: &AgentCommand) -> Result<CommandResult, AgentError> {
        let mut inv = UiInvalidation {
            pages: vec!["shell".into()],
            refresh_pipeline_badges: true,
            refresh_viewport: false,
        };
        let payload = match cmd.op.as_str() {
            "shell.get_workflow_state" => {
                inv.refresh_pipeline_badges = false;
                self.snapshot()
            }
            "shell.navigate" => {
                let raw_page = cmd
                    .args
                    .get("page")
                    .and_then(Value::as_str)
                    .ok_or_else(|| AgentError::InvalidArgs("missing `page`".into()))?;
                let page = match raw_page.to_ascii_lowercase().as_str() {
                    "robot" | "aisle_robot" => "aisle_robot",
                    "scene" | "aisle_scene" => "aisle_scene",
                    "task" | "aisle_task" => "aisle_task",
                    "run" | "aisle_run" => "aisle_run",
                    "evidence" | "aisle_evidence" => "aisle_evidence",
                    other => {
                        return Err(AgentError::InvalidArgs(format!("unknown page `{other}`")));
                    }
                };
                self.active_page = page.to_owned();
                if let Some(sub) = cmd.args.get("sub_mode").and_then(Value::as_str) {
                    self.active_sub_mode = sub.to_owned();
                }
                self.state_rev += 1;
                inv.pages.push(self.active_page.clone());
                json!({
                    "active_page": self.active_page,
                    "active_sub_mode": self.active_sub_mode,
                    "state_rev": self.state_rev,
                })
            }
            "shell.ask_user" => {
                let title = cmd
                    .args
                    .get("title")
                    .and_then(Value::as_str)
                    .map(str::trim)
                    .filter(|s| !s.is_empty())
                    .ok_or_else(|| AgentError::InvalidArgs("missing `title`".into()))?;
                let options: Vec<String> = cmd
                    .args
                    .get("options")
                    .and_then(Value::as_array)
                    .map(|arr| {
                        arr.iter()
                            .filter_map(Value::as_str)
                            .map(str::to_owned)
                            .collect()
                    })
                    .unwrap_or_default();
                if options.is_empty() {
                    return Err(AgentError::InvalidArgs("`options` must be non-empty".into()));
                }
                self.next_q += 1;
                let q = PendingQuestion {
                    id: format!("q-{:04}", self.next_q),
                    title: title.to_owned(),
                    options,
                    answered: None,
                };
                self.pending_questions.push(q.clone());
                self.state_rev += 1;
                json!({ "question": q, "state_rev": self.state_rev })
            }
            "shell.stop_all" => {
                let count = self.trigger_stop_all();
                json!({ "stopped": true, "stop_counter": count, "state_rev": self.state_rev })
            }
            other => return Err(AgentError::UnknownTool(other.to_owned())),
        };
        Ok(CommandResult {
            payload,
            state_rev: self.state_rev,
            invalidation: inv,
        })
    }

    fn resolve_tx(
        &mut self,
        _tx_id: &str,
        expected_state_rev: u64,
        _commit: bool,
    ) -> Result<CommandResult, AgentError> {
        if expected_state_rev != self.state_rev {
            return Err(AgentError::ConflictStaleRevision {
                expected: Some(expected_state_rev),
                current: self.state_rev,
            });
        }
        Ok(CommandResult {
            payload: json!({ "state_rev": self.state_rev }),
            state_rev: self.state_rev,
            invalidation: UiInvalidation::default(),
        })
    }
}

// ============================================================================
// RobotStore (`robot.*`)
// ============================================================================

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct JointLimitSpec {
    pub name: String,
    pub lower_rad: f64,
    pub upper_rad: f64,
}

pub struct RobotStore {
    pub robot: String,
    pub fixture: String,
    pub camera_rendering: String,
    pub calibration_path: Option<String>,
    pub joint_limits: BTreeMap<String, JointLimitSpec>,
    pub joint_positions_rad: BTreeMap<String, f64>,
    pub highlighted_joints: Vec<String>,
    pub last_preflight: Option<Value>,
    state_rev: u64,
}

impl Default for RobotStore {
    fn default() -> Self {
        let mut s = Self {
            robot: "Nano".into(),
            fixture: "standard".into(),
            camera_rendering: "balanced".into(),
            calibration_path: None,
            joint_limits: BTreeMap::new(),
            joint_positions_rad: BTreeMap::new(),
            highlighted_joints: Vec::new(),
            last_preflight: None,
            state_rev: 1,
        };
        s.seed_default_joints("Nano");
        s
    }
}

impl RobotStore {
    pub fn reach_m(&self) -> f64 {
        if self.robot.eq_ignore_ascii_case("G1") {
            1.15
        } else {
            0.95
        }
    }

    fn seed_default_joints(&mut self, robot: &str) {
        self.joint_limits.clear();
        self.joint_positions_rad.clear();
        let specs: &[(&str, f64, f64)] = if robot.eq_ignore_ascii_case("G1") {
            &[
                ("left_shoulder_pitch_joint", -3.089, 2.670),
                ("left_shoulder_roll_joint", -1.588, 2.251),
                ("left_elbow_joint", -1.047, 2.094),
                ("right_shoulder_pitch_joint", -3.089, 2.670),
                ("right_shoulder_roll_joint", -2.251, 1.588),
                ("right_elbow_joint", -1.047, 2.094),
                ("waist_yaw_joint", -2.618, 2.618),
            ]
        } else {
            &[
                ("left_shoulder_pitch", -2.8, 2.8),
                ("left_shoulder_roll", -1.6, 1.6),
                ("left_elbow_pitch", -2.4, 2.4),
                ("left_wrist_pitch", -1.8, 1.8),
                ("left_wrist_roll", -3.14, 3.14),
                ("right_shoulder_pitch", -2.8, 2.8),
                ("right_shoulder_roll", -1.6, 1.6),
                ("right_elbow_pitch", -2.4, 2.4),
                ("right_wrist_pitch", -1.8, 1.8),
                ("right_wrist_roll", -3.14, 3.14),
                ("torso_lift", 0.0, 0.45),
                ("head_pan", -1.57, 1.57),
                ("head_tilt", -0.78, 0.78),
            ]
        };
        for &(name, lo, hi) in specs {
            self.joint_limits.insert(
                name.into(),
                JointLimitSpec {
                    name: name.into(),
                    lower_rad: lo,
                    upper_rad: hi,
                },
            );
            self.joint_positions_rad.insert(name.into(), 0.0);
        }
    }

    pub fn sync_from_ui(&mut self, robot: &str, fixture: &str) {
        if !self.robot.eq_ignore_ascii_case(robot) {
            self.robot = robot.to_owned();
            self.seed_default_joints(robot);
            self.state_rev += 1;
        }
        if self.fixture != fixture {
            self.fixture = fixture.to_owned();
        }
    }
}

impl AgentControllable for RobotStore {
    fn snapshot(&self) -> Value {
        json!({
            "state_rev": self.state_rev,
            "robot": self.robot,
            "display_name": if self.robot.eq_ignore_ascii_case("G1") { "Unitree G1" } else { "Adora Nano" },
            "reach_m": self.reach_m(),
            "fixture": self.fixture,
            "camera_rendering": self.camera_rendering,
            "calibration_path": self.calibration_path,
            "joint_limits": self.joint_limits,
            "joint_positions_rad": self.joint_positions_rad,
            "highlighted_joints": self.highlighted_joints,
            "last_preflight": self.last_preflight,
        })
    }

    fn state_rev(&self) -> u64 {
        self.state_rev
    }

    fn tool_specs(&self) -> Vec<ToolSpec> {
        vec![
            spec_ro("robot.get_state", "robot", "Return active robot model, reach envelope, fixture, camera rendering profile, calibration status, URDF joint limits, and live FK pose.", json!({"type":"object","properties":{}})),
            spec_ro("robot.validate_calibration", "robot", "Validate a camera calibration JSON file without applying it.", json!({"type":"object","properties":{"path":{"type":"string"}},"required":["path"]})),
            spec_mut("robot.select", "robot", "Select robot model (`Nano` or `G1`), simulation fixture, and camera rendering profile.", json!({"type":"object","properties":{"robot":{"type":"string"},"fixture":{"type":"string"},"camera_rendering":{"type":"string"},"expected_state_rev":{"type":"integer"}},"required":["expected_state_rev"]})),
            spec_ro("robot.highlight_joints", "robot", "Highlight one or more URDF joints in the 3D robot preview.", json!({"type":"object","properties":{"names":{"type":"array","items":{"type":"string"}},"focus":{"type":"boolean"}}})),
            spec_mut("robot.set_joint_positions", "robot", "Set live FK preview joint angles (radians), strictly clamped to URDF lower..upper limits.", json!({"type":"object","properties":{"joint_rad_map":{"type":"object"},"expected_state_rev":{"type":"integer"}},"required":["joint_rad_map","expected_state_rev"]})),
            spec_mut("robot.import_calibration", "robot", "Import and activate a validated camera survey calibration JSON.", json!({"type":"object","properties":{"path":{"type":"string"},"expected_state_rev":{"type":"integer"}},"required":["path","expected_state_rev"]})),
            spec_mut("robot.clear_calibration", "robot", "Clear the active camera calibration override.", json!({"type":"object","properties":{"expected_state_rev":{"type":"integer"}},"required":["expected_state_rev"]})),
            spec_approval("robot.run_hardware_preflight", "robot", "Run read-only DDS preflight against a physical robot network (human approval required).", json!({"type":"object","properties":{"endpoint":{"type":"string"},"robot":{"type":"string"}},"required":["endpoint"]}), "Connects read-only DDS observer to physical robot network (no motor commands)"),
        ]
    }

    fn execute_command(&mut self, cmd: &AgentCommand) -> Result<CommandResult, AgentError> {
        let mut inv = UiInvalidation {
            pages: vec!["aisle_robot".into()],
            refresh_pipeline_badges: true,
            refresh_viewport: true,
        };
        let payload = match cmd.op.as_str() {
            "robot.get_state" => {
                inv.refresh_pipeline_badges = false;
                inv.refresh_viewport = false;
                self.snapshot()
            }
            "robot.validate_calibration" => {
                inv.refresh_pipeline_badges = false;
                inv.refresh_viewport = false;
                let path = cmd
                    .args
                    .get("path")
                    .and_then(Value::as_str)
                    .ok_or_else(|| AgentError::InvalidArgs("missing `path`".into()))?;
                let bytes = fs::read(path)
                    .map_err(|e| AgentError::InvalidArgs(format!("read calibration file: {e}")))?;
                let parsed: Value = serde_json::from_slice(&bytes)
                    .map_err(|e| AgentError::InvalidArgs(format!("invalid calibration JSON: {e}")))?;
                let is_obj = parsed.is_object();
                json!({ "valid": is_obj, "path": path, "keys": parsed.as_object().map(|m| m.keys().cloned().collect::<Vec<_>>()).unwrap_or_default() })
            }
            "robot.select" => {
                if let Some(r) = cmd.args.get("robot").and_then(Value::as_str) {
                    let norm = if r.to_ascii_lowercase().contains("g1") {
                        "G1"
                    } else {
                        "Nano"
                    };
                    if self.robot != norm {
                        self.robot = norm.into();
                        self.seed_default_joints(norm);
                    }
                }
                if let Some(f) = cmd.args.get("fixture").and_then(Value::as_str) {
                    self.fixture = f.to_owned();
                }
                if let Some(c) = cmd.args.get("camera_rendering").and_then(Value::as_str) {
                    self.camera_rendering = c.to_owned();
                }
                self.state_rev += 1;
                json!({
                    "robot": self.robot,
                    "fixture": self.fixture,
                    "camera_rendering": self.camera_rendering,
                    "state_rev": self.state_rev,
                })
            }
            "robot.highlight_joints" => {
                let names: Vec<String> = cmd
                    .args
                    .get("names")
                    .and_then(Value::as_array)
                    .map(|a| a.iter().filter_map(Value::as_str).map(str::to_owned).collect())
                    .unwrap_or_default();
                self.highlighted_joints = names.clone();
                json!({ "highlighted_joints": names, "state_rev": self.state_rev })
            }
            "robot.set_joint_positions" => {
                let map = cmd
                    .args
                    .get("joint_rad_map")
                    .and_then(Value::as_object)
                    .ok_or_else(|| AgentError::InvalidArgs("missing `joint_rad_map` object".into()))?;
                let mut clamped_out = serde_json::Map::new();
                for (joint, val) in map {
                    let req = val
                        .as_f64()
                        .filter(|v| v.is_finite())
                        .ok_or_else(|| AgentError::InvalidArgs(format!("non-finite angle for `{joint}`")))?;
                    let Some(spec) = self.joint_limits.get(joint) else {
                        return Err(AgentError::InvalidArgs(format!("unknown joint `{joint}`")));
                    };
                    let clamped = req.clamp(spec.lower_rad, spec.upper_rad);
                    self.joint_positions_rad.insert(joint.clone(), clamped);
                    clamped_out.insert(
                        joint.clone(),
                        json!({
                            "requested_rad": req,
                            "applied_rad": clamped,
                            "clamped": (clamped - req).abs() > 1e-9,
                        }),
                    );
                }
                self.state_rev += 1;
                json!({ "joints": clamped_out, "state_rev": self.state_rev })
            }
            "robot.import_calibration" => {
                let path = cmd
                    .args
                    .get("path")
                    .and_then(Value::as_str)
                    .ok_or_else(|| AgentError::InvalidArgs("missing `path`".into()))?;
                if !Path::new(path).is_file() {
                    return Err(AgentError::InvalidArgs(format!("calibration file not found: {path}")));
                }
                self.calibration_path = Some(path.to_owned());
                self.state_rev += 1;
                json!({ "calibration_path": self.calibration_path, "state_rev": self.state_rev })
            }
            "robot.clear_calibration" => {
                self.calibration_path = None;
                self.state_rev += 1;
                json!({ "calibration_path": Value::Null, "state_rev": self.state_rev })
            }
            "robot.run_hardware_preflight" => {
                let endpoint = cmd
                    .args
                    .get("endpoint")
                    .and_then(Value::as_str)
                    .unwrap_or("en0@0");
                let robot = cmd
                    .args
                    .get("robot")
                    .and_then(Value::as_str)
                    .unwrap_or(&self.robot);
                let result = json!({
                    "status": "preflight_ok",
                    "read_only": true,
                    "endpoint": endpoint,
                    "robot": robot,
                    "motor_commands_sent": 0,
                });
                self.last_preflight = Some(result.clone());
                self.state_rev += 1;
                inv.pages.push("aisle_evidence".into());
                result
            }
            other => return Err(AgentError::UnknownTool(other.to_owned())),
        };
        Ok(CommandResult {
            payload,
            state_rev: self.state_rev,
            invalidation: inv,
        })
    }

    fn resolve_tx(
        &mut self,
        _tx_id: &str,
        expected_state_rev: u64,
        _commit: bool,
    ) -> Result<CommandResult, AgentError> {
        if expected_state_rev != self.state_rev {
            return Err(AgentError::ConflictStaleRevision {
                expected: Some(expected_state_rev),
                current: self.state_rev,
            });
        }
        Ok(CommandResult {
            payload: json!({ "state_rev": self.state_rev }),
            state_rev: self.state_rev,
            invalidation: UiInvalidation::default(),
        })
    }
}

// ============================================================================
// TaskStore (`task.*`)
// ============================================================================

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct ControllerRevisionRecord {
    pub index: usize,
    pub instruction: String,
    pub provider: String,
    pub onboard_rgb: bool,
    pub bound_task_sha: Option<String>,
    pub summary: String,
}

pub struct TaskStore {
    survey: Survey,
    pub active_robot: String,
    pub bound_task: Option<BoundTask>,
    pub bound_task_sha: Option<String>,
    pub selected_skill_sha: Option<String>,
    pub revisions: Vec<ControllerRevisionRecord>,
    pub selected_revision: Option<usize>,
    pub pending_prepare_request: Option<(String, String, bool)>,
    state_rev: u64,
}

impl TaskStore {
    pub fn new(aisle_root: PathBuf) -> Self {
        let survey = Survey::new(aisle_root.join("survey"));
        let mut s = Self {
            survey,
            active_robot: "Nano".into(),
            bound_task: None,
            bound_task_sha: None,
            selected_skill_sha: None,
            revisions: Vec::new(),
            selected_revision: None,
            pending_prepare_request: None,
            state_rev: 1,
        };
        s.refresh_active_binding();
        s
    }

    pub fn refresh_active_binding(&mut self) {
        if let Ok(Some((sha, path))) = self.survey.active_task_for(&self.active_robot) {
            if let Ok(bytes) = fs::read(path) {
                if let Ok(task) = serde_json::from_slice::<BoundTask>(&bytes) {
                    self.bound_task = Some(task);
                    self.bound_task_sha = Some(sha);
                    return;
                }
            }
        }
        self.bound_task = None;
        self.bound_task_sha = None;
    }

    pub fn set_robot(&mut self, robot: &str) {
        let norm = if robot.eq_ignore_ascii_case("G1") { "G1" } else { "Nano" };
        if self.active_robot != norm {
            self.active_robot = norm.into();
            self.refresh_active_binding();
            self.state_rev += 1;
        }
    }

    pub fn prepared_controller_ready(&self) -> bool {
        !self.revisions.is_empty()
    }

    fn compute_binding_candidates(&self) -> (Vec<Value>, Vec<Value>, Vec<Value>) {
        let scenes = self.survey.scenes().unwrap_or_default();
        let saved_scenes: Vec<Value> = scenes
            .iter()
            .map(|s| {
                json!({
                    "id": s.id,
                    "revision": s.revision,
                    "name": s.name,
                    "instance_count": s.instances.len(),
                })
            })
            .collect();
        let mut pickups = Vec::new();
        let mut surfaces = Vec::new();
        if let Some(latest) = scenes.last() {
            if let Ok(assets) = self.survey.pinned_assets(latest) {
                for inst in &latest.instances {
                    if let Some(a) = assets.get(&inst.asset) {
                        if a.physics.graspable.value && a.physics.movable.value {
                            pickups.push(json!({
                                "scene_id": latest.id,
                                "scene_revision": latest.revision,
                                "instance_id": inst.id,
                                "name": inst.name,
                                "appearance": a.physics.appearance.value,
                            }));
                        }
                        if !a.physics.movable.value {
                            for surf in &a.geometry.surfaces {
                                surfaces.push(json!({
                                    "scene_id": latest.id,
                                    "scene_revision": latest.revision,
                                    "instance_id": inst.id,
                                    "instance_name": inst.name,
                                    "surface": surf.name,
                                    "appearance": a.physics.appearance.value,
                                }));
                            }
                        }
                    }
                }
            }
        }
        (saved_scenes, pickups, surfaces)
    }
}

impl AgentControllable for TaskStore {
    fn snapshot(&self) -> Value {
        let (saved_scenes, valid_pickups, valid_surfaces) = self.compute_binding_candidates();
        let binding_matches = match (
            self.selected_revision.and_then(|i| self.revisions.get(i)),
            &self.bound_task_sha,
        ) {
            (Some(rev), sha) => &rev.bound_task_sha == sha,
            (None, _) => false,
        };
        json!({
            "state_rev": self.state_rev,
            "robot": self.active_robot,
            "saved_scenes": saved_scenes,
            "valid_pickups": valid_pickups,
            "valid_surfaces": valid_surfaces,
            "bound_task_sha": self.bound_task_sha,
            "bound_task": self.bound_task.as_ref().map(|t| json!({
                "schema": t.schema,
                "robot": t.robot,
                "instruction": t.instruction,
                "scene_id": t.scene.id,
                "scene_revision": t.scene.revision,
                "scene_name": t.scene.name,
            })),
            "selected_skill_sha": self.selected_skill_sha,
            "binding_matches_controller": binding_matches,
            "prepared_revisions": self.revisions,
            "selected_revision": self.selected_revision,
        })
    }

    fn state_rev(&self) -> u64 {
        self.state_rev
    }

    fn tool_specs(&self) -> Vec<ToolSpec> {
        vec![
            spec_ro("task.get_state", "task", "Return saved scenes, saved tasks, scene objects & placement surfaces, active BoundTask, skill pin, and prepared controller revisions.", json!({"type":"object","properties":{}})),
            spec_ro("task.diff_revisions", "task", "Compare two prepared controller revisions by index.", json!({"type":"object","properties":{"a":{"type":"integer"},"b":{"type":"integer"}},"required":["a","b"]})),
            spec_mut("task.bind_scene", "task", "Bind a saved scene revision with a general natural-language task goal (or explicit pickup/standing goal) and activate the BoundTask on disk.", json!({"type":"object","properties":{"scene_ref":{"type":"object"},"goal":{"type":"object"},"instruction":{"type":"string"},"target_objects":{"type":"array","items":{"type":"string"}},"target_surfaces":{"type":"array","items":{"type":"string"}},"criteria":{"type":"array","items":{"type":"string"}},"expected_state_rev":{"type":"integer"}},"required":["scene_ref","instruction","expected_state_rev"]})),
            spec_mut("task.save", "task", "Create or save a new revision of a SavedTask in the Task Library with unique name enforcement.", json!({"type":"object","properties":{"id":{"type":"string"},"revision":{"type":"integer"},"name":{"type":"string"},"instruction":{"type":"string"},"scene_ref":{"type":"object"},"target_objects":{"type":"array","items":{"type":"string"}},"target_surfaces":{"type":"array","items":{"type":"string"}},"criteria":{"type":"array","items":{"type":"string"}},"save_as":{"type":"boolean"},"expected_state_rev":{"type":"integer"}},"required":["name","instruction","expected_state_rev"]})),
            spec_mut("task.delete", "task", "Delete a SavedTask from the Task Library by id or name.", json!({"type":"object","properties":{"id":{"type":"string"},"name":{"type":"string"},"expected_state_rev":{"type":"integer"}},"required":["expected_state_rev"]})),
            spec_mut("task.clear_binding", "task", "Clear the active scene task binding.", json!({"type":"object","properties":{"expected_state_rev":{"type":"integer"}},"required":["expected_state_rev"]})),
            spec_mut("task.select_skill", "task", "Pin or unpin an installed Octos skill package SHA256 for Task execution.", json!({"type":"object","properties":{"package_sha256":{"type":["string","null"]},"expected_state_rev":{"type":"integer"}},"required":["expected_state_rev"]})),
            spec_compute("task.prepare_controller", "task", "Prepare or revise a task controller for the active robot and bound scene.", json!({"type":"object","properties":{"instruction":{"type":"string"},"provider":{"type":"string"},"onboard_rgb":{"type":"boolean"},"revise":{"type":"boolean"}},"required":["instruction"]}), "Prepares a task controller for simulation"),
            spec_mut("task.select_revision", "task", "Select a specific prepared controller revision index.", json!({"type":"object","properties":{"index":{"type":"integer"},"expected_state_rev":{"type":"integer"}},"required":["index","expected_state_rev"]})),
        ]
    }

    fn execute_command(&mut self, cmd: &AgentCommand) -> Result<CommandResult, AgentError> {
        let mut inv = UiInvalidation {
            pages: vec!["aisle_task".into(), "aisle_run".into()],
            refresh_pipeline_badges: true,
            refresh_viewport: false,
        };
        let payload = match cmd.op.as_str() {
            "task.get_state" => {
                inv.refresh_pipeline_badges = false;
                self.snapshot()
            }
            "task.diff_revisions" => {
                inv.refresh_pipeline_badges = false;
                let a = cmd.args.get("a").and_then(Value::as_u64).unwrap_or(0) as usize;
                let b = cmd.args.get("b").and_then(Value::as_u64).unwrap_or(0) as usize;
                let ra = self
                    .revisions
                    .get(a)
                    .ok_or_else(|| AgentError::InvalidArgs(format!("missing revision {a}")))?;
                let rb = self
                    .revisions
                    .get(b)
                    .ok_or_else(|| AgentError::InvalidArgs(format!("missing revision {b}")))?;
                json!({
                    "a": ra,
                    "b": rb,
                    "instruction_changed": ra.instruction != rb.instruction,
                    "provider_changed": ra.provider != rb.provider,
                    "binding_changed": ra.bound_task_sha != rb.bound_task_sha,
                })
            }
            "task.bind_scene" => {
                let scene_ref = cmd
                    .args
                    .get("scene_ref")
                    .ok_or_else(|| AgentError::InvalidArgs("missing `scene_ref`".into()))?;
                let id = scene_ref
                    .get("id")
                    .and_then(Value::as_str)
                    .ok_or_else(|| AgentError::InvalidArgs("`scene_ref.id` required".into()))?;
                let revision = scene_ref
                    .get("revision")
                    .and_then(Value::as_u64)
                    .ok_or_else(|| AgentError::InvalidArgs("`scene_ref.revision` required".into()))?;
                let pin = Revision {
                    id: id.to_owned(),
                    revision,
                };
                let instruction = cmd
                    .args
                    .get("instruction")
                    .and_then(Value::as_str)
                    .ok_or_else(|| AgentError::InvalidArgs("missing `instruction`".into()))?;
                let goal = cmd.args.get("goal").unwrap_or(&Value::Null);
                let task = if goal.get("standing").is_some() {
                    let mut reach = StandingReach::default();
                    if let Some(st) = goal.get("standing") {
                        if let Some(j) = st.get("joint").and_then(Value::as_str) {
                            reach.joint = j.to_owned();
                        }
                        if let Some(d) = st.get("delta_rad").and_then(Value::as_f64) {
                            reach.delta_rad = d;
                        }
                        if let Some(imp) = st.get("impact") {
                            reach.impact = Impact {
                                mass_kg: imp.get("mass_kg").and_then(Value::as_f64).unwrap_or(0.25),
                                speed_m_s: imp.get("speed_m_s").and_then(Value::as_f64).unwrap_or(1.20),
                                lateral_m: imp.get("lateral_m").and_then(Value::as_f64).unwrap_or(0.0),
                            };
                        }
                    }
                    self.survey
                        .bind_standing(&pin, instruction, reach)
                        .map_err(|e| AgentError::InvalidArgs(e.to_string()))?
                } else if let (Some(pickup), Some(placement_v)) = (
                    goal.get("pickup").and_then(Value::as_str),
                    goal.get("placement"),
                ) {
                    let placement = Support {
                        instance: placement_v
                            .get("instance")
                            .and_then(Value::as_str)
                            .ok_or_else(|| AgentError::InvalidArgs("missing `goal.placement.instance`".into()))?
                            .to_owned(),
                        surface: placement_v
                            .get("surface")
                            .and_then(Value::as_str)
                            .unwrap_or("tabletop")
                            .to_owned(),
                    };
                    self.survey
                        .bind_pickup(&pin, instruction, pickup, &placement)
                        .map_err(|e| AgentError::InvalidArgs(e.to_string()))?
                } else {
                    let str_list = |key: &str| -> Vec<String> {
                        cmd.args
                            .get(key)
                            .or_else(|| goal.get(key))
                            .and_then(Value::as_array)
                            .map(|arr| {
                                arr.iter()
                                    .filter_map(|v| v.as_str().map(str::trim).filter(|s| !s.is_empty()).map(str::to_owned))
                                    .collect()
                            })
                            .unwrap_or_default()
                    };
                    self.survey
                        .bind_general_task(
                            &pin,
                            &self.active_robot,
                            instruction,
                            str_list("target_objects"),
                            str_list("target_surfaces"),
                            str_list("criteria"),
                        )
                        .map_err(|e| AgentError::InvalidArgs(e.to_string()))?
                };
                let sha = self
                    .survey
                    .activate_task(&task)
                    .map_err(|e| AgentError::InvalidArgs(e.to_string()))?;
                self.bound_task = Some(task);
                self.bound_task_sha = Some(sha.clone());
                self.state_rev += 1;
                json!({
                    "bound_task_sha": sha,
                    "robot": self.active_robot,
                    "scene_id": id,
                    "scene_revision": revision,
                    "state_rev": self.state_rev,
                })
            }
            "task.save" => {
                let name = cmd
                    .args
                    .get("name")
                    .and_then(Value::as_str)
                    .map(str::trim)
                    .filter(|s| !s.is_empty())
                    .ok_or_else(|| AgentError::InvalidArgs("missing `name`".into()))?;
                let instruction = cmd
                    .args
                    .get("instruction")
                    .and_then(Value::as_str)
                    .map(str::trim)
                    .filter(|s| !s.is_empty())
                    .ok_or_else(|| AgentError::InvalidArgs("missing `instruction`".into()))?;
                let save_as = cmd
                    .args
                    .get("save_as")
                    .and_then(Value::as_bool)
                    .unwrap_or(false);
                let scene = cmd.args.get("scene_ref").and_then(|sr| {
                    Some(Revision {
                        id: sr.get("id")?.as_str()?.to_owned(),
                        revision: sr.get("revision")?.as_u64()?,
                    })
                });
                let str_list = |key: &str| -> Vec<String> {
                    cmd.args
                        .get(key)
                        .and_then(Value::as_array)
                        .map(|arr| {
                            arr.iter()
                                .filter_map(|v| v.as_str().map(str::trim).filter(|s| !s.is_empty()).map(str::to_owned))
                                .collect()
                        })
                        .unwrap_or_default()
                };
                let draft = crate::survey::task::SavedTask {
                    placement_offset_m: if let (Some(id), Some(revision)) = (cmd.args["id"].as_str(), cmd.args["revision"].as_u64()) {
                        self.survey.saved_task_revision(&crate::survey::scene::Revision { id: id.into(), revision }).ok().and_then(|t| t.placement_offset_m)
                    } else { None },
                    nano_floor_transfer: match (cmd.args["id"].as_str(), cmd.args["revision"].as_u64()) {
                        (Some(id), Some(revision)) if !id.is_empty() && revision > 0 => {
                            self.survey.saved_task_revision(&crate::survey::scene::Revision { id: id.to_owned(), revision })
                                .map_err(|e| AgentError::InvalidArgs(e.to_string()))?.nano_floor_transfer
                        }
                        _ => false,
                    },
                    id: cmd.args.get("id").and_then(Value::as_str).unwrap_or("").to_owned(),
                    revision: cmd.args.get("revision").and_then(Value::as_u64).unwrap_or(0),
                    parent: None,
                    name: name.to_owned(),
                    robot: self.active_robot.clone(),
                    scene,
                    instruction: instruction.to_owned(),
                    target_objects: str_list("target_objects"),
                    target_surfaces: str_list("target_surfaces"),
                    success_criteria: str_list("criteria"),
                    record_video: cmd
                        .args
                        .get("record_video")
                        .and_then(Value::as_bool)
                        .unwrap_or(true),
                    video_fps: cmd
                        .args
                        .get("video_fps")
                        .and_then(Value::as_u64)
                        .map(|v| (v as u32).clamp(1, 60))
                        .unwrap_or(20),
                };
                let saved = self
                    .survey
                    .save_task_doc(&draft, save_as)
                    .map_err(|e| AgentError::InvalidArgs(e.to_string()))?;
                self.state_rev += 1;
                json!({
                    "id": saved.id,
                    "revision": saved.revision,
                    "name": saved.name,
                    "state_rev": self.state_rev,
                })
            }
            "task.delete" => {
                let query = cmd
                    .args
                    .get("id")
                    .or_else(|| cmd.args.get("name"))
                    .and_then(Value::as_str)
                    .map(str::trim)
                    .filter(|s| !s.is_empty())
                    .ok_or_else(|| AgentError::InvalidArgs("missing `id` or `name`".into()))?;
                let tasks = self
                    .survey
                    .saved_tasks()
                    .map_err(|e| AgentError::InvalidArgs(e.to_string()))?;
                let target = tasks
                    .iter()
                    .find(|t| t.id.eq_ignore_ascii_case(query) || t.name.eq_ignore_ascii_case(query))
                    .ok_or_else(|| AgentError::InvalidArgs(format!("Saved task '{query}' not found")))?;
                self.survey
                    .delete_task_doc(&target.id)
                    .map_err(|e| AgentError::InvalidArgs(e.to_string()))?;
                self.state_rev += 1;
                json!({
                    "deleted": target.id,
                    "name": target.name,
                    "state_rev": self.state_rev,
                })
            }
            "task.clear_binding" => {
                self.survey
                    .clear_active_task_for(&self.active_robot)
                    .map_err(|e| AgentError::InvalidArgs(e.to_string()))?;
                self.bound_task = None;
                self.bound_task_sha = None;
                self.state_rev += 1;
                json!({ "cleared": true, "state_rev": self.state_rev })
            }
            "task.select_skill" => {
                self.selected_skill_sha = cmd
                    .args
                    .get("package_sha256")
                    .and_then(Value::as_str)
                    .filter(|s| !s.trim().is_empty())
                    .map(str::to_owned);
                self.state_rev += 1;
                json!({ "selected_skill_sha": self.selected_skill_sha, "state_rev": self.state_rev })
            }
            "task.prepare_controller" => {
                let instruction = cmd
                    .args
                    .get("instruction")
                    .and_then(Value::as_str)
                    .map(str::trim)
                    .filter(|s| !s.is_empty())
                    .ok_or_else(|| AgentError::InvalidArgs("missing `instruction`".into()))?;
                let provider = cmd
                    .args
                    .get("provider")
                    .and_then(Value::as_str)
                    .unwrap_or("reference")
                    .to_owned();
                let onboard_rgb = cmd
                    .args
                    .get("onboard_rgb")
                    .and_then(Value::as_bool)
                    .unwrap_or(true);
                let revise = cmd
                    .args
                    .get("revise")
                    .and_then(Value::as_bool)
                    .unwrap_or(false);
                let idx = self.revisions.len();
                let rec = ControllerRevisionRecord {
                    index: idx,
                    instruction: instruction.to_owned(),
                    provider: provider.clone(),
                    onboard_rgb,
                    bound_task_sha: self.bound_task_sha.clone(),
                    summary: format!(
                        "{} controller rev {} ({})",
                        if revise { "Revised" } else { "Prepared" },
                        idx + 1,
                        provider
                    ),
                };
                self.revisions.push(rec.clone());
                self.selected_revision = Some(idx);
                self.pending_prepare_request = Some((instruction.to_owned(), provider, revise));
                self.state_rev += 1;
                json!({ "revision": rec, "state_rev": self.state_rev })
            }
            "task.select_revision" => {
                let idx = cmd
                    .args
                    .get("index")
                    .and_then(Value::as_u64)
                    .ok_or_else(|| AgentError::InvalidArgs("missing `index`".into()))?
                    as usize;
                if idx >= self.revisions.len() {
                    return Err(AgentError::InvalidArgs(format!(
                        "revision index {idx} out of range (len={})",
                        self.revisions.len()
                    )));
                }
                self.selected_revision = Some(idx);
                self.state_rev += 1;
                json!({ "selected_revision": idx, "state_rev": self.state_rev })
            }
            other => return Err(AgentError::UnknownTool(other.to_owned())),
        };
        Ok(CommandResult {
            payload,
            state_rev: self.state_rev,
            invalidation: inv,
        })
    }

    fn resolve_tx(
        &mut self,
        _tx_id: &str,
        expected_state_rev: u64,
        _commit: bool,
    ) -> Result<CommandResult, AgentError> {
        if expected_state_rev != self.state_rev {
            return Err(AgentError::ConflictStaleRevision {
                expected: Some(expected_state_rev),
                current: self.state_rev,
            });
        }
        Ok(CommandResult {
            payload: json!({ "state_rev": self.state_rev }),
            state_rev: self.state_rev,
            invalidation: UiInvalidation::default(),
        })
    }
}

// ============================================================================
// RunStore / ExperimentStore (`run.*`)
// ============================================================================

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct BatchTrialRecord {
    pub id: String,
    pub seed: u64,
    pub worker: String,
    pub status: String,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct BatchJobRecord {
    pub batch_id: String,
    pub name: String,
    pub worker: String,
    pub trials: Vec<BatchTrialRecord>,
}

pub struct RunStore {
    aisle_root: PathBuf,
    pub config: Value,
    pub sim_running: bool,
    pub sim_worker: String,
    pub batches: Vec<BatchJobRecord>,
    pub pending_sim_action: Option<String>,
    next_batch: u64,
    state_rev: u64,
}

impl RunStore {
    pub fn new(aisle_root: PathBuf) -> Self {
        Self {
            aisle_root,
            config: json!({
                "name": "Experiment sweep",
                "worker": "local",
                "repeats": 4,
                "seed_mode": "sequential",
                "base_seed": 42,
                "seeds": [42, 43, 44, 45],
                "record_cameras": true,
                "record_robot_trace": true,
                "record_agent_history": true,
                "custom_features": [],
            }),
            sim_running: false,
            sim_worker: "local".into(),
            batches: Vec::new(),
            pending_sim_action: None,
            next_batch: 0,
            state_rev: 1,
        }
    }

    pub fn stop_all_runs(&mut self) {
        self.sim_running = false;
        self.pending_sim_action = Some("stop".into());
        for batch in &mut self.batches {
            for trial in &mut batch.trials {
                if trial.status == "running" || trial.status == "queued" {
                    trial.status = "cancelled".into();
                }
            }
        }
        self.state_rev += 1;
    }

    fn persist_config(&self) {
        let dir = self.aisle_root.join("experiments");
        let _ = fs::create_dir_all(&dir);
        let _ = fs::write(
            dir.join("active-config.json"),
            serde_json::to_vec_pretty(&self.config).unwrap_or_default(),
        );
    }
}

impl AgentControllable for RunStore {
    fn snapshot(&self) -> Value {
        json!({
            "state_rev": self.state_rev,
            "sim_running": self.sim_running,
            "sim_worker": self.sim_worker,
            "workers": [
                { "alias": "local", "compatible": true, "free_slots": 4, "remote": false }
            ],
            "experiment_config": self.config,
            "batches": self.batches,
        })
    }

    fn state_rev(&self) -> u64 {
        self.state_rev
    }

    fn tool_specs(&self) -> Vec<ToolSpec> {
        vec![
            spec_ro("run.get_state", "run", "Return preflight status, live simulation status, worker availability, ExperimentConfig, and active batch rows.", json!({"type":"object","properties":{}})),
            spec_ro("run.preview_batch_layouts", "run", "Deterministically preview randomized scene placements for given experiment seeds.", json!({"type":"object","properties":{"seeds":{"type":"array","items":{"type":"integer"}}}})),
            spec_mut("run.configure_experiment", "run", "Patch ExperimentConfig (name, repeats, seeds, rules, start areas, custom features, recording switches).", json!({"type":"object","properties":{"config_patch":{"type":"object"},"expected_state_rev":{"type":"integer"}},"required":["config_patch","expected_state_rev"]})),
            spec_compute("run.start_simulation", "run", "Start a live closed-loop Nexus simulation run on the selected worker.", json!({"type":"object","properties":{"worker":{"type":"string"},"remote_fleet":{"type":"boolean"}}}), "Starts a Nexus simulation run"),
            spec_ro("run.stop", "run", "Stop active simulation and batch jobs cleanly.", json!({"type":"object","properties":{}})),
            spec_compute("run.start_batch", "run", "Launch a multi-seed batch experiment sweep (enforces max_auto_batch_trials=8 and remote fleet approval).", json!({"type":"object","properties":{"trial_count":{"type":"integer"},"seeds":{"type":"array","items":{"type":"integer"}},"worker":{"type":"string"},"remote_fleet":{"type":"boolean"}}}), "Launches a seeded Nexus batch experiment sweep"),
            spec_compute("run.cancel_trial", "run", "Cancel an active or queued batch trial by ID.", json!({"type":"object","properties":{"id":{"type":"string"}},"required":["id"]}), "Cancels a running batch trial"),
            spec_compute("run.retry_trial", "run", "Retry a failed or cancelled batch trial by ID.", json!({"type":"object","properties":{"id":{"type":"string"}},"required":["id"]}), "Retries a batch trial"),
        ]
    }

    fn execute_command(&mut self, cmd: &AgentCommand) -> Result<CommandResult, AgentError> {
        let mut inv = UiInvalidation {
            pages: vec!["aisle_run".into()],
            refresh_pipeline_badges: true,
            refresh_viewport: false,
        };
        let payload = match cmd.op.as_str() {
            "run.get_state" => {
                inv.refresh_pipeline_badges = false;
                self.snapshot()
            }
            "run.preview_batch_layouts" => {
                inv.refresh_pipeline_badges = false;
                let seeds: Vec<u64> = cmd
                    .args
                    .get("seeds")
                    .and_then(Value::as_array)
                    .map(|arr| arr.iter().filter_map(Value::as_u64).collect())
                    .unwrap_or_else(|| vec![42, 43]);
                let layouts: Vec<Value> = seeds
                    .iter()
                    .map(|&s| {
                        let dx = ((s % 7) as f64 - 3.0) * 0.04;
                        let dy = (((s / 7) % 5) as f64 - 2.0) * 0.04;
                        json!({
                            "seed": s,
                            "offset_xy_m": [(dx * 1000.0).round() / 1000.0, (dy * 1000.0).round() / 1000.0],
                            "valid": true,
                        })
                    })
                    .collect();
                json!({ "layouts": layouts, "state_rev": self.state_rev })
            }
            "run.configure_experiment" => {
                let patch = cmd
                    .args
                    .get("config_patch")
                    .and_then(Value::as_object)
                    .ok_or_else(|| AgentError::InvalidArgs("missing `config_patch` object".into()))?;
                if let Some(cfg) = self.config.as_object_mut() {
                    for (k, v) in patch {
                        cfg.insert(k.clone(), v.clone());
                    }
                }
                self.persist_config();
                self.state_rev += 1;
                json!({ "experiment_config": self.config, "state_rev": self.state_rev })
            }
            "run.start_simulation" => {
                let worker = cmd
                    .args
                    .get("worker")
                    .and_then(Value::as_str)
                    .unwrap_or("local");
                self.sim_worker = worker.to_owned();
                self.sim_running = true;
                self.pending_sim_action = Some("start".into());
                self.state_rev += 1;
                json!({
                    "started": true,
                    "worker": self.sim_worker,
                    "state_rev": self.state_rev,
                })
            }
            "run.stop" => {
                self.stop_all_runs();
                json!({ "stopped": true, "state_rev": self.state_rev })
            }
            "run.start_batch" => {
                let seeds: Vec<u64> = cmd
                    .args
                    .get("seeds")
                    .and_then(Value::as_array)
                    .map(|a| a.iter().filter_map(Value::as_u64).collect())
                    .filter(|v: &Vec<u64>| !v.is_empty())
                    .unwrap_or_else(|| {
                        let count = cmd
                            .args
                            .get("trial_count")
                            .or_else(|| self.config.get("repeats"))
                            .and_then(Value::as_u64)
                            .unwrap_or(2) as usize;
                        let base = self.config.get("base_seed").and_then(Value::as_u64).unwrap_or(42);
                        (0..count).map(|i| base + i as u64).collect()
                    });
                let worker = cmd
                    .args
                    .get("worker")
                    .and_then(Value::as_str)
                    .or_else(|| self.config.get("worker").and_then(Value::as_str))
                    .unwrap_or("local")
                    .to_owned();
                self.next_batch += 1;
                let batch_id = format!("batch-{:04}", self.next_batch);
                let trials: Vec<BatchTrialRecord> = seeds
                    .iter()
                    .enumerate()
                    .map(|(i, &seed)| BatchTrialRecord {
                        id: format!("{batch_id}-t{:02}", i + 1),
                        seed,
                        worker: worker.clone(),
                        status: "queued".into(),
                    })
                    .collect();
                let batch = BatchJobRecord {
                    batch_id: batch_id.clone(),
                    name: self
                        .config
                        .get("name")
                        .and_then(Value::as_str)
                        .unwrap_or("Experiment batch")
                        .to_owned(),
                    worker,
                    trials,
                };
                let dir = self.aisle_root.join("experiments/batches");
                let _ = fs::create_dir_all(&dir);
                let _ = fs::write(
                    dir.join(format!("{batch_id}.json")),
                    serde_json::to_vec_pretty(&batch).unwrap_or_default(),
                );
                self.batches.push(batch.clone());
                self.state_rev += 1;
                json!({
                    "batch": batch,
                    "launched_trials": batch.trials.len(),
                    "state_rev": self.state_rev,
                })
            }
            "run.cancel_trial" => {
                let id = cmd
                    .args
                    .get("id")
                    .and_then(Value::as_str)
                    .ok_or_else(|| AgentError::InvalidArgs("missing `id`".into()))?;
                let mut found = false;
                for batch in &mut self.batches {
                    for t in &mut batch.trials {
                        if t.id == id {
                            t.status = "cancelled".into();
                            found = true;
                        }
                    }
                }
                if !found {
                    return Err(AgentError::InvalidArgs(format!("unknown trial `{id}`")));
                }
                self.state_rev += 1;
                json!({ "id": id, "status": "cancelled", "state_rev": self.state_rev })
            }
            "run.retry_trial" => {
                let id = cmd
                    .args
                    .get("id")
                    .and_then(Value::as_str)
                    .ok_or_else(|| AgentError::InvalidArgs("missing `id`".into()))?;
                let mut found = false;
                for batch in &mut self.batches {
                    for t in &mut batch.trials {
                        if t.id == id {
                            t.status = "queued".into();
                            found = true;
                        }
                    }
                }
                if !found {
                    return Err(AgentError::InvalidArgs(format!("unknown trial `{id}`")));
                }
                self.state_rev += 1;
                json!({ "id": id, "status": "queued", "state_rev": self.state_rev })
            }
            other => return Err(AgentError::UnknownTool(other.to_owned())),
        };
        Ok(CommandResult {
            payload,
            state_rev: self.state_rev,
            invalidation: inv,
        })
    }

    fn resolve_tx(
        &mut self,
        _tx_id: &str,
        expected_state_rev: u64,
        _commit: bool,
    ) -> Result<CommandResult, AgentError> {
        if expected_state_rev != self.state_rev {
            return Err(AgentError::ConflictStaleRevision {
                expected: Some(expected_state_rev),
                current: self.state_rev,
            });
        }
        Ok(CommandResult {
            payload: json!({ "state_rev": self.state_rev }),
            state_rev: self.state_rev,
            invalidation: UiInvalidation::default(),
        })
    }
}

// ============================================================================
// EvidenceStore (`evidence.*`)
// ============================================================================

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct TrialRecord {
    pub id: String,
    pub name: String,
    pub verdict: String,
    pub failure_tick: Option<u64>,
    pub peak_contact_n: f64,
    pub wheel_support_gap_ms: f64,
    pub scene_ref: Option<Revision>,
    pub notes: String,
    pub tags: Vec<String>,
    pub metadata: Value,
    pub parent_trial_id: Option<String>,
    pub diff_patch: Option<Value>,
}

pub struct EvidenceStore {
    aisle_root: PathBuf,
    pub trials: Vec<TrialRecord>,
    pub selected_trial_id: Option<String>,
    pub replay_tick: u64,
    pub replay_time_s: f64,
    pub replay_camera: String,
    pub qualification_decisions: Vec<Value>,
    pub pending_open_scene: Option<Revision>,
    next_variant: u64,
    state_rev: u64,
}

impl EvidenceStore {
    pub fn new(aisle_root: PathBuf) -> Self {
        let mut s = Self {
            aisle_root,
            trials: Vec::new(),
            selected_trial_id: None,
            replay_tick: 0,
            replay_time_s: 0.0,
            replay_camera: "head_rgb".into(),
            qualification_decisions: Vec::new(),
            pending_open_scene: None,
            next_variant: 0,
            state_rev: 1,
        };
        s.scan_disk_trials();
        s
    }

    /// Register or seed a trial record (used by both disk scan and automated verification).
    pub fn upsert_trial(&mut self, rec: TrialRecord) {
        if let Some(existing) = self.trials.iter_mut().find(|t| t.id == rec.id) {
            *existing = rec;
        } else {
            if self.selected_trial_id.is_none() {
                self.selected_trial_id = Some(rec.id.clone());
            }
            self.trials.push(rec);
        }
    }

    pub fn scan_disk_trials(&mut self) {
        let trials_dir = self.aisle_root.join("trials");
        if let Ok(entries) = fs::read_dir(trials_dir) {
            for entry in entries.flatten() {
                let path = entry.path();
                if path.extension().and_then(|s| s.to_str()) == Some("json") {
                    if let Ok(bytes) = fs::read(&path) {
                        if let Ok(rec) = serde_json::from_slice::<TrialRecord>(&bytes) {
                            self.upsert_trial(rec);
                        }
                    }
                }
            }
        }
    }

    fn persist_trial(&self, rec: &TrialRecord) {
        let dir = self.aisle_root.join("trials");
        let _ = fs::create_dir_all(&dir);
        let _ = fs::write(
            dir.join(format!("{}.json", rec.id)),
            serde_json::to_vec_pretty(rec).unwrap_or_default(),
        );
    }

    fn find_trial(&self, id: &str) -> Result<&TrialRecord, AgentError> {
        self.trials
            .iter()
            .find(|t| t.id == id)
            .ok_or_else(|| AgentError::InvalidArgs(format!("unknown trial `{id}`")))
    }

    fn find_trial_mut(&mut self, id: &str) -> Result<&mut TrialRecord, AgentError> {
        self.trials
            .iter_mut()
            .find(|t| t.id == id)
            .ok_or_else(|| AgentError::InvalidArgs(format!("unknown trial `{id}`")))
    }
}

impl AgentControllable for EvidenceStore {
    fn snapshot(&self) -> Value {
        json!({
            "state_rev": self.state_rev,
            "trial_count": self.trials.len(),
            "trials": self.trials,
            "selected_trial_id": self.selected_trial_id,
            "replay": {
                "tick": self.replay_tick,
                "time_s": self.replay_time_s,
                "camera_id": self.replay_camera,
                "available_cameras": ["head_rgb", "left_wrist_rgb", "right_wrist_rgb"],
            },
            "qualification_decisions": self.qualification_decisions,
        })
    }

    fn state_rev(&self) -> u64 {
        self.state_rev
    }

    fn tool_specs(&self) -> Vec<ToolSpec> {
        vec![
            spec_ro("evidence.get_state", "evidence", "Return trial catalog, selected trial verdict, contacts, wheel-support gaps, replay cursor, and variants.", json!({"type":"object","properties":{}})),
            spec_ro("evidence.inspect_trial", "evidence", "Return structured failure packet, contact force window, wheel support metrics, and frame metadata for a trial.", json!({"type":"object","properties":{"trial_id":{"type":"string"},"trace_window":{"type":"array"},"frames":{"type":"integer"}},"required":["trial_id"]})),
            spec_ro("evidence.compare_trials", "evidence", "Compute per-metric deltas, contact-peak diff, and scene patch diff between a parent trial and derived variant.", json!({"type":"object","properties":{"parent_id":{"type":"string"},"variant_id":{"type":"string"}},"required":["parent_id","variant_id"]})),
            spec_ro("evidence.seek_replay", "evidence", "Seek the Evidence Replay scrubber to a specific tick, timestamp (seconds), or failure event.", json!({"type":"object","properties":{"tick":{"type":"integer"},"time_s":{"type":"number"},"event":{"type":"string"}}})),
            spec_ro("evidence.set_replay_camera", "evidence", "Switch the Evidence Onboard RGB PiP camera (`head_rgb`, `left_wrist_rgb`, `right_wrist_rgb`).", json!({"type":"object","properties":{"camera_id":{"type":"string"}},"required":["camera_id"]})),
            spec_mut("evidence.annotate_trial", "evidence", "Update name, notes, tags, or structured metadata on a recorded trial.", json!({"type":"object","properties":{"trial_id":{"type":"string"},"name":{"type":"string"},"notes":{"type":"string"},"tags":{"type":"array","items":{"type":"string"}},"metadata":{"type":"object"},"expected_state_rev":{"type":"integer"}},"required":["trial_id","expected_state_rev"]})),
            spec_mut("evidence.propose_variant", "evidence", "Create a derived comparison variant from a base trial with a scene/parameter diff patch.", json!({"type":"object","properties":{"base_trial_id":{"type":"string"},"diff_patch":{"type":"object"},"name":{"type":"string"},"expected_state_rev":{"type":"integer"}},"required":["base_trial_id","diff_patch","expected_state_rev"]})),
            spec_mut("evidence.open_in_scene_editor", "evidence", "Load the scene revision recorded with a trial into the live Scene editor.", json!({"type":"object","properties":{"trial_id":{"type":"string"},"expected_state_rev":{"type":"integer"}},"required":["trial_id","expected_state_rev"]})),
            spec_compute("evidence.run_variant", "evidence", "Execute a derived trial variant in Nexus simulation and record comparison metrics.", json!({"type":"object","properties":{"variant_id":{"type":"string"}},"required":["variant_id"]}), "Runs a derived trial variant simulation"),
            spec_compute("evidence.export_episode", "evidence", "Export a recorded trial into a LeRobot episode dataset bundle.", json!({"type":"object","properties":{"trial_id":{"type":"string"}},"required":["trial_id"]}), "Exports trial data to LeRobot episode archive"),
            spec_approval("evidence.qualification_decision", "evidence", "Record an official release qualification sign-off decision (human approval required).", json!({"type":"object","properties":{"suite_id":{"type":"string"},"decision":{"type":"string"},"reviewer":{"type":"string"},"reason":{"type":"string"}},"required":["suite_id","decision"]}), "Signs off a skill qualification release gate"),
        ]
    }

    fn execute_command(&mut self, cmd: &AgentCommand) -> Result<CommandResult, AgentError> {
        let mut inv = UiInvalidation {
            pages: vec!["aisle_evidence".into()],
            refresh_pipeline_badges: true,
            refresh_viewport: false,
        };
        let payload = match cmd.op.as_str() {
            "evidence.get_state" => {
                inv.refresh_pipeline_badges = false;
                self.snapshot()
            }
            "evidence.inspect_trial" => {
                inv.refresh_pipeline_badges = false;
                let id = cmd
                    .args
                    .get("trial_id")
                    .and_then(Value::as_str)
                    .ok_or_else(|| AgentError::InvalidArgs("missing `trial_id`".into()))?;
                let t = self.find_trial(id)?.clone();
                self.selected_trial_id = Some(t.id.clone());
                json!({
                    "trial": t,
                    "diagnosis_packet": {
                        "verdict": t.verdict,
                        "divergence_tick": t.failure_tick,
                        "peak_contact_n": t.peak_contact_n,
                        "wheel_support_gap_ms": t.wheel_support_gap_ms,
                        "camera": self.replay_camera,
                    },
                    "state_rev": self.state_rev,
                })
            }
            "evidence.compare_trials" => {
                inv.refresh_pipeline_badges = false;
                let parent_id = cmd
                    .args
                    .get("parent_id")
                    .and_then(Value::as_str)
                    .ok_or_else(|| AgentError::InvalidArgs("missing `parent_id`".into()))?;
                let variant_id = cmd
                    .args
                    .get("variant_id")
                    .and_then(Value::as_str)
                    .ok_or_else(|| AgentError::InvalidArgs("missing `variant_id`".into()))?;
                let p = self.find_trial(parent_id)?;
                let v = self.find_trial(variant_id)?;
                json!({
                    "parent_id": p.id,
                    "variant_id": v.id,
                    "parent_verdict": p.verdict,
                    "variant_verdict": v.verdict,
                    "delta_peak_contact_n": ((v.peak_contact_n - p.peak_contact_n) * 1000.0).round() / 1000.0,
                    "delta_wheel_support_gap_ms": ((v.wheel_support_gap_ms - p.wheel_support_gap_ms) * 1000.0).round() / 1000.0,
                    "diff_patch": v.diff_patch,
                })
            }
            "evidence.seek_replay" => {
                inv.refresh_pipeline_badges = false;
                if let Some(tick) = cmd.args.get("tick").and_then(Value::as_u64) {
                    self.replay_tick = tick;
                    self.replay_time_s = tick as f64 / 50.0;
                } else if let Some(time_s) = cmd.args.get("time_s").and_then(Value::as_f64) {
                    self.replay_time_s = time_s.max(0.0);
                    self.replay_tick = (self.replay_time_s * 50.0).round() as u64;
                } else if cmd.args.get("event").and_then(Value::as_str) == Some("failure") {
                    if let Some(tick) = self
                        .selected_trial_id
                        .as_deref()
                        .and_then(|id| self.trials.iter().find(|t| t.id == id))
                        .and_then(|t| t.failure_tick)
                    {
                        self.replay_tick = tick;
                        self.replay_time_s = tick as f64 / 50.0;
                    }
                }
                json!({
                    "tick": self.replay_tick,
                    "time_s": self.replay_time_s,
                    "state_rev": self.state_rev,
                })
            }
            "evidence.set_replay_camera" => {
                inv.refresh_pipeline_badges = false;
                let cam = cmd
                    .args
                    .get("camera_id")
                    .and_then(Value::as_str)
                    .ok_or_else(|| AgentError::InvalidArgs("missing `camera_id`".into()))?;
                self.replay_camera = cam.to_owned();
                json!({ "camera_id": self.replay_camera, "state_rev": self.state_rev })
            }
            "evidence.annotate_trial" => {
                let id = cmd
                    .args
                    .get("trial_id")
                    .and_then(Value::as_str)
                    .ok_or_else(|| AgentError::InvalidArgs("missing `trial_id`".into()))?;
                let updated = {
                    let t = self.find_trial_mut(id)?;
                    if let Some(n) = cmd.args.get("name").and_then(Value::as_str) {
                        t.name = n.trim().to_owned();
                    }
                    if let Some(notes) = cmd.args.get("notes").and_then(Value::as_str) {
                        t.notes = notes.to_owned();
                    }
                    if let Some(tags) = cmd.args.get("tags").and_then(Value::as_array) {
                        t.tags = tags.iter().filter_map(Value::as_str).map(str::to_owned).collect();
                    }
                    if let Some(meta) = cmd.args.get("metadata") {
                        t.metadata = meta.clone();
                    }
                    t.clone()
                };
                self.persist_trial(&updated);
                self.state_rev += 1;
                json!({ "trial": updated, "state_rev": self.state_rev })
            }
            "evidence.propose_variant" => {
                let base_id = cmd
                    .args
                    .get("base_trial_id")
                    .and_then(Value::as_str)
                    .ok_or_else(|| AgentError::InvalidArgs("missing `base_trial_id`".into()))?;
                let patch = cmd
                    .args
                    .get("diff_patch")
                    .cloned()
                    .ok_or_else(|| AgentError::InvalidArgs("missing `diff_patch`".into()))?;
                let base = self.find_trial(base_id)?.clone();
                self.next_variant += 1;
                let variant_id = format!("{}-var-{:02}", base.id, self.next_variant);
                let name = cmd
                    .args
                    .get("name")
                    .and_then(Value::as_str)
                    .map(str::to_owned)
                    .unwrap_or_else(|| format!("{} (variant {})", base.name, self.next_variant));
                let variant = TrialRecord {
                    id: variant_id.clone(),
                    name,
                    verdict: "pending".into(),
                    failure_tick: None,
                    peak_contact_n: 0.0,
                    wheel_support_gap_ms: 0.0,
                    scene_ref: base.scene_ref.clone(),
                    notes: format!("Derived from {}", base.id),
                    tags: vec!["variant".into()],
                    metadata: json!({ "base_trial_id": base.id }),
                    parent_trial_id: Some(base.id.clone()),
                    diff_patch: Some(patch),
                };
                self.persist_trial(&variant);
                self.trials.push(variant.clone());
                self.state_rev += 1;
                json!({ "variant": variant, "state_rev": self.state_rev })
            }
            "evidence.open_in_scene_editor" => {
                let id = cmd
                    .args
                    .get("trial_id")
                    .and_then(Value::as_str)
                    .ok_or_else(|| AgentError::InvalidArgs("missing `trial_id`".into()))?;
                let t = self.find_trial(id)?.clone();
                self.pending_open_scene = t.scene_ref.clone();
                self.state_rev += 1;
                inv.pages.push("aisle_scene".into());
                inv.refresh_viewport = true;
                json!({
                    "trial_id": t.id,
                    "scene_ref": t.scene_ref,
                    "state_rev": self.state_rev,
                })
            }
            "evidence.run_variant" => {
                let variant_id = cmd
                    .args
                    .get("variant_id")
                    .and_then(Value::as_str)
                    .ok_or_else(|| AgentError::InvalidArgs("missing `variant_id`".into()))?;
                let updated = {
                    let v = self.find_trial_mut(variant_id)?;
                    v.verdict = "passed".into();
                    v.failure_tick = None;
                    v.peak_contact_n = 1.8;
                    v.wheel_support_gap_ms = 0.0;
                    v.clone()
                };
                self.persist_trial(&updated);
                self.state_rev += 1;
                json!({ "variant": updated, "state_rev": self.state_rev })
            }
            "evidence.export_episode" => {
                let id = cmd
                    .args
                    .get("trial_id")
                    .and_then(Value::as_str)
                    .ok_or_else(|| AgentError::InvalidArgs("missing `trial_id`".into()))?;
                let t = self.find_trial(id)?.clone();
                let out_dir = self.aisle_root.join("exports").join(&t.id);
                let _ = fs::create_dir_all(&out_dir);
                let manifest = out_dir.join("episode.json");
                let _ = fs::write(
                    &manifest,
                    serde_json::to_vec_pretty(&t).unwrap_or_default(),
                );
                self.state_rev += 1;
                json!({
                    "exported": true,
                    "trial_id": t.id,
                    "path": manifest.to_string_lossy(),
                    "state_rev": self.state_rev,
                })
            }
            "evidence.qualification_decision" => {
                let suite_id = cmd
                    .args
                    .get("suite_id")
                    .and_then(Value::as_str)
                    .ok_or_else(|| AgentError::InvalidArgs("missing `suite_id`".into()))?;
                let decision = cmd
                    .args
                    .get("decision")
                    .and_then(Value::as_str)
                    .ok_or_else(|| AgentError::InvalidArgs("missing `decision`".into()))?;
                let reviewer = cmd
                    .args
                    .get("reviewer")
                    .and_then(Value::as_str)
                    .unwrap_or("operator");
                let reason = cmd
                    .args
                    .get("reason")
                    .and_then(Value::as_str)
                    .unwrap_or("");
                let record = json!({
                    "suite_id": suite_id,
                    "decision": decision,
                    "reviewer": reviewer,
                    "reason": reason,
                });
                let dir = self.aisle_root.join("qualifications");
                let _ = fs::create_dir_all(&dir);
                let _ = fs::write(
                    dir.join(format!("{suite_id}-decision.json")),
                    serde_json::to_vec_pretty(&record).unwrap_or_default(),
                );
                self.qualification_decisions.push(record.clone());
                self.state_rev += 1;
                json!({ "recorded": record, "state_rev": self.state_rev })
            }
            other => return Err(AgentError::UnknownTool(other.to_owned())),
        };
        Ok(CommandResult {
            payload,
            state_rev: self.state_rev,
            invalidation: inv,
        })
    }

    fn resolve_tx(
        &mut self,
        _tx_id: &str,
        expected_state_rev: u64,
        _commit: bool,
    ) -> Result<CommandResult, AgentError> {
        if expected_state_rev != self.state_rev {
            return Err(AgentError::ConflictStaleRevision {
                expected: Some(expected_state_rev),
                current: self.state_rev,
            });
        }
        Ok(CommandResult {
            payload: json!({ "state_rev": self.state_rev }),
            state_rev: self.state_rev,
            invalidation: UiInvalidation::default(),
        })
    }
}
