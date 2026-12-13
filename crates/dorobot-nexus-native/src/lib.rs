//! Pure-Rust in-process Nexus 3D (`nexus3d` + `rapier3d-urdf`) physics backend for AISLE Studio.
//!
//! Runs URDF inspection, controller preparation, and closed-loop GPU (Apple Metal) / CPU
//! multibody physics stepping natively in Rust with ZERO Python and ZERO MCP.

use khal::backend::{Backend as _, GpuBackend};
use nexus3d::prelude::{NexusPipeline, NexusPipelineMask, NexusState};
use rapier3d::prelude as rp;
use rapier3d_urdf::{UrdfLoaderOptions, UrdfMultibodyOptions, UrdfRobot};
use serde::{Deserialize, Serialize};
use serde_json::{json, Value};
use sha2::{Digest, Sha256};
use std::fs;
use std::io;
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicBool, AtomicU32, AtomicU8, Ordering};
use std::sync::Arc;
use std::time::{Duration, Instant};

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct JointLimitSummary {
    #[serde(skip_serializing_if = "Option::is_none")]
    pub lower: Option<f64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub upper: Option<f64>,
    pub velocity: f64,
    pub effort: f64,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct JointSummary {
    pub name: String,
    #[serde(rename = "type")]
    pub joint_type: String,
    pub parent: String,
    pub child: String,
    pub limits: JointLimitSummary,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct SceneInspection {
    pub robot: String,
    pub model: String,
    pub model_hash: String,
    pub mesh_count: usize,
    pub joint_count: usize,
    pub joints: Vec<JointSummary>,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct NativeController {
    pub joint: String,
    pub delta_rad: f64,
    pub robot: String,
    pub task: String,
    pub provider: String,
    pub model_hash: String,
    #[serde(default = "default_kp")]
    pub kp: f32,
    #[serde(default = "default_kd")]
    pub kd: f32,
    #[serde(default = "default_steps")]
    pub steps: usize,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub agent_rationale: Option<String>,
}

fn default_kp() -> f32 {
    14.0
}
fn default_kd() -> f32 {
    0.45
}
fn default_steps() -> usize {
    121
}

fn default_friction() -> f32 {
    0.65
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct NexusEnvObject {
    #[serde(default)]
    pub id: String,
    pub name: String,
    /// World floor coordinates `[x, y, z_bottom]` in metres.
    pub position_m: [f64; 3],
    /// Box extents `[dx, dy, dz]` in metres.
    pub dimensions_m: [f64; 3],
    #[serde(default)]
    pub yaw_deg: f64,
    #[serde(default)]
    pub movable: bool,
    #[serde(default = "default_friction")]
    pub friction: f32,
    #[serde(default)]
    pub color: Option<String>,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct NexusEnvironment {
    #[serde(default)]
    pub gravity_z: f32,
    #[serde(default = "default_friction")]
    pub friction: f32,
    #[serde(default)]
    pub objects: Vec<NexusEnvObject>,
}

impl Default for NexusEnvironment {
    fn default() -> Self {
        Self {
            gravity_z: 0.0,
            friction: default_friction(),
            objects: Vec::new(),
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[repr(u8)]
pub enum LiveViewMode {
    Off = 0,
    Sneak = 1,
    Live = 2,
}

impl LiveViewMode {
    pub fn from_u8(v: u8) -> Self {
        match v {
            0 => Self::Off,
            1 => Self::Sneak,
            _ => Self::Live,
        }
    }
    pub fn label(self) -> &'static str {
        match self {
            Self::Off => "Headless (Off)",
            Self::Sneak => "Sneak view",
            Self::Live => "Live view",
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[repr(u8)]
pub enum SimViewWindow {
    Operator = 0,
    TopDown = 1,
    SideProfile = 2,
    RobotHead = 3,
}

impl SimViewWindow {
    pub const ALL: [Self; 4] = [
        Self::Operator,
        Self::TopDown,
        Self::SideProfile,
        Self::RobotHead,
    ];
    pub fn from_u8(v: u8) -> Self {
        match v {
            1 => Self::TopDown,
            2 => Self::SideProfile,
            3 => Self::RobotHead,
            _ => Self::Operator,
        }
    }
    pub fn label(self) -> &'static str {
        match self {
            Self::Operator => "Operator 3/4",
            Self::TopDown => "Top-down",
            Self::SideProfile => "Side profile",
            Self::RobotHead => "Robot head",
        }
    }
    pub fn hud_tag(self) -> &'static str {
        match self {
            Self::Operator => "OP 3/4",
            Self::TopDown => "TOP-DOWN",
            Self::SideProfile => "SIDE",
            Self::RobotHead => "HEAD CAM",
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[repr(u8)]
pub enum LiveCadenceBasis {
    Fps = 0,
    SimSteps = 1,
}

impl LiveCadenceBasis {
    pub fn from_u8(v: u8) -> Self {
        match v {
            1 => Self::SimSteps,
            _ => Self::Fps,
        }
    }
    pub fn label(self) -> &'static str {
        match self {
            Self::Fps => "By FPS",
            Self::SimSteps => "By sim steps",
        }
    }
}

/// Thread-safe live simulation viewport controls shared between the UI and running Nexus thread.
/// Any change takes effect immediately on the next physics step without restarting the run.
#[derive(Debug)]
pub struct LiveViewControl {
    mode: AtomicU8,
    window: AtomicU8,
    cadence_basis: AtomicU8,
    target_fps: AtomicU32,
    sim_step_stride: AtomicU32,
    sneak_requested: AtomicBool,
}

impl Default for LiveViewControl {
    fn default() -> Self {
        Self {
            mode: AtomicU8::new(LiveViewMode::Live as u8),
            window: AtomicU8::new(SimViewWindow::Operator as u8),
            cadence_basis: AtomicU8::new(LiveCadenceBasis::Fps as u8),
            target_fps: AtomicU32::new(20),
            sim_step_stride: AtomicU32::new(5),
            sneak_requested: AtomicBool::new(false),
        }
    }
}

impl LiveViewControl {
    pub fn mode(&self) -> LiveViewMode {
        LiveViewMode::from_u8(self.mode.load(Ordering::Relaxed))
    }
    pub fn set_mode(&self, mode: LiveViewMode) {
        self.mode.store(mode as u8, Ordering::Relaxed);
    }
    pub fn window(&self) -> SimViewWindow {
        SimViewWindow::from_u8(self.window.load(Ordering::Relaxed))
    }
    pub fn set_window(&self, window: SimViewWindow) {
        self.window.store(window as u8, Ordering::Relaxed);
        if self.mode() == LiveViewMode::Sneak {
            self.sneak_requested.store(true, Ordering::Release);
        }
    }
    pub fn cadence_basis(&self) -> LiveCadenceBasis {
        LiveCadenceBasis::from_u8(self.cadence_basis.load(Ordering::Relaxed))
    }
    pub fn set_cadence_basis(&self, basis: LiveCadenceBasis) {
        self.cadence_basis.store(basis as u8, Ordering::Relaxed);
    }
    pub fn target_fps(&self) -> u32 {
        self.target_fps.load(Ordering::Relaxed).clamp(1, 60)
    }
    pub fn set_target_fps(&self, fps: u32) {
        self.target_fps.store(fps.clamp(1, 60), Ordering::Relaxed);
    }
    pub fn sim_step_stride(&self) -> usize {
        self.sim_step_stride.load(Ordering::Relaxed).clamp(1, 100) as usize
    }
    pub fn set_sim_step_stride(&self, stride: u32) {
        self.sim_step_stride.store(stride.clamp(1, 100), Ordering::Relaxed);
    }
    pub fn request_sneak(&self) {
        self.sneak_requested.store(true, Ordering::Release);
    }
    pub fn take_sneak_request(&self) -> bool {
        self.sneak_requested.swap(false, Ordering::AcqRel)
    }
    pub fn summary(&self) -> String {
        let win = self.window().label();
        match self.mode() {
            LiveViewMode::Off => "Headless (live view off)".into(),
            LiveViewMode::Sneak => format!("Sneak view · {win}"),
            LiveViewMode::Live => match self.cadence_basis() {
                LiveCadenceBasis::Fps => format!("Live view · {win} · {} fps", self.target_fps()),
                LiveCadenceBasis::SimSteps => {
                    let s = self.sim_step_stride();
                    if s == 1 {
                        format!("Live view · {win} · every step")
                    } else {
                        format!("Live view · {win} · every {s} steps")
                    }
                }
            },
        }
    }
}

/// Lets the owner of a simulation end it early (Stop run, Cancel trial).
///
/// A run is either stopped or published, never both: after `cancel` has returned true the run
/// ends within one physics step and writes no trajectory, recording or result; once the run has
/// begun publishing its result, `cancel` returns false and the result is complete moments later.
#[derive(Debug, Default)]
pub struct SimCancel(AtomicU8);

impl SimCancel {
    const RUNNING: u8 = 0;
    const CANCELLED: u8 = 1;
    const PUBLISHING: u8 = 2;

    /// Asks the run to end. Returns false when its result is already being published.
    pub fn cancel(&self) -> bool {
        match self.0.compare_exchange(
            Self::RUNNING,
            Self::CANCELLED,
            Ordering::AcqRel,
            Ordering::Acquire,
        ) {
            Ok(_) => true,
            Err(now) => now == Self::CANCELLED,
        }
    }
    pub fn is_cancelled(&self) -> bool {
        self.0.load(Ordering::Acquire) == Self::CANCELLED
    }
    /// Claims the run for publication; false when it was cancelled first.
    fn begin_publishing(&self) -> bool {
        self.0
            .compare_exchange(
                Self::RUNNING,
                Self::PUBLISHING,
                Ordering::AcqRel,
                Ordering::Acquire,
            )
            .is_ok()
    }
}

#[derive(Clone, Debug)]
pub struct NativeSimRequest {
    pub robot: String,
    pub urdf_path: PathBuf,
    pub controller_path: PathBuf,
    pub fixture: String,
    pub out_dir: PathBuf,
    pub bound_scene_path: Option<PathBuf>,
    pub env_path: Option<PathBuf>,
    /// Whether to write PNG video-trace frames (`camera/000000.png`…) for Evidence replay.
    pub record_video: bool,
    /// Target frame rate (1..=60 fps, relative to `dt = 0.01s`) for recorded video trace frames.
    pub record_fps: u32,
    /// Optional live-preview controller for interactive runs (Live / Sneak / Off, window, cadence).
    pub live_view: Option<Arc<LiveViewControl>>,
    /// Optional stop switch: when cancelled, the run returns `ErrorKind::Interrupted` and
    /// publishes no result.
    pub cancel: Option<Arc<SimCancel>>,
    /// Whether to store `robot-trace.jsonl`: every joint position and the commanded target, one
    /// line per physics step (the "Robot trace" recording channel of a batch trial).
    pub robot_trace: bool,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct NativeSimOutcome {
    pub backend: String,
    pub task_success: bool,
    pub joint: String,
    pub requested_delta: f64,
    pub measured_delta: f64,
    pub within_limits: bool,
    pub steps: usize,
    pub frames: usize,
    pub result_json: Value,
}

pub fn default_joint_for_robot(robot: &str) -> &'static str {
    if robot.eq_ignore_ascii_case("G1") {
        "left_shoulder_pitch_joint"
    } else {
        "left_j2_pitch"
    }
}

pub fn sha256_file(path: &Path) -> io::Result<String> {
    let bytes = fs::read(path)?;
    Ok(hex_lower(&Sha256::digest(&bytes)))
}

/// Decodes a recorded PNG/JPEG simulation camera frame into tightly packed RGB24 bytes
/// for inline `VideoPlayer::set_frame` playback (works without optional ffmpeg `video` feature).
pub fn load_rgb_frame(path: &Path) -> io::Result<(usize, usize, Vec<u8>)> {
    let img = image::open(path)
        .map_err(|e| io::Error::other(format!("decode {}: {e}", path.display())))?
        .to_rgb8();
    let (w, h) = img.dimensions();
    Ok((w as usize, h as usize, img.into_raw()))
}

fn hex_lower(bytes: &[u8]) -> String {
    let mut out = String::with_capacity(bytes.len() * 2);
    for b in bytes {
        use std::fmt::Write;
        let _ = write!(&mut out, "{b:02x}");
    }
    out
}

fn atomic_write_json(path: &Path, value: &Value) -> io::Result<()> {
    if let Some(parent) = path.parent() {
        fs::create_dir_all(parent)?;
    }
    let tmp = path.with_extension("json.tmp");
    let body = serde_json::to_string_pretty(value).map_err(io::Error::other)?;
    fs::write(&tmp, body)?;
    fs::rename(&tmp, path)
}

/// Inspects a URDF robot purely in Rust (`urdf-rs`) and writes `scene.json` into `out_dir`.
pub fn inspect_urdf(
    robot: &str,
    urdf_path: &Path,
    out_dir: &Path,
) -> io::Result<SceneInspection> {
    let parsed = urdf_rs::read_file(urdf_path)
        .map_err(|e| io::Error::other(format!("URDF parse failed for {}: {e}", urdf_path.display())))?;
    let model_hash = sha256_file(urdf_path)?;

    let mut mesh_count = 0usize;
    for link in &parsed.links {
        for v in &link.visual {
            if matches!(v.geometry, urdf_rs::Geometry::Mesh { .. }) {
                mesh_count += 1;
            }
        }
        for c in &link.collision {
            if matches!(c.geometry, urdf_rs::Geometry::Mesh { .. }) {
                mesh_count += 1;
            }
        }
    }

    let mut joints = Vec::new();
    for j in &parsed.joints {
        let jtype = match j.joint_type {
            urdf_rs::JointType::Revolute => "revolute",
            urdf_rs::JointType::Continuous => "continuous",
            urdf_rs::JointType::Prismatic => "prismatic",
            _ => continue,
        };
        let (lower, upper) = if jtype == "continuous" {
            (None, None)
        } else {
            (Some(j.limit.lower), Some(j.limit.upper))
        };
        joints.push(JointSummary {
            name: j.name.clone(),
            joint_type: jtype.to_owned(),
            parent: j.parent.link.clone(),
            child: j.child.link.clone(),
            limits: JointLimitSummary {
                lower,
                upper,
                velocity: if j.limit.velocity > 0.0 { j.limit.velocity } else { 5.0 },
                effort: if j.limit.effort > 0.0 { j.limit.effort } else { 10.0 },
            },
        });
    }

    let inspection = SceneInspection {
        robot: robot.to_owned(),
        model: urdf_path.to_string_lossy().into_owned(),
        model_hash,
        mesh_count,
        joint_count: joints.len(),
        joints,
    };
    let val = serde_json::to_value(&inspection).map_err(io::Error::other)?;
    atomic_write_json(&out_dir.join("scene.json"), &val)?;
    Ok(inspection)
}

/// Prepares a deterministic or agent-parameterized native controller (`scene.json` + `controller.json`).
pub fn prepare_controller(
    robot: &str,
    urdf_path: &Path,
    task: &str,
    provider: &str,
    out_dir: &Path,
    custom_joint: Option<&str>,
    custom_delta: Option<f64>,
    kp: Option<f32>,
    kd: Option<f32>,
    rationale: Option<String>,
) -> io::Result<NativeController> {
    let scene = inspect_urdf(robot, urdf_path, out_dir)?;
    let desired_joint = custom_joint
        .filter(|j| scene.joints.iter().any(|sj| sj.name == *j))
        .unwrap_or_else(|| {
            let def = default_joint_for_robot(robot);
            if scene.joints.iter().any(|sj| sj.name == def) {
                def
            } else {
                scene.joints.first().map_or(def, |j| j.name.as_str())
            }
        });

    let mut delta = custom_delta.unwrap_or_else(|| {
        if asks_for_negative_motion(task) {
            -0.1
        } else {
            0.1
        }
    });
    if let Some(js) = scene.joints.iter().find(|j| j.name == desired_joint) {
        if let (Some(lo), Some(hi)) = (js.limits.lower, js.limits.upper) {
            delta = delta.clamp(lo * 0.9, hi * 0.9);
        }
    }

    let default_gain = if robot.eq_ignore_ascii_case("G1") {
        26.0
    } else {
        default_kp()
    };
    let controller = NativeController {
        joint: desired_joint.to_owned(),
        delta_rad: delta,
        robot: robot.to_owned(),
        task: task.to_owned(),
        provider: provider.to_owned(),
        model_hash: scene.model_hash,
        kp: kp.unwrap_or(default_gain),
        kd: kd.unwrap_or_else(default_kd),
        steps: default_steps(),
        agent_rationale: rationale,
    };
    let val = serde_json::to_value(&controller).map_err(io::Error::other)?;
    atomic_write_json(&out_dir.join("controller.json"), &val)?;
    Ok(controller)
}

/// Whether a baseline instruction asks for motion in the negative direction: the word
/// "negative", or an explicit negative number such as "-0.1 rad" ("−0.1" with a typographic
/// minus counts too). A hyphen that joins words ("collision-free") or the ends of a range
/// ("0.03-0.15") is not a sign.
fn asks_for_negative_motion(task: &str) -> bool {
    if task.to_lowercase().contains("negative") {
        return true;
    }
    let chars: Vec<char> = task.chars().collect();
    chars.iter().enumerate().any(|(i, &c)| {
        let digit_follows = match chars.get(i + 1) {
            Some('.') => chars.get(i + 2).is_some_and(char::is_ascii_digit),
            Some(next) => next.is_ascii_digit(),
            None => false,
        };
        (c == '-' || c == '\u{2212}')
            && digit_follows
            && !(i > 0 && chars[i - 1].is_alphanumeric())
    })
}

#[cfg(test)]
mod baseline_direction_tests {
    use super::asks_for_negative_motion;

    #[test]
    fn only_an_explicit_negative_request_reverses_the_baseline_motion() {
        for task in [
            "Move the active arm smoothly to the target workspace pose while staying collision-free.",
            "Move the left arm to a collision-free pose",
            "Pick-and-place the red cube - slowly",
            "Keep the displacement within 0.03-0.15 rad",
            "Repeat the 2026-12-04 reach on left_j2_pitch",
            "Inspect the left shoulder with a small positive joint movement.",
        ] {
            assert!(!asks_for_negative_motion(task), "{task}");
        }
        for task in [
            "Move left_j2_pitch by -0.1 rad",
            "Move left_j2_pitch by -.05 rad",
            "Move left_j2_pitch by \u{2212}0.1 rad",
            "delta=-0.12",
            "Inspect the left shoulder with a small negative joint movement.",
        ] {
            assert!(asks_for_negative_motion(task), "{task}");
        }
    }
}

/// Loads what one run simulates and says where its objects came from.
///
/// Gravity and friction are always the global settings of the environment file. The objects are
/// the scene revision pinned by the run's bound task when there is one (`"bound_scene"`): a
/// bound run must not depend on what happens to be open in the Scene editor. Without a bound
/// task they are the live editor layout stored in the environment file (`"editor"`).
fn load_environment(req: &NativeSimRequest) -> io::Result<(NexusEnvironment, &'static str)> {
    let mut env = req
        .env_path
        .as_ref()
        .and_then(|p| fs::read_to_string(p).ok())
        .and_then(|raw| serde_json::from_str::<NexusEnvironment>(&raw).ok())
        .unwrap_or_default();

    let Some(scene_path) = &req.bound_scene_path else {
        return Ok((env, "editor"));
    };
    let unreadable = |reason: String| {
        io::Error::other(format!(
            "The scene bound to this task could not be read ({}): {reason}",
            scene_path.display()
        ))
    };
    let raw = fs::read_to_string(scene_path).map_err(|e| unreadable(e.to_string()))?;
    let doc = serde_json::from_str::<Value>(&raw).map_err(|e| unreadable(e.to_string()))?;
    env.objects = bound_scene_objects(&doc, env.friction);
    Ok((env, "bound_scene"))
}

/// Simulation objects of a bound task document (`scene.instances` + pinned `assets`), sized and
/// coloured the same way the Scene editor exports its live layout to the environment file.
fn bound_scene_objects(doc: &Value, default_friction: f32) -> Vec<NexusEnvObject> {
    // A scalar stored either bare (`0.7`) or as a survey property (`{"value": 0.7, …}`).
    let prop = |v: &Value| -> Value {
        if v.is_object() {
            v["value"].clone()
        } else {
            v.clone()
        }
    };
    // Build lookup from asset (id, revision) -> (dimensions_m, appearance, friction, movable)
    let mut asset_dims: std::collections::HashMap<(String, u64), ([f64; 3], Option<String>, f32, bool)> =
        std::collections::HashMap::new();
    if let Some(assets) = doc.get("assets").and_then(Value::as_array) {
        for a in assets {
            let id = a["id"].as_str().unwrap_or("").to_owned();
            let rev = a["revision"].as_u64().unwrap_or(1);
            let dims = extract_asset_dims(a).unwrap_or([0.25, 0.25, 0.25]);
            let col = a["appearance"]
                .as_str()
                .or_else(|| a["color"].as_str())
                .map(str::to_owned)
                .or_else(|| {
                    let app = prop(&a["physics"]["appearance"])
                        .as_str()
                        .unwrap_or("")
                        .trim()
                        .to_lowercase();
                    if !app.is_empty() && app != "neutral" {
                        return Some(app);
                    }
                    let n = a["name"].as_str().unwrap_or("").to_lowercase();
                    if n.contains("red") || n.contains("pillar") || n.contains("obstacle") || n.contains("barrier") {
                        Some("red".to_owned())
                    } else if n.contains("blue") {
                        Some("blue".to_owned())
                    } else if n.contains("green") {
                        Some("green".to_owned())
                    } else if n.contains("table") || n.contains("wood") {
                        Some("wood".to_owned())
                    } else {
                        None
                    }
                });
            let friction = prop(&a["physics"]["friction"])
                .as_f64()
                .map(|f| f as f32)
                .unwrap_or(default_friction);
            let movable = prop(&a["physics"]["movable"]).as_bool().unwrap_or(false);
            asset_dims.insert((id, rev), (dims, col, friction, movable));
        }
    }
    let instances = doc
        .get("scene")
        .and_then(|s| s.get("instances"))
        .or_else(|| doc.get("instances"))
        .and_then(Value::as_array)
        .cloned()
        .unwrap_or_default();
    let mut objects = Vec::new();
    for (idx, inst) in instances.iter().enumerate() {
        let Some(p) = inst.get("position_m").and_then(Value::as_array) else {
            continue;
        };
        let px = p.first().and_then(Value::as_f64).unwrap_or(0.8);
        let py = p.get(1).and_then(Value::as_f64).unwrap_or(0.0);
        let pz = p.get(2).and_then(Value::as_f64).unwrap_or(0.0);
        let yaw_deg = inst["yaw_deg"].as_f64().unwrap_or(0.0);
        let name = inst["name"]
            .as_str()
            .map(str::to_owned)
            .unwrap_or_else(|| format!("Object {}", idx + 1));
        let aid = inst["asset"]["id"].as_str().unwrap_or("").to_owned();
        let arev = inst["asset"]["revision"].as_u64().unwrap_or(1);
        let (dims, color, friction, movable) =
            if let Some(d) = inst.get("dimensions_m").and_then(Value::as_array) {
                (
                    [
                        d.first().and_then(Value::as_f64).unwrap_or(0.2),
                        d.get(1).and_then(Value::as_f64).unwrap_or(0.2),
                        d.get(2).and_then(Value::as_f64).unwrap_or(0.2),
                    ],
                    inst["color"].as_str().map(str::to_owned),
                    default_friction,
                    false,
                )
            } else if let Some(found) = asset_dims.get(&(aid, arev)) {
                found.clone()
            } else {
                ([0.25, 0.25, 0.25], None, default_friction, false)
            };
        // A sampled trial layout may set the friction of one instance (`materials`).
        let friction = inst["id"]
            .as_str()
            .and_then(|id| doc["materials"][id]["friction"].as_f64())
            .map_or(friction, |f| f as f32);
        objects.push(NexusEnvObject {
            id: inst["id"].as_str().unwrap_or("").to_owned(),
            name,
            position_m: [px, py, pz],
            dimensions_m: dims,
            yaw_deg,
            movable,
            friction,
            color,
        });
    }
    objects
}

/// A reproducible number in `[0, 1)` for one named draw of one repetition seed. Every feature
/// has its own stream, so adding an unrelated feature does not change the values of the others.
fn seeded_unit(seed: u64, stream: &str) -> f64 {
    let digest = Sha256::digest(format!("{seed}\u{1f}{stream}").as_bytes());
    let mut first = [0u8; 8];
    first.copy_from_slice(&digest[..8]);
    (u64::from_be_bytes(first) >> 11) as f64 / (1u64 << 53) as f64
}

/// Draws the value of one experiment feature for a repetition seed: a number or integer with a
/// range is sampled uniformly from it; anything else keeps its default unless `randomize` is set.
fn draw_feature(parameter: &Value, seed: u64) -> Result<Value, String> {
    let name = parameter["name"].as_str().unwrap_or("").trim();
    let default = &parameter["default"];
    let unit = seeded_unit(seed, name);
    match parameter["type"].as_str().unwrap_or("number") {
        kind @ ("number" | "integer") => {
            let integer = kind == "integer";
            let value = default
                .as_f64()
                .filter(|v| v.is_finite() && (!integer || default.as_i64().is_some()))
                .ok_or_else(|| format!("{name} needs {} default", if integer { "an integer" } else { "a finite" }))?;
            let Some(bounds) = parameter.get("range").filter(|r| !r.is_null()) else {
                return Ok(default.clone());
            };
            let (lo, hi) = match (bounds[0].as_f64(), bounds[1].as_f64()) {
                (Some(lo), Some(hi)) if lo.is_finite() && hi.is_finite() => (lo, hi),
                _ => return Err(format!("{name} needs a finite minimum and maximum")),
            };
            if !(lo <= value && value <= hi) {
                return Err(format!("{name} default is outside its range"));
            }
            if integer {
                let (Some(lo), Some(hi)) = (bounds[0].as_i64(), bounds[1].as_i64()) else {
                    return Err(format!("{name} needs integer range endpoints"));
                };
                let span = (hi - lo + 1) as f64;
                Ok(json!(lo + ((unit * span) as i64).min(hi - lo)))
            } else {
                Ok(json!(lo + unit * (hi - lo)))
            }
        }
        "boolean" => {
            let value = default.as_bool().ok_or_else(|| format!("{name} needs a boolean"))?;
            Ok(json!(if parameter["randomize"] == true { unit < 0.5 } else { value }))
        }
        "enum" => {
            let choices: Vec<&str> = parameter["allowed_values"]
                .as_array()
                .into_iter()
                .flatten()
                .filter_map(Value::as_str)
                .collect();
            let value = default
                .as_str()
                .filter(|v| choices.contains(v))
                .ok_or_else(|| format!("{name} needs an allowed value"))?;
            if parameter["randomize"] == true {
                let pick = ((unit * choices.len() as f64) as usize).min(choices.len() - 1);
                Ok(json!(choices[pick]))
            } else {
                Ok(json!(value))
            }
        }
        _ => Err(format!("Unknown parameter type for {name}")),
    }
}

/// Realizes one batch repetition for the native simulation.
///
/// Every configured feature (the custom ones in `configuration.parameters` and the scene ranges
/// named in `active_scene_rules`) is drawn from the repetition `seed`. A feature bound to an object
/// position, a spacing between two objects, an object yaw or an object friction is written into a
/// copy of the bound task's scene, and an enabled start area places its object inside the area.
/// A feature this simulation has no model for (room light, camera or controller options) is only
/// recorded, with `"applied": false`.
///
/// Returns the layout a trial simulates, readable as a bound scene by [`run_native_simulation`]:
/// `{seed, scene, assets, materials, values, placements}`.
pub fn sample_trial_layout(task: Option<&Value>, configuration: &Value, seed: u64) -> Result<Value, String> {
    let mut scene = task.map_or(Value::Null, |t| t["scene"].clone());
    let assets = task.map_or(Value::Null, |t| t["assets"].clone());
    let index_of = |scene: &Value, id: &Value| -> Result<usize, String> {
        scene["instances"]
            .as_array()
            .and_then(|items| items.iter().position(|i| i["id"] == *id && id.is_string()))
            .ok_or_else(|| format!("Missing bound instance {}", id.as_str().unwrap_or("")))
    };

    // Enabled scene ranges become features with the binding their property stands for.
    let mut parameters: Vec<(Value, bool)> = configuration["parameters"]
        .as_array()
        .into_iter()
        .flatten()
        .map(|p| (p.clone(), false))
        .collect();
    for active in configuration["active_scene_rules"].as_array().into_iter().flatten() {
        let name = active.as_str().unwrap_or("");
        let rule = scene["rules"]
            .as_array()
            .and_then(|rules| rules.iter().find(|r| r["name"].as_str() == Some(name)))
            .ok_or_else(|| format!("Scene rule {name} is absent from this revision"))?;
        let (lo, hi) = match (rule["range"][0].as_f64(), rule["range"][1].as_f64()) {
            (Some(lo), Some(hi)) if lo.is_finite() && hi.is_finite() && lo <= hi => (lo, hi),
            _ => return Err(format!("{name} needs a minimum that does not exceed its maximum")),
        };
        let (binding, unit) = match rule["property"].as_str().unwrap_or("") {
            "ambient" => (json!({"kind": "ambient"}), "1"),
            axis @ ("x" | "y" | "z") => (json!({"kind": "position", "axis": axis, "instance": rule["instance"]}), "m"),
            "yaw" => (json!({"kind": "yaw", "instance": rule["instance"]}), "deg"),
            "friction" => (json!({"kind": "friction", "instance": rule["instance"]}), "1"),
            _ => return Err(format!("{name} has an unknown scene rule property")),
        };
        parameters.push((
            json!({"name": name, "type": "number", "unit": unit, "default": lo / 2.0 + hi / 2.0, "range": [lo, hi], "binding": binding}),
            true,
        ));
    }

    let mut values = serde_json::Map::new();
    let mut materials = serde_json::Map::new();
    let mut claimed: std::collections::HashSet<(String, String)> = std::collections::HashSet::new();
    let mut claim = |id: &Value, what: &str| -> Result<(), String> {
        let key = (id.as_str().unwrap_or("").to_owned(), what.to_owned());
        if claimed.contains(&key) {
            return Err(format!("Two parameters write {} of {}", key.1, key.0));
        }
        claimed.insert(key);
        Ok(())
    };
    for (p, from_scene) in &parameters {
        let name = p["name"].as_str().unwrap_or("").trim().to_owned();
        if name.is_empty() || values.contains_key(&name) {
            return Err("Parameters need unique names".into());
        }
        let value = draw_feature(p, seed)?;
        let binding = &p["binding"];
        let unit = p["unit"].as_str().unwrap_or("");
        let number = matches!(p["type"].as_str(), Some("number" | "integer"));
        let axis = ["x", "y", "z"].iter().position(|a| binding["axis"].as_str() == Some(a));
        let applied = match binding["kind"].as_str().unwrap_or("") {
            "position" => {
                let (true, "m", Some(v)) = (number, unit, value.as_f64()) else {
                    return Err(format!("{name} must be a distance in metres"));
                };
                let axis = axis.ok_or_else(|| format!("{name} needs an X, Y or Z binding"))?;
                let i = index_of(&scene, &binding["instance"])?;
                claim(&binding["instance"], ["x", "y", "z"][axis])?;
                scene["instances"][i]["position_m"][axis] = json!(v);
                true
            }
            "spacing" => {
                let (true, "m", Some(v)) = (number, unit, value.as_f64()) else {
                    return Err(format!("{name} must be a distance in metres"));
                };
                let axis = axis.ok_or_else(|| format!("{name} needs an X, Y or Z binding"))?;
                let (first, second) = (&binding["instances"][0], &binding["instances"][1]);
                let (a, b) = (index_of(&scene, first)?, index_of(&scene, second)?);
                if a == b || v <= 0.0 {
                    return Err(format!("{name} requires two distinct objects and positive spacing"));
                }
                claim(first, ["x", "y", "z"][axis])?;
                claim(second, ["x", "y", "z"][axis])?;
                let pa = scene["instances"][a]["position_m"][axis].as_f64().unwrap_or(0.0);
                let pb = scene["instances"][b]["position_m"][axis].as_f64().unwrap_or(0.0);
                let (middle, direction) = ((pa + pb) / 2.0, if pa <= pb { 1.0 } else { -1.0 });
                scene["instances"][a]["position_m"][axis] = json!(middle - direction * v / 2.0);
                scene["instances"][b]["position_m"][axis] = json!(middle + direction * v / 2.0);
                true
            }
            "yaw" => {
                let (true, "deg", Some(v)) = (number, unit, value.as_f64()) else {
                    return Err(format!("{name} needs degrees"));
                };
                let i = index_of(&scene, &binding["instance"])?;
                claim(&binding["instance"], "yaw")?;
                scene["instances"][i]["yaw_deg"] = json!(v);
                true
            }
            "friction" => {
                let Some(v) = value.as_f64().filter(|v| number && *v >= 0.0 && matches!(unit, "" | "1")) else {
                    return Err(format!("{name} needs nonnegative dimensionless friction"));
                };
                index_of(&scene, &binding["instance"])?;
                claim(&binding["instance"], "friction")?;
                materials.insert(binding["instance"].as_str().unwrap_or("").to_owned(), json!({"friction": v}));
                true
            }
            // Room light, camera profile, wrist clearance: nothing in this simulation changes.
            _ => false,
        };
        let mut entry = json!({"value": value, "type": p["type"], "unit": unit, "binding": binding, "applied": applied});
        if *from_scene {
            entry["source"] = json!("scene_rule");
        }
        values.insert(name, entry);
    }

    // Enabled start areas: a uniformly drawn position that keeps the object's footprint inside
    // the area, on the room floor or on the named surface of its support.
    let rotate = |v: [f64; 2], yaw: f64| [v[0] * yaw.cos() - v[1] * yaw.sin(), v[0] * yaw.sin() + v[1] * yaw.cos()];
    let pair = |v: &Value| -> Option<[f64; 2]> { Some([v[0].as_f64()?, v[1].as_f64()?]) };
    let geometry = |scene: &Value, i: usize| -> Value {
        let pin = &scene["instances"][i]["asset"];
        assets
            .as_array()
            .and_then(|all| all.iter().find(|a| a["id"] == pin["id"] && a["revision"] == pin["revision"]))
            .map_or(Value::Null, |a| a["geometry"].clone())
    };
    let mut placements = serde_json::Map::new();
    let mut pending: Vec<String> = configuration["active_start_areas"]
        .as_array()
        .into_iter()
        .flatten()
        .filter_map(|v| v.as_str().map(str::to_owned))
        .collect();
    pending.sort();
    pending.dedup();
    while !pending.is_empty() {
        let before = pending.len();
        for id in pending.clone() {
            let i = index_of(&scene, &json!(id))?;
            let object = scene["instances"][i].clone();
            let name = object["name"].as_str().unwrap_or("Object").to_owned();
            let area = &object["start_area"];
            if !area.is_object() {
                return Err(format!("Missing start area for {name}"));
            }
            if ["x", "y", "z"].iter().any(|axis| claimed.contains(&(id.clone(), axis.to_string()))) {
                return Err(format!("Another feature sets the position of {name}"));
            }
            let support = &area["support"];
            let (mut center, mut surface_yaw) = ([0.0f64; 3], 0.0f64);
            let mut size = pair(&scene["room_m"]).unwrap_or([0.0, 0.0]);
            if support.is_object() {
                let parent_id = support["instance"].as_str().unwrap_or("").to_owned();
                if pending.contains(&parent_id) {
                    continue; // The support is placed first.
                }
                let parent_index = index_of(&scene, &support["instance"])
                    .map_err(|_| format!("Missing support instance for {name}"))?;
                let parent = &scene["instances"][parent_index];
                let surfaces = geometry(&scene, parent_index)["surfaces"].clone();
                let surface = surfaces
                    .as_array()
                    .and_then(|all| all.iter().find(|s| s["name"] == support["surface"]))
                    .ok_or_else(|| format!("Missing named support surface for {name}"))?;
                size = pair(&surface["size_m"]).ok_or_else(|| format!("Missing named support surface for {name}"))?;
                surface_yaw = parent["yaw_deg"].as_f64().unwrap_or(0.0).to_radians();
                let local = pair(&surface["center_m"]).unwrap_or([0.0, 0.0]);
                let offset = rotate(local, surface_yaw);
                center = [
                    parent["position_m"][0].as_f64().unwrap_or(0.0) + offset[0],
                    parent["position_m"][1].as_f64().unwrap_or(0.0) + offset[1],
                    parent["position_m"][2].as_f64().unwrap_or(0.0) + surface["center_m"][2].as_f64().unwrap_or(0.0),
                ];
            }
            let (mut lo, mut hi) = match (pair(&area["bounds_m"][0]), pair(&area["bounds_m"][1])) {
                (Some(lo), Some(hi)) => (lo, hi),
                _ => ([-size[0] / 2.0, -size[1] / 2.0], [size[0] / 2.0, size[1] / 2.0]),
            };
            if (0..2).any(|k| lo[k] >= hi[k] || lo[k] < -size[k] / 2.0 - 1e-7 || hi[k] > size[k] / 2.0 + 1e-7) {
                return Err(format!("Start area for {name} is outside the support or has invalid bounds"));
            }
            let yaw = object["yaw_deg"].as_f64().unwrap_or(0.0).to_radians() - surface_yaw;
            let (c, s) = (yaw.cos().abs(), yaw.sin().abs());
            let (mut least, mut most) = ([f64::INFINITY; 2], [f64::NEG_INFINITY; 2]);
            for collider in geometry(&scene, i)["colliders"].as_array().into_iter().flatten() {
                let local = rotate(pair(&collider["center_m"]).unwrap_or([0.0, 0.0]), yaw);
                let half = pair(&collider["size_m"]).map(|v| [v[0] / 2.0, v[1] / 2.0]).unwrap_or([0.0, 0.0]);
                let half = [c * half[0] + s * half[1], s * half[0] + c * half[1]];
                for k in 0..2 {
                    least[k] = least[k].min(local[k] - half[k]);
                    most[k] = most[k].max(local[k] + half[k]);
                }
            }
            if !least[0].is_finite() {
                return Err(format!("Measure the geometry of {name}"));
            }
            for k in 0..2 {
                lo[k] -= least[k];
                hi[k] -= most[k];
            }
            if (0..2).any(|k| hi[k] < lo[k] - 1e-7) {
                return Err(format!("Object footprint exceeds the start area for {name}"));
            }
            let local_xy = [0, 1].map(|k| lo[k] + seeded_unit(seed, &format!("start-area\u{1f}{id}\u{1f}{k}")) * (hi[k].max(lo[k]) - lo[k]));
            let offset = rotate(local_xy, surface_yaw);
            let position = json!([center[0] + offset[0], center[1] + offset[1], center[2]]);
            scene["instances"][i]["position_m"] = position.clone();
            scene["instances"][i]["support"] = support.clone();
            placements.insert(id.clone(), json!({"name": name, "support": support, "local_xy_m": local_xy, "position_m": position}));
            pending.retain(|other| *other != id);
        }
        if pending.len() == before {
            return Err("Start-area supports form a cycle".into());
        }
    }

    Ok(json!({
        "seed": seed,
        "scene": scene,
        "assets": assets,
        "materials": materials,
        "values": values,
        "placements": placements,
    }))
}

/// Keep sub-centimetre authored objects while guarding degenerate proxy geometry.
pub const MIN_ENV_OBJECT_EXTENT_M: f64 = 0.00001;

fn extract_asset_dims(a: &Value) -> Option<[f64; 3]> {
    if let Some(d) = a.get("dimensions_m").and_then(Value::as_array) {
        if d.len() >= 3 {
            return Some([
                d[0].as_f64().unwrap_or(0.2).max(MIN_ENV_OBJECT_EXTENT_M),
                d[1].as_f64().unwrap_or(0.2).max(MIN_ENV_OBJECT_EXTENT_M),
                d[2].as_f64().unwrap_or(0.2).max(MIN_ENV_OBJECT_EXTENT_M),
            ]);
        }
    }
    if let Some(verts) = a
        .get("mesh")
        .and_then(|m| m.get("vertices"))
        .and_then(Value::as_array)
    {
        let mut lo = [f64::INFINITY; 3];
        let mut hi = [f64::NEG_INFINITY; 3];
        for v in verts {
            if let Some(arr) = v.as_array() {
                if arr.len() >= 3 {
                    for k in 0..3 {
                        if let Some(n) = arr[k].as_f64() {
                            lo[k] = lo[k].min(n);
                            hi[k] = hi[k].max(n);
                        }
                    }
                }
            }
        }
        if lo.iter().all(|v| v.is_finite()) && hi.iter().all(|v| v.is_finite()) {
            return Some([
                (hi[0] - lo[0]).max(MIN_ENV_OBJECT_EXTENT_M),
                (hi[1] - lo[1]).max(MIN_ENV_OBJECT_EXTENT_M),
                (hi[2] - lo[2]).max(MIN_ENV_OBJECT_EXTENT_M),
            ]);
        }
    }
    // Survey assets store measured extents as `dimensions: [{value, unit}, …]` (width, depth, height).
    if let Some(d) = a.get("dimensions").and_then(Value::as_array) {
        let mut out = [0.25f64; 3];
        let mut any = false;
        for k in 0..3 {
            if let Some(value) = d.get(k).and_then(|dim| dim["value"].as_f64()) {
                let unit = match d[k]["unit"].as_str() {
                    Some("mm") => 0.001,
                    Some("cm") => 0.01,
                    Some("in") => 0.0254,
                    _ => 1.0,
                };
                out[k] = (value * unit).max(MIN_ENV_OBJECT_EXTENT_M);
                any = true;
            }
        }
        if any {
            return Some(out);
        }
    }
    if let Some(cols) = a
        .get("colliders")
        .or_else(|| a.get("geometry").and_then(|g| g.get("colliders")))
        .and_then(Value::as_array)
    {
        let mut lo = [f64::INFINITY; 3];
        let mut hi = [f64::NEG_INFINITY; 3];
        for c in cols {
            if let (Some(ctr), Some(sz)) = (
                c.get("center_m").and_then(Value::as_array),
                c.get("size_m").and_then(Value::as_array),
            ) {
                if ctr.len() >= 3 && sz.len() >= 3 {
                    for k in 0..3 {
                        let ck = ctr[k].as_f64().unwrap_or(0.0);
                        let hk = sz[k].as_f64().unwrap_or(0.1) * 0.5;
                        lo[k] = lo[k].min(ck - hk);
                        hi[k] = hi[k].max(ck + hk);
                    }
                }
            }
        }
        if lo.iter().all(|v| v.is_finite()) && hi.iter().all(|v| v.is_finite()) {
            return Some([
                (hi[0] - lo[0]).max(MIN_ENV_OBJECT_EXTENT_M),
                (hi[1] - lo[1]).max(MIN_ENV_OBJECT_EXTENT_M),
                (hi[2] - lo[2]).max(MIN_ENV_OBJECT_EXTENT_M),
            ]);
        }
    }
    None
}

fn point_contacts_env_obj(p: [f32; 3], obj: &NexusEnvObject, margin: f32) -> bool {
    let cx = obj.position_m[0] as f32;
    let cy = obj.position_m[1] as f32;
    let cz = (obj.position_m[2] + obj.dimensions_m[2] * 0.5) as f32;
    let hx = (obj.dimensions_m[0] * 0.5) as f32 + margin;
    let hy = (obj.dimensions_m[1] * 0.5) as f32 + margin;
    let hz = (obj.dimensions_m[2] * 0.5) as f32 + margin;
    let yaw = -(obj.yaw_deg as f32).to_radians();
    let dx = p[0] - cx;
    let dy = p[1] - cy;
    let dz = p[2] - cz;
    let lx = dx * yaw.cos() - dy * yaw.sin();
    let ly = dx * yaw.sin() + dy * yaw.cos();
    lx.abs() <= hx && ly.abs() <= hy && dz.abs() <= hz
}

fn select_nexus_backend() -> &'static (GpuBackend, &'static str) {
    static BACKEND: std::sync::OnceLock<(GpuBackend, &'static str)> = std::sync::OnceLock::new();
    BACKEND.get_or_init(|| {
        #[cfg(target_os = "macos")]
        {
            if std::env::var_os("DOROBOT_NEXUS_FORCE_CPU").is_none() {
                if let Ok(metal) = khal::backend::metal::Metal::new() {
                    return (GpuBackend::Metal(metal), "metal");
                }
            }
        }
        (GpuBackend::Cpu, "cpu")
    })
}

/// Runs a real closed-loop multibody simulation directly in `nexus3d` (Metal GPU or CPU),
/// recording live joint angles, tracking error, operator preview frames, and full AISLE evidence.
pub fn run_native_simulation(req: &NativeSimRequest) -> io::Result<NativeSimOutcome> {
    // A Sneak peek asked for before this run existed (picking Sneak view or another window, or
    // pressing Sneak peek, while idle) has no moment in this run to show. Left pending it would
    // fire on the first step and stand in for the end-of-run frame, pinning the viewport to the
    // start pose. Peeks count from here on.
    if let Some(lv) = &req.live_view {
        let _ = lv.take_sneak_request();
    }
    let stop_requested = || req.cancel.as_ref().is_some_and(|c| c.is_cancelled());
    let stopped =
        || io::Error::new(io::ErrorKind::Interrupted, "Stopped by operator before the run finished");
    if stop_requested() {
        return Err(stopped());
    }
    fs::create_dir_all(&req.out_dir)?;
    let cam_dir = req.out_dir.join("camera");
    if req.record_video {
        fs::create_dir_all(&cam_dir)?;
    } else if cam_dir.exists() {
        let _ = fs::remove_dir_all(&cam_dir);
    }

    let scene = inspect_urdf(&req.robot, &req.urdf_path, &req.out_dir)?;
    let ctrl_bytes = fs::read(&req.controller_path)?;
    let controller_hash = hex_lower(&Sha256::digest(&ctrl_bytes));
    let ctrl: NativeController = serde_json::from_slice(&ctrl_bytes)
        .map_err(|e| io::Error::other(format!("Invalid controller.json: {e}")))?;
    fs::write(req.out_dir.join("controller.json"), &ctrl_bytes)?;

    let (backend, backend_name) = select_nexus_backend();
    let backend_name = *backend_name;

    // Load real robot URDF into NexusState via rapier3d-urdf.
    // Convert high-poly STL collision meshes (e.g. G1's 380k-triangle CAD STLs) to fast OBB
    // proxy colliders so Nexus3D Metal GPU narrow-phase stays fast and hang-free.
    let opts = UrdfLoaderOptions {
        create_colliders_from_collision_shapes: true,
        create_colliders_from_visual_shapes: false,
        apply_imported_mass_props: true,
        make_roots_fixed: true,
        enable_joint_collisions: false,
        mesh_converter: Some(rp::MeshConverter::Obb),
        scale: 1.0,
        shift: rp::Pose::IDENTITY,
        ..Default::default()
    };
    let (mut urdf_robot, parsed_urdf) =
        UrdfRobot::from_file(&req.urdf_path, opts, None).map_err(|e| {
            io::Error::other(format!(
                "rapier3d-urdf failed to load {}: {e}",
                req.urdf_path.display()
            ))
        })?;

    // Load dynamic Nexus environment (coding-agent scene objects, gravity, friction) first
    // so servo gravity-hold gains know whether Earth/custom gravity is active.
    let (nexus_env, environment_source) = load_environment(req)?;
    let gravity_vec = [0.0f32, 0.0f32, nexus_env.gravity_z.clamp(-25.0, 25.0)];
    let has_gravity = gravity_vec[2].abs() > 0.1;

    // Configure acceleration-based motors on the exact free axis of every articulated URDF joint.
    let compliant = req.fixture.eq_ignore_ascii_case("compliant");
    let motor_damping = if compliant {
        12.0
    } else if has_gravity {
        65.0
    } else {
        32.0
    };
    let free_axis_of = |joint: &rp::GenericJoint| -> rp::JointAxis {
        let locked = joint.locked_axes;
        for ax in [
            rp::JointAxis::AngX,
            rp::JointAxis::AngY,
            rp::JointAxis::AngZ,
            rp::JointAxis::LinX,
            rp::JointAxis::LinY,
            rp::JointAxis::LinZ,
        ] {
            if !locked.contains(ax.into()) {
                return ax;
            }
        }
        rp::JointAxis::AngX
    };
    for (rj, uj) in urdf_robot.joints.iter_mut().zip(parsed_urdf.joints.iter()) {
        if matches!(
            uj.joint_type,
            urdf_rs::JointType::Revolute
                | urdf_rs::JointType::Continuous
                | urdf_rs::JointType::Prismatic
        ) {
            let ax = free_axis_of(&rj.joint);
            let max_force = (uj.limit.effort as f32).max(150.0);
            rj.joint
                .set_motor_model(ax, rp::MotorModel::AccelerationBased);
            if has_gravity && uj.name != ctrl.joint {
                // Powered servo hold on non-target joints prevents ragdoll sag under gravity.
                rj.joint.set_motor_position(ax, 0.0, 400.0, 40.0);
            } else {
                rj.joint.set_motor_velocity(ax, 0.0, motor_damping);
            }
            rj.joint.set_motor_max_force(ax, max_force);
        }
    }

    let mut state = NexusState::default();
    // Always insert a non-empty ground plane collider well below both Nano (z >= -0.05m)
    // and G1 humanoid feet (z >= -0.82m) so fixed-root inspection never spawns intersecting
    // the floor while keeping Nexus LBVH broad-phase well-conditioned.
    {
        let floor_body = rp::RigidBodyBuilder::fixed()
            .translation(rp::Vector::new(0.0, 0.0, -1.5))
            .build();
        let floor_col = rp::ColliderBuilder::cuboid(5.0, 5.0, 0.05).build();
        state.insert_rigid_body(floor_body, floor_col);
    }

    // Insert every scene object BEFORE the URDF robot so all fixed environment bodies
    // occupy indices `0..env_body_count` and all URDF multibody links occupy `env_body_count..`!
    for obj in &nexus_env.objects {
        let px = obj.position_m[0] as f32;
        let py = obj.position_m[1] as f32;
        let pz = obj.position_m[2] as f32;
        let dx = (obj.dimensions_m[0] as f32).max(MIN_ENV_OBJECT_EXTENT_M as f32);
        let dy = (obj.dimensions_m[1] as f32).max(MIN_ENV_OBJECT_EXTENT_M as f32);
        let dz = (obj.dimensions_m[2] as f32).max(MIN_ENV_OBJECT_EXTENT_M as f32);
        let yaw_rad = (obj.yaw_deg as f32).to_radians();
        let body = rp::RigidBodyBuilder::fixed()
            .translation(rp::Vector::new(px, py, pz + dz * 0.5))
            .rotation(rp::Vector::new(0.0, 0.0, yaw_rad))
            .build();
        let col = rp::ColliderBuilder::cuboid(dx * 0.5, dy * 0.5, dz * 0.5)
            .friction(obj.friction.clamp(0.05, 2.0))
            .build();
        state.insert_rigid_body(body, col);
    }
    let env_body_count = state.rbd_world_mut(0).bodies.len();

    let world = state.rbd_world_mut(0);
    let handles = urdf_robot.insert_using_multibody_joints(
        &mut world.bodies,
        &mut world.colliders,
        &mut world.multibody_joints,
        UrdfMultibodyOptions::DISABLE_SELF_CONTACTS,
    );

    // Build parent-child body index edges using exact post-insert world body indices
    // so the operator camera renders a true articulated robot skeleton.
    let body_index_by_handle: std::collections::HashMap<rp::RigidBodyHandle, usize> = world
        .bodies
        .iter()
        .enumerate()
        .map(|(idx, (h, _))| (h, idx))
        .collect();
    let body_edges: Vec<(usize, usize, bool)> = handles
        .joints
        .iter()
        .zip(parsed_urdf.joints.iter())
        .filter_map(|(jh, uj)| {
            let p = *body_index_by_handle.get(&jh.link1)?;
            let c = *body_index_by_handle.get(&jh.link2)?;
            Some((p, c, uj.name == ctrl.joint))
        })
        .collect();

    // Map rigid body handle -> URDF joint name (for child link of each URDF joint).
    let mut name_by_body: std::collections::HashMap<rp::RigidBodyHandle, String> =
        std::collections::HashMap::new();
    for (jh, uj) in handles.joints.iter().zip(parsed_urdf.joints.iter()) {
        name_by_body.insert(jh.link2, uj.name.clone());
    }

    // Mirror `multibody_from_rapier.rs` exact link_id & assembly_counter layout (dropping fixed root's 6 DoFs)!
    let mut target_link_id: u32 = 1;
    let mut target_dof_idx: usize = 0;
    let mut target_axis = rp::JointAxis::AngX;
    let mut mb_dof_by_joint: Vec<(String, u32, usize, rp::JointAxis)> = Vec::new();
    let mut global_link_id = 0u32;
    let mut global_dof_idx = 0usize;
    for mb in world.multibody_joints.multibodies() {
        let root_is_dynamic = mb
            .link(0)
            .and_then(|r| world.bodies.get(r.rigid_body_handle()))
            .map(|rb| rb.is_dynamic())
            .unwrap_or(false);
        for (link_idx, link) in mb.links().enumerate() {
            let link_ndofs = if link_idx == 0 && !root_is_dynamic {
                0usize
            } else {
                link.joint().ndofs()
            };
            if link_ndofs > 0 {
                if let Some(jname) = name_by_body.get(&link.rigid_body_handle()) {
                    let ax = free_axis_of(&link.joint().data);
                    mb_dof_by_joint.push((jname.clone(), global_link_id, global_dof_idx, ax));
                    if jname == &ctrl.joint {
                        target_link_id = global_link_id;
                        target_dof_idx = global_dof_idx;
                        target_axis = ax;
                    }
                }
            }
            global_link_id += 1;
            global_dof_idx += link_ndofs;
        }
    }

    let dt = 0.01f32;
    let mut pipeline = NexusPipeline::default();
    let total_steps = ctrl.steps.max(61);
    let ramp_steps = (total_steps / 2).max(20) as f32;
    let requested = ctrl.delta_rad as f32;

    let target_limits = scene
        .joints
        .iter()
        .find(|j| j.name == ctrl.joint)
        .map(|j| {
            (
                j.limits.lower.unwrap_or(-std::f64::consts::PI) as f32,
                j.limits.upper.unwrap_or(std::f64::consts::PI) as f32,
                j.limits.velocity.max(0.5) as f32,
            )
        })
        .unwrap_or((-3.14, 3.14, 5.0));

    let scene_joint_names: Vec<String> = scene.joints.iter().map(|j| j.name.clone()).collect();
    let target_scene_idx = scene_joint_names
        .iter()
        .position(|n| n == &ctrl.joint)
        .unwrap_or(0);

    let record_fps = req.record_fps.clamp(1, 60);
    let record_stride = ((1.0 / dt).round() as usize / record_fps as usize).max(1);
    let pace_allowed = std::env::var_os("DOROBOT_UX_REPORT").is_none()
        && std::env::var_os("DOROBOT_NEXUS_NO_PACE").is_none();

    let ndofs_total = global_dof_idx.max(1);
    let (trajectory, samples, measured_final, within_limits, env_contacts, video_frames, robot_trace) =
        pollster::block_on(async {
        state
            .finalize(backend)
            .await
            .map_err(|e| io::Error::other(format!("Nexus finalize failed ({backend_name}): {e:?}")))?;
        pipeline
            .preload_pipelines(backend, NexusPipelineMask::RBD)
            .map_err(|e| io::Error::other(format!("Nexus pipeline init failed: {e:?}")))?;

        if let Some(rbd) = state.rbd.as_mut() {
            rbd.set_gravity(backend, gravity_vec);
            rbd.multibodies_mut().set_gravity(backend, gravity_vec);
            rbd.multibodies_mut().set_dt(backend, dt);
        }

        let mut traj = Vec::new();
        let mut samples = Vec::new();
        let mut q_dofs = vec![0.0f32; ndofs_total];
        let mut v_dofs = vec![0.0f32; ndofs_total];
        let mut within_limits = true;
        let mut video_frame_idx = 0usize;
        let mut preview_tick = 0u32;
        let mut sneak_rendered = 0usize;
        let mut last_live_frame_at: Option<Instant> = None;
        let mut last_measured = 0.0f32;
        let mut env_contacts: std::collections::BTreeMap<String, usize> =
            std::collections::BTreeMap::new();
        let mut integral_err = 0.0f32;
        let mut invalid_steps = 0usize;
        let mut first_invalid_step: Option<usize> = None;
        let mut robot_trace: Vec<Value> = Vec::new();

        for step in 1..=total_steps {
            // Stop run / Cancel trial: end here, before another step, frame or progress update.
            if stop_requested() {
                return Err(stopped());
            }
            let alpha = ((step - 1) as f32 / ramp_steps).clamp(0.0, 1.0);
            // Smooth cubic ramp target trajectory
            let target_rel = requested * (3.0 * alpha * alpha - 2.0 * alpha * alpha * alpha);

            let q_rel = q_dofs.get(target_dof_idx).copied().unwrap_or(0.0);
            let qd = v_dofs.get(target_dof_idx).copied().unwrap_or(0.0);
            last_measured = q_rel;

            if q_rel < target_limits.0 - 0.02 || q_rel > target_limits.1 + 0.02 {
                within_limits = false;
            }

            // Closed-loop PID velocity command driven into Nexus GPU multibody motor constraint.
            // Integral gravity-compensation activates when gravity is non-zero so healthy servos
            // hold commanded joint angles under Earth gravity (-9.81 m/s^2) without steady-state sag,
            // while intentionally weak kp or obstacle collisions still genuinely fail.
            let err = target_rel - q_rel;
            let kp = if compliant { ctrl.kp * 0.72 } else { ctrl.kp };
            let ki = if has_gravity { kp * 5.0 } else { 0.0 };
            if has_gravity {
                integral_err = (integral_err + err * dt).clamp(-0.35, 0.35);
            }
            let cmd_vel = (kp * err + ki * integral_err - ctrl.kd * qd)
                .clamp(-target_limits.2, target_limits.2);
            let _ = state.set_multibody_motor_velocity(
                backend,
                0,
                target_link_id,
                target_axis,
                cmd_vel,
            );

            if req.robot_trace {
                let mut positions = vec![0.0f64; scene_joint_names.len()];
                let mut commanded = vec![0.0f64; scene_joint_names.len()];
                for (name, _, dof_off, _) in &mb_dof_by_joint {
                    if let Some(pos) = scene_joint_names.iter().position(|n| n == name) {
                        positions[pos] = q_dofs.get(*dof_off).copied().unwrap_or(0.0) as f64;
                    }
                }
                if target_scene_idx < positions.len() {
                    positions[target_scene_idx] = q_rel as f64;
                    commanded[target_scene_idx] = target_rel as f64;
                }
                robot_trace.push(json!({
                    "physics_step": step,
                    "target_joint": ctrl.joint,
                    "joints": scene_joint_names,
                    "positions_rad": positions,
                    "commanded": commanded,
                    "commanded_velocity": cmd_vel as f64,
                }));
            }

            let is_sample_step = (step - 1) % 5 == 0 || step == total_steps;
            let need_record_frame =
                req.record_video && ((step - 1) % record_stride == 0 || step == total_steps);

            // Evaluate live/sneak preview cadence dynamically on every step so operator toggles
            // (Off / Sneak / Live, view window, FPS vs sim-step stride) apply immediately mid-run.
            let (need_live_preview, live_window, pace_interval_ms) =
                if let Some(lv) = &req.live_view {
                    let win = lv.window();
                    match lv.mode() {
                        LiveViewMode::Off => (false, win, 0u64),
                        LiveViewMode::Sneak => {
                            let asked = lv.take_sneak_request();
                            let capture = asked || (step == total_steps && sneak_rendered == 0);
                            (capture, win, 0u64)
                        }
                        LiveViewMode::Live => match lv.cadence_basis() {
                            LiveCadenceBasis::SimSteps => {
                                let stride = lv.sim_step_stride().max(1);
                                let hit = (step - 1) % stride == 0 || step == total_steps;
                                (hit, win, 0u64)
                            }
                            LiveCadenceBasis::Fps => {
                                let fps = lv.target_fps().clamp(1, 60);
                                let stride = ((1.0 / dt).round() as usize / fps as usize).max(1);
                                let hit = (step - 1) % stride == 0 || step == total_steps;
                                let ms = (1000 / fps as u64).max(16);
                                (hit, win, if pace_allowed && hit { ms } else { 0 })
                            }
                        },
                    }
                } else {
                    (need_record_frame, SimViewWindow::Operator, 0u64)
                };

            let need_contact_check = is_sample_step && !nexus_env.objects.is_empty();
            let need_poses = need_contact_check || need_record_frame || need_live_preview;

            let body_poses = if need_poses {
                if let Some(rbd) = state.rbd.as_ref() {
                    backend
                        .slow_read_vec(rbd.body_poses().buffer())
                        .await
                        .unwrap_or_default()
                } else {
                    Vec::new()
                }
            } else {
                Vec::new()
            };

            let mut frame_contacted: std::collections::HashSet<String> =
                std::collections::HashSet::new();
            if !nexus_env.objects.is_empty() && body_poses.len() > env_body_count {
                for pose in body_poses.iter().skip(env_body_count) {
                    let p = pose.translation;
                    if !p.x.is_finite() || !p.y.is_finite() || !p.z.is_finite() {
                        continue;
                    }
                    for obj in &nexus_env.objects {
                        if point_contacts_env_obj([p.x, p.y, p.z], obj, 0.045) {
                            frame_contacted.insert(obj.name.clone());
                        }
                    }
                }
                if need_contact_check {
                    for name in &frame_contacted {
                        *env_contacts.entry(name.clone()).or_insert(0) += 1;
                    }
                }
            }

            // Record every 5th step (25 synchronized trajectory & joint observations for 121 steps).
            if is_sample_step {
                traj.push(json!({
                    "step": step,
                    "target_rad": target_rel as f64,
                    "measured_rad": q_rel as f64,
                }));

                // Build full joint-angle state & action vectors aligned with scene.joints.
                let mut j_state = vec![0.0f64; scene_joint_names.len()];
                let mut j_action = vec![0.0f64; scene_joint_names.len()];
                for (name, _, dof_off, _) in &mb_dof_by_joint {
                    if let Some(pos) = scene_joint_names.iter().position(|n| n == name) {
                        j_state[pos] = q_dofs.get(*dof_off).copied().unwrap_or(0.0) as f64;
                    }
                }
                if target_scene_idx < j_state.len() {
                    j_state[target_scene_idx] = q_rel as f64;
                    j_action[target_scene_idx] = target_rel as f64;
                }
                samples.push(json!({
                    "step": step,
                    "state": j_state,
                    "action": j_action,
                }));
                let _ = atomic_write_json(
                    &req.out_dir.join("progress.json"),
                    &json!({
                        "step": step,
                        "total_steps": total_steps,
                        "target_rad": target_rel as f64,
                        "measured_rad": q_rel as f64,
                        "env_objects": nexus_env.objects.len(),
                        "env_contacts": env_contacts.len(),
                        "video_trace": req.record_video,
                        "video_frames": video_frame_idx,
                        "live_window": live_window.label(),
                    }),
                );
            }

            // Render recorded operator video trace and/or live preview window (sharing 1 render if same view).
            let preview_path = req.out_dir.join("preview.rgb");
            let latest_path = req.out_dir.join("frame.png");
            if need_record_frame && need_live_preview && live_window == SimViewWindow::Operator {
                preview_tick = preview_tick.saturating_add(1);
                if req.live_view.as_ref().is_some_and(|l| l.mode() == LiveViewMode::Sneak) {
                    sneak_rendered += 1;
                }
                let cam_png = cam_dir.join(format!("{video_frame_idx:06}.png"));
                render_sim_frame(
                    &body_poses,
                    &body_edges,
                    &nexus_env,
                    &frame_contacted,
                    q_rel,
                    target_rel,
                    &req.robot,
                    backend_name,
                    step,
                    video_frame_idx,
                    preview_tick,
                    SimViewWindow::Operator,
                    Some(&cam_png),
                    Some(&latest_path),
                    Some(&preview_path),
                );
                video_frame_idx += 1;
            } else {
                if need_record_frame {
                    let cam_png = cam_dir.join(format!("{video_frame_idx:06}.png"));
                    render_sim_frame(
                        &body_poses,
                        &body_edges,
                        &nexus_env,
                        &frame_contacted,
                        q_rel,
                        target_rel,
                        &req.robot,
                        backend_name,
                        step,
                        video_frame_idx,
                        preview_tick,
                        SimViewWindow::Operator,
                        Some(&cam_png),
                        Some(&latest_path),
                        None,
                    );
                    video_frame_idx += 1;
                }
                if need_live_preview {
                    preview_tick = preview_tick.saturating_add(1);
                    if req.live_view.as_ref().is_some_and(|l| l.mode() == LiveViewMode::Sneak) {
                        sneak_rendered += 1;
                    }
                    render_sim_frame(
                        &body_poses,
                        &body_edges,
                        &nexus_env,
                        &frame_contacted,
                        q_rel,
                        target_rel,
                        &req.robot,
                        backend_name,
                        step,
                        video_frame_idx.saturating_sub(1),
                        preview_tick,
                        live_window,
                        None,
                        None,
                        Some(&preview_path),
                    );
                }
            }

            if pace_interval_ms > 0 && step < total_steps {
                let target = Duration::from_millis(pace_interval_ms.min(250));
                if let Some(prev) = last_live_frame_at {
                    let elapsed = prev.elapsed();
                    if elapsed < target {
                        let mut rem = target - elapsed;
                        while rem > Duration::ZERO {
                            if stop_requested()
                                || req.live_view.as_ref().is_some_and(|lv| {
                                    lv.mode() != LiveViewMode::Live
                                        || lv.cadence_basis() != LiveCadenceBasis::Fps
                                })
                            {
                                break;
                            }
                            let chunk = rem.min(Duration::from_millis(12));
                            std::thread::sleep(chunk);
                            rem = rem.saturating_sub(chunk);
                        }
                    }
                }
                last_live_frame_at = Some(Instant::now());
            }

            // Advance real Nexus GPU/CPU multibody dynamics + constraints by 1 step (dt = 0.01s).
            pipeline
                .simulate(backend, &mut state, None)
                .await
                .map_err(|e| io::Error::other(format!("Nexus simulate step {step} failed: {e:?}")))?;
            let _ = backend.synchronize();

            // Read back the solver's exact post-step generalized velocities (`dof_state[0..ndofs]`)
            // and integrate identically to `nexus_rbd_shaders/dynamics/multibody/integrate.rs` (`q += v * dt`).
            if let Some(rbd) = state.rbd.as_ref() {
                if let Ok(dof_state) = backend
                    .slow_read_vec::<f32>(rbd.multibodies().dof_state().buffer())
                    .await
                {
                    // NaN or infinite velocities mean the solver has lost the robot state. They are
                    // skipped here and counted: see the check after the loop.
                    if dof_state.iter().take(ndofs_total).any(|v| !v.is_finite()) {
                        invalid_steps += 1;
                        first_invalid_step.get_or_insert(step);
                    }
                    for i in 0..ndofs_total.min(dof_state.len()) {
                        let v = dof_state[i];
                        if v.is_finite() {
                            v_dofs[i] = v.clamp(-25.0, 25.0);
                            q_dofs[i] += v_dofs[i] * dt;
                        }
                    }
                }
            }
        }
        // A robot pushed into an obstacle can blow the solver up; that run fails on the contact
        // it recorded. With no contact to explain it, a lost robot state says nothing about the
        // controller: a joint that "did not move" must not be scored as a failed task. (An
        // optimized build of `nexus_rbd_shaders3d` loses the state on the CPU backend in every
        // run: see the profile note in the root Cargo.toml.)
        if let Some(first) = first_invalid_step.filter(|_| env_contacts.is_empty()) {
            return Err(io::Error::other(format!(
                "The {backend_name} physics backend returned invalid joint velocities from step {first} on ({invalid_steps} of {total_steps} steps). The run was not scored."
            )));
        }
        Ok::<_, io::Error>((
            traj,
            samples,
            last_measured as f64,
            within_limits,
            env_contacts,
            video_frame_idx,
            robot_trace,
        ))
    })?;

    // From here on the run is finished and its files are written as one outcome: a stop that
    // arrives later no longer applies, a stop that arrived earlier leaves no result behind.
    if req.cancel.as_ref().is_some_and(|c| !c.begin_publishing()) {
        return Err(stopped());
    }

    let tolerance = 0.015f64;
    let task_success =
        within_limits && (measured_final - ctrl.delta_rad).abs() <= tolerance && env_contacts.is_empty();
    let frames = samples.len();

    atomic_write_json(&req.out_dir.join("trajectory.json"), &Value::Array(trajectory))?;
    let trace_path = req.out_dir.join("robot-trace.jsonl");
    if req.robot_trace {
        let mut lines = String::new();
        for point in &robot_trace {
            lines.push_str(&point.to_string());
            lines.push('\n');
        }
        fs::write(&trace_path, lines)?;
    } else if trace_path.exists() {
        let _ = fs::remove_file(&trace_path);
    }
    atomic_write_json(
        &req.out_dir.join("recording.json"),
        &json!({
            "fps": record_fps,
            "dt_s": (dt as f64 * 1e6).round() / 1e6,
            "robot_trace": req.robot_trace,
            "video_trace": req.record_video,
            "video_frames": video_frames,
            "joints": scene_joint_names,
            "samples": samples,
        }),
    )?;
    atomic_write_json(
        &req.out_dir.join("source.json"),
        &json!({
            "adapter": "dorobot-nexus-native",
            "controller_sha256": controller_hash,
            "backend": backend_name,
            "fixture_profile": req.fixture,
            "gravity_z": nexus_env.gravity_z,
            "friction": nexus_env.friction,
            "environment_objects": nexus_env.objects.len(),
            "environment_source": environment_source,
            "video_trace": req.record_video,
            "video_fps": record_fps,
            "nexus": "0.4.0-native-rust",
            "fixture": format!("fixed-base Nexus3D (g={:.2} m/s^2, {} env objects)", nexus_env.gravity_z, nexus_env.objects.len())
        }),
    )?;

    let env_summary: Vec<Value> = nexus_env
        .objects
        .iter()
        .map(|o| {
            json!({
                "name": o.name,
                "position_m": o.position_m,
                "dimensions_m": o.dimensions_m,
                "yaw_deg": o.yaw_deg,
            })
        })
        .collect();
    let contact_error = (!env_contacts.is_empty()).then(|| {
        let parts: Vec<String> = env_contacts
            .iter()
            .map(|(k, n)| format!("{k} ({n} observations)"))
            .collect();
        format!("Robot contacted environment obstacle: {}", parts.join(", "))
    });
    let mut result_json = json!({
        "robot": req.robot,
        "recording": true,
        "video_trace": req.record_video,
        "video_fps": record_fps,
        "video_frames": video_frames,
        "task_success": task_success,
        "tolerance_rad": tolerance,
        "frames": frames,
        "steps": total_steps,
        "joint": ctrl.joint,
        "measured_delta": measured_final,
        "requested_delta": ctrl.delta_rad,
        "within_limits": within_limits,
        "fixture": req.fixture,
        "gravity_z": nexus_env.gravity_z,
        "friction": nexus_env.friction,
        "environment_objects": env_summary,
        "environment_source": environment_source,
        "environment_contacts": env_contacts,
        "backend": backend_name,
        "engine": "nexus3d-native",
        "model_hash": scene.model_hash,
        "controller_hash": controller_hash,
    });
    if let Some(err) = contact_error {
        result_json["error"] = Value::String(err);
    }
    atomic_write_json(&req.out_dir.join("result.json"), &result_json)?;

    Ok(NativeSimOutcome {
        backend: backend_name.to_owned(),
        task_success,
        joint: ctrl.joint,
        requested_delta: ctrl.delta_rad,
        measured_delta: measured_final,
        within_limits,
        steps: total_steps,
        frames,
        result_json,
    })
}

/// Renders a crisp 640x400 simulation window frame directly from live Nexus 3D body poses
/// (pure Rust) for any selected camera window (`Operator`, `TopDown`, `SideProfile`, `RobotHead`).
#[allow(clippy::too_many_arguments)]
fn render_sim_frame(
    poses: &[nexus3d::rbd::math::Pose],
    edges: &[(usize, usize, bool)],
    env: &NexusEnvironment,
    contacted: &std::collections::HashSet<String>,
    q_rel: f32,
    target_rel: f32,
    robot: &str,
    backend_name: &str,
    step: usize,
    frame_idx: usize,
    preview_tick: u32,
    view: SimViewWindow,
    cam_png: Option<&Path>,
    latest_png: Option<&Path>,
    preview_rgb: Option<&Path>,
) {
    let w: u32 = 640;
    let h: u32 = 400;
    let mut rgb = vec![0u8; (w * h * 3) as usize];

    // Deep studio gradient backdrop matching AISLE Studio viewport
    for y in 0..h {
        let t = y as f32 / h as f32;
        let (r0, g0, b0) = match view {
            SimViewWindow::TopDown => (20.0, 26.0, 34.0),
            SimViewWindow::RobotHead => (18.0, 24.0, 32.0),
            _ => (24.0, 29.0, 40.0),
        };
        let r = (r0 + t * 14.0) as u8;
        let g = (g0 + t * 16.0) as u8;
        let b = (b0 + t * 22.0) as u8;
        for x in 0..w {
            let idx = ((y * w + x) * 3) as usize;
            rgb[idx] = r;
            rgb[idx + 1] = g;
            rgb[idx + 2] = b;
        }
    }

    let is_g1 = robot.eq_ignore_ascii_case("G1");
    let floor_z = if is_g1 { -0.78f32 } else { 0.0f32 };
    let (yaw, pitch, cam_dist, z_center, focal) = match view {
        SimViewWindow::Operator => (
            if is_g1 { -2.35f32 } else { 0.68f32 },
            0.34f32,
            if is_g1 { 2.55f32 } else { 2.05f32 },
            if is_g1 { -0.05f32 } else { 0.38f32 },
            390.0f32,
        ),
        SimViewWindow::TopDown => (
            0.0f32,
            1.48f32,
            if is_g1 { 2.85f32 } else { 2.45f32 },
            floor_z + 0.15f32,
            370.0f32,
        ),
        SimViewWindow::SideProfile => (
            if is_g1 { -1.57f32 } else { 0.0f32 },
            0.08f32,
            if is_g1 { 2.55f32 } else { 2.10f32 },
            if is_g1 { -0.05f32 } else { 0.38f32 },
            395.0f32,
        ),
        SimViewWindow::RobotHead => (
            if is_g1 { -2.85f32 } else { 1.15f32 },
            0.22f32,
            if is_g1 { 1.48f32 } else { 1.30f32 },
            if is_g1 { 0.24f32 } else { 0.54f32 },
            430.0f32,
        ),
    };

    let project = |px: f32, py: f32, pz: f32| -> (i32, i32, f32) {
        let rx = px * yaw.cos() - py * yaw.sin();
        let ry = px * yaw.sin() + py * yaw.cos();
        let rz = pz - z_center;
        let cx = rx;
        let cy = ry * pitch.sin() + rz * pitch.cos();
        let depth = ry * pitch.cos() - rz * pitch.sin() + cam_dist;
        let scale = focal / depth.max(0.35);
        let sx = (w as f32 * 0.50 + cx * scale) as i32;
        let sy = (h as f32 * 0.52 - cy * scale) as i32;
        (sx, sy, depth)
    };

    // Draw subtle ground plane grid & RGB world origin triad
    for g in -5..=5 {
        let f = g as f32 * 0.25;
        let col = if g == 0 { [66, 78, 102] } else { [42, 49, 66] };
        draw_line(&mut rgb, w, h, project(f, -1.25, floor_z), project(f, 1.25, floor_z), col);
        draw_line(&mut rgb, w, h, project(-1.25, f, floor_z), project(1.25, f, floor_z), col);
    }
    let o0 = project(0.0, 0.0, floor_z);
    draw_thick_line(&mut rgb, w, h, o0, project(0.32, 0.0, floor_z), 1, [220, 82, 82]);
    draw_thick_line(&mut rgb, w, h, o0, project(0.0, 0.32, floor_z), 1, [82, 200, 120]);

    // Ground shadow ellipse beneath robot
    let shadow_c = project(0.0, 0.0, floor_z);
    for dy in -18..=18 {
        for dx in -56..=56 {
            let nx = dx as f32 / 56.0;
            let ny = dy as f32 / 18.0;
            if nx * nx + ny * ny <= 1.0 {
                let x = shadow_c.0 + dx;
                let y = shadow_c.1 + dy;
                if x >= 0 && x < w as i32 && y >= 0 && y < h as i32 {
                    let k = 0.55 + 0.45 * (nx * nx + ny * ny);
                    let idx = ((y as u32 * w + x as u32) * 3) as usize;
                    rgb[idx] = (rgb[idx] as f32 * k) as u8;
                    rgb[idx + 1] = (rgb[idx + 1] as f32 * k) as u8;
                    rgb[idx + 2] = (rgb[idx + 2] as f32 * k) as u8;
                }
            }
        }
    }

    // Draw all live Nexus 3D environment objects (tables, cubes, obstacles) as 3D shaded wireframes!
    for obj in &env.objects {
        let cx = obj.position_m[0] as f32;
        let cy = obj.position_m[1] as f32;
        let z0 = obj.position_m[2] as f32;
        let z1 = (obj.position_m[2] + obj.dimensions_m[2]) as f32;
        let hx = (obj.dimensions_m[0] * 0.5) as f32;
        let hy = (obj.dimensions_m[1] * 0.5) as f32;
        let yaw = (obj.yaw_deg as f32).to_radians();
        let rot = |lx: f32, ly: f32, lz: f32| -> (i32, i32, f32) {
            let wx = cx + lx * yaw.cos() - ly * yaw.sin();
            let wy = cy + lx * yaw.sin() + ly * yaw.cos();
            project(wx, wy, lz)
        };
        let corners = [
            rot(-hx, -hy, z0),
            rot(hx, -hy, z0),
            rot(hx, hy, z0),
            rot(-hx, hy, z0),
            rot(-hx, -hy, z1),
            rot(hx, -hy, z1),
            rot(hx, hy, z1),
            rot(-hx, hy, z1),
        ];
        let is_hit = contacted.contains(&obj.name);
        let col = if is_hit {
            [255, 69, 58] // Bright crimson collision highlight!
        } else {
            match obj.color.as_deref().unwrap_or("") {
                "red" => [235, 92, 82],
                "blue" => [72, 160, 255],
                "green" => [68, 214, 118],
                "wood" => [186, 140, 92],
                _ => [140, 154, 178],
            }
        };
        let thick = if is_hit { 3 } else { 2 };
        for &(a, b) in &[
            (0, 1), (1, 2), (2, 3), (3, 0),
            (4, 5), (5, 6), (6, 7), (7, 4),
            (0, 4), (1, 5), (2, 6), (3, 7),
        ] {
            draw_thick_line(&mut rgb, w, h, corners[a], corners[b], thick, col);
        }
        if is_hit {
            // Diagonal warning cross on top face when obstacle is contacted!
            draw_thick_line(&mut rgb, w, h, corners[4], corners[6], 2, [255, 180, 64]);
            draw_thick_line(&mut rgb, w, h, corners[5], corners[7], 2, [255, 180, 64]);
        }
    }

    // Draw mobile base chassis silhouette for Adora Nano so its body reads immediately
    if !is_g1 {
        let base_pts = [
            project(-0.18, -0.26, 0.04),
            project(0.18, -0.26, 0.04),
            project(0.18, 0.26, 0.04),
            project(-0.18, 0.26, 0.04),
            project(-0.18, -0.26, 0.28),
            project(0.18, -0.26, 0.28),
            project(0.18, 0.26, 0.28),
            project(-0.18, 0.26, 0.28),
        ];
        // Chassis wireframe + shaded vertical pillars
        for &(a, b) in &[
            (0, 1), (1, 2), (2, 3), (3, 0),
            (4, 5), (5, 6), (6, 7), (7, 4),
            (0, 4), (1, 5), (2, 6), (3, 7),
        ] {
            draw_thick_line(&mut rgb, w, h, base_pts[a], base_pts[b], 2, [198, 206, 220]);
        }
    }

    // Painter-sort real parent-child URDF kinematic edges back-to-front!
    let mut segs: Vec<(f32, usize, usize, bool)> = edges
        .iter()
        .filter_map(|&(p, c, is_target)| {
            // Skip floor body (idx 0)
            if p == 0 || c == 0 {
                return None;
            }
            let pa = poses.get(p)?.translation;
            let pb = poses.get(c)?.translation;
            if !pa.x.is_finite() || !pb.x.is_finite() {
                return None;
            }
            let (_, _, da) = project(pa.x, pa.y, pa.z);
            let (_, _, db) = project(pb.x, pb.y, pb.z);
            Some(((da + db) * 0.5, p, c, is_target))
        })
        .collect();
    segs.sort_by(|a, b| b.0.total_cmp(&a.0));

    let mut active_anchor: Option<(f32, f32, f32)> = None;
    for (depth, p, c, is_target) in &segs {
        let pa = poses[*p].translation;
        let pb = poses[*c].translation;
        let a = project(pa.x, pa.y, pa.z);
        let b = project(pb.x, pb.y, pb.z);
        if *is_target {
            active_anchor = Some((pb.x, pb.y, pb.z));
        }
        let thickness = ((11.0 / depth.max(0.9)) as i32).clamp(3, 8);
        let col = if *is_target {
            [56, 214, 232] // Cyan highlight for actively controlled joint link
        } else if is_g1 {
            [176, 188, 206] // Unitree G1 silver-slate skeleton
        } else if pa.z > 0.30 || pb.z > 0.30 {
            [244, 146, 36] // Adora Nano signature articulated orange arms
        } else {
            [196, 204, 218] // Adora Nano white/silver chassis & mast
        };
        draw_thick_line(&mut rgb, w, h, a, b, thickness, col);
        let hub_r = (thickness + 2).clamp(4, 10);
        let hub_col = if *is_target {
            [92, 238, 255]
        } else if is_g1 {
            [68, 162, 245]
        } else {
            [46, 54, 68]
        };
        draw_disc(&mut rgb, w, h, b.0, b.1, hub_r, hub_col);
    }

    // Draw live controlled-joint target (dashed ghost) & measured (bright cyan/amber) articulation indicator
    let (ax, ay, az) = active_anchor.unwrap_or(if is_g1 {
        (0.0, 0.22, 0.28)
    } else {
        (0.16, 0.16, 0.56)
    });
    let joint_pt = project(ax, ay, az);
    let tgt_end = project(ax + 0.28 * target_rel.cos(), ay, az + 0.28 * target_rel.sin());
    let cur_end = project(ax + 0.28 * q_rel.cos(), ay, az + 0.28 * q_rel.sin());
    draw_line(&mut rgb, w, h, joint_pt, tgt_end, [110, 180, 255]);
    draw_thick_line(&mut rgb, w, h, joint_pt, cur_end, 4, [255, 198, 48]);
    draw_disc(&mut rgb, w, h, joint_pt.0, joint_pt.1, 7, [255, 255, 255]);
    draw_disc(&mut rgb, w, h, cur_end.0, cur_end.1, 8, [56, 224, 236]);

    if view == SimViewWindow::RobotHead {
        // Subtle onboard head-camera reticle overlay
        let cx = (w / 2) as i32;
        let cy = (h / 2) as i32;
        let rc = [90, 210, 235];
        draw_line(&mut rgb, w, h, (cx - 14, cy, 1.0), (cx - 5, cy, 1.0), rc);
        draw_line(&mut rgb, w, h, (cx + 5, cy, 1.0), (cx + 14, cy, 1.0), rc);
        draw_line(&mut rgb, w, h, (cx, cy - 14, 1.0), (cx, cy - 5, 1.0), rc);
        draw_line(&mut rgb, w, h, (cx, cy + 5, 1.0), (cx, cy + 14, 1.0), rc);
    }

    // Top-left window badge showing which simulation camera window is rendered
    let tag = view.hud_tag();
    let badge_w = (tag.len() as u32 * 7 + 16).min(w);
    for y in 10..28 {
        for x in 10..(10 + badge_w).min(w) {
            let idx = ((y * w + x) * 3) as usize;
            rgb[idx] = ((rgb[idx] as u16 * 35) / 100) as u8;
            rgb[idx + 1] = ((rgb[idx + 1] as u16 * 40) / 100) as u8;
            rgb[idx + 2] = ((rgb[idx + 2] as u16 * 50) / 100) as u8;
        }
    }
    draw_hud_text(&mut rgb, w, h, 18, 16, tag, [156, 224, 245]);

    // Clean translucent bottom telemetry HUD strip (rendered in dark slate)
    let hud_y0 = h.saturating_sub(30);
    for y in hud_y0..h {
        for x in 0..w {
            let idx = ((y * w + x) * 3) as usize;
            rgb[idx] = ((rgb[idx] as u16 * 35) / 100) as u8;
            rgb[idx + 1] = ((rgb[idx + 1] as u16 * 35) / 100) as u8;
            rgb[idx + 2] = ((rgb[idx + 2] as u16 * 38) / 100) as u8;
        }
    }
    // Thin top accent line on HUD strip
    for x in 0..w {
        let idx = ((hud_y0 * w + x) * 3) as usize;
        rgb[idx] = 56;
        rgb[idx + 1] = 68;
        rgb[idx + 2] = 88;
    }
    // Live status dot (red on obstacle contact, green when clear) + crisp bitmap telemetry HUD
    let dot_col = if contacted.is_empty() {
        [48, 209, 88]
    } else {
        [255, 69, 58]
    };
    draw_disc(&mut rgb, w, h, 16, (hud_y0 + 15) as i32, 4, dot_col);
    let hud_text = if !contacted.is_empty() {
        format!(
            "NEXUS3D {}  {}  S{:03}  Q {:+.3}  OBJ {}  CONTACT",
            backend_name.to_uppercase(),
            robot.to_uppercase(),
            step,
            q_rel,
            env.objects.len()
        )
    } else if !env.objects.is_empty() || env.gravity_z.abs() > 0.05 {
        format!(
            "NEXUS3D {}  {}  S{:03}  Q {:+.3}  OBJ {}  G {:.1}",
            backend_name.to_uppercase(),
            robot.to_uppercase(),
            step,
            q_rel,
            env.objects.len(),
            env.gravity_z
        )
    } else {
        format!(
            "NEXUS3D {}  {}  S{:03}  Q {:+.4} RAD  F{:02}",
            backend_name.to_uppercase(),
            robot.to_uppercase(),
            step,
            q_rel,
            frame_idx + 1
        )
    };
    draw_hud_text(&mut rgb, w, h, 28, hud_y0 + 11, &hud_text, [218, 226, 238]);

    // Encode PNGs only when video trace recording is enabled for this frame.
    if cam_png.is_some() || latest_png.is_some() {
        if let Some(img) = image::RgbImage::from_raw(w, h, rgb.clone()) {
            if let Some(p) = cam_png {
                let _ = img.save(p);
            }
            if let Some(p) = latest_png {
                let _ = img.save(p);
            }
        }
    }
    // Write raw RGB preview (4-byte big-endian monotonic tick + RGB24) only when live/sneak preview is active.
    if let Some(preview_rgb) = preview_rgb {
        let tick = preview_tick.max(1);
        let mut raw = Vec::with_capacity(4 + rgb.len());
        raw.extend_from_slice(&tick.to_be_bytes());
        raw.extend_from_slice(&rgb);
        let tmp = preview_rgb.with_extension("rgb.tmp");
        if fs::write(&tmp, &raw).is_ok() {
            let _ = fs::rename(&tmp, preview_rgb);
        }
    }
}

fn draw_hud_text(rgb: &mut [u8], w: u32, h: u32, mut x0: u32, y0: u32, text: &str, col: [u8; 3]) {
    for ch in text.chars() {
        let g = hud_glyph(ch);
        for (ry, row) in g.iter().enumerate() {
            let py = y0 + ry as u32;
            if py >= h {
                continue;
            }
            for rx in 0..5u32 {
                if (row >> (4 - rx)) & 1 != 0 {
                    let px = x0 + rx;
                    if px < w {
                        let idx = ((py * w + px) * 3) as usize;
                        rgb[idx] = col[0];
                        rgb[idx + 1] = col[1];
                        rgb[idx + 2] = col[2];
                    }
                }
            }
        }
        x0 += 7;
    }
}

fn hud_glyph(c: char) -> [u8; 7] {
    match c {
        '0' => [0x0E, 0x11, 0x13, 0x15, 0x19, 0x11, 0x0E],
        '1' => [0x04, 0x0C, 0x04, 0x04, 0x04, 0x04, 0x0E],
        '2' => [0x0E, 0x11, 0x01, 0x06, 0x08, 0x10, 0x1F],
        '3' => [0x0E, 0x11, 0x01, 0x06, 0x01, 0x11, 0x0E],
        '4' => [0x02, 0x06, 0x0A, 0x12, 0x1F, 0x02, 0x02],
        '5' => [0x1F, 0x10, 0x1E, 0x01, 0x01, 0x11, 0x0E],
        '6' => [0x06, 0x08, 0x10, 0x1E, 0x11, 0x11, 0x0E],
        '7' => [0x1F, 0x01, 0x02, 0x04, 0x08, 0x08, 0x08],
        '8' => [0x0E, 0x11, 0x11, 0x0E, 0x11, 0x11, 0x0E],
        '9' => [0x0E, 0x11, 0x11, 0x0F, 0x01, 0x02, 0x0C],
        'A' => [0x0E, 0x11, 0x11, 0x1F, 0x11, 0x11, 0x11],
        'B' => [0x1E, 0x11, 0x11, 0x1E, 0x11, 0x11, 0x1E],
        'C' => [0x0E, 0x11, 0x10, 0x10, 0x10, 0x11, 0x0E],
        'D' => [0x1E, 0x11, 0x11, 0x11, 0x11, 0x11, 0x1E],
        'E' => [0x1F, 0x10, 0x10, 0x1E, 0x10, 0x10, 0x1F],
        'F' => [0x1F, 0x10, 0x10, 0x1E, 0x10, 0x10, 0x10],
        'G' => [0x0E, 0x11, 0x10, 0x17, 0x11, 0x11, 0x0F],
        'H' => [0x11, 0x11, 0x11, 0x1F, 0x11, 0x11, 0x11],
        'I' => [0x0E, 0x04, 0x04, 0x04, 0x04, 0x04, 0x0E],
        'J' => [0x07, 0x02, 0x02, 0x02, 0x12, 0x12, 0x0C],
        'K' => [0x11, 0x12, 0x14, 0x18, 0x14, 0x12, 0x11],
        'L' => [0x10, 0x10, 0x10, 0x10, 0x10, 0x10, 0x1F],
        'M' => [0x11, 0x1B, 0x15, 0x11, 0x11, 0x11, 0x11],
        'N' => [0x11, 0x19, 0x15, 0x13, 0x11, 0x11, 0x11],
        'O' => [0x0E, 0x11, 0x11, 0x11, 0x11, 0x11, 0x0E],
        'P' => [0x1E, 0x11, 0x11, 0x1E, 0x10, 0x10, 0x10],
        'Q' => [0x0E, 0x11, 0x11, 0x11, 0x15, 0x12, 0x0D],
        'R' => [0x1E, 0x11, 0x11, 0x1E, 0x14, 0x12, 0x11],
        'S' => [0x0F, 0x10, 0x10, 0x0E, 0x01, 0x01, 0x1E],
        'T' => [0x1F, 0x04, 0x04, 0x04, 0x04, 0x04, 0x04],
        'U' => [0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x0E],
        'V' => [0x11, 0x11, 0x11, 0x11, 0x11, 0x0A, 0x04],
        'W' => [0x11, 0x11, 0x11, 0x15, 0x15, 0x1B, 0x11],
        'X' => [0x11, 0x11, 0x0A, 0x04, 0x0A, 0x11, 0x11],
        'Y' => [0x11, 0x11, 0x0A, 0x04, 0x04, 0x04, 0x04],
        'Z' => [0x1F, 0x01, 0x02, 0x04, 0x08, 0x10, 0x1F],
        '+' => [0x00, 0x04, 0x04, 0x1F, 0x04, 0x04, 0x00],
        '-' => [0x00, 0x00, 0x00, 0x1F, 0x00, 0x00, 0x00],
        '.' => [0x00, 0x00, 0x00, 0x00, 0x00, 0x0C, 0x0C],
        '/' => [0x01, 0x02, 0x02, 0x04, 0x08, 0x08, 0x10],
        ':' => [0x00, 0x0C, 0x0C, 0x00, 0x0C, 0x0C, 0x00],
        _ => [0; 7],
    }
}

fn draw_disc(rgb: &mut [u8], w: u32, h: u32, cx: i32, cy: i32, r: i32, col: [u8; 3]) {
    for dy in -r..=r {
        let y = cy + dy;
        if y < 0 || y >= h as i32 {
            continue;
        }
        for dx in -r..=r {
            let x = cx + dx;
            if x < 0 || x >= w as i32 {
                continue;
            }
            let d2 = dx * dx + dy * dy;
            if d2 <= r * r {
                // Simple Lambertian-style highlight from upper-left
                let k = 0.72 + 0.28 * (1.0 - ((dx + r / 3) as f32 / (r.max(1) as f32)).clamp(-1.0, 1.0));
                let idx = ((y as u32 * w + x as u32) * 3) as usize;
                rgb[idx] = (col[0] as f32 * k).min(255.0) as u8;
                rgb[idx + 1] = (col[1] as f32 * k).min(255.0) as u8;
                rgb[idx + 2] = (col[2] as f32 * k).min(255.0) as u8;
            }
        }
    }
}

fn draw_line(rgb: &mut [u8], w: u32, h: u32, a: (i32, i32, f32), b: (i32, i32, f32), col: [u8; 3]) {
    let steps = (a.0 - b.0).abs().max((a.1 - b.1).abs()).max(1);
    for i in 0..=steps {
        let t = i as f32 / steps as f32;
        let x = (a.0 as f32 + (b.0 - a.0) as f32 * t) as i32;
        let y = (a.1 as f32 + (b.1 - a.1) as f32 * t) as i32;
        if x >= 0 && x < w as i32 && y >= 0 && y < h as i32 {
            let idx = ((y as u32 * w + x as u32) * 3) as usize;
            rgb[idx] = col[0];
            rgb[idx + 1] = col[1];
            rgb[idx + 2] = col[2];
        }
    }
}

fn draw_thick_line(
    rgb: &mut [u8],
    w: u32,
    h: u32,
    a: (i32, i32, f32),
    b: (i32, i32, f32),
    radius: i32,
    col: [u8; 3],
) {
    let steps = (a.0 - b.0).abs().max((a.1 - b.1).abs()).max(1);
    for i in 0..=steps {
        let t = i as f32 / steps as f32;
        let x = (a.0 as f32 + (b.0 - a.0) as f32 * t) as i32;
        let y = (a.1 as f32 + (b.1 - a.1) as f32 * t) as i32;
        draw_disc(rgb, w, h, x, y, radius, col);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn request(out_dir: &Path) -> NativeSimRequest {
        let root = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../..");
        NativeSimRequest {
            robot: "Nano".into(),
            urdf_path: root.join("data/adora_nano/adora_nano.urdf"),
            controller_path: out_dir.join("prepare/controller.json"),
            fixture: "standard".into(),
            out_dir: out_dir.join("run"),
            bound_scene_path: None,
            env_path: None,
            record_video: false,
            record_fps: 20,
            live_view: None,
            cancel: None,
            robot_trace: false,
        }
    }

    #[test]
    fn bound_scene_keeps_small_authored_object_dimensions() {
        let expected = Some([0.012, 0.012, 0.005]);
        assert_eq!(extract_asset_dims(&serde_json::json!({
            "dimensions_m": [0.012, 0.012, 0.005]
        })), expected);
        assert_eq!(extract_asset_dims(&serde_json::json!({
            "dimensions": [
                {"value": 12.0, "unit": "mm"},
                {"value": 12.0, "unit": "mm"},
                {"value": 5.0, "unit": "mm"}
            ]
        })), expected);
        assert_eq!(extract_asset_dims(&serde_json::json!({
            "mesh": {"vertices": [[-0.006, -0.006, 0.0], [0.006, 0.006, 0.005]]}
        })), expected);
    }

    #[test]
    fn bound_task_scene_wins_over_the_editor_layout_and_keeps_global_physics() {
        let dir = std::env::temp_dir().join(format!("dorobot-nexus-bound-env-{}", std::process::id()));
        let _ = fs::remove_dir_all(&dir);
        fs::create_dir_all(&dir).unwrap();
        // What the Scene editor has open: one unsaved cube, plus the global gravity and friction.
        let env_file = dir.join("nexus-env.json");
        fs::write(
            &env_file,
            json!({"gravity_z": -9.81, "friction": 0.4, "objects": [{
                "id": "draft", "name": "Draft cube", "position_m": [0.5, 0.0, 0.0],
                "dimensions_m": [0.1, 0.1, 0.1]}]})
            .to_string(),
        )
        .unwrap();
        // The scene revision the task is bound to, in the bound-task document layout.
        let bound = dir.join("bound-task.json");
        fs::write(
            &bound,
            json!({
                "scene": {"instances": [
                    {"id": "o1", "name": "Workbench table", "asset": {"id": "a-table", "revision": 2},
                     "position_m": [0.85, 0.0, 0.0], "yaw_deg": 30.0},
                    {"id": "o2", "name": "Target cube", "asset": {"id": "a-cube", "revision": 1},
                     "position_m": [0.85, 0.0, 0.45], "yaw_deg": 0.0},
                    {"id": "o3", "name": "Unknown", "asset": {"id": "missing", "revision": 1},
                     "position_m": [1.5, 1.0, 0.0]}]},
                "assets": [
                    {"id": "a-table", "revision": 2, "name": "Workbench table",
                     "dimensions": [{"value": 100.0, "unit": "cm"}, {"value": 600.0, "unit": "mm"}, {"value": 0.45, "unit": "m"}],
                     "physics": {"friction": {"value": 0.7}, "movable": {"value": false}, "appearance": {"value": "Wood"}}},
                    {"id": "a-cube", "revision": 1, "name": "Red cube",
                     "dimensions": [null, null, null],
                     "physics": {"friction": {"value": 0.75}, "movable": {"value": true}, "appearance": {"value": "neutral"}},
                     "geometry": {"colliders": [{"center_m": [0.0, 0.0, 0.03], "size_m": [0.06, 0.06, 0.06]}]}}]
            })
            .to_string(),
        )
        .unwrap();

        let mut req = request(&dir);
        req.env_path = Some(env_file.clone());
        let (editor, source) = load_environment(&req).expect("editor environment");
        assert_eq!(source, "editor");
        assert_eq!(editor.objects.iter().map(|o| o.name.as_str()).collect::<Vec<_>>(), ["Draft cube"]);

        req.bound_scene_path = Some(bound);
        let (env, source) = load_environment(&req).expect("bound environment");
        assert_eq!(source, "bound_scene");
        assert_eq!(
            env.objects.iter().map(|o| o.name.as_str()).collect::<Vec<_>>(),
            ["Workbench table", "Target cube", "Unknown"]
        );
        assert_eq!((env.gravity_z, env.friction), (-9.81, 0.4), "global physics stay as set");
        let table = &env.objects[0];
        assert!(table.dimensions_m.iter().zip([1.0, 0.6, 0.45]).all(|(a, b)| (a - b).abs() < 1e-9), "{table:?}");
        assert_eq!((table.yaw_deg, table.friction, table.movable, table.color.as_deref()), (30.0, 0.7, false, Some("wood")));
        let cube = &env.objects[1];
        assert!(cube.dimensions_m.iter().all(|d| (d - 0.06).abs() < 1e-9), "{cube:?}");
        assert_eq!((cube.position_m, cube.movable, cube.color.as_deref()), ([0.85, 0.0, 0.45], true, Some("red")));
        assert_eq!((env.objects[2].dimensions_m, env.objects[2].friction), ([0.25, 0.25, 0.25], 0.4));

        // A bound scene that cannot be read is an error, never a silent switch to the editor layout.
        req.bound_scene_path = Some(dir.join("missing.json"));
        let err = load_environment(&req).expect_err("missing bound scene");
        assert!(err.to_string().contains("could not be read"), "{err}");
        let _ = fs::remove_dir_all(&dir);
    }

    fn sweep_task() -> Value {
        json!({
            "scene": {
                "room_m": [4.0, 4.0],
                "instances": [
                    {"id": "table", "name": "Workbench table", "asset": {"id": "a-table", "revision": 1},
                     "position_m": [0.85, 0.0, 0.0], "yaw_deg": 90.0},
                    {"id": "red", "name": "Red cube", "asset": {"id": "a-cube", "revision": 1},
                     "position_m": [0.42, 0.22, 0.0], "yaw_deg": 0.0,
                     "start_area": {"support": {"instance": "table", "surface": "tabletop"}, "bounds_m": [[-0.2, -0.1], [0.2, 0.1]]}},
                    {"id": "blue", "name": "Blue cube", "asset": {"id": "a-cube", "revision": 1},
                     "position_m": [0.42, -0.22, 0.0], "yaw_deg": 0.0}],
                "rules": [
                    {"name": "Daylight", "property": "ambient", "instance": null, "range": [0.2, 0.6]},
                    {"name": "Blue slide", "property": "y", "instance": "blue", "range": [-0.5, -0.1]}]},
            "assets": [
                {"id": "a-table", "revision": 1, "name": "Workbench table",
                 "dimensions": [{"value": 1.0, "unit": "m"}, {"value": 0.6, "unit": "m"}, {"value": 0.45, "unit": "m"}],
                 "physics": {"friction": {"value": 0.7}},
                 "geometry": {"colliders": [{"center_m": [0.0, 0.0, 0.4325], "size_m": [1.0, 0.6, 0.035]}],
                              "surfaces": [{"name": "tabletop", "center_m": [0.0, 0.0, 0.45], "size_m": [1.0, 0.6]}]}},
                {"id": "a-cube", "revision": 1, "name": "Cube",
                 "dimensions": [{"value": 6.0, "unit": "cm"}, {"value": 6.0, "unit": "cm"}, {"value": 6.0, "unit": "cm"}],
                 "physics": {"friction": {"value": 0.75}},
                 "geometry": {"colliders": [{"center_m": [0.0, 0.0, 0.03], "size_m": [0.06, 0.06, 0.06]}], "surfaces": []}}]
        })
    }

    #[test]
    fn a_trial_layout_is_drawn_from_its_seed_and_applies_what_the_simulation_models() {
        let task = sweep_task();
        let config = json!({
            "parameters": [
                {"name": "light", "type": "number", "unit": "lux", "default": 0.5, "range": [0.2, 0.9], "binding": {"kind": "ambient"}},
                {"name": "reach", "type": "number", "unit": "m", "default": 0.5, "range": [0.3, 0.7],
                 "binding": {"kind": "position", "axis": "x", "instance": "blue"}},
                {"name": "grip", "type": "number", "unit": "", "default": 0.4, "range": [0.1, 0.9],
                 "binding": {"kind": "friction", "instance": "blue"}},
                {"name": "turns", "type": "integer", "unit": "deg", "default": 10, "range": [0, 45],
                 "binding": {"kind": "yaw", "instance": "blue"}},
                {"name": "fixed", "type": "number", "unit": "", "default": 3.5, "binding": {"kind": "ambient"}}],
            "active_scene_rules": ["Daylight", "Blue slide"],
            "active_start_areas": ["red"],
        });
        let a = sample_trial_layout(Some(&task), &config, 7).expect("seed 7");
        let again = sample_trial_layout(Some(&task), &config, 7).expect("seed 7 again");
        let b = sample_trial_layout(Some(&task), &config, 8).expect("seed 8");
        assert_eq!(a, again, "the same seed gives the same layout");
        let value = |layout: &Value, name: &str| layout["values"][name]["value"].as_f64().unwrap();
        for layout in [&a, &b] {
            assert!((0.2..=0.9).contains(&value(layout, "light")));
            assert!((0.3..=0.7).contains(&value(layout, "reach")));
            assert!((0.2..=0.6).contains(&value(layout, "Daylight")));
            assert!((-0.5..=-0.1).contains(&value(layout, "Blue slide")));
            assert!(layout["values"]["turns"]["value"].as_i64().is_some_and(|n| (0..=45).contains(&n)));
            assert_eq!(layout["values"]["fixed"]["value"], json!(3.5), "no range: the default is used");
        }
        assert_ne!(value(&a, "reach"), value(&b, "reach"), "another seed draws another value");
        assert_ne!(value(&a, "light"), value(&a, "Daylight"), "each feature has its own stream");

        // Applied where the simulation has a model, recorded only where it has none.
        assert_eq!(a["values"]["light"]["applied"], json!(false));
        assert_eq!(a["values"]["Daylight"]["applied"], json!(false));
        assert_eq!(a["values"]["Daylight"]["source"], json!("scene_rule"));
        for name in ["reach", "grip", "turns", "Blue slide"] {
            assert_eq!(a["values"][name]["applied"], json!(true), "{name}");
        }
        let blue = &a["scene"]["instances"][2];
        assert_eq!(blue["position_m"], json!([value(&a, "reach"), value(&a, "Blue slide"), 0.0]));
        assert_eq!(blue["yaw_deg"].as_f64(), a["values"]["turns"]["value"].as_f64());
        assert_eq!(task["scene"]["instances"][2]["position_m"], json!([0.42, -0.22, 0.0]), "the bound task is untouched");

        // The simulation reads the layout as its scene: sampled pose, sampled friction.
        let objects = bound_scene_objects(&a, 0.65);
        assert_eq!(objects.len(), 3);
        assert_eq!(objects[2].position_m, [value(&a, "reach"), value(&a, "Blue slide"), 0.0]);
        assert!((objects[2].friction as f64 - value(&a, "grip")).abs() < 1e-6);
        assert_eq!(objects[1].friction, 0.75, "an object with no sampled friction keeps its own");

        // The start area puts the red cube on the table top, footprint inside the area. The table
        // is turned 90 degrees, so the area's local X runs along world Y.
        let placed = &a["placements"]["red"];
        let local = [placed["local_xy_m"][0].as_f64().unwrap(), placed["local_xy_m"][1].as_f64().unwrap()];
        assert!((-0.17..=0.17).contains(&local[0]) && (-0.07..=0.07).contains(&local[1]), "{local:?}");
        let red = &a["scene"]["instances"][1];
        let position: Vec<f64> = red["position_m"].as_array().unwrap().iter().map(|v| v.as_f64().unwrap()).collect();
        assert!((position[0] - (0.85 - local[1])).abs() < 1e-9 && (position[1] - local[0]).abs() < 1e-9, "{position:?}");
        assert!((position[2] - 0.45).abs() < 1e-9);
        assert_eq!(red["support"], json!({"instance": "table", "surface": "tabletop"}));
        assert_ne!(a["placements"]["red"]["local_xy_m"], b["placements"]["red"]["local_xy_m"]);
    }

    #[test]
    fn a_trial_layout_that_cannot_be_realized_says_why() {
        let task = sweep_task();
        let sample = |parameters: Value, extra: Value| {
            let mut config = json!({"parameters": parameters});
            for (k, v) in extra.as_object().into_iter().flatten() {
                config[k] = v.clone();
            }
            sample_trial_layout(Some(&task), &config, 1).expect_err("must be refused")
        };
        let position = |name: &str, unit: &str, instance: &str| {
            json!({"name": name, "type": "number", "unit": unit, "default": 0.5, "range": [0.3, 0.7],
                   "binding": {"kind": "position", "axis": "x", "instance": instance}})
        };
        assert_eq!(sample(json!([position("reach", "cm", "blue")]), json!({})), "reach must be a distance in metres");
        assert_eq!(sample(json!([position("reach", "m", "gone")]), json!({})), "Missing bound instance gone");
        assert_eq!(sample(json!([position("a", "m", "blue"), position("a", "m", "red")]), json!({})), "Parameters need unique names");
        assert!(sample(json!([position("a", "m", "blue"), position("b", "m", "blue")]), json!({})).starts_with("Two parameters write x"));
        assert_eq!(
            sample(json!([{"name": "n", "type": "number", "unit": "", "default": 2.0, "range": [0.0, 1.0], "binding": {"kind": "ambient"}}]), json!({})),
            "n default is outside its range"
        );
        assert_eq!(sample(json!([]), json!({"active_scene_rules": ["Nightfall"]})), "Scene rule Nightfall is absent from this revision");
        assert_eq!(sample(json!([]), json!({"active_start_areas": ["blue"]})), "Missing start area for Blue cube");
        assert_eq!(
            sample(json!([position("reach", "m", "red")]), json!({"active_start_areas": ["red"]})),
            "Another feature sets the position of Red cube"
        );
        // Without a bound task there is no scene to place anything in; unbound features still record.
        let free = sample_trial_layout(None, &json!({"parameters": [
            {"name": "light", "type": "number", "unit": "lux", "default": 0.5, "range": [0.2, 0.9], "binding": {"kind": "ambient"}}]}), 3)
            .expect("no task");
        assert!(free["values"]["light"]["value"].is_number() && free["scene"].is_null());
    }

    #[test]
    fn a_run_is_either_stopped_or_published_never_both() {
        let stop = SimCancel::default();
        assert!(!stop.is_cancelled());
        assert!(stop.cancel() && stop.cancel() && stop.is_cancelled());
        assert!(!stop.begin_publishing(), "a stopped run must not publish a result");

        let done = SimCancel::default();
        assert!(done.begin_publishing());
        assert!(!done.cancel() && !done.is_cancelled(), "a published run can no longer be stopped");
    }

    #[test]
    fn stopping_a_run_ends_it_within_a_step_and_leaves_no_result() {
        let out_dir = std::env::temp_dir().join(format!("dorobot-nexus-stop-test-{}", std::process::id()));
        let _ = fs::remove_dir_all(&out_dir);
        let mut req = request(&out_dir);
        prepare_controller(
            "Nano",
            &req.urdf_path,
            "Inspect the left shoulder with a small positive joint movement.",
            "reference",
            &out_dir.join("prepare"),
            None,
            Some(0.1),
            None,
            None,
            None,
        )
        .expect("prepare_controller");
        req.record_video = true;
        let stop = Arc::new(SimCancel::default());
        req.cancel = Some(stop.clone());
        let run_dir = req.out_dir.clone();

        let worker = std::thread::spawn(move || run_native_simulation(&req));
        // Let the simulation get going, then stop it part-way.
        let started = Instant::now();
        let step_at_stop = loop {
            let step = fs::read_to_string(run_dir.join("progress.json"))
                .ok()
                .and_then(|raw| serde_json::from_str::<Value>(&raw).ok())
                .and_then(|v| v["step"].as_u64())
                .unwrap_or(0);
            if step >= 6 {
                break step;
            }
            assert!(!worker.is_finished(), "the run ended before it could be stopped");
            assert!(started.elapsed() < Duration::from_secs(120), "the run never started stepping");
            std::thread::sleep(Duration::from_millis(20));
        };
        assert!(stop.cancel());
        let asked = Instant::now();
        let err = worker.join().expect("no panic").expect_err("a stopped run is not a finished run");
        assert!(asked.elapsed() < Duration::from_secs(2), "stop took {:?}", asked.elapsed());
        assert_eq!(err.kind(), io::ErrorKind::Interrupted, "{err}");
        for published in ["result.json", "recording.json", "trajectory.json", "source.json"] {
            assert!(!run_dir.join(published).exists(), "{published} written by a stopped run");
        }
        let frames = fs::read_dir(run_dir.join("camera")).map(|d| d.count()).unwrap_or(0);
        assert!(frames < 25 && step_at_stop < 121, "{frames} frames, stopped at step {step_at_stop}");

        // A stop requested before the run starts ends it before anything is simulated.
        let mut early = request(&out_dir);
        early.out_dir = out_dir.join("never");
        early.cancel = Some(stop);
        let err = run_native_simulation(&early).expect_err("stopped before start");
        assert_eq!(err.kind(), io::ErrorKind::Interrupted);
        assert!(!early.out_dir.exists());
        let _ = fs::remove_dir_all(&out_dir);
    }

    #[test]
    fn native_nexus3d_adora_nano_closed_loop_sim_converges_without_python() {
        let root = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../..");
        let urdf = root.join("data/adora_nano/adora_nano.urdf");
        assert!(urdf.is_file(), "missing {}", urdf.display());

        let out_dir = std::env::temp_dir().join(format!(
            "dorobot-nexus-native-test-{}",
            std::process::id()
        ));
        let _ = fs::remove_dir_all(&out_dir);
        let prep_dir = out_dir.join("prepare");
        let run_dir = out_dir.join("run");

        let ctrl = prepare_controller(
            "Nano",
            &urdf,
            "Inspect the left shoulder with a small positive joint movement.",
            "reference",
            &prep_dir,
            None,
            Some(0.1),
            None,
            None,
            None,
        )
        .expect("prepare_controller succeeded");
        assert_eq!(ctrl.joint, "left_j2_pitch");

        let outcome = run_native_simulation(&NativeSimRequest {
            robot: "Nano".into(),
            urdf_path: urdf,
            controller_path: prep_dir.join("controller.json"),
            fixture: "standard".into(),
            out_dir: run_dir.clone(),
            bound_scene_path: None,
            env_path: None,
            record_video: true,
            record_fps: 20,
            live_view: None,
            cancel: None,
            robot_trace: true,
        })
        .expect("run_native_simulation succeeded");

        eprintln!(
            "[native nexus3d] backend={} joint={} requested={:+.4} measured={:+.5} passed={} steps={} frames={}",
            outcome.backend,
            outcome.joint,
            outcome.requested_delta,
            outcome.measured_delta,
            outcome.task_success,
            outcome.steps,
            outcome.frames
        );
        assert!(outcome.within_limits);
        assert!(outcome.task_success, "expected Passed: {outcome:?}");
        assert_eq!(outcome.frames, 25);
        assert!(run_dir.join("result.json").is_file());
        assert!(run_dir.join("recording.json").is_file());
        assert!(run_dir.join("trajectory.json").is_file());
        assert!(run_dir.join("frame.png").is_file());
        assert!(run_dir.join("preview.rgb").is_file());

        // The robot trace asked for: one line per physics step, ending at the measured angle.
        let trace: Vec<Value> = fs::read_to_string(run_dir.join("robot-trace.jsonl"))
            .expect("robot trace written")
            .lines()
            .map(|line| serde_json::from_str(line).expect("trace line"))
            .collect();
        assert_eq!(trace.len(), outcome.steps);
        assert!(trace.iter().enumerate().all(|(i, point)| point["physics_step"] == json!(i + 1)));
        let last = trace.last().unwrap();
        let at = last["joints"].as_array().unwrap().iter().position(|j| j == "left_j2_pitch").unwrap();
        assert_eq!(last["target_joint"], "left_j2_pitch");
        assert!((last["positions_rad"][at].as_f64().unwrap() - outcome.measured_delta).abs() < 1e-6);
        assert!((last["commanded"][at].as_f64().unwrap() - outcome.requested_delta).abs() < 1e-6);
        let recording: Value = serde_json::from_slice(&fs::read(run_dir.join("recording.json")).unwrap()).unwrap();
        assert_eq!((&recording["robot_trace"], &recording["dt_s"]), (&json!(true), &json!(0.01)));
        let _ = fs::remove_dir_all(&out_dir);
    }

    #[test]
    fn native_nexus3d_unitree_g1_closed_loop_sim_converges_without_python() {
        let root = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../..");
        let urdf = root.join("data/g1/g1.urdf");
        assert!(urdf.is_file(), "missing {}", urdf.display());

        let out_dir = std::env::temp_dir().join(format!(
            "dorobot-nexus-native-g1-test-{}",
            std::process::id()
        ));
        let _ = fs::remove_dir_all(&out_dir);
        let prep_dir = out_dir.join("prepare");
        let run_dir = out_dir.join("run");

        let ctrl = prepare_controller(
            "G1",
            &urdf,
            "Inspect the left shoulder with a small positive joint movement.",
            "reference",
            &prep_dir,
            None,
            Some(0.1),
            None,
            None,
            None,
        )
        .expect("prepare_controller G1 succeeded");
        assert_eq!(ctrl.joint, "left_shoulder_pitch_joint");

        let outcome = run_native_simulation(&NativeSimRequest {
            robot: "G1".into(),
            urdf_path: urdf,
            controller_path: prep_dir.join("controller.json"),
            fixture: "standard".into(),
            out_dir: run_dir.clone(),
            bound_scene_path: None,
            env_path: None,
            record_video: true,
            record_fps: 20,
            live_view: None,
            cancel: None,
            robot_trace: false,
        })
        .expect("run_native_simulation G1 succeeded");

        eprintln!(
            "[native nexus3d G1] backend={} joint={} requested={:+.4} measured={:+.5} passed={} steps={} frames={}",
            outcome.backend,
            outcome.joint,
            outcome.requested_delta,
            outcome.measured_delta,
            outcome.task_success,
            outcome.steps,
            outcome.frames
        );
        assert!(outcome.within_limits);
        assert!(outcome.task_success, "expected G1 Passed: {outcome:?}");
        assert_eq!(outcome.frames, 25);
        assert!(run_dir.join("result.json").is_file());
        assert!(run_dir.join("frame.png").is_file());
        let _ = fs::remove_dir_all(&out_dir);
    }

    #[test]
    fn native_nexus3d_agent_environment_obstacle_blocks_then_clears_after_move() {
        let root = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../..");
        let urdf = root.join("data/adora_nano/adora_nano.urdf");
        assert!(urdf.is_file(), "missing {}", urdf.display());

        let out_dir = std::env::temp_dir().join(format!(
            "dorobot-nexus-env-test-{}",
            std::process::id()
        ));
        let _ = fs::remove_dir_all(&out_dir);
        let prep_dir = out_dir.join("prepare");
        let env_file = out_dir.join("nexus-env.json");

        prepare_controller(
            "Nano",
            &urdf,
            "Inspect left_j2_pitch under Earth gravity and check obstacle clearance.",
            "reference",
            &prep_dir,
            Some("left_j2_pitch"),
            Some(0.12),
            Some(22.0),
            Some(0.45),
            None,
        )
        .expect("prepare_controller env test");

        // 1. Place blocking Steel pillar directly in Adora Nano's left arm workspace + Earth gravity.
        let blocked_env = NexusEnvironment {
            gravity_z: -9.81,
            friction: 0.75,
            objects: vec![NexusEnvObject {
                id: "obs-1".into(),
                name: "Steel pillar".into(),
                position_m: [0.22, 0.22, 0.0],
                dimensions_m: [0.22, 0.22, 0.75],
                yaw_deg: 0.0,
                movable: false,
                friction: 0.75,
                color: Some("red".into()),
            }],
        };
        fs::write(&env_file, serde_json::to_vec_pretty(&blocked_env).unwrap()).unwrap();

        let run_blocked = out_dir.join("run_blocked");
        let res_blocked = run_native_simulation(&NativeSimRequest {
            robot: "Nano".into(),
            urdf_path: urdf.clone(),
            controller_path: prep_dir.join("controller.json"),
            fixture: "standard".into(),
            out_dir: run_blocked,
            bound_scene_path: None,
            env_path: Some(env_file.clone()),
            record_video: true,
            record_fps: 20,
            live_view: None,
            cancel: None,
            robot_trace: false,
        })
        .expect("blocked run succeeded");

        eprintln!(
            "[native nexus3d env blocked] passed={} gravity={} contacts={} err={:?}",
            res_blocked.task_success,
            res_blocked.result_json["gravity_z"],
            res_blocked.result_json["environment_contacts"],
            res_blocked.result_json["error"],
        );
        assert!(!res_blocked.task_success, "expected obstacle contact failure");
        assert!(
            res_blocked.result_json["environment_contacts"]["Steel pillar"]
                .as_u64()
                .unwrap_or(0)
                > 0,
            "expected Steel pillar contact observations: {}",
            res_blocked.result_json
        );

        // 2. Agent moves Steel pillar safely out of reach -> re-run clears contacts and passes!
        let clear_env = NexusEnvironment {
            gravity_z: -9.81,
            friction: 0.75,
            objects: vec![NexusEnvObject {
                id: "obs-1".into(),
                name: "Steel pillar".into(),
                position_m: [1.6, -1.0, 0.0],
                dimensions_m: [0.22, 0.22, 0.75],
                yaw_deg: 0.0,
                movable: false,
                friction: 0.75,
                color: Some("red".into()),
            }],
        };
        fs::write(&env_file, serde_json::to_vec_pretty(&clear_env).unwrap()).unwrap();

        let run_clear = out_dir.join("run_clear");
        let res_clear = run_native_simulation(&NativeSimRequest {
            robot: "Nano".into(),
            urdf_path: urdf,
            controller_path: prep_dir.join("controller.json"),
            fixture: "standard".into(),
            out_dir: run_clear,
            bound_scene_path: None,
            env_path: Some(env_file),
            record_video: true,
            record_fps: 20,
            live_view: None,
            cancel: None,
            robot_trace: false,
        })
        .expect("clear run succeeded");

        eprintln!(
            "[native nexus3d env clear] passed={} measured={:+.5} contacts={}",
            res_clear.task_success,
            res_clear.measured_delta,
            res_clear.result_json["environment_contacts"],
        );
        assert!(
            res_clear.task_success,
            "expected Passed after moving obstacle out of reach: {}",
            res_clear.result_json
        );
        assert!(
            res_clear.result_json["environment_contacts"]
                .as_object()
                .is_some_and(|m| m.is_empty())
        );
        let _ = fs::remove_dir_all(&out_dir);
    }

    #[test]
    fn video_trace_toggle_and_live_sneak_view_modes_work() {
        let root = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../..");
        let urdf = root.join("data/adora_nano/adora_nano.urdf");
        let out_dir = std::env::temp_dir().join(format!(
            "dorobot-nexus-video-live-test-{}",
            std::process::id()
        ));
        let _ = fs::remove_dir_all(&out_dir);
        let prep_dir = out_dir.join("prepare");
        prepare_controller(
            "Nano",
            &urdf,
            "Move left_j2_pitch cleanly without video recording.",
            "reference",
            &prep_dir,
            None,
            Some(0.1),
            None,
            None,
            None,
        )
        .expect("prepare_controller");

        // 1. Video trace OFF + LiveViewMode::Off -> 0 camera PNGs and 0 preview.rgb, still passes!
        let lv_off = Arc::new(LiveViewControl::default());
        lv_off.set_mode(LiveViewMode::Off);
        let run_off = out_dir.join("run_off");
        let res_off = run_native_simulation(&NativeSimRequest {
            robot: "Nano".into(),
            urdf_path: urdf.clone(),
            controller_path: prep_dir.join("controller.json"),
            fixture: "standard".into(),
            out_dir: run_off.clone(),
            bound_scene_path: None,
            env_path: None,
            record_video: false,
            record_fps: 20,
            live_view: Some(lv_off),
            cancel: None,
            robot_trace: false,
        })
        .expect("headless run_off");
        assert!(res_off.task_success);
        assert_eq!(res_off.result_json["video_trace"], json!(false));
        assert_eq!(res_off.result_json["video_frames"], json!(0));
        assert!(!run_off.join("camera").exists());
        assert!(!run_off.join("preview.rgb").exists());

        // 2. Video trace OFF + LiveViewMode::Sneak on TopDown window -> writes sneak preview.rgb, 0 camera PNGs!
        let lv_sneak = Arc::new(LiveViewControl::default());
        lv_sneak.set_mode(LiveViewMode::Sneak);
        lv_sneak.set_window(SimViewWindow::TopDown);
        lv_sneak.request_sneak();
        let run_sneak = out_dir.join("run_sneak");
        let res_sneak = run_native_simulation(&NativeSimRequest {
            robot: "Nano".into(),
            urdf_path: urdf.clone(),
            controller_path: prep_dir.join("controller.json"),
            fixture: "standard".into(),
            out_dir: run_sneak.clone(),
            bound_scene_path: None,
            env_path: None,
            record_video: false,
            record_fps: 10,
            live_view: Some(lv_sneak.clone()),
            cancel: None,
            robot_trace: false,
        })
        .expect("sneak run");
        assert!(res_sneak.task_success);
        assert!(!run_sneak.join("camera").exists());
        assert!(run_sneak.join("preview.rgb").is_file());
        assert!(!lv_sneak.take_sneak_request());

        // 3. The peek above was asked for before the run started. It must not pin the viewport to
        //    the first step: the run ends on the same single frame as a Sneak run nobody peeked at.
        let lv_quiet = Arc::new(LiveViewControl::default());
        lv_quiet.set_mode(LiveViewMode::Sneak);
        lv_quiet.set_window(SimViewWindow::TopDown);
        assert!(lv_quiet.take_sneak_request());
        let run_quiet = out_dir.join("run_quiet");
        run_native_simulation(&NativeSimRequest {
            robot: "Nano".into(),
            urdf_path: urdf,
            controller_path: prep_dir.join("controller.json"),
            fixture: "standard".into(),
            out_dir: run_quiet.clone(),
            bound_scene_path: None,
            env_path: None,
            record_video: false,
            record_fps: 10,
            live_view: Some(lv_quiet),
            cancel: None,
            robot_trace: false,
        })
        .expect("quiet sneak run");
        let stale = fs::read(run_sneak.join("preview.rgb")).expect("stale-peek preview");
        let quiet = fs::read(run_quiet.join("preview.rgb")).expect("quiet preview");
        assert_eq!(&stale[..4], &1u32.to_be_bytes(), "one preview frame per Sneak run");
        assert!(
            stale == quiet,
            "a peek pending from before the run replaced the end-of-run frame"
        );
        let _ = fs::remove_dir_all(&out_dir);
    }
}
