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

pub mod evidence_json;
pub mod g1_standing;
pub mod kinematics;
pub mod navigation;
pub mod pickup;
mod renderer;
pub mod sim_server;
pub mod trainers;
mod variation;
pub mod vision;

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
    #[serde(default = "default_controller_kind")]
    pub kind: String,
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
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub target_objects: Vec<String>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub target_surfaces: Vec<String>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub agent_rationale: Option<String>,
}

fn default_controller_kind() -> String {
    "joint-inspection".to_owned()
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

pub fn sha256_bytes(bytes: &[u8]) -> String {
    hex_lower(&Sha256::digest(bytes))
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
        kind: default_controller_kind(),
        joint: desired_joint.to_owned(),
        delta_rad: delta,
        robot: robot.to_owned(),
        task: task.to_owned(),
        provider: provider.to_owned(),
        model_hash: scene.model_hash,
        kp: kp.unwrap_or(default_gain),
        kd: kd.unwrap_or_else(default_kd),
        steps: default_steps(),
        target_objects: Vec::new(),
        target_surfaces: Vec::new(),
        agent_rationale: rationale,
    };
    let val = serde_json::to_value(&controller).map_err(io::Error::other)?;
    atomic_write_json(&out_dir.join("controller.json"), &val)?;
    Ok(controller)
}

/// Prepares a pure-Rust floating-base multi-cube pick-and-place (`table-transfer`) controller.
#[allow(clippy::too_many_arguments)]
pub fn prepare_pickup_controller(
    robot: &str,
    urdf_path: &Path,
    task: &str,
    provider: &str,
    out_dir: &Path,
    target_objects: Vec<String>,
    target_surfaces: Vec<String>,
    rationale: Option<String>,
) -> io::Result<NativeController> {
    let scene = inspect_urdf(robot, urdf_path, out_dir)?;
    let controller = NativeController {
        kind: "table-transfer".to_owned(),
        joint: default_joint_for_robot(robot).to_owned(),
        delta_rad: target_objects.len().max(1) as f64,
        robot: robot.to_owned(),
        task: task.to_owned(),
        provider: provider.to_owned(),
        model_hash: scene.model_hash,
        kp: 18.0,
        kd: 0.55,
        steps: 1600,
        target_objects,
        target_surfaces,
        agent_rationale: rationale,
    };
    let val = serde_json::to_value(&controller).map_err(io::Error::other)?;
    atomic_write_json(&out_dir.join("controller.json"), &val)?;
    Ok(controller)
}

/// Detects whether a Nano task instruction requests pure-RGB `visual-approach` (approach a named
/// colored cube without picking/placing it onto a table).
pub fn is_visual_approach_task_text(task: &str) -> bool {
    let lower = task.to_lowercase();
    let asks_approach = lower.contains("visual-approach")
        || lower.contains("visual approach")
        || lower.contains("approach")
        || lower.contains("drive to")
        || lower.contains("standoff");
    let mentions_cube_color = lower.contains("red") || lower.contains("green") || lower.contains("blue");
    asks_approach && mentions_cube_color && !pickup::is_pickup_task_text(task)
}

/// Detects whether a G1 task instruction requests floating-base `standing-inspection`.
pub fn is_standing_inspection_task_text(task: &str) -> bool {
    let lower = task.to_lowercase();
    lower.contains("standing-inspection")
        || lower.contains("standing inspection")
        || lower.contains("standing reach")
        || lower.contains("while standing")
        || lower.contains("free pelvis")
        || lower.contains("on both feet")
        || lower.contains("foot-supported")
        || lower.contains("impact recovery")
        || lower.contains("balance")
}

/// Prepares a pure-Rust Nano pure-RGB `visual-approach` controller.
#[allow(clippy::too_many_arguments)]
pub fn prepare_visual_approach_controller(
    robot: &str,
    urdf_path: &Path,
    task: &str,
    provider: &str,
    out_dir: &Path,
    color: Option<&str>,
    standoff_m: Option<f64>,
    rationale: Option<String>,
) -> io::Result<NativeController> {
    let scene = inspect_urdf(robot, urdf_path, out_dir)?;
    let lower = task.to_lowercase();
    let chosen_color = color
        .map(str::to_lowercase)
        .filter(|c| matches!(c.as_str(), "red" | "green" | "blue"))
        .unwrap_or_else(|| {
            if lower.contains("green") {
                "green".into()
            } else if lower.contains("blue") {
                "blue".into()
            } else {
                "red".into()
            }
        });
    let chosen_standoff = standoff_m.unwrap_or(0.45).clamp(0.40, 0.55);
    let controller = NativeController {
        kind: "visual-approach".to_owned(),
        joint: default_joint_for_robot(robot).to_owned(),
        delta_rad: chosen_standoff,
        robot: robot.to_owned(),
        task: task.to_owned(),
        provider: provider.to_owned(),
        model_hash: scene.model_hash,
        kp: 18.0,
        kd: 0.55,
        steps: 900,
        target_objects: vec![format!("{chosen_color} cube")],
        target_surfaces: Vec::new(),
        agent_rationale: rationale,
    };
    let mut val = serde_json::to_value(&controller).map_err(io::Error::other)?;
    val["color"] = json!(chosen_color);
    val["standoff_m"] = json!(chosen_standoff);
    atomic_write_json(&out_dir.join("controller.json"), &val)?;
    Ok(controller)
}

/// Prepares a pure-Rust floating-base G1 `standing-inspection` controller.
#[allow(clippy::too_many_arguments)]
pub fn prepare_standing_inspection_controller(
    robot: &str,
    urdf_path: &Path,
    task: &str,
    provider: &str,
    out_dir: &Path,
    custom_joint: Option<&str>,
    custom_delta: Option<f64>,
    trunk_pitch_rad: Option<f64>,
    trunk_yaw_rad: Option<f64>,
    rationale: Option<String>,
) -> io::Result<NativeController> {
    let scene = inspect_urdf(robot, urdf_path, out_dir)?;
    let desired_joint = custom_joint
        .filter(|name| scene.joints.iter().any(|j| j.name == *name))
        .unwrap_or_else(|| default_joint_for_robot(robot));
    let mut delta = custom_delta.unwrap_or_else(|| {
        if asks_for_negative_motion(task) {
            -0.10
        } else {
            0.10
        }
    });
    if delta.abs() < 0.03 {
        delta = if delta < 0.0 { -0.10 } else { 0.10 };
    }
    delta = delta.clamp(-0.15, 0.15);
    let controller = NativeController {
        kind: "standing-inspection".to_owned(),
        joint: desired_joint.to_owned(),
        delta_rad: delta,
        robot: robot.to_owned(),
        task: task.to_owned(),
        provider: provider.to_owned(),
        model_hash: scene.model_hash,
        kp: 26.0,
        kd: 0.45,
        steps: 2000,
        target_objects: Vec::new(),
        target_surfaces: Vec::new(),
        agent_rationale: rationale,
    };
    let mut val = serde_json::to_value(&controller).map_err(io::Error::other)?;
    if let Some(p) = trunk_pitch_rad.filter(|v| v.is_finite() && *v != 0.0) {
        val["trunk_pitch_rad"] = json!(p);
    }
    if let Some(y) = trunk_yaw_rad.filter(|v| v.is_finite() && *v != 0.0) {
        val["trunk_yaw_rad"] = json!(y);
    }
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

/// Loads a `NexusEnvironment` from either a direct `nexus-env.json` file or an AISLE Studio
/// saved scene / bound-task document.
pub fn load_scene_environment(path: &Path) -> io::Result<NexusEnvironment> {
    let raw = fs::read_to_string(path)?;
    if let Ok(env) = serde_json::from_str::<NexusEnvironment>(&raw) {
        if !env.objects.is_empty() {
            return Ok(env);
        }
    }
    let doc: Value = serde_json::from_str(&raw)
        .map_err(|e| io::Error::other(format!("Invalid scene JSON {}: {e}", path.display())))?;
    let mut env = NexusEnvironment {
        gravity_z: -9.81,
        friction: default_friction(),
        objects: Vec::new(),
    };
    env.objects = bound_scene_objects(&doc, env.friction);
    Ok(env)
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

    if let Some(task) = task {
        variation::apply(task, &mut scene, &configuration["object_variation"], seed, &claimed, &placements, &mut values);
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

fn extract_asset_dims(a: &Value) -> Option<[f64; 3]> {
    if let Some(d) = a.get("dimensions_m").and_then(Value::as_array) {
        if d.len() >= 3 {
            return Some([
                d[0].as_f64().unwrap_or(0.2).max(0.02),
                d[1].as_f64().unwrap_or(0.2).max(0.02),
                d[2].as_f64().unwrap_or(0.2).max(0.02),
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
                (hi[0] - lo[0]).max(0.02),
                (hi[1] - lo[1]).max(0.02),
                (hi[2] - lo[2]).max(0.02),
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
                out[k] = (value * unit).max(0.02);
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
                (hi[0] - lo[0]).max(0.02),
                (hi[1] - lo[1]).max(0.02),
                (hi[2] - lo[2]).max(0.02),
            ]);
        }
    }
    None
}

/// Returns `true` when an environment object is an architectural floor / ground support slab
/// sitting at or below the ground plane rather than an above-floor obstacle.
///
/// Robots standing on a scene's floor slabs (e.g. `Lab floor front left/right` at `z=-0.05..0.00`)
/// must not be flagged as colliding with an obstacle.
pub fn is_floor_support_object(obj: &NexusEnvObject, floor_z: f32) -> bool {
    let dx = obj.dimensions_m[0] as f32;
    let dy = obj.dimensions_m[1] as f32;
    let dz = obj.dimensions_m[2] as f32;
    let z_top = obj.position_m[2] as f32 + dz;
    // Any broad, flat slab whose top surface sits at or below the ground plane
    let at_or_below_ground = z_top <= floor_z + 0.02 || z_top <= 0.02;
    if at_or_below_ground && dz <= 0.30 && dx.min(dy) >= 0.50 {
        return true;
    }
    // Named floor / ground slabs sitting flush with the floor (excluding props like "Red floor cube")
    let lower = obj.name.to_ascii_lowercase();
    let named_floor = (lower.contains("floor")
        || lower.contains("ground")
        || lower.contains("slab")
        || obj.name.contains("地板")
        || obj.name.contains("地面"))
        && !lower.contains("cube")
        && !lower.contains("box")
        && !lower.contains("block");
    named_floor && dz <= 0.25 && z_top <= floor_z.max(0.0) + 0.03 && dx.min(dy) >= 0.50
}

fn is_urdf_link_empty(link: &urdf_rs::Link) -> bool {
    if !link.visual.is_empty() || !link.collision.is_empty() {
        return false;
    }
    let inertia = &link.inertial.inertia;
    link.inertial.mass.value == 0.0
        && inertia.ixx == 0.0
        && inertia.ixy == 0.0
        && inertia.ixz == 0.0
        && inertia.iyy == 0.0
        && inertia.iyz == 0.0
        && inertia.izz == 0.0
}

/// Reconstructs the exact `RigidBodyHandle -> body_poses[idx]` slot table that
/// `nexus_rbd3d::RbdState::from_rapier` builds:
///   1. First pass over `world.colliders.iter()`: allocates a slot the first time
///      each parent body handle is visited (or an implicit fixed body for parentless colliders).
///   2. Second pass over `world.multibody_joints.multibodies()` links: appends any
///      collider-less multibody links (such as `base_cover`, `left_tool_mount`, `screen_*`).
pub(crate) fn nexus_body_index_map(
    colliders: &rp::ColliderSet,
    multibody_joints: &rp::MultibodyJointSet,
) -> std::collections::HashMap<rp::RigidBodyHandle, usize> {
    let mut map = std::collections::HashMap::new();
    let mut next_idx = 0usize;
    for (_, co) in colliders.iter() {
        match co.parent() {
            Some(h) => {
                map.entry(h).or_insert_with(|| {
                    let idx = next_idx;
                    next_idx += 1;
                    idx
                });
            }
            None => {
                next_idx += 1;
            }
        }
    }
    for mb in multibody_joints.multibodies() {
        for link in mb.links() {
            map.entry(link.rigid_body_handle()).or_insert_with(|| {
                let idx = next_idx;
                next_idx += 1;
                idx
            });
        }
    }
    map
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
        // A shorter repeat in the same output folder must not inherit the previous tail.
        for entry in fs::read_dir(&cam_dir)? {
            let path = entry?.path();
            if path.extension().is_some_and(|e| e == "png")
                && path
                    .file_stem()
                    .and_then(|s| s.to_str())
                    .is_some_and(|s| s.len() == 6 && s.bytes().all(|b| b.is_ascii_digit()))
            {
                fs::remove_file(path)?;
            }
        }
    } else if cam_dir.exists() {
        let _ = fs::remove_dir_all(&cam_dir);
    }

    let scene = inspect_urdf(&req.robot, &req.urdf_path, &req.out_dir)?;
    let ctrl_bytes = fs::read(&req.controller_path)?;
    let controller_hash = hex_lower(&Sha256::digest(&ctrl_bytes));
    let mut fields: Value = serde_json::from_slice(&ctrl_bytes)?;
    if fields["kind"] == "floor-pair-transfer" {
        return Err(io::Error::other("双块地面定点任务需要 Studio 本地接触仿真，请在「运行 → 仿真」中运行。"));
    }
    // Python transfer plans identify the cubes by color and omit joint-sweep fields.
    if fields["kind"] == "table-transfer" {
        let fields = fields
            .as_object_mut()
            .expect("table-transfer controller object");
        fields
            .entry("joint")
            .or_insert_with(|| json!(default_joint_for_robot(&req.robot)));
        fields.entry("delta_rad").or_insert(json!(0.0));
    }
    let ctrl: NativeController = serde_json::from_value(fields)
        .map_err(|e| io::Error::other(format!("Invalid controller.json: {e}")))?;
    fs::write(req.out_dir.join("controller.json"), &ctrl_bytes)?;

    let (nexus_env, environment_source) = load_environment(req)?;
    if ctrl.kind == "table-transfer" && req.robot.eq_ignore_ascii_case("Nano") {
        return pickup::run_pickup_simulation(
            req,
            &scene,
            &ctrl,
            &controller_hash,
            &nexus_env,
            environment_source,
            &cam_dir,
        );
    }
    if ctrl.kind == "visual-approach" && req.robot.eq_ignore_ascii_case("Nano") {
        return sim_server::run_visual_approach_simulation(
            req,
            &scene,
            &ctrl,
            &controller_hash,
            &nexus_env,
            environment_source,
            &cam_dir,
        );
    }
    if ctrl.kind == "standing-inspection" && req.robot.eq_ignore_ascii_case("G1") {
        return g1_standing::run_g1_standing_simulation(
            req,
            &scene,
            &ctrl,
            &controller_hash,
            &nexus_env,
            environment_source,
            &cam_dir,
        );
    }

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
    pickup::fix_urdf_rpy_frames(&mut urdf_robot, &parsed_urdf, rp::Pose::IDENTITY);

    let gravity_vec = [0.0f32, 0.0f32, nexus_env.gravity_z.clamp(-25.0, 25.0)];
    let has_gravity = gravity_vec[2].abs() > 0.1;
    let robot_floor_z = if req.robot.eq_ignore_ascii_case("G1") {
        g1_standing::compute_g1_floor_z(&parsed_urdf)
    } else {
        -0.0341f32
    };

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
    let surviving_links: Vec<&urdf_rs::Link> = if urdf_robot.links.len() == parsed_urdf.links.len()
    {
        parsed_urdf.links.iter().collect()
    } else {
        parsed_urdf
            .links
            .iter()
            .filter(|l| !is_urdf_link_empty(l))
            .collect()
    };
    let joint_by_child: std::collections::HashMap<_, _> = parsed_urdf
        .joints
        .iter()
        .map(|j| (j.child.link.as_str(), j))
        .collect();
    let ordered_joints: Vec<_> = urdf_robot
        .joints
        .iter()
        .map(|j| {
            surviving_links
                .get(j.link2)
                .and_then(|l| joint_by_child.get(l.name.as_str()))
                .copied()
                .ok_or_else(|| io::Error::other("URDF joint lost its child link"))
        })
        .collect::<io::Result<_>>()?;
    for (rj, uj) in urdf_robot.joints.iter_mut().zip(&ordered_joints) {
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

    // Insert non-floor obstacle scene objects BEFORE the URDF robot so all fixed environment
    // bodies occupy indices `0..env_body_count` and all URDF multibody links occupy
    // `env_body_count..`. Architectural floor slabs remain in `nexus_env.objects` for 3D
    // rendering and reporting, but are excluded from fixed-base obstacle colliders so resting
    // wheels or humanoid legs never intersect a floor slab collider at z = 0.
    for obj in &nexus_env.objects {
        if is_floor_support_object(obj, robot_floor_z) {
            continue;
        }
        let px = obj.position_m[0] as f32;
        let py = obj.position_m[1] as f32;
        let pz = obj.position_m[2] as f32;
        let dx = (obj.dimensions_m[0] as f32).max(0.02);
        let dy = (obj.dimensions_m[1] as f32).max(0.02);
        let dz = (obj.dimensions_m[2] as f32).max(0.02);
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

    // Build parent-child body index edges using Nexus3D's exact 2-pass body slot order
    // (collider-parented bodies first, then collider-less multibody links) so every mesh and
    // joint pose reads the true slot from `rbd.body_poses()`.
    let body_index_by_handle = nexus_body_index_map(&world.colliders, &world.multibody_joints);
    let body_edges: Vec<(usize, usize, bool)> = handles
        .joints
        .iter()
        .zip(&ordered_joints)
        .filter_map(|(jh, uj)| {
            let p = *body_index_by_handle.get(&jh.link1)?;
            let c = *body_index_by_handle.get(&jh.link2)?;
            Some((p, c, uj.name == ctrl.joint))
        })
        .collect();

    // Map each surviving URDF link to its exact post-insert Nexus rigid-body index so the 3D
    // renderer transforms every URDF link mesh using live Nexus poses + quaternions.
    let target_child_link = parsed_urdf
        .joints
        .iter()
        .find(|j| j.name == ctrl.joint)
        .map(|j| j.child.link.as_str());
    let link_bindings: Vec<renderer::LinkBodyBinding> = handles
        .links
        .iter()
        .zip(surviving_links.iter())
        .filter_map(|(lh, link)| {
            let body_idx = *body_index_by_handle.get(&lh.body)?;
            Some(renderer::LinkBodyBinding {
                body_idx,
                link_name: link.name.clone(),
                is_target_link: target_child_link == Some(link.name.as_str()),
            })
        })
        .collect();
    let robot_render_model = renderer::load_robot_render_model(&req.urdf_path, &parsed_urdf);

    // Map rigid body handle -> URDF joint name (for child link of each URDF joint).
    let mut name_by_body: std::collections::HashMap<rp::RigidBodyHandle, String> =
        std::collections::HashMap::new();
    for (jh, uj) in handles.joints.iter().zip(&ordered_joints) {
        name_by_body.insert(jh.link2, uj.name.clone());
    }

    // Mirror `multibody_from_rapier.rs` exact link_id & assembly_counter layout (dropping fixed root's 6 DoFs)!
    let mut target_link_id = None;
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
                        target_link_id = Some(global_link_id);
                        target_dof_idx = global_dof_idx;
                        target_axis = ax;
                    }
                }
            }
            global_link_id += 1;
            global_dof_idx += link_ndofs;
        }
    }

    let target_link_id = target_link_id
        .ok_or_else(|| io::Error::other(format!("No articulated motor for {}", ctrl.joint)))?;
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
        .unwrap_or((-std::f32::consts::PI, std::f32::consts::PI, 5.0));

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
    let mut video_steps = Vec::new();
    let (
        trajectory,
        samples,
        measured_final,
        within_limits,
        env_contacts,
        video_frames,
        robot_trace,
    ) = pollster::block_on(async {
        state.finalize(backend).await.map_err(|e| {
            io::Error::other(format!("Nexus finalize failed ({backend_name}): {e:?}"))
        })?;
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
                        if is_floor_support_object(obj, robot_floor_z) {
                            continue;
                        }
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
            let empty_dyn_poses = std::collections::HashMap::new();
            if need_record_frame && need_live_preview && live_window == SimViewWindow::Operator {
                preview_tick = preview_tick.saturating_add(1);
                if req.live_view.as_ref().is_some_and(|l| l.mode() == LiveViewMode::Sneak) {
                    sneak_rendered += 1;
                }
                let cam_png = cam_dir.join(format!("{video_frame_idx:06}.png"));
                renderer::render_sim_frame(
                    &body_poses,
                    &body_edges,
                    &link_bindings,
                    &robot_render_model,
                    &nexus_env,
                    &empty_dyn_poses,
                    &frame_contacted,
                    q_rel,
                    robot_floor_z,
                    &req.robot,
                    backend_name,
                    step,
                    video_frame_idx,
                    preview_tick,
                    SimViewWindow::Operator,
                    None,
                    Some(&cam_png),
                    Some(&latest_path),
                    Some(&preview_path),
                )?;
                video_steps.push(step);
                video_frame_idx += 1;
            } else {
                if need_record_frame {
                    let cam_png = cam_dir.join(format!("{video_frame_idx:06}.png"));
                    renderer::render_sim_frame(
                        &body_poses,
                        &body_edges,
                        &link_bindings,
                        &robot_render_model,
                        &nexus_env,
                        &empty_dyn_poses,
                        &frame_contacted,
                        q_rel,
                        robot_floor_z,
                        &req.robot,
                        backend_name,
                        step,
                        video_frame_idx,
                        preview_tick,
                        SimViewWindow::Operator,
                        None,
                        Some(&cam_png),
                        Some(&latest_path),
                        None,
                    )?;
                    video_steps.push(step);
                    video_frame_idx += 1;
                }
                if need_live_preview {
                    preview_tick = preview_tick.saturating_add(1);
                    if req.live_view.as_ref().is_some_and(|l| l.mode() == LiveViewMode::Sneak) {
                        sneak_rendered += 1;
                    }
                    renderer::render_sim_frame(
                        &body_poses,
                        &body_edges,
                        &link_bindings,
                        &robot_render_model,
                        &nexus_env,
                        &empty_dyn_poses,
                        &frame_contacted,
                        q_rel,
                        robot_floor_z,
                        &req.robot,
                        backend_name,
                        step,
                        video_frame_idx.saturating_sub(1),
                        preview_tick,
                        live_window,
                        None,
                        None,
                        None,
                        Some(&preview_path),
                    )?;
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
            "video_steps": video_steps,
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

    fn retain_video(run: &Path, recipe: &str) {
        let Some(root) = std::env::var_os("DOROBOT_KEEP_VIDEO_AUDIT") else {
            return;
        };
        let dst = PathBuf::from(root).join(recipe);
        fs::create_dir_all(&dst).unwrap();
        fn copy_evidence(src: &Path, dst: &Path) {
            fs::create_dir_all(dst).unwrap();
            for entry in fs::read_dir(src).unwrap() {
                let entry = entry.unwrap();
                let target = dst.join(entry.file_name());
                if entry.file_type().unwrap().is_dir() {
                    copy_evidence(&entry.path(), &target);
                } else {
                    fs::copy(entry.path(), target).unwrap();
                }
            }
        }
        for folder in ["camera", "grasp-observations"] {
            let previous = dst.join(folder);
            if previous.exists() {
                fs::remove_dir_all(previous).unwrap();
            }
        }
        copy_evidence(run, &dst);
        let mut frames: Vec<_> = fs::read_dir(run.join("camera"))
            .unwrap()
            .map(|entry| entry.unwrap().path())
            .collect();
        frames.sort();
        for (name, i) in [
            ("start", 0),
            ("mid", frames.len() / 2),
            ("final", frames.len() - 1),
        ] {
            fs::copy(&frames[i], dst.join(format!("{name}.png"))).unwrap();
        }
        if recipe == "g1_impact" {
            let contacts: Value =
                serde_json::from_slice(&fs::read(run.join("impact-contacts.json")).unwrap())
                    .unwrap();
            let rec: Value =
                serde_json::from_slice(&fs::read(run.join("recording.json")).unwrap()).unwrap();
            let tick = contacts[0]["step"].as_u64().unwrap();
            let frame = rec["video_steps"]
                .as_array()
                .unwrap()
                .iter()
                .position(|t| t.as_u64() == Some(tick))
                .expect("first torso contact recorded");
            fs::copy(&frames[frame], dst.join("impact.png")).unwrap();
        }
    }

    #[cfg(not(debug_assertions))]
    #[test]
    fn native_nexus3d_joint_sweeps_with_video() {
        for (robot, model, recipe, joint, delta) in [
            (
                "Nano",
                "adora_nano/adora_nano.urdf",
                "joint_nano",
                "left_j2_pitch",
                0.55,
            ),
            ("G1", "g1/g1.urdf", "joint_g1", "left_hip_roll_joint", 0.48),
        ] {
            let urdf = Path::new(env!("CARGO_MANIFEST_DIR"))
                .join("../../data")
                .join(model);
            let dir =
                std::env::temp_dir().join(format!("joint-sweep-{robot}-{}", std::process::id()));
            let prep = dir.join("prepare");
            let run = dir.join("run");
            let mut ctrl = prepare_controller(
                robot,
                &urdf,
                "Inspect the joint through a positive sweep",
                "reference",
                &prep,
                Some(joint),
                Some(delta),
                None,
                None,
                None,
            )
            .unwrap();
            ctrl.steps = if robot == "Nano" { 121 } else { 301 };
            atomic_write_json(
                &prep.join("controller.json"),
                &serde_json::to_value(ctrl).unwrap(),
            )
            .unwrap();
            let sim = run_native_simulation(&NativeSimRequest {
                robot: robot.into(),
                urdf_path: urdf,
                controller_path: prep.join("controller.json"),
                fixture: "standard".into(),
                out_dir: run.clone(),
                bound_scene_path: None,
                env_path: None,
                record_video: true,
                record_fps: 20,
                live_view: None,
                cancel: None,
                robot_trace: true,
            })
            .unwrap();
            assert!(sim.task_success, "{robot} sweep: {}", sim.result_json);
            retain_video(&run, recipe);
            fs::remove_dir_all(dir).unwrap();
        }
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
        assert!(trace
            .iter()
            .enumerate()
            .all(|(i, point)| point["physics_step"] == json!(i + 1)));
        let last = trace.last().unwrap();
        let at = last["joints"]
            .as_array()
            .unwrap()
            .iter()
            .position(|j| j == "left_j2_pitch")
            .unwrap();
        assert_eq!(last["target_joint"], "left_j2_pitch");
        assert!(
            (last["positions_rad"][at].as_f64().unwrap() - outcome.measured_delta).abs() < 1e-6
        );
        assert!((last["commanded"][at].as_f64().unwrap() - outcome.requested_delta).abs() < 1e-6);
        let recording: Value =
            serde_json::from_slice(&fs::read(run_dir.join("recording.json")).unwrap()).unwrap();
        assert_eq!(
            (&recording["robot_trace"], &recording["dt_s"]),
            (&json!(true), &json!(0.01))
        );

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

    #[test]
    fn floor_support_slabs_do_not_fail_simulations_while_real_obstacles_still_do() {
        let floor_slab = NexusEnvObject {
            id: "f1".into(),
            name: "Lab floor front left".into(),
            position_m: [-0.25, 1.5, -0.05],
            dimensions_m: [3.5, 3.0, 0.05],
            yaw_deg: 0.0,
            movable: false,
            friction: 0.65,
            color: Some("light gray".into()),
        };
        let floor_cube = NexusEnvObject {
            id: "c1".into(),
            name: "Red floor cube".into(),
            position_m: [0.35, -1.55, 0.0],
            dimensions_m: [0.15, 0.15, 0.15],
            yaw_deg: 25.0,
            movable: true,
            friction: 0.65,
            color: Some("red".into()),
        };
        let pillar = NexusEnvObject {
            id: "obs-1".into(),
            name: "Steel pillar".into(),
            position_m: [0.22, 0.22, 0.0],
            dimensions_m: [0.22, 0.22, 0.75],
            yaw_deg: 0.0,
            movable: false,
            friction: 0.75,
            color: Some("red".into()),
        };
        assert!(is_floor_support_object(&floor_slab, 0.0));
        assert!(is_floor_support_object(&floor_slab, -0.78));
        assert!(!is_floor_support_object(&floor_cube, 0.0));
        assert!(!is_floor_support_object(&pillar, 0.0));

        // Full closed-loop Adora Nano run standing directly on tiled floor slabs inside a lab room.
        let root = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../..");
        let urdf = root.join("data/adora_nano/adora_nano.urdf");
        let out_dir = std::env::temp_dir().join(format!(
            "dorobot-nexus-floor-slab-test-{}",
            std::process::id()
        ));
        let _ = fs::remove_dir_all(&out_dir);
        let prep_dir = out_dir.join("prepare");
        let run_dir = out_dir.join("run");
        let env_file = out_dir.join("nexus-env.json");

        prepare_controller(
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
        .expect("prepare_controller");

        let room_env = NexusEnvironment {
            gravity_z: 0.0,
            friction: 0.65,
            objects: vec![
                floor_slab.clone(),
                NexusEnvObject {
                    id: "f2".into(),
                    name: "Lab floor front right".into(),
                    position_m: [-0.25, -1.5, -0.05],
                    dimensions_m: [3.5, 3.0, 0.05],
                    yaw_deg: 0.0,
                    movable: false,
                    friction: 0.65,
                    color: Some("light gray".into()),
                },
                NexusEnvObject {
                    id: "w1".into(),
                    name: "Left wall front".into(),
                    position_m: [-0.27, 2.96, 0.0],
                    dimensions_m: [3.46, 0.08, 2.8],
                    yaw_deg: 0.0,
                    movable: false,
                    friction: 0.65,
                    color: Some("white".into()),
                },
                NexusEnvObject {
                    id: "b1".into(),
                    name: "Student lab pedestal 1".into(),
                    position_m: [0.95, 1.12, 0.0],
                    dimensions_m: [0.55, 0.74, 0.85],
                    yaw_deg: 0.0,
                    movable: false,
                    friction: 0.65,
                    color: Some("blue".into()),
                },
                floor_cube,
            ],
        };
        fs::write(&env_file, serde_json::to_vec_pretty(&room_env).unwrap()).unwrap();

        let outcome = run_native_simulation(&NativeSimRequest {
            robot: "Nano".into(),
            urdf_path: urdf,
            controller_path: prep_dir.join("controller.json"),
            fixture: "standard".into(),
            out_dir: run_dir.clone(),
            bound_scene_path: None,
            env_path: Some(env_file),
            record_video: true,
            record_fps: 20,
            live_view: None,
            cancel: None,
            robot_trace: false,
        })
        .expect("lab room run succeeded");

        assert!(
            outcome.task_success,
            "robot standing on floor slabs must pass: {}",
            outcome.result_json
        );
        assert!(
            outcome.result_json["environment_contacts"]
                .as_object()
                .is_some_and(|m| m.is_empty()),
            "floor slabs must not trigger obstacle contacts: {}",
            outcome.result_json["environment_contacts"]
        );
        let img = image::open(run_dir.join("frame.png")).expect("valid rendered PNG");
        assert_eq!((img.width(), img.height()), (renderer::FRAME_WIDTH, renderer::FRAME_HEIGHT));
        let _ = fs::remove_dir_all(&out_dir);
    }

    #[cfg(not(debug_assertions))]
    #[test]
    fn native_nexus3d_floating_base_pickup_drives_grasps_and_places_cube() {
        pickup_with_video(false);
    }

    #[cfg(not(debug_assertions))]
    #[test]
    fn native_nexus3d_floating_base_pickup_pure_rgb_blind_with_video() {
        pickup_with_video(true);
    }

    fn pickup_with_video(rgb_only: bool) {
        let root = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../..");
        let urdf = root.join("data/adora_nano/adora_nano.urdf");
        let out_dir =
            std::env::temp_dir().join(format!("dorobot-nexus-pickup-test-{}", std::process::id()));
        let _ = fs::remove_dir_all(&out_dir);
        let prep_dir = out_dir.join("prepare");
        let run_dir = out_dir.join("run");
        let env_file = out_dir.join("nexus-env.json");

        prepare_pickup_controller(
            "Nano",
            &urdf,
            "Pick up the red floor cube and place it on the workbench table.",
            "reference",
            &prep_dir,
            vec!["Red floor cube".into()],
            vec!["Workbench table".into()],
            Some("Pure-Rust floating-base pickup".into()),
        )
        .expect("prepare_pickup_controller");

        if rgb_only {
            let path = prep_dir.join("controller.json");
            let mut config: Value = serde_json::from_slice(&fs::read(&path).unwrap()).unwrap();
            config["rgb_only"] = json!(true);
            config["color_order"] = json!("red");
            for key in ["joint", "delta_rad", "target_objects"] {
                config.as_object_mut().unwrap().remove(key);
            }
            atomic_write_json(&path, &config).unwrap();
        }

        // Nano-compatible workbench room: 0.44m tall table + 4cm dynamic Red floor cube
        let pickup_env = NexusEnvironment {
            gravity_z: -9.81,
            friction: 0.75,
            objects: vec![
                NexusEnvObject {
                    id: "floor-1".into(),
                    name: "Lab floor".into(),
                    position_m: [0.5, 0.0, -0.05],
                    dimensions_m: [5.0, 5.0, 0.05],
                    yaw_deg: 0.0,
                    movable: false,
                    friction: 0.85,
                    color: Some("light gray".into()),
                },
                NexusEnvObject {
                    id: "table-1".into(),
                    name: "Workbench table".into(),
                    position_m: [0.25, 1.05, 0.0],
                    dimensions_m: [1.10, 0.56, 0.44],
                    yaw_deg: 0.0,
                    movable: false,
                    friction: 0.85,
                    color: Some("wood".into()),
                },
                NexusEnvObject {
                    id: "cube-red".into(),
                    name: "Red floor cube".into(),
                    position_m: [0.68, 0.08, 0.0],
                    dimensions_m: [0.04, 0.04, 0.04],
                    yaw_deg: 0.0,
                    movable: true,
                    friction: 1.2,
                    color: Some("red".into()),
                },
            ],
        };
        fs::write(&env_file, serde_json::to_vec_pretty(&pickup_env).unwrap()).unwrap();

        let outcome = run_native_simulation(&NativeSimRequest {
            robot: "Nano".into(),
            urdf_path: urdf,
            controller_path: prep_dir.join("controller.json"),
            fixture: "standard".into(),
            out_dir: run_dir.clone(),
            bound_scene_path: None,
            env_path: Some(env_file),
            record_video: true,
            record_fps: 5,
            live_view: None,
            cancel: None,
            robot_trace: false,
        })
        .expect("pickup run succeeded");

        eprintln!(
            "[native pickup] passed={} steps={} cubes={} contacts={} err={:?}",
            outcome.task_success,
            outcome.steps,
            outcome.result_json["cubes"],
            outcome.result_json["environment_contacts"],
            outcome.result_json["error"]
        );
        assert!(
            outcome.result_json["cubes"]["Red floor cube"]["picked_up"]
                .as_bool()
                .unwrap_or(false),
            "expected Red floor cube to be physically lifted: {}",
            outcome.result_json
        );
        assert!(
            outcome.task_success,
            "expected floating-base pickup Passed: {}",
            outcome.result_json
        );
        let record: Value =
            serde_json::from_slice(&fs::read(run_dir.join("recording.json")).unwrap()).unwrap();
        assert_eq!(
            record["video_steps"].as_array().unwrap().last().unwrap(),
            &json!(outcome.steps)
        );
        if rgb_only {
            assert_eq!(outcome.result_json["perception_mode"], "onboard_rgb");
            assert!(run_dir.join("actions.jsonl").is_file());
            assert!(run_dir.join("calibration.json").is_file());
        }
        retain_video(&run_dir, if rgb_only { "pickup_rgb" } else { "pickup" });
        if std::env::var_os("DOROBOT_KEEP_PICKUP_FRAMES").is_some() {
            eprintln!("[native pickup] kept frames at {}", run_dir.display());
        } else {
            let _ = fs::remove_dir_all(&out_dir);
        }
    }

    #[cfg(not(debug_assertions))]
    #[test]
    fn native_nexus3d_floating_base_pickup_two_cubes_side_by_side() {
        let root = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../..");
        let urdf = root.join("data/adora_nano/adora_nano.urdf");
        let out_dir = std::env::temp_dir().join(format!(
            "dorobot-nexus-pickup-two-test-{}",
            std::process::id()
        ));
        let _ = fs::remove_dir_all(&out_dir);
        let prep_dir = out_dir.join("prepare");
        let run_dir = out_dir.join("run");
        let env_file = out_dir.join("nexus-env.json");

        prepare_pickup_controller(
            "Nano",
            &urdf,
            "Pick up the red floor cube and blue floor cube and place both side by side on the workbench table.",
            "reference",
            &prep_dir,
            vec!["Red floor cube".into(), "Blue floor cube".into()],
            vec!["Workbench table".into()],
            Some("Pure-Rust floating-base two-cube pickup".into()),
        )
        .expect("prepare_pickup_controller");

        let pickup_env = NexusEnvironment {
            gravity_z: -9.81,
            friction: 0.75,
            objects: vec![
                NexusEnvObject {
                    id: "floor-1".into(),
                    name: "Lab floor".into(),
                    position_m: [0.5, 0.0, -0.05],
                    dimensions_m: [5.0, 5.0, 0.05],
                    yaw_deg: 0.0,
                    movable: false,
                    friction: 0.85,
                    color: Some("light gray".into()),
                },
                NexusEnvObject {
                    id: "table-1".into(),
                    name: "Workbench table".into(),
                    position_m: [0.25, 1.05, 0.0],
                    dimensions_m: [1.10, 0.56, 0.44],
                    yaw_deg: 0.0,
                    movable: false,
                    friction: 0.85,
                    color: Some("wood".into()),
                },
                NexusEnvObject {
                    id: "cube-red".into(),
                    name: "Red floor cube".into(),
                    position_m: [0.68, 0.08, 0.0],
                    dimensions_m: [0.04, 0.04, 0.04],
                    yaw_deg: 0.0,
                    movable: true,
                    friction: 1.2,
                    color: Some("red".into()),
                },
                NexusEnvObject {
                    id: "cube-blue".into(),
                    name: "Blue floor cube".into(),
                    position_m: [0.62, -0.32, 0.0],
                    dimensions_m: [0.04, 0.04, 0.04],
                    yaw_deg: 0.0,
                    movable: true,
                    friction: 1.2,
                    color: Some("blue".into()),
                },
            ],
        };
        fs::write(&env_file, serde_json::to_vec_pretty(&pickup_env).unwrap()).unwrap();

        let outcome = run_native_simulation(&NativeSimRequest {
            robot: "Nano".into(),
            urdf_path: urdf,
            controller_path: prep_dir.join("controller.json"),
            fixture: "standard".into(),
            out_dir: run_dir,
            bound_scene_path: None,
            env_path: Some(env_file),
            record_video: false,
            record_fps: 5,
            live_view: None,
            cancel: None,
            robot_trace: false,
        })
        .expect("two-cube pickup run succeeded");

        eprintln!(
            "[native two-cube pickup] passed={} steps={} cubes={} contacts={} err={:?}",
            outcome.task_success,
            outcome.steps,
            outcome.result_json["cubes"],
            outcome.result_json["environment_contacts"],
            outcome.result_json["error"]
        );
        assert!(
            outcome.task_success,
            "expected two-cube floating-base pickup Passed: {}",
            outcome.result_json
        );
        assert!(
            outcome.result_json["environment_contacts"]
                .as_object()
                .is_some_and(|m| m.is_empty()),
            "expected zero environment contacts: {}",
            outcome.result_json["environment_contacts"]
        );
        let red = &outcome.result_json["cubes"]["Red floor cube"];
        let blue = &outcome.result_json["cubes"]["Blue floor cube"];
        assert!(red["picked_up"].as_bool().unwrap_or(false));
        assert!(red["placed"].as_bool().unwrap_or(false));
        assert!(blue["picked_up"].as_bool().unwrap_or(false));
        assert!(blue["placed"].as_bool().unwrap_or(false));

        let rx = red["final_pos_m"][0].as_f64().unwrap();
        let ry = red["final_pos_m"][1].as_f64().unwrap();
        let bx = blue["final_pos_m"][0].as_f64().unwrap();
        let by = blue["final_pos_m"][1].as_f64().unwrap();
        let sep = ((rx - bx).powi(2) + (ry - by).powi(2)).sqrt();
        assert!(
            sep > 0.045,
            "expected side-by-side non-overlapping cubes (>0.045 m apart), got {:.4} m (red=[{:.3},{:.3}] blue=[{:.3},{:.3}])",
            sep,
            rx,
            ry,
            bx,
            by
        );
        let _ = fs::remove_dir_all(&out_dir);
    }

    #[test]
    fn native_nexus3d_pickup_school02_feasibility_and_zero_floor_contacts() {
        let root = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../..");
        let urdf = root.join("data/adora_nano/adora_nano.urdf");
        let out_dir = std::env::temp_dir().join(format!(
            "dorobot-nexus-pickup-school02-test-{}",
            std::process::id()
        ));
        let _ = fs::remove_dir_all(&out_dir);
        let prep_dir = out_dir.join("prepare");
        let run_dir = out_dir.join("run");
        let env_file = out_dir.join("nexus-env.json");

        prepare_pickup_controller(
            "Nano",
            &urdf,
            "Pick up the red floor cube and place it on the center table placement surface.",
            "reference",
            &prep_dir,
            vec!["Red floor cube".into()],
            vec!["Center table placement surface".into()],
            Some("School02 feasibility audit".into()),
        )
        .expect("prepare_pickup_controller");

        // Reproduces School02's 4 tiled floor slabs, 0.93 m tall lab table, and 0.15 m cube.
        let school02_env = NexusEnvironment {
            gravity_z: -9.81,
            friction: 0.65,
            objects: vec![
                NexusEnvObject {
                    id: "f1".into(),
                    name: "Lab floor front left".into(),
                    position_m: [-0.25, 1.5, -0.05],
                    dimensions_m: [3.5, 3.0, 0.05],
                    yaw_deg: 0.0,
                    movable: false,
                    friction: 0.65,
                    color: Some("light gray".into()),
                },
                NexusEnvObject {
                    id: "f2".into(),
                    name: "Lab floor front right".into(),
                    position_m: [-0.25, -1.5, -0.05],
                    dimensions_m: [3.5, 3.0, 0.05],
                    yaw_deg: 0.0,
                    movable: false,
                    friction: 0.65,
                    color: Some("light gray".into()),
                },
                NexusEnvObject {
                    id: "f3".into(),
                    name: "Lab floor back left".into(),
                    position_m: [-3.75, 1.5, -0.05],
                    dimensions_m: [3.5, 3.0, 0.05],
                    yaw_deg: 0.0,
                    movable: false,
                    friction: 0.65,
                    color: Some("light gray".into()),
                },
                NexusEnvObject {
                    id: "f4".into(),
                    name: "Lab floor back right".into(),
                    position_m: [-3.75, -1.5, -0.05],
                    dimensions_m: [3.5, 3.0, 0.05],
                    yaw_deg: 0.0,
                    movable: false,
                    friction: 0.65,
                    color: Some("light gray".into()),
                },
                NexusEnvObject {
                    id: "table-center".into(),
                    name: "Center table placement surface".into(),
                    position_m: [0.0, 1.35, 0.0],
                    dimensions_m: [1.4, 0.70, 0.93],
                    yaw_deg: 0.0,
                    movable: false,
                    friction: 0.65,
                    color: Some("wood".into()),
                },
                NexusEnvObject {
                    id: "cube-red".into(),
                    name: "Red floor cube".into(),
                    position_m: [0.65, -0.45, 0.0],
                    dimensions_m: [0.15, 0.15, 0.15],
                    yaw_deg: 25.0,
                    movable: true,
                    friction: 0.65,
                    color: Some("red".into()),
                },
            ],
        };
        fs::write(&env_file, serde_json::to_vec_pretty(&school02_env).unwrap()).unwrap();

        let outcome = run_native_simulation(&NativeSimRequest {
            robot: "Nano".into(),
            urdf_path: urdf,
            controller_path: prep_dir.join("controller.json"),
            fixture: "standard".into(),
            out_dir: run_dir,
            bound_scene_path: None,
            env_path: Some(env_file),
            record_video: false,
            record_fps: 5,
            live_view: None,
            cancel: None,
            robot_trace: false,
        })
        .expect("School02 run returned honest feasibility outcome");

        assert!(
            !outcome.task_success,
            "School02 0.15 m cube + 0.93 m table must fail honestly: {}",
            outcome.result_json
        );
        assert!(
            outcome.result_json["environment_contacts"]
                .as_object()
                .is_some_and(|m| m.is_empty()),
            "tiled floor slabs must trigger zero false-positive contacts: {}",
            outcome.result_json["environment_contacts"]
        );
        let err = outcome.result_json["error"].as_str().unwrap_or("");
        assert!(
            err.contains("0.085 m"),
            "expected 0.085 m jaw opening diagnostic in error: {err}"
        );
        assert!(
            err.contains("0.72 m"),
            "expected 0.72 m arm reach diagnostic in error: {err}"
        );
        let _ = fs::remove_dir_all(&out_dir);
    }

    #[cfg(not(debug_assertions))]
    #[test]
    fn native_nexus3d_visual_approach_pure_rgb() {
        let urdf = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
            .join("../../data/adora_nano/adora_nano.urdf");
        if !urdf.is_file() {
            return;
        }
        let out_dir = std::env::temp_dir().join(format!(
            "nexus_visual_approach_{}",
            std::time::SystemTime::now()
                .duration_since(std::time::UNIX_EPOCH)
                .unwrap()
                .as_nanos()
        ));
        let prep_dir = out_dir.join("prepare");
        let run_dir = out_dir.join("run");
        fs::create_dir_all(&prep_dir).unwrap();
        let inspection = inspect_urdf("Nano", &urdf, &prep_dir).unwrap();
        let ctrl = json!({
            "kind": "visual-approach",
            "robot": "Nano",
            "joint": "left_j2_pitch",
            "delta_rad": 0.10,
            "color": "red",
            "standoff_m": 0.45,
            "task": "Approach the red floor cube using onboard RGB and stop 0.45 m away",
            "provider": "reference",
            "model_hash": inspection.model_hash,
        });
        atomic_write_json(&prep_dir.join("controller.json"), &ctrl).unwrap();

        let t0 = Instant::now();
        let outcome = run_native_simulation(&NativeSimRequest {
            robot: "Nano".into(),
            urdf_path: urdf,
            controller_path: prep_dir.join("controller.json"),
            fixture: "standard".into(),
            out_dir: run_dir.clone(),
            bound_scene_path: None,
            env_path: None,
            record_video: true,
            record_fps: 5,
            live_view: None,
            cancel: None,
            robot_trace: false,
        })
        .expect("visual-approach simulation completed");
        let wall_s = t0.elapsed().as_secs_f64();
        println!(
            "VISUAL_APPROACH_RESULT: passed={} wall_s={:.2} steps={} final_dist_m={:.4} err_m={:.4} frames={} contacts={}",
            outcome.task_success,
            wall_s,
            outcome.steps,
            outcome.measured_delta,
            (outcome.measured_delta - outcome.requested_delta).abs(),
            outcome.result_json["video_frames"],
            outcome.result_json["contacts"]
        );
        assert!(
            outcome.task_success,
            "pure-RGB visual-approach failed: {}",
            outcome.result_json
        );
        assert!(
            outcome.result_json["video_frames"].as_u64().unwrap_or(0) >= 20,
            "expected recorded video frames: {}",
            outcome.result_json
        );
        assert!(run_dir.join("camera/000000.png").is_file());
        retain_video(&run_dir, "visual_approach");
        let _ = fs::remove_dir_all(&out_dir);
    }

    #[cfg(not(debug_assertions))]
    #[test]
    fn native_nexus3d_g1_standing_reach() {
        let urdf = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../data/g1/g1.urdf");
        if !urdf.is_file() {
            return;
        }
        let out_dir = std::env::temp_dir().join(format!(
            "nexus_g1_standing_{}",
            std::time::SystemTime::now()
                .duration_since(std::time::UNIX_EPOCH)
                .unwrap()
                .as_nanos()
        ));
        let prep_dir = out_dir.join("prepare");
        let run_dir = out_dir.join("run");
        fs::create_dir_all(&prep_dir).unwrap();
        let inspection = inspect_urdf("G1", &urdf, &prep_dir).unwrap();
        let ctrl = json!({
            "kind": "standing-inspection",
            "robot": "G1",
            "joint": "left_shoulder_pitch_joint",
            "delta_rad": 0.15,
            "trunk_pitch_rad": 0.0,
            "trunk_yaw_rad": 0.0,
            "task": "Stand and track left_shoulder_pitch_joint by 0.15 rad",
            "provider": "reference",
            "model_hash": inspection.model_hash,
        });
        atomic_write_json(&prep_dir.join("controller.json"), &ctrl).unwrap();

        let t0 = Instant::now();
        let outcome = run_native_simulation(&NativeSimRequest {
            robot: "G1".into(),
            urdf_path: urdf,
            controller_path: prep_dir.join("controller.json"),
            fixture: "standard".into(),
            out_dir: run_dir.clone(),
            bound_scene_path: None,
            env_path: None,
            record_video: true,
            record_fps: 5,
            live_view: None,
            cancel: None,
            robot_trace: false,
        })
        .expect("G1 standing-inspection completed");
        let wall_s = t0.elapsed().as_secs_f64();
        println!(
            "G1_STANDING_RESULT: passed={} wall_s={:.2} steps={} tilt_deg={} feet_steps={} err_rad={}",
            outcome.task_success,
            wall_s,
            outcome.steps,
            outcome.result_json["peak_tilt_deg"],
            outcome.result_json["both_feet_loaded_steps"],
            outcome.result_json["final_shoulder_error_rad"]
        );
        assert!(
            outcome.task_success,
            "G1 standing-inspection failed: {}",
            outcome.result_json
        );
        // Also verify pure-Rust G1 ridge trainer directly on this fresh standing trial!
        let train_dir = out_dir.join("train_reach");
        let trained = trainers::train_g1_reach_checkpoint(&run_dir, None, &train_dir)
            .expect("G1 ridge trainer succeeded on live trial");
        assert!(trained["reach_checkpoint"].is_string());
        retain_video(&run_dir, "g1_standing");
        let _ = fs::remove_dir_all(&out_dir);
    }

    #[cfg(not(debug_assertions))]
    #[test]
    fn native_nexus3d_g1_standing_impact_recovery_with_video() {
        let urdf = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../data/g1/g1.urdf");
        if !urdf.is_file() {
            return;
        }
        let out_dir = std::env::temp_dir().join(format!(
            "nexus_g1_impact_{}",
            std::time::SystemTime::now()
                .duration_since(std::time::UNIX_EPOCH)
                .unwrap()
                .as_nanos()
        ));
        let prep_dir = out_dir.join("prepare");
        let run_dir = out_dir.join("run");
        fs::create_dir_all(&prep_dir).unwrap();
        let inspection = inspect_urdf("G1", &urdf, &prep_dir).unwrap();
        let ctrl = json!({
            "kind": "standing-inspection",
            "robot": "G1",
            "joint": "left_shoulder_pitch_joint",
            "delta_rad": 0.10,
            "trunk_pitch_rad": 0.0,
            "trunk_yaw_rad": 0.0,
            "task": "Stand, absorb frontal torso impact, and track left_shoulder_pitch_joint by 0.10 rad",
            "provider": "reference",
            "model_hash": inspection.model_hash,
        });
        atomic_write_json(&prep_dir.join("controller.json"), &ctrl).unwrap();

        let t0 = Instant::now();
        let outcome = run_native_simulation(&NativeSimRequest {
            robot: "G1".into(),
            urdf_path: urdf,
            controller_path: prep_dir.join("controller.json"),
            fixture: "impact".into(),
            out_dir: run_dir.clone(),
            bound_scene_path: None,
            env_path: None,
            record_video: true,
            record_fps: 5,
            live_view: None,
            cancel: None,
            robot_trace: true,
        })
        .expect("G1 impact recovery completed");
        let wall_s = t0.elapsed().as_secs_f64();
        println!(
            "G1_IMPACT_RESULT: passed={} wall_s={:.2} tilt_deg={} feet={} err={} frames={} dist={}",
            outcome.task_success,
            wall_s,
            outcome.result_json["peak_tilt_deg"],
            outcome.result_json["both_feet_loaded_steps"],
            outcome.result_json["final_shoulder_error_rad"],
            outcome.result_json["video_frames"],
            outcome.result_json["disturbance"]
        );
        let vframes = outcome.result_json["video_frames"].as_u64().unwrap_or(0);
        assert!(
            vframes >= 20,
            "expected >=20 recorded G1 frames, got {vframes}"
        );
        assert!(run_dir.join("camera/000000.png").is_file());
        assert!(run_dir.join("impact-contacts.json").is_file());
        assert!(run_dir.join("robot-trace.jsonl").is_file());
        let rec: Value =
            serde_json::from_slice(&fs::read(run_dir.join("recording.json")).unwrap()).unwrap();
        assert_eq!(rec["video_frames"].as_u64(), Some(vframes));
        assert!(rec["fps"].as_u64().is_some());
        let traj: Value =
            serde_json::from_slice(&fs::read(run_dir.join("trajectory.json")).unwrap()).unwrap();
        assert!(traj.is_array(), "trajectory.json must be top-level array");
        assert!(
            outcome.result_json["both_feet_loaded_steps"]
                .as_u64()
                .unwrap()
                >= 1500
        );
        assert!(outcome.result_json["peak_tilt_deg"].as_f64().unwrap() < 20.0);
        let contacts: Vec<Value> =
            serde_json::from_slice(&fs::read(run_dir.join("impact-contacts.json")).unwrap())
                .unwrap();
        assert!(!contacts.is_empty());
        assert!(contacts.iter().all(|hit| hit["body"] == "disturbance_block"
            && hit["robot_link"].as_str().unwrap().contains("torso")));
        assert!(
            outcome.result_json["disturbance"]["recovered_step"]
                .as_u64()
                .unwrap()
                > contacts.last().unwrap()["step"].as_u64().unwrap()
        );
        retain_video(&run_dir, "g1_impact");
        assert!(
            outcome.task_success,
            "G1 standing impact recovery failed: {}",
            outcome.result_json
        );
        let _ = fs::remove_dir_all(&out_dir);
    }
}
