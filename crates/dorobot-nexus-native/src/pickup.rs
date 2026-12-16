//! Pure-Rust floating-base Nexus 3D multi-cube pick-and-place (`table-transfer`) engine,
//! closed-loop 17-DoF controller, and independent physics contact judge.

mod onboard;
use crate::vision::{
    self, OnboardCameraId, TargetColor, DEFAULT_CAM_HEIGHT as H, DEFAULT_CAM_WIDTH as W,
    DEFAULT_FOV_Y_DEG as FOV,
};
use std::collections::{BTreeMap, HashMap, HashSet, VecDeque};
use std::fs;
use std::io::{self, Write};
use std::path::Path;
use std::time::{Duration, Instant};

use khal::backend::Backend as _;
use nexus3d::prelude::{NexusPipeline, NexusPipelineMask, NexusState};
use rapier3d::prelude as rp;
use rapier3d_urdf::{UrdfLoaderOptions, UrdfMultibodyOptions, UrdfRobot};
use serde_json::{json, Value};

use crate::kinematics::{
    left_grip_offset_for_cube, wheel_rates, NanoKinematics, Transform3, NANO_MAX_ARM_HEIGHT_M,
    NANO_MAX_JAW_OPENING_M,
};
use crate::navigation::{dist2, drive_toward, turn_toward, wrap_angle, NavMap};
use crate::renderer::{self, LinkBodyBinding};
use crate::{
    atomic_write_json, is_floor_support_object, is_urdf_link_empty, select_nexus_backend,
    LiveCadenceBasis, LiveViewMode, NativeController, NativeSimOutcome, NativeSimRequest,
    NexusEnvObject, NexusEnvironment, SceneInspection, SimViewWindow,
};

const DT: f32 = 0.01;
const CONTROL_STRIDE: usize = 5; // 20 Hz navigation / state-machine ticks
const GRIP_OPEN_RAD: f64 = -0.30;
const GRIP_CLOSED_RAD: f64 = 0.43;
const MAX_STEPS_PER_CUBE: usize = 7600;
const BASE_SPAWN_Z: f32 = 0.036; // Nano wheel bottoms sit at local -0.0341 m

#[derive(Clone, Debug)]
struct CubeRuntime {
    name: String,
    body_idx: usize,
    dims: [f64; 3],
    yaw_rad: f64,
    initial_pos: [f64; 3],
    max_z: f64,
    lift_steps: usize,
    picked_up: bool,
    placed_stable_steps: usize,
    placed: bool,
    final_pos: [f64; 3],
    table_contact_tail: VecDeque<bool>,
    nearest_table_edge_m: Option<f64>,
}

#[derive(Clone, Debug)]
struct SurfaceTarget {
    name: String,
    center: [f64; 2],
    half: [f64; 2],
    top_z: f64,
    yaw_rad: f64,
}

impl SurfaceTarget {
    fn from_obj(obj: &NexusEnvObject) -> Self {
        Self {
            name: obj.name.clone(),
            center: [obj.position_m[0], obj.position_m[1]],
            half: [obj.dimensions_m[0] * 0.5, obj.dimensions_m[1] * 0.5],
            top_z: obj.position_m[2] + obj.dimensions_m[2],
            yaw_rad: obj.yaw_deg.to_radians(),
        }
    }

    fn world_from_local(&self, lx: f64, ly: f64) -> [f64; 2] {
        let (sy, cy) = self.yaw_rad.sin_cos();
        [
            self.center[0] + lx * cy - ly * sy,
            self.center[1] + lx * sy + ly * cy,
        ]
    }

    fn local_from_world(&self, wx: f64, wy: f64) -> [f64; 2] {
        let dx = wx - self.center[0];
        let dy = wy - self.center[1];
        let (sy, cy) = (-self.yaw_rad).sin_cos();
        [dx * cy - dy * sy, dx * sy + dy * cy]
    }

    fn contains_xy(&self, wx: f64, wy: f64, margin: f64) -> bool {
        let [lx, ly] = self.local_from_world(wx, wy);
        lx.abs() <= self.half[0] + margin && ly.abs() <= self.half[1] + margin
    }

    /// Picks a side-by-side placement slot near the edge facing `approach_from`, returning
    /// `(slot_world_xy, dock_world_xy, dock_yaw_rad)`.
    /// Faces Nano straight into the table edge (`dock_gap = 0.35 m`, leaving >7 cm clearance in
    /// front of the carried cube during turning and vertical raising) and shifts the dock
    /// `-0.22 m` laterally so Nano's left shoulder (`y_local = +0.23 m`) aligns dead-center over
    /// `slot_world` for a level `solve_supported_grasp` placement.
    fn slot_and_dock(
        &self,
        slot_index: usize,
        total_slots: usize,
        approach_from: [f64; 2],
        nav_map: &NavMap,
    ) -> Option<([f64; 2], [f64; 2], f64)> {
        let spacing = 0.095f64;
        let offset_along =
            (slot_index as f64 - (total_slots.saturating_sub(1) as f64) * 0.5) * spacing;
        let inset = 0.060f64;
        let dock_gap = 0.385f64; // base center distance outside table edge (clear of cube & arm during turn/raise)

        let mut candidates: Vec<(f64, [f64; 2], [f64; 2], f64)> = Vec::new();
        for &(along_y, sign) in &[(false, -1.0), (false, 1.0), (true, -1.0), (true, 1.0)] {
            let (slot_local, raw_dock_local) = if !along_y {
                let along_clamped = offset_along.clamp(
                    -(self.half[0] - 0.06).max(0.0),
                    (self.half[0] - 0.06).max(0.0),
                );
                (
                    [along_clamped, sign * (self.half[1] - inset.min(self.half[1] * 0.6))],
                    [along_clamped, sign * (self.half[1] + dock_gap)],
                )
            } else {
                let along_clamped = offset_along.clamp(
                    -(self.half[1] - 0.06).max(0.0),
                    (self.half[1] - 0.06).max(0.0),
                );
                (
                    [sign * (self.half[0] - inset.min(self.half[0] * 0.6)), along_clamped],
                    [sign * (self.half[0] + dock_gap), along_clamped],
                )
            };
            let slot_world = self.world_from_local(slot_local[0], slot_local[1]);
            let raw_dock_world = self.world_from_local(raw_dock_local[0], raw_dock_local[1]);
            let inward_yaw =
                (slot_world[1] - raw_dock_world[1]).atan2(slot_world[0] - raw_dock_world[0]);
            // Unit vector pointing to Nano's LEFT (`+Y_base`) when facing `inward_yaw`.
            let left_dir = [-inward_yaw.sin(), inward_yaw.cos()];
            // Shift dock right by 0.22 m so Nano's left arm (`y_local = +0.22 m`) points straight at slot.
            let shifted_dock = [
                raw_dock_world[0] - 0.22 * left_dir[0],
                raw_dock_world[1] - 0.22 * left_dir[1],
            ];
            let dock_world = if nav_map.clear(shifted_dock) {
                shifted_dock
            } else if nav_map.clear(raw_dock_world) {
                raw_dock_world
            } else {
                continue;
            };
            candidates.push((dist2(approach_from, dock_world), slot_world, dock_world, inward_yaw));
        }
        candidates.sort_by(|a, b| a.0.total_cmp(&b.0));
        candidates
            .first()
            .map(|&(_, slot_world, dock_world, dock_yaw)| (slot_world, dock_world, dock_yaw))
    }
}

/// Recomputes link world poses and joint local frames using the URDF-standard extrinsic XYZ
/// (`Rz(yaw) * Ry(pitch) * Rx(roll)`) convention, correcting `rapier3d-urdf 0.34`'s `EulerRot::XYZ`.
pub(crate) fn fix_urdf_rpy_frames(
    urdf_robot: &mut UrdfRobot,
    parsed_urdf: &urdf_rs::Robot,
    root_shift: rp::Pose,
) {
    if urdf_robot.links.len() != parsed_urdf.links.len()
        || urdf_robot.joints.len() != parsed_urdf.joints.len()
    {
        return;
    }
    let urdf_origin_pose = |o: &urdf_rs::Pose| -> rp::Pose {
        let q = rp::Rotation::from_rotation_z(o.rpy[2] as f32)
            * rp::Rotation::from_rotation_y(o.rpy[1] as f32)
            * rp::Rotation::from_rotation_x(o.rpy[0] as f32);
        rp::Pose::from_parts(
            rp::Vector::new(o.xyz[0] as f32, o.xyz[1] as f32, o.xyz[2] as f32),
            q,
        )
    };

    let name_to_idx: HashMap<&str, usize> = parsed_urdf
        .links
        .iter()
        .enumerate()
        .map(|(i, l)| (l.name.as_str(), i))
        .collect();
    let mut has_parent = vec![false; parsed_urdf.links.len()];
    for j in &parsed_urdf.joints {
        if let Some(&ci) = name_to_idx.get(j.child.link.as_str()) {
            has_parent[ci] = true;
        }
    }

    let mut poses: Vec<Option<rp::Pose>> = vec![None; parsed_urdf.links.len()];
    for (i, &hp) in has_parent.iter().enumerate() {
        if !hp {
            poses[i] = Some(root_shift);
            urdf_robot.links[i].body.set_position(root_shift, false);
        }
    }

    for _ in 0..parsed_urdf.joints.len() {
        let mut progressed = false;
        for (ji, uj) in parsed_urdf.joints.iter().enumerate() {
            let Some(&pi) = name_to_idx.get(uj.parent.link.as_str()) else {
                continue;
            };
            let Some(&ci) = name_to_idx.get(uj.child.link.as_str()) else {
                continue;
            };
            if poses[ci].is_some() {
                continue;
            }
            let Some(parent_pose) = poses[pi] else {
                continue;
            };
            let joint_to_parent = urdf_origin_pose(&uj.origin);
            let child_pose = parent_pose * joint_to_parent;
            poses[ci] = Some(child_pose);
            urdf_robot.links[ci].body.set_position(child_pose, false);

            let axis = rp::Vector::new(
                uj.axis.xyz[0] as f32,
                uj.axis.xyz[1] as f32,
                uj.axis.xyz[2] as f32,
            )
            .normalize_or_zero();
            if axis != rp::Vector::ZERO {
                let basis = rp::GenericJoint::complete_ang_frame(axis);
                let frame2 = rp::Pose::from_rotation(basis);
                let frame1 = joint_to_parent * frame2;
                urdf_robot.joints[ji].joint.set_local_frame1(frame1);
                urdf_robot.joints[ji].joint.set_local_frame2(frame2);
            } else {
                urdf_robot.joints[ji].joint.set_local_frame1(joint_to_parent);
                urdf_robot.joints[ji].joint.set_local_frame2(rp::Pose::IDENTITY);
            }
            progressed = true;
        }
        if !progressed {
            break;
        }
    }
}

/// Checks whether a natural-language task description asks for a mobile pick-and-place job.
pub fn is_pickup_task_text(task: &str) -> bool {
    let lower = task.to_ascii_lowercase();
    let has_verb = lower.contains("pick up")
        || lower.contains("pickup")
        || lower.contains("pick and place")
        || lower.contains("pick-and-place")
        || lower.contains("grasp")
        || lower.contains("transport")
        || lower.contains("table-transfer")
        || (lower.contains("carry") && (lower.contains("table") || lower.contains("bench") || lower.contains("surface")))
        || (lower.contains("place") && lower.contains("cube"))
        || task.contains("抓取")
        || task.contains("捡")
        || task.contains("搬运");
    has_verb
}

/// Resolves target pickup objects and target placement surface from controller + scene objects.
fn resolve_pickup_targets<'a>(
    ctrl: &NativeController,
    objects: &'a [NexusEnvObject],
    floor_z: f32,
) -> (Vec<&'a NexusEnvObject>, Option<&'a NexusEnvObject>) {
    let find_obj = |wanted: &str| -> Option<&'a NexusEnvObject> {
        let wl = wanted.trim().to_ascii_lowercase();
        objects
            .iter()
            .find(|o| o.name.to_ascii_lowercase() == wl)
            .or_else(|| {
                objects
                    .iter()
                    .find(|o| o.name.to_ascii_lowercase().contains(&wl))
            })
    };

    let mut targets: Vec<&'a NexusEnvObject> = Vec::new();
    for wanted in &ctrl.target_objects {
        if let Some(obj) = find_obj(wanted) {
            if !targets.iter().any(|t| t.name == obj.name) {
                targets.push(obj);
            }
        }
    }
    if targets.is_empty() {
        // Infer ordered colored floor cubes from task text (e.g. "red, blue and green floor cubes")
        let lower_task = ctrl.task.to_ascii_lowercase();
        let mut color_mentions: Vec<(usize, &str)> = Vec::new();
        for col in ["red", "blue", "green", "yellow", "orange"] {
            if let Some(pos) = lower_task.find(col) {
                color_mentions.push((pos, col));
            }
        }
        color_mentions.sort_by_key(|(p, _)| *p);
        for (_, col) in color_mentions {
            if let Some(obj) = objects.iter().find(|o| {
                !is_floor_support_object(o, floor_z)
                    && o.dimensions_m[2] <= 0.25
                    && (o.name.to_ascii_lowercase().contains(col)
                        || o.color
                            .as_deref()
                            .is_some_and(|c| c.eq_ignore_ascii_case(col)))
                    && !targets.iter().any(|t| t.name == o.name)
            }) {
                targets.push(obj);
            }
        }
    }
    if targets.is_empty() {
        for o in objects {
            if !is_floor_support_object(o, floor_z)
                && o.movable
                && o.dimensions_m[0] <= 0.25
                && o.dimensions_m[1] <= 0.25
                && o.dimensions_m[2] <= 0.25
            {
                targets.push(o);
            }
        }
    }

    let surface = ctrl
        .target_surfaces
        .iter()
        .find_map(|s| find_obj(s))
        .or_else(|| {
            objects.iter().find(|o| {
                let l = o.name.to_ascii_lowercase();
                !is_floor_support_object(o, floor_z)
                    && (l.contains("placement")
                        || l.contains("coffee table")
                        || l.contains("workbench")
                        || l.contains("table")
                        || l.contains("bench")
                        || l.contains("desk"))
            })
        });

    (targets, surface)
}

#[derive(Clone, Debug)]
enum Stage {
    Settle {
        rem: usize,
    },
    PlanToCube,
    DriveToCube {
        route: Vec<[f64; 2]>,
        wp: usize,
        standoff_yaw: f64,
        aligning: bool,
        ticks: usize,
    },
    MoveArm {
        label: &'static str,
        start_q: Vec<f64>,
        goal_q: Vec<f64>,
        step_i: usize,
        total_steps: usize,
        next: Box<Stage>,
    },
    MoveArmPath {
        label: &'static str,
        waypoints: Vec<Vec<f64>>,
        wp_idx: usize,
        start_q: Vec<f64>,
        step_i: usize,
        steps_per_wp: usize,
        next: Box<Stage>,
    },
    ComputePreGrasp,
    ComputeDescend,
    CloseGrip {
        rem: usize,
    },
    ComputeLift,
    PlanToTable,
    DriveToTable {
        route: Vec<[f64; 2]>,
        wp: usize,
        dock_yaw: f64,
        slot_world: [f64; 2],
        aligning: bool,
        ticks: usize,
    },
    ComputePlace {
        slot_world: [f64; 2],
    },
    OpenGrip {
        rem: usize,
    },
    RetractArm,
    PostReleaseSettle {
        rem: usize,
    },
    Done,
}

impl Stage {
    fn hud_label(&self, cube_name: &str) -> String {
        let short = cube_name
            .split_whitespace()
            .next()
            .unwrap_or("CUBE")
            .to_ascii_uppercase();
        match self {
            Stage::Settle { .. } => "SETTLE".into(),
            Stage::PlanToCube | Stage::DriveToCube { .. } => format!("DRIVE {short}"),
            Stage::ComputePreGrasp => format!("PREGRASP {short}"),
            Stage::ComputeDescend => format!("DESCEND {short}"),
            Stage::CloseGrip { .. } => format!("GRASP {short}"),
            Stage::ComputeLift => format!("LIFT {short}"),
            Stage::PlanToTable | Stage::DriveToTable { .. } => format!("CARRY {short}"),
            Stage::ComputePlace { .. } => format!("PLACE {short}"),
            Stage::OpenGrip { .. } => format!("RELEASE {short}"),
            Stage::RetractArm => format!("RETRACT {short}"),
            Stage::PostReleaseSettle { .. } => format!("VERIFY {short}"),
            Stage::MoveArm { label, .. } | Stage::MoveArmPath { label, .. } => {
                format!("{label} {short}")
            }
            Stage::Done => "COMPLETE".into(),
        }
    }
}

/// Runs a full floating-base Nexus 3D multi-cube pick-and-place (`table-transfer`) simulation
/// natively in Rust with real wheel traction, 5-DoF URDF arm IK, dynamic cubes, and real
/// Nexus 3D contact scoring.
#[allow(clippy::too_many_arguments)]
pub fn run_pickup_simulation(
    req: &NativeSimRequest,
    scene: &SceneInspection,
    ctrl: &NativeController,
    controller_hash: &str,
    nexus_env: &NexusEnvironment,
    environment_source: &'static str,
    cam_dir: &Path,
) -> io::Result<NativeSimOutcome> {
    let stop_requested = || req.cancel.as_ref().is_some_and(|c| c.is_cancelled());
    let stopped =
        || io::Error::new(io::ErrorKind::Interrupted, "Stopped by operator before the run finished");

    let (backend, backend_name) = select_nexus_backend();
    let backend_name = *backend_name;

    let config: Value = serde_json::from_slice(&fs::read(req.out_dir.join("controller.json"))?)?;
    let blind = config["rgb_only"] == true
        || !(config["table_perception"].is_null() || config["table_perception"] == false);
    let perception_mode = if blind { "onboard_rgb" } else { "scene" };
    let cube_width = config["cube_size_m"].as_f64().unwrap_or(0.04);
    let colors = if blind {
        onboard::targets(&config, ctrl, cube_width)?
    } else {
        Vec::new()
    };
    let checkpoint = if blind {
        onboard::checkpoint(&config, ctrl, &req.controller_path)?
    } else {
        None
    };
    let floor_z = 0.0f32;
    let (mut target_objs, surface_obj) = resolve_pickup_targets(ctrl, &nexus_env.objects, floor_z);
    if blind {
        // The independent physics judge scores the ordered colors selected in the controller.
        target_objs = colors
            .iter()
            .filter_map(|color| {
                nexus_env.objects.iter().find(|o| {
                    o.movable
                        && o.color
                            .as_deref()
                            .and_then(TargetColor::parse)
                            .or_else(|| TargetColor::parse(&o.name))
                            == Some(*color)
                })
            })
            .collect();
    }
    let surface = surface_obj.map(SurfaceTarget::from_obj);

    // Physical feasibility audit against Adora Nano's real jaw opening and vertical arm reach.
    let mut feasibility_issues: Vec<String> = Vec::new();
    if blind && target_objs.len() != colors.len() {
        feasibility_issues
            .push("The bound scene does not contain every requested cube color".to_owned());
    }
    if target_objs.is_empty() {
        feasibility_issues.push("No target pickup cubes were found in the bound scene.".to_owned());
    }
    for obj in &target_objs {
        let min_xy = obj.dimensions_m[0].min(obj.dimensions_m[1]);
        if min_xy > NANO_MAX_JAW_OPENING_M {
            feasibility_issues.push(format!(
                "'{}' is {:.3} m wide, exceeding Adora Nano's {:.3} m gripper jaw opening (resize cube to 0.04–0.06 m).",
                obj.name, min_xy, NANO_MAX_JAW_OPENING_M
            ));
        }
    }
    if let Some(surf) = &surface {
        if surf.top_z > NANO_MAX_ARM_HEIGHT_M {
            feasibility_issues.push(format!(
                "Target surface '{}' is at {:.2} m height, exceeding Adora Nano's {:.2} m arm reach (use a 0.40–0.55 m table).",
                surf.name, surf.top_z, NANO_MAX_ARM_HEIGHT_M
            ));
        }
    } else {
        feasibility_issues.push(
            "No target placement table/surface was found in the bound scene.".to_owned(),
        );
    }

    // nexus3d 0.4.0 bakes Y-up gravity `[0, -9.81, 0]` into free rigid-body shaders while
    // multibody gravity is configurable. Rotating the entire physics world by Rx(-90 deg)
    // maps world +Z -> Nexus +Y (and world +Y -> Nexus -Z), preserving right-handedness so
    // BOTH dynamic cubes and floating-base Adora Nano share exact downward -9.81 m/s^2 gravity!
    let q_z2y = rp::Rotation::from_rotation_x(-std::f32::consts::FRAC_PI_2);
    let pose_z2y = |p: rp::Pose| -> rp::Pose {
        rp::Pose::from_parts(q_z2y * p.translation, q_z2y * p.rotation)
    };
    let pose_y2z = |p: nexus3d::rbd::math::Pose| -> nexus3d::rbd::math::Pose {
        let q = nexus3d::rbd::math::Rotation::from_rotation_x(std::f32::consts::FRAC_PI_2);
        nexus3d::rbd::math::Pose::from_parts(q * p.translation, q * p.rotation)
    };
    let env_groups = rp::InteractionGroups::new(
        rp::Group::GROUP_1,
        rp::Group::GROUP_1 | rp::Group::GROUP_2,
        rp::InteractionTestMode::And,
    );
    let robot_groups = rp::InteractionGroups::new(
        rp::Group::GROUP_2,
        rp::Group::GROUP_1,
        rp::InteractionTestMode::And,
    );

    // Load Adora Nano URDF with floating 6-DoF root, convex-hull wheels/fingers, and GPU-level
    // self-collision filtering via InteractionGroups.
    let opts = UrdfLoaderOptions {
        create_colliders_from_collision_shapes: true,
        create_colliders_from_visual_shapes: false,
        apply_imported_mass_props: true,
        make_roots_fixed: false,
        enable_joint_collisions: false,
        mesh_converter: Some(rp::MeshConverter::ConvexHull),
        scale: 1.0,
        shift: pose_z2y(rp::Pose::translation(0.0, 0.0, BASE_SPAWN_Z)),
        collider_blueprint: rp::ColliderBuilder::default()
            .density(0.0)
            .friction(1.1)
            .collision_groups(robot_groups),
        ..Default::default()
    };
    let (mut urdf_robot, parsed_urdf) =
        UrdfRobot::from_file(&req.urdf_path, opts, None).map_err(|e| {
            io::Error::other(format!(
                "rapier3d-urdf failed to load {}: {e}",
                req.urdf_path.display()
            ))
        })?;
    // rapier3d-urdf 0.34 converts URDF `rpy` using intrinsic `EulerRot::XYZ` instead of the
    // URDF standard extrinsic XYZ (= intrinsic ZYX: `Rz(yaw) * Ry(pitch) * Rx(roll)`), which
    // collapses wheel_2/wheel_3 onto wheel_1's axle and skews arm pitch/roll frames. Recompute
    // exact URDF joint frames and initial link poses cleanly before inserting into Nexus3D.
    fix_urdf_rpy_frames(
        &mut urdf_robot,
        &parsed_urdf,
        pose_z2y(rp::Pose::translation(0.0, 0.0, BASE_SPAWN_Z)),
    );
    let kin = NanoKinematics::from_parsed(&parsed_urdf)?;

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
            urdf_rs::JointType::Revolute | urdf_rs::JointType::Continuous
        ) {
            let ax = free_axis_of(&rj.joint);
            let is_wheel = uj.name.starts_with("wheel_");
            let is_grip = uj.name.contains("gripper");
            if is_grip {
                // Force-based balanced silicone pinch (`0.22 N·m` ≈ `2.56 N` normal force at 86 mm
                // lever arm), preventing diagonal pry-open during wrist curl while staying well
                // below Nano's 8.3 N·m base tipping threshold so all 3 wheels remain flat.
                rj.joint.set_motor_model(ax, rp::MotorModel::ForceBased);
                rj.joint.set_motor_velocity(ax, 0.0, 8.0);
                rj.joint.set_motor_max_force(ax, 0.22);
            } else if is_wheel {
                // Force-based smooth velocity tracking with torque strictly bounded below Nano's
                // 4.3 N·m tripod righting moment (`1.5 N·m` is 3.7x above wheel traction yet makes
                // wheelies / reaction-torque face-plants physically impossible).
                rj.joint.set_motor_model(ax, rp::MotorModel::ForceBased);
                rj.joint.set_motor_velocity(ax, 0.0, 28.0);
                rj.joint.set_motor_max_force(ax, 1.5);
            } else {
                rj.joint
                    .set_motor_model(ax, rp::MotorModel::AccelerationBased);
                rj.joint.set_motor_velocity(ax, 0.0, 800.0);
                rj.joint.set_motor_max_force(ax, 120.0);
            }
        }
    }

    // Real gravity in Nexus Y-up coordinates (matches baked free-body `[0, -9.81, 0]`).
    let gravity_z = if nexus_env.gravity_z < -0.5 {
        nexus_env.gravity_z.clamp(-20.0, -0.5)
    } else {
        -9.81f32
    };
    let gravity_vec = [0.0f32, gravity_z, 0.0f32];

    let mut state = NexusState::default();
    // Continuous high-friction ground plane with top surface at world z = 0.0 (Nexus y = 0.0).
    {
        let floor_pose = pose_z2y(rp::Pose::translation(0.0, 0.0, -0.05));
        let floor_body = rp::RigidBodyBuilder::fixed().pose(floor_pose).build();
        let floor_col = rp::ColliderBuilder::cuboid(14.0, 14.0, 0.05)
            .friction(0.95)
            .restitution(0.0)
            .collision_groups(env_groups)
            .build();
        state.insert_rigid_body(floor_body, floor_col);
    }

    let target_name_set: HashSet<String> =
        target_objs.iter().map(|o| o.name.clone()).collect();
    let mut dynamic_handles: Vec<(String, rp::RigidBodyHandle)> = Vec::new();
    let mut fixed_env_handles: Vec<(String, rp::RigidBodyHandle)> = Vec::new();

    for obj in &nexus_env.objects {
        if is_floor_support_object(obj, floor_z) {
            continue;
        }
        let px = obj.position_m[0] as f32;
        let py = obj.position_m[1] as f32;
        let pz = obj.position_m[2] as f32;
        let dx = (obj.dimensions_m[0] as f32).max(0.02);
        let dy = (obj.dimensions_m[1] as f32).max(0.02);
        let dz = (obj.dimensions_m[2] as f32).max(0.02);
        let yaw_rad = (obj.yaw_deg as f32).to_radians();
        let is_target_cube = target_name_set.contains(&obj.name);

        if is_target_cube {
            let z_init = pz.max(0.0) + dz * 0.5 + 0.002;
            let obj_pose = pose_z2y(rp::Pose::from_parts(
                rp::Vector::new(px, py, z_init),
                rp::Rotation::from_rotation_z(yaw_rad),
            ));
            let body = rp::RigidBodyBuilder::dynamic()
                .pose(obj_pose)
                .linear_damping(0.05)
                .angular_damping(0.10)
                .build();
            // Use lightweight hollow-block density (120 kg/m^3 -> ~7.7 g for a 4 cm cube),
            // matching lightweight tabletop manipulation blocks while keeping multibody-vs-free
            // solver reaction impulses well below Nano's 8.3 N*m base stability margin.
            let col = rp::ColliderBuilder::cuboid(dx * 0.5, dy * 0.5, dz * 0.5)
                .density(120.0)
                .friction(0.9)
                .restitution(0.0)
                .collision_groups(env_groups)
                .build();
            let h = state.insert_rigid_body(body, col);
            dynamic_handles.push((obj.name.clone(), h));
        } else {
            let obj_pose = pose_z2y(rp::Pose::from_parts(
                rp::Vector::new(px, py, pz + dz * 0.5),
                rp::Rotation::from_rotation_z(yaw_rad),
            ));
            let body = rp::RigidBodyBuilder::fixed().pose(obj_pose).build();
            let col = rp::ColliderBuilder::cuboid(dx * 0.5, dy * 0.5, dz * 0.5)
                .friction(obj.friction.clamp(0.2, 2.0))
                .restitution(0.0)
                .collision_groups(env_groups)
                .build();
            let h = state.insert_rigid_body(body, col);
            fixed_env_handles.push((obj.name.clone(), h));
        }
    }
    let env_body_count = state.rbd_world_mut(0).bodies.len();

    // Compute lateral guide-rail clearance from the target cube width so `left_finger_b`'s
    // beveled side rails funnel and center the cube on grasp and prevent lateral drift during turns.
    let max_cube_w = if blind {
        cube_width as f32
    } else {
        target_objs
            .iter()
            .map(|o| o.dimensions_m[0].max(o.dimensions_m[1]))
            .fold(0.04f64, f64::max) as f32
    };
    let cheek_in = (max_cube_w * 0.5 + 0.0045).clamp(0.0245, 0.044);

    // Tune per-link collider shapes & friction:
    // - Replace coarse faceted STL convex hulls on the 3 omni-wheels with exact analytic round
    //   wheels (`r = 0.0508 m`, matching `wheel_*_c1.stl` to 0.1 mm) at low-scrub `0.30 Min`
    //   friction so all 3 wheels roll smoothly without polygonal facet bumps or lateral drag.
    // - High rubber `4.5 Max` friction on gripper finger pads holds dynamic cubes securely,
    //   paired with low-friction (`0.25 Min`) beveled lateral guide rails on `left_finger_b`.
    for (ul, link) in urdf_robot.links.iter_mut().zip(parsed_urdf.links.iter()) {
        let is_wheel = link.name.contains("wheel");
        let is_finger = link.name.contains("finger");
        let fric = if is_wheel {
            0.30f32
        } else if is_finger {
            4.5f32
        } else {
            0.75f32
        };
        // CRITICAL `nexus_rbd3d 0.4.0` invariant: `state.finalize()` merges URDF `<inertial>`
        // (`additional_local_mprops`) into `local_mprops`, so `body_jacobians` (`J_v`) is evaluated
        // at `world_com = local_to_world * local_com`, whereas `gpu_mb_init_contact_constraints`
        // (`contact_constraints.rs:258`) uses `collider_world_pose.translation` as the lever-arm
        // origin. Anchoring each contacting collider at `local_com` (`link.inertial.origin.xyz`)
        // and expressing its hull vertices relative to `local_com` preserves exact world geometry
        // AND exact Newton's 3rd Law contact Jacobians (zero base drift / zero phantom wheel lift).
        let local_com = rp::Vector::new(
            link.inertial.origin.xyz[0] as f32,
            link.inertial.origin.xyz[1] as f32,
            link.inertial.origin.xyz[2] as f32,
        );
        let com_pose = rp::Pose::translation(local_com.x, local_com.y, local_com.z);
        if is_wheel && !ul.colliders.is_empty() {
            ul.colliders.truncate(1);
            ul.colliders[0]
                .collider
                .set_shape(rp::SharedShape::ball(0.0508));
            ul.colliders[0].collider.set_position(com_pose);
        } else if link.name == "left_wrist_housing" && !ul.colliders.is_empty() {
            // Consolidate `left_wrist_housing`'s 5+ overlapping CAD STL collision sub-meshes into
            // one clean flat palm stop (`z ∈ [-0.078, -0.005]`) anchored at `local_com`. This keeps
            // total multibody contact points strictly below `nexus_rbd_shaders3d 0.4.0`'s 21-point
            // solver cap (`3 wheels + 4 finger_a + 4 finger_b + 4 palm + 2 rail = 17 <= 21`) and
            // eliminates the 41 mm lever-arm drift on `left_wrist_housing`.
            let mut palm_pts = Vec::with_capacity(8);
            for x in [-0.026f32, 0.026] {
                for y in [-0.026f32, 0.026] {
                    for z in [-0.078f32, -0.005] {
                        palm_pts.push(rp::Vector::new(
                            x - local_com.x,
                            y - local_com.y,
                            z - local_com.z,
                        ));
                    }
                }
            }
            ul.colliders.truncate(1);
            ul.colliders[0]
                .collider
                .set_shape(rp::SharedShape::convex_hull(&palm_pts).expect("wrist palm hull"));
            ul.colliders[0].collider.set_position(com_pose);
        } else if link.name == "left_finger_a" && !ul.colliders.is_empty() {
            // Full-width (`44 mm`) gently converging rubber pad + rigid beveled lateral guide
            // rails (`±cheek_in`) forming a 3-sided U-channel on FIXED `left_finger_a`, anchored
            // at `local_com` for exact contact Jacobians. Placing the side rails on fixed
            // `left_finger_a` prevents sideways cube pop-out without transmitting any prying
            // torque to moving `left_j6_gripper`, while letting the cube drop cleanly along `+n`
            // during `OpenGrip` roll release.
            let template = ul.colliders[0].clone();
            let (nx, ny) = (0.971944f32, 0.235211f32);
            let (tx, ty) = (-0.235211f32, 0.971944f32);
            let fa_o = [-0.013043178f32, 0.00172368, -0.124988172];
            let fa_pt = |n: f32, t: f32, z: f32| -> rp::Vector {
                rp::Vector::new(
                    n * nx + t * tx - fa_o[0] - local_com.x,
                    n * ny + t * ty - fa_o[1] - local_com.y,
                    z - fa_o[2] - local_com.z,
                )
            };
            let mut tip_pts = Vec::with_capacity(8);
            for &(z, n_in) in &[(-0.126f32, -0.0080f32), (-0.084f32, -0.0120f32)] {
                for n in [-0.025f32, n_in] {
                    for t in [-0.022f32, 0.022] {
                        tip_pts.push(fa_pt(n, t, z));
                    }
                }
            }
            ul.colliders.clear();
            let mut tip_uc = template.clone();
            tip_uc
                .collider
                .set_shape(rp::SharedShape::convex_hull(&tip_pts).expect("fa tip hull"));
            tip_uc.collider.set_position(com_pose);
            ul.colliders.push(tip_uc);

            for side in [-1.0f32, 1.0] {
                let mut cheek_pts = Vec::with_capacity(12);
                for &(n, t_in) in &[
                    (-0.022f32, cheek_in),
                    (0.008, cheek_in),
                    (0.018, cheek_in + 0.0040),
                ] {
                    for t in [side * t_in, side * (cheek_in + 0.0055)] {
                        for z in [-0.124f32, -0.088] {
                            cheek_pts.push(fa_pt(n, t, z));
                        }
                    }
                }
                let mut cheek_uc = template.clone();
                cheek_uc
                    .collider
                    .set_shape(rp::SharedShape::convex_hull(&cheek_pts).expect("fa cheek hull"));
                cheek_uc.collider.set_position(com_pose);
                ul.colliders.push(cheek_uc);
            }
        } else if link.name == "left_finger_b" && !ul.colliders.is_empty() {
            // Matching full-width (`44 mm`) converging rubber pad on moving `left_finger_b`,
            // anchored at `local_com` for exact contact Jacobians and clean `-n` pinching.
            let template = ul.colliders[0].clone();
            let (nx, ny) = (0.971944f32, 0.235211f32);
            let (tx, ty) = (-0.235211f32, 0.971944f32);
            let fb_o = [0.009569769f32, 0.01372326, -0.036810275];
            let fb_axis = rp::Vector::new(-0.23521105, 0.9719443, 0.0).normalize();
            let inv_ref = rp::Rotation::from_axis_angle(fb_axis, -0.36);
            let fb_pt = |n: f32, t: f32, z: f32| -> rp::Vector {
                let rel = rp::Vector::new(
                    n * nx + t * tx - fb_o[0],
                    n * ny + t * ty - fb_o[1],
                    z - fb_o[2],
                );
                inv_ref * rel - local_com
            };
            let mut tip_pts = Vec::with_capacity(8);
            for &(z, n_in) in &[(-0.126f32, 0.0300f32), (-0.084f32, 0.0340f32)] {
                for n in [n_in, 0.047f32] {
                    for t in [-0.022f32, 0.022] {
                        tip_pts.push(fb_pt(n, t, z));
                    }
                }
            }
            ul.colliders.clear();
            let mut tip_uc = template;
            tip_uc
                .collider
                .set_shape(rp::SharedShape::convex_hull(&tip_pts).expect("fb tip hull"));
            tip_uc.collider.set_position(com_pose);
            ul.colliders.push(tip_uc);
        }
        for (c_idx, c) in ul.colliders.iter_mut().enumerate() {
            if (link.name == "left_finger_a" && c_idx > 0) || link.name == "left_wrist_housing" {
                // Smooth low-friction lateral guide rails & palm stop funnel smoothly on close/release.
                c.collider.set_friction(0.25);
                c.collider
                    .set_friction_combine_rule(rp::CoefficientCombineRule::Min);
            } else {
                c.collider.set_friction(fric);
                if is_finger {
                    c.collider
                        .set_friction_combine_rule(rp::CoefficientCombineRule::Max);
                } else if is_wheel {
                    c.collider
                        .set_friction_combine_rule(rp::CoefficientCombineRule::Min);
                }
            }
            c.collider.set_restitution(0.0);
        }
    }

    let world = state.rbd_world_mut(0);
    let handles = urdf_robot.insert_using_multibody_joints(
        &mut world.bodies,
        &mut world.colliders,
        &mut world.multibody_joints,
        UrdfMultibodyOptions::DISABLE_SELF_CONTACTS,
    );

    // Apply reflected rotor inertia (armature) & joint damping to the 17 articulated joints
    // while leaving the floating 6-DoF root undamped so wheels drive smoothly.
    if let Some(root_handle) = handles.links.first().map(|l| l.body) {
        if let Some(link_id) = world.multibody_joints.rigid_body_link(root_handle).copied() {
            if let Some(mb) = world.multibody_joints.get_multibody_mut(link_id.multibody) {
                let root_dofs = mb.link(0).map_or(0, |l| l.joint().ndofs());
                for d in root_dofs..mb.armature().len() {
                    mb.armature_mut()[d] = 0.01;
                }
                for d in root_dofs..mb.damping().len() {
                    mb.damping_mut()[d] = 0.15;
                }
            }
        }
    }

    let body_index_by_handle = crate::nexus_body_index_map(&world.colliders, &world.multibody_joints);
    let mut dynamic_body_by_name: HashMap<String, usize> = HashMap::new();
    for (name, h) in &dynamic_handles {
        if let Some(&idx) = body_index_by_handle.get(h) {
            dynamic_body_by_name.insert(name.clone(), idx);
        }
    }
    let mut fixed_env_body_names: HashMap<usize, String> = HashMap::new();
    for (name, h) in &fixed_env_handles {
        if let Some(&idx) = body_index_by_handle.get(h) {
            fixed_env_body_names.insert(idx, name.clone());
        }
    }
    let body_edges: Vec<(usize, usize, bool)> = handles
        .joints
        .iter()
        .zip(parsed_urdf.joints.iter())
        .filter_map(|(jh, uj)| {
            let p = *body_index_by_handle.get(&jh.link1)?;
            let c = *body_index_by_handle.get(&jh.link2)?;
            Some((p, c, uj.name == "left_j6_gripper"))
        })
        .collect();

    let surviving_links: Vec<&urdf_rs::Link> = if handles.links.len() == parsed_urdf.links.len() {
        parsed_urdf.links.iter().collect()
    } else {
        parsed_urdf
            .links
            .iter()
            .filter(|l| !is_urdf_link_empty(l))
            .collect()
    };
    let mut link_body_by_name: HashMap<String, usize> = HashMap::new();
    let link_bindings: Vec<LinkBodyBinding> = handles
        .links
        .iter()
        .zip(surviving_links.iter())
        .filter_map(|(lh, link)| {
            let body_idx = *body_index_by_handle.get(&lh.body)?;
            link_body_by_name.insert(link.name.clone(), body_idx);
            Some(LinkBodyBinding {
                body_idx,
                link_name: link.name.clone(),
                is_target_link: link.name == "left_finger_b",
            })
        })
        .collect();
    let base_body_idx = *link_body_by_name
        .get("base_link")
        .unwrap_or(&env_body_count);
    let finger_body_ids: HashSet<usize> = ["left_finger_a", "left_finger_b", "left_wrist_housing"]
        .iter()
        .filter_map(|n| link_body_by_name.get(*n).copied())
        .collect();
    let robot_body_ids: HashSet<usize> = link_bindings.iter().map(|b| b.body_idx).collect();

    let robot_render_model = renderer::load_robot_render_model(&req.urdf_path, &parsed_urdf);

    // Map every articulated URDF joint to its Nexus multibody `(link_id, dof_idx, axis)`.
    let mut joint_meta_by_body: HashMap<
        rp::RigidBodyHandle,
        (String, usize, usize, rp::Rotation, rp::Vector),
    > = HashMap::new();
    for (jh, uj) in handles.joints.iter().zip(parsed_urdf.joints.iter()) {
        if let (Some(&p_idx), Some(&c_idx)) = (
            body_index_by_handle.get(&jh.link1),
            body_index_by_handle.get(&jh.link2),
        ) {
            let origin_rot = rp::Rotation::from_rotation_z(uj.origin.rpy[2] as f32)
                * rp::Rotation::from_rotation_y(uj.origin.rpy[1] as f32)
                * rp::Rotation::from_rotation_x(uj.origin.rpy[0] as f32);
            let axis = rp::Vector::new(
                uj.axis.xyz[0] as f32,
                uj.axis.xyz[1] as f32,
                uj.axis.xyz[2] as f32,
            )
            .normalize_or_zero();
            joint_meta_by_body.insert(jh.link2, (uj.name.clone(), p_idx, c_idx, origin_rot, axis));
        }
    }
    struct JointMotorRef {
        name: String,
        kin_idx: usize,
        link_id: u32,
        dof_idx: usize,
        axis: rp::JointAxis,
        parent_body_idx: usize,
        child_body_idx: usize,
        origin_rot: rp::Rotation,
        urdf_axis: rp::Vector,
        is_wheel: bool,
        is_gripper: bool,
        vel_limit: f32,
    }
    let mut joint_refs: Vec<JointMotorRef> = Vec::new();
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
            if link_ndofs == 1 {
                if let Some((jname, p_idx, c_idx, origin_rot, urdf_axis)) =
                    joint_meta_by_body.get(&link.rigid_body_handle())
                {
                    if let Some(&kin_idx) = kin.name_to_idx.get(jname) {
                        let ax = free_axis_of(&link.joint().data);
                        let vel_limit = parsed_urdf
                            .joints
                            .iter()
                            .find(|j| &j.name == jname)
                            .map(|j| j.limit.velocity as f32)
                            .filter(|v| *v > 0.2)
                            .unwrap_or(5.0);
                        joint_refs.push(JointMotorRef {
                            name: jname.clone(),
                            kin_idx,
                            link_id: global_link_id,
                            dof_idx: global_dof_idx,
                            axis: ax,
                            parent_body_idx: *p_idx,
                            child_body_idx: *c_idx,
                            origin_rot: *origin_rot,
                            urdf_axis: *urdf_axis,
                            is_wheel: jname.starts_with("wheel_"),
                            is_gripper: jname.contains("gripper"),
                            vel_limit,
                        });
                    }
                }
            }
            global_link_id += 1;
            global_dof_idx += link_ndofs;
        }
    }
    let ndofs_total = global_dof_idx.max(1);

    // Configure stiff-yet-critically-damped TGS-soft contact parameters BEFORE finalize so
    // dynamic cubes don't sink into the floor under gripper pinch while polygonal wheels roll
    // smoothly without bouncing.
    let mut sim_params = nexus3d::rbd::dynamics::RbdSimParams::tgs_soft();
    sim_params.dt = DT;
    sim_params.num_solver_iterations = 8;
    sim_params.contact_natural_frequency = 180.0;
    sim_params.contact_damping_ratio = 5.0;
    sim_params.normalized_allowed_linear_error = 0.0005;
    state.set_rbd_sim_params(0, sim_params);

    // Build initial cube runtime list in requested order
    let mut cubes: Vec<CubeRuntime> = target_objs
        .iter()
        .filter_map(|obj| {
            let body_idx = *dynamic_body_by_name.get(&obj.name)?;
            let init_z = obj.position_m[2].max(0.0) + obj.dimensions_m[2] * 0.5;
            Some(CubeRuntime {
                name: obj.name.clone(),
                body_idx,
                dims: obj.dimensions_m,
                yaw_rad: obj.yaw_deg.to_radians(),
                initial_pos: [obj.position_m[0], obj.position_m[1], init_z],
                max_z: init_z,
                lift_steps: 0,
                picked_up: false,
                placed_stable_steps: 0,
                placed: false,
                final_pos: [obj.position_m[0], obj.position_m[1], init_z],
                table_contact_tail: VecDeque::with_capacity(20),
                nearest_table_edge_m: None,
            })
        })
        .collect();

    let nav_map = if blind {
        NavMap::from_scene(&[], floor_z, &[], 0.36)
    } else {
        let ignored: Vec<_> = cubes.iter().map(|c| c.name.as_str()).collect();
        let mut map = NavMap::from_scene(&nexus_env.objects, floor_z, &ignored, 0.36);
        if let Some(surf) = &surface {
            for obs in &mut map.obstacles {
                if obs.name.eq_ignore_ascii_case(&surf.name) {
                    obs.clearance = Some(0.32);
                }
            }
        }
        map
    };
    let wheel_body_ids: HashSet<usize> = link_bindings
        .iter()
        .filter(|b| b.link_name.starts_with("wheel_"))
        .map(|b| b.body_idx)
        .collect();
    let surface_body_idx: Option<usize> = surface.as_ref().and_then(|s| {
        fixed_env_body_names
            .iter()
            .find_map(|(&bidx, name)| name.eq_ignore_ascii_case(&s.name).then_some(bidx))
    });

    let scene_joint_names: Vec<String> = scene.joints.iter().map(|j| j.name.clone()).collect();
    let record_fps = req.record_fps.clamp(1, 30);
    // Keep total video frames reasonable for multi-second pickup episodes (~5-15 fps)
    let record_stride = ((1.0 / DT).round() as usize / record_fps.min(12) as usize).max(5);
    let pace_allowed = std::env::var_os("DOROBOT_UX_REPORT").is_none()
        && std::env::var_os("DOROBOT_NEXUS_NO_PACE").is_none();

    let target_count = if blind { colors.len() } else { cubes.len() };
    let max_steps = if !blind && !feasibility_issues.is_empty() {
        // Still run a short real floating-base approach if physically infeasible so the operator
        // gets real 3D footage + exact feasibility diagnostics.
        220usize
    } else {
        (target_count.max(1) * MAX_STEPS_PER_CUBE).min(24000)
    };

    let nav_q = kin.nav_posture();
    let mut q_target = nav_q.clone();
    let mut wheel_cmd = [0.0f64; 3];
    let mut wheel_applied = [0.0f64; 3];
    let mut active_cube_idx = 0usize;
    let mut stage = Stage::Settle { rem: 35 };
    let mut stage_error: Option<String> = None;

    let mut video_steps = Vec::new();
    let mut perception = onboard::Perception::default();
    let mut last_sense = None;
    let mut journal = if blind {
        let cameras: serde_json::Map<_, _> = OnboardCameraId::ALL
            .into_iter()
            .map(|c| (c.name().into(), c.spec_json(&kin, &q_target, W, H, FOV)))
            .collect();
        atomic_write_json(
            &req.out_dir.join("calibration.json"),
            &json!({"cameras":cameras,"joint_names":kin.names,"physics_dt_s":0.01,"cube_size_m":cube_width}),
        )?;
        Some(io::BufWriter::new(fs::File::create(
            req.out_dir.join("actions.jsonl"),
        )?))
    } else {
        None
    };

    let mut pipeline = NexusPipeline::default();
    let (
        trajectory,
        samples,
        env_contacts,
        video_frames,
        robot_trace,
        executed_steps,
        wheel_supported_ticks,
        cubes_final,
    ) = pollster::block_on(async {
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
            rbd.multibodies_mut()
                .set_num_solver_iterations(sim_params.num_solver_iterations);
            rbd.multibodies_mut().set_visible_dt(backend, DT);
            let mut sub_sp = sim_params;
            sub_sp.dt = DT / sim_params.num_solver_iterations.max(1) as f32;
            rbd.multibodies_mut().set_constraint_softness(backend, &sub_sp);
        }

        let mut traj = Vec::new();
        let mut samples = Vec::new();
        let mut q_dofs = vec![0.0f32; ndofs_total];
        let mut v_dofs = vec![0.0f32; ndofs_total];
        let mut video_frame_idx = 0usize;
        let mut preview_tick = 0u32;
        let mut sneak_rendered = 0usize;
        let mut last_live_frame_at: Option<Instant> = None;
        let mut env_contacts: BTreeMap<String, usize> = BTreeMap::new();
        let mut invalid_steps = 0usize;
        let mut first_invalid_step: Option<usize> = None;
        let mut robot_trace: Vec<Value> = Vec::new();
        let mut executed_steps = 0usize;
        let mut wheel_supported_ticks = 0usize;
        let mut last_cube_pos: HashMap<usize, [f64; 3]> = HashMap::new();

        for step in 1..=max_steps {
            if stop_requested() {
                return Err(stopped());
            }
            executed_steps = step;

            // 1. Read live poses & contact pairs at control/sample cadence
            let is_ctrl_step = (step - 1) % CONTROL_STRIDE == 0 || step == 1;
            let is_sample_step = (step - 1) % 20 == 0 || step == max_steps;
            let need_record_frame =
                req.record_video && ((step - 1) % record_stride == 0 || step == max_steps);

            let (need_live_preview, live_window, pace_interval_ms) =
                if let Some(lv) = &req.live_view {
                    let win = lv.window();
                    match lv.mode() {
                        LiveViewMode::Off => (false, win, 0u64),
                        LiveViewMode::Sneak => {
                            let asked = lv.take_sneak_request();
                            let capture = asked || (step == max_steps && sneak_rendered == 0);
                            (capture, win, 0u64)
                        }
                        LiveViewMode::Live => match lv.cadence_basis() {
                            LiveCadenceBasis::SimSteps => {
                                let stride = lv.sim_step_stride().max(1);
                                let hit = (step - 1) % stride == 0 || step == max_steps;
                                (hit, win, 0u64)
                            }
                            LiveCadenceBasis::Fps => {
                                let fps = lv.target_fps().clamp(1, 30);
                                let stride = ((1.0 / DT).round() as usize / fps as usize).max(1);
                                let hit = (step - 1) % stride == 0 || step == max_steps;
                                let ms = (1000 / fps as u64).max(16);
                                (hit, win, if pace_allowed && hit { ms } else { 0 })
                            }
                        },
                    }
                } else {
                    (need_record_frame, SimViewWindow::Operator, 0u64)
                };

            let need_poses =
                is_ctrl_step || is_sample_step || need_record_frame || need_live_preview;
            let mut body_poses: Vec<nexus3d::rbd::math::Pose> = if need_poses {
                if let Some(rbd) = state.rbd.as_ref() {
                    backend
                        .slow_read_vec(rbd.body_poses().buffer())
                        .await
                        .unwrap_or_default()
                        .into_iter()
                        .map(pose_y2z)
                        .collect()
                } else {
                    Vec::new()
                }
            } else {
                Vec::new()
            };

            // Read real narrow-phase physics contacts from Nexus 3D on control ticks
            let contacts = if is_ctrl_step {
                state
                    .rbd
                    .as_ref()
                    .map(|rbd| rbd.debug_contact_pairs(backend))
                    .unwrap_or_default()
            } else {
                Vec::new()
            };

            // Sync exact revolute joint angles directly from Nexus3D body_poses when available
            // so encoders never drift from GPU joint limits or contact impulses.
            if !body_poses.is_empty() {
                for jr in &joint_refs {
                    if jr.is_wheel || jr.urdf_axis == rp::Vector::ZERO {
                        continue;
                    }
                    if let (Some(pp), Some(cp)) = (
                        body_poses.get(jr.parent_body_idx),
                        body_poses.get(jr.child_body_idx),
                    ) {
                        let q_zero = pp.rotation * jr.origin_rot;
                        let q_rel = q_zero.inverse() * cp.rotation;
                        let sin_half = q_rel.x * jr.urdf_axis.x
                            + q_rel.y * jr.urdf_axis.y
                            + q_rel.z * jr.urdf_axis.z;
                        let cos_half = q_rel.w;
                        let mut ang = 2.0 * sin_half.atan2(cos_half);
                        if ang > std::f32::consts::PI {
                            ang -= std::f32::consts::TAU;
                        } else if ang < -std::f32::consts::PI {
                            ang += std::f32::consts::TAU;
                        }
                        if ang.is_finite() {
                            q_dofs[jr.dof_idx] = ang;
                        }
                    }
                }
            }

            // Extract current 17-DoF measured joint angles in NanoKinematics order
            let mut q_meas = vec![0.0f64; kin.names.len()];
            for jr in &joint_refs {
                q_meas[jr.kin_idx] = q_dofs.get(jr.dof_idx).copied().unwrap_or(0.0) as f64;
            }

            // Build live base transform & dynamic cube poses
            let base_tf = body_poses
                .get(base_body_idx)
                .filter(|p| p.translation.x.is_finite())
                .map(|p| {
                    Transform3::from_pos_quat_xyzw(
                        [p.translation.x as f64, p.translation.y as f64, p.translation.z as f64],
                        [
                            p.rotation.x as f64,
                            p.rotation.y as f64,
                            p.rotation.z as f64,
                            p.rotation.w as f64,
                        ],
                    )
                })
                .unwrap_or_else(|| Transform3::from_xyz_rpy([0.0, 0.0, BASE_SPAWN_Z as f64], [0.0; 3]));
            let base_xy = [base_tf.pos[0], base_tf.pos[1]];
            let base_yaw = base_tf.yaw();

            let mut frame_contacted: HashSet<String> = HashSet::new();
            if is_ctrl_step && !body_poses.is_empty() {
                // Judge: real wheel-floor support observation
                let wheel_floor_contacts = contacts
                    .iter()
                    .filter(|&&(_, _, ba, bb, _)| {
                        let (a, b) = (ba as usize, bb as usize);
                        (a == 0 && wheel_body_ids.contains(&b))
                            || (b == 0 && wheel_body_ids.contains(&a))
                    })
                    .count();
                if wheel_floor_contacts >= 2 || (wheel_floor_contacts >= 1 && base_tf.pos[2] < 0.06) {
                    wheel_supported_ticks = wheel_supported_ticks.saturating_add(CONTROL_STRIDE);
                }

                // Judge: inspect real Nexus3D contacts between robot and ANY fixed environment obstacle
                for &(_ca, _cb, ba, bb, _len) in &contacts {
                    let a = ba as usize;
                    let b = bb as usize;
                    let a_robot = robot_body_ids.contains(&a);
                    let b_robot = robot_body_ids.contains(&b);
                    if a_robot != b_robot {
                        let other = if a_robot { b } else { a };
                        if let Some(fname) = fixed_env_body_names.get(&other) {
                            frame_contacted.insert(fname.clone());
                            *env_contacts.entry(fname.clone()).or_insert(0) += 1;
                        }
                    }
                }

                // Update per-cube physical judge metrics
                for cube in &mut cubes {
                    let Some(cp) = body_poses.get(cube.body_idx).filter(|p| p.translation.z.is_finite()) else {
                        continue;
                    };
                    let cur = [
                        cp.translation.x as f64,
                        cp.translation.y as f64,
                        cp.translation.z as f64,
                    ];
                    let cube_tf = Transform3::from_pos_quat_xyzw(
                        cur,
                        [
                            cp.rotation.x as f64,
                            cp.rotation.y as f64,
                            cp.rotation.z as f64,
                            cp.rotation.w as f64,
                        ],
                    );
                    cube.yaw_rad = cube_tf.yaw();
                    cube.final_pos = cur;
                    cube.max_z = cube.max_z.max(cur[2]);

                    // `nexus_rbd3d::debug_contact_pairs` reads the full GPU contact buffer beyond
                    // `contacts_len`, so stale entries from earlier ticks can linger after bodies
                    // separate. Reject pairs whose live rigid-body poses are clearly separated.
                    let pair_is_live = |other_body: usize| -> bool {
                        let Some(op) = body_poses.get(other_body) else {
                            return false;
                        };
                        let dx = (op.translation.x as f64) - cur[0];
                        let dy = (op.translation.y as f64) - cur[1];
                        let dz = (op.translation.z as f64) - cur[2];
                        let max_r = if other_body == base_body_idx { 0.28 } else { 0.18 };
                        dx * dx + dy * dy + dz * dz <= max_r * max_r
                    };
                    let finger_touching = contacts.iter().any(|&(_, _, ba, bb, _)| {
                        let (a, b) = (ba as usize, bb as usize);
                        (a == cube.body_idx && finger_body_ids.contains(&b) && pair_is_live(b))
                            || (b == cube.body_idx && finger_body_ids.contains(&a) && pair_is_live(a))
                    });
                    let robot_touching = contacts.iter().any(|&(_, _, ba, bb, _)| {
                        let (a, b) = (ba as usize, bb as usize);
                        (a == cube.body_idx && robot_body_ids.contains(&b) && pair_is_live(b))
                            || (b == cube.body_idx && robot_body_ids.contains(&a) && pair_is_live(a))
                    });
                    let table_touching = surface_body_idx.is_some_and(|sidx| {
                        contacts.iter().any(|&(_, _, ba, bb, _)| {
                            let (a, b) = (ba as usize, bb as usize);
                            (a == cube.body_idx && b == sidx) || (b == cube.body_idx && a == sidx)
                        })
                    });

                    if cur[2] - cube.initial_pos[2] > 0.055 && finger_touching {
                        cube.lift_steps += 1;
                        if cube.lift_steps >= 4 {
                            cube.picked_up = true;
                        }
                    }

                    let prev = last_cube_pos.insert(cube.body_idx, cur).unwrap_or(cur);
                    let move_delta = ((cur[0] - prev[0]).powi(2)
                        + (cur[1] - prev[1]).powi(2)
                        + (cur[2] - prev[2]).powi(2))
                    .sqrt();

                    if let Some(surf) = &surface {
                        let [lx, ly] = surf.local_from_world(cur[0], cur[1]);
                        let edge_inset = (surf.half[0] - lx.abs()).min(surf.half[1] - ly.abs());
                        let expected_z = surf.top_z + cube.dims[2] * 0.5;
                        let on_surface = surf.contains_xy(cur[0], cur[1], 0.02)
                            && (cur[2] - expected_z).abs() <= 0.045
                            && move_delta < 0.008
                            && !robot_touching;
                        if on_surface {
                            cube.nearest_table_edge_m = Some(edge_inset);
                        }
                        if cube.table_contact_tail.len() >= 20 {
                            cube.table_contact_tail.pop_front();
                        }
                        cube.table_contact_tail.push_back(on_surface && table_touching);
                        if cube.picked_up && on_surface && table_touching {
                            cube.placed_stable_steps += 1;
                            if cube.placed_stable_steps >= 6 {
                                cube.placed = true;
                            }
                        } else if !on_surface {
                            cube.placed_stable_steps = 0;
                        }
                    }
                }
            }

            if is_ctrl_step && std::env::var_os("DOROBOT_PICKUP_DEBUG").is_some() {
                let (grip_local, wrist_local_tf) = kin
                    .left_grip_point(&q_meas)
                    .unwrap_or(([0.0; 3], Transform3::identity()));
                let _grip_w = base_tf.transform_point(grip_local);
                let wrist_world_tf = base_tf.mul(&wrist_local_tf);
                let cube_wrist_ntz = cubes.first().map(|c| {
                    let cw = wrist_world_tf.inverse_transform_point(c.final_pos);
                    let n = cw[0] * 0.971944 + cw[1] * 0.235211;
                    let t = -cw[0] * 0.235211 + cw[1] * 0.971944;
                    [
                        (n * 1000.0).round() as i32,
                        (t * 1000.0).round() as i32,
                        (cw[2] * 1000.0).round() as i32,
                    ]
                });
                let name_of = |bidx: usize| -> String {
                    if bidx == 0 {
                        return "floor".into();
                    }
                    if let Some(n) = fixed_env_body_names.get(&bidx) {
                        return n.clone();
                    }
                    if let Some(c) = cubes.iter().find(|c| c.body_idx == bidx) {
                        return c.name.clone();
                    }
                    if let Some(lb) = link_bindings.iter().find(|b| b.body_idx == bidx) {
                        return lb.link_name.clone();
                    }
                    format!("b{bidx}")
                };
                let c_summary: Vec<String> = contacts
                    .iter()
                    .map(|&(_, _, ba, bb, npts)| format!("{}-{}({})", name_of(ba as usize), name_of(bb as usize), npts))
                    .collect();
                let qg = kin
                    .name_to_idx
                    .get("left_j6_gripper")
                    .map(|&i| q_meas[i])
                    .unwrap_or(0.0);
                eprintln!(
                    "[pickup s={step:04}] stage={:<14} base=[{:+.3},{:+.3},{:+.3}] yaw={:+.2} qg={:+.2} ntz_mm={:?} cube0={:?} contacts={:?}",
                    stage.hud_label(cubes.get(active_cube_idx).map_or("NONE", |c| c.name.as_str())),
                    base_tf.pos[0],
                    base_tf.pos[1],
                    base_tf.pos[2],
                    base_yaw,
                    qg,
                    cube_wrist_ntz,
                    cubes.first().map(|c| [
                        (c.final_pos[0] * 1000.0).round() / 1000.0,
                        (c.final_pos[1] * 1000.0).round() / 1000.0,
                        (c.final_pos[2] * 1000.0).round() / 1000.0,
                    ]),
                    c_summary
                );
            }

            // 2. Step the closed-loop multi-cube pickup state machine.
            // Time/interpolation stages advance every physics step; pose-dependent stages run on fresh poses.
            let has_poses = !body_poses.is_empty();
            let mut cube_visible = false;
            let mut rgb_dock = None;
            if blind
                && has_poses
                && matches!(
                    stage,
                    Stage::PlanToCube | Stage::ComputePreGrasp | Stage::PlanToTable
                )
                && last_sense
                    .is_none_or(|last| step - last >= 15 || matches!(stage, Stage::ComputePreGrasp))
            {
                last_sense = Some(step);
                let dynamic = dynamic_body_by_name
                    .iter()
                    .filter_map(|(name, idx)| body_poses.get(*idx).map(|p| (name.clone(), *p)))
                    .collect();
                let frames = OnboardCameraId::ALL.map(|cam| -> io::Result<Vec<u8>> {
                    let tf = base_tf.mul(&cam.base_from_camera_gl(&kin, &q_meas)?);
                    Ok(renderer::render_onboard_camera_rgb(
                        W,
                        H,
                        tf.pos.map(|v| v as f32),
                        tf.rotate_vec([0., 0., -1.]).map(|v| v as f32),
                        tf.rotate_vec([0., 1., 0.]).map(|v| v as f32),
                        FOV as f32,
                        Some(cam.parent_link()),
                        &body_poses,
                        &body_edges,
                        &link_bindings,
                        &robot_render_model,
                        nexus_env,
                        &dynamic,
                    ))
                });
                let [head, left, right] = frames;
                let frames = [head?, left?, right?];
                let color = colors[active_cube_idx];
                let head_tf =
                    base_tf.mul(&OnboardCameraId::Head.base_from_camera_gl(&kin, &q_meas)?);
                let row = if matches!(stage, Stage::PlanToTable) {
                    let (held, features) = vision::check_wrist_carry(
                        &frames[1],
                        color,
                        q_meas[kin.name_to_idx["left_j6_gripper"]],
                        q_meas[kin.name_to_idx["left_j5_roll"]],
                        checkpoint.as_ref(),
                    );
                    if !held && !perception.confirmed_carry {
                        stage_error = Some("Lifted cube absent from left wrist aperture".into());
                    }
                    perception.confirmed_carry |= held;
                    let edge = vision::detect_table_edge(&frames[0], W, H, FOV, &head_tf);
                    rgb_dock = perception.dock(edge, active_cube_idx, target_count);
                    json!({"op":"survey table","held":perception.confirmed_carry,"wrist_features":features,"edge":edge})
                } else {
                    let observation = vision::detect_cubes_onboard(
                        &frames,
                        &kin,
                        &q_meas,
                        color,
                        cube_width,
                        base_tf.pos[2],
                    );
                    cube_visible = observation.is_some();
                    if let Some(obs) = &observation {
                        perception.locate(&frames[0], &head_tf, &base_tf, obs, color, cube_width);
                    }
                    json!({"op":"sense","observation":observation,"cube_center_m":cube_visible.then_some(perception.cube),"cube_yaw_rad":cube_visible.then_some(perception.yaw)})
                };
                let stamp = step as u64 * 10_000_000;
                let hashes = onboard::save_frames(&req.out_dir, step, &frames)?;
                if let Some(f) = journal.as_mut() {
                    writeln!(
                        f,
                        "{}",
                        json!({"op":"grasp observation","tick":step,"stamp_ns":stamp,"stage":stage.hud_label(color.name()),"observation":row,
                        "frame_sha256":hashes,"odom":base_tf.pos,"base_yaw_rad":base_yaw,"encoders":q_meas})
                    )?;
                }
            }
            let (object_pos, object_dims, object_yaw) = if blind {
                (perception.cube, [cube_width; 3], perception.yaw)
            } else {
                cubes
                    .get(active_cube_idx)
                    .map_or(([0.; 3], [0.; 3], 0.), |c| (c.final_pos, c.dims, c.yaw_rad))
            };
            match &mut stage {
                Stage::Settle { rem } => {
                    wheel_cmd = [0.0; 3];
                    q_target = nav_q.clone();
                    if *rem == 0 {
                        if active_cube_idx < target_count {
                            stage = Stage::PlanToCube;
                        } else {
                            stage = Stage::Done;
                        }
                    } else {
                        *rem -= 1;
                    }
                }
                Stage::CloseGrip { rem } => {
                    wheel_cmd = [0.0; 3];
                    if let Some(&gi) = kin.name_to_idx.get("left_j6_gripper") {
                        q_target[gi] = GRIP_CLOSED_RAD;
                    }
                    if *rem == 0 {
                        stage = Stage::ComputeLift;
                    } else {
                        *rem -= 1;
                    }
                }
                Stage::OpenGrip { rem } => {
                    wheel_cmd = [0.0; 3];
                    if let Some(&gi) = kin.name_to_idx.get("left_j6_gripper") {
                        q_target[gi] = GRIP_OPEN_RAD;
                    }
                    // After opening `left_finger_b` (first 25 steps), smoothly roll `left_j5_roll`
                    // from `+1.35` -> `-1.00` (135 deg, tilting the U-channel 45 deg downward past
                    // vertical — 4x above the 0.25 rail friction angle — while keeping open
                    // `left_finger_b` >= +21.5 mm clear of the tabletop), then pause 35 steps so
                    // the cube lands cleanly on the tabletop before `RETRACT` begins.
                    if *rem <= 100 {
                        if let Some(&j5) = kin.name_to_idx.get("left_j5_roll") {
                            let alpha = ((100 - *rem) as f64 / 65.0).clamp(0.0, 1.0);
                            q_target[j5] = 1.35 + (-1.00 - 1.35) * alpha;
                        }
                    }
                    if *rem == 0 {
                        stage = Stage::RetractArm;
                    } else {
                        *rem -= 1;
                    }
                }
                Stage::PostReleaseSettle { rem } => {
                    wheel_cmd = [0.0; 3];
                    if *rem == 0 {
                        active_cube_idx += 1;
                        perception = onboard::Perception::default();
                        if active_cube_idx < target_count {
                            stage = Stage::PlanToCube;
                        } else {
                            stage = Stage::Done;
                        }
                    } else {
                        *rem -= 1;
                    }
                }
                Stage::MoveArm {
                    start_q,
                    goal_q,
                    step_i,
                    total_steps,
                    next,
                    ..
                } => {
                    wheel_cmd = [0.0; 3];
                    *step_i += 1;
                    let alpha = (*step_i as f64 / (*total_steps).max(1) as f64).clamp(0.0, 1.0);
                    let smooth = 3.0 * alpha * alpha - 2.0 * alpha * alpha * alpha;
                    for k in 0..q_target.len() {
                        q_target[k] = start_q[k] + (goal_q[k] - start_q[k]) * smooth;
                    }
                    let settled = *step_i >= *total_steps
                        && (q_target
                            .iter()
                            .zip(q_meas.iter())
                            .enumerate()
                            .filter(|(idx, _)| {
                                kin.names
                                    .get(*idx)
                                    .is_some_and(|n| n.starts_with("left_j") && !n.contains("gripper"))
                            })
                            .all(|(_, (t, m))| (t - m).abs() < 0.045)
                            || *step_i >= *total_steps + 60);
                    if settled {
                        let next_stage = (**next).clone();
                        stage = next_stage;
                    }
                }
                Stage::MoveArmPath {
                    label,
                    waypoints,
                    wp_idx,
                    start_q,
                    step_i,
                    steps_per_wp,
                    next,
                } => {
                    wheel_cmd = [0.0; 3];
                    if *wp_idx >= waypoints.len() {
                        let next_stage = (**next).clone();
                        stage = next_stage;
                    } else {
                        let goal_q = &waypoints[*wp_idx];
                        // Pace each segment so no left-arm joint exceeds 2.0 rad/s (well below the
                        // 3.2 rad/s motor clamp), ensuring multi-joint flips like `lift_1 -> low_cradle`
                        // and `carry -> raise` stay 100% synchronized with zero wrist lag.
                        let max_dq = start_q
                            .iter()
                            .zip(goal_q.iter())
                            .enumerate()
                            .filter(|(idx, _)| {
                                kin.names
                                    .get(*idx)
                                    .is_some_and(|n| n.starts_with("left_j") && !n.contains("gripper"))
                            })
                            .map(|(_, (a, b))| (b - a).abs())
                            .fold(0.0f64, f64::max);
                        let max_rate = match *label {
                            "LIFT" => 0.52,
                            "PLACE" => 0.55,
                            _ => 1.05,
                        };
                        let seg_steps = ((max_dq / (max_rate * DT as f64)).ceil() as usize)
                            .max(*steps_per_wp);
                        *step_i += 1;
                        let alpha = (*step_i as f64 / seg_steps.max(1) as f64).clamp(0.0, 1.0);
                        let smooth = 3.0 * alpha * alpha - 2.0 * alpha * alpha * alpha;
                        for k in 0..q_target.len() {
                            q_target[k] = start_q[k] + (goal_q[k] - start_q[k]) * smooth;
                        }
                        let is_last = *wp_idx + 1 >= waypoints.len();
                        let arm_err_ok = q_target
                            .iter()
                            .zip(q_meas.iter())
                            .enumerate()
                            .filter(|(idx, _)| {
                                kin.names
                                    .get(*idx)
                                    .is_some_and(|n| n.starts_with("left_j") && !n.contains("gripper"))
                            })
                            .all(|(_, (t, m))| (t - m).abs() < if is_last { 0.04 } else { 0.09 });
                        if *step_i >= seg_steps && (arm_err_ok || *step_i >= seg_steps + 35) {
                            *start_q = goal_q.clone();
                            *wp_idx += 1;
                            *step_i = 0;
                            if *wp_idx >= waypoints.len() {
                                let next_stage = (**next).clone();
                                stage = next_stage;
                            }
                        }
                    }
                }
                Stage::Done => {
                    wheel_cmd = [0.0; 3];
                }
                _ if has_poses => match &mut stage {
                    Stage::PlanToCube => {
                        wheel_cmd = [0.0; 3];
                        if blind && !cube_visible {
                            wheel_cmd = wheel_rates(0.0, 0.0, 0.30);
                        } else if active_cube_idx >= target_count {
                            stage = Stage::Done;
                        } else {
                            let cxy = [object_pos[0], object_pos[1]];
                            let standoff = nav_map
                                .find_standoff(base_xy, cxy, 0.305)
                                .unwrap_or([cxy[0] - 0.305, cxy[1]]);
                            let route = nav_map
                                .plan(base_xy, standoff)
                                .unwrap_or_else(|_| vec![standoff]);
                            let bearing = (cxy[1] - standoff[1]).atan2(cxy[0] - standoff[0]);
                            let standoff_yaw = wrap_angle(bearing - 0.71);
                            stage = Stage::DriveToCube {
                                route,
                                wp: 0,
                                standoff_yaw,
                                aligning: false,
                                ticks: 0,
                            };
                        }
                    }
                    Stage::DriveToCube {
                        route,
                        wp,
                        standoff_yaw,
                        aligning,
                        ticks,
                    } => {
                        if is_ctrl_step {
                            *ticks += 1;
                            if !*aligning {
                                let goal = route[*wp];
                                let is_last = *wp + 1 >= route.len();
                                let d = dist2(base_xy, goal);
                                if d < if is_last { 0.030 } else { 0.10 }
                                    || (is_last && *ticks > 360)
                                {
                                    if !is_last {
                                        *wp += 1;
                                    } else {
                                        *aligning = true;
                                        *ticks = 0;

                                        let bearing = (object_pos[1] - base_xy[1])
                                            .atan2(object_pos[0] - base_xy[0]);
                                        *standoff_yaw = wrap_angle(bearing - 0.71);
                                    }
                                    wheel_cmd = [0.0; 3];
                                } else {
                                    let (spd, turn) = drive_toward(goal, [base_xy[0], base_xy[1], base_yaw], is_last);
                                    wheel_cmd = wheel_rates(spd, 0.0, turn);
                                }
                            } else {
                                let (spd, turn) = turn_toward(*standoff_yaw, base_yaw);
                                wheel_cmd = wheel_rates(spd, 0.0, turn);
                                if turn.abs() < 1e-4 || *ticks > 280 {
                                    wheel_cmd = [0.0; 3];
                                    if !blind && !feasibility_issues.is_empty() {
                                        stage = Stage::Done;
                                    } else {
                                        stage = Stage::ComputePreGrasp;
                                    }
                                }
                            }
                        }
                    }
                    Stage::ComputePreGrasp => {
                        wheel_cmd = [0.0; 3];

                        let grip_off =
                            left_grip_offset_for_cube(object_dims[0].min(object_dims[1]));
                        let pre_local = base_tf.inverse_transform_point([
                            object_pos[0],
                            object_pos[1],
                            object_pos[2] + object_dims[2] * 0.5 + 0.090,
                        ]);
                        let grasp_local = base_tf.inverse_transform_point([
                            object_pos[0],
                            object_pos[1],
                            object_pos[2] + 0.002,
                        ]);
                        // Solve the bottom grasp pose FIRST, then rotate `left_j5_roll` so the jaw
                        // pads are dead-parallel (0 deg) to the cube's flat side faces, re-center
                        // on the cube, and finally solve PREGRASP from that exact same elbow branch.
                        let solved = kin
                            .solve_left_arm_ik_with_offset(grasp_local, grip_off, true, &q_target)
                            .and_then(|raw_grasp_q| {
                                let rolled_q = kin.align_left_jaw_to_cube_yaw(
                                    &raw_grasp_q,
                                    &base_tf,
                                    object_yaw,
                                );
                                let aligned_grasp_q = kin
                                    .solve_left_arm_ik_from_seed_with_offset(
                                        grasp_local,
                                        grip_off,
                                        true,
                                        &rolled_q,
                                    )
                                    .unwrap_or(raw_grasp_q);
                                kin.solve_left_arm_ik_from_seed_with_offset(
                                    pre_local,
                                    grip_off,
                                    true,
                                    &aligned_grasp_q,
                                )
                            })
                            .or_else(|_| {
                                kin.solve_left_arm_ik_with_offset(pre_local, grip_off, true, &q_target)
                            });
                        match solved {
                            Ok(mut goal_q) => {
                                if let Some(&gi) = kin.name_to_idx.get("left_j6_gripper") {
                                    goal_q[gi] = GRIP_OPEN_RAD;
                                }
                                stage = Stage::MoveArm {
                                    label: "PREGRASP",
                                    start_q: q_target.clone(),
                                    goal_q,
                                    step_i: 0,
                                    total_steps: 55,
                                    next: Box::new(Stage::ComputeDescend),
                                };
                            }
                            Err(e) => {
                                stage_error.get_or_insert_with(|| e.to_string());
                                stage = Stage::Done;
                            }
                        }
                    }
                    Stage::ComputeDescend => {
                        wheel_cmd = [0.0; 3];

                        let grip_off =
                            left_grip_offset_for_cube(object_dims[0].min(object_dims[1]));
                        let z_start = object_pos[2] + object_dims[2] * 0.5 + 0.085;
                        let z_end = object_pos[2] + 0.001;
                        let mut prev_q = q_target.clone();
                        let mut wps = Vec::new();
                        let mut failed: Option<String> = None;
                        for i in 1..=5 {
                            let frac = i as f64 / 5.0;
                            let wz = z_start + (z_end - z_start) * frac;
                            let local =
                                base_tf.inverse_transform_point([object_pos[0], object_pos[1], wz]);
                            match kin.solve_left_arm_ik_from_seed_with_offset(
                                local, grip_off, true, &prev_q,
                            ) {
                                Ok(mut gq) => {
                                    if let Some(&gi) = kin.name_to_idx.get("left_j6_gripper") {
                                        gq[gi] = GRIP_OPEN_RAD;
                                    }
                                    prev_q = gq.clone();
                                    wps.push(gq);
                                }
                                Err(e) => {
                                    failed = Some(e.to_string());
                                    break;
                                }
                            }
                        }
                        if let Some(err) = failed {
                            stage_error.get_or_insert(err);
                            stage = Stage::Done;
                        } else {
                            stage = Stage::MoveArmPath {
                                label: "DESCEND",
                                waypoints: wps,
                                wp_idx: 0,
                                start_q: q_target.clone(),
                                step_i: 0,
                                steps_per_wp: 14,
                                next: Box::new(Stage::CloseGrip { rem: 115 }),
                            };
                        }
                    }
                    Stage::ComputeLift => {
                        wheel_cmd = [0.0; 3];

                        let grip_off =
                            left_grip_offset_for_cube(object_dims[0].min(object_dims[1]));
                        let mut prev_q = q_target.clone();
                        let mut wps = Vec::new();
                        // 1. Short vertical lift (`+4.2 cm`) inside the parallel rubber jaws so
                        // fingertips clear the floor cleanly while halving uncradled vertical hang
                        // slip before curling immediately into the +48 deg palm spoon.
                        {
                            let local = base_tf.inverse_transform_point([
                                object_pos[0],
                                object_pos[1],
                                object_pos[2] + 0.042,
                            ]);
                            if let Ok(mut gq) = kin.solve_left_arm_ik_from_seed_with_offset(
                                local, grip_off, true, &prev_q,
                            ) {
                                if let Some(&gi) = kin.name_to_idx.get("left_j6_gripper") {
                                    gq[gi] = GRIP_CLOSED_RAD;
                                }
                                prev_q = gq.clone();
                                wps.push(gq);
                            }
                        }
                        // 2. Curl the wrist FIRST (`j4` + `j5` only, pure circular pivot around
                        // `left_wrist_pitch` so `v_grip · z_wrist ≡ 0`) to a +48 deg upward spoon
                        // (`j4 ≈ -1.11`, 16.8 cm clear of `left_forearm`), then transition onto
                        // the upper elbow branch (`j2=+0.05, j3=-0.95, j4=-0.67`) into a +90 deg
                        // upright vertical cup (`R22 = -1.00`, `R02 = 0.00`, >32 cm clear of both
                        // forearm and upper arm). Vertical fingers make horizontal chassis turns
                        // (both CW and CCW) strictly orthogonal to the finger axis while 100% of
                        // gravity pins the cube flat onto `left_wrist_housing`, and pre-aligns
                        // `j3 < 0` with `raise`/`hover`/`place` so `PLACE` needs no elbow flip.
                        let solved: Result<Vec<f64>, io::Error> = if let (
                            Some(&j2),
                            Some(&j3),
                            Some(&j4),
                            Some(&j5),
                        ) = (
                            kin.name_to_idx.get("left_j2_pitch"),
                            kin.name_to_idx.get("left_j3_pitch"),
                            kin.name_to_idx.get("left_j4_pitch"),
                            kin.name_to_idx.get("left_j5_roll"),
                        ) {
                            let mut curl_q = prev_q.clone();
                            curl_q[j4] = (-0.84f64 - curl_q[j2] - curl_q[j3]).clamp(-2.0, 2.0);
                            curl_q[j5] = 1.35;
                            if let Some(&gi) = kin.name_to_idx.get("left_j6_gripper") {
                                curl_q[gi] = GRIP_CLOSED_RAD;
                            }
                            wps.push(curl_q.clone());

                            let mut scoop_q = curl_q;
                            scoop_q[j2] = 0.05;
                            scoop_q[j3] = -0.95;
                            scoop_q[j4] = (-1.57f64 - scoop_q[j2] - scoop_q[j3]).clamp(-2.0, 2.0);
                            scoop_q[j5] = 1.35;
                            Ok(scoop_q)
                        } else {
                            kin.solve_supported_grasp_tilted([0.23, 0.22, 0.22], grip_off, 0.45, &prev_q)
                        };
                        match solved {
                            Ok(mut goal_q) => {
                                if let Some(&gi) = kin.name_to_idx.get("left_j6_gripper") {
                                    goal_q[gi] = GRIP_CLOSED_RAD;
                                }
                                wps.push(goal_q);
                                stage = Stage::MoveArmPath {
                                    label: "LIFT",
                                    waypoints: wps,
                                    wp_idx: 0,
                                    start_q: q_target.clone(),
                                    step_i: 0,
                                    steps_per_wp: 80,
                                    next: Box::new(Stage::PlanToTable),
                                };
                            }
                            Err(e) => {
                                stage_error.get_or_insert_with(|| e.to_string());
                                stage = Stage::Done;
                            }
                        }
                    }
                    Stage::PlanToTable => {
                        if blind {
                            // Level the head to see the upper rim and the floor under its face together.
                            q_target[kin.name_to_idx["head_tilt_joint"]] = 0.0;
                        }
                        wheel_cmd = [0.0; 3];
                        let dock = if blind {
                            rgb_dock
                        } else {
                            surface.as_ref().and_then(|surf| {
                                surf.slot_and_dock(active_cube_idx, target_count, base_xy, &nav_map)
                            })
                        };
                        if let Some((slot_world, dock_world, dock_yaw)) = dock {
                            let route = nav_map
                                .plan(base_xy, dock_world)
                                .unwrap_or_else(|_| vec![dock_world]);
                            stage = Stage::DriveToTable {
                                route,
                                wp: 0,
                                dock_yaw,
                                slot_world,
                                aligning: false,
                                ticks: 0,
                            };
                        } else if blind && stage_error.is_none() {
                            wheel_cmd = wheel_rates(0.0, 0.0, 0.30);
                        } else {
                            stage_error.get_or_insert_with(|| {
                                "No visible placement rim or clear dock".into()
                            });
                            stage = Stage::Done;
                        }
                    }
                    Stage::DriveToTable {
                        route,
                        wp,
                        dock_yaw,
                        slot_world,
                        aligning,
                        ticks,
                    } => {
                        if is_ctrl_step {
                            *ticks += 1;
                            if !*aligning {
                                let goal = route[*wp];
                                let is_last = *wp + 1 >= route.len();
                                let d = dist2(base_xy, goal);
                                if d < if is_last { 0.030 } else { 0.11 }
                                    || (is_last && *ticks > 650)
                                {
                                    if !is_last {
                                        *wp += 1;
                                    } else {
                                        *aligning = true;
                                        *ticks = 0;
                                    }
                                    wheel_cmd = [0.0; 3];
                                } else {
                                    let (spd, turn) = drive_toward(goal, [base_xy[0], base_xy[1], base_yaw], is_last);
                                    // Smooth upright-cup carry spin (`<= 0.32 rad/s`): vertical
                                    // fingers (`R22 = -1`) are strictly orthogonal to horizontal
                                    // chassis velocity so CW & CCW turns cause zero tip-ward slip.
                                    wheel_cmd = wheel_rates(spd.min(0.14), 0.0, turn.clamp(-0.32, 0.32));
                                }
                            } else {
                                let (spd, turn) = turn_toward(*dock_yaw, base_yaw);
                                wheel_cmd = wheel_rates(spd, 0.0, turn.clamp(-0.32, 0.32));
                                if turn.abs() < 1e-4 || *ticks > 280 {
                                    wheel_cmd = [0.0; 3];
                                    let slot = *slot_world;
                                    stage = Stage::ComputePlace { slot_world: slot };
                                }
                            }
                        }
                    }
                    Stage::ComputePlace { slot_world } => {
                        wheel_cmd = [0.0; 3];
                        let slot = *slot_world;

                        let grip_off =
                            left_grip_offset_for_cube(object_dims[0].min(object_dims[1]));
                        let top_z = if blind {
                            perception.table_height.expect("visually planned dock")
                        } else {
                            surface.as_ref().map_or(0.44, |s| s.top_z)
                        };
                        // Placing at `top_z + half + 0.106` (+126 mm above tabletop) keeps
                        // `left_finger_a` >= +75.6 mm and open `left_finger_b` >= +21.5 mm clear
                        // across the full 135 deg (`+1.35 -> -1.00`) U-channel dump release.
                        let place_z = top_z + object_dims[2] * 0.5 + 0.106;
                        let hover_z = place_z + 0.030;
                        let mut prev_q = q_target.clone();
                        let mut wps = Vec::new();
                        // 1. Lift smoothly from tilted low carry to level hover height (`~0.52`)
                        // at `local_x = 0.18, y = 0.27` (clear of table wall) on upper `j3 < 0` branch.
                        let raise_z = (hover_z - base_tf.pos[2]).clamp(0.46, 0.62);
                        let raise_local = [0.22, 0.21, raise_z];
                        if let Ok(mut rq) =
                            kin.solve_supported_grasp_with_offset(raise_local, grip_off, &prev_q)
                        {
                            if let Some(&gi) = kin.name_to_idx.get("left_j6_gripper") {
                                rq[gi] = GRIP_CLOSED_RAD;
                            }
                            prev_q = rq.clone();
                            wps.push(rq);
                        }
                        // 2. Glide horizontally over `slot_world` above the tabletop.
                        let hover_local = base_tf.inverse_transform_point([slot[0], slot[1], hover_z]);
                        if let Ok(mut hq) = kin
                            .solve_supported_grasp_with_offset(hover_local, grip_off, &prev_q)
                            .or_else(|_| {
                                kin.solve_left_arm_ik_with_offset(hover_local, grip_off, false, &prev_q)
                            })
                        {
                            if let Some(&gi) = kin.name_to_idx.get("left_j6_gripper") {
                                hq[gi] = GRIP_CLOSED_RAD;
                            }
                            prev_q = hq.clone();
                            wps.push(hq);
                        }
                        // 3. Lower gently onto the table surface while keeping fixed `left_finger_a` level.
                        let mut last_ok = false;
                        for frac in [0.5, 1.0] {
                            let wz = hover_z + (place_z - hover_z) * frac;
                            let local = base_tf.inverse_transform_point([slot[0], slot[1], wz]);
                            let solved = kin
                                .solve_supported_grasp_with_offset(local, grip_off, &prev_q)
                                .or_else(|_| {
                                    kin.solve_left_arm_ik_from_seed_with_offset(
                                        local, grip_off, false, &prev_q,
                                    )
                                });
                            if let Ok(mut gq) = solved {
                                if let Some(&gi) = kin.name_to_idx.get("left_j6_gripper") {
                                    gq[gi] = GRIP_CLOSED_RAD;
                                }
                                prev_q = gq.clone();
                                wps.push(gq);
                                last_ok = true;
                            }
                        }
                        if last_ok && !wps.is_empty() {
                            stage = Stage::MoveArmPath {
                                label: "PLACE",
                                waypoints: wps,
                                wp_idx: 0,
                                start_q: q_target.clone(),
                                step_i: 0,
                                steps_per_wp: 42,
                                next: Box::new(Stage::OpenGrip { rem: 125 }),
                            };
                        } else {
                            stage_error.get_or_insert_with(|| {
                                format!(
                                    "Left arm IK unreachable for table slot [{:.2}, {:.2}, {:.2}]",
                                    slot[0], slot[1], place_z
                                )
                            });
                            stage = Stage::Done;
                        }
                    }
                    Stage::RetractArm => {
                        wheel_cmd = [0.0; 3];

                        let grip_off =
                            left_grip_offset_for_cube(object_dims[0].min(object_dims[1]));
                        let mut wps = Vec::new();
                        // After rolling the C-hook sideways to release the cube straight down onto
                        // the tabletop, lift slightly up and pull cleanly backward before folding.
                        if let Ok((cur_local, _)) =
                            kin.left_grip_point_with_offset(&q_target, grip_off)
                        {
                            let back_local = [
                                (cur_local[0] - 0.12).max(0.18),
                                cur_local[1],
                                (cur_local[2] + 0.06).min(0.60),
                            ];
                            if let Ok(mut back_q) = kin
                                .solve_left_arm_ik_from_seed_with_offset(
                                    back_local, grip_off, false, &q_target,
                                )
                            {
                                if let Some(&gi) = kin.name_to_idx.get("left_j6_gripper") {
                                    back_q[gi] = GRIP_OPEN_RAD;
                                }
                                wps.push(back_q);
                            }
                        }
                        wps.push(nav_q.clone());
                        stage = Stage::MoveArmPath {
                            label: "RETRACT",
                            waypoints: wps,
                            wp_idx: 0,
                            start_q: q_target.clone(),
                            step_i: 0,
                            steps_per_wp: 35,
                            next: Box::new(Stage::PostReleaseSettle { rem: 105 }),
                        };
                    }
                    _ => {}
                },
                _ => {}
            }

            // 3. Drive all 17 real Nexus 3D multibody joint motors
            // Slew-rate limit wheel commands (<= 5 rad/s^2) so smooth starts/stops keep all 3 wheels flat.
            for k in 0..3 {
                wheel_applied[k] += (wheel_cmd[k] - wheel_applied[k]).clamp(-0.05, 0.05);
            }
            for jr in &joint_refs {
                let cmd_vel = if jr.is_wheel {
                    let w_idx = match jr.name.as_str() {
                        "wheel_1_joint" => 0,
                        "wheel_2_joint" => 1,
                        _ => 2,
                    };
                    (wheel_applied[w_idx] as f32).clamp(-jr.vel_limit, jr.vel_limit)
                } else {
                    let err = (q_target[jr.kin_idx] - q_meas[jr.kin_idx]) as f32;
                    let qd = v_dofs.get(jr.dof_idx).copied().unwrap_or(0.0);
                    let (kp, kd, vmax) = if jr.is_gripper {
                        (10.0f32, 0.15f32, 1.8f32)
                    } else {
                        (18.0f32, 0.55f32, jr.vel_limit.min(3.2))
                    };
                    (kp * err - kd * qd).clamp(-vmax, vmax)
                };
                let _ =
                    state.set_multibody_motor_velocity(backend, 0, jr.link_id, jr.axis, cmd_vel);
            }

            if is_ctrl_step {
                if let Some(f) = journal.as_mut() {
                    writeln!(
                        f,
                        "{}",
                        json!({"op":"act","tick":step,"wheel_rates":wheel_cmd,"targets":q_target})
                    )?;
                }
            }
            // 4. Record robot trace & synchronized Evidence trajectory samples
            if req.robot_trace {
                let mut positions = vec![0.0f64; scene_joint_names.len()];
                let mut commanded = vec![0.0f64; scene_joint_names.len()];
                for jr in &joint_refs {
                    if let Some(pos) = scene_joint_names.iter().position(|n| n == &jr.name) {
                        positions[pos] = q_meas[jr.kin_idx];
                        commanded[pos] = q_target[jr.kin_idx];
                    }
                }
                robot_trace.push(json!({
                    "physics_step": step,
                    "target_joint": ctrl.joint,
                    "joints": scene_joint_names,
                    "positions_rad": positions,
                    "commanded": commanded,
                }));
            }

            let cur_cube_name = cubes
                .get(active_cube_idx.min(cubes.len().saturating_sub(1)))
                .map_or("CUBE", |c| c.name.as_str());
            let hud_note = stage.hud_label(cur_cube_name);
            let done_now = matches!(stage, Stage::Done);

            if is_sample_step || done_now {
                let placed_count = cubes.iter().filter(|c| c.placed).count();
                let picked_count = cubes.iter().filter(|c| c.picked_up).count();
                let active_dist = cubes
                    .get(active_cube_idx)
                    .map(|c| dist2(base_xy, [c.final_pos[0], c.final_pos[1]]))
                    .unwrap_or(0.0);
                let total_table_contacts: usize = cubes
                    .iter()
                    .filter(|c| c.table_contact_tail.back().copied().unwrap_or(false))
                    .count();
                traj.push(json!({
                    "step": step,
                    "phase": hud_note,
                    "distance_m": active_dist,
                    "table_contacts": total_table_contacts,
                    "cubes_picked": picked_count,
                    "cubes_placed": placed_count,
                    "base_xy": base_xy,
                }));

                let mut j_state = vec![0.0f64; scene_joint_names.len()];
                let mut j_action = vec![0.0f64; scene_joint_names.len()];
                for jr in &joint_refs {
                    if let Some(pos) = scene_joint_names.iter().position(|n| n == &jr.name) {
                        j_state[pos] = q_meas[jr.kin_idx];
                        j_action[pos] = q_target[jr.kin_idx];
                    }
                }
                samples.push(json!({
                    "step": step,
                    "state": j_state,
                    "action": j_action,
                }));
                let _ = atomic_write_json(
                    &req.out_dir.join("progress.json"),
                    &json!({
                        "kind": "table-transfer",
                        "color": cur_cube_name,
                        "state": hud_note,
                        "step": step,
                        "total_steps": max_steps,
                        "phase": hud_note,
                        "cubes_picked": picked_count,
                        "cubes_placed": placed_count,
                        "cubes_total": cubes.len(),
                        "env_objects": nexus_env.objects.len(),
                        "env_contacts": env_contacts.len(),
                        "backend": backend_name,
                        "video_trace": req.record_video,
                        "video_frames": video_frame_idx,
                        "live_window": live_window.label(),
                    }),
                );
            }

            // 5. Render live 3D solid video frames (with live dynamic cube poses!)
            let should_record = need_record_frame || (done_now && req.record_video);
            let should_preview = need_live_preview
                || (done_now
                    && req
                        .live_view
                        .as_ref()
                        .is_some_and(|lv| lv.mode() == LiveViewMode::Sneak && sneak_rendered == 0));

            if should_record || should_preview {
                // The last settle countdown can finish between control and camera ticks.
                if body_poses.is_empty() {
                    let rbd = state
                        .rbd
                        .as_ref()
                        .ok_or_else(|| io::Error::other("Missing recorded physics state"))?;
                    body_poses = backend
                        .slow_read_vec(rbd.body_poses().buffer())
                        .await
                        .map_err(|error| {
                            io::Error::other(format!("Reading terminal video poses: {error:?}"))
                        })?
                        .into_iter()
                        .map(pose_y2z)
                        .collect();
                    if body_poses.is_empty() {
                        return Err(io::Error::other("Empty recorded physics state"));
                    }
                }
                let mut dynamic_poses: HashMap<String, nexus3d::rbd::math::Pose> = HashMap::new();
                for (name, &bidx) in &dynamic_body_by_name {
                    if let Some(&p) = body_poses.get(bidx) {
                        dynamic_poses.insert(name.clone(), p);
                    }
                }
                let preview_path = req.out_dir.join("preview.rgb");
                let latest_path = req.out_dir.join("frame.png");
                if should_record && should_preview && live_window == SimViewWindow::Operator {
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
                        nexus_env,
                        &dynamic_poses,
                        &frame_contacted,
                        0.0,
                        0.0,
                        &req.robot,
                        backend_name,
                        step,
                        video_frame_idx,
                        preview_tick,
                        SimViewWindow::Operator,
                        Some(&hud_note),
                        Some(&cam_png),
                        Some(&latest_path),
                        Some(&preview_path),
                    )?;
                    video_steps.push(step);
                    video_frame_idx += 1;
                } else {
                    if should_record {
                        let cam_png = cam_dir.join(format!("{video_frame_idx:06}.png"));
                        renderer::render_sim_frame(
                            &body_poses,
                            &body_edges,
                            &link_bindings,
                            &robot_render_model,
                            nexus_env,
                            &dynamic_poses,
                            &frame_contacted,
                            0.0,
                            0.0,
                            &req.robot,
                            backend_name,
                            step,
                            video_frame_idx,
                            preview_tick,
                            SimViewWindow::Operator,
                            Some(&hud_note),
                            Some(&cam_png),
                            Some(&latest_path),
                            None,
                        )?;
                        video_steps.push(step);
                        video_frame_idx += 1;
                    }
                    if should_preview {
                        preview_tick = preview_tick.saturating_add(1);
                        if req.live_view.as_ref().is_some_and(|l| l.mode() == LiveViewMode::Sneak) {
                            sneak_rendered += 1;
                        }
                        renderer::render_sim_frame(
                            &body_poses,
                            &body_edges,
                            &link_bindings,
                            &robot_render_model,
                            nexus_env,
                            &dynamic_poses,
                            &frame_contacted,
                            0.0,
                            0.0,
                            &req.robot,
                            backend_name,
                            step,
                            video_frame_idx.saturating_sub(1),
                            preview_tick,
                            live_window,
                            Some(&hud_note),
                            None,
                            None,
                            Some(&preview_path),
                        )?;
                    }
                }
            }

            if done_now {
                break;
            }

            if pace_interval_ms > 0 && step < max_steps {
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

            // 6. Step Nexus 3D GPU/CPU physics
            // Work around a nexus_rbd3d 0.4.0 narrow-phase bug: `gpu_reset_narrow_phase` resets
            // `contacts_len = 0` without clearing `contacts[contacts_len..]`, while
            // `gpu_mb_init_contact_constraints` scans `0..contacts_batch_capacity` checking only
            // `im.contact.len > 0`. Zeroing the idle Metal contact buffer before each step keeps
            // multibody contacts 100% live and eliminates ghost contacts after separation/release.
            #[cfg(target_os = "macos")]
            if let Some(rbd) = state.rbd.as_ref() {
                if let khal::backend::GpuBuffer::Metal(mb) = rbd.contacts().buffer() {
                    let ptr = mb.raw().contents() as *mut u8;
                    if !ptr.is_null() && mb.byte_len() > 0 {
                        // SAFETY: `backend.synchronize()` has completed and `mb` uses
                        // `MTLResourceOptions::StorageModeShared` host-coherent memory.
                        unsafe {
                            std::ptr::write_bytes(ptr, 0, mb.byte_len());
                        }
                    }
                }
            }
            pipeline
                .simulate(backend, &mut state, None)
                .await
                .map_err(|e| io::Error::other(format!("Nexus simulate step {step} failed: {e:?}")))?;
            let _ = backend.synchronize();

            if let Some(rbd) = state.rbd.as_ref() {
                if let Ok(dof_state) = backend
                    .slow_read_vec::<f32>(rbd.multibodies().dof_state().buffer())
                    .await
                {
                    if dof_state.iter().take(ndofs_total).any(|v| !v.is_finite()) {
                        invalid_steps += 1;
                        first_invalid_step.get_or_insert(step);
                    }
                    for i in 0..ndofs_total.min(dof_state.len()) {
                        let v = dof_state[i];
                        if v.is_finite() {
                            v_dofs[i] = v.clamp(-25.0, 25.0);
                            q_dofs[i] += v_dofs[i] * DT;
                        }
                    }
                }
            }
        }

        if let Some(first) = first_invalid_step {
            return Err(io::Error::other(format!(
                "The {backend_name} physics backend returned invalid joint velocities from step {first} on ({invalid_steps} steps)."
            )));
        }
        Ok::<_, io::Error>((
            traj,
            samples,
            env_contacts,
            video_frame_idx,
            robot_trace,
            executed_steps,
            wheel_supported_ticks,
            cubes,
        ))
    })?;

    if let Some(writer) = journal.as_mut() {
        writer.flush()?;
    }
    if req.cancel.as_ref().is_some_and(|c| !c.begin_publishing()) {
        return Err(stopped());
    }

    // Check pairwise cube separation on the target surface (no overlap)
    let mut overlap_error: Option<String> = None;
    for i in 0..cubes_final.len() {
        for j in (i + 1)..cubes_final.len() {
            if cubes_final[i].placed && cubes_final[j].placed {
                let d = dist2(
                    [cubes_final[i].final_pos[0], cubes_final[i].final_pos[1]],
                    [cubes_final[j].final_pos[0], cubes_final[j].final_pos[1]],
                );
                let min_sep = (cubes_final[i].dims[0] + cubes_final[j].dims[0]) * 0.45;
                if d < min_sep {
                    overlap_error = Some(format!(
                        "'{}' and '{}' overlapped on the placement surface ({:.3} m apart).",
                        cubes_final[i].name, cubes_final[j].name, d
                    ));
                }
            }
        }
    }

    let picked_count = cubes_final.iter().filter(|c| c.picked_up).count();
    let placed_count = cubes_final.iter().filter(|c| c.placed).count();
    let all_placed = !cubes_final.is_empty() && placed_count == cubes_final.len();
    let task_success = feasibility_issues.is_empty()
        && all_placed
        && overlap_error.is_none()
        && stage_error.is_none()
        && env_contacts.is_empty();

    let mut error_parts = feasibility_issues.clone();
    if let Some(se) = stage_error {
        error_parts.push(se);
    }
    if let Some(oe) = overlap_error {
        error_parts.push(oe);
    }
    if !env_contacts.is_empty() {
        let cparts: Vec<String> = env_contacts
            .iter()
            .map(|(k, n)| format!("{k} ({n} observations)"))
            .collect();
        error_parts.push(format!("Robot contacted environment obstacle: {}", cparts.join(", ")));
    }
    if !all_placed && error_parts.is_empty() {
        error_parts.push(format!(
            "Placed {placed_count}/{} cubes on target surface ({picked_count} lifted).",
            cubes_final.len()
        ));
    }

    let frames = samples.len();
    atomic_write_json(&req.out_dir.join("trajectory.json"), &Value::Array(trajectory))?;
    if req.robot_trace {
        let mut lines = String::new();
        for row in &robot_trace {
            lines.push_str(&serde_json::to_string(row).map_err(io::Error::other)?);
            lines.push('\n');
        }
        let tmp = req.out_dir.join("robot-trace.jsonl.tmp");
        fs::write(&tmp, lines)?;
        fs::rename(&tmp, req.out_dir.join("robot-trace.jsonl"))?;
    }
    atomic_write_json(
        &req.out_dir.join("recording.json"),
        &json!({
            "robot": req.robot,
            "robot_type": "adora_nano",
            "fps": record_fps,
            "dt_s": DT,
            "robot_trace": req.robot_trace,
            "video_trace": req.record_video,
            "video_frames": video_frames,
            "video_steps":video_steps,
            "joints": scene_joint_names,
            "samples": samples,
        }),
    )?;
    atomic_write_json(
        &req.out_dir.join("source.json"),
        &json!({
            "adapter": "dorobot_nexus_native::pickup",
            "perception_mode":perception_mode,
            "controller_sha256": controller_hash,
            "backend": backend_name,
            "fixture_profile": "floating-base-pickup",
            "nexus": "0.4.0-native-rust",
            "fixture": format!(
                "floating-base Nexus3D (g={:.2} m/s^2, {} env objects, {} target cubes)",
                gravity_z,
                nexus_env.objects.len(),
                cubes_final.len()
            ),
        }),
    )?;

    let requested_names: Vec<String> = cubes_final.iter().map(|c| c.name.clone()).collect();
    let cubes_report: serde_json::Map<String, Value> = cubes_final
        .iter()
        .map(|c| {
            let tail_true = c.table_contact_tail.iter().filter(|&&v| v).count();
            let tail_ticks = (tail_true * CONTROL_STRIDE).min(100);
            let mut rec = json!({
                "picked_up": c.picked_up,
                "placed": c.placed,
                "passed": c.picked_up && c.placed,
                "table_contact_tail_ticks": tail_ticks,
                "initial_pos_m": c.initial_pos,
                "final_pos_m": c.final_pos,
                "max_lift_m": (c.max_z - c.initial_pos[2]).max(0.0),
                "dimensions_m": c.dims,
            });
            if let Some(edge_m) = c.nearest_table_edge_m {
                rec["nearest_table_edge_m"] = json!(edge_m);
            }
            (c.name.clone(), rec)
        })
        .collect();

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

    let mut result_json = json!({
        "robot": req.robot,
        "kind": "table-transfer",
        "requested": requested_names,
        "seed": 0,
        "physics_ticks": executed_steps,
        "wheel_supported_ticks": wheel_supported_ticks.min(executed_steps),
        "robot_furniture_contacts": env_contacts,
        "recording": true,
        "perception_mode":perception_mode,
        "video_trace": req.record_video,
        "video_fps": record_fps,
        "video_frames": video_frames,
        "task_success": task_success,
        "frames": frames,
        "steps": executed_steps,
        "joint": ctrl.joint,
        "measured_delta": placed_count as f64,
        "requested_delta": cubes_final.len() as f64,
        "within_limits": true,
        "cubes": cubes_report,
        "cubes_picked": picked_count,
        "cubes_placed": placed_count,
        "cubes_total": cubes_final.len(),
        "target_surface": surface.as_ref().map(|s| s.name.clone()),
        "fixture": "floating-base-pickup",
        "gravity_z": gravity_z,
        "friction": nexus_env.friction,
        "environment_objects": env_summary,
        "environment_source": environment_source,
        "environment_contacts": env_contacts,
        "backend": backend_name,
        "engine": "nexus3d-native",
        "model_hash": scene.model_hash,
        "controller_hash": controller_hash,
    });
    if !error_parts.is_empty() {
        result_json["error"] = Value::String(error_parts.join(" "));
    }
    atomic_write_json(&req.out_dir.join("result.json"), &result_json)?;

    Ok(NativeSimOutcome {
        backend: backend_name.to_owned(),
        task_success,
        joint: ctrl.joint.clone(),
        requested_delta: cubes_final.len() as f64,
        measured_delta: placed_count as f64,
        within_limits: true,
        steps: executed_steps,
        frames,
        result_json,
    })
}
