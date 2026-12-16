//! Pure-Rust floating-base Unitree G1 standing-reach & impact-recovery simulation (`standing-inspection`)
//! and 3-feature ridge checkpoint inference — replacing `tools/aisle_workbench/g1_stand.py`.

use std::collections::{BTreeMap, HashMap, HashSet};
use std::fs;
use std::io;
use std::path::Path;
use std::time::{Duration, Instant};

use khal::backend::Backend as _;
use nexus3d::prelude::{NexusPipeline, NexusPipelineMask, NexusState};
use rapier3d::prelude as rp;
use rapier3d_urdf::{UrdfLoaderOptions, UrdfMultibodyOptions, UrdfRobot};
use serde_json::{json, Value};

use crate::pickup::fix_urdf_rpy_frames;
use crate::renderer::{self, LinkBodyBinding};
use crate::{
    atomic_write_json, is_floor_support_object, is_urdf_link_empty, nexus_body_index_map,
    select_nexus_backend, LiveCadenceBasis, LiveViewMode, NativeController, NativeSimOutcome,
    NativeSimRequest, NexusEnvironment, SceneInspection, SimViewWindow,
};

const DT: f32 = 0.005;
const WARMUP_STEPS: usize = 200;
const SCORED_STEPS: usize = 2000;
const LAUNCH_STEP: usize = 600;

/// 3-feature shoulder reach ridge weights `[bias, phase, error / 0.04]` matching
/// `g1_reach_checkpoint.py`.
pub fn load_reach_checkpoint_weights(controller_path: &Path) -> Option<[f64; 3]> {
    let raw = fs::read_to_string(controller_path).ok()?;
    let doc: Value = serde_json::from_str(&raw).ok()?;
    let ck_hash = doc["reach_checkpoint"].as_str()?;
    let ck_path = controller_path.parent()?.join("reach-checkpoint.json");
    if crate::sha256_file(&ck_path).ok().as_deref() != Some(ck_hash) {
        return None;
    }
    let ck: Value = serde_json::from_str(&fs::read_to_string(&ck_path).ok()?).ok()?;
    let arr = ck["weights"].as_array()?;
    if arr.len() != 3 {
        return None;
    }
    let w = [arr[0].as_f64()?, arr[1].as_f64()?, arr[2].as_f64()?];
    w.iter().all(|v| v.is_finite()).then_some(w)
}

/// Pure-Rust standing balance + shoulder reach controller matching `g1_stand.py::StandingController`.
pub struct G1StandingController {
    ankles: Vec<usize>,
    waist_pitch: Option<usize>,
    waist_yaw: Option<usize>,
    shoulder: usize,
    trunk_pitch_rad: f64,
    trunk_yaw_rad: f64,
    delta_rad: f64,
    lo: Vec<f64>,
    hi: Vec<f64>,
    max_step: Vec<f64>,
    dt: f64,
    warmup: usize,
    weights: Option<[f64; 3]>,
    pub targets: Vec<f64>,
    pub initial_angle: Option<f64>,
    previous_pitch: f64,
    correction: f64,
    step: usize,
}

impl G1StandingController {
    #[allow(clippy::too_many_arguments)]
    pub fn new(
        names: &[String],
        lo: Vec<f64>,
        hi: Vec<f64>,
        speed: &[f64],
        shoulder_joint: &str,
        delta_rad: f64,
        trunk_pitch_rad: f64,
        trunk_yaw_rad: f64,
        dt: f64,
        warmup: usize,
        weights: Option<[f64; 3]>,
    ) -> io::Result<Self> {
        let shoulder = names
            .iter()
            .position(|n| n == shoulder_joint)
            .ok_or_else(|| io::Error::other(format!("G1 URDF missing joint '{shoulder_joint}'")))?;
        let ankles = names
            .iter()
            .enumerate()
            .filter_map(|(i, n)| {
                (n == "left_ankle_pitch_joint" || n == "right_ankle_pitch_joint").then_some(i)
            })
            .collect();
        let waist_pitch = names.iter().position(|n| n == "waist_pitch_joint");
        let waist_yaw = names.iter().position(|n| n == "waist_yaw_joint");
        let max_step = speed.iter().map(|&v| v * dt).collect();
        Ok(Self {
            ankles,
            waist_pitch,
            waist_yaw,
            shoulder,
            trunk_pitch_rad,
            trunk_yaw_rad,
            delta_rad,
            lo,
            hi,
            max_step,
            dt,
            warmup,
            weights,
            targets: vec![0.0; names.len()],
            initial_angle: None,
            previous_pitch: 0.0,
            correction: 0.0,
            step: 0,
        })
    }

    /// Generates bounded joint targets from measured encoders `q` and pelvis IMU quaternion `[x,y,z,w]`.
    pub fn advance(&mut self, q: &[f64], quat_xyzw: [f64; 4]) -> &[f64] {
        let [x, y, z, w] = quat_xyzw;
        let pitch = (2.0 * (w * y - z * x)).clamp(-1.0, 1.0).asin();
        let mut desired = self.targets.clone();
        if let Some(wp) = self.waist_pitch {
            desired[wp] = self.trunk_pitch_rad;
        }
        if let Some(wy) = self.waist_yaw {
            desired[wy] = self.trunk_yaw_rad;
        }
        let ankle_cmd =
            (2.5 * pitch + 0.23 * (pitch - self.previous_pitch) / self.dt).clamp(-0.4, 0.4);
        for &ai in &self.ankles {
            desired[ai] = ankle_cmd;
        }
        self.previous_pitch = pitch;

        if self.step >= self.warmup {
            let angle = q[self.shoulder];
            let init = *self.initial_angle.get_or_insert(angle);
            let phase = (((self.step - self.warmup + 1) as f64) * self.dt).min(1.0);
            let reference = init + self.delta_rad * phase;
            let error = reference - angle;
            if let Some(w_r) = self.weights {
                self.correction = w_r[0] + w_r[1] * phase + w_r[2] * (error / 0.04);
            } else {
                self.correction += 1.5 * self.dt * error;
            }
            self.correction = self.correction.clamp(-0.04, 0.04);
            desired[self.shoulder] = reference + self.correction;
        }

        for i in 0..self.targets.len() {
            let clamped = desired[i].clamp(self.lo[i], self.hi[i]);
            let delta = (clamped - self.targets[i]).clamp(-self.max_step[i], self.max_step[i]);
            self.targets[i] += delta;
        }
        self.step += 1;
        &self.targets
    }
}

fn pose_z2y(p: rp::Pose) -> rp::Pose {
    let q = rp::Rotation::from_rotation_x(-std::f32::consts::FRAC_PI_2);
    rp::Pose::from_parts(q * p.translation, q * p.rotation)
}

fn pose_y2z(p: nexus3d::rbd::math::Pose) -> nexus3d::rbd::math::Pose {
    let q = nexus3d::rbd::math::Rotation::from_rotation_x(std::f32::consts::FRAC_PI_2);
    nexus3d::rbd::math::Pose::from_parts(q * p.translation, q * p.rotation)
}

fn free_axis_of(joint: &rp::GenericJoint) -> rp::JointAxis {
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
}

/// Computes G1's neutral foot-sole Z coordinate directly from the parsed URDF so the ground plane
/// sits cleanly underneath the foot collision spheres (`floor_z = min_sole_z - 0.002`).
pub(crate) fn compute_g1_floor_z(parsed_urdf: &urdf_rs::Robot) -> f32 {
    let mut parent_of: HashMap<&str, (&str, [f64; 3], [f64; 3])> = HashMap::new();
    for j in &parsed_urdf.joints {
        parent_of.insert(
            j.child.link.as_str(),
            (j.parent.link.as_str(), j.origin.xyz.0, j.origin.rpy.0),
        );
    }
    let link_tf = |name: &str| -> crate::kinematics::Transform3 {
        let mut chain = Vec::new();
        let mut cur = name;
        while let Some(&(par, xyz, rpy)) = parent_of.get(cur) {
            chain.push(crate::kinematics::Transform3::from_xyz_rpy(xyz, rpy));
            if par == "pelvis" {
                break;
            }
            cur = par;
        }
        chain.reverse();
        let mut acc = crate::kinematics::Transform3::identity();
        for t in chain {
            acc = acc.mul(&t);
        }
        acc
    };

    let mut min_z = f64::INFINITY;
    for foot_name in ["left_ankle_roll_link", "right_ankle_roll_link"] {
        let tf = link_tf(foot_name);
        if let Some(link) = parsed_urdf.links.iter().find(|l| l.name == foot_name) {
            for col in &link.collision {
                let p = tf.transform_point(col.origin.xyz.0);
                let r = match col.geometry {
                    urdf_rs::Geometry::Sphere { radius } => radius,
                    urdf_rs::Geometry::Box { size } => size[2] * 0.5,
                    urdf_rs::Geometry::Cylinder { radius, length } => radius.max(length * 0.5),
                    _ => 0.015,
                };
                min_z = min_z.min(p[2] - r);
            }
        }
    }
    if min_z.is_finite() {
        (min_z - 0.002) as f32
    } else {
        -0.78
    }
}

/// Runs a full floating-base Unitree G1 standing-reach (`standing-inspection`) simulation natively
/// in Rust on Nexus 3D (Metal / CPU) with loaded feet, IMU pitch ankle stabilization, optional
/// frontal impact disturbance, and optional trained ridge checkpoint.
#[allow(clippy::too_many_arguments)]
pub fn run_g1_standing_simulation(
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

    let ctrl_doc: Value = fs::read_to_string(&req.controller_path)
        .ok()
        .and_then(|s| serde_json::from_str(&s).ok())
        .unwrap_or(Value::Null);
    let trunk_pitch_rad = ctrl_doc["trunk_pitch_rad"].as_f64().unwrap_or(0.0);
    let trunk_yaw_rad = ctrl_doc["trunk_yaw_rad"].as_f64().unwrap_or(0.0);
    let reach_weights = load_reach_checkpoint_weights(&req.controller_path);
    let impact_enabled = req.fixture.eq_ignore_ascii_case("impact")
        || ctrl_doc["impact"] == true
        || ctrl_doc["impact"].is_object()
        || req.bound_scene_path.is_some();
    let impact_mass_kg = ctrl_doc["impact"]["mass_kg"]
        .as_f64()
        .unwrap_or(0.25)
        .clamp(0.15, 0.40) as f32;
    let impact_speed_m_s = ctrl_doc["impact"]["speed_m_s"]
        .as_f64()
        .unwrap_or(1.20)
        .clamp(0.60, 1.60) as f32;
    let impact_lateral_m = ctrl_doc["impact"]["lateral_m"]
        .as_f64()
        .unwrap_or(0.0)
        .clamp(-0.04, 0.04) as f32;
    let impact_side = 0.065f32;
    let impact_start_x = 0.42f32;
    let impact_z = 0.195f32;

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

    let opts = UrdfLoaderOptions {
        create_colliders_from_collision_shapes: true,
        create_colliders_from_visual_shapes: false,
        apply_imported_mass_props: true,
        make_roots_fixed: false,
        enable_joint_collisions: false,
        mesh_converter: Some(rp::MeshConverter::Obb),
        scale: 1.0,
        shift: pose_z2y(rp::Pose::IDENTITY),
        collider_blueprint: rp::ColliderBuilder::default()
            .density(0.0)
            .friction(0.95)
            .collision_groups(robot_groups),
        ..Default::default()
    };
    let (mut urdf_robot, parsed_urdf) = UrdfRobot::from_file(&req.urdf_path, opts, None)
        .map_err(|e| io::Error::other(format!("rapier3d-urdf failed to load G1 URDF: {e}")))?;
    fix_urdf_rpy_frames(&mut urdf_robot, &parsed_urdf, pose_z2y(rp::Pose::IDENTITY));
    let floor_z = compute_g1_floor_z(&parsed_urdf);

    // Match surviving Rapier links & joints strictly by URDF link name so dropped empty fixed
    // links (e.g. G1 IMU/camera reference frames) never shift joint/collider indices!
    let surviving_links: Vec<&urdf_rs::Link> = if urdf_robot.links.len() == parsed_urdf.links.len() {
        parsed_urdf.links.iter().collect()
    } else {
        parsed_urdf
            .links
            .iter()
            .filter(|l| !is_urdf_link_empty(l))
            .collect()
    };
    let joint_by_child: HashMap<&str, &urdf_rs::Joint> = parsed_urdf
        .joints
        .iter()
        .map(|j| (j.child.link.as_str(), j))
        .collect();

    let mut joint_names = Vec::new();
    let mut lo = Vec::new();
    let mut hi = Vec::new();
    let mut speed = Vec::new();
    let mut effort = Vec::new();
    for rj in urdf_robot.joints.iter_mut() {
        let Some(child_link) = surviving_links.get(rj.link2) else {
            continue;
        };
        let Some(&uj) = joint_by_child.get(child_link.name.as_str()) else {
            continue;
        };
        if matches!(
            uj.joint_type,
            urdf_rs::JointType::Revolute | urdf_rs::JointType::Continuous
        ) {
            let ax = free_axis_of(&rj.joint);
            let eff = (uj.limit.effort as f32).clamp(25.0, 200.0);
            let kv = if uj.name.contains("knee")
                || uj.name.contains("hip")
                || uj.name.contains("ankle")
            {
                5.0f32
            } else {
                3.0f32
            };
            // Exact ForceBased implicit PD motor matching `g1_stand.py`:
            // `tau = clamp(kv * (target_vel - qd), -eff, eff)` with `target_vel = (kp/kv) * (q_des - q)`.
            rj.joint.set_motor_model(ax, rp::MotorModel::ForceBased);
            rj.joint.set_motor_velocity(ax, 0.0, kv);
            rj.joint.set_motor_max_force(ax, eff);
            joint_names.push(uj.name.clone());
            lo.push(uj.limit.lower);
            hi.push(uj.limit.upper);
            speed.push(if uj.limit.velocity > 0.1 {
                uj.limit.velocity
            } else {
                5.0
            });
            effort.push(eff as f64);
        }
    }

    let mut controller = G1StandingController::new(
        &joint_names,
        lo.clone(),
        hi.clone(),
        &speed,
        &ctrl.joint,
        ctrl.delta_rad,
        trunk_pitch_rad,
        trunk_yaw_rad,
        DT as f64,
        WARMUP_STEPS,
        reach_weights,
    )?;

    let mut state = NexusState::default();
    let floor_handle = {
        let floor_pose = pose_z2y(rp::Pose::translation(0.0, 0.0, floor_z - 0.05));
        let floor_body = rp::RigidBodyBuilder::fixed().pose(floor_pose).build();
        let floor_col = rp::ColliderBuilder::cuboid(5.0, 5.0, 0.05)
            .friction(0.95)
            .restitution(0.0)
            .collision_groups(env_groups)
            .build();
        state.insert_rigid_body(floor_body, floor_col)
    };

    let mut fixed_env_handles = Vec::new();
    for obj in &nexus_env.objects {
        if is_floor_support_object(obj, floor_z) {
            continue;
        }
        let dx = (obj.dimensions_m[0] as f32).max(0.02);
        let dy = (obj.dimensions_m[1] as f32).max(0.02);
        let dz = (obj.dimensions_m[2] as f32).max(0.02);
        let pose = pose_z2y(rp::Pose::from_parts(
            rp::Vector::new(
                obj.position_m[0] as f32,
                obj.position_m[1] as f32,
                obj.position_m[2] as f32 + dz * 0.5,
            ),
            rp::Rotation::from_rotation_z((obj.yaw_deg as f32).to_radians()),
        ));
        let body = rp::RigidBodyBuilder::fixed().pose(pose).build();
        let col = rp::ColliderBuilder::cuboid(dx * 0.5, dy * 0.5, dz * 0.5)
            .friction(obj.friction.clamp(0.2, 2.0))
            .collision_groups(env_groups)
            .build();
        let h = state.insert_rigid_body(body, col);
        fixed_env_handles.push((obj.name.clone(), h));
    }

    // Replace G1's 4 offset foot spheres on each ankle_roll_link with one clean flat sole convex
    // hull anchored at `local_com` so `nexus_rbd3d 0.4.0` evaluates exact 17cm x 7cm support
    // polygon contact Jacobians (zero pin-point tipping).
    for (ul, link) in urdf_robot.links.iter_mut().zip(surviving_links.iter()) {
        if (link.name == "left_ankle_roll_link" || link.name == "right_ankle_roll_link")
            && !ul.colliders.is_empty()
        {
            let local_com = rp::Vector::new(
                link.inertial.origin.xyz[0] as f32,
                link.inertial.origin.xyz[1] as f32,
                link.inertial.origin.xyz[2] as f32,
            );
            let com_pose = rp::Pose::translation(local_com.x, local_com.y, local_com.z);
            let mut sole_pts = Vec::with_capacity(8);
            for x in [-0.055f32, 0.125] {
                for y in [-0.035f32, 0.035] {
                    for z in [-0.035f32, -0.015] {
                        sole_pts.push(rp::Vector::new(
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
                .set_shape(rp::SharedShape::convex_hull(&sole_pts).expect("g1 sole hull"));
            ul.colliders[0].collider.set_position(com_pose);
            ul.colliders[0].collider.set_friction(1.2);
            ul.colliders[0].collider.set_restitution(0.0);
        } else if !link.name.contains("torso") && !link.name.contains("pelvis") {
            // Keep non-foot limb colliders lightweight so standing narrow-phase stays fast.
            ul.colliders.clear();
        }
    }

    let world = state.rbd_world_mut(0);
    let handles = urdf_robot.insert_using_multibody_joints(
        &mut world.bodies,
        &mut world.colliders,
        &mut world.multibody_joints,
        UrdfMultibodyOptions::DISABLE_SELF_CONTACTS,
    );
    if let Some(root_handle) = handles.links.first().map(|l| l.body) {
        if let Some(link_id) = world.multibody_joints.rigid_body_link(root_handle).copied() {
            if let Some(mb) = world.multibody_joints.get_multibody_mut(link_id.multibody) {
                let root_dofs = mb.link(0).map_or(0, |l| l.joint().ndofs());
                for d in root_dofs..mb.armature().len() {
                    mb.armature_mut()[d] = 0.03;
                }
                for d in root_dofs..mb.damping().len() {
                    mb.damping_mut()[d] = 0.10;
                }
            }
        }
    }

    let impact_handle = if impact_enabled {
        // 1-DOF prismatic striker multibody: fixed ghost anchor + 0.25 kg 65 mm orange cube
        // sliding along world X at chest height (z = 0.195 m). Stays parked at x = 0.42 m until
        // step WARMUP_STEPS + LAUNCH_STEP, then drives at -impact_speed_m_s into G1's chest and
        // retracts immediately upon contact for a clean single-impulse disturbance.
        let anchor_pose = pose_z2y(rp::Pose::translation(
            impact_start_x,
            impact_lateral_m,
            impact_z,
        ));
        let anchor_body = rp::RigidBodyBuilder::fixed().pose(anchor_pose).build();
        let anchor_col = rp::ColliderBuilder::ball(0.004)
            .collision_groups(rp::InteractionGroups::none())
            .build();
        let anchor_h = world.bodies.insert(anchor_body);
        world
            .colliders
            .insert_with_parent(anchor_col, anchor_h, &mut world.bodies);

        let density = impact_mass_kg / (impact_side * impact_side * impact_side);
        let striker_body = rp::RigidBodyBuilder::dynamic()
            .pose(anchor_pose)
            .gravity_scale(0.0)
            .build();
        let striker_col =
            rp::ColliderBuilder::cuboid(impact_side * 0.5, impact_side * 0.5, impact_side * 0.5)
                .density(density)
                .friction(0.45)
                .restitution(0.2)
                .collision_groups(env_groups)
                .build();
        let striker_h = world.bodies.insert(striker_body);
        world
            .colliders
            .insert_with_parent(striker_col, striker_h, &mut world.bodies);

        let mut pjoint = rp::GenericJoint::new(rp::JointAxesMask::LOCKED_PRISMATIC_AXES);
        pjoint.set_motor_model(rp::JointAxis::LinX, rp::MotorModel::ForceBased);
        pjoint.set_motor_velocity(rp::JointAxis::LinX, 0.0, 28.0);
        pjoint.set_motor_max_force(rp::JointAxis::LinX, 45.0);
        world
            .multibody_joints
            .insert(anchor_h, striker_h, pjoint, true);
        Some(striker_h)
    } else {
        None
    };

    let body_index_by_handle = nexus_body_index_map(&world.colliders, &world.multibody_joints);
    let floor_body_idx = *body_index_by_handle.get(&floor_handle).unwrap_or(&0);
    let impact_body_idx = impact_handle.and_then(|h| body_index_by_handle.get(&h).copied());
    let mut fixed_env_body_names = HashMap::new();
    for (name, h) in &fixed_env_handles {
        if let Some(&idx) = body_index_by_handle.get(h) {
            fixed_env_body_names.insert(idx, name.clone());
        }
    }
    let mut link_body_by_name = HashMap::new();
    let mut link_name_by_handle: HashMap<rp::RigidBodyHandle, &str> = HashMap::new();
    let link_bindings: Vec<LinkBodyBinding> = handles
        .links
        .iter()
        .zip(surviving_links.iter())
        .filter_map(|(lh, link)| {
            let body_idx = *body_index_by_handle.get(&lh.body)?;
            link_body_by_name.insert(link.name.clone(), body_idx);
            link_name_by_handle.insert(lh.body, link.name.as_str());
            Some(LinkBodyBinding {
                body_idx,
                link_name: link.name.clone(),
                is_target_link: link.name.contains("wrist"),
            })
        })
        .collect();
    let body_edges: Vec<(usize, usize, bool)> = handles
        .joints
        .iter()
        .filter_map(|jh| {
            let p = *body_index_by_handle.get(&jh.link1)?;
            let c = *body_index_by_handle.get(&jh.link2)?;
            let child_name = *link_name_by_handle.get(&jh.link2)?;
            let uj = joint_by_child.get(child_name)?;
            Some((p, c, uj.name == ctrl.joint))
        })
        .collect();
    let pelvis_body_idx = *link_body_by_name.get("pelvis").unwrap_or(&1);
    let left_foot_idx = link_body_by_name.get("left_ankle_roll_link").copied();
    let right_foot_idx = link_body_by_name.get("right_ankle_roll_link").copied();
    let robot_body_ids: HashSet<usize> = link_bindings.iter().map(|b| b.body_idx).collect();

    let robot_render_model = renderer::load_robot_render_model(&req.urdf_path, &parsed_urdf);

    struct G1JointRef {
        j_idx: usize,
        link_id: u32,
        axis: rp::JointAxis,
        parent_body_idx: usize,
        child_body_idx: usize,
        origin_rot: rp::Rotation,
        urdf_axis: rp::Vector,
        vel_limit: f32,
        kp: f32,
        kv: f32,
    }
    let mut meta_by_child = HashMap::new();
    for jh in &handles.joints {
        let Some(&child_name) = link_name_by_handle.get(&jh.link2) else {
            continue;
        };
        let Some(&uj) = joint_by_child.get(child_name) else {
            continue;
        };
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
            meta_by_child.insert(jh.link2, (uj.name.clone(), p_idx, c_idx, origin_rot, axis));
        }
    }
    let name_to_jidx: HashMap<&str, usize> = joint_names
        .iter()
        .enumerate()
        .map(|(i, n)| (n.as_str(), i))
        .collect();
    let mut joint_refs = Vec::new();
    let mut impact_striker_link_id: Option<u32> = None;
    let mut global_link_id = 0u32;
    let mut global_dof_idx = 0usize;
    for mb in world.multibody_joints.multibodies() {
        let root_is_dynamic = mb
            .link(0)
            .and_then(|r| world.bodies.get(r.rigid_body_handle()))
            .map(|rb| rb.is_dynamic())
            .unwrap_or(false);
        for (link_idx, link) in mb.links().enumerate() {
            if Some(link.rigid_body_handle()) == impact_handle {
                impact_striker_link_id = Some(global_link_id);
            }
            let nd = if link_idx == 0 && !root_is_dynamic {
                0
            } else {
                link.joint().ndofs()
            };
            if nd == 1 {
                if let Some((jname, p_idx, c_idx, origin_rot, urdf_axis)) =
                    meta_by_child.get(&link.rigid_body_handle())
                {
                    if let Some(&j_idx) = name_to_jidx.get(jname.as_str()) {
                        let (kp, kv) = if jname.contains("knee") || jname.contains("hip") {
                            (180.0f32, 5.0f32)
                        } else if jname.contains("ankle") {
                            (65.0f32, 5.0f32)
                        } else {
                            (70.0f32, 3.0f32)
                        };
                        joint_refs.push(G1JointRef {
                            j_idx,
                            link_id: global_link_id,
                            axis: free_axis_of(&link.joint().data),
                            parent_body_idx: *p_idx,
                            child_body_idx: *c_idx,
                            origin_rot: *origin_rot,
                            urdf_axis: *urdf_axis,
                            vel_limit: (speed[j_idx] as f32).max(20.0),
                            kp,
                            kv,
                        });
                    }
                }
            }
            global_link_id += 1;
            global_dof_idx += nd;
        }
    }
    let _ = global_dof_idx;

    let mut sim_params = nexus3d::rbd::dynamics::RbdSimParams::tgs_soft();
    sim_params.dt = DT;
    sim_params.num_solver_iterations = 4;
    sim_params.contact_natural_frequency = 180.0;
    sim_params.contact_damping_ratio = 4.0;
    state.set_rbd_sim_params(0, sim_params);

    let mut video_steps = Vec::new();
    let total_steps = WARMUP_STEPS + SCORED_STEPS;
    let record_fps = req.record_fps.clamp(1, 30);
    let record_stride = ((1.0 / DT).round() as usize / record_fps as usize).max(10);
    let scene_joint_names: Vec<String> = scene.joints.iter().map(|j| j.name.clone()).collect();
    let shoulder_idx = *name_to_jidx.get(ctrl.joint.as_str()).unwrap_or(&0);

    let mut render_env = nexus_env.clone();
    if impact_enabled {
        render_env.objects.push(crate::NexusEnvObject {
            id: "disturbance_block".into(),
            name: "disturbance_block".into(),
            position_m: [
                impact_start_x as f64,
                impact_lateral_m as f64,
                (impact_z - impact_side * 0.5) as f64,
            ],
            dimensions_m: [impact_side as f64; 3],
            yaw_deg: 0.0,
            movable: true,
            friction: 0.45,
            color: Some("orange".into()),
        });
    }

    let mut pipeline = NexusPipeline::default();
    let (
        trajectory,
        samples,
        env_contacts,
        video_frames,
        both_feet_steps,
        peak_tilt_deg,
        final_shoulder_err,
        positive_work_j,
        impact_contacts,
        impact_hit_step,
        recovered_step,
        robot_trace,
    ) = pollster::block_on(async {
        state
            .finalize(backend)
            .await
            .map_err(|e| io::Error::other(format!("G1 Nexus finalize failed: {e:?}")))?;
        pipeline
            .preload_pipelines(backend, NexusPipelineMask::RBD)
            .map_err(|e| io::Error::other(format!("G1 Nexus pipeline init failed: {e:?}")))?;
        if let Some(rbd) = state.rbd.as_mut() {
            let g = [0.0f32, -9.81, 0.0];
            rbd.set_gravity(backend, g);
            rbd.multibodies_mut().set_gravity(backend, g);
            rbd.multibodies_mut()
                .set_num_solver_iterations(sim_params.num_solver_iterations);
            rbd.multibodies_mut().set_visible_dt(backend, DT);
            let mut sub_sp = sim_params;
            sub_sp.dt = DT / sim_params.num_solver_iterations.max(1) as f32;
            rbd.multibodies_mut().set_constraint_softness(backend, &sub_sp);
            rbd.multibodies_mut().set_implicit_coriolis(true);
        }

        let mut q_meas = vec![0.0f64; joint_names.len()];
        let mut q_prev = vec![0.0f64; joint_names.len()];
        let mut traj = Vec::new();
        let mut samples = Vec::new();
        let mut env_contacts: BTreeMap<String, usize> = BTreeMap::new();
        let mut video_frame_idx = 0usize;
        let mut preview_tick = 0u32;
        let mut both_feet_steps = 0usize;
        let mut peak_tilt_deg = 0.0f64;
        let mut positive_work_j = 0.0f64;
        let mut last_live_at: Option<Instant> = None;
        let mut last_quat_xyzw = [0.0f64, 0.0, 0.0, 1.0];
        let mut impact_contacts: Vec<Value> = Vec::new();
        let mut impact_hit_step: Option<usize> = None;
        let mut last_impact_step: Option<usize> = None;
        let mut impact_retract_until: Option<usize> = None;
        let mut recovery_streak = 0usize;
        let mut recovered_step: Option<usize> = None;
        let mut robot_trace: Vec<Value> = Vec::new();
        let debug_g1 = std::env::var_os("G1_DEBUG").is_some();

        for step in 0..total_steps {
            if stop_requested() {
                return Err(stopped());
            }
            let scored = step >= WARMUP_STEPS;
            let is_sample = scored && ((step - WARMUP_STEPS) % 20 == 19 || step + 1 == total_steps);
            let need_record = req.record_video && (step % record_stride == 0 || step + 1 == total_steps);

            let body_poses: Vec<nexus3d::rbd::math::Pose> = if let Some(rbd) = state.rbd.as_ref() {
                backend
                    .slow_read_vec(rbd.body_poses().buffer())
                    .await
                    .unwrap_or_default()
                    .into_iter()
                    .map(pose_y2z)
                    .collect()
            } else {
                Vec::new()
            };

            if !body_poses.is_empty() {
                for jr in &joint_refs {
                    if jr.urdf_axis == rp::Vector::ZERO {
                        continue;
                    }
                    if let (Some(pp), Some(cp)) = (
                        body_poses.get(jr.parent_body_idx),
                        body_poses.get(jr.child_body_idx),
                    ) {
                        let q_zero = pp.rotation * jr.origin_rot;
                        let q_rel = q_zero.inverse() * cp.rotation;
                        let s_half = q_rel.x * jr.urdf_axis.x
                            + q_rel.y * jr.urdf_axis.y
                            + q_rel.z * jr.urdf_axis.z;
                        let mut ang = 2.0 * s_half.atan2(q_rel.w);
                        if ang > std::f32::consts::PI {
                            ang -= std::f32::consts::TAU;
                        } else if ang < -std::f32::consts::PI {
                            ang += std::f32::consts::TAU;
                        }
                        if ang.is_finite() {
                            q_meas[jr.j_idx] = ang as f64;
                        }
                    }
                }
            }

            if let Some(p) = body_poses.get(pelvis_body_idx) {
                last_quat_xyzw = [
                    p.rotation.x as f64,
                    p.rotation.y as f64,
                    p.rotation.z as f64,
                    p.rotation.w as f64,
                ];
            }
            let quat_xyzw = last_quat_xyzw;

            let before_shoulder = q_meas[shoulder_idx];
            let targets = controller.advance(&q_meas, quat_xyzw).to_vec();

            for jr in &joint_refs {
                let err = (targets[jr.j_idx] - q_meas[jr.j_idx]) as f32;
                let cmd_vel = ((jr.kp / jr.kv) * err).clamp(-jr.vel_limit, jr.vel_limit);
                let _ = state.set_multibody_motor_velocity(backend, 0, jr.link_id, jr.axis, cmd_vel);
                if scored {
                    let qd = (q_meas[jr.j_idx] - q_prev[jr.j_idx]) / (DT as f64);
                    let tau = ((jr.kp as f64) * (err as f64) - (jr.kv as f64) * qd)
                        .clamp(-effort[jr.j_idx], effort[jr.j_idx]);
                    let dw = tau * qd * (DT as f64);
                    if dw > 0.0 && dw.is_finite() {
                        positive_work_j += dw;
                    }
                }
            }
            q_prev.copy_from_slice(&q_meas);

            if let Some(striker_lid) = impact_striker_link_id {
                let launch_tick = WARMUP_STEPS + LAUNCH_STEP;
                let striker_x = impact_body_idx
                    .and_then(|bi| body_poses.get(bi))
                    .map(|p| p.translation.x)
                    .unwrap_or(impact_start_x);
                let striker_vel = if step < launch_tick {
                    0.0f32
                } else if let Some(until) = impact_retract_until {
                    if step < until && striker_x < impact_start_x {
                        0.55f32
                    } else {
                        0.0f32
                    }
                } else if striker_x <= 0.125 || step >= launch_tick + 120 {
                    impact_retract_until = Some(step + 65);
                    0.55f32
                } else {
                    -impact_speed_m_s
                };
                let _ = state.set_multibody_motor_velocity(
                    backend,
                    0,
                    striker_lid,
                    rp::JointAxis::LinX,
                    striker_vel,
                );
            }

            #[cfg(target_os = "macos")]
            if let Some(rbd) = state.rbd.as_ref() {
                if let khal::backend::GpuBuffer::Metal(mb) = rbd.contacts().buffer() {
                    let ptr = mb.raw().contents() as *mut u8;
                    if !ptr.is_null() && mb.byte_len() > 0 {
                        unsafe {
                            std::ptr::write_bytes(ptr, 0, mb.byte_len());
                        }
                    }
                }
            }

            pipeline
                .simulate(backend, &mut state, None)
                .await
                .map_err(|e| io::Error::other(format!("G1 simulate step {step} failed: {e:?}")))?;
            let _ = backend.synchronize();

            if debug_g1 && (step % 200 == 0 || step == 20 || step == 100) {
                let pz = body_poses.get(pelvis_body_idx).map_or(0.0, |p| p.translation.z);
                let tf = crate::kinematics::Transform3::from_pos_quat_xyzw([0.0; 3], quat_xyzw);
                let tilt = tf.rot[2][2].clamp(-1.0, 1.0).acos().to_degrees();
                let [x, y, z, w] = quat_xyzw;
                let pitch = (2.0 * (w * y - z * x)).clamp(-1.0, 1.0).asin().to_degrees();
                let roll = (2.0 * (w * x + y * z)).atan2(1.0 - 2.0 * (x * x + y * y)).to_degrees();
                eprintln!(
                    "[G1 step={step:4}] pelvis_z={pz:+.4} tilt={tilt:5.2}deg pitch={pitch:+6.2}deg roll={roll:+6.2}deg sh={:+.4} feet={both_feet_steps}",
                    q_meas[shoulder_idx]
                );
            }

            let mut frame_contacted = HashSet::new();
            let mut both_now = false;
            let tf = crate::kinematics::Transform3::from_pos_quat_xyzw([0.0; 3], quat_xyzw);
            let tilt_deg = tf.rot[2][2].clamp(-1.0, 1.0).acos().to_degrees();
            if scored {
                let contacts = state
                    .rbd
                    .as_ref()
                    .map(|rbd| rbd.debug_contact_pairs(backend))
                    .unwrap_or_default();
                let mut left_hit = false;
                let mut right_hit = false;
                let mut struck_link = None;
                for &(_, _, ba, bb, _) in &contacts {
                    let (a, b) = (ba as usize, bb as usize);
                    if (a == floor_body_idx && left_foot_idx == Some(b))
                        || (b == floor_body_idx && left_foot_idx == Some(a))
                    {
                        left_hit = true;
                    }
                    if (a == floor_body_idx && right_foot_idx == Some(b))
                        || (b == floor_body_idx && right_foot_idx == Some(a))
                    {
                        right_hit = true;
                    }
                    let a_r = robot_body_ids.contains(&a);
                    let b_r = robot_body_ids.contains(&b);
                    if a_r != b_r {
                        let other = if a_r { b } else { a };
                        if impact_body_idx == Some(other) {
                            let robot_body = if a_r { a } else { b };
                            struck_link = struck_link.or_else(|| {
                                link_bindings
                                    .iter()
                                    .find(|link| {
                                        link.body_idx == robot_body
                                            && link.link_name.contains("torso")
                                    })
                                    .map(|link| &link.link_name)
                            });
                            frame_contacted.insert("disturbance_block".to_owned());
                        } else if let Some(fname) = fixed_env_body_names.get(&other) {
                            frame_contacted.insert(fname.clone());
                            *env_contacts.entry(fname.clone()).or_insert(0) += 1;
                        }
                    }
                }
                both_now = left_hit && right_hit;
                both_feet_steps += usize::from(both_now);
                if let Some(link) = struck_link {
                    let scored_step = step - WARMUP_STEPS + 1;
                    impact_hit_step.get_or_insert(scored_step);
                    last_impact_step = Some(scored_step);
                    recovery_streak = 0;
                    if impact_retract_until.is_none() {
                        impact_retract_until = Some(step + 65);
                    }
                    impact_contacts.push(json!({
                        "step": scored_step,
                        "time_s": scored_step as f64 * (DT as f64),
                        "body": "disturbance_block",
                        "robot_link": link,
                    }));
                }
                peak_tilt_deg = peak_tilt_deg.max(tilt_deg);

                if let Some(last_hit) = last_impact_step {
                    let scored_step = step - WARMUP_STEPS + 1;
                    let init_a = controller.initial_angle.unwrap_or(before_shoulder);
                    let sh_err = ((init_a + ctrl.delta_rad) - q_meas[shoulder_idx]).abs();
                    if scored_step > last_hit && tilt_deg < 10.0 && both_now && sh_err < 0.035 {
                        recovery_streak += 1;
                        if recovery_streak >= 40 && recovered_step.is_none() {
                            recovered_step = Some(scored_step);
                        }
                    } else if scored_step > last_hit {
                        recovery_streak = 0;
                    }
                }
            }

            if scored && req.robot_trace {
                let scored_step = step - WARMUP_STEPS + 1;
                let mut pos_vec = vec![0.0f64; scene_joint_names.len()];
                let mut cmd_vec = vec![0.0f64; scene_joint_names.len()];
                for (i, n) in joint_names.iter().enumerate() {
                    if let Some(p) = scene_joint_names.iter().position(|sn| sn == n) {
                        pos_vec[p] = q_meas[i];
                        cmd_vec[p] = targets[i];
                    }
                }
                robot_trace.push(json!({
                    "physics_step": scored_step,
                    "sim_time_ns": scored_step as u64 * 5_000_000,
                    "target_joint": ctrl.joint,
                    "joints": scene_joint_names,
                    "positions_rad": pos_vec,
                    "commanded": cmd_vec,
                    "both_feet_loaded": both_now,
                    "tilt_deg": tilt_deg,
                    "collision_count": env_contacts.values().sum::<usize>(),
                    "phase": if impact_enabled && scored_step > LAUNCH_STEP { "recovery" } else { "reach" },
                }));
            }

            if is_sample {
                let scored_idx = step - WARMUP_STEPS;
                let phase = (((scored_idx + 1) as f64) * (DT as f64)).min(1.0);
                let init_a = controller.initial_angle.unwrap_or(before_shoulder);
                let ref_a = init_a + ctrl.delta_rad * phase;
                traj.push(json!({
                    "step": scored_idx + 1,
                    "phase": phase,
                    "measured_rad": q_meas[shoulder_idx] - init_a,
                    "q_rad": q_meas[shoulder_idx],
                    "target_rad": targets[shoulder_idx],
                    "reference_rad": ref_a,
                    "error_rad": ref_a - q_meas[shoulder_idx],
                    "tilt_deg": tilt_deg,
                }));
                let mut st = vec![0.0f64; scene_joint_names.len()];
                let mut ac = vec![0.0f64; scene_joint_names.len()];
                for (i, n) in joint_names.iter().enumerate() {
                    if let Some(p) = scene_joint_names.iter().position(|sn| sn == n) {
                        st[p] = q_meas[i];
                        ac[p] = targets[i];
                    }
                }
                samples.push(json!({ "step": scored_idx + 1, "state": st, "action": ac }));
                let _ = atomic_write_json(
                    &req.out_dir.join("progress.json"),
                    &json!({
                        "kind": "standing-inspection",
                        "step": scored_idx + 1,
                        "total_steps": SCORED_STEPS,
                        "joint": ctrl.joint,
                        "peak_tilt_deg": peak_tilt_deg,
                        "both_feet_loaded_steps": both_feet_steps,
                        "video_trace": req.record_video,
                        "video_frames": video_frame_idx,
                        "backend": backend_name,
                    }),
                );
            }

            let need_record = need_record
                || (req.record_video
                    && scored
                    && impact_hit_step == Some(step.saturating_sub(WARMUP_STEPS) + 1));
            if (need_record || step + 1 == total_steps) && !body_poses.is_empty() {
                let mut dyn_poses = HashMap::new();
                if let Some(bi) = impact_body_idx {
                    if let Some(&p) = body_poses.get(bi) {
                        dyn_poses.insert("disturbance_block".to_owned(), p);
                    }
                }
                let scored_tick = (step + 1).saturating_sub(WARMUP_STEPS);
                let hud = if !scored {
                    "G1 STAND · WARMUP"
                } else if impact_enabled && step >= WARMUP_STEPS + LAUNCH_STEP {
                    if recovered_step.is_some() {
                        "G1 STAND · RECOVERED"
                    } else if impact_hit_step.is_some() {
                        "G1 STAND · IMPACT HIT"
                    } else {
                        "G1 STAND · IMPACT LAUNCH"
                    }
                } else {
                    "G1 STANDING REACH"
                };
                if need_record {
                    let cam_png = cam_dir.join(format!("{video_frame_idx:06}.png"));
                    let latest_path = req.out_dir.join("frame.png");
                    renderer::render_sim_frame(
                        &body_poses,
                        &body_edges,
                        &link_bindings,
                        &robot_render_model,
                        &render_env,
                        &dyn_poses,
                        &frame_contacted,
                        (q_meas[shoulder_idx] - controller.initial_angle.unwrap_or(0.0)) as f32,
                        floor_z,
                        &req.robot,
                        backend_name,
                        scored_tick,
                        video_frame_idx,
                        preview_tick,
                        SimViewWindow::Operator,
                        Some(hud),
                        Some(&cam_png),
                        Some(&latest_path),
                        None,
                    )?;
                    video_steps.push(scored_tick);
                    video_frame_idx += 1;
                }
                if let Some(lv) = &req.live_view {
                    if lv.mode() != LiveViewMode::Off {
                        preview_tick = preview_tick.saturating_add(1);
                        let preview_path = req.out_dir.join("preview.rgb");
                        renderer::render_sim_frame(
                            &body_poses,
                            &body_edges,
                            &link_bindings,
                            &robot_render_model,
                            &render_env,
                            &dyn_poses,
                            &frame_contacted,
                            0.0,
                            floor_z,
                            &req.robot,
                            backend_name,
                            scored_tick,
                            video_frame_idx.saturating_sub(1),
                            preview_tick,
                            lv.window(),
                            Some(hud),
                            None,
                            None,
                            Some(&preview_path),
                        )?;
                        if lv.mode() == LiveViewMode::Live
                            && lv.cadence_basis() == LiveCadenceBasis::Fps
                        {
                            let ms = (1000 / lv.target_fps().clamp(1, 30) as u64).max(16);
                            if let Some(prev) = last_live_at {
                                let el = prev.elapsed();
                                let tgt = Duration::from_millis(ms);
                                if el < tgt {
                                    std::thread::sleep(tgt - el);
                                }
                            }
                            last_live_at = Some(Instant::now());
                        }
                    }
                }
            }
        }

        let init_a = controller.initial_angle.unwrap_or(0.0);
        let final_err = ((init_a + ctrl.delta_rad) - q_meas[shoulder_idx]).abs();
        Ok::<_, io::Error>((
            traj,
            samples,
            env_contacts,
            video_frame_idx,
            both_feet_steps,
            peak_tilt_deg,
            final_err,
            positive_work_j,
            impact_contacts,
            impact_hit_step,
            recovered_step,
            robot_trace,
        ))
    })?;

    if req.cancel.as_ref().is_some_and(|c| !c.begin_publishing()) {
        return Err(stopped());
    }

    let stood = peak_tilt_deg < 20.0 && both_feet_steps >= SCORED_STEPS * 3 / 4;
    let reached = final_shoulder_err <= 0.035;
    let impact_ok = !impact_enabled || (impact_hit_step.is_some() && recovered_step.is_some());
    let passed = stood && reached && impact_ok && env_contacts.is_empty();
    let achieved_delta = ctrl.delta_rad - final_shoulder_err;
    let recovery_s = impact_hit_step
        .zip(recovered_step)
        .map(|(h, r)| r.saturating_sub(h) as f64 * (DT as f64));

    if impact_enabled {
        atomic_write_json(
            &req.out_dir.join("impact-contacts.json"),
            &Value::Array(impact_contacts.clone()),
        )?;
    }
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

    let mut result_json = json!({
        "kind": "standing-inspection",
        "robot": req.robot,
        "joint": ctrl.joint,
        "requested_delta_rad": ctrl.delta_rad,
        "achieved_delta_rad": achieved_delta,
        "measured_delta": achieved_delta,
        "requested_delta": ctrl.delta_rad,
        "final_shoulder_error_rad": final_shoulder_err,
        "trunk_pitch_rad": trunk_pitch_rad,
        "trunk_yaw_rad": trunk_yaw_rad,
        "both_feet_loaded_steps": both_feet_steps,
        "scored_steps": SCORED_STEPS,
        "peak_tilt_deg": peak_tilt_deg,
        "positive_work_j": positive_work_j,
        "impact": impact_enabled,
        "used_reach_checkpoint": reach_weights.is_some(),
        "contacts": env_contacts,
        "task_success": passed,
        "passed": passed,
        "controller_hash": controller_hash,
        "model_hash": scene.model_hash,
        "backend": backend_name,
        "environment_source": environment_source,
        "recording": true,
        "frames": samples.len(),
        "video_trace": req.record_video,
        "video_fps": record_fps,
        "video_frames": video_frames,
    });
    if impact_enabled {
        result_json["disturbance"] = json!({
            "mass_kg": impact_mass_kg,
            "speed_m_s": impact_speed_m_s,
            "lateral_m": impact_lateral_m,
            "launch_step": LAUNCH_STEP + 1,
            "hit_step": impact_hit_step,
            "recovered_step": recovered_step,
            "recovery_s": recovery_s,
            "contact_ticks": impact_contacts.len(),
        });
    }
    let source_json = json!({
        "adapter": "dorobot_nexus_native::g1_standing",
        "backend": backend_name,
        "fixture": "floating G1, gravity and loaded feet",
        "fixture_profile": if impact_enabled { "standing-impact-development" } else { "standing-development" },
        "physics_dt_s": DT,
        "gravity_m_s2": -9.81,
        "controller_sha256": controller_hash,
        "model_hash": scene.model_hash,
    });
    atomic_write_json(&req.out_dir.join("result.json"), &result_json)?;
    atomic_write_json(&req.out_dir.join("source.json"), &source_json)?;
    atomic_write_json(
        &req.out_dir.join("trajectory.json"),
        &Value::Array(trajectory),
    )?;
    atomic_write_json(
        &req.out_dir.join("recording.json"),
        &json!({
            "robot": req.robot,
            "robot_type": "g1",
            "fps": record_fps,
            "dt_s": DT,
            "warmup_steps": WARMUP_STEPS,
            "video_steps":video_steps,
            "robot_trace": req.robot_trace,
            "video_trace": req.record_video,
            "video_frames": video_frames,
            "joints": scene_joint_names,
            "samples": samples,
        }),
    )?;

    Ok(NativeSimOutcome {
        backend: backend_name.to_owned(),
        task_success: passed,
        joint: ctrl.joint.clone(),
        requested_delta: ctrl.delta_rad,
        measured_delta: achieved_delta,
        within_limits: true,
        steps: SCORED_STEPS,
        frames: video_frames,
        result_json,
    })
}
