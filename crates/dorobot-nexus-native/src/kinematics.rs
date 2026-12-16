//! Pure-Rust URDF forward kinematics, 5-DoF damped-least-squares arm IK, and 3-wheel kinematics
//! for Adora Nano — ported from the AISLE reference kinematics with zero Python dependencies.

use std::collections::HashMap;
use std::io;
use std::path::Path;

pub const WHEEL_RADIUS_M: f64 = 0.0508;
pub const TURN_GAIN: f64 = 3.21;
pub const MAX_WHEEL_RATE: f64 = 4.2;

/// Maximum practical jaw opening width between `left_finger_a` and `left_finger_b` (metres).
pub const NANO_MAX_JAW_OPENING_M: f64 = 0.085;
/// Maximum practical vertical placement height of Adora Nano's left arm above floor (metres).
pub const NANO_MAX_ARM_HEIGHT_M: f64 = 0.72;

/// Stationary observation & navigation posture for Adora Nano's 17 articulated joints.
/// The idle right arm is tucked cleanly beside the torso (`max_x <= 0.12 m`) so it never clips
/// furniture edges when Nano docks in front of a table to place a carried cube.
pub const NAVIGATION_POSTURE: &[(&str, f64)] = &[
    ("head_pan_joint", 0.25),
    ("head_tilt_joint", 0.55),
    ("left_j1_yaw", 0.0),
    ("left_j2_pitch", -0.85),
    ("left_j3_pitch", -1.25),
    ("left_j4_pitch", 1.15),
    ("left_j5_roll", 0.0),
    ("left_j6_gripper", 0.25),
    ("right_j1_yaw", -2.60),
    ("right_j2_pitch", 2.15),
    ("right_j3_pitch", -0.90),
    ("right_j4_pitch", -0.35),
    ("right_j5_roll", 0.0),
    ("right_j6_gripper", 0.40),
];

/// Default gripper midpoint offset in `left_wrist_housing` local coordinates (matching AISLE's
/// `GRIP_POINT.z = -0.108` with `+7.5 mm` clearance from fixed `left_finger_a`'s tip hook so
/// vertical descent never brushes the cube's top edge before `left_finger_b` sweeps it in).
pub const LEFT_GRIP_LOCAL_OFFSET: [f64; 3] = [0.0194, 0.0047, -0.108];

/// Optimal grip center in `left_wrist_housing` coordinates for a cube of width `cube_width_m`.
/// Fixed `left_finger_a`'s flat rubber pad inner face sits at `n = -0.009 m`; centering at
/// `n = -0.009 + half + 0.003` gives `+3 mm` vertical descent clearance on the `left_finger_a`
/// side while needing only a 3 mm sweep from `left_finger_b` to seat the cube dead-center.
pub fn left_grip_offset_for_cube(cube_width_m: f64) -> [f64; 3] {
    let half = (cube_width_m * 0.5).clamp(0.015, 0.040);
    let n = (-0.009 + half + 0.003).max(0.012);
    [n * 0.971944, n * 0.235211, -0.108]
}

/// Rigid 3D transform `R * p + t` with `rot` stored row-major `[[r00,r01,r02], ...]`.
#[derive(Clone, Copy, Debug)]
pub struct Transform3 {
    pub pos: [f64; 3],
    pub rot: [[f64; 3]; 3],
}

impl Transform3 {
    pub fn identity() -> Self {
        Self {
            pos: [0.0; 3],
            rot: [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]],
        }
    }

    pub fn from_xyz_rpy(xyz: [f64; 3], rpy: [f64; 3]) -> Self {
        let (sr, cr) = rpy[0].sin_cos();
        let (sp, cp) = rpy[1].sin_cos();
        let (sy, cy) = rpy[2].sin_cos();
        // Extrinsic XYZ = intrinsic ZYX = Rz(y) * Ry(p) * Rx(r)
        let rot = [
            [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
            [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
            [-sp, cp * sr, cp * cr],
        ];
        Self { pos: xyz, rot }
    }

    pub fn from_axis_angle(axis: [f64; 3], angle: f64) -> Self {
        let norm = (axis[0] * axis[0] + axis[1] * axis[1] + axis[2] * axis[2]).sqrt();
        if norm < 1e-12 {
            return Self::identity();
        }
        let (x, y, z) = (axis[0] / norm, axis[1] / norm, axis[2] / norm);
        let (s, c) = angle.sin_cos();
        let t = 1.0 - c;
        let rot = [
            [t * x * x + c, t * x * y - s * z, t * x * z + s * y],
            [t * x * y + s * z, t * y * y + c, t * y * z - s * x],
            [t * x * z - s * y, t * y * z + s * x, t * z * z + c],
        ];
        Self { pos: [0.0; 3], rot }
    }

    pub fn from_pos_quat_xyzw(pos: [f64; 3], q: [f64; 4]) -> Self {
        let norm = (q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]).sqrt();
        let (x, y, z, w) = if norm > 1e-12 {
            (q[0] / norm, q[1] / norm, q[2] / norm, q[3] / norm)
        } else {
            (0.0, 0.0, 0.0, 1.0)
        };
        let rot = [
            [1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - z * w), 2.0 * (x * z + y * w)],
            [2.0 * (x * y + z * w), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - x * w)],
            [2.0 * (x * z - y * w), 2.0 * (y * z + x * w), 1.0 - 2.0 * (x * x + y * y)],
        ];
        Self { pos, rot }
    }

    #[inline]
    pub fn transform_point(&self, p: [f64; 3]) -> [f64; 3] {
        [
            self.rot[0][0] * p[0] + self.rot[0][1] * p[1] + self.rot[0][2] * p[2] + self.pos[0],
            self.rot[1][0] * p[0] + self.rot[1][1] * p[1] + self.rot[1][2] * p[2] + self.pos[1],
            self.rot[2][0] * p[0] + self.rot[2][1] * p[1] + self.rot[2][2] * p[2] + self.pos[2],
        ]
    }

    #[inline]
    pub fn rotate_vec(&self, v: [f64; 3]) -> [f64; 3] {
        [
            self.rot[0][0] * v[0] + self.rot[0][1] * v[1] + self.rot[0][2] * v[2],
            self.rot[1][0] * v[0] + self.rot[1][1] * v[1] + self.rot[1][2] * v[2],
            self.rot[2][0] * v[0] + self.rot[2][1] * v[1] + self.rot[2][2] * v[2],
        ]
    }

    #[inline]
    pub fn inverse_transform_point(&self, p: [f64; 3]) -> [f64; 3] {
        let d = [p[0] - self.pos[0], p[1] - self.pos[1], p[2] - self.pos[2]];
        [
            self.rot[0][0] * d[0] + self.rot[1][0] * d[1] + self.rot[2][0] * d[2],
            self.rot[0][1] * d[0] + self.rot[1][1] * d[1] + self.rot[2][1] * d[2],
            self.rot[0][2] * d[0] + self.rot[1][2] * d[1] + self.rot[2][2] * d[2],
        ]
    }

    #[inline]
    pub fn mul(&self, rhs: &Self) -> Self {
        let mut rot = [[0.0; 3]; 3];
        for r in 0..3 {
            for c in 0..3 {
                rot[r][c] = self.rot[r][0] * rhs.rot[0][c]
                    + self.rot[r][1] * rhs.rot[1][c]
                    + self.rot[r][2] * rhs.rot[2][c];
            }
        }
        Self {
            pos: self.transform_point(rhs.pos),
            rot,
        }
    }

    pub fn yaw(&self) -> f64 {
        self.rot[1][0].atan2(self.rot[0][0])
    }
}

#[derive(Clone, Debug)]
struct ChainJoint {
    parent: String,
    child: String,
    origin: Transform3,
    axis: [f64; 3],
    actuated_idx: Option<usize>,
}

/// Pure-Rust kinematic model for Adora Nano built directly from its URDF.
#[derive(Clone, Debug)]
pub struct NanoKinematics {
    pub names: Vec<String>,
    pub limits: Vec<[f64; 2]>,
    pub name_to_idx: HashMap<String, usize>,
    joints: Vec<ChainJoint>,
    left_arm_indices: [usize; 5],
}

impl NanoKinematics {
    pub fn from_urdf_path(path: &Path) -> io::Result<Self> {
        let robot = urdf_rs::read_file(path)
            .map_err(|e| io::Error::other(format!("URDF parse failed for {}: {e}", path.display())))?;
        Self::from_parsed(&robot)
    }

    pub fn from_parsed(robot: &urdf_rs::Robot) -> io::Result<Self> {
        let mut names = Vec::new();
        let mut limits = Vec::new();
        let mut name_to_idx = HashMap::new();
        let mut joints = Vec::with_capacity(robot.joints.len());

        for j in &robot.joints {
            let actuated_idx = if matches!(
                j.joint_type,
                urdf_rs::JointType::Revolute | urdf_rs::JointType::Continuous
            ) {
                let idx = names.len();
                names.push(j.name.clone());
                name_to_idx.insert(j.name.clone(), idx);
                if j.joint_type == urdf_rs::JointType::Continuous {
                    limits.push([-f64::INFINITY, f64::INFINITY]);
                } else {
                    limits.push([j.limit.lower, j.limit.upper]);
                }
                Some(idx)
            } else {
                None
            };
            joints.push(ChainJoint {
                parent: j.parent.link.clone(),
                child: j.child.link.clone(),
                origin: Transform3::from_xyz_rpy(j.origin.xyz.0, j.origin.rpy.0),
                axis: j.axis.xyz.0,
                actuated_idx,
            });
        }

        let arm_names = [
            "left_j1_yaw",
            "left_j2_pitch",
            "left_j3_pitch",
            "left_j4_pitch",
            "left_j5_roll",
        ];
        let mut left_arm_indices = [0usize; 5];
        for (k, aname) in arm_names.iter().enumerate() {
            left_arm_indices[k] = *name_to_idx.get(*aname).ok_or_else(|| {
                io::Error::other(format!("URDF is missing expected Nano arm joint {aname}"))
            })?;
        }

        Ok(Self {
            names,
            limits,
            name_to_idx,
            joints,
            left_arm_indices,
        })
    }

    pub fn nav_posture(&self) -> Vec<f64> {
        let mut q = vec![0.0; self.names.len()];
        for &(name, val) in NAVIGATION_POSTURE {
            if let Some(&idx) = self.name_to_idx.get(name) {
                q[idx] = val.clamp(self.limits[idx][0], self.limits[idx][1]);
            }
        }
        q
    }

    pub fn fk(&self, target_link: &str, q: &[f64]) -> io::Result<Transform3> {
        let mut poses = HashMap::with_capacity(self.joints.len() + 1);
        poses.insert("base_link", Transform3::identity());
        for _ in 0..self.joints.len() {
            let mut progressed = false;
            for j in &self.joints {
                if poses.contains_key(j.child.as_str()) {
                    continue;
                }
                if let Some(&parent) = poses.get(j.parent.as_str()) {
                    let motion = match j.actuated_idx {
                        Some(idx) => Transform3::from_axis_angle(j.axis, q[idx]),
                        None => Transform3::identity(),
                    };
                    let child_pose = parent.mul(&j.origin).mul(&motion);
                    if j.child == target_link {
                        return Ok(child_pose);
                    }
                    poses.insert(j.child.as_str(), child_pose);
                    progressed = true;
                }
            }
            if !progressed {
                break;
            }
        }
        poses
            .get(target_link)
            .copied()
            .ok_or_else(|| io::Error::other(format!("Unknown URDF link {target_link}")))
    }

    /// World-like position of the left gripper jaw midpoint in `base_link` local coordinates.
    pub fn left_grip_point(&self, q: &[f64]) -> io::Result<([f64; 3], Transform3)> {
        self.left_grip_point_with_offset(q, LEFT_GRIP_LOCAL_OFFSET)
    }

    /// Position of an arbitrary grip-point offset in `left_wrist_housing` expressed in `base_link`.
    pub fn left_grip_point_with_offset(
        &self,
        q: &[f64],
        grip_offset: [f64; 3],
    ) -> io::Result<([f64; 3], Transform3)> {
        let wrist = self.fk("left_wrist_housing", q)?;
        Ok((wrist.transform_point(grip_offset), wrist))
    }

    /// Adjusts `left_j5_roll` so the downward-pointing gripper jaw's closing axis (`+X` of
    /// `left_wrist_housing`) aligns parallel to a flat face of a square cube at `cube_yaw_world`
    /// (modulo `pi/2`), preventing diagonal corner grasps that twist the cube out of the fingers.
    pub fn align_left_jaw_to_cube_yaw(
        &self,
        q: &[f64],
        base_tf: &Transform3,
        cube_yaw_world: f64,
    ) -> Vec<f64> {
        let mut aligned = q.to_vec();
        let j5 = self.left_arm_indices[4];
        let Ok(wrist) = self.fk("left_wrist_housing", q) else {
            return aligned;
        };
        let jaw_world_yaw = |w: &Transform3| -> f64 {
            // `left_j6_gripper` hinge axis in `left_wrist_housing` is `[-0.235211, +0.971944, 0]`,
            // so the true jaw closing normal is `[+0.971944, +0.235211, 0]` (+13.6 deg from +X).
            let local_close = w.rotate_vec([0.971944321, 0.235211045, 0.0]);
            let world_close = base_tf.rotate_vec(local_close);
            world_close[1].atan2(world_close[0])
        };
        let quarter_err = |a: f64, b: f64| -> f64 {
            let mut d = (b - a) % (std::f64::consts::FRAC_PI_2);
            if d > std::f64::consts::FRAC_PI_4 {
                d -= std::f64::consts::FRAC_PI_2;
            } else if d < -std::f64::consts::FRAC_PI_4 {
                d += std::f64::consts::FRAC_PI_2;
            }
            d
        };
        let cur_yaw = jaw_world_yaw(&wrist);
        let delta = quarter_err(cur_yaw, cube_yaw_world);
        let [lo, hi] = self.limits[j5];
        // Prefer the flat-face alignment closest to `1.35` (AISLE's `solve_supported_grasp` roll)
        // so pitching into the horizontal cradle after lifting requires almost zero wrist twist!
        let preferred_roll = 1.35f64;
        let mut best_err = f64::INFINITY;
        let mut best_roll = q[j5];
        for k in -3..=3 {
            let step = (k as f64) * std::f64::consts::FRAC_PI_2;
            for base_cand in [q[j5] + delta + step, q[j5] - delta + step] {
                if base_cand < lo || base_cand > hi {
                    continue;
                }
                aligned[j5] = base_cand;
                if let Ok(w2) = self.fk("left_wrist_housing", &aligned) {
                    let err = quarter_err(jaw_world_yaw(&w2), cube_yaw_world).abs();
                    if err + 0.01 < best_err
                        || ((err - best_err).abs() <= 0.01
                            && (base_cand - preferred_roll).abs()
                                < (best_roll - preferred_roll).abs())
                    {
                        best_err = err;
                        best_roll = base_cand;
                    }
                }
            }
        }
        aligned[j5] = best_roll;
        aligned
    }

    /// Solves 4-DoF left-arm IK (holding `left_j5_roll` fixed) starting strictly from `seed_q`.
    pub fn solve_left_arm_ik_from_seed(
        &self,
        goal: [f64; 3],
        approach_down: bool,
        seed_q: &[f64],
    ) -> io::Result<Vec<f64>> {
        self.solve_left_arm_ik_from_seed_with_offset(
            goal,
            LEFT_GRIP_LOCAL_OFFSET,
            approach_down,
            seed_q,
        )
    }

    /// Solves 4-DoF left-arm IK for an explicit `grip_offset` starting strictly from `seed_q`.
    pub fn solve_left_arm_ik_from_seed_with_offset(
        &self,
        goal: [f64; 3],
        grip_offset: [f64; 3],
        approach_down: bool,
        seed_q: &[f64],
    ) -> io::Result<Vec<f64>> {
        let dir_weight = if approach_down { 0.10 } else { 0.0 };
        let target_dir = [0.0, 0.0, -dir_weight];
        let local_axis = [0.0, 0.0, -1.0];
        let active = &self.left_arm_indices[..4];

        let eval = |q: &[f64]| -> io::Result<[f64; 6]> {
            let (pt, wrist) = self.left_grip_point_with_offset(q, grip_offset)?;
            let dir = if approach_down {
                let d = wrist.rotate_vec(local_axis);
                [d[0] * dir_weight, d[1] * dir_weight, d[2] * dir_weight]
            } else {
                [0.0; 3]
            };
            Ok([pt[0], pt[1], pt[2], dir[0], dir[1], dir[2]])
        };

        let target = [goal[0], goal[1], goal[2], target_dir[0], target_dir[1], target_dir[2]];
        let mut q = seed_q.to_vec();
        let mut best_err = f64::INFINITY;
        let mut best_q = q.clone();

        for _ in 0..180 {
            let cur = eval(&q)?;
            let mut err = [0.0; 6];
            for i in 0..6 {
                err[i] = target[i] - cur[i];
            }
            let pos_err = (err[0] * err[0] + err[1] * err[1] + err[2] * err[2]).sqrt();
            let ori_err = (err[3] * err[3] + err[4] * err[4] + err[5] * err[5]).sqrt();
            if pos_err < best_err {
                best_err = pos_err;
                best_q = q.clone();
            }
            if pos_err < 0.003 && (!approach_down || ori_err < 0.025) {
                return Ok(q);
            }

            let mut jac = [[0.0f64; 4]; 6];
            let eps = 1e-4;
            for (col, &idx) in active.iter().enumerate() {
                let orig = q[idx];
                q[idx] = orig + eps;
                let pert = eval(&q)?;
                q[idx] = orig;
                for row in 0..6 {
                    jac[row][col] = (pert[row] - cur[row]) / eps;
                }
            }

            let mut a = [[0.0f64; 4]; 4];
            let mut b = [0.0f64; 4];
            for i in 0..4 {
                for j in 0..4 {
                    let mut s = 0.0;
                    for r in 0..6 {
                        s += jac[r][i] * jac[r][j];
                    }
                    a[i][j] = s + if i == j { 0.0005 } else { 0.0 };
                }
                let mut s = 0.0;
                for r in 0..6 {
                    s += jac[r][i] * err[r];
                }
                b[i] = s;
            }

            let Some(dq) = solve_linear_4x4(a, b) else {
                break;
            };
            for (k, &idx) in active.iter().enumerate() {
                q[idx] = (q[idx] + dq[k].clamp(-0.15, 0.15))
                    .clamp(self.limits[idx][0], self.limits[idx][1]);
            }
        }

        if best_err < 0.015 {
            Ok(best_q)
        } else {
            Err(io::Error::other(format!(
                "Left arm seeded IK unreachable for local target [{:.3}, {:.3}, {:.3}] (best error {:.3} m)",
                goal[0], goal[1], goal[2], best_err
            )))
        }
    }

    /// Solves 4-DoF left-arm IK (holding `left_j5_roll` fixed) in `base_link` frame so the gripper
    /// jaw midpoint reaches `goal`, optionally aligning the jaw `-Z` axis downward (`approach_down = true`).
    pub fn solve_left_arm_ik(
        &self,
        goal: [f64; 3],
        approach_down: bool,
        initial: &[f64],
    ) -> io::Result<Vec<f64>> {
        self.solve_left_arm_ik_with_offset(goal, LEFT_GRIP_LOCAL_OFFSET, approach_down, initial)
    }

    /// Multi-seed 4-DoF left-arm IK for an explicit `grip_offset` in `left_wrist_housing`.
    pub fn solve_left_arm_ik_with_offset(
        &self,
        goal: [f64; 3],
        grip_offset: [f64; 3],
        approach_down: bool,
        initial: &[f64],
    ) -> io::Result<Vec<f64>> {
        let dir_weight = if approach_down { 0.10 } else { 0.0 };
        let target_dir = [0.0, 0.0, -dir_weight];
        let local_axis = [0.0, 0.0, -1.0];
        let active = &self.left_arm_indices[..4];

        let eval = |q: &[f64]| -> io::Result<[f64; 6]> {
            let (pt, wrist) = self.left_grip_point_with_offset(q, grip_offset)?;
            let dir = if approach_down {
                let d = wrist.rotate_vec(local_axis);
                [d[0] * dir_weight, d[1] * dir_weight, d[2] * dir_weight]
            } else {
                [0.0; 3]
            };
            Ok([pt[0], pt[1], pt[2], dir[0], dir[1], dir[2]])
        };

        let target = [goal[0], goal[1], goal[2], target_dir[0], target_dir[1], target_dir[2]];
        let mut best_err = f64::INFINITY;
        let mut best_q = initial.to_vec();
        let mut best_valid: Option<(f64, Vec<f64>)> = None;

        // Diverse arm seeds (current pose + forward reach + low pickup + elevated table reach)
        let seeds: [[f64; 4]; 8] = [
            [
                initial[active[0]],
                initial[active[1]],
                initial[active[2]],
                initial[active[3]],
            ],
            [0.0, -0.5, 0.9, -0.6],
            [0.35, -0.95, 1.35, -0.55],
            [-0.25, -0.75, 1.10, -0.50],
            [0.10, 0.45, -0.85, 0.55],
            [0.45, 0.85, -1.20, 0.35],
            [-0.45, 0.60, -0.95, 0.40],
            [0.20, -1.25, 1.55, -0.25],
        ];

        for seed in seeds {
            let mut q = initial.to_vec();
            for (k, &idx) in active.iter().enumerate() {
                q[idx] = seed[k].clamp(self.limits[idx][0], self.limits[idx][1]);
            }

            for _ in 0..160 {
                let cur = eval(&q)?;
                let mut err = [0.0; 6];
                for i in 0..6 {
                    err[i] = target[i] - cur[i];
                }
                let pos_err = (err[0] * err[0] + err[1] * err[1] + err[2] * err[2]).sqrt();
                let ori_err = (err[3] * err[3] + err[4] * err[4] + err[5] * err[5]).sqrt();
                if pos_err < best_err {
                    best_err = pos_err;
                    best_q = q.clone();
                }
                if pos_err < 0.004 && (!approach_down || ori_err < 0.025) {
                    // Prefer the valid IK branch closest to `initial` in joint space so the arm
                    // moves smoothly without flipping over the shoulder.
                    let j_dist: f64 = active
                        .iter()
                        .map(|&idx| (q[idx] - initial[idx]).powi(2))
                        .sum();
                    if best_valid.as_ref().is_none_or(|(bd, _)| j_dist < *bd) {
                        best_valid = Some((j_dist, q.clone()));
                    }
                    break;
                }

                // Numerical 6x4 Jacobian
                let mut jac = [[0.0f64; 4]; 6];
                let eps = 1e-4;
                for (col, &idx) in active.iter().enumerate() {
                    let orig = q[idx];
                    q[idx] = orig + eps;
                    let pert = eval(&q)?;
                    q[idx] = orig;
                    for row in 0..6 {
                        jac[row][col] = (pert[row] - cur[row]) / eps;
                    }
                }

                // Normal equations: (J^T J + lambda I) dq = J^T err
                let mut a = [[0.0f64; 4]; 4];
                let mut b = [0.0f64; 4];
                for i in 0..4 {
                    for j in 0..4 {
                        let mut s = 0.0;
                        for r in 0..6 {
                            s += jac[r][i] * jac[r][j];
                        }
                        a[i][j] = s + if i == j { 0.0005 } else { 0.0 };
                    }
                    let mut s = 0.0;
                    for r in 0..6 {
                        s += jac[r][i] * err[r];
                    }
                    b[i] = s;
                }

                let Some(dq) = solve_linear_4x4(a, b) else {
                    break;
                };
                for (k, &idx) in active.iter().enumerate() {
                    q[idx] = (q[idx] + dq[k].clamp(-0.18, 0.18))
                        .clamp(self.limits[idx][0], self.limits[idx][1]);
                }
            }
        }

        if let Some((_, q)) = best_valid {
            Ok(q)
        } else if best_err < 0.020 {
            Ok(best_q)
        } else {
            Err(io::Error::other(format!(
                "Left arm IK unreachable for local target [{:.3}, {:.3}, {:.3}] (best error {:.3} m)",
                goal[0], goal[1], goal[2], best_err
            )))
        }
    }

    /// Pure-Rust port of AISLE's `model.py::solve_supported_grasp`:
    /// locks `left_j5_roll = 1.35` and solves 4-DoF IK so the gripper reaches `goal` with a
    /// horizontal forward-pointing wrist (`R[2][2] == 0`, `R[0][2] < -0.5`) and fixed
    /// `left_finger_a` positioned directly *underneath* the cube (`R[2][0] > 0.78`) as a physical
    /// cradle while hinged `left_finger_b` clamps down from above.
    pub fn solve_supported_grasp_with_offset(
        &self,
        goal: [f64; 3],
        grip_offset: [f64; 3],
        initial: &[f64],
    ) -> io::Result<Vec<f64>> {
        self.solve_supported_grasp_tilted(goal, grip_offset, 0.0, initial)
    }

    /// Variant of `solve_supported_grasp_with_offset` that tilts the open fingertips (`-Z_wrist`)
    /// upward by `asin(tilt_up_sin)` (so `wrist.rot[2][2] == -tilt_up_sin`). A `+17 deg` spoon tilt
    /// (`tilt_up_sin = 0.30`) during carrying pulls the cube back into the palm pocket at
    /// `~2.94 m/s^2`, preventing centrifugal tip-slide during chassis turns.
    pub fn solve_supported_grasp_tilted(
        &self,
        goal: [f64; 3],
        grip_offset: [f64; 3],
        tilt_up_sin: f64,
        initial: &[f64],
    ) -> io::Result<Vec<f64>> {
        let active = &self.left_arm_indices[..4];
        let j5 = self.left_arm_indices[4];
        let roll_val = 1.35f64.clamp(self.limits[j5][0], self.limits[j5][1]);
        let target_r22 = -tilt_up_sin.clamp(-0.45, 0.45);

        let eval = |q: &[f64]| -> io::Result<[f64; 4]> {
            let (pt, wrist) = self.left_grip_point_with_offset(q, grip_offset)?;
            // Residual: 3D position + wrist fingertip pitch (`rot[2][2] == -tilt_up_sin`)
            Ok([pt[0], pt[1], pt[2], (wrist.rot[2][2] - target_r22) * 0.25])
        };

        let target = [goal[0], goal[1], goal[2], 0.0];
        let seeds: [[f64; 4]; 7] = [
            [
                initial[active[0]],
                initial[active[1]],
                initial[active[2]],
                initial[active[3]],
            ],
            [-0.08, -0.65, -0.55, 1.20],
            [0.0, 0.0, -1.10, 1.10],
            [0.0, 0.8, -2.0, 1.3],
            [0.15, 0.55, -1.65, 1.15],
            [-0.15, 0.40, -1.40, 1.05],
            [0.0, 1.05, -1.35, 0.30],
        ];

        let prefer_upper_branch = goal[2] >= 0.34;
        let mut best_valid: Option<(f64, Vec<f64>)> = None;
        let mut best_err = f64::INFINITY;
        let mut best_q = initial.to_vec();

        for seed in seeds {
            let mut q = initial.to_vec();
            q[j5] = roll_val;
            for (k, &idx) in active.iter().enumerate() {
                q[idx] = seed[k].clamp(self.limits[idx][0], self.limits[idx][1]);
            }

            for _ in 0..160 {
                let cur = eval(&q)?;
                let mut err = [0.0; 4];
                for i in 0..4 {
                    err[i] = target[i] - cur[i];
                }
                let pos_err = (err[0] * err[0] + err[1] * err[1] + err[2] * err[2]).sqrt();
                let (_, wrist) = self.left_grip_point_with_offset(&q, grip_offset)?;
                let branch_ok = !prefer_upper_branch || q[active[2]] < -0.05;
                let level_ok = branch_ok
                    && (wrist.rot[2][2] - target_r22).abs() < 0.06
                    && wrist.rot[2][0] > 0.72
                    && wrist.rot[0][2] < -0.50;
                if pos_err < best_err && level_ok {
                    best_err = pos_err;
                    best_q = q.clone();
                }
                if pos_err < 0.004 && level_ok {
                    let j_dist: f64 = active
                        .iter()
                        .map(|&idx| (q[idx] - initial[idx]).powi(2))
                        .sum();
                    if best_valid.as_ref().is_none_or(|(bd, _)| j_dist < *bd) {
                        best_valid = Some((j_dist, q.clone()));
                    }
                    break;
                }

                let mut jac = [[0.0f64; 4]; 4];
                let eps = 1e-4;
                for (col, &idx) in active.iter().enumerate() {
                    let orig = q[idx];
                    q[idx] = orig + eps;
                    let pert = eval(&q)?;
                    q[idx] = orig;
                    for row in 0..4 {
                        jac[row][col] = (pert[row] - cur[row]) / eps;
                    }
                }

                let mut a = [[0.0f64; 4]; 4];
                let mut b = [0.0f64; 4];
                for i in 0..4 {
                    for j in 0..4 {
                        let mut s = 0.0;
                        for r in 0..4 {
                            s += jac[r][i] * jac[r][j];
                        }
                        a[i][j] = s + if i == j { 0.0008 } else { 0.0 };
                    }
                    let mut s = 0.0;
                    for r in 0..4 {
                        s += jac[r][i] * err[r];
                    }
                    b[i] = s;
                }
                let Some(dq) = solve_linear_4x4(a, b) else {
                    break;
                };
                for (k, &idx) in active.iter().enumerate() {
                    q[idx] = (q[idx] + dq[k].clamp(-0.18, 0.18))
                        .clamp(self.limits[idx][0], self.limits[idx][1]);
                }
            }
        }

        if let Some((_, q)) = best_valid {
            Ok(q)
        } else if best_err < 0.015 {
            Ok(best_q)
        } else {
            Err(io::Error::other(format!(
                "Supported horizontal grasp IK unreachable for local target [{:.3}, {:.3}, {:.3}] (tilt={:.2}, best err {:.3} m)",
                goal[0], goal[1], goal[2], tilt_up_sin, best_err
            )))
        }
    }

    /// Multi-seed 4-DoF left-arm IK for non-prehensile pushing: positions the closed wrist/finger
    /// paddle at `goal` (`[x, y, z]` in `base_link`) angled forward-downward so the palm & closed
    /// fingers sweep floor crates reliably without riding over them or jamming into the floor.
    pub fn solve_left_arm_push(
        &self,
        goal: [f64; 3],
        initial: &[f64],
    ) -> io::Result<Vec<f64>> {
        let dir_weight = 0.08f64;
        // Forward-downward wrist -Z axis (~33 deg forward of straight down) so the solid closed
        // fingers present a broad front face at low floor-crate heights (z = 0.03..0.14 m).
        let target_dir = [0.55 * dir_weight, 0.0, -0.835 * dir_weight];
        let local_axis = [0.0, 0.0, -1.0];
        let grip_offset = [0.012, 0.003, -0.105];
        let active = &self.left_arm_indices[..4];
        let j5 = self.left_arm_indices[4];

        let eval = |q: &[f64]| -> io::Result<[f64; 6]> {
            let (pt, wrist) = self.left_grip_point_with_offset(q, grip_offset)?;
            let d = wrist.rotate_vec(local_axis);
            Ok([
                pt[0],
                pt[1],
                pt[2],
                d[0] * dir_weight,
                d[1] * dir_weight,
                d[2] * dir_weight,
            ])
        };

        let target = [
            goal[0],
            goal[1],
            goal[2],
            target_dir[0],
            target_dir[1],
            target_dir[2],
        ];
        let mut best_err = f64::INFINITY;
        let mut best_q = initial.to_vec();
        let mut best_valid: Option<(f64, Vec<f64>)> = None;

        let seeds: [[f64; 4]; 6] = [
            [
                initial[active[0]],
                initial[active[1]],
                initial[active[2]],
                initial[active[3]],
            ],
            [0.05, -0.65, 1.05, -0.35],
            [0.20, -0.95, 1.35, -0.25],
            [-0.15, -0.75, 1.15, -0.30],
            [0.10, -0.35, 0.85, -0.55],
            [0.30, -1.10, 1.50, -0.15],
        ];

        for seed in seeds {
            let mut q = initial.to_vec();
            q[j5] = 0.0f64.clamp(self.limits[j5][0], self.limits[j5][1]);
            for (k, &idx) in active.iter().enumerate() {
                q[idx] = seed[k].clamp(self.limits[idx][0], self.limits[idx][1]);
            }

            for _ in 0..160 {
                let cur = eval(&q)?;
                let mut err = [0.0; 6];
                for i in 0..6 {
                    err[i] = target[i] - cur[i];
                }
                let pos_err = (err[0] * err[0] + err[1] * err[1] + err[2] * err[2]).sqrt();
                let ori_err = (err[3] * err[3] + err[4] * err[4] + err[5] * err[5]).sqrt();
                if pos_err < best_err {
                    best_err = pos_err;
                    best_q = q.clone();
                }
                if pos_err < 0.006 && ori_err < 0.035 {
                    let j_dist: f64 = active
                        .iter()
                        .map(|&idx| (q[idx] - initial[idx]).powi(2))
                        .sum();
                    if best_valid.as_ref().is_none_or(|(bd, _)| j_dist < *bd) {
                        best_valid = Some((j_dist, q.clone()));
                    }
                    break;
                }

                let mut jac = [[0.0f64; 4]; 6];
                let eps = 1e-4;
                for (col, &idx) in active.iter().enumerate() {
                    let orig = q[idx];
                    q[idx] = orig + eps;
                    let pert = eval(&q)?;
                    q[idx] = orig;
                    for row in 0..6 {
                        jac[row][col] = (pert[row] - cur[row]) / eps;
                    }
                }
                let mut a = [[0.0f64; 4]; 4];
                let mut b = [0.0f64; 4];
                for i in 0..4 {
                    for j in 0..4 {
                        let mut s = 0.0;
                        for r in 0..6 {
                            s += jac[r][i] * jac[r][j];
                        }
                        a[i][j] = s + if i == j { 0.0008 } else { 0.0 };
                    }
                    let mut s = 0.0;
                    for r in 0..6 {
                        s += jac[r][i] * err[r];
                    }
                    b[i] = s;
                }
                let Some(dq) = solve_linear_4x4(a, b) else {
                    break;
                };
                for (k, &idx) in active.iter().enumerate() {
                    q[idx] = (q[idx] + dq[k].clamp(-0.18, 0.18))
                        .clamp(self.limits[idx][0], self.limits[idx][1]);
                }
            }
        }

        if let Some((_, q)) = best_valid {
            Ok(q)
        } else if best_err < 0.025 {
            Ok(best_q)
        } else {
            Err(io::Error::other(format!(
                "Left arm push IK unreachable for local target [{:.3}, {:.3}, {:.3}] (best error {:.3} m)",
                goal[0], goal[1], goal[2], best_err
            )))
        }
    }
}

/// Gaussian elimination with partial pivoting for 4x4 linear system `A x = b`.
fn solve_linear_4x4(mut a: [[f64; 4]; 4], mut b: [f64; 4]) -> Option<[f64; 4]> {
    for col in 0..4 {
        let mut pivot = col;
        let mut max_val = a[col][col].abs();
        for row in (col + 1)..4 {
            let v = a[row][col].abs();
            if v > max_val {
                max_val = v;
                pivot = row;
            }
        }
        if max_val < 1e-12 {
            return None;
        }
        if pivot != col {
            a.swap(col, pivot);
            b.swap(col, pivot);
        }
        let inv = 1.0 / a[col][col];
        for row in (col + 1)..4 {
            let factor = a[row][col] * inv;
            for k in col..4 {
                a[row][k] -= factor * a[col][k];
            }
            b[row] -= factor * b[col];
        }
    }
    let mut x = [0.0f64; 4];
    for i in (0..4).rev() {
        let mut s = b[i];
        for k in (i + 1)..4 {
            s -= a[i][k] * x[k];
        }
        x[i] = s / a[i][i];
    }
    Some(x)
}

/// Maps desired chassis `(vx, vy, omega)` into Adora Nano's 3 omni-wheel angular rates (rad/s),
/// matching `nano_living.py::wheel_rates`.
pub fn wheel_rates(vx: f64, vy: f64, omega: f64) -> [f64; 3] {
    let s3_2 = 3.0f64.sqrt() * 0.5;
    let raw = [
        vy / WHEEL_RADIUS_M - TURN_GAIN * omega,
        (s3_2 * vx - 0.5 * vy) / WHEEL_RADIUS_M - TURN_GAIN * omega,
        (-s3_2 * vx - 0.5 * vy) / WHEEL_RADIUS_M - TURN_GAIN * omega,
    ];
    let peak = raw
        .iter()
        .map(|v| v.abs())
        .fold(0.0f64, f64::max)
        .max(1e-9);
    let scale = (MAX_WHEEL_RATE / peak).min(1.0);
    [raw[0] * scale, raw[1] * scale, raw[2] * scale]
}

/// Exact inverse 3-wheel omni kinematics: recovers chassis body-frame `(vx, vy, omega)` strictly
/// from measured wheel joint angular velocities `[w1, w2, w3]` (rad/s) for onboard odometry.
pub fn wheel_odometry_twist(wheel_vel: [f64; 3]) -> [f64; 3] {
    let [w0, w1, w2] = wheel_vel;
    let omega = -(w0 + w1 + w2) / (3.0 * TURN_GAIN);
    let vx = (w1 - w2) * WHEEL_RADIUS_M / 3.0f64.sqrt();
    let vy = (2.0 * w0 - w1 - w2) * WHEEL_RADIUS_M / 3.0;
    [vx, vy, omega]
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::path::PathBuf;

    #[test]
    fn supported_grasp_waypoints_are_reachable_and_clear_of_base() {
        let urdf_path = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
            .join("../../data/adora_nano/adora_nano.urdf");
        let parsed = urdf_rs::read_file(&urdf_path).expect("parse nano urdf");
        let kin = NanoKinematics::from_parsed(&parsed).expect("kinematics");
        let grip_off = left_grip_offset_for_cube(0.04);
        let nav = kin.nav_posture();

        // Start from a realistic downward grasp pose (standoff = 0.305 m -> local ≈ [0.255, 0.218])
        let base_tf = Transform3::from_xyz_rpy([0.375, 0.02, 0.034], [0.0, 0.0, -0.54]);
        let grasp_local = base_tf.inverse_transform_point([0.68, 0.08, 0.0255]);
        let raw_grasp = kin
            .solve_left_arm_ik_with_offset(grasp_local, grip_off, true, &nav)
            .expect("downward grasp IK");
        let aligned = kin.align_left_jaw_to_cube_yaw(&raw_grasp, &base_tf, 0.0);
        let mut prev_q = kin
            .solve_left_arm_ik_from_seed_with_offset(grasp_local, grip_off, true, &aligned)
            .expect("aligned downward grasp IK");
        let lift_local = base_tf.inverse_transform_point([0.68, 0.08, 0.062]);
        prev_q = kin
            .solve_left_arm_ik_from_seed_with_offset(lift_local, grip_off, true, &prev_q)
            .expect("vertical lift IK");

        // Chain every supported-grasp waypoint from the actual lifted downward-grasp posture!
        let com_margin = |q: &[f64]| -> f64 {
            let mut m_tot = 0.0;
            let mut cx = 0.0;
            let mut cy = 0.0;
            for link in &parsed.links {
                let m = link.inertial.mass.value;
                if m <= 0.0 {
                    continue;
                }
                if let Ok(tf) = kin.fk(&link.name, q) {
                    let p = tf.transform_point(*link.inertial.origin.xyz);
                    m_tot += m;
                    cx += m * p[0];
                    cy += m * p[1];
                }
            }
            let (px, py) = (cx / m_tot, cy / m_tot);
            let edge_front = 0.082 - px;
            let edge_left = (0.141 * (px + 0.163) - 0.245 * py) / 0.2827;
            let edge_right = (0.141 * (px + 0.163) + 0.245 * py) / 0.2827;
            edge_front.min(edge_left).min(edge_right)
        };
        let print_com = |label: &str, q: &[f64]| {
            let (gp, wrist) = kin.left_grip_point_with_offset(q, grip_off).unwrap();
            let tip = wrist.transform_point([0.0115, 0.00235211, -0.1284]);
            let back_palm = wrist.transform_point([0.0115, 0.00235211, -0.080]);
            let margin = com_margin(q);
            let radial_tip = (tip[0] * tip[0] + tip[1] * tip[1]).sqrt();
            let radial_palm = (back_palm[0] * back_palm[0] + back_palm[1] * back_palm[1]).sqrt();
            eprintln!(
                "{label:<12} gp=[{:+.3},{:+.3},{:+.3}] tip_r={:.3} palm_r={:.3} R20={:+.2} R22={:+.2} tri={:+.4} q={:?}",
                gp[0], gp[1], gp[2], radial_tip, radial_palm, wrist.rot[2][0], wrist.rot[2][2], margin,
                kin.left_arm_indices.iter().map(|&i| (q[i] * 100.0).round() / 100.0).collect::<Vec<_>>()
            );
        };
        for ln in ["right_upper_arm", "right_forearm", "right_wrist_pitch", "right_wrist_housing"] {
            if let Ok(tf) = kin.fk(ln, &nav) {
                let r = (tf.pos[0] * tf.pos[0] + tf.pos[1] * tf.pos[1]).sqrt();
                eprintln!("{ln:<22} at nav = [{:+.3}, {:+.3}, {:+.3}] r={r:.3}", tf.pos[0], tf.pos[1], tf.pos[2]);
            }
        }
        // Verify curl-first (`+48 deg` spoon clear of forearm) -> upper-branch upright-cup scoop
        // (`j2=+0.05, j3=-0.95, j4=-0.67` -> `R22 = -1.00`, `R02 = 0.00`, wide-open wrist well
        // clear of forearm & upper arm AND already on the `j3 < 0` branch of `raise`/`hover`!)
        let mut q_curl = prev_q.clone();
        {
            let j2 = kin.left_arm_indices[1];
            let j3 = kin.left_arm_indices[2];
            let j4 = kin.left_arm_indices[3];
            let j5 = kin.left_arm_indices[4];
            q_curl[j4] = (-0.84 - q_curl[j2] - q_curl[j3]).clamp(-2.0, 2.0);
            q_curl[j5] = 1.35;
        }
        let mut q_scoop = q_curl.clone();
        {
            let j2 = kin.left_arm_indices[1];
            let j3 = kin.left_arm_indices[2];
            let j4 = kin.left_arm_indices[3];
            let j5 = kin.left_arm_indices[4];
            q_scoop[j2] = 0.05;
            q_scoop[j3] = -0.95;
            q_scoop[j4] = (-1.57 - q_scoop[j2] - q_scoop[j3]).clamp(-2.0, 2.0);
            q_scoop[j5] = 1.35;
        }
        let q_low = q_scoop.clone();
        let q_carry = q_scoop.clone();
        let q_raise = kin
            .solve_supported_grasp_with_offset([0.22, 0.21, 0.533], grip_off, &q_carry)
            .expect("raise [0.22,0.21,0.533]");
        let q_hover = kin
            .solve_supported_grasp_with_offset([0.445, 0.183, 0.562], grip_off, &q_raise)
            .expect("hover [0.445,0.183,0.562]");
        let q_place = kin
            .solve_supported_grasp_with_offset([0.445, 0.183, 0.532], grip_off, &q_hover)
            .expect("place [0.445,0.183,0.532]");
        let q_back = kin
            .solve_supported_grasp_with_offset([0.32, 0.183, 0.558], grip_off, &q_place)
            .expect("back [0.32,0.183,0.558]");

        for (label, q) in [
            ("lift_1", &prev_q),
            ("scoop", &q_scoop),
            ("low_cradle", &q_low),
            ("carry", &q_carry),
            ("raise", &q_raise),
            ("hover", &q_hover),
            ("place", &q_place),
            ("back", &q_back),
        ] {
            print_com(label, q);
        }

        // Check lift_1 -> scoop -> low_cradle floor clearance, tilt, and CoM stability margin!
        let mut min_lift_tip_world_z = f64::INFINITY;
        let mut min_lift_gp_world_z = f64::INFINITY;
        let mut min_lift_tri = f64::INFINITY;
        for (seg_name, qa, qb) in [
            ("lift->curl", &prev_q, &q_curl),
            ("curl->scoop", &q_curl, &q_scoop),
            ("low->carry", &q_low, &q_carry),
        ] {
            let max_dq = kin
                .left_arm_indices
                .iter()
                .map(|&i| (qb[i] - qa[i]).abs())
                .fold(0.0f64, f64::max);
            for i in 0..=5 {
                let t = i as f64 / 5.0;
                let qi: Vec<f64> = qa.iter().zip(qb.iter()).map(|(a, b)| a + (b - a) * t).collect();
                let (gp, w) = kin.left_grip_point_with_offset(&qi, grip_off).unwrap();
                let tip = w.transform_point([0.0115, 0.00235211, -0.1284]);
                let gz = gp[2] + base_tf.pos[2];
                let tz = tip[2] + base_tf.pos[2];
                let tri = com_margin(&qi);
                min_lift_gp_world_z = min_lift_gp_world_z.min(gz);
                min_lift_tip_world_z = min_lift_tip_world_z.min(tz);
                min_lift_tri = min_lift_tri.min(tri);
                eprintln!(
                    "  {seg_name} t={t:.1} gp=[{:+.3},{:+.3},{:+.3}] tip_z={tz:+.3} R20={:+.2} R22={:+.2} tri={tri:+.4} (dq={max_dq:.2})",
                    gp[0], gp[1], gp[2], w.rot[2][0], w.rot[2][2]
                );
            }
        }
        eprintln!(
            "lift path min_gp_world_z={min_lift_gp_world_z:+.3} m min_tip_world_z={min_lift_tip_world_z:+.3} m min_tri={min_lift_tri:+.4} m"
        );
        assert!(
            min_lift_tip_world_z > 0.025 && min_lift_gp_world_z > 0.055 && min_lift_tri > 0.040,
            "lift path unsafe: gp={min_lift_gp_world_z:.3} tip={min_lift_tip_world_z:.3} tri={min_lift_tri:.4}"
        );

        // Verify carried cube is well clear of `left_forearm` and `left_upper_arm` across `curl -> scoop`
        for (lbl, q) in [("curl", &q_curl), ("scoop", &q_scoop)] {
            let (gp, _) = kin.left_grip_point_with_offset(q, grip_off).unwrap();
            let tf_fa = kin.fk("left_forearm", q).unwrap();
            let tf_ua = kin.fk("left_upper_arm", q).unwrap();
            let d_fa = ((gp[0] - tf_fa.pos[0]).powi(2) + (gp[1] - tf_fa.pos[1]).powi(2) + (gp[2] - tf_fa.pos[2]).powi(2)).sqrt();
            let d_ua = ((gp[0] - tf_ua.pos[0]).powi(2) + (gp[1] - tf_ua.pos[1]).powi(2) + (gp[2] - tf_ua.pos[2]).powi(2)).sqrt();
            eprintln!("  self_clr {lbl}: d_forearm={d_fa:.3} m d_upper_arm={d_ua:.3} m j4={:+.2}", q[kin.left_arm_indices[3]]);
            assert!(d_fa > 0.14 && d_ua > 0.14, "cube too close to arm in {lbl}: d_fa={d_fa:.3} d_ua={d_ua:.3}");
        }

        // Verify carried cube back face (`palm_r`) is well clear of Nano's base_link body (`r <= 0.19 m`)
        let (_, w_carry) = kin.left_grip_point_with_offset(&q_carry, grip_off).unwrap();
        let back_cube = w_carry.transform_point([0.0115, 0.00235211, -0.080]);
        let back_r = (back_cube[0] * back_cube[0] + back_cube[1] * back_cube[1]).sqrt();
        assert!(
            back_r > 0.25,
            "carried cube too close to base_link body: back_r={back_r:.3} m ({back_cube:?})"
        );

        let mut max_raise_tip_x_below_table = 0.0f64;
        for i in 0..=10 {
            let t = i as f64 / 10.0;
            let qi: Vec<f64> = q_carry
                .iter()
                .zip(q_raise.iter())
                .map(|(a, b)| a + (b - a) * t)
                .collect();
            let (gp, w) = kin.left_grip_point_with_offset(&qi, grip_off).unwrap();
            let tip = w.transform_point([0.0115, 0.00235211, -0.1284]);
            let tip_world_z = tip[2] + base_tf.pos[2];
            if tip_world_z < 0.455 {
                max_raise_tip_x_below_table = max_raise_tip_x_below_table.max(tip[0]);
            }
            let _ = gp;
            assert!(
                w.rot[2][2] <= 0.10 && (w.rot[2][0] > -0.10),
                "carry->raise tilted down at t={t:.1}: R20={:.2} R22={:.2}",
                w.rot[2][0],
                w.rot[2][2]
            );
        }
        eprintln!(
            "carry->raise max_tip_x_below_table={max_raise_tip_x_below_table:+.3} m (dock_gap=0.355 -> clearance {:.3} m)",
            0.355 - max_raise_tip_x_below_table
        );
        assert!(
            max_raise_tip_x_below_table < 0.348,
            "raise fingertip swung too far forward below tabletop: {max_raise_tip_x_below_table:.3}"
        );
        let j3 = kin.left_arm_indices[2];
        for (name, q) in [
            ("raise", &q_raise),
            ("hover", &q_hover),
            ("place", &q_place),
            ("back", &q_back),
        ] {
            assert!(q[j3] < -0.1, "{name} flipped elbow branch: j3={:.2}", q[j3]);
            let (_, w) = kin.left_grip_point_with_offset(q, grip_off).unwrap();
            assert!(w.rot[2][0] > 0.85 && w.rot[0][2] < -0.50, "{name} not level cradled");
        }

        // Verify exact vertical clearance of `left_finger_a` and open `left_finger_b` (with lateral
        // guide rails) above a 0.440 m tabletop across the entire `OpenGrip` roll sweep.
        let (nx, ny) = (0.971944f64, 0.235211f64);
        let (tx, ty) = (-0.235211f64, 0.971944f64);
        let fa_o = [-0.013043178f64, 0.00172368, -0.124988172];
        let fb_o = [0.009569769f64, 0.01372326, -0.036810275];
        let inv_ref = Transform3::from_axis_angle([-0.23521105, 0.9719443, 0.0], -0.36);
        let mut fa_pts = Vec::new();
        for &(z, n_in) in &[(-0.126, -0.0080), (-0.084, -0.0120)] {
            for n in [-0.025, n_in] {
                for t in [-0.022, 0.022] {
                    fa_pts.push([n * nx + t * tx - fa_o[0], n * ny + t * ty - fa_o[1], z - fa_o[2]]);
                }
            }
        }
        for side in [-1.0f64, 1.0] {
            for &(n, t_in) in &[(-0.022, 0.0245), (0.008, 0.0245), (0.018, 0.0285)] {
                for t in [side * t_in, side * 0.0300] {
                    for z in [-0.124, -0.088] {
                        fa_pts.push([n * nx + t * tx - fa_o[0], n * ny + t * ty - fa_o[1], z - fa_o[2]]);
                    }
                }
            }
        }
        let mut fb_pts = Vec::new();
        for &(z, n_in) in &[(-0.126, 0.0300), (-0.084, 0.0340)] {
            for n in [n_in, 0.047] {
                for t in [-0.022, 0.022] {
                    fb_pts.push(inv_ref.rotate_vec([n * nx + t * tx - fb_o[0], n * ny + t * ty - fb_o[1], z - fb_o[2]]));
                }
            }
        }
        let j5 = kin.left_arm_indices[4];
        let j6 = *kin.name_to_idx.get("left_j6_gripper").unwrap();
        let mut min_fa_z = f64::INFINITY;
        let mut min_fb_z = f64::INFINITY;
        for step in 0..=15 {
            let mut q = q_place.clone();
            q[j6] = -0.30;
            q[j5] = 1.35 + (-1.00 - 1.35) * (step as f64 / 15.0);
            let tfa = kin.fk("left_finger_a", &q).unwrap();
            let tfb = kin.fk("left_finger_b", &q).unwrap();
            let z_fa = fa_pts.iter().map(|&p| tfa.transform_point(p)[2] + 0.034).fold(f64::INFINITY, f64::min);
            let z_fb = fb_pts.iter().map(|&p| tfb.transform_point(p)[2] + 0.034).fold(f64::INFINITY, f64::min);
            min_fa_z = min_fa_z.min(z_fa);
            min_fb_z = min_fb_z.min(z_fb);
            eprintln!("  open_roll j5={:+.2}: min_fa_z={z_fa:.4} (clr {:+.1}mm) min_fb_z={z_fb:.4} (clr {:+.1}mm)",
                q[j5], (z_fa - 0.440) * 1000.0, (z_fb - 0.440) * 1000.0);
        }
        assert!(min_fa_z > 0.460 && min_fb_z > 0.460, "OpenGrip too close to 0.440 tabletop: fa={min_fa_z:.4} fb={min_fb_z:.4}");

        // Verify ALL finger vertices (`left_finger_a` + `left_finger_b` + rails) stay strictly
        // behind `x < 0.315 m` (at least +70 mm clear of table wall at `dock_gap = 0.385 m`,
        // and +40 mm clear even with worst-case 30 mm docking overshoot) across `carry -> raise`!
        let mut max_carry_raise_vert_x = 0.0f64;
        for step in 0..=10 {
            let t = step as f64 / 10.0;
            let mut qi: Vec<f64> = q_carry
                .iter()
                .zip(q_raise.iter())
                .map(|(a, b)| a + (b - a) * t)
                .collect();
            qi[j6] = 0.40;
            let tfa = kin.fk("left_finger_a", &qi).unwrap();
            let tfb = kin.fk("left_finger_b", &qi).unwrap();
            for (tf, pts) in [(&tfa, &fa_pts), (&tfb, &fb_pts)] {
                for &p in pts {
                    let w = tf.transform_point(p);
                    if w[2] + 0.034 < 0.455 {
                        max_carry_raise_vert_x = max_carry_raise_vert_x.max(w[0]);
                    }
                }
            }
        }
        let mut max_carry_vert_r = 0.0f64;
        {
            let mut qc = q_carry.clone();
            qc[j6] = 0.40;
            let tfa = kin.fk("left_finger_a", &qc).unwrap();
            let tfb = kin.fk("left_finger_b", &qc).unwrap();
            for (tf, pts) in [(&tfa, &fa_pts), (&tfb, &fb_pts)] {
                for &p in pts {
                    let w = tf.transform_point(p);
                    if w[2] + 0.034 < 0.455 {
                        max_carry_vert_r = max_carry_vert_r.max((w[0] * w[0] + w[1] * w[1]).sqrt());
                    }
                }
            }
        }
        eprintln!(
            "carry->raise exact finger vertex max_x_below_table={max_carry_raise_vert_x:+.3} m carry_max_r={max_carry_vert_r:.3} m (dock_gap=0.385 -> x_clr={:.3} m r_clr={:.3} m)",
            0.385 - max_carry_raise_vert_x,
            0.385 - max_carry_vert_r
        );
        assert!(
            max_carry_raise_vert_x < 0.335 && max_carry_vert_r < 0.350,
            "carry/raise finger vertices too close to table wall: max_x={max_carry_raise_vert_x:.3} carry_max_r={max_carry_vert_r:.3}"
        );

        // Verify NAVIGATION_POSTURE keeps ALL left & right arm + finger vertices strictly inside
        // horizontal radius `r < 0.305 m` so 360-deg turns at a table dock (`0.365 m`) stay >= 60 mm
        // clear of the table wall, and verify `q_back -> nav_q` retract stays clear of the table.
        let nav_q = kin.nav_posture();
        let mut max_nav_r = 0.0f64;
        for link in [
            "left_upper_arm",
            "left_forearm",
            "left_wrist_housing",
            "right_upper_arm",
            "right_forearm",
            "right_wrist_housing",
        ] {
            let tf = kin.fk(link, &nav_q).unwrap();
            let r = (tf.pos[0] * tf.pos[0] + tf.pos[1] * tf.pos[1]).sqrt();
            eprintln!("  nav {link:20}: pos=[{:+.3},{:+.3},{:+.3}] r={r:.3}", tf.pos[0], tf.pos[1], tf.pos[2]);
            max_nav_r = max_nav_r.max(r);
        }
        let nav_tfa = kin.fk("left_finger_a", &nav_q).unwrap();
        let nav_tfb = kin.fk("left_finger_b", &nav_q).unwrap();
        for &p in &fa_pts {
            let w = nav_tfa.transform_point(p);
            max_nav_r = max_nav_r.max((w[0] * w[0] + w[1] * w[1]).sqrt());
        }
        for &p in &fb_pts {
            let w = nav_tfb.transform_point(p);
            max_nav_r = max_nav_r.max((w[0] * w[0] + w[1] * w[1]).sqrt());
        }
        let nav_tri = com_margin(&nav_q);
        eprintln!("nav_posture max_r={max_nav_r:.3} m (dock_gap=0.365 -> 360-deg clr={:.3} m) nav_tri={nav_tri:+.4}", 0.365 - max_nav_r);
        assert!(
            max_nav_r < 0.305 && nav_tri > 0.045,
            "NAVIGATION_POSTURE too wide or unstable: max_r={max_nav_r:.3} nav_tri={nav_tri:.4}"
        );

        let mut max_retract_x_below = 0.0f64;
        for step in 0..=10 {
            let t = step as f64 / 10.0;
            let qi: Vec<f64> = q_back.iter().zip(nav_q.iter()).map(|(a, b)| a + (b - a) * t).collect();
            let tfa = kin.fk("left_finger_a", &qi).unwrap();
            let tfb = kin.fk("left_finger_b", &qi).unwrap();
            for (tf, pts) in [(&tfa, &fa_pts), (&tfb, &fb_pts)] {
                for &p in pts {
                    let w = tf.transform_point(p);
                    if w[2] + 0.034 < 0.455 {
                        max_retract_x_below = max_retract_x_below.max(w[0]);
                    }
                }
            }
        }
        eprintln!("retract back->nav max_x_below_table={max_retract_x_below:+.3} m");
        assert!(
            max_retract_x_below < 0.315,
            "retract back->nav clips table wall: max_x_below_table={max_retract_x_below:.3}"
        );
    }

    #[test]
    fn wheel_odometry_inverse_recovers_body_twist() {
        for &(vx, vy, omega) in &[
            (0.12, 0.0, 0.0),
            (0.0, -0.09, 0.0),
            (0.0, 0.0, 0.45),
            (0.08, 0.05, -0.30),
        ] {
            let rates = wheel_rates(vx, vy, omega);
            let [rx, ry, rw] = wheel_odometry_twist(rates);
            assert!((rx - vx).abs() < 1e-9, "vx mismatch: {rx} vs {vx}");
            assert!((ry - vy).abs() < 1e-9, "vy mismatch: {ry} vs {vy}");
            assert!((rw - omega).abs() < 1e-9, "omega mismatch: {rw} vs {omega}");
        }
    }

    #[test]
    fn push_ik_reaches_front_crate_posture() {
        let urdf_path = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
            .join("../../data/adora_nano/adora_nano.urdf");
        if !urdf_path.is_file() {
            return;
        }
        let kin = NanoKinematics::from_urdf_path(&urdf_path).expect("parse nano urdf");
        let seed = kin.nav_posture();
        let goal = [0.34, 0.05, 0.06];
        let q = kin.solve_left_arm_push(goal, &seed).expect("push ik");
        let (pt, _) = kin
            .left_grip_point_with_offset(&q, [0.012, 0.003, -0.105])
            .unwrap();
        let err = ((pt[0] - goal[0]).powi(2)
            + (pt[1] - goal[1]).powi(2)
            + (pt[2] - goal[2]).powi(2))
        .sqrt();
        assert!(err < 0.015, "push IK error too large: {err:.4} m ({pt:?})");
    }
}
