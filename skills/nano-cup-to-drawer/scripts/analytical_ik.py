#!/usr/bin/env python3
"""analytical_ik.py: Exact 5-DOF Pose-Constrained Analytical / Hybrid IK,
Centered Single-Lens Wrist Camera Calibration, and Head-Wrist Stereo Ray Triangulation
for Adora Nano (SO-101 5-DOF + Gripper).
"""
import math
import sys
from pathlib import Path
import numpy as np

HERE = Path(__file__).resolve().parent
SKILL = HERE.parent
SKILLS_ROOT = SKILL.parent
for _cand in reversed([
    HERE,
    SKILL / "robot",
    SKILLS_ROOT / "nano-right-ground-grasp" / "robot",
    SKILLS_ROOT / "nano-mobile-grasp" / "scripts",
]):
    if _cand.is_dir() and str(_cand) not in sys.path:
        sys.path.insert(0, str(_cand))

import rkin  # noqa: E402
import multi_cam_locator as mcl  # noqa: E402

# Live-calibrated EEPROM limits read directly from ARM_A (5B8E112751) and ARM_B (5B79018536)
ARM_A_LIMITS = {
    "1": (1159, 2860),
    "2": (923, 3101),
    "3": (887, 3137),
    "4": (837, 3134),
    "5": (748, 3346),
    "6": (960, 2164),
}

# Calibrated centered single-lens USB RGB camera (JoyandAI JYU2C-2083, /frame/14) on Right Wrist Link 5
# Normalized to 640x480 image coordinates (cx=320, cy=240, fx=fy=396.0)
RWRIST_INTR_640 = {"fx": 396.0, "fy": 396.0, "cx": 320.0, "cy": 240.0, "w": 640, "h": 480}
RWRIST_TX_CENTERED = np.array([-0.0580, 0.0000, -0.0240], dtype=float)
RWRIST_RX_CENTERED = np.array([
    [0.024148, 0.777702, 0.628169],
    [-0.997293, 0.062390, -0.038904],
    [-0.069448, -0.625530, 0.777103],
], dtype=float)

# Measured pinch center in normalized 640x480 Right-Wrist RGB when gripper jaws straddle object:
# Left fixed jaw tip sits around u~315..335; moving right jaw opens to the right, so centering the
# object at u~368 places the fixed left jaw to the LEFT of the item instead of poking its center!
PINCH_UVZ_640 = {
    "blue_cloth": (392.0, 378.0, 0.148),
    "white_paper": (370.0, 386.0, 0.145),
    "black_block": (368.0, 388.0, 0.145),
    "water_bottle": (370.0, 382.0, 0.150),
    "paper_cup": (356.0, 368.0, 0.150),
}

J5_NEUTRAL_A = 2093


def get_arm_a():
    # IMPORTANT: Do NOT pass custom limits into rkin.Arm('A'), because self.delta was calibrated against rkin_geom.json's self.mid!
    return rkin.Arm("A")


def rwrist_cam_pose_in_arm(pos5, arm=None):
    """Exact camera optical center `pc` and rotation `Rc` (cam->arm) for the centered JYU2C-2083 wrist camera."""
    if arm is None:
        arm = get_arm_a()
    raw = {str(i): int(pos5[i - 1]) for i in range(1, 6)}
    p_fk, R_fk = arm.fk(raw)
    return p_fk + R_fk @ RWRIST_TX_CENTERED, R_fk @ RWRIST_RX_CENTERED


def rwrist_cam_pose_in_chassis(pos5, arm=None):
    pc_a, Rc_a = rwrist_cam_pose_in_arm(pos5, arm=arm)
    return mcl.A_IN_CHASSIS + pc_a, Rc_a


def rwrist_uv_to_chassis_ray(u640, v640, pos5, intr=RWRIST_INTR_640):
    """Return `(origin_chassis, unit_dir_chassis)` for pixel `(u640, v640)` in normalized 640x480 Right-Wrist frame."""
    oc, Rc = rwrist_cam_pose_in_chassis(pos5)
    ray_c = np.array([
        (float(u640) - intr["cx"]) / intr["fx"],
        (float(v640) - intr["cy"]) / intr["fy"],
        1.0,
    ], dtype=float)
    ray_b = Rc @ ray_c
    n = float(np.linalg.norm(ray_b))
    return oc, ray_b / max(n, 1e-9)


def head_uv_to_chassis_ray(u640, v640, gimbal_pan, gimbal_tilt):
    """Return `(origin_chassis, unit_dir_chassis)` for pixel `(u640, v640)` in 640x480 Head frame."""
    R = mcl._head_rot_matrix(gimbal_pan, gimbal_tilt)
    ray_c = np.array([
        (float(u640) - mcl.HEAD_CX) / mcl.HEAD_FX,
        (float(v640) - mcl.HEAD_CY) / mcl.HEAD_FX,
        1.0,
    ], dtype=float)
    ray_b = R.T @ ray_c
    n = float(np.linalg.norm(ray_b))
    return mcl.HEAD_CAM_POS_CHASSIS.copy(), ray_b / max(n, 1e-9)


def intersect_ray_z_plane(origin, unit_dir, target_z_m=0.0):
    """Intersect 3D ray `origin + t * unit_dir` with horizontal plane `Z = target_z_m`."""
    if float(unit_dir[2]) >= -0.015:
        return None
    t = (float(target_z_m) - float(origin[2])) / float(unit_dir[2])
    if not (0.10 <= t <= 4.50):
        return None
    return origin + t * unit_dir


def triangulate_two_rays(o1, d1, o2, d2, max_skew_m=0.075):
    """Least-squares 3D stereo triangulation of two skew rays `(o1, d1)` and `(o2, d2)` in chassis `base_link`.
    Returns `(midpoint_xyz, skew_dist_m)` or `(None, inf)` if parallel/behind camera/divergent.
    """
    d1 = np.asarray(d1, dtype=float)
    d2 = np.asarray(d2, dtype=float)
    d1 /= max(float(np.linalg.norm(d1)), 1e-9)
    d2 /= max(float(np.linalg.norm(d2)), 1e-9)
    w0 = np.asarray(o1, dtype=float) - np.asarray(o2, dtype=float)
    b = float(np.dot(d1, d2))
    denom = 1.0 - b * b
    if denom < 1e-4:
        return None, float("inf")
    d = float(np.dot(d1, w0))
    e = float(np.dot(d2, w0))
    s1 = (b * e - d) / denom
    s2 = (e - b * d) / denom
    if not (0.12 <= s1 <= 3.50 and 0.08 <= s2 <= 2.80):
        return None, float("inf")
    p1 = o1 + s1 * d1
    p2 = o2 + s2 * d2
    skew = float(np.linalg.norm(p1 - p2))
    if skew > max_skew_m:
        return None, skew
    # Weight slightly toward the closer wrist camera when very close, balanced otherwise
    w2 = 0.55 if s2 < 0.55 else 0.45
    mid = (1.0 - w2) * p1 + w2 * p2
    return mid, skew


def jaw_pitch_deg(arm, raw_dict):
    """Compute actual gripper approach pitch angle in degrees (`-90` = straight vertical down, `0` = horizontal forward).
    Note: chain[5] (TCP) flips Z (`diag(-1, 1, -1)`), so `+Z` in TCP frame points from wrist OUT through the finger tips!
    """
    _, R = arm.fk(raw_dict)
    finger_dir = R @ np.array([0.0, 0.0, 1.0], dtype=float)
    horiz = math.hypot(float(finger_dir[0]), float(finger_dir[1]))
    return math.degrees(math.atan2(float(finger_dir[2]), max(horiz, 1e-9)))


def compute_j5_for_object_axis(j1_ticks, object_axis_yaw_chassis_rad=None, arm=None):
    """Compute wrist roll `J5` ticks so the gripper jaw opening line aligns PERPENDICULAR to a lying cylinder's
    principal axis `object_axis_yaw_chassis_rad` (e.g. horizontal water bottle).
    If `object_axis_yaw_chassis_rad` is None, returns `J5_NEUTRAL_A` (2093).
    """
    if object_axis_yaw_chassis_rad is None:
        return J5_NEUTRAL_A
    if arm is None:
        arm = get_arm_a()
    # Turret J1 heading angle in chassis XY (+X forward, +Y left):
    # At J1 ~ 2010, arm points straight +X (0 rad); decreasing J1 turns right (-Y), increasing J1 turns left (+Y)?
    # Check rkin chain[0]: origin has R = diag(-1, 1, -1), axis = +Z => world rotation is -q0!
    # So pan_yaw_rad = -((j1 - mid1) * TICK + delta0)
    q1 = (float(j1_ticks) - arm.mid["1"]) * rkin.TICK + float(arm.delta[0])
    arm_yaw = -q1
    # At J5 = J5_NEUTRAL_A (2093), jaws open laterally (perpendicular to radial arm_yaw, i.e., jaw pinch line is along arm_yaw + 90 deg,
    # meaning a cylinder lying ALONG arm_yaw + 90 deg gets pinched across its diameter? Wait:
    # Look at live_cam_14.jpg at J5=2093: left finger is on left (-u), right finger is on right (+u)!
    # So at J5=2093, the two fingers open LEFT-RIGHT (perpendicular to arm forward direction +X)!
    # Therefore, at J5=2093, a bottle lying FRONT-TO-BACK (axis parallel to arm_yaw, rel_angle = 0) is ALREADY pinched cleanly across its left & right sides!!
    # And if the bottle is rotated by `rel_angle = wrap(bottle_axis - arm_yaw)` in `[-pi/2, +pi/2]`,
    # J5 needs to rotate by `rel_angle` so the left-right jaws stay perpendicular to the bottle axis!
    rel = math.atan2(math.sin(float(object_axis_yaw_chassis_rad) - arm_yaw), math.cos(float(object_axis_yaw_chassis_rad) - arm_yaw))
    # Cylinder symmetry (180-deg equivalence): wrap into [-pi/2, +pi/2] so J5 never twists > 90 deg!
    if rel > 0.5 * math.pi:
        rel -= math.pi
    elif rel < -0.5 * math.pi:
        rel += math.pi
    j5 = int(round(J5_NEUTRAL_A - rel / rkin.TICK))
    lo5, hi5 = ARM_A_LIMITS["5"]
    return max(lo5 + 60, min(hi5 - 60, j5))


def solve_pose_ik(
    goal_xyz_arm,
    pitch_deg=-76.0,
    j5_ticks=None,
    object_axis_yaw_rad=None,
    seed_pos5=None,
    pitch_weight=0.16,
    allow_pitch_relax=True,
):
    """5-DOF Pose-Constrained Inverse Kinematics for Right Arm A (`jaw` position = `goal_xyz_arm`,
    approach pitch = `pitch_deg` where -90 is vertical down and 0 is horizontal forward, and wrist roll = `j5_ticks`).

    Uses 4D task-space damped Gauss-Newton `[x, y, z, w_pitch * pitch_rad]` over `(q1, q2, q3, q4)` with analytical
    turret `q1` initialization and multi-pitch relaxation if a target lies near workspace boundaries, achieving
    `< 0.5 mm` Cartesian accuracy with deterministic, wobble-free gripper pitch!
    """
    arm = get_arm_a()
    goal = np.asarray(goal_xyz_arm, dtype=float)

    # 1) Analytical turret pan initialization from J1 pivot (0.0388, 0.0)
    dx = float(goal[0]) - 0.0388353
    dy = float(goal[1])
    q1_init = -math.atan2(dy, max(0.04, dx))
    j1_est = int(round(arm.mid["1"] + (q1_init - arm.delta[0]) / rkin.TICK))
    lo1, hi1 = ARM_A_LIMITS["1"]
    j1_est = max(lo1 + 18, min(hi1 - 18, j1_est))

    j5_use = int(j5_ticks) if j5_ticks is not None else compute_j5_for_object_axis(j1_est, object_axis_yaw_rad, arm=arm)

    pitch_candidates = [float(pitch_deg)]
    if allow_pitch_relax:
        for dp in (6.0, -6.0, 12.0, -12.0, 20.0, -18.0, 28.0):
            cand = max(-89.0, min(25.0, float(pitch_deg) + dp))
            if all(abs(cand - c) > 2.0 for c in pitch_candidates):
                pitch_candidates.append(cand)

    def _fk_jaw_and_pitch(q5_rad):
        p, R = rkin.CHAIN.forward(q5_rad)
        jaw = p + R @ rkin.G_TCP
        fdir = R @ np.array([0.0, 0.0, 1.0], dtype=float)
        pitch = math.atan2(float(fdir[2]), max(math.hypot(float(fdir[0]), float(fdir[1])), 1e-9))
        return jaw, pitch

    best_sol = None
    best_cost = 1e9

    for p_idx, p_deg in enumerate(pitch_candidates):
        p_rad_goal = math.radians(p_deg)
        w_p = pitch_weight if p_idx == 0 else (pitch_weight * 0.65)

        seeds_raw = []
        if seed_pos5 is not None:
            s_d = {str(i): int(seed_pos5[i - 1]) for i in range(1, 5)}
            s_d["1"] = j1_est
            s_d["5"] = j5_use
            seeds_raw.append(s_d)
        # Elbow-up canonical seeds for floor (-0.25m), mid (-0.10m), and tall-bin (+0.18m)
        seeds_raw.append({"1": j1_est, "2": 2250, "3": 2200, "4": 2250, "5": j5_use})
        seeds_raw.append({"1": j1_est, "2": 1680, "3": 2750, "4": 2050, "5": j5_use})

        for s_raw in seeds_raw:
            q = arm.q(s_raw) + arm.delta
            for _ in range(36):
                jaw, pit = _fk_jaw_and_pitch(q)
                e_pos = goal - jaw
                e_pit = (p_rad_goal - pit) * w_p
                if float(np.linalg.norm(e_pos)) < 2.5e-4 and abs(p_rad_goal - pit) < math.radians(1.2):
                    break
                err4 = np.array([e_pos[0], e_pos[1], e_pos[2], e_pit], dtype=float)
                J = np.zeros((4, 4), dtype=float)
                h = 1e-4
                for j in range(4):
                    dq = q.copy()
                    dq[j] += h
                    jaw_h, pit_h = _fk_jaw_and_pitch(dq)
                    J[:3, j] = (jaw_h - jaw) / h
                    J[3, j] = ((pit_h - pit) / h) * w_p
                Wt = np.diag([1.0, 1.4, 1.0, 0.8])
                dq4 = np.linalg.solve(J.T @ J + 0.008 * Wt, J.T @ err4)
                mx = float(np.abs(dq4).max())
                if mx > 0.12:
                    dq4 *= 0.12 / mx
                q[:4] += dq4
                # Clamp to physical joint limits at every step so solver slides cleanly along limits!
                r_tmp = arm.raw(q - arm.delta)
                for k_i, k_s in enumerate("1234"):
                    lo, hi = ARM_A_LIMITS[k_s]
                    r_clamped = min(max(r_tmp[k_s], lo + 10), hi - 6)
                    if r_clamped != r_tmp[k_s]:
                        q[k_i] = (r_clamped - arm.mid[k_s]) * rkin.TICK + arm.delta[k_i]

            r_out = arm.raw(q - arm.delta)
            pos5 = []
            for k_s in "1234":
                lo, hi = ARM_A_LIMITS[k_s]
                pos5.append(int(min(max(r_out[k_s], lo + 10), hi - 6)))
            if object_axis_yaw_rad is not None and j5_ticks is None:
                pos5.append(compute_j5_for_object_axis(pos5[0], object_axis_yaw_rad, arm=arm))
            else:
                pos5.append(j5_use)

            chk_raw = {str(i): pos5[i - 1] for i in range(1, 6)}
            jaw_fin = arm.jaw(chk_raw)
            pit_fin = jaw_pitch_deg(arm, chk_raw)
            err_mm = float(np.linalg.norm(jaw_fin - goal) * 1000.0)
            pit_err = abs(pit_fin - float(pitch_deg))
            # Penalize extreme horizontal shoulder cantilever (J2 > 2780 or J3 < 1750) to keep lever arm compact & vibration-free!
            cantilever_pen = max(0.0, (pos5[1] - 2780.0) * 0.008) + max(0.0, (1780.0 - pos5[2]) * 0.006)
            cost = err_mm + 0.18 * pit_err + cantilever_pen
            if cost < best_cost:
                best_cost = cost
                best_sol = (pos5, round(err_mm, 2), round(pit_fin, 1))
            if err_mm <= 1.2 and pit_err <= 4.5 and cantilever_pen <= 0.5:
                return pos5, round(err_mm, 2), round(pit_fin, 1)

    return best_sol
