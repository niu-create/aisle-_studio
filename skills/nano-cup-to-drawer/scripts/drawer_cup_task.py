#!/usr/bin/env python3
"""drawer_cup_task.py: Bimanual + Holonomic Omni-Base Autonomous Controller for Adora Nano.

Scenario:
  1. Right Arm A grasps the upright paper cup from the right-front platform/box (`step-pick-cup`).
  2. Left Arm B grasps the front cabinet's horizontal U-handle (wrist rotated 90 deg for vertical jaw pinch)
     and pulls the drawer open linearly together with the holonomic omni-base (`step-open-drawer`).
  3. Omni-base shifts laterally so Right Arm A aligns over the pulled-out open drawer cavity,
     lowers the upright paper cup gently onto the drawer floor, releases, and lifts vertically clear (`step-place-cup`).
  4. Closes the drawer smoothly with contact-load & 2D LiDAR verification (`step-close-drawer` / `run`).

Design Principles (AGENTS.md & TidyBot Architecture):
  - Directly reuses proven STS3215 motion control (`ACC=6`, coordinated per-joint speed `move_smooth`,
    stepped load-sensing `grip_close`, wheel zero-torque interlocks, and `/tmp/dora_stop` emergency latch)
    from `tidy_sort.py` and `analytical_ik.py`.
  - Strict Arm A / Arm B bus isolation (zero silent fallback from B to A) and live EEPROM limit enforcement
    (including Left Arm B `J3 <= 2939` EEPROM max and all servo temperatures `< 45 C`).
  - Live 3-camera (`Head 2609078`, `RightWrist 2609080`, `LeftWrist 2609056`) + 2D LiDAR (`CP2102`)
    3D stereo/plane localization — no hardcoded PID or stale single-run world coordinates.
"""
import argparse
import base64
import contextlib
import json
import math
import os
import pathlib
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

THIS_DIR = pathlib.Path(__file__).resolve().parent
PROJECT_ROOT = THIS_DIR.parent
VISION_LIB = THIS_DIR / "session" / "vision_lib"
if VISION_LIB.is_dir() and str(VISION_LIB) not in sys.path:
    sys.path.insert(0, str(VISION_LIB))

_CANDIDATE_MODULE_DIRS = [
    THIS_DIR,
    THIS_DIR.parent / "robot",
    THIS_DIR.parent / ".vendor",
    PROJECT_ROOT.parent / "octos-service" / "octos-data" / "profiles" / "nano" / "data" / "skills" / "nano-clean-trash" / "scripts",
    PROJECT_ROOT.parent / "octos-service" / "octos-data" / "profiles" / "nano" / "data" / "skills" / "nano-mobile-grasp" / "scripts",
    PROJECT_ROOT.parent / "octos-service" / "octos-data" / "profiles" / "nano" / "data" / "skills" / "nano-right-ground-grasp" / "robot",
]
for _d in reversed(_CANDIDATE_MODULE_DIRS):
    if _d.is_dir() and str(_d) not in sys.path:
        sys.path.insert(0, str(_d))


def _locate_sts_py() -> pathlib.Path:
    for cand in (
        THIS_DIR.parent / "robot" / "sts.py",
        THIS_DIR / "robot" / "sts.py",
        PROJECT_ROOT.parent / "octos-service" / "octos-data" / "profiles" / "nano" / "data" / "skills" / "nano-right-ground-grasp" / "robot" / "sts.py",
    ):
        if cand.is_file():
            return cand
    raise FileNotFoundError("Cannot locate bundled robot/sts.py")

import cv2  # noqa: E402
import numpy as np  # noqa: E402
from PIL import Image  # noqa: E402

import analytical_ik as aik  # noqa: E402
import lidar_nav as ln  # noqa: E402
import multi_cam_locator as mcl  # noqa: E402
import probe  # noqa: E402
import rkin  # noqa: E402
import tidy_perception as tp  # noqa: E402
from camera_link import cameras as pause_dora_stream  # noqa: E402
from inspect_scene import read as ssh_read  # noqa: E402

SESSION_ROOT = THIS_DIR.parent / "output" / "session"

# Verified physical serial buses on orangepiaipro-20t (192.168.1.217 / 192.168.1.164 auto-resolved)
PORT_BASE = "/dev/serial/by-id/usb-1a86_USB_Single_Serial_5B79015686-if00"
PORT_A = "/dev/serial/by-id/usb-1a86_USB_Single_Serial_5B8E112751-if00"
PORT_B = "/dev/serial/by-id/usb-1a86_USB_Single_Serial_5B79018536-if00"
PORT_LIDAR = "/dev/serial/by-id/usb-Silicon_Labs_CP2102_USB_to_UART_Bridge_Controller_0001-if00-port0"

CAM_SERIALS = {
    "head": "2609068",
    "rwrist": "2609080",
    "lwrist": "2609056",
}

# LiDAR sensor origin in chassis base_link (+X forward, +Y left, Z=0 floor), 5.3 cm ahead of URDF head_mount (0.075m)
LIDAR_XY_IN_CHASSIS = np.array([0.128, 0.012], dtype=float)
CHASSIS_FRONT_BUMPER_X = 0.190  # from base_body.stl max(X) = +0.1900 m

# Calibrated joint limits (matching live EEPROM reads on 5B8E112751 and 5B79018536)
ARM_A_EEPROM_LIMITS = {
    1: (1159, 2860),
    2: (923, 3101),
    3: (887, 3137),
    4: (837, 3134),
    5: (748, 3346),
    6: (960, 2164),
}
ARM_B_EEPROM_LIMITS = {
    1: (1169, 3028),
    2: (900, 3200),
    3: (798, 2939),   # Note: live EEPROM max on Arm B J3 is 2939!
    4: (873, 3166),
    5: (727, 3344),
    6: (2026, 3214),
}
GIMBAL_EEPROM_LIMITS = {
    10: (1750, 2370),  # Intersection of 217 (1750..2370) & 164 (1647..2447) EEPROM pan limits
    11: (1700, 2450),  # Intersection of 217 (1700..2450) & 164 (1600..2500) EEPROM tilt limits
}
HEAD_CAMERA_ORIGIN_CHASSIS = np.array([0.088, 0.000, 0.401], dtype=float)

# Cross-verified Arm B <-> Arm A kinematic zero offset (verified to <5mm via Head + LWrist + LiDAR fusion)
OFFSET_B_MINUS_A = [-118, 186, -48, 65, -29]

# Safe folded & carry poses (all strictly inside live EEPROM limits!)
OBS_A = [2038, 965, 3118, 2644, 2093]
CARRY_CUP_SIDE_A = [2048, 1140, 3060, 2320, 2093]  # x_rk~0.22m, z_rk~+0.045m, pitch~-40 deg (upright cup!)
SAFE_OBS_B = [1928, 1080, 2915, 2790, 2064]        # J3=2915 <= 2939 EEPROM max, compact jaw_x=0.220m!

GRIP_OPEN_A_CUP = 2045
GRIP_CLOSE_A_CUP = 1025
GRIP_PUSH_CLOSED_A = 1040

GRIP_OPEN_B = 2760
GRIP_CLOSE_B = 2045
GRIP_PUSH_CLOSED_B = 2060

J5_A_HORIZONTAL_JAWS = 2093
J5_B_HORIZONTAL_JAWS = 2064
J5_A_FOR_B_VERTICAL_JAWS = 2093 - 1024  # -> J5_B = 1040 (-90 deg roll: parallel jaws pinch TOP & BOTTOM!)


# ---------------------------------------------------------------------------
# 1. Kinematics, Safety Validation & Trajectory Builders
# ---------------------------------------------------------------------------
def arm_a_to_b_pos5(pos5_a):
    return [int(round(pos5_a[i])) + OFFSET_B_MINUS_A[i] for i in range(5)]


def arm_b_to_a_pos5(pos5_b):
    return [int(round(pos5_b[i])) - OFFSET_B_MINUS_A[i] for i in range(5)]


def validate_arm_waypoints(wps, arm_side, margin=8, max_step_ticks=420, start_pos5=None):
    """Validate every 5-DoF waypoint against live EEPROM limits and continuity."""
    if arm_side not in ("A", "B"):
        raise ValueError(f"Unknown arm_side: {arm_side!r}")
    if not wps:
        raise ValueError("Empty waypoint list")
    limits = ARM_A_EEPROM_LIMITS if arm_side == "A" else ARM_B_EEPROM_LIMITS
    prev = list(start_pos5[:5]) if start_pos5 is not None else None
    for idx, wp in enumerate(wps):
        if len(wp) != 5:
            raise ValueError(f"Waypoint {idx} must have 5 joints, got {len(wp)}")
        for j_idx in range(5):
            lo, hi = limits[j_idx + 1]
            val = int(wp[j_idx])
            if not (lo + margin <= val <= hi - margin):
                raise ValueError(
                    f"Arm {arm_side} waypoint {idx} J{j_idx+1}={val} outside safe EEPROM [{lo+margin}, {hi-margin}]"
                )
        if prev is not None:
            # At unpowered mechanical rest, Arm A J2 (~894 < 923) or Arm B J3 (~3095 > 2939) can sit outside EEPROM bounds
            deltas = []
            for j_idx in range(5):
                lo, hi = limits[j_idx + 1]
                p_clamped = max(lo, min(hi, int(prev[j_idx]))) if idx == 0 else int(prev[j_idx])
                deltas.append(abs(int(wp[j_idx]) - p_clamped))
            step = max(deltas)
            if step > max_step_ticks:
                raise ValueError(f"Arm {arm_side} waypoint {idx} jump {step} ticks > {max_step_ticks}")
        prev = [int(v) for v in wp]
    return True


def validate_gripper_goal(goal, arm_side):
    if arm_side not in ("A", "B"):
        raise ValueError(f"Unknown arm_side: {arm_side!r}")
    lo, hi = (ARM_A_EEPROM_LIMITS if arm_side == "A" else ARM_B_EEPROM_LIMITS)[6]
    g = int(goal)
    if not (lo <= g <= hi):
        raise ValueError(f"Arm {arm_side} gripper goal {g} outside EEPROM [{lo}, {hi}]")
    return g


def solve_ik_checked(xyz_rkin, pitch_deg, arm_side="A", j5_a_ticks=J5_A_HORIZONTAL_JAWS, seed_pos5=None, max_err_mm=4.5):
    """Solve 5-DoF pose IK in Arm A or Arm B local `rkin` frame and verify limits & residual."""
    if arm_side not in ("A", "B"):
        raise ValueError(f"Unknown arm_side: {arm_side!r}")
    seed_a = arm_b_to_a_pos5(seed_pos5) if (arm_side == "B" and seed_pos5 is not None) else seed_pos5
    pos5_a, err_mm, pitch_used = aik.solve_pose_ik(
        xyz_rkin,
        pitch_deg=float(pitch_deg),
        j5_ticks=int(j5_a_ticks),
        seed_pos5=seed_a,
        allow_pitch_relax=False,
    )
    if float(err_mm) > float(max_err_mm):
        raise ValueError(
            f"Arm {arm_side} IK residual {err_mm:.2f} mm > {max_err_mm} mm at xyz={xyz_rkin}, pitch={pitch_deg}"
        )
    pos5 = arm_a_to_b_pos5(pos5_a) if arm_side == "B" else [int(v) for v in pos5_a]
    validate_arm_waypoints([pos5], arm_side=arm_side, margin=8, max_step_ticks=9999)
    return pos5, float(err_mm), float(pitch_used)


def build_cartesian_line_wps(
    xyz_start,
    xyz_end,
    pitch_deg,
    arm_side="A",
    j5_a_ticks=J5_A_HORIZONTAL_JAWS,
    seed_pos5=None,
    step_m=0.020,
    max_step_ticks=280,
):
    """Interpolate a straight 3D Cartesian segment in `rkin` coordinates with seeded IK & limit checks."""
    p0 = np.asarray(xyz_start, dtype=float)
    p1 = np.asarray(xyz_end, dtype=float)
    dist = float(np.linalg.norm(p1 - p0))
    n = max(1, int(math.ceil(dist / float(step_m))))
    wps = []
    cur_seed = seed_pos5
    worst_err = 0.0
    for k in range(1, n + 1):
        pt = p0 + (p1 - p0) * (k / n)
        pos5, err_mm, _ = solve_ik_checked(
            pt.tolist(),
            pitch_deg=pitch_deg,
            arm_side=arm_side,
            j5_a_ticks=j5_a_ticks,
            seed_pos5=cur_seed,
        )
        wps.append(pos5)
        cur_seed = pos5
        worst_err = max(worst_err, err_mm)
    validate_arm_waypoints(wps, arm_side=arm_side, margin=8, max_step_ticks=max_step_ticks, start_pos5=seed_pos5)
    return wps, worst_err


def build_unfold_to_pose_wps(
    cur5,
    goal_xyz_rkin,
    goal_pitch_deg,
    arm_side="A",
    j5_a_ticks=J5_A_HORIZONTAL_JAWS,
    standoff_x=0.224,
):
    """Shoulder-first folded-elbow unfold from a tucked pose (`OBS_A` / `SAFE_OBS_B`) to `goal_xyz_rkin`.
    Keeps elbow `J3` and wrist `J4` folded tightly inward while shoulder `J2` lowers first, eliminating
    the forward-bulging arc completely (`peak jaw_x <= max(start_x, goal_x) + 2 mm`), then runs 3D straight
    Cartesian interpolation to `goal_xyz_rkin`.
    """
    gx, gy, gz = [float(v) for v in goal_xyz_rkin]
    if arm_side == "A":
        x_entry = max(0.220, min(float(standoff_x), gx))
        z_entry = max(gz, -0.015)
        p_entry_pitch = float(goal_pitch_deg)
        j3_fold, j4_fold = 3090, 2650
    else:
        x_entry = max(0.224, min(max(float(standoff_x), 0.224), max(gx, 0.224)))
        z_entry = max(-0.045, min(0.015, gz))
        p_entry_pitch = float(goal_pitch_deg)
        j3_fold, j4_fold = 2915, 2860

    limits = ARM_A_EEPROM_LIMITS if arm_side == "A" else ARM_B_EEPROM_LIMITS
    c = [max(limits[i + 1][0] + 8, min(limits[i + 1][1] - 8, int(cur5[i]))) for i in range(5)]
    entry_pos5, _, _ = solve_ik_checked(
        [x_entry, gy, z_entry],
        pitch_deg=p_entry_pitch,
        arm_side=arm_side,
        j5_a_ticks=j5_a_ticks,
        seed_pos5=c,
    )

    # 1) Turn J1 & J5 while folded high -> 2) Lower shoulder J2 while J3/J4 stay folded inward -> 3) Uncurl J3/J4 to entry_pos5
    stage_turn = [entry_pos5[0], c[1], max(c[2], min(j3_fold, entry_pos5[2])), max(c[3], min(j4_fold, entry_pos5[3])), entry_pos5[4]]
    if entry_pos5[1] > c[1] + 220 and c[3] > entry_pos5[3] + 250:
        stage_sh = [entry_pos5[0], entry_pos5[1], j3_fold, max(c[3], j4_fold), entry_pos5[4]]
        key_wps = (stage_turn, stage_sh, entry_pos5)
    else:
        key_wps = (stage_turn, entry_pos5)

    wps = []
    for target_wp in key_wps:
        prev = wps[-1] if wps else c
        max_d = max(abs(int(b) - int(a)) for a, b in zip(prev, target_wp))
        n_sub = max(1, int(math.ceil(max_d / 220.0)))
        for s in range(1, n_sub + 1):
            wps.append([int(round(prev[i] + (target_wp[i] - prev[i]) * (s / n_sub))) for i in range(5)])

    # 4) 3D straight-line Cartesian segment from `(x_entry, gy, z_entry)` to `(gx, gy, gz)`
    p0 = np.array([x_entry, gy, z_entry], dtype=float)
    p1 = np.array([gx, gy, gz], dtype=float)
    dist = float(np.linalg.norm(p1 - p0))
    if dist > 0.002:
        n_cart = max(1, int(math.ceil(dist / 0.016)))
        seed = wps[-1]
        for k in range(1, n_cart + 1):
            pt = p0 + (p1 - p0) * (k / n_cart)
            pos5, _, _ = solve_ik_checked(
                pt.tolist(),
                pitch_deg=goal_pitch_deg,
                arm_side=arm_side,
                j5_a_ticks=j5_a_ticks,
                seed_pos5=seed,
            )
            wps.append(pos5)
            seed = pos5

    validate_arm_waypoints(wps, arm_side=arm_side, margin=8, max_step_ticks=290, start_pos5=c)
    return wps


def build_safe_fold_wps(cur5, goal5, arm_side="A"):
    """Wrist-curl-first smooth fold into `OBS_A` / `CARRY_CUP_SIDE_A` / `SAFE_OBS_B` without forward swing!
    When folding up from a low forward pose (`J2 > 1800, J4 < 1800`), curls `J3` and `J4` inward FIRST while `J2` is
    still down, then raises shoulder `J2`, then aligns `J1/J5`.
    """
    limits = ARM_A_EEPROM_LIMITS if arm_side == "A" else ARM_B_EEPROM_LIMITS
    c = [max(limits[i + 1][0] + 8, min(limits[i + 1][1] - 8, int(cur5[i]))) for i in range(5)]
    g = [int(v) for v in goal5[:5]]
    wps = []
    if c[1] > g[1] + 450 and c[3] < g[3] - 450:
        # Reverse of shoulder-first unfold: curl wrist & elbow inward first, then raise shoulder!
        wps.append([c[0], c[1], g[2], g[3], c[4]])
        wps.append([c[0], g[1], g[2], g[3], c[4]])
    else:
        hi_j2 = min(limits[2][1] - 10, g[1] + 340)
        hi_j3 = max(limits[3][0] + 10, g[2] - 260)
        if c[1] > hi_j2 + 50 or c[2] < hi_j3 - 50:
            wps.append([c[0], hi_j2 if c[1] > hi_j2 else c[1], hi_j3 if c[2] < hi_j3 else c[2], c[3], c[4]])
    base = wps[-1] if wps else c
    if max(abs(base[0] - g[0]), abs(base[3] - g[3]), abs(base[4] - g[4])) > 25:
        wps.append([g[0], base[1], base[2], g[3], g[4]])
    wps.append(g)
    dense = []
    prev = c
    for wp in wps:
        max_d = max(abs(int(b) - int(a)) for a, b in zip(prev, wp))
        n_sub = max(1, int(math.ceil(max_d / 240.0)))
        for s in range(1, n_sub + 1):
            interp = [int(round(prev[i] + (wp[i] - prev[i]) * (s / n_sub))) for i in range(5)]
            dense.append(interp)
        prev = wp
    validate_arm_waypoints(dense, arm_side=arm_side, margin=8, max_step_ticks=300, start_pos5=c)
    return dense


def arm_fk_in_chassis(pos5, arm_side="A"):
    ra = aik.get_arm_a()
    p5_a = arm_b_to_a_pos5(pos5) if arm_side == "B" else [int(v) for v in pos5[:5]]
    jaw_rk = ra.jaw({str(i + 1): p5_a[i] for i in range(5)})
    base_off = mcl.B_IN_CHASSIS if arm_side == "B" else mcl.A_IN_CHASSIS
    return jaw_rk, base_off + jaw_rk


def solve_gaze_for_arm_pose(pos5, arm_side="A"):
    """Compute calibrated Head gimbal `[pan, tilt]` that keeps the Head camera continuously watching
    the active arm's 3D end-effector `(X, Y, Z)` in `base_link`, clamped strictly inside `GIMBAL_EEPROM_LIMITS`.
    """
    _, p_hand = arm_fk_in_chassis(pos5, arm_side=arm_side)
    dx = max(0.14, float(p_hand[0] - HEAD_CAMERA_ORIGIN_CHASSIS[0]))
    dy = float(p_hand[1] - HEAD_CAMERA_ORIGIN_CHASSIS[1])
    dz = float(p_hand[2] - HEAD_CAMERA_ORIGIN_CHASSIS[2])
    az_deg = math.degrees(math.atan2(dy, dx))
    el_deg = math.degrees(math.atan2(dz, max(0.16, math.hypot(dx, dy))))
    pan = int(round(1953.0 - 11.378 * az_deg))
    tilt = int(round(2321.0 + 9.2 * (el_deg + 29.1)))
    lo10, hi10 = GIMBAL_EEPROM_LIMITS[10]
    lo11, hi11 = GIMBAL_EEPROM_LIMITS[11]
    return [
        max(lo10 + 30, min(hi10 - 35, pan)),
        max(2235, min(hi11 - 75, max(lo11 + 40, tilt))),
    ]


def build_gaze_wps(dense_wps, arm_side="A"):
    """Generate 1-to-1 `[pan, tilt]` gaze waypoints synchronized with `dense_wps`."""
    return [solve_gaze_for_arm_pose(wp, arm_side=arm_side) for wp in dense_wps]


def validate_gaze_waypoints(gaze_wps, n_expected=None, margin=22):
    if gaze_wps is None:
        return
    if n_expected is not None and len(gaze_wps) != int(n_expected):
        raise ValueError(f"gaze_wps length {len(gaze_wps)} != wps length {n_expected}")
    lo10, hi10 = GIMBAL_EEPROM_LIMITS[10]
    lo11, hi11 = GIMBAL_EEPROM_LIMITS[11]
    for idx, gp in enumerate(gaze_wps):
        if len(gp) != 2:
            raise ValueError(f"Invalid gaze waypoint at {idx}: {gp}")
        p10, p11 = int(gp[0]), int(gp[1])
        if not (lo10 + margin <= p10 <= hi10 - margin):
            raise ValueError(f"Gimbal pan {p10} out of safe EEPROM range [{lo10+margin}, {hi10-margin}] at idx {idx}")
        if not (lo11 + margin <= p11 <= hi11 - margin):
            raise ValueError(f"Gimbal tilt {p11} out of safe EEPROM range [{lo11+margin}, {hi11-margin}] at idx {idx}")


def focus_head_on_arm_pose(sess, pos5, arm_side="A", speed=370):
    """Turn head smoothly toward the arm about to work and keep gimbal torque active for seamless tracking."""
    pan_g, tilt_g = solve_gaze_for_arm_pose(pos5, arm_side=arm_side)
    return sess.call({"op": "set_gimbal", "pan": pan_g, "tilt": tilt_g, "speed": int(speed), "release": False})


def move_arm_with_gaze(
    sess,
    arm_side,
    cur5,
    keyframes5,
    max_step=235,
    cruise_speed=155,
    tol=24,
    grip_cap=None,
    grip_hold=None,
    track_gaze=True,
):
    """Interpolate validated 5-DoF joint waypoints and execute `move_smooth` with real-time synchronized head gaze."""
    wps = build_dense_joint_wps(cur5, keyframes5, arm_side=arm_side, max_step=max_step)
    cmd = {
        "op": "move_smooth",
        "arm": arm_side,
        "wps": wps,
        "cruise_speed": int(cruise_speed),
        "tol": int(tol),
    }
    if grip_cap is not None:
        cmd["grip_cap"] = int(grip_cap)
    if grip_hold is not None:
        cmd["grip_hold"] = dict(grip_hold)
    if track_gaze:
        cmd["gaze_wps"] = build_gaze_wps(wps, arm_side=arm_side)
    return sess.call(cmd)


def wrist_cam_ray_in_chassis(u640, v640, pos5, arm_side="A"):
    """Compute `(origin_chassis, unit_dir_chassis)` for either Right-Wrist (`A`) or Left-Wrist (`B`) centered camera."""
    ra = aik.get_arm_a()
    p5_a = arm_b_to_a_pos5(pos5) if arm_side == "B" else [int(v) for v in pos5[:5]]
    pc_arm, Rc_arm = aik.rwrist_cam_pose_in_arm(p5_a, arm=ra)
    origin = (mcl.B_IN_CHASSIS if arm_side == "B" else mcl.A_IN_CHASSIS) + pc_arm
    intr = aik.RWRIST_INTR_640
    ray_c = np.array([(float(u640) - intr["cx"]) / intr["fx"], (float(v640) - intr["cy"]) / intr["fy"], 1.0], dtype=float)
    ray_b = Rc_arm @ ray_c
    return origin, ray_b / max(float(np.linalg.norm(ray_b)), 1e-9)


# ---------------------------------------------------------------------------
# 2. Multi-View Perception & 2D LiDAR Plane Geometry
# ---------------------------------------------------------------------------
def parse_lidar_chassis_points(lidar_hex):
    """Parse raw YDLIDAR Tmini hex buffer into chassis `base_link` XY points `(N, 2)`."""
    if not lidar_hex:
        return np.zeros((0, 2), dtype=float)
    angs, rngs = ln.parse_ydlidar_tmini_packets(bytes.fromhex(lidar_hex), min_range=0.08, max_range=2.80)
    if len(angs) == 0:
        return np.zeros((0, 2), dtype=float)
    pts_lid = ln.scan_to_xy(angs, rngs)
    pts_ch = pts_lid + LIDAR_XY_IN_CHASSIS[None, :]
    # Mask out robot's own chassis & folded arms footprint (`x < 0.25` and `|y| < 0.30`)
    keep = ~((pts_ch[:, 0] < 0.255) & (np.abs(pts_ch[:, 1]) < 0.295))
    return pts_ch[keep]


def measure_lidar_front_surfaces(pts_chassis):
    """Extract front bumper clearance, right-side box distance, left-side cabinet distance & surface yaw angle."""
    if len(pts_chassis) < 40:
        return {"ok": False, "n_pts": int(len(pts_chassis))}
    front = pts_chassis[(pts_chassis[:, 0] > 0.255) & (pts_chassis[:, 0] < 0.95) & (np.abs(pts_chassis[:, 1]) < 0.42)]
    min_x = float(np.percentile(front[:, 0], 5)) if len(front) >= 5 else 1.50
    bumper_clear_m = min_x - CHASSIS_FRONT_BUMPER_X

    right_pts = front[(front[:, 1] >= -0.36) & (front[:, 1] <= -0.04) & (front[:, 0] >= 0.28) & (front[:, 0] < 0.68)]
    left_pts = front[(front[:, 1] >= 0.08) & (front[:, 1] <= 0.38) & (front[:, 0] >= 0.30) & (front[:, 0] < 0.72)]

    out = {
        "ok": True,
        "n_pts": int(len(pts_chassis)),
        "min_front_x_m": round(min_x, 4),
        "bumper_clearance_m": round(bumper_clear_m, 4),
        "right_box_x_m": round(float(np.median(right_pts[:, 0])), 4) if len(right_pts) >= 8 else None,
        "left_cabinet_x_m": round(float(np.median(left_pts[:, 0])), 4) if len(left_pts) >= 6 else None,
        "surface_yaw_deg": None,
    }
    # Fit line x = m*y + c on whichever flat front surface has >= 8 points within a 5cm depth band
    for side_name, sub in (("left_cabinet", left_pts), ("right_box", right_pts)):
        if len(sub) >= 6:
            x_med = float(np.median(sub[:, 0]))
            inliers = sub[np.abs(sub[:, 0] - x_med) <= 0.035]
            if len(inliers) >= 6 and (inliers[:, 1].max() - inliers[:, 1].min()) >= 0.045:
                m_slope, _ = np.polyfit(inliers[:, 1], inliers[:, 0], 1)
                out["surface_yaw_deg"] = round(math.degrees(math.atan(float(m_slope))), 2)
                out["yaw_source"] = side_name
                break
    return out


def detect_cup_2d(rgb, prefer_uv=None, min_conf=0.22, allow_hsv_fallback=True, roi_box=None):
    """Detect the upright paper cup in a 640x480 RGB image using YOLOv8n (`cls=41 cup`) with optional close-range wrist HSV fallback."""
    if rgb is None:
        return None
    dets = tp._YOLO.detect(rgb)
    cups = []
    for d in dets:
        if int(d["cls"]) != 41 or float(d.get("conf", 0.0)) < float(min_conf):
            continue
        if roi_box is not None:
            rx1, ry1, rx2, ry2 = roi_box
            bx1, by1, bx2, by2 = [float(v) for v in d["bbox"]]
            cx_d = 0.5 * (bx1 + bx2)
            if not (rx1 <= cx_d <= rx2 and ry1 <= by2 <= ry2):
                continue
        cups.append(d)
    if cups:
        if prefer_uv is not None:
            cups.sort(key=lambda d: math.hypot(d["uv"][0] - prefer_uv[0], d["uv"][1] - prefer_uv[1]))
        else:
            cups.sort(key=lambda d: float(d["conf"]), reverse=True)
        best = cups[0]
        x1, y1, x2, y2 = [float(v) for v in best["bbox"]]
        cx = 0.5 * (x1 + x2)
        cy_waist = y1 + 0.56 * (y2 - y1)
        return {
            "source": "yolo_cup",
            "conf": round(float(best["conf"]), 3),
            "bbox": [round(x1, 1), round(y1, 1), round(x2, 1), round(y2, 1)],
            "uv_waist": [round(cx, 1), round(cy_waist, 1)],
            "uv_rim": [round(cx, 1), round(y1 + 0.14 * (y2 - y1), 1)],
            "uv_bottom": [round(cx, 1), round(y2, 1)],
            "width_px": round(max(1.0, x2 - x1), 1),
            "height_px": round(max(1.0, y2 - y1), 1),
        }

    if not allow_hsv_fallback:
        return None

    # Close-range wrist camera fallback when cup fills foreground (YOLO can miss ultra-close uncropped cups):
    hsv = cv2.cvtColor(rgb, cv2.COLOR_RGB2HSV)
    # White paper cup body (`S <= 48, V >= 162`), excluding top window/floor (`v < 175`) and bottom gripper fingers (`v > 350`)
    mask = ((hsv[:, :, 1] <= 48) & (hsv[:, :, 2] >= 162)).astype(np.uint8) * 255
    mask[:175, :] = 0
    mask[350:, :] = 0
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((5, 5), np.uint8))
    num, _, stats, centroids = cv2.connectedComponentsWithStats(mask)
    best_cc = None
    best_score = -1.0
    for lbl in range(1, num):
        x, y, w, h, area = [int(v) for v in stats[lbl]]
        if area < 900 or w < 32 or h < 32 or w > 340:
            continue
        aspect = h / float(max(w, 1))
        if not (0.55 <= aspect <= 2.2):
            continue
        cu, cv_pt = float(centroids[lbl][0]), float(centroids[lbl][1])
        dist_pen = math.hypot(cu - (prefer_uv[0] if prefer_uv else 340.0), cv_pt - (prefer_uv[1] if prefer_uv else 220.0))
        if dist_pen > 220.0:
            continue
        sc = float(area) - 6.0 * dist_pen
        if sc > best_score:
            best_score = sc
            best_cc = (x, y, x + w, y + h, cu, cv_pt)
    if best_cc is None:
        return None
    x1, y1, x2, y2, cu, _ = best_cc
    return {
        "source": "wrist_white_cup_cc",
        "conf": 0.55,
        "bbox": [x1, y1, x2, y2],
        "uv_waist": [round(cu, 1), round(y1 + 0.55 * (y2 - y1), 1)],
        "uv_rim": [round(cu, 1), round(y1 + 0.14 * (y2 - y1), 1)],
        "uv_bottom": [round(cu, 1), round(float(y2), 1)],
        "width_px": round(float(x2 - x1), 1),
        "height_px": round(float(y2 - y1), 1),
    }


def detect_brown_handle_2d(rgb, search_ymin=0, search_ymax=440):
    """Detect the horizontal dark reddish-brown U-handle (`H in [0..18] U [166..180], S>=82, V in [40..142]`)
    embedded inside a brighter cream-white plastic drawer panel (`S<=55, V>=135`, contrast dV >= 40).
    Rejects warm cabinet shadows, cardboard box edges, and red arm wires.
    """
    if rgb is None:
        return []
    hsv = cv2.cvtColor(rgb, cv2.COLOR_RGB2HSV)
    H = hsv[:, :, 0]
    S = hsv[:, :, 1]
    V = hsv[:, :, 2]
    brown = (((H <= 18) | (H >= 166)) & (S >= 82) & (V >= 40) & (V <= 142)).astype(np.uint8) * 255
    if search_ymin > 0:
        brown[: int(search_ymin), :] = 0
    if search_ymax < brown.shape[0]:
        brown[int(search_ymax) :, :] = 0
    # Mask bottom-right self-arm servo wires
    brown[360:, 530:] = 0
    brown = cv2.morphologyEx(brown, cv2.MORPH_CLOSE, np.ones((3, 9), np.uint8))
    brown = cv2.morphologyEx(brown, cv2.MORPH_OPEN, np.ones((3, 5), np.uint8))

    cream_white = (S <= 55) & (V >= 132)
    num, _, stats, centroids = cv2.connectedComponentsWithStats(brown)
    cands = []
    img_h, img_w = brown.shape
    for lbl in range(1, num):
        x, y, w, h, area = [int(v) for v in stats[lbl]]
        if area < 150 or w < 30 or h < 6 or h > 68:
            continue
        aspect = w / float(max(h, 1))
        if aspect < 2.1:
            continue
        # Handle must sit ON a cream-white drawer panel (both left/right and below/above neighborhood bright & low-saturation)
        pad_x, pad_y = max(12, w // 3), max(14, h)
        rx0, ry0 = max(0, x - pad_x), max(0, y - pad_y)
        rx1, ry1 = min(img_w, x + w + pad_x), min(img_h, y + h + pad_y)
        patch_white = cream_white[ry0:ry1, rx0:rx1]
        white_ratio = float(np.mean(patch_white)) if patch_white.size > 0 else 0.0
        # Check left & right flanks specifically (the drawer panel extends horizontally on both sides of the centered handle!)
        lx0, lx1 = max(0, x - max(18, w // 2)), max(0, x - 2)
        gx0, gx1 = min(img_w, x + w + 2), min(img_w, x + w + max(18, w // 2))
        flank_y0, flank_y1 = max(0, y - 4), min(img_h, y + h + 14)
        left_white = float(np.mean(cream_white[flank_y0:flank_y1, lx0:lx1])) if lx1 > lx0 else 0.0
        right_white = float(np.mean(cream_white[flank_y0:flank_y1, gx0:gx1])) if gx1 > gx0 else 0.0
        if white_ratio < 0.30 or left_white < 0.35 or right_white < 0.35:
            continue
        handle_v = float(np.median(V[y : y + h, x : x + w]))
        panel_vals = V[ry0:ry1, rx0:rx1][patch_white]
        panel_v = float(np.median(panel_vals)) if panel_vals.size > 0 else 0.0
        if panel_v - handle_v < 42.0:
            continue
        cu, cv_pt = float(centroids[lbl][0]), float(centroids[lbl][1])
        cands.append({
            "uv": [round(cu, 1), round(cv_pt, 1)],
            "bbox": [x, y, x + w, y + h],
            "width_px": w,
            "height_px": h,
            "area": area,
            "aspect": round(aspect, 2),
            "white_ratio": round(white_ratio, 3),
            "contrast_dv": round(panel_v - handle_v, 1),
        })
    cands.sort(key=lambda c: c["area"], reverse=True)
    return cands


def localize_cup_3d(head_rgb, rwrist_rgb, gimbal_pan, gimbal_tilt, arm_a_pos5, lidar_info=None, box_z_prior=0.155):
    """Fuse Head + RightWrist + LiDAR to localize the upright paper cup `(X, Y, Z_waist, Z_base)` in `base_link`."""
    det_h = detect_cup_2d(head_rgb, allow_hsv_fallback=False, roi_box=(210, 190, 585, 478))
    det_w = detect_cup_2d(rwrist_rgb, allow_hsv_fallback=True)

    if det_h is not None and det_w is not None:
        oh, dh = aik.head_uv_to_chassis_ray(det_h["uv_waist"][0], det_h["uv_waist"][1], gimbal_pan, gimbal_tilt)
        ow, dw = wrist_cam_ray_in_chassis(det_w["uv_waist"][0], det_w["uv_waist"][1], arm_a_pos5, arm_side="A")
        mid, skew = aik.triangulate_two_rays(oh, dh, ow, dw, max_skew_m=0.065)
        if mid is not None and 0.20 <= float(mid[0]) <= 0.75:
            z_waist = float(mid[2])
            return {
                "found": True,
                "method": "head_rwrist_stereo",
                "skew_m": round(float(skew), 4),
                "xyz_waist_chassis_m": [round(float(mid[0]), 4), round(float(mid[1]), 4), round(z_waist, 4)],
                "z_base_est_m": round(max(0.0, z_waist - 0.038), 4),
                "head_det": det_h,
                "rwrist_det": det_w,
            }

    if det_h is not None:
        # Use box-top ray intersection cross-checked with LiDAR box front + apparent cup rim width (~0.070m)
        ob, db = aik.head_uv_to_chassis_ray(det_h["uv_bottom"][0], det_h["uv_bottom"][1], gimbal_pan, gimbal_tilt)
        p_base = aik.intersect_ray_z_plane(ob, db, float(box_z_prior))
        ow_h, dw_h = aik.head_uv_to_chassis_ray(det_h["uv_waist"][0], det_h["uv_waist"][1], gimbal_pan, gimbal_tilt)
        if p_base is not None:
            t_w = float(np.dot(p_base[:2] - ow_h[:2], dw_h[:2]) / max(float(np.dot(dw_h[:2], dw_h[:2])), 1e-9))
            p_waist = ow_h + t_w * dw_h
            return {
                "found": True,
                "method": "head_box_plane_ray",
                "xyz_waist_chassis_m": [round(float(p_waist[0]), 4), round(float(p_waist[1]), 4), round(float(p_waist[2]), 4)],
                "z_base_est_m": round(float(box_z_prior), 4),
                "head_det": det_h,
            }

    if det_w is not None:
        ow, dw = wrist_cam_ray_in_chassis(det_w["uv_waist"][0], det_w["uv_waist"][1], arm_a_pos5, arm_side="A")
        # Estimate range from apparent cup width (`~0.064 m` mid-cup diameter)
        dist_est = max(0.11, min(0.45, 396.0 * 0.064 / max(det_w["width_px"], 20.0)))
        p_waist = ow + dist_est * dw
        return {
            "found": True,
            "method": "rwrist_apparent_width",
            "xyz_waist_chassis_m": [round(float(p_waist[0]), 4), round(float(p_waist[1]), 4), round(float(p_waist[2]), 4)],
            "z_base_est_m": round(max(0.0, float(p_waist[2]) - 0.038), 4),
            "rwrist_det": det_w,
        }

    return {"found": False}


def localize_drawer_handle_3d(head_rgb, lwrist_rgb, gimbal_pan, gimbal_tilt, arm_b_pos5, lidar_info=None):
    """Fuse LeftWrist + Head + 2D LiDAR cabinet front plane to localize the bottom drawer's brown U-handle."""
    cands_lw = detect_brown_handle_2d(lwrist_rgb, search_ymin=0, search_ymax=360)
    cands_hd = detect_brown_handle_2d(head_rgb, search_ymin=120, search_ymax=475)
    # In Head view, if BOTH top and bottom drawer handles are visible, pick the LOWER drawer handle (larger v)!
    if len(cands_hd) >= 2:
        cands_hd.sort(key=lambda c: float(c["uv"][1]), reverse=True)

    det_lw = cands_lw[0] if cands_lw else None
    det_hd = cands_hd[0] if cands_hd else None

    if det_hd is not None and det_lw is not None:
        oh, dh = aik.head_uv_to_chassis_ray(det_hd["uv"][0], det_hd["uv"][1], gimbal_pan, gimbal_tilt)
        ol, dl = wrist_cam_ray_in_chassis(det_lw["uv"][0], det_lw["uv"][1], arm_b_pos5, arm_side="B")
        mid, skew = aik.triangulate_two_rays(oh, dh, ol, dl, max_skew_m=0.070)
        if mid is not None and 0.20 <= float(mid[0]) <= 0.72:
            return {
                "found": True,
                "method": "head_lwrist_stereo",
                "skew_m": round(float(skew), 4),
                "xyz_handle_chassis_m": [round(float(mid[0]), 4), round(float(mid[1]), 4), round(float(mid[2]), 4)],
                "head_det": det_hd,
                "lwrist_det": det_lw,
            }

    x_cab = (lidar_info or {}).get("left_cabinet_x_m")
    # Handle protrudes ~1.8 cm forward (-X) from the flat cabinet front face
    x_handle_plane = (float(x_cab) - 0.018) if x_cab is not None else 0.405

    if det_lw is not None:
        ol, dl = wrist_cam_ray_in_chassis(det_lw["uv"][0], det_lw["uv"][1], arm_b_pos5, arm_side="B")
        if float(dl[0]) > 0.15:
            x_eff = max(float(ol[0]) + 0.068, x_handle_plane)
            t = (x_eff - float(ol[0])) / float(dl[0])
            if 0.05 <= t <= 0.65:
                pt = ol + t * dl
                return {
                    "found": True,
                    "method": "lwrist_lidar_plane" if x_cab is not None else "lwrist_prior_plane",
                    "xyz_handle_chassis_m": [round(float(pt[0]), 4), round(float(pt[1]), 4), round(float(pt[2]), 4)],
                    "lwrist_det": det_lw,
                }

    if det_hd is not None:
        oh, dh = aik.head_uv_to_chassis_ray(det_hd["uv"][0], det_hd["uv"][1], gimbal_pan, gimbal_tilt)
        if float(dh[0]) > 0.15:
            t = (x_handle_plane - float(oh[0])) / float(dh[0])
            if 0.12 <= t <= 0.95:
                pt = oh + t * dh
                return {
                    "found": True,
                    "method": "head_lidar_plane" if x_cab is not None else "head_prior_plane",
                    "xyz_handle_chassis_m": [round(float(pt[0]), 4), round(float(pt[1]), 4), round(float(pt[2]), 4)],
                    "head_det": det_hd,
                }

    return {"found": False}


# ---------------------------------------------------------------------------
# 3. 3-Camera SSH Preview Hub (`/frame/6`, `/frame/14`, `/frame/16`)
# ---------------------------------------------------------------------------
class TriCameraHub:
    """Hardware-topology-matched 3-camera hub over SSH (`RightWrist 2609080` on USB Bus 1;
    `Head 2609078` & `LeftWrist 2609056` sharing USB Bus 2).

    Keeps `rwrist` (USB Bus 1) streaming continuously at 640x480, and multiplexes USB Bus 2 cleanly between
    `head` (default) and `lwrist` so Bus 2 never opens two 640x480 UVC isochronous endpoints simultaneously!
    """

    def __init__(self, cl, seconds=480, initial_bus2="head"):
        self.cl = cl
        self.seconds = int(seconds)
        self._lock = threading.Lock()
        self._stop_all = threading.Event()
        self._bus2_stop = threading.Event()
        self._rwrist_ch = None
        self._bus2_ch = None
        self._rwrist_thread = None
        self._bus2_thread = None
        self.active_bus2 = initial_bus2
        self._state = {
            name: {"ts": 0.0, "seq": 0, "jpg": None, "rgb": None}
            for name in ("head", "rwrist", "lwrist")
        }
        self._cm_dora = None

    def _stream_loop(self, name, sn, stop_ev, is_bus1=False):
        # Use pkill/fuser guard + exec ffmpeg so closing SSH channel terminates remote ffmpeg cleanly
        cmd_prefix = probe.CAMERA.replace("2609080", sn).split("exec timeout")[0]
        cmd = (
            cmd_prefix
            + f'exec timeout {self.seconds} ffmpeg -nostdin -loglevel error '
            f'-f v4l2 -input_format mjpeg -video_size 640x480 -i "$dev" -c:v copy -f mjpeg pipe:1'
        )
        out = None
        for _try_ch in range(3):
            try:
                _, out, _ = self.cl.exec_command(cmd, timeout=14)
                break
            except Exception:
                if _try_ch == 2:
                    return
                time.sleep(0.35)
        ch = out.channel
        if is_bus1:
            self._rwrist_ch = ch
        else:
            self._bus2_ch = ch
        buf = bytearray()
        with self._lock:
            seq = self._state[name]["seq"]
        while not self._stop_all.is_set() and not stop_ev.is_set():
            try:
                data = ch.recv(65536)
            except Exception:
                break
            if not data:
                break
            buf.extend(data)
            while True:
                end = buf.find(b"\xff\xd9")
                if end < 0:
                    break
                start = buf.find(b"\xff\xd8")
                if 0 <= start < end:
                    jpg = bytes(buf[start : end + 2])
                    try:
                        im = Image.open(io_bytes(jpg)).convert("RGB")
                        if im.size != (640, 480):
                            im = im.resize((640, 480), Image.Resampling.BILINEAR)
                        rgb = np.asarray(im, dtype=np.uint8)
                        seq += 1
                        with self._lock:
                            self._state[name] = {"ts": time.monotonic(), "seq": seq, "jpg": jpg, "rgb": rgb}
                    except Exception:
                        pass
                del buf[: end + 2]
            if len(buf) > 2_000_000:
                del buf[:]
        try:
            ch.close()
        except Exception:
            pass

    def _stop_bus2_stream(self):
        self._bus2_stop.set()
        if self._bus2_ch is not None:
            try:
                self._bus2_ch.close()
            except Exception:
                pass
            self._bus2_ch = None
        if self._bus2_thread is not None:
            self._bus2_thread.join(timeout=1.5)
            self._bus2_thread = None
        # Ensure all Bus 2 UVC devices (both head & lwrist) have exited and freed USB Bus 2 bandwidth
        bus2_sns = " ".join(sorted({CAM_SERIALS.get("head", "2609068"), CAM_SERIALS.get("lwrist", "2609056"), "2609068", "2609078"}))
        try:
            ssh_read(
                self.cl,
                f'pkill -f onboard_tricamera_server >/dev/null 2>&1 || true; '
                f'for sn in {bus2_sns}; do '
                f'  p="/dev/v4l/by-id/usb-JoyandAI_JYU2C-2083_JYU2C-2083-${{sn}}-video-index0"; '
                f'  [ -e "$p" ] || continue; '
                f'  dev=$(readlink -f "$p"); '
                f'  pkill -TERM -f "[f]fmpeg.*$dev" >/dev/null 2>&1 || true; '
                f'  for i in 1 2 3 4 5 6; do fuser "$dev" >/dev/null 2>&1 || break; sleep 0.08; done; '
                f'done',
                timeout=6,
            )
        except Exception:
            time.sleep(0.35)

    def _start_bus2_stream(self, cam_name):
        if cam_name not in ("head", "lwrist"):
            raise ValueError(f"Invalid Bus 2 camera: {cam_name}")
        self._stop_bus2_stream()
        self._bus2_stop = threading.Event()
        self.active_bus2 = cam_name
        with self._lock:
            seq0 = self._state[cam_name]["seq"]
        self._bus2_thread = threading.Thread(
            target=self._stream_loop,
            args=(cam_name, CAM_SERIALS[cam_name], self._bus2_stop, False),
            daemon=True,
        )
        self._bus2_thread.start()
        deadline = time.monotonic() + 6.5
        while time.monotonic() < deadline:
            with self._lock:
                st = self._state[cam_name]
                if st["seq"] >= seq0 + 2 and (time.monotonic() - st["ts"]) < 0.9:
                    return
            time.sleep(0.04)
        raise RuntimeError(f"Failed to start Bus 2 camera stream: {cam_name} ({CAM_SERIALS[cam_name]})")

    def use_wrist(self, wrist_name):
        """Ensure requested wrist camera (`rwrist` or `lwrist`) is actively streaming (`rwrist` is always live;
        `lwrist` switches Bus 2 to `lwrist`, while `rwrist` switches Bus 2 back to `head`).
        """
        target_bus2 = "lwrist" if wrist_name == "lwrist" else "head"
        if self.active_bus2 == target_bus2 and self._bus2_thread is not None and self._bus2_thread.is_alive():
            return
        self._start_bus2_stream(target_bus2)

    def __enter__(self):
        try:
            v4l_txt = ssh_read(self.cl, "ls /dev/v4l/by-id 2>/dev/null || true", timeout=5).decode("utf-8", errors="ignore")
            for cand_sn in ("2609068", "2609078"):
                if cand_sn in v4l_txt:
                    CAM_SERIALS["head"] = cand_sn
                    break
        except Exception:
            pass
        self._cm_dora = pause_dora_stream(self.cl)
        self._cm_dora.__enter__()
        try:
            ssh_read(self.cl, "pkill -f onboard_tricamera_server 2>/dev/null || true; sleep 0.45", timeout=4)
        except Exception:
            pass
        rw_stop = threading.Event()
        self._rwrist_thread = threading.Thread(
            target=self._stream_loop,
            args=("rwrist", CAM_SERIALS["rwrist"], rw_stop, True),
            daemon=True,
        )
        self._rwrist_thread.start()
        deadline = time.monotonic() + 6.5
        rw_ok = False
        while time.monotonic() < deadline:
            with self._lock:
                if self._state["rwrist"]["seq"] >= 2 and (time.monotonic() - self._state["rwrist"]["ts"]) < 0.9:
                    rw_ok = True
                    break
            time.sleep(0.04)
        if not rw_ok:
            self.__exit__(None, None, None)
            raise RuntimeError("TriCameraHub failed to start rwrist camera (2609080)")
        try:
            self._start_bus2_stream(self.active_bus2)
        except Exception:
            self.__exit__(None, None, None)
            raise
        return self

    def __exit__(self, exc_type, exc, tb):
        self._stop_all.set()
        self._stop_bus2_stream()
        if self._rwrist_ch is not None:
            try:
                self._rwrist_ch.close()
            except Exception:
                pass
        if self._rwrist_thread is not None:
            self._rwrist_thread.join(timeout=1.2)
        try:
            sn_rw = CAM_SERIALS["rwrist"]
            ssh_read(
                self.cl,
                f'dev=$(readlink -f /dev/v4l/by-id/usb-JoyandAI_JYU2C-2083_JYU2C-2083-{sn_rw}-video-index0); '
                f'pkill -TERM -f "ffmpeg.*$dev" >/dev/null 2>&1 || true',
                timeout=4,
            )
        except Exception:
            pass
        time.sleep(0.25)
        if self._cm_dora is not None:
            self._cm_dora.__exit__(exc_type, exc, tb)

    def snapshot(self, fresh=True, min_advance=2, max_wait=1.4, include_both_wrists=False):
        if include_both_wrists:
            orig_bus2 = self.active_bus2
            other_bus2 = "lwrist" if orig_bus2 == "head" else "head"
            self.snapshot(fresh=True, min_advance=min_advance, max_wait=max_wait, include_both_wrists=False)
            self._start_bus2_stream(other_bus2)
            self.snapshot(fresh=True, min_advance=2, max_wait=max_wait, include_both_wrists=False)
            self._start_bus2_stream(orig_bus2)
            fresh = False

        active_keys = ("rwrist", self.active_bus2)
        if fresh:
            with self._lock:
                seq0 = {k: self._state[k]["seq"] for k in active_keys}
            t0 = time.monotonic()
            while time.monotonic() - t0 < max_wait:
                with self._lock:
                    if all(self._state[k]["seq"] >= seq0[k] + min_advance for k in active_keys):
                        break
                time.sleep(0.03)
        now = time.monotonic()
        out = {}
        with self._lock:
            for k, st in self._state.items():
                age_lim = 1.6 if k in active_keys else 20.0
                ok = st["rgb"] is not None and (now - st["ts"]) <= age_lim
                out[f"{k}_ok"] = ok
                out[f"{k}_rgb"] = st["rgb"].copy() if ok else None
                out[f"{k}_jpg"] = st["jpg"] if ok else None
                out[f"{k}_seq"] = st["seq"]
        return out


def io_bytes(b):
    import io
    return io.BytesIO(b)


# ---------------------------------------------------------------------------
# 4. Persistent Dual-Arm + Omni-Base + On-Demand LiDAR SSH Daemon
# ---------------------------------------------------------------------------
def build_remote_daemon_source():
    sts_src = _locate_sts_py().read_text(encoding="utf-8")
    return f"""
import fcntl, json, math, os, pathlib, select, serial, sys, time, types

sts = types.ModuleType("sts")
exec(compile({sts_src!r}, "sts.py", "exec"), sts.__dict__)

WHEEL_IDS = (7, 8, 9)
ANGLES = {{7: 300.0, 8: 180.0, 9: 60.0}}
LIN_SCALE = 13350.0
ANG_SCALE = 1660.0
ARM_CAPS_A = [700, 620, 520, 500, 500, 380]
ARM_CAPS_B = [700, 640, 580, 500, 480, 400]
ARM_LIMITS_A = [(1159, 2860), (923, 3101), (887, 3137), (837, 3134), (748, 3346), (960, 2164)]
ARM_LIMITS_B = [(1169, 3028), (900, 3200), (798, 2939), (873, 3166), (727, 3344), (2026, 3214)]
IDS = [1, 2, 3, 4, 5]

def retry(fn, *a):
    for k in range(4):
        try:
            return fn(*a)
        except Exception:
            if k == 3:
                raise
            time.sleep(0.018)

def enc_speed(rate):
    mag = min(abs(int(round(rate))), 1400)
    return (mag | 0x8000) if rate < 0 else mag

def dec_speed(raw):
    mag = raw & 0x7FFF
    return -mag if (raw & 0x8000) else mag

def wheel_rates(vx, vy, wz):
    return {{
        sid: (-math.sin(math.radians(ANGLES[sid])) * vx + math.cos(math.radians(ANGLES[sid])) * vy) * LIN_SCALE + wz * ANG_SCALE
        for sid in WHEEL_IDS
    }}

def body_vel(ticks):
    ids = (7, 8, 9)
    rows = [[-math.sin(math.radians(ANGLES[i])) * LIN_SCALE, math.cos(math.radians(ANGLES[i])) * LIN_SCALE, ANG_SCALE] for i in ids]
    (a, b, c), (d2, e, f), (g, h, i2) = rows
    det = a * (e * i2 - f * h) - b * (d2 * i2 - f * g) + c * (d2 * h - e * g)
    t0, t1, t2 = ticks[7], ticks[8], ticks[9]
    inv0 = [(e * i2 - f * h) / det, (c * h - b * i2) / det, (b * f - c * e) / det]
    inv1 = [(f * g - d2 * i2) / det, (a * i2 - c * g) / det, (c * d2 - a * f) / det]
    inv2 = [(d2 * h - e * g) / det, (b * g - a * h) / det, (a * e - b * d2) / det]
    return (
        inv0[0] * t0 + inv0[1] * t1 + inv0[2] * t2,
        inv1[0] * t0 + inv1[1] * t1 + inv1[2] * t2,
        inv2[0] * t0 + inv2[1] * t1 + inv2[2] * t2,
    )

def stop_wheels(b_base):
    for sid in WHEEL_IDS:
        try: retry(b_base.w2, sid, 46, 0)
        except Exception: pass
    time.sleep(0.045)
    for sid in WHEEL_IDS:
        try: retry(b_base.w1, sid, 40, 0)
        except Exception: pass
    ok = True
    for sid in WHEEL_IDS:
        try:
            if retry(b_base.r1, sid, 40) != 0:
                ok = False
        except Exception:
            ok = False
    return ok

def read_pos6(bus):
    return [retry(bus.r2, i, sts.PRESENT_POS) for i in range(1, 7)]

def read_loads_234(bus):
    return [sts.signed(retry(bus.r2, i, sts.PRESENT_LOAD), 10) for i in (2, 3, 4)]

def read_temps6(bus):
    out = []
    for i in range(1, 7):
        t1 = retry(bus.r1, i, 63)
        if t1 >= 48:
            time.sleep(0.008)
            t1 = min(t1, retry(bus.r1, i, 63))
        out.append(t1)
    return out

def select_arm_bus(arm_name, b_a, b_b):
    if arm_name == "A":
        if b_a is None:
            raise RuntimeError("Arm A bus unavailable")
        return b_a, ARM_CAPS_A, ARM_LIMITS_A
    if arm_name == "B":
        if b_b is None:
            raise RuntimeError("Arm B bus unavailable")
        return b_b, ARM_CAPS_B, ARM_LIMITS_B
    raise RuntimeError(f"Invalid arm name: {{arm_name!r}}")

def arm_enable_6(bus, caps, lims, grip_cap=380):
    temps = read_temps6(bus)
    if max(temps[:5]) >= 58 or temps[5] >= 60:
        raise RuntimeError(f"Arm over-temperature: {{temps}}")
    pos0 = read_pos6(bus)
    max_clamp_jump = 0
    for idx, (i, c) in enumerate(zip(IDS, caps[:5])):
        lo, hi = lims[idx]
        g_safe = max(lo + 8, min(hi - 8, int(pos0[idx])))
        retry(bus.w1, i, sts.ACC, 6)
        retry(bus.w2, i, sts.GOAL_SPEED, 190)
        retry(bus.w2, i, sts.TORQUE_LIMIT, int(c))
        if retry(bus.r1, i, sts.TORQUE_ENABLE) != 1:
            max_clamp_jump = max(max_clamp_jump, abs(g_safe - int(pos0[idx])))
            retry(bus.w2, i, sts.GOAL_POS, g_safe)
            retry(bus.w1, i, sts.TORQUE_ENABLE, 1)
    lo6, hi6 = lims[5]
    g6_safe = max(lo6, min(hi6, int(pos0[5])))
    retry(bus.w1, 6, sts.ACC, 20)
    retry(bus.w2, 6, sts.GOAL_SPEED, 500)
    retry(bus.w2, 6, sts.TORQUE_LIMIT, int(grip_cap))
    if retry(bus.r1, 6, sts.TORQUE_ENABLE) != 1:
        retry(bus.w2, 6, sts.GOAL_POS, g6_safe)
        retry(bus.w1, 6, sts.TORQUE_ENABLE, 1)
    if max_clamp_jump > 20:
        time.sleep(min(0.85, 0.20 + max_clamp_jump / 260.0))
    return pos0

def soft_release(bus, ids=(1, 2, 3, 4, 5, 6)):
    for cap in (360, 200, 100):
        for i in ids:
            try: retry(bus.w2, i, sts.TORQUE_LIMIT, cap)
            except Exception: pass
        time.sleep(0.10)
    for i in ids:
        try: retry(bus.w1, i, sts.TORQUE_ENABLE, 0)
        except Exception: pass

def enable_gimbal_tracking(b_base, acc=10, speed=360):
    cur10 = retry(b_base.r2, 10, 56)
    cur11 = retry(b_base.r2, 11, 56)
    for sid, cur_v in ((10, cur10), (11, cur11)):
        retry(b_base.w1, sid, sts.ACC, int(acc))
        retry(b_base.w2, sid, sts.GOAL_SPEED, int(speed))
        retry(b_base.w2, sid, sts.TORQUE_LIMIT, 360)
        if retry(b_base.r1, sid, sts.TORQUE_ENABLE) != 1:
            retry(b_base.w2, sid, sts.GOAL_POS, cur_v)
            retry(b_base.w1, sid, sts.TORQUE_ENABLE, 1)
    return cur10, cur11

def move_smooth(bus, wps, cruise_speed=155, acc=6, tol=24, vel_tol=3, max_wait=4.5, contact_guard=False, thresh=215, b_base=None, gaze_wps=None, grip_hold=None):
    contact_stopped = False
    contact = None
    err = 0
    vel = 0
    base_spd = int(cruise_speed) if cruise_speed else (150 if contact_guard else 200)
    n_wps = len(wps)
    last_g10 = last_g11 = None
    gh_min = int(grip_hold.get("min_goal", 968)) if isinstance(grip_hold, dict) else None
    gh_sqz = int(grip_hold.get("squeeze", 38)) if isinstance(grip_hold, dict) else 38
    gh_rel = int(grip_hold.get("relief", 12)) if isinstance(grip_hold, dict) else 12
    gh_cap = int(grip_hold.get("torque_cap", 650)) if isinstance(grip_hold, dict) else 650
    last_gh_t = 0.0
    gh_pulse_pending = False
    if gh_min is not None:
        try:
            retry(bus.w2, 6, sts.TORQUE_LIMIT, gh_cap)
            p6_init = retry(bus.r2, 6, sts.PRESENT_POS)
            retry(bus.w2, 6, sts.GOAL_POS, max(gh_min, p6_init - gh_sqz))
            last_gh_t = time.monotonic()
        except Exception:
            gh_min = None
    if b_base is not None and gaze_wps:
        try:
            last_g10, last_g11 = enable_gimbal_tracking(b_base, acc=11, speed=360)
        except Exception:
            b_base = None
    for w_idx, wp in enumerate(wps):
        if os.path.exists("/tmp/dora_stop"):
            return {{"pos": read_pos6(bus), "arrived": False, "err_ticks": 999, "contact_stopped": False, "aborted": "dora_stop_latched"}}
        is_last = (w_idx == n_wps - 1)
        pos = [retry(bus.r2, i, sts.PRESENT_POS) for i in IDS]
        deltas = [abs(int(b) - int(a)) for a, b in zip(pos, wp)]
        max_d = max(deltas) if deltas else 0
        if b_base is not None and gaze_wps and w_idx < len(gaze_wps):
            try:
                g10 = max(1758, min(2362, int(gaze_wps[w_idx][0])))
                g11 = max(1708, min(2442, int(gaze_wps[w_idx][1])))
                dt_wp = max(0.08, max_d / float(max(base_spd, 55)))
                spd10 = max(95, min(460, int(round(abs(g10 - last_g10) / dt_wp * 1.18))))
                spd11 = max(75, min(380, int(round(abs(g11 - last_g11) / dt_wp * 1.18))))
                b_base.w2(10, sts.GOAL_SPEED, spd10)
                b_base.w2(11, sts.GOAL_SPEED, spd11)
                b_base.w2(10, sts.GOAL_POS, g10)
                b_base.w2(11, sts.GOAL_POS, g11)
                last_g10, last_g11 = g10, g11
            except Exception:
                pass
        if max_d <= (tol if is_last else 18):
            err = max_d
            continue
        base_ld = read_loads_234(bus) if contact_guard else None
        for idx, i in enumerate(IDS):
            spd_i = max(55, min(290, int(round(base_spd * deltas[idx] / max(max_d, 1))))) if deltas[idx] > 3 else 55
            retry(bus.w1, i, sts.ACC, int(acc))
            retry(bus.w2, i, sts.GOAL_SPEED, spd_i)
        for i, v in zip(IDS, wp):
            retry(bus.w2, i, sts.GOAL_POS, int(v))
        t0 = time.monotonic()
        wait_lim = max(float(max_wait), (max_d / float(max(base_spd, 55))) + 1.8)
        prev_p = list(pos)
        settled = 0
        still_cnt = 0
        while time.monotonic() - t0 < wait_lim:
            time.sleep(0.028)
            now_m = time.monotonic()
            if gh_min is not None:
                try:
                    if gh_pulse_pending:
                        p6_c = retry(bus.r2, 6, sts.PRESENT_POS)
                        retry(bus.w2, 6, sts.TORQUE_LIMIT, gh_cap)
                        retry(bus.w2, 6, sts.GOAL_POS, max(gh_min, p6_c - gh_sqz))
                        gh_pulse_pending = False
                        last_gh_t = now_m
                    elif (now_m - last_gh_t) >= 1.05:
                        p6_c = retry(bus.r2, 6, sts.PRESENT_POS)
                        retry(bus.w2, 6, sts.GOAL_POS, max(gh_min, p6_c - gh_rel))
                        gh_pulse_pending = True
                except Exception:
                    pass
            cur = [retry(bus.r2, i, sts.PRESENT_POS) for i in IDS]
            if os.path.exists("/tmp/dora_stop"):
                for i, v in zip(IDS, cur):
                    retry(bus.w2, i, sts.GOAL_POS, v)
                return {{"pos": read_pos6(bus), "arrived": False, "err_ticks": 999, "contact_stopped": False, "aborted": "dora_stop_latched"}}
            if contact_guard and (time.monotonic() - t0) > 0.14:
                cur_ld = read_loads_234(bus)
                if max(abs(c - b) for c, b in zip(cur_ld, base_ld)) > thresh:
                    for i, v in zip(IDS, cur):
                        retry(bus.w2, i, sts.GOAL_POS, v)
                    contact_stopped = True
                    delta = [c - b for c, b in zip(cur_ld, base_ld)]
                    contact = dict(
                        waypoint=w_idx,
                        tripped=[i for i, d in zip((2, 3, 4), delta) if abs(d) > thresh],
                        before=base_ld,
                        after=cur_ld,
                        delta=delta,
                        threshold=thresh,
                        measured=cur,
                        goal=wp,
                    )
                    err = max(abs(a - int(b)) for a, b in zip(cur, wp))
                    break
            err = max(abs(a - int(b)) for a, b in zip(cur, wp))
            vel = max(abs(a - b) for a, b in zip(cur, prev_p))
            prev_p = cur
            if not is_last:
                if err <= 44 or (err <= 66 and vel <= 2 and (time.monotonic() - t0) > 0.25):
                    break
            else:
                if err <= tol and vel <= vel_tol:
                    settled += 1
                    if settled >= 2:
                        break
                else:
                    settled = 0
                if err <= 38 and vel <= 2:
                    still_cnt += 1
                    if still_cnt >= 5:
                        break
                else:
                    still_cnt = 0
        if contact_stopped:
            break
    if gh_min is not None and gh_pulse_pending:
        try:
            p6_f = retry(bus.r2, 6, sts.PRESENT_POS)
            retry(bus.w2, 6, sts.TORQUE_LIMIT, gh_cap)
            retry(bus.w2, 6, sts.GOAL_POS, max(gh_min, p6_f - gh_sqz))
        except Exception:
            pass
    arrived = (err <= 42) and not contact_stopped
    return {{"pos": read_pos6(bus), "arrived": arrived, "err_ticks": err, "vel_ticks": vel, "contact_stopped": contact_stopped, "contact": contact}}

def grab_lidar_once(dur=0.35):
    if not os.path.exists({PORT_LIDAR!r}):
        return ""
    with serial.Serial({PORT_LIDAR!r}, 230400, timeout=0.05) as ser:
        ser.write(b"\\xA5\\x60")
        time.sleep(0.62)
        ser.reset_input_buffer()
        buf = bytearray()
        t0 = time.monotonic()
        while time.monotonic() - t0 < float(dur):
            buf.extend(ser.read(max(256, ser.in_waiting)))
            time.sleep(0.02)
        ser.write(b"\\xA5\\x65")
        time.sleep(0.04)
    return bytes(buf).hex()

if os.path.exists("/tmp/dora_stop"):
    print("RPC:" + json.dumps({{"ready": False, "aborted": "dora_stop_latched"}}), flush=True)
    sys.exit(0)

lock_base = open("/tmp/dora-control-base.lock", "w")
lock_a = open("/tmp/dora-control-arma.lock", "w")
lock_b = open("/tmp/dora-control-armb.lock", "w")
for lk in (lock_base, lock_a, lock_b):
    fcntl.flock(lk, fcntl.LOCK_EX | fcntl.LOCK_NB)

def _resolve_base_port():
    for cand in ("/dev/serial/by-id/usb-1a86_USB_Single_Serial_5B79015686-if00", "/dev/serial/by-id/usb-1a86_USB_Single_Serial_5B79016073-if00"):
        if os.path.exists(cand):
            return cand
    import glob as _glob
    for cand in sorted(_glob.glob("/dev/serial/by-id/usb-1a86*")):
        if cand not in ({PORT_A!r}, {PORT_B!r}):
            return cand
    return {PORT_BASE!r}

b_base = sts.Bus(_resolve_base_port()).__enter__()
b_arm_a = sts.Bus({PORT_A!r}).__enter__()
b_arm_b = sts.Bus({PORT_B!r}).__enter__()

try:
    for sid in WHEEL_IDS:
        if retry(b_base.r1, sid, 33) != 1:
            retry(b_base.w1, sid, 40, 0)
            retry(b_base.w1, sid, 33, 1)
    stop_wheels(b_base)
    volt0 = min(retry(b_base.r1, sid, 62) for sid in WHEEL_IDS) / 10.0
    temps_a = read_temps6(b_arm_a)
    temps_b = read_temps6(b_arm_b)
    temps_base = [retry(b_base.r1, sid, 63) for sid in (7, 8, 9, 10, 11)]
    g0 = [retry(b_base.r2, 10, 56), retry(b_base.r2, 11, 56)]
    a0 = read_pos6(b_arm_a)
    b0 = read_pos6(b_arm_b)
    if volt0 < 10.5 or max(temps_a[:5] + temps_b[:5]) >= 58 or max(temps_a[5], temps_b[5]) >= 60 or max(temps_base) >= 56:
        print("RPC:" + json.dumps({{
            "ready": False,
            "aborted": f"preflight_failed_v{{volt0}}_ta{{max(temps_a)}}_tb{{max(temps_b)}}",
            "battery_v": volt0, "temps_a": temps_a, "temps_b": temps_b,
        }}), flush=True)
        sys.exit(0)

    print("RPC:" + json.dumps({{
        "ready": True,
        "battery_v": volt0,
        "gimbal": g0,
        "arm_a_pos6": a0,
        "arm_b_pos6": b0,
        "temps_a": temps_a,
        "temps_b": temps_b,
    }}), flush=True)

    stdin_buf = bytearray()
    stdin_eof = False
    while not stdin_eof:
        while b"\\n" not in stdin_buf:
            rdy, _, _ = select.select([0], [], [], 0.45)
            if rdy:
                chunk = os.read(0, 8192)
                if not chunk:
                    stdin_eof = True
                    break
                stdin_buf.extend(chunk)
        if stdin_eof and b"\\n" not in stdin_buf:
            break
        nl_idx = stdin_buf.find(b"\\n")
        line = bytes(stdin_buf[:nl_idx]).decode("utf-8", errors="replace").strip()
        del stdin_buf[:nl_idx + 1]
        if not line:
            continue
        cmd = json.loads(line)
        op = cmd.get("op")
        if os.path.exists("/tmp/dora_stop") and op != "shutdown":
            stop_wheels(b_base)
            print("RPC:" + json.dumps({{"aborted": "dora_stop_latched"}}), flush=True)
            continue

        if op == "state":
            g_now = [retry(b_base.r2, 10, 56), retry(b_base.r2, 11, 56)]
            a_now = read_pos6(b_arm_a)
            b_now = read_pos6(b_arm_b)
            l_hex = grab_lidar_once(float(cmd.get("lidar_dur", 0.30))) if cmd.get("with_lidar") else ""
            print("RPC:" + json.dumps({{
                "gimbal": g_now,
                "arm_a_pos6": a_now,
                "arm_b_pos6": b_now,
                "loads_a": read_loads_234(b_arm_a),
                "loads_b": read_loads_234(b_arm_b),
                "temps_b": read_temps6(b_arm_b),
                "lidar_hex": l_hex,
            }}), flush=True)

        elif op == "set_gimbal":
            stop_wheels(b_base)
            cur10 = retry(b_base.r2, 10, 56)
            cur11 = retry(b_base.r2, 11, 56)
            goal10 = max(1758, min(2362, int(cmd.get("pan", cur10))))
            goal11 = max(1708, min(2442, int(cmd.get("tilt", cur11))))
            spd_g = max(100, min(480, int(cmd.get("speed", 340))))
            for sid, cur_v in ((10, cur10), (11, cur11)):
                retry(b_base.w1, sid, sts.ACC, 10)
                retry(b_base.w2, sid, sts.GOAL_SPEED, spd_g)
                retry(b_base.w2, sid, sts.TORQUE_LIMIT, 360)
                if retry(b_base.r1, sid, sts.TORQUE_ENABLE) != 1:
                    retry(b_base.w2, sid, sts.GOAL_POS, cur_v)
                    retry(b_base.w1, sid, sts.TORQUE_ENABLE, 1)
            time.sleep(0.025)
            retry(b_base.w2, 10, sts.GOAL_POS, goal10)
            retry(b_base.w2, 11, sts.GOAL_POS, goal11)
            t0 = time.monotonic()
            prev10, prev11 = cur10, cur11
            while time.monotonic() - t0 < 1.8:
                time.sleep(0.032)
                p10 = retry(b_base.r2, 10, 56)
                p11 = retry(b_base.r2, 11, 56)
                if abs(p10 - goal10) <= 18 and abs(p11 - goal11) <= 18 and abs(p10 - prev10) <= 3 and abs(p11 - prev11) <= 3:
                    break
                prev10, prev11 = p10, p11
            time.sleep(0.12)
            p10 = retry(b_base.r2, 10, 56)
            p11 = retry(b_base.r2, 11, 56)
            if cmd.get("release", True):
                retry(b_base.w1, 10, sts.TORQUE_ENABLE, 0)
                retry(b_base.w1, 11, sts.TORQUE_ENABLE, 0)
            print("RPC:" + json.dumps({{"gimbal": [p10, p11], "arrived": abs(p10 - goal10) <= 24 and abs(p11 - goal11) <= 24}}), flush=True)

        elif op == "drive_step":
            dx = float(cmd.get("dx_m", 0.0))
            dy = float(cmd.get("dy_m", 0.0))
            dyaw = float(cmd.get("dyaw_rad", 0.0))
            L = math.hypot(dx, dy)
            if L < 0.003 and abs(dyaw) < math.radians(1.0):
                print("RPC:" + json.dumps({{"moved": False, "why": "goal_reached", "odom": [0.0, 0.0, 0.0], "stop_confirmed": True}}), flush=True)
                continue
            volt = min(retry(b_base.r1, sid, 62) for sid in WHEEL_IDS) / 10.0
            max_tmp = max(retry(b_base.r1, sid, 63) for sid in WHEEL_IDS)
            if volt < 10.5 or max_tmp >= 54:
                stop_wheels(b_base)
                print("RPC:" + json.dumps({{"aborted": f"power_or_temp_v{{volt}}_t{{max_tmp}}"}}), flush=True)
                continue

            guard_arm = cmd.get("guard_arm")
            guard_bus = None
            guard_base_ld = None
            guard_thresh = int(cmd.get("guard_thresh", 240))
            if guard_arm in ("A", "B"):
                guard_bus, _, _ = select_arm_bus(guard_arm, b_arm_a, b_arm_b)
                guard_base_ld = read_loads_234(guard_bus)

            if abs(dyaw) >= math.radians(1.2) and L < 0.005:
                max_wz = 0.36 if abs(dyaw) >= math.radians(20.0) else 0.19
                wz_cmd = math.copysign(min(max_wz, max(0.085, abs(dyaw) * 0.75)), dyaw)
                vx_cmd, vy_cmd = 0.0, 0.0
                target_rot = abs(dyaw)
                tmax = min(15.0, target_rot / abs(wz_cmd) * 1.7 + 1.0)
                mode_kind = "rotate"
            else:
                req_spd = float(cmd.get("speed_mps", 0.0))
                spd = req_spd if req_spd > 0.01 else (0.032 if L < 0.09 else (0.052 if L < 0.25 else 0.075))
                vx_cmd = spd * (dx / max(L, 1e-6))
                vy_cmd = spd * (dy / max(L, 1e-6))
                wz_cmd = max(-0.14, min(0.14, dyaw * 0.5))
                target_rot = 0.0
                tmax = min(10.0, (L / spd) * 1.75 + 1.0)
                mode_kind = "translate"

            rates = wheel_rates(vx_cmd, vy_cmd, wz_cmd)
            ox = oy = oyaw = 0.0
            why = "goal_reached"
            guard_delta = None
            try:
                for sid in WHEEL_IDS: retry(b_base.w2, sid, 46, 0)
                for sid in WHEEL_IDS: retry(b_base.w1, sid, 40, 1)
                for sid in WHEEL_IDS: retry(b_base.w2, sid, 46, enc_speed(rates[sid]))
                t0 = last = time.monotonic()
                while True:
                    time.sleep(0.038)
                    now = time.monotonic()
                    dt = now - last
                    last = now
                    if os.path.exists("/tmp/dora_stop"):
                        why = "dora_stop_latched"
                        break
                    sp = {{sid: dec_speed(retry(b_base.r2, sid, 58)) for sid in WHEEL_IDS}}
                    fx, fy, fw = body_vel(sp)
                    ox += fx * dt; oy += fy * dt; oyaw += fw * dt
                    if guard_bus is not None and (now - t0) > 0.12:
                        cur_ld = read_loads_234(guard_bus)
                        diffs = [c - b for c, b in zip(cur_ld, guard_base_ld)]
                        if max(abs(d) for d in diffs) > guard_thresh:
                            why = "arm_load_guard"
                            guard_delta = diffs
                            break
                    if mode_kind == "rotate" and abs(oyaw) >= target_rot - 0.009:
                        break
                    if mode_kind == "translate" and math.hypot(ox, oy) >= L - 0.003:
                        break
                    if now - t0 >= tmax:
                        why = "step_timeout"
                        break
            finally:
                stop_ok = stop_wheels(b_base)
            time.sleep(0.10)
            payload = {{
                "moved": True,
                "mode": mode_kind,
                "why": why,
                "cmd": [round(dx, 4), round(dy, 4), round(math.degrees(dyaw), 2)],
                "odom": [round(ox, 4), round(oy, 4), round(math.degrees(oyaw), 2)],
                "stop_confirmed": stop_ok,
            }}
            if why == "dora_stop_latched":
                payload["aborted"] = "dora_stop_latched"
            if guard_delta is not None:
                payload["guard_delta"] = guard_delta
            print("RPC:" + json.dumps(payload), flush=True)

        elif op == "move_smooth":
            stop_wheels(b_base)
            bus, caps, lims = select_arm_bus(cmd.get("arm"), b_arm_a, b_arm_b)
            if cmd.get("ensure_enabled", True):
                arm_enable_6(bus, caps, lims, grip_cap=int(cmd.get("grip_cap", 360)))
            res = move_smooth(
                bus,
                cmd["wps"],
                cruise_speed=int(cmd.get("cruise_speed", 150)),
                acc=int(cmd.get("acc", 6)),
                tol=int(cmd.get("tol", 24)),
                vel_tol=int(cmd.get("vel_tol", 3)),
                max_wait=float(cmd.get("max_wait", 4.5)),
                contact_guard=bool(cmd.get("contact_guard", False)),
                thresh=int(cmd.get("thresh", 215)),
                b_base=b_base if cmd.get("gaze_wps") else None,
                gaze_wps=cmd.get("gaze_wps"),
                grip_hold=cmd.get("grip_hold"),
            )
            print("RPC:" + json.dumps(res), flush=True)

        elif op == "settle_exact":
            stop_wheels(b_base)
            bus, caps, lims = select_arm_bus(cmd.get("arm"), b_arm_a, b_arm_b)
            arm_enable_6(bus, caps, lims, grip_cap=int(cmd.get("grip_cap", 360)))
            target5 = [int(v) for v in cmd["goal5"]]
            tq_cap = int(cmd.get("torque_cap", 680))
            for i in IDS:
                retry(bus.w2, i, sts.TORQUE_LIMIT, tq_cap)
                retry(bus.w1, i, sts.ACC, 6)
                retry(bus.w2, i, sts.GOAL_SPEED, 110)
            cmd_g = list(target5)
            cur5 = [retry(bus.r2, i, sts.PRESENT_POS) for i in IDS]
            for _ in range(int(cmd.get("iters", 3))):
                errs = [target5[idx] - cur5[idx] for idx in range(5)]
                if max(abs(e) for e in errs) <= 3:
                    break
                for idx, i in enumerate(IDS):
                    lo_i, hi_i = lims[idx]
                    g_next = cmd_g[idx] + int(round(0.85 * errs[idx]))
                    cmd_g[idx] = max(lo_i + 6, min(hi_i - 6, max(target5[idx] - 34, min(target5[idx] + 34, g_next))))
                    retry(bus.w2, i, sts.GOAL_POS, cmd_g[idx])
                time.sleep(0.18)
                cur5 = [retry(bus.r2, i, sts.PRESENT_POS) for i in IDS]
            print("RPC:" + json.dumps({{"pos": read_pos6(bus), "target5": target5, "cmd_goal5": cmd_g, "err5": [target5[k] - cur5[k] for k in range(5)]}}), flush=True)

        elif op == "lidar_scan":
            l_hex = grab_lidar_once(float(cmd.get("dur", cmd.get("lidar_dur", 0.30))))
            print("RPC:" + json.dumps({{"lidar_hex": l_hex}}), flush=True)

        elif op == "grip_close":
            stop_wheels(b_base)
            bus, caps, lims = select_arm_bus(cmd.get("arm"), b_arm_a, b_arm_b)
            arm_enable_6(bus, caps, lims, grip_cap=int(cmd.get("torque_cap", 340)))
            g_goal = int(cmd["goal"])
            load_thresh = int(cmd.get("load_thresh", 45))
            squeeze = int(cmd.get("squeeze", 24))
            torque_cap = int(cmd.get("torque_cap", 340))
            step_sz = int(cmd.get("step_sz", 24))
            min_travel = int(cmd.get("min_travel_before_stall", 0))
            retry(bus.w2, 6, sts.TORQUE_LIMIT, torque_cap)
            g_cur = retry(bus.r2, 6, sts.PRESENT_POS)
            p6_start = g_cur
            p6_prev = g_cur
            stall = 0
            p6 = g_cur
            ld6 = 0
            for step_idx in range(60):
                if os.path.exists("/tmp/dora_stop"):
                    break
                step = max(-step_sz, min(step_sz, g_goal - g_cur))
                g_cur += step
                retry(bus.w2, 6, sts.GOAL_POS, g_cur)
                time.sleep(0.036)
                p6 = retry(bus.r2, 6, sts.PRESENT_POS)
                ld6 = sts.signed(retry(bus.r2, 6, sts.PRESENT_LOAD), 10)
                v6 = abs(p6 - p6_prev)
                p6_prev = p6
                at_goal = abs(p6 - g_goal) <= 12
                can_load_stall = (step_idx >= 4) and (abs(p6 - p6_start) >= min_travel)
                if v6 <= 2 and (at_goal or (can_load_stall and abs(p6 - g_cur) >= 15 and abs(ld6) >= load_thresh)):
                    stall += 1
                else:
                    stall = 0
                if stall >= 3:
                    break
            if os.path.exists("/tmp/dora_stop"):
                print("RPC:" + json.dumps({{"aborted": "dora_stop_latched"}}), flush=True)
                continue
            hold_target = max(g_goal, p6 - squeeze)
            retry(bus.w2, 6, sts.GOAL_POS, hold_target)
            time.sleep(0.08)
            p6 = retry(bus.r2, 6, sts.PRESENT_POS)
            hold_target = max(g_goal, p6 - squeeze)
            retry(bus.w2, 6, sts.GOAL_POS, hold_target)
            ld6 = sts.signed(retry(bus.r2, 6, sts.PRESENT_LOAD), 10)
            stalled = bool(stall >= 3 or (p6 >= g_goal + 16 and abs(ld6) >= int(0.7 * load_thresh)))
            print("RPC:" + json.dumps({{"pos": read_pos6(bus), "grip": {{"stalled": stalled, "pos": p6, "load": ld6, "hold_target": hold_target}}}}), flush=True)

        elif op == "grip_open":
            stop_wheels(b_base)
            bus, caps, lims = select_arm_bus(cmd.get("arm"), b_arm_a, b_arm_b)
            arm_enable_6(bus, caps, lims, grip_cap=360)
            g_open = int(cmd["goal"])
            retry(bus.w2, 6, sts.TORQUE_LIMIT, 360)
            retry(bus.w2, 6, sts.GOAL_POS, g_open)
            prev6 = retry(bus.r2, 6, sts.PRESENT_POS)
            t0 = time.monotonic()
            p6 = prev6
            while time.monotonic() - t0 < 1.8:
                if os.path.exists("/tmp/dora_stop"):
                    break
                time.sleep(0.032)
                p6 = retry(bus.r2, 6, sts.PRESENT_POS)
                if abs(p6 - g_open) <= 40 and abs(p6 - prev6) <= 3:
                    break
                prev6 = p6
            if os.path.exists("/tmp/dora_stop"):
                print("RPC:" + json.dumps({{"aborted": "dora_stop_latched"}}), flush=True)
                continue
            ld6 = sts.signed(retry(bus.r2, 6, sts.PRESENT_LOAD), 10)
            print("RPC:" + json.dumps({{"pos": read_pos6(bus), "grip": {{"opened": abs(p6 - g_open) <= 48, "pos": p6, "load": ld6}}}}), flush=True)

        elif op == "cool_hold":
            stop_wheels(b_base)
            bus, _, _ = select_arm_bus(cmd.get("arm"), b_arm_a, b_arm_b)
            cap = max(140, min(320, int(cmd.get("torque_cap", 210))))
            pos6 = read_pos6(bus)
            for idx, sid in enumerate((1, 2, 3, 4, 5)):
                retry(bus.w2, sid, sts.GOAL_POS, int(pos6[idx]))
                retry(bus.w2, sid, sts.TORQUE_LIMIT, cap)
            print("RPC:" + json.dumps({{"cool_hold": True, "torque_cap": cap, "pos": pos6}}), flush=True)

        elif op == "release_arm":
            stop_wheels(b_base)
            bus, _, _ = select_arm_bus(cmd.get("arm"), b_arm_a, b_arm_b)
            ids_rel = tuple(int(i) for i in cmd.get("ids", [1, 2, 3, 4, 5, 6]))
            soft_release(bus, ids=ids_rel)
            print("RPC:" + json.dumps({{"released": True, "pos": read_pos6(bus)}}), flush=True)

        elif op == "shutdown":
            stop_ok = stop_wheels(b_base)
            for sid in (10, 11):
                try: retry(b_base.w1, sid, 40, 0)
                except Exception: pass
            if cmd.get("release_arms", True):
                if cmd.get("release_arm_a", True):
                    soft_release(b_arm_a, ids=(1, 2, 3, 4, 5, 6))
                if cmd.get("release_arm_b", True):
                    soft_release(b_arm_b, ids=(1, 2, 3, 4, 5, 6))
            print("RPC:" + json.dumps({{
                "stopped": stop_ok,
                "arm_a_pos6": read_pos6(b_arm_a),
                "arm_b_pos6": read_pos6(b_arm_b),
            }}), flush=True)
            break
finally:
    try: stop_wheels(b_base)
    except Exception: pass
    for sid in (10, 11):
        try: b_base.w1(sid, 40, 0)
        except Exception: pass
    for b_tmp in (b_arm_a, b_arm_b, b_base):
        try: b_tmp.__exit__()
        except Exception: pass
"""


class BimanualDrawerSession:
    """Client wrapper for the remote dual-arm + omni-base + LiDAR daemon with local safety validation & JSONL logging."""

    def __init__(self, cl, log_path=None):
        self.cl = cl
        self.log_path = pathlib.Path(log_path) if log_path else None
        src = build_remote_daemon_source()
        b64 = base64.b64encode(src.encode("utf-8")).decode("ascii")
        rpy = "/home/HwHiAiUser/.conda/envs/gosim/bin/python"
        self.sin, self.sout, self.serr = cl.exec_command(
            f'"{rpy}" -I -B -u -c "import base64; exec(base64.b64decode(\'{b64}\').decode())"',
            timeout=540,
        )
        self.init_info = self._recv()
        if not self.init_info.get("ready"):
            raise RuntimeError(f"BimanualDrawerSession preflight failed: {self.init_info}")

    def _recv(self):
        lines = []
        while True:
            line = self.sout.readline()
            if not line:
                err_tail = self.serr.read().decode("utf-8", errors="replace")[-500:]
                raise RuntimeError("BimanualDrawerSession EOF: " + "\n".join(lines[-8:]) + "\n" + err_tail)
            s = line.strip()
            if s.startswith("RPC:"):
                return json.loads(s[4:])
            lines.append(s)

    def call(self, payload):
        op = payload.get("op")
        if op == "move_smooth":
            validate_arm_waypoints(payload["wps"], arm_side=payload.get("arm"))
            if payload.get("gaze_wps") is not None:
                validate_gaze_waypoints(payload["gaze_wps"], n_expected=len(payload["wps"]))
        elif op in ("grip_close", "grip_open"):
            validate_gripper_goal(payload["goal"], arm_side=payload.get("arm"))
        elif op == "drive_step":
            dx = float(payload.get("dx_m", 0.0))
            dy = float(payload.get("dy_m", 0.0))
            dyaw = float(payload.get("dyaw_rad", 0.0))
            if math.hypot(dx, dy) > 0.28 or abs(math.degrees(dyaw)) > 60.0:
                raise ValueError(f"drive_step exceeds single-step safety clamp: dx={dx}, dy={dy}, dyaw={dyaw}")

        t0 = time.monotonic()
        self.sin.write(json.dumps(payload) + "\n")
        self.sin.flush()
        res = self._recv()
        if self.log_path is not None:
            rec = {
                "ts": round(time.time(), 3),
                "dt_s": round(time.monotonic() - t0, 3),
                "req": payload,
                "res": {k: v for k, v in res.items() if k != "lidar_hex"},
            }
            with self.log_path.open("a", encoding="utf-8") as fp:
                fp.write(json.dumps(rec, ensure_ascii=False) + "\n")
        if res.get("aborted"):
            raise RuntimeError(f"RPC {op} aborted: {res['aborted']}")
        return res

    def close(self):
        try:
            self.sin.close()
        except Exception:
            pass


# ---------------------------------------------------------------------------
# 5. Task Stages (Modular Primitives + End-to-End Orchestrator)
# ---------------------------------------------------------------------------
def save_triplet_snapshots(hub, out_dir, tag, fresh=True, include_both_wrists=False):
    out_dir.mkdir(parents=True, exist_ok=True)
    snap = hub.snapshot(fresh=fresh, include_both_wrists=include_both_wrists)
    paths = {}
    for k in ("head", "rwrist", "lwrist"):
        jpg = snap.get(f"{k}_jpg")
        if jpg:
            p = out_dir / f"{tag}-{k}.jpg"
            p.write_bytes(jpg)
            paths[k] = str(p)
    return paths, snap


def drive_checked(sess, dx_m=0.0, dy_m=0.0, dyaw_deg=0.0, speed_mps=0.040, min_front_clearance_m=0.055):
    """Execute smooth omni-base micro-steps (`<= 0.16 m` per step) with pre-move LiDAR front-bumper collision check."""
    if abs(dyaw_deg) >= 1.0:
        res = sess.call({"op": "drive_step", "dx_m": 0.0, "dy_m": 0.0, "dyaw_rad": math.radians(float(dyaw_deg))})
        if not res.get("stop_confirmed"):
            raise RuntimeError(f"Rotation wheels not stopped: {res}")
        return [res]

    total = math.hypot(float(dx_m), float(dy_m))
    if total < 0.003:
        return []
    n_steps = max(1, int(math.ceil(total / 0.155)))
    step_dx = float(dx_m) / n_steps
    step_dy = float(dy_m) / n_steps
    logs = []
    for _ in range(n_steps):
        if step_dx > 0.005:
            st = sess.call({"op": "state", "with_lidar": True, "lidar_dur": 0.26})
            surf = measure_lidar_front_surfaces(parse_lidar_chassis_points(st.get("lidar_hex", "")))
            if surf.get("ok") and surf["bumper_clearance_m"] - step_dx < float(min_front_clearance_m):
                raise RuntimeError(
                    f"Forward bumper safety gate stopped move dx={step_dx:.3f}m: clearance={surf['bumper_clearance_m']:.3f}m"
                )
        res = sess.call({
            "op": "drive_step",
            "dx_m": step_dx,
            "dy_m": step_dy,
            "dyaw_rad": 0.0,
            "speed_mps": float(speed_mps),
        })
        if not res.get("stop_confirmed") or res.get("why") not in ("goal_reached",):
            raise RuntimeError(f"Translation step incomplete: {res}")
        logs.append(res)
    return logs


def stage_pick_paper_cup(sess, hub, out_dir, box_z_prior=0.155):
    """Stage 1: Locate upright paper cup, dock Right Arm A corridor (`y_chassis = -0.230m`),
    grasp horizontally around cup waist (`pitch = -40 deg, J5 = 2093`), and lift to `CARRY_CUP_SIDE_A`.
    """
    # 1) Switch active wrist stream to RightWrist (`rwrist`) and aim Head Gimbal at right-front cup area
    if hasattr(hub, "use_wrist"):
        hub.use_wrist("rwrist")
    st0 = sess.call({"op": "state", "with_lidar": True, "lidar_dur": 0.28})
    surf0 = measure_lidar_front_surfaces(parse_lidar_chassis_points(st0.get("lidar_hex", "")))
    sess.call({"op": "set_gimbal", "pan": 2295, "tilt": 2290})
    _, snap0 = save_triplet_snapshots(hub, out_dir, "01-cup-locate", fresh=True)
    st1 = sess.call({"op": "state", "with_lidar": False})
    cup_loc = localize_cup_3d(
        snap0["head_rgb"], snap0["rwrist_rgb"],
        st1["gimbal"][0], st1["gimbal"][1],
        st1["arm_a_pos6"][:5], lidar_info=surf0, box_z_prior=box_z_prior,
    )
    if not cup_loc.get("found"):
        raise RuntimeError("Paper cup not detected in Head or RightWrist camera")

    cx, cy, cz_waist = cup_loc["xyz_waist_chassis_m"]
    # Target cup position in chassis for Right Arm A (`x_rkin = 0.242m -> x_chassis = 0.314m`, `y_chassis = -0.228m`)
    goal_cx = 0.314
    goal_cy = -0.228
    dx_need = max(-0.12, min(0.14, cx - goal_cx))
    dy_need = max(-0.14, min(0.14, cy - goal_cy))
    drive_logs = []
    if abs(dy_need) >= 0.008:
        drive_logs.extend(drive_checked(sess, dx_m=0.0, dy_m=dy_need, speed_mps=0.036))
    if abs(dx_need) >= 0.008:
        drive_logs.extend(drive_checked(sess, dx_m=dx_need, dy_m=0.0, speed_mps=0.036, min_front_clearance_m=0.050))

    # 2) Fold Right Arm A to CARRY_CUP_SIDE_A + open jaws wide (`2045`), then re-observe stereo for fine alignment!
    cur_a5 = sess.call({"op": "state", "with_lidar": False})["arm_a_pos6"][:5]
    fold_wps = build_safe_fold_wps(cur_a5, CARRY_CUP_SIDE_A, arm_side="A")
    mv_pre = sess.call({"op": "move_smooth", "arm": "A", "wps": fold_wps, "cruise_speed": 155, "tol": 24, "grip_cap": 270})
    if not mv_pre.get("arrived"):
        raise RuntimeError(f"Arm A failed to reach pre-cup pose: {mv_pre}")
    sess.call({"op": "grip_open", "arm": "A", "goal": GRIP_OPEN_A_CUP})

    _, snap1 = save_triplet_snapshots(hub, out_dir, "02-cup-docked", fresh=True)
    st2 = sess.call({"op": "state", "with_lidar": False})
    cup_fine = localize_cup_3d(
        snap1["head_rgb"], snap1["rwrist_rgb"],
        st2["gimbal"][0], st2["gimbal"][1],
        st2["arm_a_pos6"][:5], box_z_prior=box_z_prior,
    )
    if cup_fine.get("found"):
        cx_f, cy_f, cz_f = cup_fine["xyz_waist_chassis_m"]
    else:
        cx_f, cy_f, cz_f = cx - dx_need, cy - dy_need, cz_waist

    # Micro lateral base correction if |cy_f - (-0.228)| > 1.4 cm (keep Arm A straight y_rkin ~ 0!)
    lat_err = cy_f - (-0.228)
    if abs(lat_err) > 0.014:
        step_y = max(-0.05, min(0.05, lat_err))
        drive_logs.extend(drive_checked(sess, dx_m=0.0, dy_m=step_y, speed_mps=0.032))
        cy_f -= step_y

    # Convert cup waist to Arm A local rkin coordinates (clamped to verified -40 deg IK corridor)
    x_rk_cup = max(0.215, min(0.258, float(cx_f - mcl.A_IN_CHASSIS[0])))
    y_rk_cup = max(-0.022, min(0.022, float(cy_f - mcl.A_IN_CHASSIS[1])))
    z_rk_cup = max(-0.045, min(0.025, float(cz_f - mcl.A_IN_CHASSIS[2])))
    z_rk_hover = min(0.050, z_rk_cup + 0.038)

    # 3) Approach slightly back (`x_rk - 0.028`) via anti-bulge Cartesian unfold, then glide forward onto cup waist
    x_standoff = max(0.215, x_rk_cup - 0.028)
    cur_a5 = sess.call({"op": "state", "with_lidar": False})["arm_a_pos6"][:5]
    unfold_hover_wps = build_unfold_to_pose_wps(
        cur_a5,
        [x_standoff, y_rk_cup, z_rk_hover],
        goal_pitch_deg=-40.0,
        arm_side="A",
        j5_a_ticks=J5_A_HORIZONTAL_JAWS,
        standoff_x=x_standoff,
    )
    mv_h = sess.call({"op": "move_smooth", "arm": "A", "wps": unfold_hover_wps, "cruise_speed": 140, "tol": 20, "grip_cap": 270})
    if not mv_h.get("arrived"):
        raise RuntimeError(f"Arm A hover not settled: {mv_h}")

    wps_in, _ = build_cartesian_line_wps(
        [x_standoff, y_rk_cup, z_rk_hover],
        [x_rk_cup, y_rk_cup, z_rk_cup],
        pitch_deg=-40.0,
        arm_side="A",
        seed_pos5=mv_h["pos"][:5],
        step_m=0.015,
    )
    mv_in = sess.call({
        "op": "move_smooth",
        "arm": "A",
        "wps": wps_in,
        "cruise_speed": 115,
        "tol": 18,
        "contact_guard": True,
        "thresh": 220,
        "grip_cap": 270,
    })
    save_triplet_snapshots(hub, out_dir, "03-cup-preclose", fresh=True)

    # 4) Gentle force-controlled close around paper cup wall (`torque_cap=265`, never crushes paper cup!)
    grip = sess.call({
        "op": "grip_close",
        "arm": "A",
        "goal": GRIP_CLOSE_A_CUP,
        "load_thresh": 32,
        "squeeze": 18,
        "torque_cap": 265,
    })
    g_info = grip["grip"]
    if not (g_info["stalled"] or g_info["pos"] >= GRIP_CLOSE_A_CUP + 22):
        sess.call({"op": "grip_open", "arm": "A", "goal": GRIP_OPEN_A_CUP})
        cur_fail = sess.call({"op": "state", "with_lidar": False})["arm_a_pos6"][:5]
        sess.call({"op": "move_smooth", "arm": "A", "wps": build_safe_fold_wps(cur_fail, OBS_A, "A"), "cruise_speed": 140})
        raise RuntimeError(f"Paper cup grasp missed (jaws closed empty): {g_info}")

    # 5) Lift straight vertically up +4.2 cm off box, then settle into `CARRY_CUP_SIDE_A` (contact_guard OFF on lift!)
    cur_grasp5 = grip["pos"][:5]
    z_lift = min(0.052, z_rk_cup + 0.045)
    wps_up, _ = build_cartesian_line_wps(
        [x_rk_cup, y_rk_cup, z_rk_cup],
        [max(0.218, x_rk_cup - 0.015), 0.0, z_lift],
        pitch_deg=-40.0,
        arm_side="A",
        seed_pos5=cur_grasp5,
        step_m=0.018,
    )
    mv_up = sess.call({"op": "move_smooth", "arm": "A", "wps": wps_up + [CARRY_CUP_SIDE_A], "cruise_speed": 135, "tol": 24, "grip_cap": 265})
    if not mv_up.get("arrived"):
        raise RuntimeError(f"Paper cup lift not settled: {mv_up}")

    save_triplet_snapshots(hub, out_dir, "04-cup-carrying", fresh=True)
    return {
        "stage": "pick_paper_cup",
        "cup_initial": cup_loc,
        "cup_fine": cup_fine,
        "rkin_grasp_xyz": [round(x_rk_cup, 4), round(y_rk_cup, 4), round(z_rk_cup, 4)],
        "grip": g_info,
        "drives": drive_logs,
    }


def stage_open_drawer_left_arm(sess, hub, out_dir, pull_stroke_m=0.140):
    """Stage 2: Align chassis perpendicular to cabinet & center brown U-handle in Left Arm B corridor (`Y = +0.230m`),
    clamp handle vertically (`J5_B = 1040`), pull linearly backward via holonomic base with LiDAR & load monitoring,
    release handle, and fold Left Arm B back to `SAFE_OBS_B`.
    """
    # 1) Aim Head Gimbal left toward cabinet front (`pan=1890, tilt=2250`), capture Head + LeftWrist (`include_both_wrists=True` multiplexes Bus 2!)
    if hasattr(hub, "use_wrist"):
        hub.use_wrist("rwrist")  # keeps Bus 2 on `head` first
    sess.call({"op": "set_gimbal", "pan": 1890, "tilt": 2250})
    st0 = sess.call({"op": "state", "with_lidar": True, "lidar_dur": 0.30})
    surf0 = measure_lidar_front_surfaces(parse_lidar_chassis_points(st0.get("lidar_hex", "")))

    drive_logs = []
    # Align chassis heading orthogonal to cabinet/box plane if |yaw| >= 2.5 deg
    yaw_err = surf0.get("surface_yaw_deg")
    if yaw_err is not None and 2.5 <= abs(float(yaw_err)) <= 22.0:
        drive_logs.extend(drive_checked(sess, dyaw_deg=-float(yaw_err)))
        st0 = sess.call({"op": "state", "with_lidar": True, "lidar_dur": 0.28})
        surf0 = measure_lidar_front_surfaces(parse_lidar_chassis_points(st0.get("lidar_hex", "")))

    _, snap0 = save_triplet_snapshots(hub, out_dir, "05-drawer-locate", fresh=True, include_both_wrists=True)
    hdl0 = localize_drawer_handle_3d(
        snap0["head_rgb"], snap0["lwrist_rgb"],
        st0["gimbal"][0], st0["gimbal"][1],
        st0["arm_b_pos6"][:5], lidar_info=surf0,
    )
    if not hdl0.get("found"):
        raise RuntimeError("Cabinet brown drawer handle not detected in LeftWrist or Head camera")

    hx, hy, hz = hdl0["xyz_handle_chassis_m"]
    # Dock base so handle sits directly ahead of Left Arm B (`x_rkin_B = 0.242m -> x_chassis = 0.314m`, `y_chassis = +0.230m`)
    goal_hx = 0.314
    goal_hy = 0.230
    dy_need = max(-0.18, min(0.18, hy - goal_hy))
    dx_need = max(-0.14, min(0.14, hx - goal_hx))
    if abs(dy_need) >= 0.008:
        drive_logs.extend(drive_checked(sess, dx_m=0.0, dy_m=dy_need, speed_mps=0.036))
    if abs(dx_need) >= 0.008:
        drive_logs.extend(drive_checked(sess, dx_m=dx_need, dy_m=0.0, speed_mps=0.034, min_front_clearance_m=0.045))

    # Re-localize handle right after docking using fresh Head + LeftWrist stereo (`include_both_wrists=True`)!
    st1 = sess.call({"op": "state", "with_lidar": True, "lidar_dur": 0.28})
    surf_before_pull = measure_lidar_front_surfaces(parse_lidar_chassis_points(st1.get("lidar_hex", "")))
    _, snap1 = save_triplet_snapshots(hub, out_dir, "06-drawer-docked", fresh=True, include_both_wrists=True)
    hdl1 = localize_drawer_handle_3d(
        snap1["head_rgb"], snap1["lwrist_rgb"],
        st1["gimbal"][0], st1["gimbal"][1],
        st1["arm_b_pos6"][:5], lidar_info=surf_before_pull,
    )
    if hdl1.get("found"):
        hx_f, hy_f, hz_f = hdl1["xyz_handle_chassis_m"]
    else:
        hx_f, hy_f, hz_f = hx - dx_need, hy - dy_need, hz

    if abs(hy_f - 0.230) > 0.015:
        corr_y = max(-0.05, min(0.05, hy_f - 0.230))
        drive_logs.extend(drive_checked(sess, dx_m=0.0, dy_m=corr_y, speed_mps=0.032))
        hy_f -= corr_y

    # 2) Compute Arm B `rkin` coordinates for vertical-jaw (`J5_B = 1040`) clamp on the horizontal U-handle
    x_rk_h = max(0.232, min(0.258, float(hx_f - mcl.B_IN_CHASSIS[0]) + 0.008))
    y_rk_h = max(-0.020, min(0.020, float(hy_f - mcl.B_IN_CHASSIS[1])))
    z_rk_h = max(-0.080, min(0.020, float(hz_f - mcl.B_IN_CHASSIS[2])))
    x_pre = max(0.224, x_rk_h - 0.028)

    # First fold Arm B cleanly into SAFE_OBS_B and open gripper wide (`2760`)
    cur_b5 = st1["arm_b_pos6"][:5]
    sess.call({"op": "move_smooth", "arm": "B", "wps": build_safe_fold_wps(cur_b5, SAFE_OBS_B, "B"), "cruise_speed": 140, "tol": 26})
    sess.call({"op": "grip_open", "arm": "B", "goal": GRIP_OPEN_B})

    # Move to pre-handle pose via anti-bulge Cartesian unfold with J5 rotated -90 deg (`J5_B = 1040` -> jaws open TOP & BOTTOM!)
    unfold_b_wps = build_unfold_to_pose_wps(
        SAFE_OBS_B,
        [x_pre, y_rk_h, z_rk_h],
        goal_pitch_deg=-10.0,
        arm_side="B",
        j5_a_ticks=J5_A_FOR_B_VERTICAL_JAWS,
        standoff_x=x_pre,
    )
    mv_pre_b = sess.call({"op": "move_smooth", "arm": "B", "wps": unfold_b_wps, "cruise_speed": 135, "tol": 20, "grip_cap": 380})
    if not mv_pre_b.get("arrived"):
        raise RuntimeError(f"Arm B failed to reach pre-handle pose: {mv_pre_b}")

    wps_adv, _ = build_cartesian_line_wps(
        [x_pre, y_rk_h, z_rk_h],
        [x_rk_h, y_rk_h, z_rk_h],
        pitch_deg=-10.0,
        arm_side="B",
        j5_a_ticks=J5_A_FOR_B_VERTICAL_JAWS,
        seed_pos5=mv_pre_b["pos"][:5],
        step_m=0.014,
    )
    sess.call({
        "op": "move_smooth",
        "arm": "B",
        "wps": wps_adv,
        "cruise_speed": 105,
        "tol": 18,
        "contact_guard": True,
        "thresh": 230,
        "grip_cap": 380,
    })

    # 3) Clamp the horizontal U-handle firmly (`GRIP_CLOSE_B = 2045`)
    grip_b = sess.call({
        "op": "grip_close",
        "arm": "B",
        "goal": GRIP_CLOSE_B,
        "load_thresh": 48,
        "squeeze": 28,
        "torque_cap": 395,
    })
    gb_info = grip_b["grip"]
    if not (gb_info["stalled"] or gb_info["pos"] >= GRIP_CLOSE_B + 14):
        sess.call({"op": "grip_open", "arm": "B", "goal": GRIP_OPEN_B})
        cur_b_fail = sess.call({"op": "state", "with_lidar": False})["arm_b_pos6"][:5]
        sess.call({"op": "move_smooth", "arm": "B", "wps": build_safe_fold_wps(cur_b_fail, SAFE_OBS_B, "B"), "cruise_speed": 135})
        sess.call({"op": "release_arm", "arm": "B", "ids": [1, 2, 3, 4, 5]})
        raise RuntimeError(f"Left Arm B missed drawer handle (jaws closed empty): {gb_info}")

    # 4) Holonomic Linear Pull (`3 x -0.047 m`) while monitoring Arm B load guard & LiDAR cabinet body distance!
    n_pull = 3
    step_pull = -abs(float(pull_stroke_m)) / n_pull
    pulled_m = 0.0
    pull_logs = []
    cab_x0 = surf_before_pull.get("left_cabinet_x_m")
    for k_pull in range(n_pull):
        drv_p = sess.call({
            "op": "drive_step",
            "dx_m": step_pull,
            "dy_m": 0.0,
            "dyaw_rad": 0.0,
            "speed_mps": 0.032,
            "guard_arm": "B",
            "guard_thresh": 285,
        })
        pull_logs.append(drv_p)
        pulled_m += abs(float(drv_p["odom"][0]))
        if drv_p.get("why") == "arm_load_guard":
            # Drawer reached its mechanical stop!
            break

    st_after_pull = sess.call({"op": "state", "with_lidar": True, "lidar_dur": 0.28})
    surf_after_pull = measure_lidar_front_surfaces(parse_lidar_chassis_points(st_after_pull.get("lidar_hex", "")))
    cab_x1 = surf_after_pull.get("left_cabinet_x_m")
    lidar_open_m = round(float(cab_x1 - cab_x0), 4) if (cab_x0 is not None and cab_x1 is not None) else round(pulled_m, 4)

    # 5) Release handle, retract horizontally -4 cm, fold Arm B to SAFE_OBS_B, and release Arm B torque (keeps J3 cool!)
    sess.call({"op": "grip_open", "arm": "B", "goal": GRIP_OPEN_B})
    cur_b_open = sess.call({"op": "state", "with_lidar": False})["arm_b_pos6"][:5]
    wps_ret_b, _ = build_cartesian_line_wps(
        [x_rk_h, y_rk_h, z_rk_h],
        [x_pre, y_rk_h, z_rk_h],
        pitch_deg=-10.0,
        arm_side="B",
        j5_a_ticks=J5_A_FOR_B_VERTICAL_JAWS,
        seed_pos5=cur_b_open,
        step_m=0.016,
    )
    mv_ret_b = sess.call({"op": "move_smooth", "arm": "B", "wps": wps_ret_b, "cruise_speed": 125, "tol": 22})
    fold_b_wps = build_safe_fold_wps(mv_ret_b["pos"][:5], SAFE_OBS_B, arm_side="B")
    sess.call({"op": "move_smooth", "arm": "B", "wps": fold_b_wps, "cruise_speed": 140, "tol": 26})
    sess.call({"op": "release_arm", "arm": "B", "ids": [1, 2, 3, 4, 5, 6]})

    save_triplet_snapshots(hub, out_dir, "07-drawer-opened", fresh=True)
    return {
        "stage": "open_drawer",
        "handle_3d": hdl1 if hdl1.get("found") else hdl0,
        "rkin_handle_xyz": [round(x_rk_h, 4), round(y_rk_h, 4), round(z_rk_h, 4)],
        "grip_b": gb_info,
        "pulled_odom_m": round(pulled_m, 4),
        "lidar_drawer_open_m": lidar_open_m,
        "pull_steps": pull_logs,
        "z_handle_chassis_m": round(float(hz_f), 4),
    }


def locate_handle_on_z_plane_head(head_rgb, gimbal_pan, gimbal_tilt, z_handle_m, prefer_y_chassis=-0.230):
    """Locate the pulled-out drawer's brown U-handle in Head RGB by intersecting its 2D ray with known height `Z = z_handle_m`.
    Eliminates lateral omni-wheel slip when aligning Right Arm A over the opened drawer cavity!
    """
    cands = detect_brown_handle_2d(head_rgb, search_ymin=60, search_ymax=475)
    best = None
    best_dist = 999.0
    for c in cands:
        oh, dh = aik.head_uv_to_chassis_ray(c["uv"][0], c["uv"][1], gimbal_pan, gimbal_tilt)
        pt = aik.intersect_ray_z_plane(oh, dh, float(z_handle_m))
        if pt is None:
            continue
        if not (0.18 <= float(pt[0]) <= 0.72 and -0.48 <= float(pt[1]) <= 0.35):
            continue
        d_y = abs(float(pt[1]) - float(prefer_y_chassis))
        if d_y < best_dist:
            best_dist = d_y
            best = {
                "found": True,
                "xyz_handle_chassis_m": [round(float(pt[0]), 4), round(float(pt[1]), 4), round(float(z_handle_m), 4)],
                "head_det": c,
            }
    return best or {"found": False}


def stage_place_cup_and_close_drawer(sess, hub, out_dir, drawer_info, close_arm="A"):
    """Stage 3 & 4: Shift omni-base LEFT (`+Y`, slip-compensated + visual closed-loop on pulled-out brown U-handle!)
    so Right Arm A aligns dead-center over the pulled-out open drawer cavity, lower the upright paper cup gently
    into the drawer tray, release & lift vertically clear, then push the drawer closed!
    """
    z_handle_ch = float(drawer_info.get("z_handle_chassis_m", 0.195))
    open_len_m = max(0.09, min(0.17, float(drawer_info.get("pulled_odom_m", 0.135))))

    # 1) Lateral handoff: Kiwi omni lateral efficiency on smooth floor is ~0.78 -> initial shift +0.54 m (3 x 0.18 m),
    #    followed by up to 3 visual closed-loop micro-alignments on the pulled-out drawer's brown U-handle!
    drive_logs = []
    drive_logs.extend(drive_checked(sess, dx_m=0.0, dy_m=0.540, speed_mps=0.048))

    if hasattr(hub, "use_wrist"):
        hub.use_wrist("rwrist")
    sess.call({"op": "set_gimbal", "pan": 2285, "tilt": 2160})

    x_place = 0.236  # Arm A jaw target in rkin -> x_chassis = 0.0723 + 0.236 = 0.3083 m
    target_cavity_x = 0.0723 + x_place
    # Cavity midpoint sits ~0.55 * open_len_m behind (+X) the pulled-out brown handle!
    desired_handle_x = max(0.215, target_cavity_x - 0.55 * open_len_m)
    desired_handle_y = -0.228

    vis_align_logs = []
    handle_pulled = {"found": False}
    for align_it in range(3):
        _, snap_al = save_triplet_snapshots(hub, out_dir, f"08a-drawer-align-{align_it}", fresh=True)
        handle_pulled = locate_handle_on_z_plane_head(snap_al["head_rgb"], 2285, 2160, z_handle_ch, prefer_y_chassis=desired_handle_y)
        if not handle_pulled.get("found"):
            break
        hx_now, hy_now, _ = handle_pulled["xyz_handle_chassis_m"]
        err_y = hy_now - desired_handle_y
        err_x = hx_now - desired_handle_x
        vis_align_logs.append({"iter": align_it, "handle_xy": [hx_now, hy_now], "err_xy": [round(err_x, 4), round(err_y, 4)]})
        if abs(err_y) <= 0.016 and abs(err_x) <= 0.018:
            break
        if abs(err_y) > 0.016:
            cmd_dy = max(-0.14, min(0.14, err_y / 0.80))
            drive_logs.extend(drive_checked(sess, dx_m=0.0, dy_m=cmd_dy, speed_mps=0.035))
        if abs(err_x) > 0.018:
            cmd_dx = max(-0.08, min(0.08, err_x * 0.85))
            drive_logs.extend(drive_checked(sess, dx_m=cmd_dx, dy_m=0.0, speed_mps=0.032, min_front_clearance_m=0.025))

    if not vis_align_logs:
        # Fallback if handle was occluded by Arm A holding cup: advance half drawer stroke into open cavity
        advance_x = min(0.065, 0.50 * open_len_m)
        drive_logs.extend(drive_checked(sess, dx_m=advance_x, dy_m=0.0, speed_mps=0.034, min_front_clearance_m=0.030))
    else:
        advance_x = 0.055

    sess.call({"op": "set_gimbal", "pan": 2250, "tilt": 2040})
    save_triplet_snapshots(hub, out_dir, "08-above-open-drawer", fresh=True)

    # 2) Hover Right Arm A above the open drawer cavity (`x_rkin=0.235, y_rkin=0.0, z_rkin=+0.048, pitch=-40 deg`)
    cur_a5 = sess.call({"op": "state", "with_lidar": False})["arm_a_pos6"][:5]
    x_place = 0.236
    z_hover = 0.048
    # Drawer floor is ~3.5 cm below handle center -> cup waist at touchdown is near handle elevation!
    z_place_goal = max(-0.095, min(-0.015, (z_handle_ch + 0.005) - float(mcl.A_IN_CHASSIS[2])))

    p_above, _, _ = solve_ik_checked([x_place, 0.0, z_hover], pitch_deg=-40.0, arm_side="A", seed_pos5=cur_a5)
    mv_abv = sess.call({"op": "move_smooth", "arm": "A", "wps": [p_above], "cruise_speed": 135, "tol": 20, "grip_cap": 265})
    if not mv_abv.get("arrived"):
        raise RuntimeError(f"Arm A failed to reach above-drawer pose: {mv_abv}")

    # 3) Vertical straight descent into open drawer tray with sensitive floor-touch `contact_guard` (`thresh=205`)
    wps_down, _ = build_cartesian_line_wps(
        [x_place, 0.0, z_hover],
        [x_place, 0.0, z_place_goal],
        pitch_deg=-40.0,
        arm_side="A",
        seed_pos5=mv_abv["pos"][:5],
        step_m=0.016,
    )
    mv_down = sess.call({
        "op": "move_smooth",
        "arm": "A",
        "wps": wps_down,
        "cruise_speed": 105,
        "tol": 18,
        "contact_guard": True,
        "thresh": 205,
        "grip_cap": 265,
    })

    # 4) Open Right Arm A jaws to release the upright paper cup, then lift STRAIGHT VERTICALLY UP clear of cup & drawer wall!
    op_cup = sess.call({"op": "grip_open", "arm": "A", "goal": GRIP_OPEN_A_CUP})
    time.sleep(0.15)
    save_triplet_snapshots(hub, out_dir, "09-cup-placed-in-drawer", fresh=True)

    cur_rel5 = op_cup["pos"][:5]
    jaw_rel_rk, _ = arm_fk_in_chassis(cur_rel5, arm_side="A")
    wps_extract, _ = build_cartesian_line_wps(
        [float(jaw_rel_rk[0]), float(jaw_rel_rk[1]), float(jaw_rel_rk[2])],
        [x_place, 0.0, 0.050],
        pitch_deg=-40.0,
        arm_side="A",
        seed_pos5=cur_rel5,
        step_m=0.018,
    )
    mv_ext = sess.call({"op": "move_smooth", "arm": "A", "wps": wps_extract, "cruise_speed": 135, "tol": 22})
    sess.call({"op": "move_smooth", "arm": "A", "wps": build_safe_fold_wps(mv_ext["pos"][:5], OBS_A, "A"), "cruise_speed": 150, "tol": 24})

    # 5) Stage 4: Close the drawer smoothly!
    # Back up slightly (`-(advance_x + 0.045)`) so the pulled-out drawer front faceplate is cleanly in front of the pushing arm
    drive_logs.extend(drive_checked(sess, dx_m=-(advance_x + 0.045), dy_m=0.0, speed_mps=0.036))

    if close_arm == "B":
        drive_logs.extend(drive_checked(sess, dx_m=0.0, dy_m=-0.460, speed_mps=0.045))
        push_arm = "B"
        obs_push = SAFE_OBS_B
        grip_push_closed = GRIP_PUSH_CLOSED_B
        z_rk_push = max(-0.080, min(-0.005, z_handle_ch - float(mcl.B_IN_CHASSIS[2])))
    else:
        push_arm = "A"
        obs_push = OBS_A
        grip_push_closed = GRIP_PUSH_CLOSED_A
        z_rk_push = max(-0.085, min(-0.005, z_handle_ch - float(mcl.A_IN_CHASSIS[2])))

    # Close jaws into a smooth blunt pusher, unfold WITHOUT forward bulge to `x_rkin = 0.225 m` facing drawer front panel, and drive forward
    sess.call({"op": "grip_close", "arm": push_arm, "goal": grip_push_closed, "load_thresh": 45, "squeeze": 10, "torque_cap": 300})
    cur_p5 = sess.call({"op": "state", "with_lidar": False})[f"arm_{push_arm.lower()}_pos6"][:5]
    unfold_push_wps = build_unfold_to_pose_wps(
        cur_p5,
        [0.225, 0.0, z_rk_push],
        goal_pitch_deg=-16.0,
        arm_side=push_arm,
        j5_a_ticks=J5_A_HORIZONTAL_JAWS,
        standoff_x=0.215,
    )
    mv_push_pre = sess.call({"op": "move_smooth", "arm": push_arm, "wps": unfold_push_wps, "cruise_speed": 135, "tol": 20, "grip_cap": 300})
    if not mv_push_pre.get("arrived"):
        raise RuntimeError(f"Arm {push_arm} failed to reach drawer-push pose: {mv_push_pre}")

    push_total = open_len_m + 0.055
    n_push = 3
    push_step = push_total / n_push
    push_logs = []
    for _ in range(n_push):
        drv_c = sess.call({
            "op": "drive_step",
            "dx_m": push_step,
            "dy_m": 0.0,
            "dyaw_rad": 0.0,
            "speed_mps": 0.032,
            "guard_arm": push_arm,
            "guard_thresh": 255,
        })
        push_logs.append(drv_c)
        if drv_c.get("why") == "arm_load_guard":
            break

    # Retract base -3.5 cm and fold pushing arm cleanly back to rest
    sess.call({"op": "drive_step", "dx_m": -0.035, "dy_m": 0.0, "dyaw_rad": 0.0, "speed_mps": 0.032})
    cur_end5 = sess.call({"op": "state", "with_lidar": False})[f"arm_{push_arm.lower()}_pos6"][:5]
    sess.call({"op": "move_smooth", "arm": push_arm, "wps": build_safe_fold_wps(cur_end5, obs_push, push_arm), "cruise_speed": 145, "tol": 24})
    sess.call({"op": "release_arm", "arm": push_arm, "ids": [1, 2, 3, 4, 5, 6]})

    save_triplet_snapshots(hub, out_dir, "10-drawer-closed-done", fresh=True)
    return {
        "stage": "place_and_close",
        "z_place_rkin_m": round(z_place_goal, 4),
        "cup_descent_contact": bool(mv_down.get("contact_stopped")),
        "cup_released": bool(op_cup.get("grip", {}).get("opened")),
        "close_arm": push_arm,
        "push_steps": push_logs,
        "drives": drive_logs,
    }


# ---------------------------------------------------------------------------
# 5B. Stationary Taught + Closed-Loop Visual-Adapted Bimanual Pipeline
#     (Derived from live dual-arm demonstration `dual-20261217-183152`)
# ---------------------------------------------------------------------------
TAUGHT_PARK_A = [1991, 955, 3115, 2625, 2091]
RIGHT_STANDBY_EMPTY_A = [1991, 955, 3115, 2625, 2091]
RIGHT_STANDBY_HOLD_CUP_A = [1958, 965, 3122, 2151, 2092]
TAUGHT_PARK_B = [2023, 1045, 2925, 2222, 1095]  # J3=2925 <= 2939 EEPROM max, J5=1095 vertical/hook orientation
TAUGHT_GIMBAL_REF = (2329, 2321)
TAUGHT_CUP_REF_Q5 = [2046, 2815, 1938, 1336, 2090]
TAUGHT_CUP_HEAD_UV_REF = (400.5, 314.7)
TAUGHT_CUP_HEAD_V_BOTTOM_REF = 346.3
TAUGHT_CUP_Z_LIFT_M = 0.030  # Lift +3.0 cm clear above cardboard box surface (`z_rk: -0.1023 -> -0.0723 m`)
GRIP_OPEN_A_TAUGHT = 2090

# Exact RDP-simplified joint trajectories recorded in `right-20261217-190556` (all strictly inside EEPROM limits)
RIGHT_UNFOLD_TO_CUP_KFS = [
    [1991, 955, 3079, 2625, 2091],
    [1991, 996, 2861, 2490, 2091],
    [1991, 1143, 2848, 2290, 2092],
    [1992, 1314, 2768, 2149, 2092],
    [1997, 1553, 2763, 1855, 2092],
    [1999, 1799, 2704, 1618, 2092],
    [2000, 2005, 2649, 1456, 2092],
    [2026, 2141, 2609, 1387, 2092],
    [2040, 2269, 2503, 1352, 2092],
    [2045, 2417, 2421, 1301, 2092],
    [2045, 2605, 2236, 1300, 2092],
    [2046, 2774, 2012, 1305, 2092],
    [2046, 2815, 1938, 1336, 2090],
]
RIGHT_FOLD_EMPTY_KFS = [
    [2037, 2774, 2012, 1305, 2092],
    [2043, 2605, 2236, 1300, 2092],
    [2045, 2417, 2421, 1301, 2092],
    [2040, 2269, 2503, 1352, 2092],
    [2026, 2141, 2609, 1387, 2092],
    [2000, 2005, 2649, 1456, 2092],
    [1999, 1799, 2704, 1618, 2092],
    [1997, 1553, 2763, 1855, 2092],
    [1992, 1314, 2768, 2149, 2092],
    [1991, 1143, 2848, 2290, 2092],
    [1991, 996, 2861, 2490, 2091],
    RIGHT_STANDBY_EMPTY_A,
]
RIGHT_LIFT_AND_FOLD_CUP_KFS = [
    [2004, 2800, 1949, 1377, 2092],
    [2002, 2570, 2147, 1377, 2092],
    [2000, 2472, 2241, 1377, 2092],
    [1936, 2328, 2389, 1377, 2094],
    [1931, 2168, 2536, 1375, 2094],
    [1926, 2022, 2656, 1372, 2095],
    [1932, 1846, 2762, 1376, 2095],
    [1928, 1582, 2989, 1377, 2095],
    [1931, 1375, 3068, 1379, 2094],
    [1931, 1248, 3122, 1381, 2094],
    [1931, 1033, 3124, 1637, 2094],
    [1961, 957, 3124, 1848, 2092],
    RIGHT_STANDBY_HOLD_CUP_A,
]
RIGHT_LOWER_CUP_TO_BOX_KFS = [
    [1961, 957, 3124, 1848, 2092],
    [1931, 1033, 3124, 1637, 2094],
    [1931, 1248, 3122, 1381, 2094],
    [1931, 1375, 3068, 1379, 2094],
    [1928, 1582, 2989, 1377, 2095],
    [1932, 1846, 2762, 1376, 2095],
    [1926, 2022, 2656, 1372, 2095],
    [1931, 2168, 2536, 1375, 2094],
    [1936, 2328, 2389, 1377, 2094],
    [2042, 2472, 2241, 1350, 2092],
    [2044, 2640, 2095, 1340, 2091],
    [2045, 2814, 1938, 1336, 2090],
]

# Exact RDP-simplified Left-Arm trajectories recorded in `left-20261217-193748`
LEFT_OPEN_PRE_JAWS_KFS = [
    [2061, 1097, 2925, 2681, 1097],
    [2061, 1104, 2805, 2681, 1097],
    [2061, 1286, 2689, 2676, 1097],
    [2061, 1391, 2486, 2685, 1096],
    [2060, 1468, 2496, 2704, 1095],
]
LEFT_OPEN_HOOK_DOWN_KFS = [
    [2059, 1677, 2403, 2650, 1094],
    [2060, 1876, 2363, 2490, 1094],
    [2060, 2042, 2211, 2490, 1094],
    [2058, 2246, 2074, 2491, 1094],
    [2021, 2251, 2075, 2491, 1094],
    [2018, 2295, 2073, 2491, 1094],
]
LEFT_OPEN_PULL_AND_FOLD_KFS = [
    [2018, 2285, 2155, 2496, 1095],
    [2018, 2234, 2260, 2486, 1095],
    [2018, 2183, 2348, 2396, 1095],
    [2018, 1970, 2573, 2395, 1095],
    [2018, 1816, 2714, 2395, 1096],
    [2022, 1672, 2709, 2395, 1096],
    [2022, 1572, 2709, 2246, 1096],
    [2024, 1410, 2718, 2241, 1096],
    [2024, 1161, 2897, 2242, 1096],
    [2023, 1045, 2925, 2242, 1096],
]
LEFT_CLOSE_PUSH_KFS = [
    [2021, 1045, 2925, 2654, 1097],
    [2020, 1124, 2925, 2729, 1096],
    [2020, 1298, 2885, 2656, 1096],
    [2019, 1476, 2833, 2547, 1096],
    [2018, 1622, 2791, 2370, 1096],
    [2018, 1843, 2657, 2267, 1096],
    [2018, 2031, 2498, 2221, 1096],
    [2018, 2149, 2381, 2215, 1096],
    [2018, 2252, 2158, 2242, 1096],  # +4.3 cm horizontal +X follow-through (`X=+0.438m` in base_link) for flush drawer closure
]
LEFT_CLOSE_FOLD_KFS = [
    [2019, 2049, 2390, 2221, 1097],
    [2022, 1904, 2445, 2218, 1097],
    [2022, 1580, 2672, 2216, 1096],
    [2022, 1222, 2902, 2219, 1095],
    TAUGHT_PARK_B,
]
TAUGHT_B_PULL_WPS = LEFT_OPEN_PULL_AND_FOLD_KFS

# Exact RDP-simplified Right-Arm Cup-to-Drawer trajectories recorded in `place-20261217-194957`
PLACE_HIGH_PAUSE_A = [1930, 2052, 1953, 2178, 2092]  # User's 6s high-lifted pause pose (t=89.62..95.59s)
PLACE_LIFT_FROM_BOX_TO_HIGH_PAUSE_KFS = [
    [2004, 2510, 2157, 1440, 2092],
    [1966, 2371, 2146, 1674, 2092],
    [1942, 2273, 2147, 1745, 2092],
    [1931, 2132, 2133, 1923, 2092],
    [1931, 2112, 1967, 2083, 2092],
    PLACE_HIGH_PAUSE_A,
]
PLACE_UNFOLD_CARRY_TO_HIGH_PAUSE_KFS = [
    [1931, 1033, 3124, 1637, 2094],
    [1931, 1375, 3068, 1379, 2094],
    [1928, 1582, 2989, 1377, 2095],
    [1932, 1846, 2762, 1376, 2095],
    PLACE_HIGH_PAUSE_A,
]
PLACE_SWING_AND_DESCEND_IN_DRAWER_KFS = [
    [1849, 2056, 1951, 2175, 2092],
    [1729, 2056, 1950, 2175, 2093],
    [1537, 2056, 1949, 2175, 2093],
    [1458, 2063, 1948, 2174, 2093],
    [1449, 2214, 1794, 2174, 2093],
    [1436, 2302, 1775, 2173, 2093],
    [1435, 2384, 1683, 2173, 2093],
    [1436, 2455, 1625, 2145, 2094],  # +3.6 cm higher above drawer top rim (`Z=+0.189m` vs old `+0.153m`)
]
# 1) Lift straight up clear of cup & drawer with open jaws -> 2) Rotate J1 horizontally to face initial direction `1991` -> 3) Fold smoothly back
PLACE_LIFT_UP_OPEN_JAWS_KFS = [
    [1436, 2240, 2010, 1980, 2094],
    [1455, 2052, 1951, 2175, 2093],
]
PLACE_TURN_TO_INIT_AND_FOLD_KFS = [
    [1680, 2052, 1952, 2176, 2092],
    [1860, 2052, 1953, 2177, 2092],
    [1991, 2052, 1953, 2178, 2092],
    [1991, 1790, 2350, 2178, 2092],
    [1991, 1480, 2680, 2250, 2092],
    [1991, 1143, 2848, 2420, 2092],
    TAUGHT_PARK_A,
]


def build_dense_joint_wps(cur5, keyframes5, arm_side="A", max_step=210):
    """Interpolate validated 5-DoF joint keyframes smoothly inside live EEPROM limits."""
    limits = ARM_A_EEPROM_LIMITS if arm_side == "A" else ARM_B_EEPROM_LIMITS
    c = [max(limits[i + 1][0] + 8, min(limits[i + 1][1] - 8, int(cur5[i]))) for i in range(5)]
    dense = []
    prev = c
    for raw_wp in keyframes5:
        wp = [max(limits[i + 1][0] + 8, min(limits[i + 1][1] - 8, int(raw_wp[i]))) for i in range(5)]
        max_d = max(abs(wp[i] - prev[i]) for i in range(5))
        n_sub = max(1, int(math.ceil(max_d / float(max_step))))
        for s in range(1, n_sub + 1):
            dense.append([int(round(prev[i] + (wp[i] - prev[i]) * (s / n_sub))) for i in range(5)])
        prev = wp
    validate_arm_waypoints(dense, arm_side=arm_side, margin=8, max_step_ticks=max_step + 45, start_pos5=c)
    return dense


def solve_radial_cup_ik_a(j1_ticks, radius_m, z_rk=-0.060, pitch_deg=-10.6, j5_ticks=2090, seed_pos5=None):
    """Solve horizontal side-grasp IK along turret heading `j1_ticks` at radial reach `radius_m`."""
    ra = aik.get_arm_a()
    r_clamped = max(0.205, min(0.296, float(radius_m)))
    j1_clamped = max(1930, min(2175, int(round(j1_ticks))))
    yaw = -((float(j1_clamped) - ra.mid["1"]) * rkin.TICK + float(ra.delta[0]))
    xyz = [r_clamped * math.cos(yaw), r_clamped * math.sin(yaw), float(z_rk)]
    seed = seed_pos5 or [j1_clamped, 2450, 2500, 1280, int(j5_ticks)]
    pos5, err_mm, pitch_used = aik.solve_pose_ik(
        xyz,
        pitch_deg=float(pitch_deg),
        j5_ticks=int(j5_ticks),
        seed_pos5=seed,
        allow_pitch_relax=True,
    )
    if float(err_mm) > 8.0:
        raise ValueError(f"Radial cup IK residual {err_mm:.2f} mm > 8.0 mm at r={r_clamped:.3f}, j1={j1_clamped}")
    validate_arm_waypoints([pos5], arm_side="A", margin=8, max_step_ticks=9999)
    return [int(v) for v in pos5], float(err_mm), float(pitch_used)


def solve_head_overhead_cup_grasp_a(det_head, z_lift_m=TAUGHT_CUP_Z_LIFT_M, r_extra_m=0.0):
    """Map overhead Head-camera cup detection (`uv_waist`, `uv_bottom` at `gimbal=[2329,2321]`)
    to exact 5-DoF Right-Arm waist grasp pose lifted `+3.0 cm` above the cardboard box surface.
    """
    ra = aik.get_arm_a()
    u_waist = float(det_head["uv_waist"][0])
    v_bottom = float(det_head.get("uv_bottom", [u_waist, det_head["uv_waist"][1] + 31.6])[1])
    du = u_waist - TAUGHT_CUP_HEAD_UV_REF[0]
    dv = v_bottom - TAUGHT_CUP_HEAD_V_BOTTOM_REF

    j1_goal = max(1935, min(2160, int(round(2046 + 1.38 * du))))
    r_goal = max(0.218, min(0.295, 0.2860 - 0.00120 * dv + float(r_extra_m)))
    z_goal = -0.1023 + float(z_lift_m)

    # Rotate calibrated TCP anchor `(0.2664, +0.0005)` by `-(j1_goal - 2046) * TICK` to preserve exact TCP lateral offset
    dtheta = -float(j1_goal - 2046) * rkin.TICK
    scale = r_goal / 0.2664
    x0, y0 = 0.2664 * scale, 0.0005 * scale
    xyz = [
        x0 * math.cos(dtheta) - y0 * math.sin(dtheta),
        x0 * math.sin(dtheta) + y0 * math.cos(dtheta),
        z_goal,
    ]
    seed = [j1_goal, 2628, 2218, 1242, 2090]
    pos5, err_mm, pitch_used = aik.solve_pose_ik(
        xyz,
        pitch_deg=1.9,
        j5_ticks=2090,
        seed_pos5=seed,
        allow_pitch_relax=True,
    )
    pos5 = [int(v) for v in pos5]
    pos5[0] = j1_goal
    if float(err_mm) > 8.0:
        raise ValueError(f"Overhead cup grasp IK residual {err_mm:.2f} mm > 8.0 mm at xyz={xyz}")
    validate_arm_waypoints([pos5], arm_side="A", margin=8, max_step_ticks=9999)
    return pos5, {
        "j1_goal": j1_goal,
        "r_goal_m": round(r_goal, 4),
        "z_goal_m": round(z_goal, 4),
        "z_lift_cm": round(float(z_lift_m) * 100.0, 2),
        "du_px": round(du, 1),
        "dv_px": round(dv, 1),
        "ik_err_mm": round(float(err_mm), 2),
        "pitch_deg": round(float(pitch_used), 2),
    }


def stage_taught_pick_cup(
    sess,
    hub,
    out_dir,
    touch_arm_b=True,
    z_lift_m=TAUGHT_CUP_Z_LIFT_M,
    end_mode="fold_carry",
    snapshot_at_end=True,
):
    """Stage 1 (Overhead Head-Camera Positioning + Taught Trajectory + `+3.0 cm` Box Clearance):
    Unfold along taught joint trajectory -> stop 3.0 cm above cardboard box centered on paper cup waist ->
    grasp gently -> lift & fold into upright cup-carry standby (or transition directly into drawer placement).
    """
    hub.use_wrist("rwrist")
    st0 = sess.call({"op": "state", "with_lidar": False})
    if touch_arm_b:
        cur_b0 = st0["arm_b_pos6"][:5]
        move_arm_with_gaze(sess, "B", cur_b0, [TAUGHT_PARK_B], max_step=220, cruise_speed=140, tol=24, track_gaze=False)

    # Turn head toward Right Arm A & cardboard box (`TAUGHT_GIMBAL_REF`) for calibrated overhead cup detection
    sess.call({"op": "set_gimbal", "pan": TAUGHT_GIMBAL_REF[0], "tilt": TAUGHT_GIMBAL_REF[1], "speed": 360, "release": False})

    _, pre_raw = save_triplet_snapshots(hub, out_dir, "01-taught-locate", fresh=True)
    det_head = detect_cup_2d(pre_raw["head_rgb"], allow_hsv_fallback=False, roi_box=(210, 190, 585, 478))
    if det_head is None:
        raise RuntimeError("Paper cup not detected on right-front box in Head camera; aborting safely")

    q_grasp, plan_meta = solve_head_overhead_cup_grasp_a(det_head, z_lift_m=z_lift_m, r_extra_m=0.0)
    j1_goal = q_grasp[0]

    sess.call({"op": "grip_open", "arm": "A", "goal": GRIP_OPEN_A_TAUGHT})
    cur_a1 = sess.call({"op": "state", "with_lidar": False})["arm_a_pos6"][:5]

    # Align J1 to `j1_goal` early while shoulder is still high (`J2 <= 1800`) so jaws approach radially without lateral sweep
    unfold_kfs = [list(wp) for wp in RIGHT_UNFOLD_TO_CUP_KFS[:10]]
    unfold_kfs[4][0] = int(round(0.5 * (1997 + j1_goal)))
    for k_idx in range(5, 10):
        unfold_kfs[k_idx][0] = j1_goal
    unfold_kfs.append(q_grasp)

    mv_reach = move_arm_with_gaze(
        sess, "A", cur_a1, unfold_kfs, max_step=255, cruise_speed=165, tol=20, track_gaze=True
    )
    if not mv_reach.get("arrived"):
        raise RuntimeError(f"Arm A failed to reach +3cm lifted cup grasp pose: {mv_reach}")

    save_triplet_snapshots(hub, out_dir, "01b-taught-at-cup", fresh=True)
    grip_res = sess.call({
        "op": "grip_close",
        "arm": "A",
        "goal": 1100,
        "load_thresh": 34,
        "squeeze": 22,
        "torque_cap": 250,
        "step_sz": 22,
    })
    p6 = int(grip_res.get("grip", {}).get("pos", 0))
    stalled = bool(grip_res.get("grip", {}).get("stalled"))

    # One automatic +2.2 cm radial advance at the same +3.0 cm height if jaws closed in front of cup
    retried = False
    if p6 < 1125 and not stalled and plan_meta["r_goal_m"] < 0.288:
        retried = True
        sess.call({"op": "grip_open", "arm": "A", "goal": GRIP_OPEN_A_TAUGHT})
        q_retry, plan_meta = solve_head_overhead_cup_grasp_a(det_head, z_lift_m=z_lift_m, r_extra_m=0.022)
        cur_ar = sess.call({"op": "state", "with_lidar": False})["arm_a_pos6"][:5]
        move_arm_with_gaze(sess, "A", cur_ar, [q_retry], max_step=120, cruise_speed=100, tol=20, track_gaze=True)
        grip_res = sess.call({
            "op": "grip_close",
            "arm": "A",
            "goal": 1100,
            "load_thresh": 34,
            "squeeze": 22,
            "torque_cap": 250,
            "step_sz": 22,
        })
        p6 = int(grip_res.get("grip", {}).get("pos", 0))
        stalled = bool(grip_res.get("grip", {}).get("stalled"))
        q_grasp = q_retry

    if p6 < 1120 and not stalled:
        sess.call({"op": "grip_open", "arm": "A", "goal": GRIP_OPEN_A_TAUGHT})
        cur_fail = sess.call({"op": "state", "with_lidar": False})["arm_a_pos6"][:5]
        move_arm_with_gaze(sess, "A", cur_fail, RIGHT_FOLD_EMPTY_KFS[1:], max_step=255, cruise_speed=165, tol=24, track_gaze=True)
        raise RuntimeError(f"Paper cup grasp verification failed (J6={p6} closed empty < 1120)")

    if end_mode == "direct_to_drawer":
        lift_kfs = [list(wp) for wp in PLACE_LIFT_FROM_BOX_TO_HIGH_PAUSE_KFS]
        lift_kfs[0][0] = int(round(0.5 * (j1_goal + 2004)))
        tag_after_lift = None
    elif end_mode == "high_pause":
        lift_kfs = [list(wp) for wp in PLACE_LIFT_FROM_BOX_TO_HIGH_PAUSE_KFS]
        lift_kfs[0][0] = int(round(0.5 * (j1_goal + 2004)))
        tag_after_lift = "01c-taught-cup-high-pause"
    else:
        lift_kfs = [list(wp) for wp in RIGHT_LIFT_AND_FOLD_CUP_KFS[2:]]
        lift_kfs[0][0] = j1_goal
        tag_after_lift = "01c-taught-cup-folded-carry"

    if end_mode == "direct_to_drawer":
        mv_lift = {"pos": sess.call({"op": "state", "with_lidar": False})["arm_a_pos6"], "deferred_lift_kfs": lift_kfs}
    else:
        cur_a2 = sess.call({"op": "state", "with_lidar": False})["arm_a_pos6"][:5]
        mv_lift = move_arm_with_gaze(
            sess, "A", cur_a2, lift_kfs, max_step=240, cruise_speed=155, tol=22, grip_cap=265, track_gaze=True
        )
        if snapshot_at_end and tag_after_lift:
            save_triplet_snapshots(hub, out_dir, tag_after_lift, fresh=True)
    return {
        "stage": "taught_pick_cup",
        "end_mode": end_mode,
        "head_det": det_head,
        "overhead_plan": plan_meta,
        "grasp_q5": q_grasp,
        "retried": retried,
        "grip_pos": p6,
        "grip": grip_res.get("grip"),
        "carry_pos6": mv_lift.get("pos"),
        "deferred_lift_kfs": mv_lift.get("deferred_lift_kfs"),
    }


def stage_taught_put_cup_on_box_and_fold(sess, hub, out_dir, tag_prefix="putbox", put_q5=None):
    """Lower held paper cup gently back onto the cardboard box (stopping jaws `+3.0 cm` above box surface
    so cup base touches down softly without pressing into box!), release gripper (`2090`), and fold empty.
    """
    target_q5 = list(put_q5) if put_q5 is not None else [2046, 2635, 2210, 1245, 2090]
    j1_put = target_q5[0]
    lower_kfs = [list(wp) for wp in RIGHT_LOWER_CUP_TO_BOX_KFS[:10]]
    lower_kfs[-1][0] = j1_put
    lower_kfs.append(target_q5)

    cur_a0 = sess.call({"op": "state", "with_lidar": False})["arm_a_pos6"][:5]
    focus_head_on_arm_pose(sess, cur_a0, arm_side="A", speed=370)
    mv_down = move_arm_with_gaze(
        sess, "A", cur_a0, lower_kfs, max_step=255, cruise_speed=150, tol=22, grip_cap=265, track_gaze=True
    )
    time.sleep(0.20)
    rel = sess.call({"op": "grip_open", "arm": "A", "goal": GRIP_OPEN_A_TAUGHT})
    time.sleep(0.25)

    fold_kfs = [list(wp) for wp in RIGHT_FOLD_EMPTY_KFS[2:]]
    fold_kfs[0][0] = j1_put
    fold_kfs[1][0] = j1_put
    cur_a1 = sess.call({"op": "state", "with_lidar": False})["arm_a_pos6"][:5]
    mv_fold = move_arm_with_gaze(
        sess, "A", cur_a1, fold_kfs, max_step=255, cruise_speed=170, tol=24, track_gaze=True
    )
    save_triplet_snapshots(hub, out_dir, f"{tag_prefix}-folded-empty", fresh=True)
    return {
        "down_pos6": mv_down.get("pos"),
        "released": bool(rel.get("grip", {}).get("opened")),
        "folded_pos6": mv_fold.get("pos"),
    }


def stage_test_right_taught(sess, hub, out_dir):
    """Standalone Right-Arm full cycle verification (`头部俯视定位 + 抬高3cm展开夹取杯腰 -> 抬起收臂 -> 放下水杯 -> 空爪收臂`)."""
    hub.use_wrist("rwrist")
    st0 = sess.call({"op": "state", "with_lidar": False})
    a0 = st0["arm_a_pos6"]
    result = {"initial_arm_a_pos6": a0}

    if a0[1] < 1250 and 1120 <= a0[5] <= 1500:
        sess.call({
            "op": "grip_close",
            "arm": "A",
            "goal": max(1140, a0[5] - 18),
            "load_thresh": 35,
            "squeeze": 10,
            "torque_cap": 255,
            "step_sz": 20,
        })
        result["pre_reset_to_box"] = stage_taught_put_cup_on_box_and_fold(sess, hub, out_dir, tag_prefix="00-pre-reset")
        time.sleep(0.35)

    pick_info = stage_taught_pick_cup(sess, hub, out_dir, touch_arm_b=False, z_lift_m=TAUGHT_CUP_Z_LIFT_M)
    result["pick_and_fold_carry"] = pick_info
    time.sleep(0.40)
    result["place_back_and_fold_empty"] = stage_taught_put_cup_on_box_and_fold(
        sess, hub, out_dir, tag_prefix="02-final-reset", put_q5=pick_info.get("grasp_q5")
    )
    return result


def stage_taught_open_drawer(sess, hub, out_dir):
    """Stage 2 (Exact Taught Left-Arm Drawer Open & Fold `left-20261217-193748` Segment 1 + Continuous Left-Arm Gaze):
    Head turns left to watch Left Arm B -> unfold halfway -> open `J6_B = 3205` wide ->
    hook behind brown U-handle -> pull drawer wide open -> unhook & fold cleanly back to standby & close `J6_B`.
    """
    cur_b0 = sess.call({"op": "state", "with_lidar": False})["arm_b_pos6"][:5]
    focus_head_on_arm_pose(sess, LEFT_OPEN_PRE_JAWS_KFS[2], arm_side="B", speed=370)
    mv_pre = move_arm_with_gaze(
        sess, "B", cur_b0, LEFT_OPEN_PRE_JAWS_KFS, max_step=240, cruise_speed=155, tol=24, track_gaze=True
    )
    if not mv_pre.get("arrived"):
        raise RuntimeError(f"Arm B failed to reach pre-open-jaw pose: {mv_pre}")

    op_b = sess.call({"op": "grip_open", "arm": "B", "goal": 3205})

    cur_b1 = sess.call({"op": "state", "with_lidar": False})["arm_b_pos6"][:5]
    mv_hook = move_arm_with_gaze(
        sess, "B", cur_b1, LEFT_OPEN_HOOK_DOWN_KFS, max_step=220, cruise_speed=140, tol=22, track_gaze=True
    )
    if not mv_hook.get("arrived"):
        raise RuntimeError(f"Arm B failed to seat hook behind drawer handle: {mv_hook}")

    cur_b2 = sess.call({"op": "state", "with_lidar": False})["arm_b_pos6"][:5]
    mv_pull = move_arm_with_gaze(
        sess, "B", cur_b2, LEFT_OPEN_PULL_AND_FOLD_KFS, max_step=240, cruise_speed=145, tol=26, track_gaze=True
    )
    cl_b = sess.call({"op": "grip_close", "arm": "B", "goal": 2085, "load_thresh": 55, "squeeze": 6, "torque_cap": 270})
    save_triplet_snapshots(hub, out_dir, "02-taught-drawer-opened", fresh=True, include_both_wrists=True)
    return {
        "stage": "taught_open_drawer",
        "open_grip": op_b.get("grip"),
        "hook_pos6": mv_hook.get("pos"),
        "folded_after_open_pos6": mv_pull.get("pos"),
        "close_grip": cl_b.get("grip"),
    }


def stage_taught_place_cup(sess, hub, out_dir, pause_s=0.0, prefix_lift_kfs=None):
    """Stage 3 (Continuous Right-Arm Gaze Tracking: Unfold -> Swing Left Across into Drawer -> Release -> Lift -> Turn -> Fold):
    1. Head turns right to watch Right Arm A holding the cup, then tracks the cup continuously across to the left drawer!
    2. Lower to `+3.6 cm` safer height (`[1436, 2455, 1625, 2145, 2094]`, `Z=+0.189m`) and release cup (`J6 -> 1850`).
    3. Lift arm straight up clear above drawer (`[1455, 2052, 1951, 2175, 2093]`), capture drawer-placement snapshot
       while head is naturally looking at the drawer, close empty jaws, rotate `J1` horizontally back to `1991`, and fold back
       with the head continuously watching Right Arm A all the way home.
    """
    cur_a0 = sess.call({"op": "state", "with_lidar": False})["arm_a_pos6"][:5]
    if not prefix_lift_kfs:
        focus_head_on_arm_pose(sess, cur_a0, arm_side="A", speed=380)
    if float(pause_s) <= 0.0:
        # Single continuous curve through PLACE_HIGH_PAUSE_A with zero stop at the high transition pose!
        if prefix_lift_kfs:
            full_place_kfs = list(prefix_lift_kfs) + list(PLACE_SWING_AND_DESCEND_IN_DRAWER_KFS)
        elif max(abs(cur_a0[i] - PLACE_HIGH_PAUSE_A[i]) for i in range(5)) > 35:
            full_place_kfs = list(PLACE_UNFOLD_CARRY_TO_HIGH_PAUSE_KFS) + list(PLACE_SWING_AND_DESCEND_IN_DRAWER_KFS)
        else:
            full_place_kfs = list(PLACE_SWING_AND_DESCEND_IN_DRAWER_KFS)
        mv_desc = move_arm_with_gaze(
            sess, "A", cur_a0, full_place_kfs, max_step=215, cruise_speed=145, tol=22, grip_cap=265, track_gaze=True
        )
    else:
        pre_kfs = list(prefix_lift_kfs) if prefix_lift_kfs else list(PLACE_UNFOLD_CARRY_TO_HIGH_PAUSE_KFS)
        if prefix_lift_kfs or max(abs(cur_a0[i] - PLACE_HIGH_PAUSE_A[i]) for i in range(5)) > 35:
            mv_to_pause = move_arm_with_gaze(
                sess, "A", cur_a0, pre_kfs, max_step=235, cruise_speed=155, tol=24, grip_cap=265, track_gaze=True
            )
            if not mv_to_pause.get("arrived"):
                raise RuntimeError(f"Arm A failed to reach high transition pose: {mv_to_pause}")
        time.sleep(float(pause_s))
        cur_a1 = sess.call({"op": "state", "with_lidar": False})["arm_a_pos6"][:5]
        mv_desc = move_arm_with_gaze(
            sess, "A", cur_a1, PLACE_SWING_AND_DESCEND_IN_DRAWER_KFS, max_step=210, cruise_speed=135, tol=22, grip_cap=265, track_gaze=True
        )

    rel_a = sess.call({"op": "grip_open", "arm": "A", "goal": 1850})
    time.sleep(0.35)

    # 1) Lift straight up above drawer first while keeping jaws open (`1850`) — head tilts up watching hand clear drawer
    cur_a2 = sess.call({"op": "state", "with_lidar": False})["arm_a_pos6"][:5]
    move_arm_with_gaze(
        sess, "A", cur_a2, PLACE_LIFT_UP_OPEN_JAWS_KFS, max_step=200, cruise_speed=135, tol=24, track_gaze=True
    )
    # Capture drawer placement snapshot right here while head is naturally looking directly at the left drawer (~0.14s)!
    save_triplet_snapshots(hub, out_dir, "03-taught-cup-placed", fresh=True)
    sess.call({"op": "grip_close", "arm": "A", "goal": 985, "load_thresh": 55, "squeeze": 6, "torque_cap": 250})

    # 2) Rotate horizontally back to initial forward direction (`J1=1991`) and 3) Fold arm straight back in (head follows right!)
    cur_a3 = sess.call({"op": "state", "with_lidar": False})["arm_a_pos6"][:5]
    mv_home = move_arm_with_gaze(
        sess, "A", cur_a3, PLACE_TURN_TO_INIT_AND_FOLD_KFS, max_step=235, cruise_speed=160, tol=24, track_gaze=True
    )
    return {
        "stage": "taught_place_cup",
        "high_pause_pose": PLACE_HIGH_PAUSE_A,
        "high_pause_seconds": float(pause_s),
        "place_pos6": mv_desc.get("pos"),
        "cup_released": bool(rel_a.get("grip", {}).get("opened")),
        "home_pos6": mv_home.get("pos"),
    }


def stage_test_pick_and_place_drawer(sess, hub, out_dir):
    """Standalone Right-Arm Pick-from-Box -> Continuous High Transition (zero pause) -> Higher Safe Place into Drawer -> Lift-Turn-Fold."""
    pick_res = stage_taught_pick_cup(
        sess,
        hub,
        out_dir,
        touch_arm_b=False,
        z_lift_m=TAUGHT_CUP_Z_LIFT_M,
        end_mode="direct_to_drawer",
        snapshot_at_end=False,
    )
    place_res = stage_taught_place_cup(
        sess, hub, out_dir, pause_s=0.0, prefix_lift_kfs=pick_res.get("deferred_lift_kfs")
    )
    return {"pick": pick_res, "place": place_res}


def stage_taught_close_drawer(sess, hub, out_dir):
    """Stage 4 (Exact Taught Left-Arm Blunt Push-Close & Fold `left-20261217-193748` Segment 2 + Continuous Left-Arm Gaze):
    Head turns left to watch Left Arm B -> keep `J6_B = 2085` closed as smooth blunt bumper ->
    unfold & push drawer flush closed -> fold cleanly to standby -> return head calmly to forward neutral view.
    """
    cur_b0 = sess.call({"op": "state", "with_lidar": False})["arm_b_pos6"][:5]
    focus_head_on_arm_pose(sess, LEFT_CLOSE_PUSH_KFS[2], arm_side="B", speed=380)
    sess.call({"op": "grip_close", "arm": "B", "goal": 2085, "load_thresh": 55, "squeeze": 6, "torque_cap": 280})
    mv_push = move_arm_with_gaze(
        sess, "B", cur_b0, LEFT_CLOSE_PUSH_KFS, max_step=240, cruise_speed=150, tol=28, track_gaze=True
    )

    cur_b1 = sess.call({"op": "state", "with_lidar": False})["arm_b_pos6"][:5]
    mv_fold = move_arm_with_gaze(
        sess, "B", cur_b1, LEFT_CLOSE_FOLD_KFS, max_step=240, cruise_speed=160, tol=24, track_gaze=True
    )
    # Task complete: turn head smoothly back to forward neutral overview `(2120, 2320)` seeing both cabinet & box
    sess.call({"op": "set_gimbal", "pan": 2120, "tilt": 2320, "speed": 320, "release": True})
    save_triplet_snapshots(hub, out_dir, "04-taught-drawer-closed-final", fresh=True, include_both_wrists=True)
    return {
        "stage": "taught_close_drawer",
        "push_pos6": mv_push.get("pos"),
        "final_b_pos6": mv_fold.get("pos"),
    }


def stage_test_left_taught(sess, hub, out_dir):
    """Standalone Left-Arm full cycle verification (`拉开抽屉并收臂 -> 停顿拍照 -> 出臂推合抽屉并收臂`).
    Never energizes or moves Right Arm A.
    """
    open_res = stage_taught_open_drawer(sess, hub, out_dir)
    time.sleep(0.65)
    close_res = stage_taught_close_drawer(sess, hub, out_dir)
    return {"open": open_res, "close": close_res}


# ---------------------------------------------------------------------------
# 6. Read-Only Preflight & CLI Entrypoint
# ---------------------------------------------------------------------------
def check_robot_idle(cl):
    status = json.loads(ssh_read(cl, probe.COMMAND, timeout=10).decode("utf-8"))
    if status.get("stop_file"):
        raise RuntimeError("Emergency stop /tmp/dora_stop is active on robot")
    if status.get("controllers"):
        raise RuntimeError(f"Another robot controller is active: {status['controllers']}")
    busy_ports = {k: v for k, v in (status.get("serial_owners") or {}).items() if v}
    if busy_ports:
        raise RuntimeError(f"Serial ports occupied: {busy_ports}")
    return status


def cmd_status():
    """100% read-only status + 3-camera + LiDAR scene perception check (zero motor register writes)."""
    SESSION_ROOT.mkdir(parents=True, exist_ok=True)
    out_dir = SESSION_ROOT / time.strftime("drawer-status-%Y%m%d-%H%M%S")
    out_dir.mkdir(parents=True, exist_ok=True)
    sts_b64 = base64.b64encode(_locate_sts_py().read_bytes()).decode("ascii")
    ro_code = f"""
import base64, glob, json, os, serial, time, types
sts = types.ModuleType("sts")
exec(compile(base64.b64decode("{sts_b64}").decode("utf-8"), "sts.py", "exec"), sts.__dict__)
base_dev = {PORT_BASE!r}
for _cand in ("/dev/serial/by-id/usb-1a86_USB_Single_Serial_5B79015686-if00", "/dev/serial/by-id/usb-1a86_USB_Single_Serial_5B79016073-if00") + tuple(sorted(glob.glob("/dev/serial/by-id/usb-1a86*"))):
    if os.path.exists(_cand) and _cand not in ({PORT_A!r}, {PORT_B!r}):
        base_dev = _cand
        break
res = {{}}
for name, dev, ids in (
    ("base", base_dev, [7, 8, 9, 10, 11]),
    ("arm_a", {PORT_A!r}, [1, 2, 3, 4, 5, 6]),
    ("arm_b", {PORT_B!r}, [1, 2, 3, 4, 5, 6]),
):
    res[name] = {{}}
    with sts.Bus(dev) as b:
        for sid in ids:
            res[name][str(sid)] = {{
                "pos": b.r2(sid, 56),
                "torque": b.r1(sid, 40),
                "volt": round(b.r1(sid, 62) / 10.0, 1),
                "temp": b.r1(sid, 63),
            }}
with serial.Serial({PORT_LIDAR!r}, 230400, timeout=0.05) as ser:
    ser.write(b"\\xA5\\x60")
    time.sleep(0.62)
    ser.reset_input_buffer()
    buf = bytearray()
    t0 = time.monotonic()
    while time.monotonic() - t0 < 0.35:
        buf.extend(ser.read(max(256, ser.in_waiting)))
        time.sleep(0.02)
    ser.write(b"\\xA5\\x65")
res["lidar_hex"] = bytes(buf).hex()
print(json.dumps(res))
"""
    b64 = base64.b64encode(ro_code.encode("utf-8")).decode("ascii")
    with probe.pinned_connection() as cl:
        host_status = check_robot_idle(cl)
        ro = json.loads(
            ssh_read(cl, f'~/.conda/envs/gosim/bin/python -I -B -u -c "import base64; exec(base64.b64decode(\'{b64}\').decode())"', timeout=18).decode("utf-8")
        )
        with TriCameraHub(cl, seconds=45) as hub:
            snaps, raw = save_triplet_snapshots(hub, out_dir, "readonly", fresh=True, include_both_wrists=True)

    gimbal = [ro["base"]["10"]["pos"], ro["base"]["11"]["pos"]]
    arm_a5 = [ro["arm_a"][str(i)]["pos"] for i in range(1, 6)]
    arm_b5 = [ro["arm_b"][str(i)]["pos"] for i in range(1, 6)]
    surf = measure_lidar_front_surfaces(parse_lidar_chassis_points(ro.get("lidar_hex", "")))
    cup = localize_cup_3d(raw["head_rgb"], raw["rwrist_rgb"], gimbal[0], gimbal[1], arm_a5, lidar_info=surf)
    handle = localize_drawer_handle_3d(raw["head_rgb"], raw["lwrist_rgb"], gimbal[0], gimbal[1], arm_b5, lidar_info=surf)
    summary = {
        "ok": True,
        "hostname": host_status["hostname"],
        "battery_v": min(ro["base"][str(s)]["volt"] for s in (7, 8, 9)),
        "max_temp_c": max(
            max(v["temp"] for v in ro["base"].values()),
            max(v["temp"] for v in ro["arm_a"].values()),
            max(v["temp"] for v in ro["arm_b"].values()),
        ),
        "gimbal": gimbal,
        "arm_a_pos6": [ro["arm_a"][str(i)]["pos"] for i in range(1, 7)],
        "arm_b_pos6": [ro["arm_b"][str(i)]["pos"] for i in range(1, 7)],
        "lidar": surf,
        "paper_cup": cup,
        "drawer_handle": handle,
        "snapshots": snaps,
    }
    (out_dir / "status_report.json").write_text(json.dumps(summary, ensure_ascii=False, indent=2), encoding="utf-8")
    print(json.dumps(summary, ensure_ascii=False, indent=2))
    return summary


def run_live_mode(mode, close_arm="A", pull_stroke_m=0.140, handle_z_m=0.145, legacy_mobile=False):
    SESSION_ROOT.mkdir(parents=True, exist_ok=True)
    out_dir = SESSION_ROOT / time.strftime(f"drawer-{mode}-%Y%m%d-%H%M%S")
    out_dir.mkdir(parents=True, exist_ok=True)
    log_path = out_dir / "rpc_trace.jsonl"

    with probe.pinned_connection() as cl:
        check_robot_idle(cl)
        with TriCameraHub(cl, seconds=480) as hub:
            sess = BimanualDrawerSession(cl, log_path=log_path)
            report = {"mode": mode, "out_dir": str(out_dir), "init": sess.init_info}
            try:
                if mode == "locate":
                    hub.use_wrist("rwrist")
                    sess.call({"op": "set_gimbal", "pan": 2295, "tilt": 2290})
                    _, s_cup = save_triplet_snapshots(hub, out_dir, "locate-cup", fresh=True)
                    st_c = sess.call({"op": "state", "with_lidar": True, "lidar_dur": 0.28})
                    surf = measure_lidar_front_surfaces(parse_lidar_chassis_points(st_c.get("lidar_hex", "")))
                    report["paper_cup"] = localize_cup_3d(
                        s_cup["head_rgb"], s_cup["rwrist_rgb"], 2295, 2290, st_c["arm_a_pos6"][:5], lidar_info=surf
                    )
                    sess.call({"op": "set_gimbal", "pan": 1890, "tilt": 2250})
                    _, s_cab = save_triplet_snapshots(hub, out_dir, "locate-cabinet", fresh=True, include_both_wrists=True)
                    st_d = sess.call({"op": "state", "with_lidar": False})
                    report["drawer_handle"] = localize_drawer_handle_3d(
                        s_cab["head_rgb"], s_cab["lwrist_rgb"], 1890, 2250, st_d["arm_b_pos6"][:5], lidar_info=surf
                    )
                    report["lidar"] = surf
                elif mode == "test-right-taught":
                    report["right_test"] = stage_test_right_taught(sess, hub, out_dir)
                elif mode == "test-left-taught":
                    report["left_test"] = stage_test_left_taught(sess, hub, out_dir)
                elif mode == "test-pick-and-place-drawer":
                    report["pick_place_test"] = stage_test_pick_and_place_drawer(sess, hub, out_dir)
                elif mode == "step-pick-cup":
                    report["pick"] = stage_pick_paper_cup(sess, hub, out_dir) if legacy_mobile else stage_taught_pick_cup(sess, hub, out_dir)
                elif mode == "step-open-drawer":
                    report["open"] = stage_open_drawer_left_arm(sess, hub, out_dir, pull_stroke_m=pull_stroke_m) if legacy_mobile else stage_taught_open_drawer(sess, hub, out_dir)
                elif mode == "step-close-drawer":
                    report["close"] = stage_taught_close_drawer(sess, hub, out_dir)
                elif mode == "step-place-and-close":
                    if legacy_mobile:
                        drawer_info = {"pulled_odom_m": pull_stroke_m, "z_handle_chassis_m": handle_z_m}
                        report["place_close"] = stage_place_cup_and_close_drawer(
                            sess, hub, out_dir, drawer_info, close_arm=close_arm
                        )
                    else:
                        report["place"] = stage_taught_place_cup(sess, hub, out_dir)
                        report["close"] = stage_taught_close_drawer(sess, hub, out_dir)
                elif mode in ("run", "run-taught"):
                    if legacy_mobile and mode == "run":
                        report["pick"] = stage_pick_paper_cup(sess, hub, out_dir)
                        report["open"] = stage_open_drawer_left_arm(sess, hub, out_dir, pull_stroke_m=pull_stroke_m)
                        report["place_close"] = stage_place_cup_and_close_drawer(
                            sess, hub, out_dir, report["open"], close_arm=close_arm
                        )
                    else:
                        report["pick"] = stage_taught_pick_cup(sess, hub, out_dir)
                        report["open"] = stage_taught_open_drawer(sess, hub, out_dir)
                        report["place"] = stage_taught_place_cup(sess, hub, out_dir)
                        report["close"] = stage_taught_close_drawer(sess, hub, out_dir)
                else:
                    raise ValueError(f"Unsupported mode: {mode}")
                report["success"] = True
            finally:
                try:
                    keep_cup_held = (mode == "step-pick-cup" and bool(report.get("success"))) or (mode == "step-open-drawer" and bool(report.get("success")))
                    if keep_cup_held:
                        if mode == "step-pick-cup":
                            sess.call({"op": "release_arm", "arm": "B", "ids": [1, 2, 3, 4, 5, 6]})
                        shut = sess.call({"op": "shutdown", "release_arms": False})
                    else:
                        shut = sess.call({"op": "shutdown", "release_arms": True})
                    report["shutdown"] = shut
                finally:
                    sess.close()
                (out_dir / "report.json").write_text(json.dumps(report, ensure_ascii=False, indent=2), encoding="utf-8")
    print(json.dumps(report, ensure_ascii=False, indent=2))
    return report


def main():
    parser = argparse.ArgumentParser(description="Adora Nano Bimanual Drawer-Opening & Paper-Cup Placement Controller")
    parser.add_argument(
        "mode",
        choices=[
            "status",
            "locate",
            "test-right-taught",
            "test-left-taught",
            "test-pick-and-place-drawer",
            "step-pick-cup",
            "step-open-drawer",
            "step-close-drawer",
            "step-place-and-close",
            "run",
            "run-taught",
        ],
        help="status = strictly read-only; other modes require --area-clear-confirmed",
    )
    parser.add_argument("--area-clear-confirmed", action="store_true", help="Confirm physical workspace around robot is clear")
    parser.add_argument("--legacy-mobile", action="store_true", help="Use omni-base lateral shifting pipeline instead of taught stationary dual-arm pipeline")
    parser.add_argument("--close-arm", choices=["A", "B"], default="A", help="Arm used to push drawer closed in legacy mobile Stage 4")
    parser.add_argument("--pull-stroke-m", type=float, default=0.140, help="Drawer pull distance in meters (default 0.14m)")
    parser.add_argument("--handle-z-m", type=float, default=0.145, help="Handle Z height in chassis meters for standalone place-and-close")
    args = parser.parse_args()

    if args.mode == "status":
        cmd_status()
        return

    if not args.area_clear_confirmed:
        raise SystemExit("Refusing physical motion without --area-clear-confirmed")

    run_live_mode(
        args.mode,
        close_arm=args.close_arm,
        pull_stroke_m=args.pull_stroke_m,
        handle_z_m=args.handle_z_m,
        legacy_mobile=args.legacy_mobile,
    )


if __name__ == "__main__":
    main()
