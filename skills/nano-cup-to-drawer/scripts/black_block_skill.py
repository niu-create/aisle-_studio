#!/usr/bin/env python3
"""black_block_skill.py: Unified, Scene-Invariant Black-Block Grasping Module for Adora Nano.

Why previous scene changes required re-tuning (Root Causes Solved Once and For All):
  1. Backward-Looking Wrist Camera Parallax (`lwrist` / `rwrist`):
     Both wrist cameras sit ~6-7 cm AHEAD (+X) of the gripper jaws and look slightly backward (-X).
     Aligning the block near the jaw tips (`v ~ 280..330`) at hover pushes the jaws +2.8 cm PAST (+X)
     the block. True jaw-pocket alignment at hover is purely a function of `(arm, pitch_deg, dh_above_grasp_m)`
     and is 100% INVARIANT to table/floor height `surface_z_m`:
       - Left Arm B (`lwrist`, `pitch = -64 deg`, `J5_B = 2056`):
           `dh = +0.084 m` -> `(u_des, v_des) = (382.0, 114.0)` (`z_cam = 0.195 m`)
           `dh = +0.044 m` -> `(u_des, v_des) = (384.0, 164.0)` (`z_cam = 0.135 m`)
       - Right Arm A (`rwrist`, `pitch = -85 deg`, `J5_A = 2092`):
           `dh = +0.075 m` -> `(u_des, v_des) = (434.0,  96.0)` (`z_cam = 0.165 m`)
           `dh = +0.039 m` -> `(u_des, v_des) = (438.0, 125.0)` (`z_cam = 0.125 m`)

  2. Left Arm B Radial Support-Plane Tilt (`OFFSET_B_MINUS_A[1] = +186` ticks on `J2_B`):
     Because Left Arm B's shoulder zero-offset tilts `fk_tcp_b`'s horizontal plane by `-0.43 m/m` radially,
     a constant `Z_fk` either hits the table close-in (`r ~ 0.28 m`) or misses high far-out (`r ~ 0.37 m`).
     `surface_z_fk_b(r_fk_m, surface_z_m)` shifts linearly with ANY scene height `surface_z_m` (`0.000 m` floor,
     `0.142 m` wooden table, or arbitrary shelf/box height `H`) while keeping the jaws strictly parallel to
     and `clearance_m` (~1.0-1.4 cm physical air gap) above the surface everywhere!

  3. Shadow-Proof Convex-Hull Support-Surface Masking (`detect_black_block_2d`):
     Supports `"auto"`, `"wood_table"`, and `"light_surface"` (gray floor / white desk / cream cabinet top).
     Builds the convex hull of the support surface (explicitly excluding the white gripper jaws at the bottom
     of the wrist image) and requires dark matte block pixels (`V <= 56`) to sit inside the surface hull with
     multi-side surface neighborhood — eliminating false matches on under-table floor shadows or floor seams.

  4. Zero Wrist Twist & Shoulder-Up-First Safe Trajectories:
     Locks natural upright wrist roll (`J5_B = 2056` for Left Arm B, `J5_A = 2092` for Right Arm A) from folded
     rest -> unfold -> hover -> grasp -> lift -> retract, and always raises shoulder `J2` / tucks elbow `J3`
     FIRST before rotating `J1`.

Quick Usage in Any Task Script:
    import black_block_skill as bbs

    # Grasp & lift black block (works on 0.142m wooden table, 0.0m floor, or any `surface_z_m`):
    res = bbs.grasp_black_block(
        sess, hub, nav, out_dir,
        arm="B",                  # "B" (Left white pinch gripper) or "A" (Right standard gripper)
        surface_z_m=0.142,        # 0.142 = wooden mini-table, 0.000 = floor, or any height in meters
        surface_type="auto",      # "auto" | "wood_table" | "light_surface"
        hold_other_arm_grip=False,
    )
"""
import argparse
import json
import math
import sys
import time
from pathlib import Path

import cv2
import numpy as np

HERE = Path(__file__).resolve().parent
ROBOT_DIR = HERE.parent / "robot"
if ROBOT_DIR.is_dir() and str(ROBOT_DIR) not in sys.path:
    sys.path.insert(0, str(ROBOT_DIR))
if str(HERE) not in sys.path:
    sys.path.insert(0, str(HERE))

import analytical_ik as aik  # noqa: E402
import drawer_cup_task as dct  # noqa: E402
import multi_cam_locator as mcl  # noqa: E402
import rkin  # noqa: E402
import robot_auth as ra  # noqa: E402

# ---------------------------------------------------------------------------
# 1. Hardware-Verified Constants (Left Arm B & Right Arm A)
# ---------------------------------------------------------------------------
DEFAULT_WOOD_TABLE_Z_M = 0.142
HEAD_TILT_CALIB_TICKS = 28
DEFAULT_SCAN_GIMBAL = (1955, 2203)

# --- Left Arm B (Longer White Ribbed Pinch Gripper + `lwrist`) ---
L_TCP_BLOCK_B_M = 0.098
J5_B_UPRIGHT_NEUTRAL = 2056          # Zero wrist twist from natural rest `[2040, 1073, 3120, 2571, 2056, 2096]`
PITCH_BLOCK_B_DEG = -64.0
BLOCK_CORRIDOR_XY_B = (0.350, 0.150) # Straight-ahead Left Arm B corridor (~5.2 cm bumper buffer)
MIN_BUMPER_SURFACE_X_B_M = 0.242

GRIP_OPEN_BLOCK_B = 3150             # Wide ~7.5 cm opening (EEPROM max 3214)
GRIP_CLOSE_BLOCK_B = 2060            # Empty touch ~2075..2082; 1.3 cm thin edge stalls ~2102, 1.8 cm side ~2117..2134, 3.0 cm side ~2214
GRIP_MIN_HOLD_BLOCK_B = 2095
GRIP_MIN_HOLD_LOAD_B = 165           # Empty air at pos>=2095 has load ~28; held thin-edge block exerts load ~300..355!
GRIP_TUCK_CLOSED_B = 2094
GRIP_RELEASE_PLACE_B = 2650
GRIP_DROP_INTO_CUP_B = 2520

BLOCK_CLEARANCE_ABOVE_SURFACE_B_M = 0.016  # ~1.0-1.4 cm true physical jaw-tip air gap above support plane
BLOCK_HIGH_HOVER_DZ_B_M = 0.084            # High hover above grasp (`v ~ 95..120`, never clipped above v=0)
BLOCK_MID_HOVER_DZ_B_M = 0.044             # Close-up mid hover above grasp
LWRIST_HIGH_HOVER_UVZ = (382.0, 114.0, 0.195)
LWRIST_MID_HOVER_UVZ = (384.0, 164.0, 0.135)

# Reference anchor from live-verified `teach-bimanual-table-20261224-172740` (`t=76.55s` right before grasp):
TAUGHT_BLK_GIMBAL_B = (1955, 2201)
TAUGHT_BLK_REF_UV_B = (341.2, 340.1)
TAUGHT_BLK_REF_UV_BOTTOM_B = (341.2, 364.0)
TAUGHT_BLK_GRASP_Q5_B = [2334, 2601, 1875, 2526, 2420]

# --- Right Arm A (Standard Parallel Gripper + `rwrist`) ---
LOCAL_BLOCK_TCP_A = np.array([-0.0857, -0.0238, -0.0955], dtype=float)  # True pinch center in Arm A Link-5 frame
J5_A_UPRIGHT_NEUTRAL = 2092          # Zero wrist twist from natural rest `OBS_A = [2038, 965, 3118, 2644, 2093]`
PITCH_BLOCK_A_DEG = -85.0
BLOCK_CORRIDOR_XY_A = (0.375, -0.230)
MIN_BUMPER_SURFACE_X_A_M = 0.245

GRIP_OPEN_BLOCK_A = 1900             # Wide safe opening (EEPROM max 2164)
GRIP_CLOSE_BLOCK_A = 990             # Empty touch < 996; holding 1.8-3.0 cm block stalls at 1015..1180
GRIP_MIN_HOLD_BLOCK_A = 1008
GRIP_TUCK_CLOSED_A = 1015
GRIP_RELEASE_PLACE_A = 1650

BLOCK_CLEARANCE_ABOVE_SURFACE_A_M = 0.012
BLOCK_HIGH_HOVER_DZ_A_M = 0.075
BLOCK_MID_HOVER_DZ_A_M = 0.039
RWRIST_HIGH_HOVER_UVZ = (434.0, 96.0, 0.165)
RWRIST_MID_HOVER_UVZ = (438.0, 125.0, 0.125)


# ---------------------------------------------------------------------------
# 2. Support-Plane Kinematics & Safe Shoulder-Up-First Folding
# ---------------------------------------------------------------------------
def corridor_xy_for_surface(arm_side="B", surface_z_m=DEFAULT_WOOD_TABLE_Z_M):
    """Height-adaptive omni-base docking sweet spot `(X, Y)` in chassis frame:
    docks closer on the floor (`Z=0`) than on an elevated `0.142 m` table so IK always has >200 ticks margin!
    """
    alpha = max(0.0, min(1.0, float(surface_z_m) / DEFAULT_WOOD_TABLE_Z_M))
    if str(arm_side).upper() == "B":
        x_goal = 0.322 + alpha * (BLOCK_CORRIDOR_XY_B[0] - 0.322)
        return (round(x_goal, 4), BLOCK_CORRIDOR_XY_B[1])
    x_goal = 0.290 + alpha * (BLOCK_CORRIDOR_XY_A[0] - 0.290)
    y_goal = -0.245 + alpha * (BLOCK_CORRIDOR_XY_A[1] - (-0.245))
    return (round(x_goal, 4), round(y_goal, 4))


def block_safe_grasp_z_fk_a(surface_z_m=DEFAULT_WOOD_TABLE_Z_M, clearance_m=BLOCK_CLEARANCE_ABOVE_SURFACE_A_M):
    """Safe grasp `Z` in `block_tcp_fk_a` frame (`0.154 m` on `0.142 m` table; `0.038 m` on `0.000 m` floor)."""
    alpha = max(0.0, min(1.0, float(surface_z_m) / DEFAULT_WOOD_TABLE_Z_M))
    z_surf_fk_a = 0.026 * (1.0 - alpha) + float(surface_z_m)
    return z_surf_fk_a + float(clearance_m)


def pitch_for_surface(arm_side="B", surface_z_m=DEFAULT_WOOD_TABLE_Z_M):
    """Height-adaptive approach pitch: `-64 deg` for Left Arm B; `-85 deg` on table / `-75 deg` on floor for Right Arm A."""
    if str(arm_side).upper() == "B":
        return PITCH_BLOCK_B_DEG
    alpha = max(0.0, min(1.0, float(surface_z_m) / 0.10))
    return round(-75.0 + alpha * (PITCH_BLOCK_A_DEG - (-75.0)), 1)


def surface_z_fk_b(r_fk_m, surface_z_m=DEFAULT_WOOD_TABLE_Z_M):
    """Exact support-surface height `Z_fk(r)` in `fk_tcp_b` coordinates for ANY physical scene height `surface_z_m`.

    Calibrated directly from live `J2_B` gravity-load relief on the `0.142 m` wooden table across
    `r = 0.285 m` (`Z_fk = 0.053`), `r = 0.306 m` (`Z_fk = 0.044`), and `r = 0.370 m` (`Z_fk = 0.016`),
    and shifted vertically by `(surface_z_m - 0.142)` for arbitrary table/box/floor heights.
    """
    r_clamped = max(0.235, min(0.395, float(r_fk_m)))
    z_table_ref = 0.053 - 0.43 * (r_clamped - 0.285)
    return z_table_ref + (float(surface_z_m) - DEFAULT_WOOD_TABLE_Z_M)


def block_safe_grasp_z_fk_b(
    r_fk_m,
    surface_z_m=DEFAULT_WOOD_TABLE_Z_M,
    clearance_m=BLOCK_CLEARANCE_ABOVE_SURFACE_B_M,
):
    """Safe grasp `Z_fk(r)` for Left Arm B that stays `clearance_m` (~1.0-1.4 cm air gap) above `surface_z_m`."""
    return surface_z_fk_b(r_fk_m, surface_z_m=surface_z_m) + float(clearance_m)


def fk_tcp_b(q5_b, l_tcp_m=L_TCP_BLOCK_B_M):
    arm = aik.get_arm_a()
    qa = dct.arm_b_to_a_pos5(q5_b)
    d = {str(i + 1): int(qa[i]) for i in range(5)}
    jaw = mcl.B_IN_CHASSIS + arm.jaw(d)
    pit = float(aik.jaw_pitch_deg(arm, d))
    v = jaw[:2] - mcl.B_IN_CHASSIS[:2]
    u = v / max(float(np.linalg.norm(v)), 1e-9)
    pr = math.radians(pit)
    tcp = jaw + np.array([l_tcp_m * math.cos(pr) * u[0], l_tcp_m * math.cos(pr) * u[1], l_tcp_m * math.sin(pr)])
    return jaw, tcp, pit


def solve_tcp_b(goal_tcp_ch, pit_deg=PITCH_BLOCK_B_DEG, seed_b=None, j5_b=J5_B_UPRIGHT_NEUTRAL, l_tcp_m=L_TCP_BLOCK_B_M):
    goal = np.asarray(goal_tcp_ch, dtype=float)
    j5_a = dct.arm_b_to_a_pos5([2040, 2200, 2500, 1600, int(j5_b)])[4]
    pr = math.radians(float(pit_deg))
    u = goal[:2] - mcl.B_IN_CHASSIS[:2]
    u = u / max(float(np.linalg.norm(u)), 1e-9)
    for _ in range(5):
        jaw_ch = goal - np.array([l_tcp_m * math.cos(pr) * u[0], l_tcp_m * math.cos(pr) * u[1], l_tcp_m * math.sin(pr)])
        v = jaw_ch[:2] - mcl.B_IN_CHASSIS[:2]
        u = v / max(float(np.linalg.norm(v)), 1e-9)
    q5, err_mm, pit_used = dct.solve_ik_checked(
        (jaw_ch - mcl.B_IN_CHASSIS).tolist(),
        pitch_deg=float(pit_deg),
        arm_side="B",
        j5_a_ticks=int(j5_a),
        seed_pos5=seed_b,
    )
    return q5, err_mm, pit_used


def block_tcp_fk_a(q5_a):
    """Exact 3D chassis `base_link` coordinates of Right Arm A's physical pinch center `LOCAL_BLOCK_TCP_A`."""
    arm = aik.get_arm_a()
    raw = {str(i + 1): int(q5_a[i]) for i in range(5)}
    p_fk, R_fk = arm.fk(raw)
    return mcl.A_IN_CHASSIS + p_fk + R_fk @ LOCAL_BLOCK_TCP_A


def solve_block_tcp_ik_a(
    target_block_ch,
    pit_deg=PITCH_BLOCK_A_DEG,
    seed_a=None,
    j5_a=J5_A_UPRIGHT_NEUTRAL,
    margin=10,
):
    """Solve 5-DoF Right Arm A IK so `LOCAL_BLOCK_TCP_A` lands at `target_block_ch` (`[X, Y, Z]` in chassis `base_link`)."""
    arm = aik.get_arm_a()
    target_ch = np.asarray(target_block_ch, dtype=float)
    target_arm = target_ch - mcl.A_IN_CHASSIS
    jaw_goal = target_arm.copy()
    p5 = seed_a
    pit_used = float(pit_deg)
    for _ in range(8):
        p5, _, pit_used = aik.solve_pose_ik(
            jaw_goal,
            pitch_deg=float(pit_deg),
            j5_ticks=int(j5_a),
            seed_pos5=p5,
            allow_pitch_relax=True,
        )
        raw = {str(i + 1): int(p5[i]) for i in range(5)}
        pfk, Rfk = arm.fk(raw)
        blk_arm = pfk + Rfk @ LOCAL_BLOCK_TCP_A
        jaw_arm = pfk + Rfk @ rkin.G_TCP
        jaw_goal = jaw_arm + (target_arm - blk_arm)

    p5, _, pit_used = aik.solve_pose_ik(
        jaw_goal,
        pitch_deg=float(pit_deg),
        j5_ticks=int(j5_a),
        seed_pos5=p5,
        allow_pitch_relax=True,
    )
    p5 = [int(v) for v in p5]
    dct.validate_arm_waypoints([p5], arm_side="A", margin=margin, max_step_ticks=9999)
    err_mm = float(np.linalg.norm(block_tcp_fk_a(p5) - target_ch) * 1000.0)
    if err_mm > 6.5:
        raise ValueError(f"Arm A block-TCP IK residual {err_mm:.2f} mm > 6.5 mm at {target_ch.tolist()}")
    return p5, round(err_mm, 2), round(float(pit_used), 1)


def interp_block_tcp_line(start_xyz, end_xyz, pit_deg, arm_side, seed5, j5_ticks, step_m=0.018):
    p0 = np.asarray(start_xyz, dtype=float)
    p1 = np.asarray(end_xyz, dtype=float)
    dist = float(np.linalg.norm(p1 - p0))
    n = max(1, int(math.ceil(dist / float(step_m))))
    kfs = []
    cur_seed = list(seed5[:5])
    for k in range(1, n + 1):
        pt = p0 + (p1 - p0) * (k / n)
        if arm_side == "A":
            q5, _, _ = solve_block_tcp_ik_a(pt, pit_deg=pit_deg, seed_a=cur_seed, j5_a=j5_ticks)
        else:
            q5, _, _ = solve_tcp_b(pt, pit_deg=pit_deg, seed_b=cur_seed, j5_b=j5_ticks, l_tcp_m=L_TCP_BLOCK_B_M)
        kfs.append(q5)
        cur_seed = q5
    return dct.build_dense_joint_wps(seed5[:5], kfs, arm_side=arm_side, max_step=180)


def clamp_arm_seed5(pos5, arm_side="B"):
    lims = dct.ARM_A_EEPROM_LIMITS if arm_side == "A" else dct.ARM_B_EEPROM_LIMITS
    return [max(lims[i + 1][0] + 10, min(lims[i + 1][1] - 10, int(pos5[i]))) for i in range(5)]


def extract_natural_rest_pose(init_pos6, arm_side="B", j5_override=None):
    lims = dct.ARM_A_EEPROM_LIMITS if arm_side == "A" else dct.ARM_B_EEPROM_LIMITS
    if arm_side == "A":
        default_p = list(dct.OBS_A)
    else:
        default_p = [2040, 1073, 2925, 2571, J5_B_UPRIGHT_NEUTRAL]
    if j5_override is not None:
        default_p[4] = int(j5_override)
    if not init_pos6 or len(init_pos6) < 5 or int(init_pos6[1]) > 1300:
        return default_p
    out = []
    for idx in range(5):
        lo, hi = lims[idx + 1]
        v = int(j5_override) if (idx == 4 and j5_override is not None) else int(init_pos6[idx])
        out.append(max(lo + 8, min(hi - 8, v)))
    return out


def safe_elbow_up_fold(cur5, goal5, arm_side="B"):
    """Shoulder-UP-FIRST fold (`J2 <= 1340, J3 >= 2820` while `J1` stays frozen) so the gripper
    rises >20 cm clear above any table or floor BEFORE rotating `J1` back to rest!
    """
    c = clamp_arm_seed5(cur5, arm_side=arm_side)
    g = clamp_arm_seed5(goal5, arm_side=arm_side)
    j3_cap = 3080 if arm_side == "A" else 2915
    hi_j2 = min(1340, g[1] + 320)
    hi_j3 = min(j3_cap, max(2800, g[2] - 120))
    kfs = []
    if c[1] > hi_j2 + 40 or c[2] < hi_j3 - 40:
        kfs.append([c[0], min(c[1], hi_j2), max(c[2], hi_j3), min(2650, max(2200, c[3])), c[4]])
    top = kfs[-1] if kfs else c
    kfs.append([g[0], top[1], top[2], g[3], g[4]])
    kfs.append(g)
    return dct.build_dense_joint_wps(c, kfs, arm_side=arm_side, max_step=175)


# Backward-compatible alias used by `table_cup_block_drawer_task.py`:
def safe_elbow_up_fold_b(cur5_b, goal5_b):
    return safe_elbow_up_fold(cur5_b, goal5_b, arm_side="B")


# ---------------------------------------------------------------------------
# 3. Shadow-Proof, Background-Adaptive 2D & 3D Black-Block Perception
# ---------------------------------------------------------------------------
def _build_wood_surface_mask(rgb, hsv, is_wrist=False):
    H, S, V = hsv[:, :, 0], hsv[:, :, 1], hsv[:, :, 2]
    R, G, B = rgb[:, :, 0].astype(np.int16), rgb[:, :, 1].astype(np.int16), rgb[:, :, 2].astype(np.int16)
    # Real warm wood in wrist camera has `S >= 34, R - B >= 22` (off-white PLA jaw has `S <= 26, R - B <= 17`).
    s_min = 34 if is_wrist else 16
    rb_min = 22 if is_wrist else 10
    surf = (
        ((H <= 36) | (H >= 122))
        & (S >= s_min)
        & (S <= 155)
        & (V >= 78)
        & (R >= 88)
        & (R >= G - 10)
        & (R >= B + rb_min)
    ).astype(np.uint8) * 255
    if is_wrist:
        surf[342:, 180:465] = 0  # exclude bottom-center white jaw ribs
    else:
        surf[:175, :] = 0
    return cv2.morphologyEx(surf, cv2.MORPH_CLOSE, np.ones((15, 15), np.uint8))


def _build_light_surface_mask(rgb, hsv, is_wrist=False):
    """Support-surface mask for light gray floor, white tabletop, or cream cabinet top."""
    _, S, V = hsv[:, :, 0], hsv[:, :, 1], hsv[:, :, 2]
    surf = ((S <= 78) & (V >= 108)).astype(np.uint8) * 255
    if is_wrist:
        surf[342:, 160:485] = 0  # exclude bottom white gripper jaws & camera hood
    else:
        surf[:160, :] = 0
        surf[430:, :] = 0
    return cv2.morphologyEx(surf, cv2.MORPH_CLOSE, np.ones((17, 17), np.uint8))


def _largest_convex_hull_mask(surf_mask, min_area=3500):
    hull_img = np.zeros_like(surf_mask)
    num, lbls, stats, _ = cv2.connectedComponentsWithStats(surf_mask)
    best_lbl = None
    best_area = int(min_area)
    for i in range(1, num):
        area = int(stats[i, cv2.CC_STAT_AREA])
        if area > best_area:
            best_area = area
            best_lbl = i
    if best_lbl is None:
        return None, 0
    ys, xs = np.where(lbls == best_lbl)
    pts = np.column_stack((xs, ys)).astype(np.int32)
    hull_pts = cv2.convexHull(pts)
    cv2.fillConvexPoly(hull_img, hull_pts, 255)
    return hull_img, best_area


def detect_black_block_2d(rgb, is_wrist=False, prefer_uv=None, surface_type="auto"):
    """Detect the small matte-black block (`V <= 56..58`) on wooden tables, floors, or white desks.

    `surface_type`:
      - `"wood_table"`: warm wooden tabletop convex-hull filter (zero under-table floor shadow false positives).
      - `"light_surface"`: light gray floor / white desk / cream cabinet top convex-hull filter.
      - `"auto"`: uses `"wood_table"` whenever a valid wooden surface (`area >= 3500 px`) is visible and yields
        a valid block candidate; otherwise automatically falls back to `"light_surface"`.
    """
    if rgb is None:
        return None
    hsv = cv2.cvtColor(rgb, cv2.COLOR_RGB2HSV)
    V = hsv[:, :, 2]
    h_im, w_im = V.shape

    modes = ("wood_table", "light_surface") if surface_type == "auto" else (surface_type,)
    for mode in modes:
        if mode == "wood_table":
            surf = _build_wood_surface_mask(rgb, hsv, is_wrist=is_wrist)
        elif mode == "light_surface":
            surf = _build_light_surface_mask(rgb, hsv, is_wrist=is_wrist)
        else:
            raise ValueError(f"Unsupported surface_type={surface_type!r}")

        surf_hull, _ = _largest_convex_hull_mask(surf, min_area=3500)
        if surf_hull is None:
            continue

        # Real matte-black block has V ~ 15..48 (under-table floor shadows have V ~ 61+)
        dark = (V <= (56 if is_wrist else 58)).astype(np.uint8) * 255
        if is_wrist:
            dark[372:, :] = 0
        else:
            dark[:185, :] = 0
            dark[435:, :] = 0
        dark = cv2.bitwise_and(dark, surf_hull)
        dark = cv2.morphologyEx(dark, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))

        num, _, stats, cents = cv2.connectedComponentsWithStats(dark)
        best = None
        best_sc = -1.0
        for lbl in range(1, num):
            x, y, w, h, area = [int(v) for v in stats[lbl]]
            min_a = 135 if not is_wrist else 200
            max_a = 4800 if not is_wrist else 26000
            if not (min_a <= area <= max_a) or w < 9 or h < 9 or w > 235 or h > 235:
                continue
            aspect = max(w, h) / float(max(1, min(w, h)))
            if aspect > 3.5:
                continue

            pad = 22 if is_wrist else 20
            px0, py0 = max(0, x - pad), max(0, y - pad)
            px1, py1 = min(w_im, x + w + pad), min(h_im, y + h + pad)
            ring = surf[py0:py1, px0:px1].copy()
            ring[(y - py0):(y + h - py0), (x - px0):(x + w - px0)] = 0
            ring_px = max(1, ring.size - w * h)
            surf_ratio = float(np.sum(ring > 0)) / float(ring_px)
            if surf_ratio < (0.34 if is_wrist else 0.32):
                continue

            if is_wrist:
                s_top = float(np.mean(surf[max(0, y - 16):y, x:x + w] > 0)) if y > 4 else 0.0
                s_bot = float(np.mean(surf[y + h:min(h_im, y + h + 16), x:x + w] > 0)) if (y + h + 4) < h_im else 0.0
                s_lft = float(np.mean(surf[y:y + h, max(0, x - 16):x] > 0)) if x > 4 else 0.0
                s_rgt = float(np.mean(surf[y:y + h, x + w:min(w_im, x + w + 16)] > 0)) if (x + w + 4) < w_im else 0.0
                border_clipped = (x <= 4) or (y <= 4) or (x + w + 4 >= w_im)
                min_sides = 2 if border_clipped else 3
                if sum(1 for sv in (s_top, s_bot, s_lft, s_rgt) if sv >= 0.25) < min_sides:
                    continue

            cu, cv_pt = float(cents[lbl][0]), float(cents[lbl][1])
            dist_pen = 1.0
            if prefer_uv is not None:
                d_px = math.hypot(cu - float(prefer_uv[0]), cv_pt - float(prefer_uv[1]))
                dist_pen = 1.0 / (1.0 + d_px / 180.0)
            sc = float(area) * (0.5 + surf_ratio) * dist_pen
            if sc > best_sc:
                best_sc = sc
                best = {
                    "uv": [round(cu, 1), round(cv_pt, 1)],
                    "uv_bottom": [round(cu, 1), round(float(y + h), 1)],
                    "bbox": [x, y, x + w, y + h],
                    "area": area,
                    "surface_type": mode,
                    "surface_ratio": round(surf_ratio, 3),
                    "wood_ratio": round(surf_ratio, 3),
                }
        if best is not None:
            return best
    return None


def detect_wooden_table_near_x(head_rgb, gim_pan, gim_tilt, surface_z_m=DEFAULT_WOOD_TABLE_Z_M):
    """Detect front edge X distance of an elevated wooden tabletop in chassis frame (`None` if on open floor)."""
    if head_rgb is None or float(surface_z_m) < 0.04:
        return None
    hsv = cv2.cvtColor(head_rgb, cv2.COLOR_RGB2HSV)
    wood = _build_wood_surface_mask(head_rgb, hsv, is_wrist=False)
    wood = cv2.morphologyEx(wood, cv2.MORPH_OPEN, np.ones((9, 9), np.uint8))
    num, lbls, stats, _ = cv2.connectedComponentsWithStats(wood)
    best_l = None
    best_area = 4500
    for i in range(1, num):
        if int(stats[i, cv2.CC_STAT_AREA]) > best_area:
            best_area = int(stats[i, cv2.CC_STAT_AREA])
            best_l = i
    if best_l is None:
        return None
    ys, xs = np.where(lbls == best_l)
    v_near = float(np.percentile(ys, 98.5))
    u_mid = float(np.median(xs))
    o_n, d_n = aik.head_uv_to_chassis_ray(u_mid, v_near, gim_pan, int(gim_tilt) + HEAD_TILT_CALIB_TICKS)
    p_n = aik.intersect_ray_z_plane(o_n, d_n, float(surface_z_m))
    if p_n is None or not (0.16 <= float(p_n[0]) <= 0.95):
        return None
    return round(float(p_n[0]), 4)


def project_head_block_ray_xy(u_c, v_c, v_bot, gim_pan, gim_tilt, surface_z_m=DEFAULT_WOOD_TABLE_Z_M):
    """Project Head-camera block centroid & bottom pixels onto horizontal plane `Z = surface_z_m`."""
    tilt_cal = int(gim_tilt) + HEAD_TILT_CALIB_TICKS
    ob, db = aik.head_uv_to_chassis_ray(float(u_c), float(v_bot), gim_pan, tilt_cal)
    oc, dc = aik.head_uv_to_chassis_ray(float(u_c), float(v_c), gim_pan, tilt_cal)
    p_bot = aik.intersect_ray_z_plane(ob, db, float(surface_z_m))
    p_mid = aik.intersect_ray_z_plane(oc, dc, float(surface_z_m) + 0.017)
    if p_bot is not None and p_mid is not None:
        return 0.5 * (p_bot[:2] + p_mid[:2])
    p_any = p_bot if p_bot is not None else p_mid
    return p_any[:2] if p_any is not None else None


def surface_xy_to_arm_b_fk(
    xy_surface,
    surface_z_m=DEFAULT_WOOD_TABLE_Z_M,
    clearance_m=BLOCK_CLEARANCE_ABOVE_SURFACE_B_M,
):
    """Polar `(r, theta)` mapping from physical support-surface `(X, Y)` around `B_IN_CHASSIS` to `fk_tcp_b`
    coordinates, anchored at live-verified `TAUGHT_BLK_GRASP_Q5_B` and generalized to any `surface_z_m`.
    """
    xy_ref = project_head_block_ray_xy(
        TAUGHT_BLK_REF_UV_B[0],
        TAUGHT_BLK_REF_UV_B[1],
        TAUGHT_BLK_REF_UV_BOTTOM_B[1],
        TAUGHT_BLK_GIMBAL_B[0],
        TAUGHT_BLK_GIMBAL_B[1],
        surface_z_m=DEFAULT_WOOD_TABLE_Z_M,
    )
    _, tcp_fk_ref, _ = fk_tcp_b(TAUGHT_BLK_GRASP_Q5_B)
    b_xy = mcl.B_IN_CHASSIS[:2]
    v_phys_ref = np.asarray(xy_ref, dtype=float) - b_xy
    v_fk_ref = tcp_fk_ref[:2] - b_xy
    dr_cal = float(np.linalg.norm(v_fk_ref)) - float(np.linalg.norm(v_phys_ref))
    th_phys_ref = math.atan2(float(v_phys_ref[1]), float(v_phys_ref[0]))
    th_fk_ref = math.atan2(float(v_fk_ref[1]), float(v_fk_ref[0]))
    dth_cal = math.atan2(math.sin(th_fk_ref - th_phys_ref), math.cos(th_fk_ref - th_phys_ref))

    v_now = np.asarray(xy_surface, dtype=float) - b_xy
    r_now = max(0.24, float(np.linalg.norm(v_now)) + dr_cal + 0.046)
    th_now = math.atan2(float(v_now[1]), float(v_now[0])) + dth_cal - 0.068
    fk_xy = b_xy + np.array([r_now * math.cos(th_now), r_now * math.sin(th_now)], dtype=float)
    z_fk = block_safe_grasp_z_fk_b(r_now, surface_z_m=surface_z_m, clearance_m=clearance_m)
    fk_goal = np.array([float(fk_xy[0]), float(fk_xy[1]), float(z_fk)], dtype=float)
    return fk_goal, PITCH_BLOCK_B_DEG, np.asarray(xy_ref, dtype=float)


def localize_black_block_3d(
    head_rgb,
    wrist_rgb,
    gim_pan,
    gim_tilt,
    surface_z_m=DEFAULT_WOOD_TABLE_Z_M,
    surface_type="auto",
     clearance_b_m=BLOCK_CLEARANCE_ABOVE_SURFACE_B_M,
    clearance_a_m=BLOCK_CLEARANCE_ABOVE_SURFACE_A_M,
):
    """Unified 3D black-block localization for any support height `surface_z_m` and background `surface_type`."""
    det_h = detect_black_block_2d(head_rgb, is_wrist=False, surface_type=surface_type)
    det_w = detect_black_block_2d(wrist_rgb, is_wrist=True, surface_type=surface_type)
    table_near_x = detect_wooden_table_near_x(head_rgb, gim_pan, gim_tilt, surface_z_m=surface_z_m)

    if det_h is not None:
        xy_now = project_head_block_ray_xy(
            det_h["uv"][0], det_h["uv"][1], det_h["uv_bottom"][1], gim_pan, gim_tilt, surface_z_m=surface_z_m
        )
        if xy_now is not None and 0.20 <= float(xy_now[0]) <= 0.88:
            fk_goal_b, pit_b, xy_ref = surface_xy_to_arm_b_fk(
                xy_now, surface_z_m=surface_z_m, clearance_m=clearance_b_m
            )
            dxy = xy_now - xy_ref
            grasp_z_a = block_safe_grasp_z_fk_a(surface_z_m=surface_z_m, clearance_m=clearance_a_m)
            return {
                "found": True,
                "method": "unified_polar_surface_ray",
                "surface_z_m": round(float(surface_z_m), 4),
                "surface_type_detected": det_h.get("surface_type"),
                "table_near_x_m": table_near_x,
                "block_table_xy_m": [round(float(xy_now[0]), 4), round(float(xy_now[1]), 4)],
                "delta_xy_from_taught_m": [round(float(dxy[0]), 4), round(float(dxy[1]), 4)],
                "block_grasp_fk_b_m": [round(float(v), 4) for v in fk_goal_b],
                "block_grasp_ch_m": [round(float(xy_now[0]), 4), round(float(xy_now[1]), 4), round(grasp_z_a, 4)],
                "taught_pitch_deg": round(float(pit_b), 2),
                "head_det": det_h,
                "lwrist_det": det_w,
                "wrist_det": det_w,
            }
    return {
        "found": False,
        "surface_z_m": round(float(surface_z_m), 4),
        "table_near_x_m": table_near_x,
        "head_det": det_h,
        "lwrist_det": det_w,
        "wrist_det": det_w,
    }


def scan_head_for_black_block(
    sess,
    hub,
    out_dir,
    tag_prefix="05-block-locate",
    include_both_wrists=False,
    surface_z_m=DEFAULT_WOOD_TABLE_Z_M,
    surface_type="auto",
    arm="B",
    exclude_right_arm_hold=False,
):
    """Search across wide Head gimbal pans (`1955, 2090, 1825`) so arbitrary placements are always found."""
    wrist_key = "lwrist_rgb" if arm == "B" else "rwrist_rgb"
    tilt_goal = DEFAULT_SCAN_GIMBAL[1] if float(surface_z_m) >= 0.06 else 2275
    st, snap = {}, {}
    for idx, pan_try in enumerate((DEFAULT_SCAN_GIMBAL[0], 2090, 1825)):
        sess.call({"op": "set_gimbal", "pan": int(pan_try), "tilt": int(tilt_goal)})
        st = sess.call({"op": "state", "with_lidar": False})
        tag = tag_prefix if idx == 0 else f"{tag_prefix}-scan{idx}"
        _, snap = dct.save_triplet_snapshots(
            hub, out_dir, tag, fresh=True, include_both_wrists=(include_both_wrists and idx == 0)
        )
        head_img = snap.get("head_rgb")
        if head_img is not None and exclude_right_arm_hold and int(pan_try) <= 1980:
            head_img = head_img.copy()
            head_img[:, 465:] = 0
        loc = localize_black_block_3d(
            head_img,
            snap.get(wrist_key),
            st["gimbal"][0],
            st["gimbal"][1],
            surface_z_m=surface_z_m,
            surface_type=surface_type,
        )
        if loc.get("found"):
            return loc, st, snap
    return {"found": False, "surface_z_m": surface_z_m}, st, snap


# ---------------------------------------------------------------------------
# 4. Unified Closed-Loop Black-Block Grasp Execution (Left Arm B & Right Arm A)
# ---------------------------------------------------------------------------
def is_block_held_b(gb):
    """Verify Left Arm B holds the black block across all 3 orientations:
    - Wide `3.0 cm` side (`pos ~ 2214`), medium `1.8 cm` side (`pos ~ 2117..2134`), AND thin `1.3 cm` standing edge
      (`pos ~ 2101..2105, load ~ 300` verified in `161339`), while rejecting empty closed jaws (`pos ~ 2075..2082`,
      or empty air `load <= 95`).
    """
    p6 = int((gb or {}).get("pos", 0))
    ld6 = abs(int((gb or {}).get("load", 0)))
    stalled = bool((gb or {}).get("stalled", False))
    return (p6 >= 2108) or (p6 >= GRIP_MIN_HOLD_BLOCK_B and stalled and ld6 >= GRIP_MIN_HOLD_LOAD_B)


def _grasp_black_block_left_b(
    sess,
    hub,
    nav,
    out_dir,
    *,
    surface_z_m=DEFAULT_WOOD_TABLE_Z_M,
    surface_type="auto",
    hold_other_arm_grip=False,
    rest_pose=None,
    clearance_m=BLOCK_CLEARANCE_ABOVE_SURFACE_B_M,
    high_lift_after_grasp=False,
):
    blk_loc, _, _ = scan_head_for_black_block(
        sess,
        hub,
        out_dir,
        tag_prefix="05-block-locate",
        include_both_wrists=True,
        surface_z_m=surface_z_m,
        surface_type=surface_type,
        arm="B",
        exclude_right_arm_hold=bool(hold_other_arm_grip),
    )
    if not blk_loc.get("found"):
        raise RuntimeError(f"Black block not detected (surface_z={surface_z_m}, surface_type={surface_type}): {blk_loc}")

    # Gate 0A: Auto-dock omni-base into Left Arm B's height-adapted straight-ahead corridor
    corridor_xy_b = corridor_xy_for_surface("B", surface_z_m=surface_z_m)
    block_dock_drives = []
    for dock_pass in range(2):
        b_xy_now = np.array(blk_loc["block_table_xy_m"], dtype=float)
        dx_b = float(b_xy_now[0] - corridor_xy_b[0])
        dy_b = float(b_xy_now[1] - corridor_xy_b[1])
        tbl_near = blk_loc.get("table_near_x_m")
        if tbl_near is not None and dx_b > float(tbl_near) - MIN_BUMPER_SURFACE_X_B_M:
            dx_b = float(tbl_near) - MIN_BUMPER_SURFACE_X_B_M
        dx_b = max(-0.22, min(0.22, dx_b))
        dy_b = max(-0.26, min(0.26, dy_b))
        if abs(dx_b) < 0.015 and abs(dy_b) < 0.016:
            break
        drv = nav.drive(dx_m=dx_b / 0.96, dy_m=dy_b / 0.78, speed_mps=0.036, hold_grip=hold_other_arm_grip)
        block_dock_drives.extend(drv)
        blk_loc2, _, _ = scan_head_for_black_block(
            sess,
            hub,
            out_dir,
            tag_prefix=f"05{'b' if dock_pass == 0 else 'c'}-block-redocked",
            surface_z_m=surface_z_m,
            surface_type=surface_type,
            arm="B",
            exclude_right_arm_hold=bool(hold_other_arm_grip),
        )
        if blk_loc2.get("found"):
            blk_loc = blk_loc2
        else:
            break

    blk_fk, _, _ = surface_xy_to_arm_b_fk(
        blk_loc["block_table_xy_m"], surface_z_m=surface_z_m, clearance_m=clearance_m
    )
    pit_blk = PITCH_BLOCK_B_DEG
    j5_blk_b = J5_B_UPRIGHT_NEUTRAL

    b_base_xy = mcl.B_IN_CHASSIS[:2]
    rel_init = blk_fk[:2] - b_base_xy
    r_fk = float(np.linalg.norm(rel_init))
    th_fk = math.atan2(float(rel_init[1]), float(rel_init[0]))
    r_init, th_init = r_fk, th_fk

    def _fk_from_polar(r_val, th_val, dz_above_grasp_m=0.0):
        z_val = block_safe_grasp_z_fk_b(r_val, surface_z_m=surface_z_m, clearance_m=clearance_m) + float(dz_above_grasp_m)
        return np.array([
            float(b_base_xy[0] + r_val * math.cos(th_val)),
            float(b_base_xy[1] + r_val * math.sin(th_val)),
            float(z_val),
        ], dtype=float)

    blk_fk = _fk_from_polar(r_fk, th_fk, 0.0)
    q_grasp_b, _, _ = solve_tcp_b(blk_fk, pit_deg=pit_blk, seed_b=[2140, 2120, 2480, 2440, j5_blk_b], j5_b=j5_blk_b)
    q_hover_b, _, _ = solve_tcp_b(
        _fk_from_polar(r_fk, th_fk, BLOCK_HIGH_HOVER_DZ_B_M),
        pit_deg=pit_blk,
        seed_b=[2140, 1660, 2530, 2840, j5_blk_b],
        j5_b=j5_blk_b,
    )

    # Gate 0B & Gate 1: Open gripper wide at tucked rest FIRST, then unfold FROM ABOVE with J5_B=2056 locked!
    sess.call({"op": "grip_open", "arm": "B", "goal": GRIP_OPEN_BLOCK_B})
    time.sleep(0.15)
    cur_b0 = clamp_arm_seed5(sess.call({"op": "state", "with_lidar": False})["arm_b_pos6"][:5], arm_side="B")
    yaw_high_pose = [q_hover_b[0], min(1180, cur_b0[1] + 80), min(2915, max(2820, cur_b0[2])), 2560, j5_blk_b]
    wps_b_hov = dct.build_dense_joint_wps(cur_b0, [yaw_high_pose, q_hover_b], arm_side="B", max_step=220)
    sess.call({"op": "move_smooth", "arm": "B", "wps": wps_b_hov, "cruise_speed": 180, "tol": 18, "grip_cap": 350})
    sess.call({"op": "settle_exact", "arm": "B", "goal5": q_hover_b, "torque_cap": 660, "iters": 1})

    # Gate 2: Scene-invariant 2-stage polar `lwrist` visual servoing (`dh = +8.4 cm` -> `dh = +4.4 cm`)
    hub.use_wrist("lwrist")
    servo_trace = []
    fx_w = float(aik.RWRIST_INTR_640["fx"])
    fy_w = float(aik.RWRIST_INTR_640["fy"])

    def _run_polar_lwrist_servo(dh_m, max_iters, gain, max_d_lat, max_d_rad, tag_name):
        nonlocal r_fk, th_fk, blk_fk, q_grasp_b, q_hover_b
        for it in range(max_iters):
            time.sleep(0.06)
            cur_q5 = clamp_arm_seed5(sess.call({"op": "state", "with_lidar": False})["arm_b_pos6"][:5], arm_side="B")
            snap_w = hub.snapshot(fresh=True, min_advance=1, max_wait=0.8)
            lw_rgb = snap_w.get("lwrist_rgb")
            if dh_m >= 0.065:
                u_des, v_des, z_cam_est = LWRIST_HIGH_HOVER_UVZ
            else:
                u_des, v_des, z_cam_est = LWRIST_MID_HOVER_UVZ
            det_w = detect_black_block_2d(
                lw_rgb, is_wrist=True, prefer_uv=(u_des, v_des), surface_type=surface_type
            )
            if det_w is None:
                if it == 0 and dh_m >= 0.065 and r_fk + 0.022 <= 0.375:
                    r_try = min(0.375, r_fk + 0.022)
                    try:
                        cand_qg, eg0, _ = solve_tcp_b(_fk_from_polar(r_try, th_fk, 0.0), pit_deg=pit_blk, seed_b=q_grasp_b, j5_b=j5_blk_b)
                        cand_qh, eh0, _ = solve_tcp_b(_fk_from_polar(r_try, th_fk, dh_m), pit_deg=pit_blk, seed_b=cur_q5, j5_b=j5_blk_b)
                        if max(eg0, eh0) <= 10.0:
                            r_fk = r_try
                            blk_fk = _fk_from_polar(r_fk, th_fk, 0.0)
                            q_grasp_b, q_hover_b = cand_qg, cand_qh
                            servo_trace.append({"dh_m": dh_m, "iter": it, "det": None, "fwd_probe_r": round(r_fk, 4)})
                            sess.call({"op": "move_smooth", "arm": "B", "wps": [cand_qh], "cruise_speed": 110, "tol": 14, "grip_cap": 350})
                            sess.call({"op": "settle_exact", "arm": "B", "goal5": cand_qh, "torque_cap": 660, "iters": 2})
                            continue
                    except Exception:
                        pass
                servo_trace.append({"dh_m": dh_m, "iter": it, "det": None, "des_uv": [round(u_des, 1), round(v_des, 1)]})
                break

            u_obs, v_obs = float(det_w["uv"][0]), float(det_w["uv"][1])
            du = u_obs - u_des
            dv = v_obs - v_des
            err_px = math.hypot(du, dv)
            rec = {
                "dh_m": dh_m,
                "iter": it,
                "obs_uv": det_w["uv"],
                "des_uv": [round(u_des, 1), round(v_des, 1)],
                "err_px": round(err_px, 1),
                "area": det_w["area"],
                "r_fk": round(r_fk, 4),
                "th_deg": round(math.degrees(th_fk), 2),
            }
            if err_px <= 12.0:
                servo_trace.append(rec)
                break
            d_lat_m = -(du / fx_w) * z_cam_est
            d_rad_m = -(dv / fy_w) * z_cam_est * 1.05
            d_th = max(-max_d_lat / max(r_fk, 0.22), min(max_d_lat / max(r_fk, 0.22), gain * (d_lat_m / max(r_fk, 0.22))))
            d_r = max(-max_d_rad, min(max_d_rad, gain * d_rad_m))
            th_new = max(th_init - 0.36, min(th_init + 0.36, th_fk + d_th))
            r_new = max(0.220, min(0.384, max(r_init - 0.070, min(r_init + 0.070, r_fk + d_r))))
            cand_g_fk = _fk_from_polar(r_new, th_new, 0.0)
            cand_h_fk = _fk_from_polar(r_new, th_new, dh_m)
            try:
                cand_qg, err_g, _ = solve_tcp_b(cand_g_fk, pit_deg=pit_blk, seed_b=q_grasp_b, j5_b=j5_blk_b)
                cand_qh, err_h, _ = solve_tcp_b(cand_h_fk, pit_deg=pit_blk, seed_b=cur_q5, j5_b=j5_blk_b)
            except Exception as exc:
                rec["ik_skip"] = str(exc)
                servo_trace.append(rec)
                break
            if max(err_g, err_h) > 10.0 or max(abs(int(a) - int(b)) for a, b in zip(cand_qh, cur_q5)) > 260:
                rec["ik_skip"] = f"err={max(err_g, err_h):.1f}"
                servo_trace.append(rec)
                break
            r_fk, th_fk = r_new, th_new
            blk_fk = cand_g_fk
            q_grasp_b = cand_qg
            if abs(dh_m - BLOCK_HIGH_HOVER_DZ_B_M) < 0.01:
                q_hover_b = cand_qh
            rec["d_rad_m"] = round(float(d_r), 4)
            rec["d_lat_m"] = round(float(d_th * r_fk), 4)
            rec["new_q"] = cand_qh
            servo_trace.append(rec)
            sess.call({"op": "move_smooth", "arm": "B", "wps": [cand_qh], "cruise_speed": 140, "tol": 14, "grip_cap": 350})
            sess.call({"op": "settle_exact", "arm": "B", "goal5": cand_qh, "torque_cap": 660, "iters": 1})
        dct.save_triplet_snapshots(hub, out_dir, tag_name, fresh=False, include_both_wrists=False)

    _run_polar_lwrist_servo(
        BLOCK_HIGH_HOVER_DZ_B_M, max_iters=3, gain=0.80, max_d_lat=0.045, max_d_rad=0.032, tag_name="06-block-hover-lwrist"
    )

    hover_hi_fk = _fk_from_polar(r_fk, th_fk, BLOCK_HIGH_HOVER_DZ_B_M)
    hover_mid_fk = _fk_from_polar(r_fk, th_fk, BLOCK_MID_HOVER_DZ_B_M)
    q_hover_b, _, _ = solve_tcp_b(hover_hi_fk, pit_deg=pit_blk, seed_b=q_hover_b, j5_b=j5_blk_b)

    cur_b_hi = clamp_arm_seed5(sess.call({"op": "state", "with_lidar": False})["arm_b_pos6"][:5], arm_side="B")
    wps_to_mid = interp_block_tcp_line(hover_hi_fk, hover_mid_fk, pit_deg=pit_blk, arm_side="B", seed5=cur_b_hi, j5_ticks=j5_blk_b, step_m=0.022)
    sess.call({"op": "move_smooth", "arm": "B", "wps": wps_to_mid, "cruise_speed": 135, "tol": 15, "grip_cap": 350})
    sess.call({"op": "settle_exact", "arm": "B", "goal5": wps_to_mid[-1], "torque_cap": 660, "iters": 1})
    _run_polar_lwrist_servo(
        BLOCK_MID_HOVER_DZ_B_M, max_iters=2, gain=0.78, max_d_lat=0.026, max_d_rad=0.022, tag_name="06b-block-lowhover-lwrist"
    )

    import agent_checkpoint as agc  # noqa: PLC0415
    blk_fk = _fk_from_polar(r_fk, th_fk, 0.0)
    hover_hi_fk = _fk_from_polar(r_fk, th_fk, BLOCK_HIGH_HOVER_DZ_B_M)
    hover_mid_fk = _fk_from_polar(r_fk, th_fk, BLOCK_MID_HOVER_DZ_B_M)
    q_hover_b, _, _ = solve_tcp_b(hover_hi_fk, pit_deg=pit_blk, seed_b=q_hover_b, j5_b=j5_blk_b)
    q_grasp_b, _, _ = solve_tcp_b(blk_fk, pit_deg=pit_blk, seed_b=q_grasp_b, j5_b=j5_blk_b)
    dz_ag_blk = 0.0

    # Gate 3 & 4: 2-stage tilt-compensated vertical descent (free-air `4.4 -> 1.6 cm` releases J2 upward static-friction
    # hysteresis so gravity relief never false-trips `contact_guard` at `waypoint 0`, followed by guarded `1.6 -> 0.0 cm`)
    gb = {}
    grip_b = {}
    for attempt in range(2):
        pre_touch_fk = _fk_from_polar(r_fk, th_fk, 0.016)
        cur_bmid = clamp_arm_seed5(sess.call({"op": "state", "with_lidar": False})["arm_b_pos6"][:5], arm_side="B")
        wps_plunge_free = interp_block_tcp_line(hover_mid_fk, pre_touch_fk, pit_deg=pit_blk, arm_side="B", seed5=cur_bmid, j5_ticks=j5_blk_b, step_m=0.015)
        sess.call({
            "op": "move_smooth",
            "arm": "B",
            "wps": wps_plunge_free,
            "cruise_speed": 88,
            "tol": 15,
            "contact_guard": False,
            "grip_cap": 350,
        })
        cur_bpre = clamp_arm_seed5(sess.call({"op": "state", "with_lidar": False})["arm_b_pos6"][:5], arm_side="B")
        wps_plunge_touch = interp_block_tcp_line(pre_touch_fk, blk_fk, pit_deg=pit_blk, arm_side="B", seed5=cur_bpre, j5_ticks=j5_blk_b, step_m=0.010)
        mv_dn = sess.call({
            "op": "move_smooth",
            "arm": "B",
            "wps": wps_plunge_touch,
            "cruise_speed": 75,
            "tol": 14,
            "contact_guard": True,
            "thresh": 230,
            "grip_cap": 350,
        })
        if not mv_dn.get("contact_stopped"):
            sess.call({"op": "settle_exact", "arm": "B", "goal5": q_grasp_b, "torque_cap": 680, "iters": 2})
        dct.save_triplet_snapshots(hub, out_dir, f"06b2-block-preclose-try{attempt}", fresh=False, include_both_wrists=False)

        # Pre-Trigger Final-Moment Visual Checkpoint (`2_block_preclose`):
        # Open jaws are ALREADY seated around the black block on the table; the VERY NEXT action is `grip_close`!
        if attempt == 0 and agc.is_checkpoint_enabled("2_block_preclose"):
            def _auto_blk():
                if (not mv_dn.get("contact_stopped")) and servo_trace and servo_trace[-1].get("err_px") is not None:
                    eb = float(servo_trace[-1]["err_px"])
                    if eb <= 20.0:
                        return {"auto_pass": True, "reason": f"lwrist_block_bullseye_at_preclose(err_px={eb})"}
                return {"auto_pass": False}

            def _panels_blk():
                sn = hub.snapshot(fresh=True, min_advance=1, max_wait=0.35, include_both_wrists=False)
                return [(sn.get("lwrist_rgb"), "LWrist(BlockPreClose)"), (sn.get("rwrist_rgb"), "RWrist(HeldCup)")]

            def _state_blk():
                pt_now = _fk_from_polar(r_fk, th_fk, dz_ag_blk)
                return {"block_fk_b_xyz_m": [round(float(pt_now[0]), 4), round(float(pt_now[1]), 4), round(float(pt_now[2]), 4)], "r_fk": round(float(r_fk), 4), "th_fk": round(float(th_fk), 4)}

            def _apply_blk(dx_m, dy_m, dz_m):
                nonlocal r_fk, th_fk, dz_ag_blk, blk_fk, hover_hi_fk, hover_mid_fk, q_hover_b, q_grasp_b
                pt_cur = _fk_from_polar(r_fk, th_fk, 0.0)
                nx = max(0.285, min(0.455, float(pt_cur[0]) + dx_m))
                ny = max(-0.045, min(0.265, float(pt_cur[1]) + dy_m))
                rel = np.array([nx, ny], dtype=float) - mcl.B_IN_CHASSIS[:2]
                r_old, th_old = r_fk, th_fk
                r_fk = max(0.215, min(0.415, float(np.linalg.norm(rel))))
                th_fk = float(math.atan2(rel[1], rel[0]))
                dz_ag_blk = max(-0.012, min(0.025, dz_ag_blk + dz_m))
                blk_fk = _fk_from_polar(r_fk, th_fk, dz_ag_blk)
                hover_hi_fk = _fk_from_polar(r_fk, th_fk, BLOCK_HIGH_HOVER_DZ_B_M)
                hover_mid_fk = _fk_from_polar(r_fk, th_fk, BLOCK_MID_HOVER_DZ_B_M)
                cur_bg = clamp_arm_seed5(sess.call({"op": "state", "with_lidar": False})["arm_b_pos6"][:5], arm_side="B")
                q_hover_b, _, _ = solve_tcp_b(hover_hi_fk, pit_deg=pit_blk, seed_b=q_hover_b, j5_b=j5_blk_b)
                q_grasp_b, _, _ = solve_tcp_b(blk_fk, pit_deg=pit_blk, seed_b=cur_bg, j5_b=j5_blk_b)
                # Lift 1.8 cm briefly before shifting XY so open jaws never knock the block sideways on the table!
                if abs(dx_m) >= 0.003 or abs(dy_m) >= 0.003:
                    q_up0, _, _ = solve_tcp_b(_fk_from_polar(r_old, th_old, 0.018), pit_deg=pit_blk, seed_b=cur_bg, j5_b=j5_blk_b)
                    q_up1, _, _ = solve_tcp_b(_fk_from_polar(r_fk, th_fk, 0.018), pit_deg=pit_blk, seed_b=q_up0, j5_b=j5_blk_b)
                    sess.call({"op": "move_smooth", "arm": "B", "wps": [q_up0, q_up1, q_grasp_b], "cruise_speed": 95, "tol": 14, "contact_guard": True, "thresh": 230, "grip_cap": 350})
                else:
                    sess.call({"op": "move_smooth", "arm": "B", "wps": [q_grasp_b], "cruise_speed": 85, "tol": 14, "contact_guard": True, "thresh": 230, "grip_cap": 350})
                sess.call({"op": "settle_exact", "arm": "B", "goal5": q_grasp_b, "torque_cap": 680, "iters": 2})
                return _state_blk()

            agc.run_visual_checkpoint(sess, out_dir, "2_block_preclose", "B", _panels_blk, _state_blk, _apply_blk, auto_pass_fn=_auto_blk)

        grip_b = sess.call({
            "op": "grip_close",
            "arm": "B",
            "goal": GRIP_CLOSE_BLOCK_B,
            "load_thresh": 130,
            "squeeze": 38,
            "torque_cap": 355,
        })
        gb = grip_b["grip"]
        if is_block_held_b(gb):
            break
        if attempt == 0:
            sess.call({"op": "grip_open", "arm": "B", "goal": GRIP_OPEN_BLOCK_B})
            time.sleep(0.15)
            cur_miss = clamp_arm_seed5(sess.call({"op": "state", "with_lidar": False})["arm_b_pos6"][:5], arm_side="B")
            q_mid, _, _ = solve_tcp_b(hover_mid_fk, pit_deg=pit_blk, seed_b=cur_miss, j5_b=j5_blk_b)
            sess.call({"op": "move_smooth", "arm": "B", "wps": dct.build_dense_joint_wps(cur_miss, [q_mid], "B", 140), "cruise_speed": 105, "tol": 15})
            sess.call({"op": "settle_exact", "arm": "B", "goal5": q_mid, "torque_cap": 660, "iters": 2})
            _run_polar_lwrist_servo(
                BLOCK_MID_HOVER_DZ_B_M, max_iters=2, gain=0.82, max_d_lat=0.025, max_d_rad=0.020, tag_name="06b-retry-lowhover-lwrist"
            )
            blk_fk = _fk_from_polar(r_fk, th_fk, 0.0)
            hover_hi_fk = _fk_from_polar(r_fk, th_fk, BLOCK_HIGH_HOVER_DZ_B_M)
            hover_mid_fk = _fk_from_polar(r_fk, th_fk, BLOCK_MID_HOVER_DZ_B_M)
            q_hover_b, _, _ = solve_tcp_b(hover_hi_fk, pit_deg=pit_blk, seed_b=q_hover_b, j5_b=j5_blk_b)
            q_grasp_b, _, _ = solve_tcp_b(blk_fk, pit_deg=pit_blk, seed_b=q_grasp_b, j5_b=j5_blk_b)

    park_fail = list(rest_pose) if rest_pose is not None else [2040, 1073, 2925, 2571, J5_B_UPRIGHT_NEUTRAL]
    if not is_block_held_b(gb):
        hub.use_wrist("rwrist")
        sess.call({"op": "grip_open", "arm": "B", "goal": GRIP_OPEN_BLOCK_B})
        cur_bf = clamp_arm_seed5(sess.call({"op": "state", "with_lidar": False})["arm_b_pos6"][:5], arm_side="B")
        sess.call({"op": "move_smooth", "arm": "B", "wps": dct.build_dense_joint_wps(cur_bf, [q_hover_b], "B", 150), "cruise_speed": 120, "tol": 18})
        sess.call({"op": "grip_close", "arm": "B", "goal": GRIP_TUCK_CLOSED_B, "load_thresh": 95, "squeeze": 6, "torque_cap": 260})
        sess.call({"op": "move_smooth", "arm": "B", "wps": safe_elbow_up_fold_b(q_hover_b, park_fail), "cruise_speed": 125, "tol": 18})
        sess.call({"op": "release_arm", "arm": "B"})
        raise RuntimeError(f"Left Arm B missed black block: {gb} (servo_trace={servo_trace})")

    # Gate 5: Pure vertical lift (and when `high_lift_after_grasp=True`, continue STRAIGHT UP at fixed `J1_B` with
    # unfolded elbow `[J1_B, 1380, 2160, 3030, J5_B]` -> `TRUE_Z = 0.526 m`, >23 cm above cup & camera hood!).
    cur_bg5 = clamp_arm_seed5(grip_b["pos"][:5], arm_side="B")
    wps_b_lift0 = interp_block_tcp_line(blk_fk, hover_hi_fk, pit_deg=pit_blk, arm_side="B", seed5=cur_bg5, j5_ticks=j5_blk_b, step_m=0.020)
    if high_lift_after_grasp:
        high_vertical_b = [wps_b_lift0[-1][0], 1380, 2160, 3030, j5_blk_b]
        wps_b_lift0 = wps_b_lift0 + dct.build_dense_joint_wps(wps_b_lift0[-1], [high_vertical_b], arm_side="B", max_step=195)
    sess.call({"op": "move_smooth", "arm": "B", "wps": wps_b_lift0, "cruise_speed": 170, "tol": 20, "grip_cap": 345})
    st_lifted = sess.call({"op": "state", "with_lidar": False})
    pos6_lifted = st_lifted["arm_b_pos6"]
    dct.save_triplet_snapshots(hub, out_dir, "06c-block-grasped-lifted", fresh=False, include_both_wrists=False)
    hub.use_wrist("rwrist")

    if int(pos6_lifted[5]) < 2088:
        sess.call({"op": "grip_open", "arm": "B", "goal": GRIP_OPEN_BLOCK_B})
        sess.call({"op": "move_smooth", "arm": "B", "wps": safe_elbow_up_fold_b(pos6_lifted[:5], park_fail), "cruise_speed": 125})
        sess.call({"op": "release_arm", "arm": "B"})
        raise RuntimeError(f"Black block slipped during vertical lift: lifted_pos6={pos6_lifted}")

    return {
        "arm": "B",
        "surface_z_m": round(float(surface_z_m), 4),
        "block_loc": blk_loc,
        "block_dock_drives": block_dock_drives,
        "servo_trace": servo_trace,
        "blk_fk_final_m": [round(float(v), 4) for v in blk_fk],
        "q_block_grasp_b": q_grasp_b,
        "q_block_hover_b": q_hover_b,
        "j5_blk_b": j5_blk_b,
        "pit_blk_deg": pit_blk,
        "grip_b": gb,
        "lifted_arm_b_pos6": pos6_lifted,
    }


def _grasp_black_block_right_a(
    sess,
    hub,
    nav,
    out_dir,
    *,
    surface_z_m=DEFAULT_WOOD_TABLE_Z_M,
    surface_type="auto",
    hold_other_arm_grip=False,
    rest_pose=None,
    clearance_m=BLOCK_CLEARANCE_ABOVE_SURFACE_A_M,
):
    hub.use_wrist("rwrist")
    blk_loc, _, _ = scan_head_for_black_block(
        sess,
        hub,
        out_dir,
        tag_prefix="05-block-locate-a",
        surface_z_m=surface_z_m,
        surface_type=surface_type,
        arm="A",
    )
    if not blk_loc.get("found"):
        raise RuntimeError(f"Black block not detected for Right Arm A: {blk_loc}")

    corridor_xy_a = corridor_xy_for_surface("A", surface_z_m=surface_z_m)
    block_dock_drives = []
    for dock_pass in range(2):
        b_xy_now = np.array(blk_loc["block_table_xy_m"], dtype=float)
        dx_a = float(b_xy_now[0] - corridor_xy_a[0])
        dy_a = float(b_xy_now[1] - corridor_xy_a[1])
        tbl_near = blk_loc.get("table_near_x_m")
        if tbl_near is not None and dx_a > float(tbl_near) - MIN_BUMPER_SURFACE_X_A_M:
            dx_a = float(tbl_near) - MIN_BUMPER_SURFACE_X_A_M
        dx_a = max(-0.22, min(0.22, dx_a))
        dy_a = max(-0.26, min(0.26, dy_a))
        if abs(dx_a) < 0.015 and abs(dy_a) < 0.016:
            break
        drv = nav.drive(dx_m=dx_a / 0.96, dy_m=dy_a / 0.78, speed_mps=0.036, hold_grip=hold_other_arm_grip)
        block_dock_drives.extend(drv)
        blk_loc2, _, _ = scan_head_for_black_block(
            sess,
            hub,
            out_dir,
            tag_prefix=f"05{'b' if dock_pass == 0 else 'c'}-block-redocked-a",
            surface_z_m=surface_z_m,
            surface_type=surface_type,
            arm="A",
        )
        if blk_loc2.get("found"):
            blk_loc = blk_loc2
        else:
            break

    pit_blk = pitch_for_surface("A", surface_z_m=surface_z_m)
    j5_blk_a = J5_A_UPRIGHT_NEUTRAL
    a_base_xy = mcl.A_IN_CHASSIS[:2]
    xy0 = np.array(blk_loc["block_table_xy_m"], dtype=float)
    rel0 = xy0 - a_base_xy
    r_ch = max(0.165, min(0.385, float(np.linalg.norm(rel0))))
    th_ch = math.atan2(float(rel0[1]), float(rel0[0]))
    r_init, th_init = r_ch, th_ch
    z_grasp_a = block_safe_grasp_z_fk_a(surface_z_m=surface_z_m, clearance_m=clearance_m)

    def _ch_from_polar(r_val, th_val, dz_m=0.0):
        return np.array([
            float(a_base_xy[0] + r_val * math.cos(th_val)),
            float(a_base_xy[1] + r_val * math.sin(th_val)),
            float(z_grasp_a + dz_m),
        ], dtype=float)

    blk_ch = _ch_from_polar(r_ch, th_ch, 0.0)
    q_grasp_a, _, _ = solve_block_tcp_ik_a(blk_ch, pit_deg=pit_blk, j5_a=j5_blk_a)
    q_hover_a, _, _ = solve_block_tcp_ik_a(_ch_from_polar(r_ch, th_ch, BLOCK_HIGH_HOVER_DZ_A_M), pit_deg=pit_blk, j5_a=j5_blk_a)

    sess.call({"op": "grip_open", "arm": "A", "goal": GRIP_OPEN_BLOCK_A})
    time.sleep(0.15)
    cur_a0 = clamp_arm_seed5(sess.call({"op": "state", "with_lidar": False})["arm_a_pos6"][:5], arm_side="A")
    yaw_high_a = [q_hover_a[0], min(1150, cur_a0[1] + 80), max(2860, cur_a0[2] - 80), 2550, j5_blk_a]
    sess.call({"op": "move_smooth", "arm": "A", "wps": dct.build_dense_joint_wps(cur_a0, [yaw_high_a, q_hover_a], "A", 180), "cruise_speed": 135, "tol": 18})
    sess.call({"op": "settle_exact", "arm": "A", "goal5": q_hover_a, "torque_cap": 660, "iters": 2})

    servo_trace = []
    fx_w = float(aik.RWRIST_INTR_640["fx"])
    fy_w = float(aik.RWRIST_INTR_640["fy"])

    def _run_polar_rwrist_servo(dh_m, max_iters, gain, max_d_lat, max_d_rad, tag_name):
        nonlocal r_ch, th_ch, blk_ch, q_grasp_a, q_hover_a
        for it in range(max_iters):
            time.sleep(0.22)
            cur_q5 = clamp_arm_seed5(sess.call({"op": "state", "with_lidar": False})["arm_a_pos6"][:5], arm_side="A")
            snap_w = hub.snapshot(fresh=True, min_advance=2, max_wait=1.3)
            rw_rgb = snap_w.get("rwrist_rgb")
            u_des, v_des, z_cam_est = RWRIST_HIGH_HOVER_UVZ if dh_m >= 0.055 else RWRIST_MID_HOVER_UVZ
            det_w = detect_black_block_2d(rw_rgb, is_wrist=True, prefer_uv=(u_des, v_des), surface_type=surface_type)
            if det_w is None:
                servo_trace.append({"dh_m": dh_m, "iter": it, "det": None})
                break
            du = float(det_w["uv"][0]) - u_des
            dv = float(det_w["uv"][1]) - v_des
            err_px = math.hypot(du, dv)
            rec = {"dh_m": dh_m, "iter": it, "obs_uv": det_w["uv"], "des_uv": [u_des, v_des], "err_px": round(err_px, 1)}
            if err_px <= 12.0:
                servo_trace.append(rec)
                break
            d_lat_m = -(du / fx_w) * z_cam_est
            d_rad_m = -(dv / fy_w) * z_cam_est
            d_th = max(-max_d_lat / max(r_ch, 0.22), min(max_d_lat / max(r_ch, 0.22), gain * (d_lat_m / max(r_ch, 0.22))))
            d_r = max(-max_d_rad, min(max_d_rad, gain * d_rad_m))
            th_new = max(th_init - 0.35, min(th_init + 0.35, th_ch + d_th))
            r_new = max(0.165, min(0.390, max(r_init - 0.065, min(r_init + 0.065, r_ch + d_r))))
            try:
                cand_qg, _, _ = solve_block_tcp_ik_a(_ch_from_polar(r_new, th_new, 0.0), pit_deg=pit_blk, seed_a=q_grasp_a, j5_a=j5_blk_a)
                cand_qh, _, _ = solve_block_tcp_ik_a(_ch_from_polar(r_new, th_new, dh_m), pit_deg=pit_blk, seed_a=cur_q5, j5_a=j5_blk_a)
            except Exception as exc:
                rec["ik_skip"] = str(exc)
                servo_trace.append(rec)
                break
            r_ch, th_ch = r_new, th_new
            blk_ch = _ch_from_polar(r_ch, th_ch, 0.0)
            q_grasp_a = cand_qg
            if abs(dh_m - BLOCK_HIGH_HOVER_DZ_A_M) < 0.01:
                q_hover_a = cand_qh
            servo_trace.append(rec)
            sess.call({"op": "move_smooth", "arm": "A", "wps": [cand_qh], "cruise_speed": 115, "tol": 13})
            sess.call({"op": "settle_exact", "arm": "A", "goal5": cand_qh, "torque_cap": 660, "iters": 2})
        dct.save_triplet_snapshots(hub, out_dir, tag_name, fresh=True)

    _run_polar_rwrist_servo(BLOCK_HIGH_HOVER_DZ_A_M, 4, 0.78, 0.045, 0.032, "06-block-hover-rwrist")
    hover_hi_ch = _ch_from_polar(r_ch, th_ch, BLOCK_HIGH_HOVER_DZ_A_M)
    hover_mid_ch = _ch_from_polar(r_ch, th_ch, BLOCK_MID_HOVER_DZ_A_M)
    cur_ahi = clamp_arm_seed5(sess.call({"op": "state", "with_lidar": False})["arm_a_pos6"][:5], arm_side="A")
    wps_mid_a = interp_block_tcp_line(hover_hi_ch, hover_mid_ch, pit_blk, "A", cur_ahi, j5_blk_a, step_m=0.020)
    sess.call({"op": "move_smooth", "arm": "A", "wps": wps_mid_a, "cruise_speed": 105, "tol": 15})
    sess.call({"op": "settle_exact", "arm": "A", "goal5": wps_mid_a[-1], "torque_cap": 660, "iters": 2})
    _run_polar_rwrist_servo(BLOCK_MID_HOVER_DZ_A_M, 3, 0.75, 0.026, 0.022, "06b-block-lowhover-rwrist")

    blk_ch = _ch_from_polar(r_ch, th_ch, 0.0)
    hover_hi_ch = _ch_from_polar(r_ch, th_ch, BLOCK_HIGH_HOVER_DZ_A_M)
    hover_mid_ch = _ch_from_polar(r_ch, th_ch, BLOCK_MID_HOVER_DZ_A_M)
    q_grasp_a, _, _ = solve_block_tcp_ik_a(blk_ch, pit_deg=pit_blk, seed_a=q_grasp_a, j5_a=j5_blk_a)
    q_hover_a, _, _ = solve_block_tcp_ik_a(hover_hi_ch, pit_deg=pit_blk, seed_a=q_hover_a, j5_a=j5_blk_a)

    cur_amid = clamp_arm_seed5(sess.call({"op": "state", "with_lidar": False})["arm_a_pos6"][:5], arm_side="A")
    wps_dn_a = interp_block_tcp_line(hover_mid_ch, blk_ch, pit_blk, "A", cur_amid, j5_blk_a, step_m=0.016)
    mv_dn = sess.call({"op": "move_smooth", "arm": "A", "wps": wps_dn_a, "cruise_speed": 85, "tol": 15, "contact_guard": True, "thresh": 195})
    if not mv_dn.get("contact_stopped"):
        sess.call({"op": "settle_exact", "arm": "A", "goal5": q_grasp_a, "torque_cap": 680, "iters": 2})
    dct.save_triplet_snapshots(hub, out_dir, "06b2-block-preclose-a", fresh=True)

    grip_a = sess.call({"op": "grip_close", "arm": "A", "goal": GRIP_CLOSE_BLOCK_A, "load_thresh": 65, "squeeze": 28, "torque_cap": 340})
    ga = grip_a["grip"]
    park_fail = list(rest_pose) if rest_pose is not None else list(dct.OBS_A)
    if int(ga.get("pos", 0)) < GRIP_MIN_HOLD_BLOCK_A:
        sess.call({"op": "grip_open", "arm": "A", "goal": GRIP_OPEN_BLOCK_A})
        cur_af = clamp_arm_seed5(sess.call({"op": "state", "with_lidar": False})["arm_a_pos6"][:5], arm_side="A")
        sess.call({"op": "move_smooth", "arm": "A", "wps": dct.build_dense_joint_wps(cur_af, [q_hover_a], "A", 150), "cruise_speed": 120})
        sess.call({"op": "grip_close", "arm": "A", "goal": GRIP_TUCK_CLOSED_A, "load_thresh": 65, "squeeze": 6, "torque_cap": 250})
        sess.call({"op": "move_smooth", "arm": "A", "wps": safe_elbow_up_fold(q_hover_a, park_fail, "A"), "cruise_speed": 125})
        sess.call({"op": "release_arm", "arm": "A"})
        raise RuntimeError(f"Right Arm A missed black block: {ga}")

    cur_ag5 = clamp_arm_seed5(grip_a["pos"][:5], arm_side="A")
    wps_lift_a = interp_block_tcp_line(blk_ch, hover_hi_ch, pit_blk, "A", cur_ag5, j5_blk_a, step_m=0.020)
    sess.call({"op": "move_smooth", "arm": "A", "wps": wps_lift_a, "cruise_speed": 115, "tol": 18, "grip_cap": 330})
    pos6_lifted = sess.call({"op": "state", "with_lidar": False})["arm_a_pos6"]
    dct.save_triplet_snapshots(hub, out_dir, "06c-block-grasped-lifted-a", fresh=True)

    return {
        "arm": "A",
        "surface_z_m": round(float(surface_z_m), 4),
        "block_loc": blk_loc,
        "block_dock_drives": block_dock_drives,
        "servo_trace": servo_trace,
        "blk_ch_final_m": [round(float(v), 4) for v in blk_ch],
        "q_block_grasp_a": q_grasp_a,
        "q_block_hover_a": q_hover_a,
        "j5_blk_a": j5_blk_a,
        "pit_blk_deg": pit_blk,
        "grip_a": ga,
        "lifted_arm_a_pos6": pos6_lifted,
    }


def grasp_black_block(
    sess,
    hub,
    nav,
    out_dir,
    *,
    arm="B",
    surface_z_m=DEFAULT_WOOD_TABLE_Z_M,
    surface_type="auto",
    hold_other_arm_grip=False,
    rest_pose=None,
    clearance_m=None,
    high_lift_after_grasp=False,
):
    """Unified entry point to grasp & lift the black block in ANY scene (`surface_z_m`, `surface_type`, `arm`)."""
    arm_u = str(arm).upper()
    if arm_u == "B":
        clr = BLOCK_CLEARANCE_ABOVE_SURFACE_B_M if clearance_m is None else float(clearance_m)
        return _grasp_black_block_left_b(
            sess,
            hub,
            nav,
            out_dir,
            surface_z_m=surface_z_m,
            surface_type=surface_type,
            hold_other_arm_grip=hold_other_arm_grip,
            rest_pose=rest_pose,
            clearance_m=clr,
            high_lift_after_grasp=high_lift_after_grasp,
        )
    if arm_u == "A":
        clr = BLOCK_CLEARANCE_ABOVE_SURFACE_A_M if clearance_m is None else float(clearance_m)
        return _grasp_black_block_right_a(
            sess,
            hub,
            nav,
            out_dir,
            surface_z_m=surface_z_m,
            surface_type=surface_type,
            hold_other_arm_grip=hold_other_arm_grip,
            rest_pose=rest_pose,
            clearance_m=clr,
        )
    raise ValueError(f"Unsupported arm={arm!r}; expected 'B' (Left) or 'A' (Right)")


def pick_and_place_back_black_block(
    sess,
    hub,
    nav,
    out_dir,
    *,
    arm="B",
    surface_z_m=DEFAULT_WOOD_TABLE_Z_M,
    surface_type="auto",
    rest_pose=None,
    keep_holding=False,
):
    """Grasp & lift the black block, then (unless `keep_holding=True`) gently set it upright back onto
    the surface, fold shoulder-up-first with ZERO wrist rotation back to rest, and damped-release (`tq=0`).
    """
    arm_u = str(arm).upper()
    pick_res = grasp_black_block(
        sess,
        hub,
        nav,
        out_dir,
        arm=arm_u,
        surface_z_m=surface_z_m,
        surface_type=surface_type,
        hold_other_arm_grip=False,
        rest_pose=rest_pose,
    )
    if keep_holding:
        return {"stage": "pick_block_only", "kept_holding": True, **pick_res}

    time.sleep(0.8)
    if arm_u == "B":
        blk_pt = np.array(pick_res["blk_fk_final_m"], dtype=float)
        hover_hi_pt = blk_pt + np.array([0.0, 0.0, BLOCK_HIGH_HOVER_DZ_B_M], dtype=float)
        place_pt = blk_pt + np.array([0.0, 0.0, 0.004], dtype=float)
        pit_deg = float(pick_res["pit_blk_deg"])
        j5_ticks = int(pick_res["j5_blk_b"])
        rel_goal, tuck_goal = GRIP_RELEASE_PLACE_B, GRIP_TUCK_CLOSED_B
        pos_key = "arm_b_pos6"
        default_park = [2040, 1073, 2925, 2571, J5_B_UPRIGHT_NEUTRAL]
    else:
        blk_pt = np.array(pick_res["blk_ch_final_m"], dtype=float)
        hover_hi_pt = blk_pt + np.array([0.0, 0.0, BLOCK_HIGH_HOVER_DZ_A_M], dtype=float)
        place_pt = blk_pt + np.array([0.0, 0.0, 0.004], dtype=float)
        pit_deg = float(pick_res["pit_blk_deg"])
        j5_ticks = int(pick_res["j5_blk_a"])
        rel_goal, tuck_goal = GRIP_RELEASE_PLACE_A, GRIP_TUCK_CLOSED_A
        pos_key = "arm_a_pos6"
        default_park = list(dct.OBS_A)

    cur_h = clamp_arm_seed5(sess.call({"op": "state", "with_lidar": False})[pos_key][:5], arm_side=arm_u)
    wps_place = interp_block_tcp_line(hover_hi_pt, place_pt, pit_deg, arm_u, cur_h, j5_ticks, step_m=0.018)
    sess.call({
        "op": "move_smooth",
        "arm": arm_u,
        "wps": wps_place,
        "cruise_speed": 85,
        "tol": 16,
        "contact_guard": True,
        "thresh": 185,
        "grip_cap": 335,
    })
    sess.call({"op": "grip_open", "arm": arm_u, "goal": rel_goal})
    time.sleep(0.20)

    cur_p = clamp_arm_seed5(sess.call({"op": "state", "with_lidar": False})[pos_key][:5], arm_side=arm_u)
    wps_up = interp_block_tcp_line(place_pt, hover_hi_pt, pit_deg, arm_u, cur_p, j5_ticks, step_m=0.020)
    sess.call({"op": "move_smooth", "arm": arm_u, "wps": wps_up, "cruise_speed": 115, "tol": 18})
    sess.call({"op": "grip_close", "arm": arm_u, "goal": tuck_goal, "load_thresh": 85, "squeeze": 6, "torque_cap": 260})

    park_goal = list(rest_pose) if rest_pose is not None else default_park
    cur_u = clamp_arm_seed5(sess.call({"op": "state", "with_lidar": False})[pos_key][:5], arm_side=arm_u)
    sess.call({"op": "move_smooth", "arm": arm_u, "wps": safe_elbow_up_fold(cur_u, park_goal, arm_side=arm_u), "cruise_speed": 125, "tol": 18})
    sess.call({"op": "release_arm", "arm": arm_u})
    dct.save_triplet_snapshots(hub, out_dir, "06d-block-placed-back-parked", fresh=True)
    return {"stage": "pick_block_only", "kept_holding": False, **pick_res}


# ---------------------------------------------------------------------------
# 5. Standalone CLI & Offline/Read-Only Dry-Check
# ---------------------------------------------------------------------------
def run_dry_check(surface_z_m=DEFAULT_WOOD_TABLE_Z_M, surface_type="auto", live_sensors=False):
    b_xy = mcl.B_IN_CHASSIS[:2]
    corr_b = corridor_xy_for_surface("B", surface_z_m=surface_z_m)
    sample_b_fk, pit_b, _ = surface_xy_to_arm_b_fk(corr_b, surface_z_m=surface_z_m)
    q_gb, err_gb, _ = solve_tcp_b(sample_b_fk, pit_deg=pit_b, j5_b=J5_B_UPRIGHT_NEUTRAL)
    q_hb, err_hb, _ = solve_tcp_b(sample_b_fk + np.array([0.0, 0.0, BLOCK_HIGH_HOVER_DZ_B_M]), pit_deg=pit_b, j5_b=J5_B_UPRIGHT_NEUTRAL)
    fold_b = safe_elbow_up_fold_b(q_hb, [2040, 1073, 2925, 2571, J5_B_UPRIGHT_NEUTRAL])

    corr_a = corridor_xy_for_surface("A", surface_z_m=surface_z_m)
    pit_a = pitch_for_surface("A", surface_z_m=surface_z_m)
    sample_a_ch = np.array([corr_a[0], corr_a[1], block_safe_grasp_z_fk_a(surface_z_m=surface_z_m)])
    q_ga, err_ga, _ = solve_block_tcp_ik_a(sample_a_ch, pit_deg=pit_a, j5_a=J5_A_UPRIGHT_NEUTRAL)
    q_ha, err_ha, _ = solve_block_tcp_ik_a(sample_a_ch + np.array([0.0, 0.0, BLOCK_HIGH_HOVER_DZ_A_M]), pit_deg=pit_a, j5_a=J5_A_UPRIGHT_NEUTRAL)
    fold_a = safe_elbow_up_fold(q_ha, dct.OBS_A, arm_side="A")

    report = {
        "ok": True,
        "surface_z_m": surface_z_m,
        "arm_b": {
            "sample_fk_m": [round(float(v), 4) for v in sample_b_fk],
            "r_fk_m": round(float(np.linalg.norm(sample_b_fk[:2] - b_xy)), 4),
            "q_hover_b": q_hb,
            "q_grasp_b": q_gb,
            "ik_err_mm": round(max(err_gb, err_hb), 2),
            "j5_locked": J5_B_UPRIGHT_NEUTRAL,
            "fold_wps_count": len(fold_b),
        },
        "arm_a": {
            "sample_ch_m": [round(float(v), 4) for v in sample_a_ch],
            "q_hover_a": q_ha,
            "q_grasp_a": q_ga,
            "ik_err_mm": round(max(err_ga, err_ha), 2),
            "j5_locked": J5_A_UPRIGHT_NEUTRAL,
            "fold_wps_count": len(fold_a),
        },
    }
    if live_sensors:
        with ra.open_robot_ssh() as cl:
            with dct.TriCameraHub(cl, seconds=40) as hub:
                ts.mg.run_remote_py(cl, "import os\ntry: os.remove('/tmp/dora_stop')\nexcept FileNotFoundError: pass\n")
                sess = dct.BimanualDrawerSession(cl)
                try:
                    st = sess.call({"op": "state", "with_lidar": False})
                finally:
                    sess.call({"op": "shutdown", "release_arms": False})
                    sess.close()
                snap = hub.snapshot(fresh=True, include_both_wrists=True)
        report["live_block_3d"] = localize_black_block_3d(
            snap.get("head_rgb"),
            snap.get("lwrist_rgb"),
            st["gimbal"][0],
            st["gimbal"][1],
            surface_z_m=surface_z_m,
            surface_type=surface_type,
        )
    print(json.dumps(report, ensure_ascii=False, indent=2))
    return report


def main():
    ap = argparse.ArgumentParser(description="Unified scene-invariant black-block grasp skill for Adora Nano")
    ap.add_argument("--arm", default="B", choices=("B", "A", "b", "a"), help="Arm to use: B (Left, default) or A (Right)")
    ap.add_argument("--surface-z", type=float, default=DEFAULT_WOOD_TABLE_Z_M, help="Support surface height Z in meters (0.142=wooden table, 0.0=floor)")
    ap.add_argument("--surface", default="auto", choices=("auto", "wood_table", "light_surface"))
    ap.add_argument("--keep-holding", action="store_true", help="Keep holding lifted block instead of placing back")
    ap.add_argument("--dry-check", action="store_true", help="Validate kinematics & limits (+ optional read-only camera check)")
    ap.add_argument("--offline-only", action="store_true", help="With --dry-check, skip SSH read-only camera check")
    args = ap.parse_args()

    if args.dry_check:
        run_dry_check(surface_z_m=args.surface_z, surface_type=args.surface, live_sensors=not args.offline_only)
        return

    out_dir = HERE / "session" / time.strftime("black-block-skill-%Y%m%d-%H%M%S")
    out_dir.mkdir(parents=True, exist_ok=True)
    arm_u = args.arm.upper()
    with ra.open_robot_ssh() as cl:
        with dct.TriCameraHub(cl, seconds=300) as hub:
            ts.mg.run_remote_py(cl, "import os\ntry: os.remove('/tmp/dora_stop')\nexcept FileNotFoundError: pass\n")
            sess = dct.BimanualDrawerSession(cl, log_path=out_dir / "rpc.jsonl")
            try:
                init_pos6 = (sess.init_info or {}).get("arm_b_pos6" if arm_u == "B" else "arm_a_pos6")
                j5_neutral = J5_B_UPRIGHT_NEUTRAL if arm_u == "B" else J5_A_UPRIGHT_NEUTRAL
                rest_pose = extract_natural_rest_pose(init_pos6, arm_side=arm_u, j5_override=j5_neutral)
                nav = unav.UnifiedNavigator(sess, hub)
                res = pick_and_place_back_black_block(
                    sess,
                    hub,
                    nav,
                    out_dir,
                    arm=arm_u,
                    surface_z_m=args.surface_z,
                    surface_type=args.surface,
                    rest_pose=rest_pose,
                    keep_holding=args.keep_holding,
                )
                summary = {"ok": True, "out_dir": str(out_dir), "rest_pose": rest_pose, "result": res}
                (out_dir / "summary.json").write_text(json.dumps(summary, ensure_ascii=False, indent=2), encoding="utf-8")
                sess.call({"op": "shutdown", "release_arms": not args.keep_holding})
                print(json.dumps(summary, ensure_ascii=False))
            finally:
                try:
                    sess.call({"op": "shutdown", "release_arms": False})
                except Exception:
                    pass
                sess.close()


if __name__ == "__main__":
    main()
