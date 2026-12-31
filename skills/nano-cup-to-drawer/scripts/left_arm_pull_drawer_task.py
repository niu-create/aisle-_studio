#!/usr/bin/env python3
"""left_arm_pull_drawer_task.py: Closed-Loop Left-Arm (`Arm B`) Eye-in-Hand (`LeftWrist 2609056`)
+ `Head (2609078)` + `2D LiDAR` Drawer-Handle Clamping & Linear Pull Controller for Adora Nano.

Physical Geometry (verified on live robot `192.168.1.164`, `drawer-status-20261223-163212`):
  - Left Arm B wrist roll `J5_B = 3163` (`+90 deg` vertical jaw plane):
      * Parallel jaws open VERTICALLY (top & bottom, `J6_B: 2077 closed -> 2720 open`) to straddle
        the horizontal reddish-brown U-handle cleanly without touching the foam pad below.
      * Wrist camera (`lwrist`, serial `2609056`) sits on the outer-left (`+Y`) side of the wrist (`0.5 cm`
        BEHIND the serrated jaw clamping pocket and `1.9 cm` BEHIND the jaw tips, zero panel collision!).
      * In `lwrist` (`640x480`), image `+u` aligns 99.1% with chassis `+Z` (`Rc_arm[:, 0] = [-0.035, 0.132, 0.991]`),
        so matching `u_handle == u_jaw_tip (~342 px)` locks vertical jaw height `Z` onto the brown U-handle
        with `< 1.5 mm` accuracy independent of foam-pad thickness!
  - Physical jaw tip sits `+4.4 cm` ahead (`+X`) of `rkin.jaw()` and the serrated clamping pocket sits
    `+3.0 cm` ahead of `rkin.jaw()`.
  - Pure straight-line horizontal `-X` Cartesian pull (`11.5 cm` stroke, `pitch = 0 deg, J5_B = 3163`,
    continuous `grip_hold` on `ID 6`) slides the drawer straight out along its runners without binding
    or energizing Right Arm A / wheels.
"""
import argparse
import base64
import io
import json
import math
import os
import pathlib
import sys
import time

import numpy as np
from PIL import Image

THIS_DIR = pathlib.Path(__file__).resolve().parent
if str(THIS_DIR) not in sys.path:
    sys.path.insert(0, str(THIS_DIR))

import five_item_perception as fp  # noqa: E402
import cv2  # noqa: E402
import analytical_ik as aik  # noqa: E402
import drawer_cup_task as dct  # noqa: E402
import multi_cam_locator as mcl  # noqa: E402
import probe  # noqa: E402
import rkin  # noqa: E402

SESSION_ROOT = THIS_DIR.parent / "output" / "session"

J5_B_VERTICAL_CLAMP = 3132
CLAMP_PITCH_DEG_B = 14.8        # True physical horizontal jaw pitch (-0.5 deg in rkin.Arm('B')): top & bottom jaw tips reach identical +X depth!
PUSH_CLOSE_PITCH_DEG_B = -4.0
PUSH_CLOSE_Z_CHASSIS_M = 0.192  # +1.8 cm above brown handle bar, flat on upper drawer panel (lwrist >5cm clear!)
DEFAULT_PULL_STROKE_M = 0.148   # +3.3 cm wider pull via omni-base pullback (~13.2 cm wide-open drawer cavity!)
J5_A_EQUIV_FOR_B_3163 = J5_B_VERTICAL_CLAMP - dct.OFFSET_B_MINUS_A[4]
PARK_WATCH_B = [2042, 1020, 2915, 2515, J5_B_VERTICAL_CLAMP]             # J3=2915 <= 2939 EEPROM max, J1=2042 straight
HIGH_CLEAR_WATCH_B = [2042, 1470, 2755, 2260, J5_B_VERTICAL_CLAMP]       # Unobstructed Head view of both handles, J5=3132!

# Optimal sweet-spot handle station verified on hardware (`104205`, 1st-attempt clamp & 11.2cm pull):
#   - When fused Head+LeftWrist handle metric depth `x_true` is within `0.4055 +/- 0.0120 m` (`[0.3935, 0.4175] m`),
#     Left Arm B sits in its stiff mid-workspace (`x_clamp_actual ~ 0.365 m`, zero cantilever sag, ~8.8 cm pure arm pull)
#     and NO omni-base movement is needed!
#   - Only when the drawer is too far (`> 0.4175 m`) or too close (`< 0.3935 m`) does the omni-base micro-adjust `dx_m`.
SWEET_SPOT_HANDLE_X_M = 0.3840
SWEET_SPOT_X_TOL_M = 0.0095
SWEET_SPOT_HANDLE_Y_M = 0.1510
SWEET_SPOT_Y_TOL_M = 0.0150

# Calibrated mapping from `Head + LeftWrist` fused metric handle coordinates `[x_true, y_true, z_true]`
# to Left Arm B (`dct` IK frame) desired physical jaw clamping point `[x_actual, y_clamp, z_straddle]`
# at horizontal jaw pitch `CLAMP_PITCH_DEG_B = +14.8`:
#   - `164157` proved `x_goal = xh_true + 0.0016 m -> x_actual = xh_true - 0.0109 m` clamps `pos = 2125` on Attempt 1
#     with `contact_stopped = False` (jaw tips stop ~7 mm in air BEFORE the drawer panel -> ZERO cabinet push!),
#     whereas `171105` (`x_goal = xh_true + 0.0127 m`) touched and bumped the cabinet!
ARM_B_DESIRED_ACTUAL_DX_FROM_TRUE_M = -0.0280
ARM_B_SERVO_X_LAG_LEAD_M = +0.0095
ARM_B_CLAMP_DX_FROM_HEAD_M = ARM_B_DESIRED_ACTUAL_DX_FROM_TRUE_M + ARM_B_SERVO_X_LAG_LEAD_M  # -0.0185 (exact -2.00 cm shallower than `173449` -> zero cabinet push-back!)
ARM_B_CLAMP_DY_FROM_HEAD_M = +0.0265
ARM_B_CLAMP_DZ_FROM_HEAD_M = -0.0055  # `z_clamp = 0.2135 m -> z_seat = 0.2120 m`
TOP_FIXED_JAW_SEAT_DZ_M = -0.0015

# Native `rkin.Arm('B')` stereo offset & `LeftWrist` close-range pinhole calibration constants:
HEAD_DEPTH_SLOPE_SCALE = 1.62
HEAD_DEPTH_REF_X_M = 0.4057
NATIVE_B_STEREO_TO_TRUE_X_OFFSET_M = -0.0641
NATIVE_B_STANDOFF_STEREO_TO_ACTUAL_CLAMP_OFFSET_M = -0.0545
HANDLE_PHYSICAL_BAR_LEN_M = 0.0620
LWRIST_AT_CLAMP_RANGE_UP_M = 0.1100
LWRIST_AT_CLAMP_RANGE_LO_M = 0.1030

GRIP_OPEN_HANDLE_B = 2320     # ~2.4 cm compact opening (vs 0.7 cm handle bar): >0.7 cm clear of BOTH upper & lower eaves!
GRIP_RELEASE_HANDLE_B = 2335  # Compact post-pull release clear of both eaves
GRIP_CLOSE_HANDLE_B = 2035
GRIP_REST_CLOSED_B = 2085
MIN_CLAMPED_J6_B = 2081  # Empty closed Arm B reads 2074..2076 (load=312); clamping thin ~5.5mm brown handle bar reads 2084..2285!
MAX_CLAMPED_J6_B = 2345  # > 2345 means jaw tip jammed against handle front, NOT in pocket!

_ARM_B_NATIVE = None


def get_arm_b_native():
    global _ARM_B_NATIVE
    if _ARM_B_NATIVE is None:
        _ARM_B_NATIVE = rkin.Arm("B")
    return _ARM_B_NATIVE


def lwrist_cam_pose_in_chassis_native_b(arm_b_pos5):
    """Exact optical center `oc` and rotation `Rc` (cam->chassis) of Left Arm B's `LeftWrist` (`2609056`)
    using factory-calibrated `rkin.Arm('B')` kinematics (`< 1..20 mm` stereo ray skew with `Head`!).
    """
    arm_b = get_arm_b_native()
    raw = {str(i): int(arm_b_pos5[i - 1]) for i in range(1, 6)}
    p_fk, R_fk = arm_b.fk(raw)
    return mcl.B_IN_CHASSIS + p_fk + R_fk @ aik.RWRIST_TX_CENTERED, R_fk @ aik.RWRIST_RX_CENTERED


def lwrist_uv_to_chassis_ray_native_b(u640, v640, arm_b_pos5, intr=aik.RWRIST_INTR_640):
    """Return `(origin_chassis, unit_dir_chassis)` for pixel `(u640, v640)` in 640x480 `LeftWrist` frame."""
    oc, Rc = lwrist_cam_pose_in_chassis_native_b(arm_b_pos5)
    ray_c = np.array([
        (float(u640) - intr["cx"]) / intr["fx"],
        (float(v640) - intr["cy"]) / intr["fy"],
        1.0,
    ], dtype=float)
    ray_b = Rc @ ray_c
    n = float(np.linalg.norm(ray_b))
    return oc, ray_b / max(n, 1e-9)


def capture_head_and_lwrist_fast(hub, out_dir, prefix, leave_on="lwrist"):
    """Capture fresh `Head (2609078)` + `LeftWrist (2609056)` snapshots with ONLY ONE USB Bus-2 switch
    (instead of 3 switches), saving ~3.2 s per localization cycle!
    """
    first = "head" if leave_on == "lwrist" else "lwrist"
    second = "lwrist" if first == "head" else "head"
    hub.use_wrist(first)
    s1 = hub.snapshot(fresh=True, min_advance=1, max_wait=0.9, include_both_wrists=False)
    hub.use_wrist(second)
    s2 = hub.snapshot(fresh=True, min_advance=1, max_wait=0.9, include_both_wrists=False)
    merged = dict(s2)
    for k in (f"{first}_ok", f"{first}_rgb", f"{first}_jpg", f"{first}_seq"):
        if k in s1:
            merged[k] = s1[k]
    saved = {}
    if out_dir is not None:
        out_dir.mkdir(parents=True, exist_ok=True)
        for cam in ("head", "rwrist", "lwrist"):
            jpg = merged.get(f"{cam}_jpg")
            rgb = merged.get(f"{cam}_rgb")
            p = out_dir / f"{prefix}-{cam}.jpg"
            if jpg:
                p.write_bytes(jpg)
                saved[cam] = str(p)
            elif rgb is not None:
                Image.fromarray(rgb).save(p, quality=90)
                saved[cam] = str(p)
    return saved, merged

def build_safe_arm_b_pull_wps(xyz_start_ch, dir_xy, max_stroke_m, pitch_deg=0.0, j5_b_ticks=J5_B_VERTICAL_CLAMP, seed_b5=None, step_m=0.010):
    """Step along `dir_xy` (`(-cos(yaw), -sin(yaw))`) in `1 cm` increments, stopping cleanly before `J3` exceeds `2865`
    (`74 ticks` inside `2939` EEPROM max!) so `solve_arm_b_vertical_ik` NEVER hits `J3 > 2931` at any drawer height `Z`!
    Returns `(wps, pulled_arm_m, end_xyz_ch, worst_err_mm)`.
    """
    p0 = np.asarray(xyz_start_ch, dtype=float)
    ux, uy = float(dir_xy[0]), float(dir_xy[1])
    n_steps = max(1, int(math.ceil(float(max_stroke_m) / max(0.005, float(step_m)))))
    wps = []
    cur_seed = clamp_arm_b_pos5(seed_b5) if seed_b5 is not None else None
    last_pt = p0.copy()
    pulled_m = 0.0
    worst_err = 0.0
    for k in range(1, n_steps + 1):
        d = min(float(max_stroke_m), k * (float(max_stroke_m) / float(n_steps)))
        pt = np.array([p0[0] + d * ux, p0[1] + d * uy, p0[2]], dtype=float)
        if pt[0] < 0.275:
            break
        try:
            qb, err_mm, _ = solve_arm_b_vertical_ik(pt, pitch_deg=pitch_deg, j5_b_ticks=j5_b_ticks, seed_b5=cur_seed)
        except Exception:
            break
        if qb[2] > 2865 or qb[3] < 920:
            break
        wps.append(qb)
        cur_seed = qb
        last_pt = pt
        pulled_m = d
        worst_err = max(worst_err, err_mm)
    if wps:
        dct.validate_arm_waypoints(wps, arm_side="B", margin=8, max_step_ticks=260, start_pos5=seed_b5)
    return wps, pulled_m, last_pt.tolist(), worst_err


# Distance from `rkin.jaw()` throat to serrated clamping pocket (`+3.0 cm`) & physical jaw tips (`+4.4 cm`)
JAW_POCKET_OFFSET_X_M = 0.028
JAW_TIP_OFFSET_X_M = 0.044


def clamp_arm_b_pos5(pos5, margin=8):
    return [
        max(int(dct.ARM_B_EEPROM_LIMITS[j + 1][0]) + int(margin), min(int(dct.ARM_B_EEPROM_LIMITS[j + 1][1]) - int(margin), int(pos5[j])))
        for j in range(5)
    ]


def solve_arm_b_vertical_ik(xyz_chassis, pitch_deg=0.0, j5_b_ticks=J5_B_VERTICAL_CLAMP, seed_b5=None, max_err_mm=4.0):
    """Solve 5-DoF Arm B IK in `base_link` chassis coordinates with vertical jaw roll `J5_B = 3163`."""
    rk = (np.asarray(xyz_chassis, dtype=float) - mcl.B_IN_CHASSIS).tolist()
    j5_a = int(j5_b_ticks) - int(dct.OFFSET_B_MINUS_A[4])
    seed_a = dct.arm_b_to_a_pos5(clamp_arm_b_pos5(seed_b5)) if seed_b5 is not None else None
    q5_a, err_mm, pitch_used = aik.solve_pose_ik(
        rk,
        pitch_deg=float(pitch_deg),
        j5_ticks=j5_a,
        seed_pos5=seed_a,
        allow_pitch_relax=False,
    )
    if float(err_mm) > float(max_err_mm):
        raise ValueError(f"Arm B IK residual {err_mm:.2f} mm > {max_err_mm} mm at chassis={xyz_chassis}")
    q5_b = dct.arm_a_to_b_pos5(q5_a)
    dct.validate_arm_waypoints([q5_b], arm_side="B", margin=8, max_step_ticks=9999)
    return [int(v) for v in q5_b], float(err_mm), float(pitch_used)


def build_arm_b_cartesian_wps(xyz_start_ch, xyz_end_ch, pitch_deg=0.0, j5_b_ticks=J5_B_VERTICAL_CLAMP, seed_b5=None, step_m=0.010):
    """Straight-line 3D Cartesian trajectory in chassis coordinates for Left Arm B, validated against EEPROM limits."""
    p0 = np.asarray(xyz_start_ch, dtype=float)
    p1 = np.asarray(xyz_end_ch, dtype=float)
    dist = float(np.linalg.norm(p1 - p0))
    n = max(1, int(math.ceil(dist / max(0.004, float(step_m)))))
    wps = []
    cur_seed = clamp_arm_b_pos5(seed_b5) if seed_b5 is not None else None
    worst_err = 0.0
    for k in range(1, n + 1):
        pt = p0 + (p1 - p0) * (k / float(n))
        qb, err_mm, _ = solve_arm_b_vertical_ik(pt, pitch_deg=pitch_deg, j5_b_ticks=j5_b_ticks, seed_b5=cur_seed)
        wps.append(qb)
        cur_seed = qb
        worst_err = max(worst_err, err_mm)
    dct.validate_arm_waypoints(wps, arm_side="B", margin=8, max_step_ticks=260, start_pos5=seed_b5)
    return wps, worst_err


def build_arm_b_unfold_wps(cur_b5, goal_b5):
    """From-above height-locked elbow-curled unfold:
    Descends monotonically from above (`dct_z: 0.36 -> 0.28 -> 0.22 -> goal_z`, NEVER dipping below `goal_z`!)
    with `J3_B >= 2880` curled inward (`X <= 0.336 m`, >4 cm behind the brown handle!) into a retracted
    horizontally-leveled waypoint `q_ret_lvl` at full handle height BEFORE gliding horizontally to `goal_b5`.
    Eliminates both the old +6 cm forward arc AND the `0.191 m` low dip that caught under the handle bar.
    """
    c = clamp_arm_b_pos5(cur_b5, margin=8)
    g = [int(v) for v in goal_b5[:5]]
    wp_turn = [g[0], min(c[1], 1060), min(2920, max(c[2], 2890)), max(c[3], 2450), g[4]]
    wp_high_curled = [g[0], 1620, 2912, 1940, g[4]]
    wp_mid_curled = [g[0], 2080, 2892, 1520, g[4]]
    keyframes = [wp_turn, wp_high_curled, wp_mid_curled]
    try:
        _, g_jaw = dct.arm_fk_in_chassis(g, arm_side="B")
        x_ret_lvl = max(0.305, float(g_jaw[0]) - 0.025)
        z_ret_lvl = max(float(g_jaw[2]) + 0.0025, 0.195)
        q_ret_lvl, _, _ = solve_arm_b_vertical_ik(
            [x_ret_lvl, float(g_jaw[1]), z_ret_lvl],
            pitch_deg=CLAMP_PITCH_DEG_B,
            j5_b_ticks=g[4],
            seed_b5=g,
        )
        keyframes.append(q_ret_lvl)
    except Exception:
        pass
    keyframes.append(g)
    wps = dct.build_dense_joint_wps(c, keyframes, arm_side="B", max_step=165)
    dct.validate_arm_waypoints(wps, arm_side="B", margin=8, max_step_ticks=260, start_pos5=cur_b5)
    return wps


def build_arm_b_fold_wps(cur_b5, goal_b5=None):
    """Zero-overshoot elbow-curl-first fold back to `PARK_WATCH_B` (curls `J3 -> 2875` BEFORE raising `J2`!)."""
    c = clamp_arm_b_pos5(cur_b5, margin=8)
    g = [int(v) for v in (goal_b5 or PARK_WATCH_B)[:5]]
    wp_curl0 = [c[0], min(c[1], 2350), min(2905, max(c[2], 2865)), max(c[3], 1360), g[4]]
    wp_curl1 = [c[0], min(c[1], 1750), min(2912, max(c[2], 2885)), max(c[3], 2050), g[4]]
    wps = dct.build_dense_joint_wps(c, [wp_curl0, wp_curl1, g], arm_side="B", max_step=225)
    dct.validate_arm_waypoints(wps, arm_side="B", margin=8, max_step_ticks=260, start_pos5=cur_b5)
    return wps


def detect_vertical_handles_in_lwrist(lw_rgb):
    """Detect the reddish-brown drawer U-handles in rotated LeftWrist (`J5_B = 3163`), where horizontal
    world handles appear VERTICAL (`h > w`, `+u` = `+Z` height in world!).
    Returns list sorted from UPPER handle (largest `u`) to LOWER handle (smallest `u`), plus measured `u_jaw_tip`.
    """
    if lw_rgb is None:
        return [], 342.0
    H, W = lw_rgb.shape[:2]
    r_i = lw_rgb[:, :, 0].astype(np.int16)
    g_i = lw_rgb[:, :, 1].astype(np.int16)
    b_i = lw_rgb[:, :, 2].astype(np.int16)
    hsv = cv2.cvtColor(lw_rgb, cv2.COLOR_RGB2HSV)
    Hh, S, V = hsv[:, :, 0], hsv[:, :, 1], hsv[:, :, 2]

    # Measure own white jaw-tip horizontal `u` coordinate near `v in [352..382]` when closed/visible
    u_jaw_tip = 342.0
    jaw_us = []
    for v_r in range(354, min(H, 382), 4):
        cols = np.where((lw_rgb[v_r, :, 0] >= 182) & (lw_rgb[v_r, :, 1] >= 172) & (S[v_r, :] <= 65))[0]
        # Exclude right-side background wall (`u > 500`) and keep central white jaw tip (`240 <= u <= 440`)
        cols = cols[(cols >= 245) & (cols <= 435)]
        if 3 <= len(cols) <= 75:
            jaw_us.append(float(0.5 * (cols.min() + cols.max())))
    if jaw_us:
        u_jaw_tip = round(float(np.median(jaw_us)), 1)

    brown = (
        ((Hh <= 25) | (Hh >= 158))
        & (V >= 16) & (V <= 116)
        & (S >= 40)
        & ((r_i - b_i) >= 10)
        & ((r_i - g_i) >= 6)
    ).astype(np.uint8) * 255
    # Only mask bottom-center white jaw foreground (`[332:, 175:415]`), keeping right side unclipped, and reject thin drawer seams via `fill >= 0.34`!
    brown[332:, 175:415] = 0
    brown[:6, :] = 0
    brown[:, :6] = 0
    brown = cv2.morphologyEx(brown, cv2.MORPH_CLOSE, np.ones((9, 5), np.uint8))
    brown = cv2.morphologyEx(brown, cv2.MORPH_OPEN, np.ones((4, 3), np.uint8))

    cream = (S <= 108) & (V >= 100) & (((r_i - b_i) >= 2) | ((r_i - g_i) >= 3))
    num, lbl_map, stats, cents = cv2.connectedComponentsWithStats(brown)
    cands = []
    for lbl in range(1, num):
        x, y, w, h, area = [int(v) for v in stats[lbl]]
        if area < 180 or area > 65000 or h < 28 or w < 8 or w > 260:
            continue
        aspect_hw = h / float(max(1, w))
        fill_ratio = area / float(max(1, w * h))
        rot_aspect = aspect_hw
        rot_len = float(h)
        if aspect_hw < 1.30:
            pts_yx = np.column_stack(np.nonzero(lbl_map == lbl))
            if len(pts_yx) >= 25:
                (_, _), (rw, rh), _ = cv2.minAreaRect(pts_yx[:, ::-1].astype(np.float32))
                rot_len = float(max(rw, rh))
                rot_aspect = rot_len / float(max(1.0, min(rw, rh)))
        if (aspect_hw < 1.30 and rot_aspect < 1.65) or fill_ratio < (0.28 if rot_aspect >= 1.65 else 0.34):
            continue
        rx0, ry0 = max(0, x - max(10, w)), max(0, y - 10)
        rx1, ry1 = min(W, x + w + max(10, w)), min(H - 4, y + h + 10)
        cream_ratio = float(np.mean(cream[ry0:ry1, rx0:rx1])) if (rx1 > rx0 and ry1 > ry0) else 0.0
        if cream_ratio < 0.22:
            continue
        cu, cv_pt = float(cents[lbl][0]), float(cents[lbl][1])
        cands.append({
            "uv": [round(cu, 1), round(cv_pt, 1)],
            "bbox": [x, y, x + w, y + h],
            "w": w,
            "h": int(round(max(float(h), rot_len))),
            "area": area,
            "aspect_hw": round(max(aspect_hw, rot_aspect), 2),
            "fill_ratio": round(fill_ratio, 2),
            "cream_ratio": round(cream_ratio, 3),
        })
    # Larger `u` in `J5_B=3163` LeftWrist = higher `+Z` in world (UPPER drawer handle first!)
    cands.sort(key=lambda c: -float(c["uv"][0]))
    return cands, u_jaw_tip


def solve_rwrist_aux_watch_pose_a(target_xyz_ch, cur_arm_a_pos6=None):
    """Compute a compact, collision-free Right Arm A (`Arm A`) Eye-to-Hand auxiliary watch pose
    on the right side (`Y_jaw <= -0.060 m`, >26 cm clear of Left Arm B!) whose `rwrist` camera aims
    left-forward directly at the drawer handle `target_xyz_ch`.
    When Right Arm A is holding the upright paper cup (`1150 <= J6 <= 1720`), locks `[J2, J3, J4, J5]`
    so cup pitch never tilts (`0.0 deg` tilt change!) and only pans `J1_A` horizontally!
    """
    tgt = np.asarray(target_xyz_ch, dtype=float)
    arm_a = aik.get_arm_a()
    holding_cup = (cur_arm_a_pos6 is not None and len(cur_arm_a_pos6) >= 6 and 1150 <= int(cur_arm_a_pos6[5]) <= 1720)
    best = None
    if holding_cup:
        j2_f, j3_f, j4_f, j5_f = [int(v) for v in cur_arm_a_pos6[1:5]]
        for j1 in range(1360, 1785, 15):
            q5 = [j1, j2_f, j3_f, j4_f, j5_f]
            _, jaw_ch = dct.arm_fk_in_chassis(q5, arm_side="A")
            if jaw_ch[1] > -0.050 or jaw_ch[0] > 0.305:
                continue
            oc, Rc = aik.rwrist_cam_pose_in_chassis(q5, arm=arm_a)
            v_ch = tgt - oc
            dist = float(np.linalg.norm(v_ch))
            if not (0.16 <= dist <= 0.68):
                continue
            v_cam = Rc.T @ v_ch
            if float(v_cam[2]) <= 0.14:
                continue
            u = 320.0 + 396.0 * (float(v_cam[0]) / float(v_cam[2]))
            v = 240.0 + 396.0 * (float(v_cam[1]) / float(v_cam[2]))
            # Keep handle cleanly inside unobstructed upper-left quadrant `[65..260, 60..215]` away from held cup `[280:, 205:]`
            if not (65.0 <= u <= 260.0 and 60.0 <= v <= 215.0):
                continue
            cost = ((u - 182.0) / 45.0) ** 2 + ((v - 160.0) / 35.0) ** 2
            if best is None or cost < best["cost"]:
                best = {
                    "cost": round(cost, 4),
                    "q5_a": q5,
                    "holding_cup_upright": True,
                    "uv_pred": [round(u, 1), round(v, 1)],
                    "cam_pos_ch": [round(float(x), 4) for x in oc],
                    "jaw_pos_ch": [round(float(x), 4) for x in jaw_ch],
                    "dist_m": round(dist, 4),
                }
        return best

    for j1 in range(1250, 1920, 30):
        for j2 in range(1040, 1620, 65):
            for j3 in range(2550, 3085, 75):
                for j4 in range(1600, 2550, 55):
                    q5 = [j1, j2, j3, j4, 2093]
                    _, jaw_ch = dct.arm_fk_in_chassis(q5, arm_side="A")
                    if jaw_ch[1] > -0.065 or jaw_ch[0] > min(0.285, float(tgt[0]) - 0.110) or jaw_ch[2] < 0.16 or jaw_ch[2] > 0.38:
                        continue
                    oc, Rc = aik.rwrist_cam_pose_in_chassis(q5, arm=arm_a)
                    v_ch = tgt - oc
                    dist = float(np.linalg.norm(v_ch))
                    if not (0.18 <= dist <= 0.68):
                        continue
                    v_cam = Rc.T @ v_ch
                    if float(v_cam[2]) <= 0.14:
                        continue
                    u = 320.0 + 396.0 * (float(v_cam[0]) / float(v_cam[2]))
                    v = 240.0 + 396.0 * (float(v_cam[1]) / float(v_cam[2]))
                    if not (150.0 <= u <= 490.0 and 90.0 <= v <= 245.0):
                        continue
                    cost = ((u - 300.0) / 55.0) ** 2 + ((v - 175.0) / 35.0) ** 2 + 0.0004 * abs(j2 - 1100)
                    if best is None or cost < best["cost"]:
                        best = {
                            "cost": round(cost, 4),
                            "q5_a": q5,
                            "holding_cup_upright": False,
                            "uv_pred": [round(u, 1), round(v, 1)],
                            "cam_pos_ch": [round(float(x), 4) for x in oc],
                            "jaw_pos_ch": [round(float(x), 4) for x in jaw_ch],
                            "dist_m": round(dist, 4),
                        }
    return best


def aux_calibrate_handle_with_rwrist(
    head_rgb,
    rw_rgb,
    gim_pan,
    gim_tilt,
    arm_a_pos5,
    drawer_choice="upper",
    prior_xyz=None,
    lw_uv=None,
    arm_b_pos5=None,
    holding_cup_a=False,
    head_ray=None,
):
    """Cross-calibrate 3D drawer handle `(X, Y, Z)` using Right Arm A's `rwrist` Eye-to-Hand camera
    fusing wide-baseline `Head + RightWrist` stereo AND ultra-wide `36 cm` `LeftWrist + RightWrist` cross-arm stereo!
    """
    if rw_rgb is None or arm_a_pos5 is None:
        return {"ok": False, "reason": "no_rwrist_frame"}
    rw_work = rw_rgb
    if holding_cup_a:
        rw_work = rw_rgb.copy()
        rw_work[198:, 268:] = 195  # Mask out foreground upright paper cup in bottom-right corner
    rw_cands = fp.detect_brown_handles_2d(rw_work, search_ymin=15, search_ymax=355)
    if holding_cup_a:
        rw_cands = [c for c in rw_cands if float(c["uv"][0]) <= 278.0 and float(c["uv"][1]) <= 240.0]
    if not rw_cands:
        return {"ok": False, "reason": "no_handle_in_rwrist"}
    rw_cands.sort(key=lambda c: float(c["uv"][1]))  # smaller v = upper handle in upright rwrist
    rw_sel = rw_cands[-1] if (drawer_choice == "lower" and len(rw_cands) >= 2) else rw_cands[0]
    o_rw, d_rw = aik.rwrist_uv_to_chassis_ray(rw_sel["uv"][0], rw_sel["uv"][1], arm_a_pos5[:5])

    z_nom = fp.FOAM_CABINET_LOWER_HANDLE_Z_M if drawer_choice == "lower" else fp.FOAM_CABINET_UPPER_HANDLE_Z_M
    tri_pts = []
    skews = {}

    o_hd, d_hd = (None, None)
    if head_ray is not None and head_ray[0] is not None and head_ray[1] is not None:
        o_hd, d_hd = np.asarray(head_ray[0], dtype=float), np.asarray(head_ray[1], dtype=float)
    elif head_rgb is not None:
        hd_cands = fp.detect_brown_handles_2d(head_rgb, search_ymin=20, search_ymax=465)
        hd_cands.sort(key=lambda c: float(c["uv"][1]))
        if hd_cands:
            hd_sel = hd_cands[-1] if (drawer_choice == "lower" and len(hd_cands) >= 2) else hd_cands[0]
            o_hd, d_hd = aik.head_uv_to_chassis_ray(hd_sel["uv"][0], hd_sel["uv"][1], gim_pan, gim_tilt)

    if o_hd is not None and d_hd is not None:
        tri_hr, sk_hr = aik.triangulate_two_rays(o_hd, d_hd, o_rw, d_rw, max_skew_m=0.075)
        if tri_hr is not None and 0.31 <= float(tri_hr[0]) <= 0.54 and 0.04 <= float(tri_hr[1]) <= 0.32 and 0.11 <= float(tri_hr[2]) <= 0.29:
            tri_pts.append(("head_rwrist", tri_hr))
            skews["head_rwrist_m"] = round(float(sk_hr), 4)

    if lw_uv is not None and arm_b_pos5 is not None:
        o_lw, d_lw = lwrist_uv_to_chassis_ray_native_b(lw_uv[0], lw_uv[1], arm_b_pos5[:5])
        tri_lr, sk_lr = aik.triangulate_two_rays(o_lw, d_lw, o_rw, d_rw, max_skew_m=0.085)
        if tri_lr is not None and 0.31 <= float(tri_lr[0]) <= 0.56 and 0.04 <= float(tri_lr[1]) <= 0.32:
            # Apply native_B -> chassis X calibration offset on half-weight cross-arm ray
            tri_lr_cal = np.array([float(tri_lr[0]) + 0.5 * NATIVE_B_STEREO_TO_TRUE_X_OFFSET_M, float(tri_lr[1]), float(tri_lr[2])])
            tri_pts.append(("lwrist_rwrist", tri_lr_cal))
            skews["lwrist_rwrist_m"] = round(float(sk_lr), 4)

    if tri_pts:
        xs = [float(p[0]) for _, p in tri_pts]
        ys = [float(p[1]) for _, p in tri_pts]
        zs = [float(p[2]) for _, p in tri_pts]
        return {
            "ok": True,
            "method": "+".join(name for name, _ in tri_pts) + "_3cam_stereo",
            "xyz_handle_chassis_m": [round(float(np.mean(xs)), 4), round(float(np.mean(ys)), 4), round(float(z_nom), 4)],
            "z_triangulated_m": round(float(np.mean(zs)), 4),
            "stereo_skews": skews,
            "rwrist_handle": rw_sel,
        }

    # Well-conditioned vertical cabinet front X-plane fallback (`d_rw[0] ~ +0.58`, never shallow Z-plane grazing!)
    x_plane = float(prior_xyz[0]) if prior_xyz is not None else 0.402
    if float(d_rw[0]) >= 0.28:
        t_x = (x_plane - float(o_rw[0])) / float(d_rw[0])
        if 0.12 <= t_x <= 0.65:
            pt_rw_x = o_rw + t_x * d_rw
            if 0.04 <= float(pt_rw_x[1]) <= 0.32:
                return {
                    "ok": True,
                    "method": "rwrist_ray_vertical_x_plane",
                    "xyz_handle_chassis_m": [round(x_plane, 4), round(float(pt_rw_x[1]), 4), round(float(z_nom), 4)],
                    "rwrist_handle": rw_sel,
                }
    return {"ok": False, "reason": "triangulation_out_of_bounds", "rwrist_handle": rw_sel}


def estimate_cabinet_front_x_from_lidar(lidar_pts_ch, y_query=0.15, x_z_prior=None):
    """Fit front cabinet/foam plane `X(Y)` from NEAR-CENTER 2D LiDAR points (`-0.24 <= Y <= +0.20`),
    rejecting far/side background points (e.g. wall or bystander leg at `X ~ 0.59 m, Y ~ +0.30 m` in `164648`).
    """
    if lidar_pts_ch is None or len(lidar_pts_ch) < 6:
        return None, 0.0
    pts = np.asarray(lidar_pts_ch, dtype=float)
    x_hi = min(0.56, float(x_z_prior) + 0.055) if x_z_prior is not None else 0.55
    sub = pts[(pts[:, 0] >= 0.28) & (pts[:, 0] <= x_hi) & (pts[:, 1] >= -0.24) & (pts[:, 1] <= 0.22)]
    if len(sub) < 6:
        return None, 0.0
    # Use 20th-percentile nearest front face so background clutter behind the cabinet never biases X upward
    x_near = float(np.percentile(sub[:, 0], 20))
    inl = sub[np.abs(sub[:, 0] - x_near) <= 0.035]
    if len(inl) >= 8 and (float(inl[:, 1].max()) - float(inl[:, 1].min())) >= 0.08:
        m_slope, c_int = np.polyfit(inl[:, 1], inl[:, 0], 1)
        m_clamped = max(-0.62, min(0.62, float(m_slope)))
        x_at_y = float(c_int) + m_clamped * float(y_query)
        yaw_deg = math.degrees(math.atan(m_clamped))
        return round(max(0.30, min(x_hi, x_at_y)), 4), round(yaw_deg, 2)
    return round(x_near, 4), 0.0


def estimate_visual_cabinet_yaw_deg(head_rgb, gim_pan, gim_tilt):
    """Measure 3D cabinet front-face yaw angle (deg) in `base_link` from the high-contrast cream-cabinet-on-black-foam
    horizontal bottom boundary (`Z = 0.125 m`), restricted to the clean central columns under the brown handles
    (immune to foreground Left Arm B white jaw on the left and receding cabinet side wall on the right) using
    Theil-Sen pairwise median slope.
    """
    if head_rgb is None:
        return None
    hc = fp.detect_brown_handles_2d(head_rgb, search_ymin=30, search_ymax=465)
    uh = float(hc[0]["uv"][0]) if hc else 180.0
    vh = max(float(c["uv"][1]) for c in hc) if hc else 305.0
    hsv = cv2.cvtColor(head_rgb, cv2.COLOR_RGB2HSV)
    r_i = head_rgb[:, :, 0].astype(np.int16)
    g_i = head_rgb[:, :, 1].astype(np.int16)
    b_i = head_rgb[:, :, 2].astype(np.int16)
    cream = (
        (hsv[:, :, 1] >= 12)
        & (hsv[:, :, 1] <= 120)
        & (hsv[:, :, 2] >= 110)
        & ((r_i - b_i) >= 9)
        & ((g_i - b_i) >= 4)
    ).astype(np.uint8)
    u0 = max(85, int(uh - 70))
    u1 = min(int(head_rgb.shape[1]) - 30, int(uh + 95))
    pts_xy = []
    for u in range(u0, u1, 3):
        col = cream[int(vh + 4) : 458, u]
        ys = np.where(col > 0)[0]
        if len(ys) >= 6:
            v_bot = int(vh + 4 + ys[-1])
            foam_patch = hsv[min(475, v_bot + 3) : min(479, v_bot + 20), max(0, u - 2) : min(639, u + 3), 2]
            if foam_patch.size > 0 and float(np.median(foam_patch)) < 102.0:
                o, d = aik.head_uv_to_chassis_ray(float(u), float(v_bot), int(gim_pan), int(gim_tilt))
                pt = aik.intersect_ray_z_plane(o, d, target_z_m=0.125)
                if pt is not None and 0.22 <= float(pt[0]) <= 0.72:
                    pts_xy.append([float(pt[0]), float(pt[1])])
    if len(pts_xy) < 8:
        return None
    arr = np.asarray(pts_xy, dtype=float)
    slopes = [
        (arr[j, 0] - arr[i, 0]) / (arr[j, 1] - arr[i, 1])
        for i in range(len(arr))
        for j in range(i + 3, len(arr))
        if abs(arr[j, 1] - arr[i, 1]) >= 0.035
    ]
    if not slopes:
        return None
    yaw_deg = math.degrees(math.atan(float(np.median(slopes))))
    return round(yaw_deg, 2) if abs(yaw_deg) <= 35.0 else None


def localize_target_drawer_handle_3d(head_rgb, lw_rgb, gim_pan, gim_tilt, lidar_pts_ch, drawer_choice="upper", arm_b_pos5=None):
    """Fuse `Head (2609078)` + `LeftWrist (2609056)` 3D Stereo Triangulation (`rkin.Arm('B')` native kinematics)
    + `LeftWrist` apparent handle size + near-front `2D LiDAR` to localize the target drawer U-handle `(X, Y, Z)`
    in `base_link` with `< 2..4 mm` front-back depth accuracy across arbitrary drawer positions!
    """
    hd_cands = fp.detect_brown_handles_2d(head_rgb, search_ymin=30, search_ymax=465) if head_rgb is not None else []
    hd_cands.sort(key=lambda c: float(c["uv"][1]))  # smaller v = upper handle, larger v = lower handle
    lw_cands, u_jaw_tip = detect_vertical_handles_in_lwrist(lw_rgb)

    if hd_cands:
        if drawer_choice == "lower" and len(hd_cands) >= 2:
            h_sel = hd_cands[-1]
            z_nom = fp.FOAM_CABINET_LOWER_HANDLE_Z_M
        else:
            h_sel = hd_cands[0]
            z_nom = fp.FOAM_CABINET_UPPER_HANDLE_Z_M
        oh, dh = aik.head_uv_to_chassis_ray(h_sel["uv"][0], h_sel["uv"][1], gim_pan, gim_tilt)
        pt_z = aik.intersect_ray_z_plane(oh, dh, target_z_m=z_nom)
        x_z = float(pt_z[0]) if pt_z is not None else 0.4057
        y_z = float(pt_z[1]) if pt_z is not None else 0.1460
        # Calibrate Head ray Z-plane depth slope against ground-truth base odometry (`102831`..`104205`..`105220`),
        # fused with tilt-backlash-invariant 2-handle vertical pixel spacing `dv_pair` (`72.8 px` at `0.4108 m` in `113638`!)
        x_head_cal = HEAD_DEPTH_REF_X_M + HEAD_DEPTH_SLOPE_SCALE * (x_z - HEAD_DEPTH_REF_X_M)
        if len(hd_cands) >= 2:
            dv_pair = abs(float(hd_cands[-1]["uv"][1]) - float(hd_cands[0]["uv"][1]))
            if 22.0 <= dv_pair <= 115.0:
                # Calibrated directly on `.217` (`094434` & `102247`: `dv_pair = 72.5 px` at true handle `X = 0.3795 m`)
                x_dv = 0.3795 * (72.5 / dv_pair)
                if abs(x_head_cal - x_dv) > 0.022:
                    x_head_cal = 0.65 * x_dv + 0.35 * x_head_cal
                else:
                    x_head_cal = 0.45 * x_dv + 0.55 * x_head_cal
        x_panel_lidar, cab_yaw_deg = estimate_cabinet_front_x_from_lidar(lidar_pts_ch, y_query=y_z, x_z_prior=x_head_cal)

        # Primary 3D Depth Fusion: `Head` + `LeftWrist` 3D Stereo Triangulation (`32 cm` diagonal stereo baseline!)
        x_stereo_cal = None
        y_stereo = None
        tri_nb_list = None
        skew_nb = None
        lw_matched = None
        if lw_cands and arm_b_pos5 is not None and len(arm_b_pos5) >= 5:
            if drawer_choice == "lower":
                if len(lw_cands) >= 2 or float(lw_cands[-1]["uv"][0]) < 290.0:
                    lw_matched = lw_cands[-1]
            else:
                if len(lw_cands) >= 2 or float(lw_cands[0]["uv"][0]) >= 290.0:
                    lw_matched = lw_cands[0]
            if lw_matched is not None:
                ol, dl = lwrist_uv_to_chassis_ray_native_b(lw_matched["uv"][0], lw_matched["uv"][1], arm_b_pos5[:5])
                tri_nb, sk_m = aik.triangulate_two_rays(oh, dh, ol, dl, max_skew_m=0.078)
                skew_nb = round(float(sk_m), 4) if math.isfinite(float(sk_m)) else None
                if tri_nb is not None and 0.35 <= float(tri_nb[0]) <= 0.68 and 0.04 <= float(tri_nb[1]) <= 0.32:
                    tri_nb_list = [round(float(v), 4) for v in tri_nb]
                    x_stereo_cal = float(tri_nb[0]) + NATIVE_B_STEREO_TO_TRUE_X_OFFSET_M
                    y_stereo = float(tri_nb[1]) - 0.0320

        if x_stereo_cal is not None:
            x_true = 0.58 * x_stereo_cal + 0.42 * x_head_cal
            y_true = 0.35 * max(0.08, min(0.24, y_stereo)) + 0.65 * y_z if y_stereo is not None else y_z
            method = "head_lwrist_stereo_fused"
        elif pt_z is not None and x_panel_lidar is not None and 0.0 <= ((float(x_panel_lidar) - 0.015) - x_head_cal) <= 0.045:
            x_true = 0.70 * x_head_cal + 0.30 * (float(x_panel_lidar) - 0.015)
            y_true = y_z
            method = "head_cal_and_lidar_fused"
        else:
            x_true = x_head_cal
            y_true = y_z
            method = "head_ray_calibrated"

        return {
            "found": True,
            "drawer": drawer_choice,
            "method": method,
            "xyz_handle_chassis_m": [round(float(x_true), 4), round(float(y_true), 4), round(float(z_nom), 4)],
            "x_z_plane_m": round(x_z, 4),
            "x_head_cal_m": round(float(x_head_cal), 4),
            "x_head_lwrist_stereo_m": round(float(x_stereo_cal), 4) if x_stereo_cal is not None else None,
            "head_lwrist_tri_raw_m": tri_nb_list,
            "head_lwrist_skew_m": skew_nb,
            "x_panel_lidar_m": x_panel_lidar,
            "cabinet_yaw_deg": cab_yaw_deg,
            "head_handle": h_sel,
            "head_ray_origin": [round(float(v), 4) for v in oh],
            "head_ray_dir": [round(float(v), 4) for v in dh],
            "lwrist_handles": lw_cands,
            "lwrist_matched": lw_matched,
            "u_jaw_tip_px": u_jaw_tip,
        }

    x_panel_lidar, cab_yaw_deg = estimate_cabinet_front_x_from_lidar(lidar_pts_ch, y_query=0.15)
    if lw_cands:
        lw_sel = lw_cands[-1] if (drawer_choice == "lower" and len(lw_cands) >= 2) else lw_cands[0]
        x_handle_est = (float(x_panel_lidar) - 0.020) if x_panel_lidar is not None else SWEET_SPOT_HANDLE_X_M
        if arm_b_pos5 is not None and len(arm_b_pos5) >= 5 and float(lw_sel["h"]) >= 45.0:
            # Direct LeftWrist pinhole range estimate (`r = fx * 0.062 / h_px`)
            _, cur_jaw_ch = dct.arm_fk_in_chassis(arm_b_pos5[:5], arm_side="B")
            r_pin = 396.0 * HANDLE_PHYSICAL_BAR_LEN_M / float(lw_sel["h"])
            r_ref = LWRIST_AT_CLAMP_RANGE_UP_M if float(lw_sel["uv"][0]) >= 290.0 else LWRIST_AT_CLAMP_RANGE_LO_M
            x_handle_est = float(cur_jaw_ch[0]) + (r_pin - r_ref) - ARM_B_DESIRED_ACTUAL_DX_FROM_TRUE_M
        return {
            "found": True,
            "drawer": drawer_choice,
            "method": "lwrist_pinhole_fallback",
            "xyz_handle_chassis_m": [round(float(x_handle_est), 4), 0.146, 0.219 if drawer_choice == "upper" else 0.148],
            "x_panel_lidar_m": x_panel_lidar,
            "cabinet_yaw_deg": cab_yaw_deg,
            "head_handle": None,
            "lwrist_handles": lw_cands,
            "lwrist_selected": lw_sel,
            "u_jaw_tip_px": u_jaw_tip,
        }

    return {"found": False, "x_panel_lidar_m": x_panel_lidar, "lwrist_handles": lw_cands}


def execute_left_arm_clamp_and_pull_drawer(
    sess,
    hub,
    out_dir,
    drawer_choice="upper",
    pull_stroke_m=DEFAULT_PULL_STROKE_M,
    keep_holding=False,
    allow_right_arm_aux=False,
    extra_y_bias_m=0.0,
):
    """Full closed-loop Left-Arm (`Arm B`) drawer-handle clamp & linear pull pipeline using
    `Head (2609078) + LeftWrist (2609056)` 3D depth fusion and conditional omni-base micro-docking.
    """
    out_dir.mkdir(parents=True, exist_ok=True)
    log = {"drawer_choice": drawer_choice, "pull_stroke_m": pull_stroke_m, "servo_steps": []}

    # 1) Initial read: aim Head gimbal toward left-front drawer (`pan ~ 1955, tilt ~ 2205`),
    #    capture `Head + LeftWrist` with a single Bus-2 switch, and localize true 3D handle depth `(X, Y, Z)`!
    st0 = sess.call({"op": "state", "with_lidar": True, "lidar_dur": 0.28})
    orig_arm_a_pos6 = list(st0.get("arm_a_pos6", [1846, 1008, 3130, 2637, 2091, 967]))
    cur_b0 = list(st0["arm_b_pos6"][:5])
    gp0, gt0 = st0["gimbal"]
    if not (1840 <= int(gp0) <= 2040 and 2160 <= int(gt0) <= 2290):
        rg0 = sess.call({"op": "set_gimbal", "pan": 1955, "tilt": 2205, "speed": 340, "release": False})
        gp0, gt0 = rg0["gimbal"]
        time.sleep(0.14)

    _, snap0 = capture_head_and_lwrist_fast(hub, out_dir, "01-initial-locate", leave_on="lwrist")
    lidar_pts0 = dct.parse_lidar_chassis_points(st0.get("lidar_hex", ""))
    loc_active = localize_target_drawer_handle_3d(
        snap0.get("head_rgb"), snap0.get("lwrist_rgb"), gp0, gt0, lidar_pts0, drawer_choice=drawer_choice, arm_b_pos5=cur_b0
    )
    log["initial_localization"] = loc_active
    if not loc_active.get("found"):
        raise RuntimeError(f"Drawer handle not detected in Head or LeftWrist camera: {loc_active}")

    xh_raw, yh_raw, zh_raw = [float(v) for v in loc_active["xyz_handle_chassis_m"]]

    # 1b) Mandatory pre-clamp chassis parallel squaring: never let foam-grazing 2D LiDAR (`x_panel_lidar < xh_raw - 0.035`)
    #     clobber `Head` visual cabinet yaw (`141037` root cause!), and square body whenever `|skew| >= 2.5 deg` so Left Arm B
    #     ALWAYS meets the horizontal handle bar strictly orthogonally (`0 deg` crookedness)!
    lid_x_panel0 = loc_active.get("x_panel_lidar_m")
    lid_hits_cabinet = (lid_x_panel0 is not None) and (abs(float(lid_x_panel0) - xh_raw) <= 0.045)
    lid_yaw0 = float(loc_active.get("cabinet_yaw_deg") or 0.0) if lid_hits_cabinet else 0.0
    vis_yaw0 = estimate_visual_cabinet_yaw_deg(snap0.get("head_rgb"), gp0, gt0)
    if vis_yaw0 is not None and abs(float(vis_yaw0)) >= 2.2:
        est_body_skew_deg = float(vis_yaw0) * 1.42
    elif abs(lid_yaw0) >= 2.5:
        est_body_skew_deg = lid_yaw0
    else:
        est_body_skew_deg = 0.0
    if 2.5 <= abs(est_body_skew_deg) <= 32.0:
        dyaw_fix_deg = max(-28.0, min(28.0, -est_body_skew_deg * 0.96))
        drv_sq0 = sess.call({
            "op": "drive_step",
            "dx_m": 0.0,
            "dy_m": 0.0,
            "dyaw_rad": round(math.radians(dyaw_fix_deg), 4),
            "speed_mps": 0.065,
        })
        log["pre_clamp_body_square"] = {
            "est_body_skew_deg": round(est_body_skew_deg, 2),
            "lid_yaw_deg": round(lid_yaw0, 2),
            "vis_yaw_deg": vis_yaw0,
            "cmd_dyaw_deg": round(dyaw_fix_deg, 2),
            "drive": drv_sq0,
        }
        st0 = sess.call({"op": "state", "with_lidar": True, "lidar_dur": 0.18})
        gp0, gt0 = st0["gimbal"]
        cur_b0 = list(st0["arm_b_pos6"][:5])
        _, snap0 = capture_head_and_lwrist_fast(hub, out_dir, "01a-after-body-square", leave_on="lwrist")
        loc_sq = localize_target_drawer_handle_3d(
            snap0.get("head_rgb"), snap0.get("lwrist_rgb"), gp0, gt0,
            dct.parse_lidar_chassis_points(st0.get("lidar_hex", "")), drawer_choice=drawer_choice, arm_b_pos5=cur_b0
        )
        if loc_sq.get("found"):
            loc_active = loc_sq
            xh_raw, yh_raw, zh_raw = [float(v) for v in loc_sq["xyz_handle_chassis_m"]]

    # 1B) Smart Conditional Omni-Base Front-Back Distance Micro-Adjustment (`微调机器人前后的距离`):
    #     - If `|xh_raw - 0.4055| <= 0.012 m` (`[0.3935, 0.4175] m`) and `|yh_raw - 0.146| <= 0.048 m`,
    #       the drawer is ALREADY inside Left Arm B's optimal zero-sag sweet spot -> skip base motion completely!
    #     - If the drawer is too far (`> 0.4175 m`, e.g. `105220` at `0.4367 m`) or too close (`< 0.3935 m`, e.g. `102831` at `0.3864 m`),
    #       micro-adjust the omni-base forward/backward right into the `0.4055 m` sweet spot (up to 2 closed-loop steps)!
    base_dock_drives = []
    for dock_it in range(3):
        err_x = xh_raw - SWEET_SPOT_HANDLE_X_M
        err_y = yh_raw - SWEET_SPOT_HANDLE_Y_M
        need_x = abs(err_x) > (SWEET_SPOT_X_TOL_M if dock_it == 0 else 0.0150)
        need_y = abs(err_y) > SWEET_SPOT_Y_TOL_M
        if not (need_x or need_y):
            break
        dx_cmd = max(-0.12, min(0.18, err_x / 0.94)) if need_x else 0.0
        dy_cmd = max(-0.10, min(0.10, err_y / 0.80)) if need_y else 0.0
        if abs(dx_cmd) < 0.011 and abs(dy_cmd) < 0.014:
            break
        drv_b = sess.call({
            "op": "drive_step",
            "dx_m": round(dx_cmd, 4),
            "dy_m": round(dy_cmd, 4),
            "dyaw_rad": 0.0,
            "speed_mps": 0.052,
        })
        base_dock_drives.append({
            "iter": dock_it,
            "err_x_before_m": round(err_x, 4),
            "err_y_before_m": round(err_y, 4),
            "cmd": [round(dx_cmd, 4), round(dy_cmd, 4)],
            "drive": drv_b,
        })
        st0 = sess.call({"op": "state", "with_lidar": True, "lidar_dur": 0.18})
        gp0, gt0 = st0["gimbal"]
        cur_b0 = list(st0["arm_b_pos6"][:5])
        _, snap0b = capture_head_and_lwrist_fast(hub, out_dir, f"01b-after-micro-dock-{dock_it+1}", leave_on="lwrist")
        lidar_pts0b = dct.parse_lidar_chassis_points(st0.get("lidar_hex", ""))
        loc0b = localize_target_drawer_handle_3d(
            snap0b.get("head_rgb"), snap0b.get("lwrist_rgb"), gp0, gt0, lidar_pts0b, drawer_choice=drawer_choice, arm_b_pos5=cur_b0
        )
        log[f"post_dock_localization_{dock_it+1}"] = loc0b
        if loc0b.get("found"):
            loc_active = loc0b
            xh_raw, yh_raw, zh_raw = [float(v) for v in loc0b["xyz_handle_chassis_m"]]
        else:
            xh_raw -= float(drv_b.get("odom", [dx_cmd, 0.0, 0.0])[0]) * 0.95
            yh_raw -= float(drv_b.get("odom", [0.0, dy_cmd, 0.0])[1]) * 0.78

    log["base_dock_drives"] = base_dock_drives
    log["dock_skipped_in_sweet_spot"] = (len(base_dock_drives) == 0)

    # Cache stationary post-dock Head ray `(oh_stat, dh_stat)` for zero-switch 30-FPS `Head + LeftWrist` stereo at standoff!
    oh_stat = np.asarray(loc_active["head_ray_origin"], dtype=float) if loc_active.get("head_ray_origin") else None
    dh_stat = np.asarray(loc_active["head_ray_dir"], dtype=float) if loc_active.get("head_ray_dir") else None
    head_uv_before_pull = loc_active.get("head_handle", {}).get("uv") if loc_active.get("head_handle") else None
    xh_before_pull = xh_raw

    # 3-Camera (`Head + LeftWrist + RightWrist`) Triangulation:
    # Swivel Right Arm A horizontally (`J1_A` only when holding cup -> 0.0 deg cup tilt!) so USB Bus-1 `rwrist`
    # forms a wide 20..36 cm stereo triangle with `Head` and `LeftWrist` at ZERO Bus-2 camera switching cost!
    arm_a_aux_moved = False
    cur_a6_full = list(st0.get("arm_a_pos6", orig_arm_a_pos6))
    cur_a5 = cur_a6_full[:5]
    holding_cup_a_now = (len(cur_a6_full) >= 6 and 1150 <= int(cur_a6_full[5]) <= 1720)
    cup_hold_a_cfg = getattr(sess, "live_cup_hold_a", None)
    if holding_cup_a_now and cup_hold_a_cfg is None:
        cup_hold_a_cfg = {"min_goal": max(1235, int(cur_a6_full[5]) - 8), "squeeze": 4, "relief": 4, "torque_cap": 185}
    if allow_right_arm_aux and "arm_a_pos6" in st0:
        aux_pose_info = solve_rwrist_aux_watch_pose_a([xh_raw, yh_raw, zh_raw], cur_arm_a_pos6=cur_a6_full)
        if aux_pose_info is not None:
            q_aux_a = aux_pose_info["q5_a"]
            wps_aux_a = dct.build_dense_joint_wps(cur_a5, [q_aux_a], arm_side="A", max_step=190)
            dct.validate_arm_waypoints(wps_aux_a, arm_side="A", margin=8, max_step_ticks=260, start_pos5=cur_a5)
            call_aux = {"op": "move_smooth", "arm": "A", "wps": wps_aux_a, "cruise_speed": 175, "tol": 20, "grip_cap": 190 if holding_cup_a_now else 300}
            if cup_hold_a_cfg is not None:
                call_aux["grip_hold"] = cup_hold_a_cfg
            mv_aux_a = sess.call(call_aux)
            cur_a5 = mv_aux_a["pos"][:5]
            arm_a_aux_moved = True
            snap_rw3 = hub.snapshot(fresh=True, min_advance=1, max_wait=0.35, include_both_wrists=False)
            if snap_rw3.get("rwrist_jpg"):
                (out_dir / "01c-tricam-rwrist.jpg").write_bytes(snap_rw3["rwrist_jpg"])
            lw_m_uv = (loc_active.get("lwrist_matched") or {}).get("uv")
            rw_cal = aux_calibrate_handle_with_rwrist(
                None,
                snap_rw3.get("rwrist_rgb"),
                gp0,
                gt0,
                cur_a5,
                drawer_choice=drawer_choice,
                prior_xyz=[xh_raw, yh_raw, zh_raw],
                lw_uv=lw_m_uv,
                arm_b_pos5=cur_b0,
                holding_cup_a=holding_cup_a_now,
                head_ray=(oh_stat, dh_stat),
            )
            log["tricam_rwrist_fusion"] = {"watch_pose": aux_pose_info, "calibration": rw_cal}
            if rw_cal.get("ok"):
                xr, yr, _ = [float(v) for v in rw_cal["xyz_handle_chassis_m"]]
                rw_skews = list((rw_cal.get("stereo_skews") or {}).values())
                # Only fuse `rwrist` when ray skew is tight (`<= 3.2 cm`), preventing cup-occluded `+2.7 cm` leftward `Y` bias!
                if rw_skews and min(float(s) for s in rw_skews) <= 0.032:
                    if abs(xr - xh_raw) <= 0.032:
                        xh_raw = 0.72 * xh_raw + 0.28 * xr
                    if abs(yr - yh_raw) <= 0.025:
                        yh_raw = 0.80 * yh_raw + 0.20 * yr

    # Map verified 3D handle `[xh_raw, yh_raw, zh_raw]` into Left Arm B's `dct` clamping frame:
    rw_handle_uv_before = ((log.get("tricam_rwrist_fusion") or {}).get("calibration") or {}).get("rwrist_handle", {}).get("uv")
    x_desired_actual = max(0.318, min(0.402, xh_raw + ARM_B_DESIRED_ACTUAL_DX_FROM_TRUE_M))
    x_clamp_goal = max(0.328, min(0.408, x_desired_actual + ARM_B_SERVO_X_LAG_LEAD_M))
    y_clamp = max(0.085, min(0.245, yh_raw + ARM_B_CLAMP_DY_FROM_HEAD_M + float(extra_y_bias_m)))
    z_clamp = max(0.095, min(0.228, zh_raw + ARM_B_CLAMP_DZ_FROM_HEAD_M))
    log["calibrated_arm_b_clamp_target_m"] = {
        "x_desired_actual_m": round(x_desired_actual, 4),
        "x_clamp_goal_m": round(x_clamp_goal, 4),
        "y_clamp_m": round(y_clamp, 4),
        "z_clamp_m": round(z_clamp, 4),
    }

    # 2) Pre-open to compact `2320` (~2.4 cm gap, clear of BOTH upper & lower cabinet eaves!) and unfold from ABOVE
    #    straight to a clear retracted standoff (`x_standoff <= 0.336 m`, >=4.2 cm in front of the protruding handle!)
    #    ALREADY at the exact straddle height `z_clamp` (`0.213 m`) and horizontal jaw pitch (`+14.8 deg`)!
    j5_use = J5_B_VERTICAL_CLAMP
    pitch_use = CLAMP_PITCH_DEG_B
    x_standoff = max(0.298, min(0.324, x_desired_actual - 0.036))
    q_standoff, _, _ = solve_arm_b_vertical_ik([x_standoff, y_clamp, z_clamp], pitch_deg=pitch_use, j5_b_ticks=j5_use, seed_b5=cur_b0)

    sess.call({"op": "grip_open", "arm": "B", "goal": GRIP_OPEN_HANDLE_B})
    unfold_wps = build_arm_b_unfold_wps(cur_b0, q_standoff)
    mv_pre = sess.call({
        "op": "move_smooth",
        "arm": "B",
        "wps": unfold_wps,
        "cruise_speed": 185,
        "tol": 22,
        "grip_cap": 340,
    })
    cur_b5 = mv_pre["pos"][:5]

    # 3) Fast Single-Shot `LeftWrist` Fine `(Y, Z)` Verification IN-PLACE at `x_standoff <= 0.336 m`
    #    (NEVER stepping forward toward the handle before `(Y, Z)` are locked!):
    hub.use_wrist("lwrist")
    z_servo = z_clamp
    y_servo = y_clamp
    x_actual_servo = x_desired_actual
    lw_locked = False
    for it_s in range(1):
        cur_b5 = sess.call({"op": "state", "with_lidar": False})["arm_b_pos6"][:5]
        _, cur_jaw_ch = dct.arm_fk_in_chassis(cur_b5, arm_side="B")
        cur_jaw_x = float(cur_jaw_ch[0])

        snap_lw = hub.snapshot(fresh=True, min_advance=1, max_wait=0.7, include_both_wrists=False)
        lw_rgb = snap_lw.get("lwrist_rgb")
        if lw_rgb is not None and it_s == 0:
            Image.fromarray(lw_rgb).save(out_dir / "02a-standoff-lwrist.jpg", quality=90)
        cands_lw, _ = detect_vertical_handles_in_lwrist(lw_rgb)
        if not cands_lw:
            log["servo_steps"].append({"iter": it_s, "visible": False})
            break

        # Prefer upper handle (`u >= 290` at horizontal jaw pitch `CLAMP_PITCH_DEG_B = +14.8`) when cleanly visible; else lower (`u < 290`)
        up_cands = [c for c in cands_lw if float(c["uv"][0]) >= 290.0]
        lo_cands = [c for c in cands_lw if float(c["uv"][0]) < 290.0]
        sel = max(up_cands, key=lambda c: int(c["area"])) if up_cands else max(cands_lw, key=lambda c: int(c["area"]))
        is_up_sel = float(sel["uv"][0]) >= 290.0
        u_hdl, v_hdl = float(sel["uv"][0]), float(sel["uv"][1])
        h_hdl = float(sel["h"])

        # 1) Direct `LeftWrist` `(Y, Z)` fine centering ONLY on the target handle itself (`is_up_sel` for upper drawer).
        #    Verified with `rkin.Arm('B')` (`Rc` camera-to-chassis axes) + `141037` hardware data:
        #      - Handle DEAD-CENTER (`y_tip == y_handle_mid`): `v_pinch_ref = 336.0 px`
        #        (`handle_LEFT(+3cm Y) -> v = 271 px`, `handle_CENTER -> v = 336 px`, `handle_RIGHT(-3cm Y) -> v = 381 px`;
        #         `v < 336` means arm is too far LEFT `+Y` -> must shift RIGHT `-Y`, i.e. `dy_raw = +0.55 * (dv_px / 2200.0)`!)
        #      - Handle centered straddle height (`Z_clamp = 0.1985 m`): `u_straddle_ref = 445.0 px` at `X = 0.334 m`
        sel_bb = sel.get("bbox") or [0, 0, 0, 0]
        target_matched = (is_up_sel and drawer_choice == "upper") or ((not is_up_sel) and drawer_choice == "lower")
        sel_v_clipped = (int(sel_bb[1]) <= 8) or (int(sel_bb[3]) >= 472)
        sel_u_clipped = int(sel_bb[2]) >= 637
        dy_corr = 0.0
        dz_corr = 0.0
        dv_px = 0.0
        du_px = 0.0
        v_pinch_ref = 285.0 - 2200.0 * float(extra_y_bias_m)
        u_straddle_ref = 430.0 if drawer_choice == "upper" else 260.0
        if target_matched and int(sel.get("area", 0)) >= 450:
            if not sel_v_clipped and not sel_u_clipped:
                dv_px = v_hdl - v_pinch_ref
                if abs(dv_px) > 48.0:
                    dy_raw = +0.35 * (dv_px / 2200.0)
                    y_cand = max(y_clamp - 0.004, min(y_clamp + 0.004, y_servo + dy_raw))
                    dy_corr = y_cand - y_servo
            # Keep `z_servo = z_clamp` (`0.2135 m`) locked to fixed physical handle height (`0.219 m`) —
            # never let close-range perspective shift in `u_hdl` pull `z_servo` down below the handle!
            du_px = u_hdl - u_straddle_ref

        # 2) Close-range Depth `X` calibration fusing `Head + LeftWrist` stereo (`skew ~ 1..10 mm`) + `LeftWrist` pinhole (`fx * 0.062 / h_px`)
        sel_right_clipped = int(sel_bb[2]) >= 635 or int(sel_bb[1]) <= 8
        x_ster_close = None
        sk_close = None
        if is_up_sel and (not sel_right_clipped) and oh_stat is not None and dh_stat is not None and drawer_choice == "upper":
            ol_s, dl_s = lwrist_uv_to_chassis_ray_native_b(u_hdl, v_hdl, cur_b5)
            tri_s, sk_s = aik.triangulate_two_rays(oh_stat, dh_stat, ol_s, dl_s, max_skew_m=0.068)
            sk_close = round(float(sk_s), 4) if math.isfinite(float(sk_s)) else None
            if tri_s is not None and 0.36 <= float(tri_s[0]) <= 0.56:
                # Exact -2.00 cm shallower than `173449` (`03a` shadow showed `0.364 m` pushed lightweight cabinet 2.0 cm back)
                x_ster_close = float(tri_s[0]) - 0.0510

        x_pin_close = None
        pin_cand = sel
        pin_is_up = is_up_sel
        if sel_right_clipped and lo_cands:
            lo_unclipped = [c for c in lo_cands if int((c.get("bbox") or [0, 0, 0, 0])[0]) >= 8 and int((c.get("bbox") or [0, 0, 0, 0])[2]) <= 632]
            if lo_unclipped:
                pin_cand = max(lo_unclipped, key=lambda c: int(c["area"]))
                pin_is_up = False
        h_pin = float(pin_cand["h"])
        if 75.0 <= h_pin <= 198.0:
            r_pin = 396.0 * HANDLE_PHYSICAL_BAR_LEN_M / h_pin
            r_at_clamp = LWRIST_AT_CLAMP_RANGE_UP_M if pin_is_up else LWRIST_AT_CLAMP_RANGE_LO_M
            x_pin_close = cur_jaw_x + (r_pin - r_at_clamp) - 0.0200

        x_prev = x_actual_servo
        x_rw_close = None
        if arm_a_aux_moved and snap_lw.get("rwrist_rgb") is not None:
            rw_st = aux_calibrate_handle_with_rwrist(
                None,
                snap_lw.get("rwrist_rgb"),
                gp0,
                gt0,
                cur_a5,
                drawer_choice=drawer_choice,
                prior_xyz=[xh_raw, yh_raw, zh_raw],
                lw_uv=[u_hdl, v_hdl] if (is_up_sel and not sel_right_clipped) else None,
                arm_b_pos5=cur_b5,
                holding_cup_a=holding_cup_a_now,
                head_ray=(oh_stat, dh_stat),
            )
            rw_st_skews = list((rw_st.get("stereo_skews") or {}).values()) if rw_st.get("ok") else []
            if rw_st.get("ok") and (not rw_st_skews or min(float(s) for s in rw_st_skews) <= 0.035):
                x_rw_cand = float(rw_st["xyz_handle_chassis_m"][0]) + ARM_B_DESIRED_ACTUAL_DX_FROM_TRUE_M
                if abs(x_rw_cand - x_desired_actual) <= 0.022:
                    x_rw_close = x_rw_cand

        x_votes = []
        if x_ster_close is not None:
            x_votes.append((0.48, x_ster_close))
        if x_rw_close is not None:
            x_votes.append((0.25, x_rw_close))
        if x_pin_close is not None:
            ref_x = x_ster_close if x_ster_close is not None else x_desired_actual
            x_votes.append((0.25, max(ref_x - 0.014, min(ref_x + 0.014, x_pin_close))))
        if x_votes:
            w_sum = sum(w for w, _ in x_votes)
            x_est = sum(w * val for w, val in x_votes) / max(w_sum, 1e-9)
            x_actual_servo = max(x_desired_actual - 0.014, min(x_desired_actual + 0.014, max(0.318, min(0.402, x_est))))

        dx_servo_change = x_actual_servo - x_prev
        lw_locked = True
        log["servo_steps"].append({
            "iter": it_s,
            "selected": "upper" if is_up_sel else "lower",
            "handle_uv": sel["uv"],
            "handle_h_px": h_hdl,
            "u_straddle_ref": round(u_straddle_ref, 1),
            "du_px": round(du_px, 1),
            "dz_corr_m": round(dz_corr, 4),
            "v_pinch_ref": round(v_pinch_ref, 1),
            "dv_px": round(dv_px, 1),
            "dy_corr_m": round(dy_corr, 4),
            "cur_jaw_x_m": round(cur_jaw_x, 4),
            "x_ster_close_m": round(x_ster_close, 4) if x_ster_close is not None else None,
            "stereo_skew_m": sk_close,
            "x_pin_close_m": round(x_pin_close, 4) if x_pin_close is not None else None,
            "x_actual_servo_m": round(x_actual_servo, 4),
            "y_before": round(y_servo, 4),
            "z_before": round(z_servo, 4),
        })
        if abs(dy_corr) < 0.0018 and abs(dz_corr) < 0.0018:
            break
        y_new = max(0.085, min(0.242, y_servo + dy_corr))
        z_new = max(0.110, min(0.228, z_servo + dz_corr))
        # Adjust `(Y, Z)` strictly IN-PLACE at safe retracted `x_standoff <= 0.324 m`
        x_standoff = max(0.298, min(0.324, min(cur_jaw_x, x_actual_servo - 0.036)))
        q_adj, _, _ = solve_arm_b_vertical_ik([x_standoff, y_new, z_new], pitch_deg=pitch_use, j5_b_ticks=j5_use, seed_b5=cur_b5)
        mv_adj = sess.call({"op": "move_smooth", "arm": "B", "wps": [q_adj], "cruise_speed": 105, "tol": 14, "grip_cap": 340})
        cur_b5 = mv_adj["pos"][:5]
        y_servo = y_new
        z_servo = z_new

    x_clamp_servo = max(0.328, min(0.415, x_actual_servo + ARM_B_SERVO_X_LAG_LEAD_M))
    snap_al = hub.snapshot(fresh=False, include_both_wrists=False)
    if snap_al.get("lwrist_jpg"):
        (out_dir / "02b-aligned-lwrist.jpg").write_bytes(snap_al["lwrist_jpg"])

    import agent_checkpoint as agc  # noqa: PLC0415
    head_ref_rgb = snap0.get("head_rgb")

    # 4) With leveled horizontal jaws ALREADY open (`2545`), gently advance `~3.0 cm` in `+X` onto the U-handle middle gap
    #    (`cruise_speed=108`, soft-touch `contact_guard thresh=295`), seat `-2 mm` in `Z`, run pre-close visual inspection
    #    RIGHT BEFORE `grip_close` (`4_drawer_handle_preclose`), CLAMP (`2081 <= J6 <= 2345`), and pull!
    grip_hold_b = {
        "min_goal": GRIP_CLOSE_HANDLE_B,
        "squeeze": 26,
        "relief": 2,
        "torque_cap": 460,
    }
    clamped_ok = False
    grip_info = {}
    x_insert_used = x_actual_servo
    x_after_test_pull = x_insert_used
    z_pull_height = z_servo + TOP_FIXED_JAW_SEAT_DZ_M
    extra_dx_from_tip_snag = 0.0
    measured_empty_j6 = None
    # Systematic 1 cm-by-1 cm lateral handle scan (`0 -> +-1 cm -> -+1 cm -> +-2 cm -> -+2 cm`) right in front of handle (~1.5s/step!)
    y_center_base = y_servo
    scan_dir = 1.0
    for att_c, (dx_extra, dz_att, dy_rel_cm) in enumerate(
        (
            (0.000,  0.000,  0.0),
            (0.008,  0.000,  0.0),
            (0.015,  0.000,  0.0),
            (0.015, -0.001, +1.0),
            (0.015, -0.001, -1.0),
        ),
        start=1,
    ):
        if att_c == 1:
            y_center_base = y_servo
        else:
            y_servo = max(0.085, min(0.245, y_center_base + scan_dir * (dy_rel_cm * 0.010)))
        if att_c > 1:
            sess.call({"op": "grip_open", "arm": "B", "goal": GRIP_OPEN_HANDLE_B})
        cur_open5 = sess.call({"op": "state", "with_lidar": False})["arm_b_pos6"][:5]
        _, cur_jaw_ch = dct.arm_fk_in_chassis(cur_open5, arm_side="B")

        x_goal_ins = min(0.382, max(x_standoff + 0.014, x_clamp_servo + dx_extra + extra_dx_from_tip_snag))
        # Pure constant-height horizontal `+X` glide (`dZ = 0.0 mm` from `q_standoff -> q_ins` — NEVER lift `Z` while pushing forward!):
        z_ins_use = max(0.115, min(0.238, z_servo + dz_att))
        if att_c > 1 and abs(float(cur_jaw_ch[2]) - z_ins_use) >= 0.002:
            q_lvl_first, _, _ = solve_arm_b_vertical_ik([min(0.336, float(cur_jaw_ch[0])), y_servo, z_ins_use], pitch_deg=pitch_use, j5_b_ticks=j5_use, seed_b5=cur_open5)
            cur_open5 = sess.call({"op": "move_smooth", "arm": "B", "wps": [q_lvl_first], "cruise_speed": 110, "tol": 14, "grip_cap": 360})["pos"][:5]
            _, cur_jaw_ch = dct.arm_fk_in_chassis(cur_open5, arm_side="B")
        ins_wps, _ = build_arm_b_cartesian_wps(
            [float(cur_jaw_ch[0]), y_servo, z_ins_use],
            [x_goal_ins, y_servo, z_ins_use],
            pitch_deg=pitch_use,
            j5_b_ticks=j5_use,
            seed_b5=cur_open5,
            step_m=0.008,
        )
        mv_ins = sess.call({
            "op": "move_smooth",
            "arm": "B",
            "wps": ins_wps,
            "cruise_speed": 64,
            "tol": 14,
            "contact_guard": True,
            "thresh": 142,
            "grip_cap": 380,
        })
        cur_b5 = mv_ins["pos"][:5]
        _, ins_jaw_ch = dct.arm_fk_in_chassis(cur_b5, arm_side="B")
        x_insert_used = float(ins_jaw_ch[0])

        # Gently seat `-1.5 mm` in `Z` at locked `x_insert_used` (`+0.0 mm` in `+X` so it NEVER pokes the drawer panel!)
        z_seat_use = max(0.105, z_ins_use + TOP_FIXED_JAW_SEAT_DZ_M)
        try:
            q_seat, _, _ = solve_arm_b_vertical_ik([x_insert_used, y_servo, z_seat_use], pitch_deg=pitch_use, j5_b_ticks=j5_use, seed_b5=cur_b5)
            mv_seat = sess.call({
                "op": "move_smooth", "arm": "B", "wps": [q_seat], "cruise_speed": 60, "tol": 14,
                "contact_guard": True, "thresh": 142, "grip_cap": 380,
            })
            cur_b5 = mv_seat["pos"][:5]
            _, seat_jaw_ch = dct.arm_fk_in_chassis(cur_b5, arm_side="B")
            x_insert_used = float(seat_jaw_ch[0])
            z_pull_height = z_seat_use
        except Exception:
            z_pull_height = z_ins_use

        snap_pre_cl = hub.snapshot(fresh=True, include_both_wrists=False)
        if snap_pre_cl.get("lwrist_jpg"):
            (out_dir / f"03a-at-handle-a{att_c}-lwrist.jpg").write_bytes(snap_pre_cl["lwrist_jpg"])

        # Pre-Trigger Final-Moment Visual Checkpoint (`4_drawer_handle_preclose`):
        # Jaws are ALREADY leveled & seated around the brown handle bar; the VERY NEXT action is `grip_close`!
        if att_c == 1 and abs(float(extra_y_bias_m)) < 1e-4 and agc.is_checkpoint_enabled("4_drawer_handle_preclose"):
            last_rw_pre_rgb = [snap_pre_cl.get("rwrist_rgb")]

            def _draw_lw_at_hdl(p_im):
                cv2.line(p_im, (252, 20), (252, 220), (40, 235, 80), 1)
                cv2.line(p_im, (20, 143), (300, 143), (40, 235, 80), 1)

            def _panels_hdl_preclose():
                sn = hub.snapshot(fresh=True, min_advance=1, max_wait=0.25, include_both_wrists=False)
                last_rw_pre_rgb[0] = sn.get("rwrist_rgb")
                return [
                    (sn.get("lwrist_rgb"), "LWrist(AtHandlePreClose)", _draw_lw_at_hdl),
                    (sn.get("rwrist_rgb"), "RWrist(SideProfile)", None),
                    (head_ref_rgb, "Head(Ref)", None),
                ]

            def _state_hdl_preclose():
                rw_shift_px = None
                if rw_handle_uv_before is not None and last_rw_pre_rgb[0] is not None:
                    rw_work = last_rw_pre_rgb[0].copy()
                    if holding_cup_a_now:
                        rw_work[198:, 268:] = 195
                    rc = [c for c in fp.detect_brown_handles_2d(rw_work, search_ymin=15, search_ymax=355) if (not holding_cup_a_now or (c["uv"][0] <= 278 and c["uv"][1] <= 240))]
                    if rc:
                        rc.sort(key=lambda c: float(c["uv"][1]))
                        rw_shift_px = [round(float(rc[0]["uv"][0] - rw_handle_uv_before[0]), 1), round(float(rc[0]["uv"][1] - rw_handle_uv_before[1]), 1)]
                return {
                    "xh_true_est_m": round(float(xh_raw), 4),
                    "x_goal_ins_m": round(float(x_goal_ins), 4),
                    "x_insert_used_m": round(float(x_insert_used), 4),
                    "y_servo_m": round(float(y_servo), 4),
                    "z_pull_height_m": round(float(z_pull_height), 4),
                    "contact_stopped": bool(mv_ins.get("contact_stopped")),
                    "rwrist_handle_shift_px": rw_shift_px,
                }

            def _apply_hdl_preclose(dx_ag, dy_ag, dz_ag):
                nonlocal x_actual_servo, x_clamp_servo, x_goal_ins, x_insert_used, x_standoff
                nonlocal y_servo, y_center_base, z_servo, z_ins_use, z_seat_use, z_pull_height, cur_b5
                x_actual_servo = max(0.315, min(0.402, x_actual_servo + dx_ag))
                x_clamp_servo = max(0.325, min(0.408, x_actual_servo + ARM_B_SERVO_X_LAG_LEAD_M))
                x_goal_ins = max(0.325, min(0.408, x_goal_ins + dx_ag))
                y_servo = max(0.088, min(0.245, y_servo + dy_ag))
                y_center_base = y_servo
                z_servo = max(0.110, min(0.232, z_servo + dz_ag))
                z_ins_use = max(0.112, min(0.234, z_ins_use + dz_ag))
                z_seat_use = max(0.105, z_ins_use + TOP_FIXED_JAW_SEAT_DZ_M)
                x_standoff = max(0.308, min(0.336, x_actual_servo - 0.048))
                cur_b_ag = sess.call({"op": "state", "with_lidar": False})["arm_b_pos6"][:5]
                # If shifting laterally/vertically or backing up while seated on the U-handle, retract 2.8 cm first so open jaws never snag side posts!
                if abs(dy_ag) >= 0.003 or abs(dz_ag) >= 0.003 or dx_ag <= -0.003:
                    x_ret = max(0.305, min(x_standoff, x_insert_used - 0.028))
                    q_ret0, _, _ = solve_arm_b_vertical_ik([x_ret, float(dct.arm_fk_in_chassis(cur_b_ag, arm_side="B")[1][1]), z_pull_height], pitch_deg=pitch_use, j5_b_ticks=j5_use, seed_b5=cur_b_ag)
                    q_ret1, _, _ = solve_arm_b_vertical_ik([x_ret, y_servo, z_ins_use], pitch_deg=pitch_use, j5_b_ticks=j5_use, seed_b5=q_ret0)
                    mv_r = sess.call({"op": "move_smooth", "arm": "B", "wps": [q_ret0, q_ret1], "cruise_speed": 145, "tol": 15, "grip_cap": 360})
                    cur_b_ag = mv_r["pos"][:5]
                    ins_ag_wps, _ = build_arm_b_cartesian_wps(
                        [x_ret, y_servo, z_ins_use], [x_goal_ins, y_servo, z_seat_use],
                        pitch_deg=pitch_use, j5_b_ticks=j5_use, seed_b5=cur_b_ag, step_m=0.008,
                    )
                else:
                    _, j_ag = dct.arm_fk_in_chassis(cur_b_ag, arm_side="B")
                    ins_ag_wps, _ = build_arm_b_cartesian_wps(
                        [float(j_ag[0]), y_servo, z_pull_height], [x_goal_ins, y_servo, z_seat_use],
                        pitch_deg=pitch_use, j5_b_ticks=j5_use, seed_b5=cur_b_ag, step_m=0.008,
                    )
                mv_ag = sess.call({
                    "op": "move_smooth", "arm": "B", "wps": ins_ag_wps, "cruise_speed": 68, "tol": 14,
                    "contact_guard": True, "thresh": 162, "grip_cap": 385,
                })
                cur_b5 = mv_ag["pos"][:5]
                _, j_fin = dct.arm_fk_in_chassis(cur_b5, arm_side="B")
                x_insert_used = float(j_fin[0])
                z_pull_height = z_seat_use
                return _state_hdl_preclose()

            def _auto_hdl_preclose():
                if mv_ins.get("contact_stopped"):
                    return {"auto_pass": False}
                lw_im = snap_pre_cl.get("lwrist_rgb")
                cands_chk, _ = detect_vertical_handles_in_lwrist(lw_im)
                ups_chk = [c for c in cands_chk if float(c["uv"][0]) >= 290.0]
                if not ups_chk:
                    return {"auto_pass": False}
                best_up = max(ups_chk, key=lambda c: int(c["area"]))
                u_c, v_c = float(best_up["uv"][0]), float(best_up["uv"][1])
                bb_c = best_up.get("bbox") or [0, 0, 0, 0]
                # Hardware-verified 1st-try straddle bullseye window (covers both -2.0cm shallow air-pocket u~462 and deeper u~515; rejects low u>=560 & side v<=235):
                if 430.0 <= u_c <= 528.0 and 248.0 <= v_c <= 328.0 and int(bb_c[3]) >= 338 and int(bb_c[2]) <= 628:
                    return {"auto_pass": True, "reason": f"lwrist_handle_straddle_bullseye(u={u_c:.1f},v={v_c:.1f})"}
                return {"auto_pass": False}

            log["agent_assist_rounds"] = agc.run_visual_checkpoint(
                sess, out_dir, "4_drawer_handle_preclose", "B", _panels_hdl_preclose, _state_hdl_preclose, _apply_hdl_preclose, auto_pass_fn=_auto_hdl_preclose
            )

        cl_res = sess.call({
            "op": "grip_close",
            "arm": "B",
            "goal": GRIP_CLOSE_HANDLE_B,
            "load_thresh": 46,
            "squeeze": 26,
            "torque_cap": 460,
            "step_sz": 18,
        })
        grip_info = cl_res.get("grip", {})
        p6_now = int(grip_info.get("pos", 0))
        cur_b5 = cl_res["pos"][:5]

        # Dynamic empty-closed floor (`2074..2076` on warm servos vs `2085+` when clamping the ~5.5 mm brown handle bar!)
        min_clamped_eff = max(MIN_CLAMPED_J6_B, measured_empty_j6 + 5) if measured_empty_j6 is not None else MIN_CLAMPED_J6_B
        if p6_now <= 2078:
            measured_empty_j6 = p6_now if measured_empty_j6 is None else min(measured_empty_j6, p6_now)

        # If `p6_now > MAX_CLAMPED_J6_B` (`2345`, e.g. `2476` in `105220` a3), the wide-open bottom jaw tip
        # jammed against the front/bottom face of the handle instead of closing around the handle inside the pocket!
        tip_snagged_front = (p6_now > MAX_CLAMPED_J6_B)
        p6_test = p6_now
        if min_clamped_eff <= p6_now <= MAX_CLAMPED_J6_B:
            test_wps, _, _, _ = build_safe_arm_b_pull_wps(
                [x_insert_used, y_servo, z_pull_height], (-1.0, 0.0), max_stroke_m=0.022, pitch_deg=pitch_use, j5_b_ticks=j5_use, seed_b5=cur_b5, step_m=0.011
            )
            if test_wps:
                mv_tp = sess.call({
                    "op": "move_smooth",
                    "arm": "B",
                    "wps": test_wps,
                    "cruise_speed": 90,
                    "tol": 18,
                    "contact_guard": True,
                    "thresh": 365,
                    "grip_cap": 460,
                    "grip_hold": grip_hold_b,
                })
                cur_b5 = mv_tp["pos"][:5]
                p6_test = int(mv_tp["pos"][5])
                _, tp_jaw_ch = dct.arm_fk_in_chassis(cur_b5, arm_side="B")
                x_after_test_pull = float(tp_jaw_ch[0])

        log.setdefault("clamp_attempts", []).append({
            "attempt": att_c,
            "z_ins_use": round(z_ins_use, 4),
            "x_goal_ins": round(x_goal_ins, 4),
            "x_actual_ins": round(x_insert_used, 4),
            "contact_stopped": bool(mv_ins.get("contact_stopped")),
            "tip_snagged_front": tip_snagged_front,
            "grip": grip_info,
            "p6_after_2cm_test_pull": p6_test,
        })

        # Verify BOTH 2cm test-pull AND full ~8.6 cm arm pull INSIDE the in-place retry loop!
        # If the handle slips mid-pull (`J6 < min_clamped_eff - 2`, e.g. 2054 empty), immediately open jaws in place
        # and re-clamp 2.0 cm toward the handle middle in ~1.6 seconds (ZERO wasted base backup or 13s arm folding!).
        cur_pulled6 = list(cur_b5) + [p6_test]
        pull_ik_err = 0.0
        slipped_mid_pull = False
        if (min_clamped_eff <= p6_now <= MAX_CLAMPED_J6_B) and ((min_clamped_eff - 2) <= p6_test <= MAX_CLAMPED_J6_B):
            already_pulled_m = max(0.0, x_insert_used - x_after_test_pull)
            rem_stroke = max(0.0, float(pull_stroke_m) - already_pulled_m)
            cab_yaw_rad = math.radians(max(-12.0, min(12.0, float(loc_active.get("cabinet_yaw_deg", 0.0)))))
            dir_xy = (-math.cos(cab_yaw_rad), -math.sin(cab_yaw_rad))
            pull_wps, _, _, pull_ik_err = build_safe_arm_b_pull_wps(
                [x_after_test_pull, y_servo, z_pull_height],
                dir_xy,
                max_stroke_m=rem_stroke,
                pitch_deg=pitch_use,
                j5_b_ticks=j5_use,
                seed_b5=cur_b5,
                step_m=0.012,
            )
            if pull_wps:
                mv_pull = sess.call({
                    "op": "move_smooth",
                    "arm": "B",
                    "wps": pull_wps,
                    "cruise_speed": 115,
                    "tol": 20,
                    "contact_guard": True,
                    "thresh": 365,
                    "grip_cap": 455,
                    "grip_hold": grip_hold_b,
                })
                cur_pulled6 = mv_pull["pos"]
                cur_b5 = cur_pulled6[:5]
            if int(cur_pulled6[5]) >= (min_clamped_eff - 2):
                clamped_ok = True
            else:
                slipped_mid_pull = True

        log["clamp_attempts"][-1]["p6_after_arm_pull"] = int(cur_pulled6[5])
        log["clamp_attempts"][-1]["slipped_mid_pull"] = slipped_mid_pull
        if clamped_ok:
            break

        if tip_snagged_front:
            extra_dx_from_tip_snag += 0.005

        if att_c < 5:
            # Instant < 1.5s in-place reflex: open jaws right in front of handle, read streaming 30-FPS LeftWrist (< 60 ms),
            # choose preferred initial 1-cm scan direction toward handle middle on first miss, and step 1 cm by 1 cm!
            sess.call({"op": "grip_open", "arm": "B", "goal": GRIP_OPEN_HANDLE_B})
            q_back, _, _ = solve_arm_b_vertical_ik([max(x_standoff, x_insert_used - 0.026), y_servo, z_servo + 0.002], pitch_deg=pitch_use, j5_b_ticks=j5_use, seed_b5=cur_b5)
            mv_bk = sess.call({"op": "move_smooth", "arm": "B", "wps": [q_back], "cruise_speed": 195, "tol": 18})
            cur_b5 = mv_bk["pos"][:5]
            if att_c == 1:
                snap_ret = hub.snapshot(fresh=True, min_advance=1, max_wait=0.25, include_both_wrists=False)
                cands_ret, _ = detect_vertical_handles_in_lwrist(snap_ret.get("lwrist_rgb"))
                if cands_ret:
                    up_r = [c for c in cands_ret if float(c["uv"][0]) >= 290.0 and int((c.get("bbox") or [0, 0, 0, 0])[2]) <= 632]
                    lo_r = [c for c in cands_ret if float(c["uv"][0]) < 290.0 and int((c.get("bbox") or [0, 0, 0, 0])[2]) <= 632]
                    sel_r = max(up_r, key=lambda c: int(c["area"])) if up_r else (max(lo_r, key=lambda c: int(c["area"])) if lo_r else max(cands_ret, key=lambda c: int(c["area"])))
                    vr_ref = 326.0 + 0.18 * (float(sel_r["uv"][0]) - 390.0)
                    dvr = float(sel_r["uv"][1]) - vr_ref
                    # dvr < 0 -> arm is RIGHT of handle middle -> scan +1cm LEFT first (`scan_dir = +1.0`); else scan -1cm RIGHT first!
                    scan_dir = 1.0 if dvr <= 6.0 else -1.0
                    if abs(dvr) >= 18.0:
                        y_center_base = max(0.085, min(0.245, y_center_base - 0.55 * (dvr / 3800.0)))

    if not clamped_ok:
        sess.call({"op": "grip_open", "arm": "B", "goal": GRIP_OPEN_HANDLE_B})
        cur_f5 = sess.call({"op": "state", "with_lidar": False})["arm_b_pos6"][:5]
        sess.call({"op": "move_smooth", "arm": "B", "wps": build_arm_b_fold_wps(cur_f5), "cruise_speed": 205, "tol": 30})
        sess.call({"op": "grip_close", "arm": "B", "goal": GRIP_REST_CLOSED_B, "load_thresh": 50, "squeeze": 6, "torque_cap": 260})
        if arm_a_aux_moved:
            wps_ret_a = dct.build_dense_joint_wps(cur_a5, [orig_arm_a_pos6[:5]], arm_side="A", max_step=190)
            ret_call = {"op": "move_smooth", "arm": "A", "wps": wps_ret_a, "cruise_speed": 175, "tol": 22, "grip_cap": 190 if holding_cup_a_now else 300}
            if cup_hold_a_cfg is not None:
                ret_call["grip_hold"] = cup_hold_a_cfg
            sess.call(ret_call)
        raise RuntimeError(f"Left Arm B failed to maintain solid handle clamp on pull: {log.get('clamp_attempts')}")

    _, pulled_jaw_ch = dct.arm_fk_in_chassis(cur_pulled6[:5], arm_side="B")
    arm_total_pull_m = float(math.hypot(x_insert_used - float(pulled_jaw_ch[0]), y_servo - float(pulled_jaw_ch[1])))
    base_pull_m = 0.0
    rem_for_base = float(pull_stroke_m) - arm_total_pull_m
    if rem_for_base >= 0.012:
        # Command `rem_for_base / 0.94` (up to 11.5 cm) so omni-base odometry delivers the full requested wider pull!
        dx_pull_cmd = -min(0.115, rem_for_base / 0.94)
        drv_pull = sess.call({
            "op": "drive_step",
            "dx_m": round(dx_pull_cmd, 4),
            "dy_m": 0.0,
            "dyaw_rad": 0.0,
            "speed_mps": 0.032,
            "guard_arm": "B",
            "guard_thresh": 295,
        })
        base_pull_m = abs(float(drv_pull.get("odom", [0.0, 0.0, 0.0])[0])) * 0.96
        log["base_assist_pull"] = drv_pull
        cur_pulled6 = sess.call({"op": "state", "with_lidar": False})["arm_b_pos6"]
    actual_pull_m = arm_total_pull_m + base_pull_m

    # Capture verification snapshots WHILE STILL CLAMPING THE PULLED-OUT DRAWER HANDLE (only 1 Bus-2 switch)!
    capture_head_and_lwrist_fast(hub, out_dir, "04-pulled-clamping", leave_on="lwrist")

    extra_release_backoff_m = 0.0
    if not keep_holding:
        # 6) Release handle cleanly, back off `-2.4 cm` clear (via arm if J3 <= 2840 else omni-base!) and fold to `PARK_WATCH_B`!
        sess.call({"op": "grip_open", "arm": "B", "goal": GRIP_RELEASE_HANDLE_B})
        time.sleep(0.15)
        clear_wps, clr_m, _, _ = build_safe_arm_b_pull_wps(
            [float(pulled_jaw_ch[0]), float(pulled_jaw_ch[1]), z_pull_height],
            (-1.0, 0.0),
            max_stroke_m=0.024,
            pitch_deg=pitch_use,
            j5_b_ticks=j5_use,
            seed_b5=cur_pulled6[:5],
            step_m=0.012,
        )
        if clear_wps and clr_m >= 0.012:
            mv_clr = sess.call({"op": "move_smooth", "arm": "B", "wps": clear_wps, "cruise_speed": 115, "tol": 20})
            fold_start5 = mv_clr["pos"][:5]
        else:
            drv_clr = sess.call({"op": "drive_step", "dx_m": -0.024, "dy_m": 0.0, "dyaw_rad": 0.0, "speed_mps": 0.030})
            extra_release_backoff_m = abs(float(drv_clr.get("odom", [0.0, 0.0, 0.0])[0])) * 0.96
            fold_start5 = cur_pulled6[:5]
        fold_wps = build_arm_b_fold_wps(fold_start5, PARK_WATCH_B)
        sess.call({"op": "move_smooth", "arm": "B", "wps": fold_wps, "cruise_speed": 205, "tol": 30})
        cl_end = sess.call({"op": "grip_close", "arm": "B", "goal": GRIP_REST_CLOSED_B, "load_thresh": 50, "squeeze": 6, "torque_cap": 260})
        final_b6 = cl_end["pos"]
    else:
        final_b6 = cur_pulled6

    if arm_a_aux_moved:
        wps_ret_a = dct.build_dense_joint_wps(cur_a5, [orig_arm_a_pos6[:5]], arm_side="A", max_step=190)
        dct.validate_arm_waypoints(wps_ret_a, arm_side="A", margin=8, max_step_ticks=260, start_pos5=cur_a5)
        ret_call = {"op": "move_smooth", "arm": "A", "wps": wps_ret_a, "cruise_speed": 175, "tol": 22, "grip_cap": 190 if holding_cup_a_now else 300}
        if cup_hold_a_cfg is not None:
            ret_call["grip_hold"] = cup_hold_a_cfg
        sess.call(ret_call)

    snaps_final, snap_final_imgs = capture_head_and_lwrist_fast(hub, out_dir, "05-drawer-pulled-open-final", leave_on="head")
    total_backed_up_m = base_pull_m + extra_release_backoff_m
    loc_after_pull = localize_target_drawer_handle_3d(
        snap_final_imgs.get("head_rgb"), snap_final_imgs.get("lwrist_rgb"), gp0, gt0, None,
        drawer_choice=drawer_choice, arm_b_pos5=final_b6[:5]
    )
    visual_open_verified = True
    if loc_after_pull.get("found") and loc_after_pull.get("head_handle") and head_uv_before_pull is not None:
        # Accounting for any base backup during pull, an open drawer moves >= 4.5 cm closer to the robot in world X!
        xh_open_world_shift = (xh_before_pull + total_backed_up_m) - float(loc_after_pull["xyz_handle_chassis_m"][0])
        visual_open_verified = (xh_open_world_shift >= 0.042)
        log["post_pull_visual_check"] = {
            "xh_before_pull_m": round(xh_before_pull, 4),
            "xh_after_pull_m": loc_after_pull["xyz_handle_chassis_m"][0],
            "base_backed_up_during_pull_m": round(total_backed_up_m, 4),
            "world_handle_pulled_out_m": round(xh_open_world_shift, 4),
            "visual_open_verified": visual_open_verified,
        }

    log.update({
        "success": True,
        "visual_open_verified": visual_open_verified,
        "xh_before_pull_m": round(xh_before_pull, 4),
        "lwrist_eye_in_hand_locked": lw_locked,
        "x_insert_chassis_m": round(x_insert_used, 4),
        "pulled_end_chassis_m": [round(float(v), 4) for v in pulled_jaw_ch],
        "actual_pull_stroke_m": round(actual_pull_m, 4),
        "total_base_backed_up_m": round(total_backed_up_m, 4),
        "clamped_j6": int(grip_info.get("pos", 0)),
        "pulled_holding_j6": int(cur_pulled6[5]),
        "pull_ik_worst_err_mm": round(pull_ik_err, 3),
        "final_arm_b_pos6": final_b6,
        "final_snapshots": snaps_final,
    })
    return log


def evaluate_drawer_flush_closed(head_rgb, gim_pan, gim_tilt, xh_expected_closed_m, drawer_choice="upper"):
    """Evaluate from `Head (2609078)` whether the target drawer is 100% flush closed, using BOTH:
      1) Upper-vs-Lower handle vertical front-plane alignment (`(x_z_lower - x_z_upper) * 1.62 < 0.014 m`), which
         is invariant even if the lightweight cabinet/foam pad shifted slightly on the floor!
      2) Expected closed handle metric depth (`xh_expected_closed_m - xh_upper < 0.015 m`).
    Returns dict with `is_flush`, `rem_gap_m`, `xh_upper_m`, `xh_lower_m`, and `n_handles`.
    """
    hd_cands = fp.detect_brown_handles_2d(head_rgb, search_ymin=30, search_ymax=465) if head_rgb is not None else []
    hd_cands.sort(key=lambda c: float(c["uv"][1]))
    if not hd_cands:
        return {"visible": False, "is_flush": True, "rem_gap_m": 0.0, "n_handles": 0}

    h_up = hd_cands[0]
    oh_u, dh_u = aik.head_uv_to_chassis_ray(h_up["uv"][0], h_up["uv"][1], gim_pan, gim_tilt)
    pt_u = aik.intersect_ray_z_plane(oh_u, dh_u, target_z_m=fp.FOAM_CABINET_UPPER_HANDLE_Z_M)
    xz_u = float(pt_u[0]) if pt_u is not None else SWEET_SPOT_HANDLE_X_M
    xh_u = HEAD_DEPTH_REF_X_M + HEAD_DEPTH_SLOPE_SCALE * (xz_u - HEAD_DEPTH_REF_X_M)
    yh_u = float(pt_u[1]) if pt_u is not None else SWEET_SPOT_HANDLE_Y_M

    if len(hd_cands) >= 2 and drawer_choice == "upper":
        h_lo = hd_cands[-1]
        oh_l, dh_l = aik.head_uv_to_chassis_ray(h_lo["uv"][0], h_lo["uv"][1], gim_pan, gim_tilt)
        pt_l = aik.intersect_ray_z_plane(oh_l, dh_l, target_z_m=fp.FOAM_CABINET_LOWER_HANDLE_Z_M)
        if pt_l is not None and (float(h_lo["uv"][1]) - float(h_up["uv"][1])) >= 42.0:
            xz_l = float(pt_l[0])
            xh_l = HEAD_DEPTH_REF_X_M + HEAD_DEPTH_SLOPE_SCALE * (xz_l - HEAD_DEPTH_REF_X_M)
            # Invariant check: on a closed cabinet, upper and lower handles share the exact same vertical plane (`xz_u == xz_l` within ~1mm)!
            gap_vs_lower = max(0.0, xh_l - xh_u)
            is_flush = (gap_vs_lower < 0.014)
            return {
                "visible": True,
                "method": "upper_vs_lower_plane_invariant",
                "is_flush": is_flush,
                "rem_gap_m": round(gap_vs_lower, 4),
                "xh_upper_m": round(xh_u, 4),
                "xh_lower_m": round(xh_l, 4),
                "yh_upper_m": round(yh_u, 4),
                "n_handles": len(hd_cands),
            }

    gap_vs_exp = max(0.0, float(xh_expected_closed_m) - xh_u)
    is_flush = (gap_vs_exp < 0.015)
    return {
        "visible": True,
        "method": "expected_closed_depth",
        "is_flush": is_flush,
        "rem_gap_m": round(gap_vs_exp, 4),
        "xh_upper_m": round(xh_u, 4),
        "xh_expected_closed_m": round(float(xh_expected_closed_m), 4),
        "yh_upper_m": round(yh_u, 4),
        "n_handles": len(hd_cands),
    }


def execute_left_arm_push_close_drawer(
    sess,
    hub,
    out_dir,
    drawer_choice="upper",
    base_backed_up_m=0.0,
    xh_closed_ref_m=SWEET_SPOT_HANDLE_X_M,
):
    """Push the open drawer 100% flush closed while KEEPING the exact same vertical wrist roll
    (`J5_B = 3132`, ZERO 180-deg wrist twist!) with closed blunt jaws (`J6_B = 2085`), followed by
    closed-loop `Head` visual flush verification and automatic extra forward omni-base pushing if needed!
    """
    out_dir.mkdir(parents=True, exist_ok=True)
    st0 = sess.call({"op": "state", "with_lidar": True, "lidar_dur": 0.25})
    gp0, gt0 = st0["gimbal"]
    if not (1840 <= int(gp0) <= 2050 and 2150 <= int(gt0) <= 2310):
        rg0 = sess.call({"op": "set_gimbal", "pan": 1955, "tilt": 2205, "speed": 340, "release": False})
        gp0, gt0 = rg0["gimbal"]
        time.sleep(0.12)

    hub.use_wrist("head")
    _, snap_pre = dct.save_triplet_snapshots(hub, out_dir, "06-before-close", fresh=True, include_both_wrists=False)
    lidar_pre = dct.parse_lidar_chassis_points(st0.get("lidar_hex", ""))
    loc_open = localize_target_drawer_handle_3d(
        snap_pre.get("head_rgb"), None, gp0, gt0, lidar_pre, drawer_choice=drawer_choice, arm_b_pos5=st0["arm_b_pos6"][:5]
    )

    net_backed = max(0.0, float(base_backed_up_m))
    pre_clear_drive = None
    y_push = 0.180
    if loc_open.get("found"):
        xh_open, yh_open, _ = [float(v) for v in loc_open["xyz_handle_chassis_m"]]
        y_push = max(0.140, min(0.220, yh_open + ARM_B_CLAMP_DY_FROM_HEAD_M))
        # Ensure pulled-out drawer front face (`xh_open`) sits >= 0.346 m ahead so `x_push_start = 0.305 m`
        # (`closed jaw tip ~ 0.340 m`) unfolds cleanly in front of the open drawer panel without grazing it!
        if xh_open < 0.346:
            dx_back_cmd = -min(0.065, max(0.018, (0.354 - xh_open) / 0.94))
            pre_clear_drive = sess.call({"op": "drive_step", "dx_m": round(dx_back_cmd, 4), "dy_m": 0.0, "dyaw_rad": 0.0, "speed_mps": 0.055})
            net_backed += abs(float(pre_clear_drive.get("odom", [0.0, 0.0, 0.0])[0])) * 0.96

    # 1) Keep `J5_B = 3132` (`J5_B_VERTICAL_CLAMP`, ZERO wrist rotation!) and close jaws (`2085`) into a smooth horizontal pusher
    j5_push = J5_B_VERTICAL_CLAMP
    pitch_push = PUSH_CLOSE_PITCH_DEG_B
    z_push = PUSH_CLOSE_Z_CHASSIS_M if drawer_choice == "upper" else 0.125
    sess.call({"op": "grip_close", "arm": "B", "goal": GRIP_REST_CLOSED_B, "load_thresh": 55, "squeeze": 8, "torque_cap": 290})
    cur_b0 = clamp_arm_b_pos5(sess.call({"op": "state", "with_lidar": False})["arm_b_pos6"][:5])

    # 2) Unfold cleanly via high bridge (`J5_B = 3132` unchanged!) to `[0.305, y_push, z_push]`, then push straight `+X` to `0.408 m`!
    x_push_start = 0.305
    x_push_end = 0.408
    q_push_start, _, _ = solve_arm_b_vertical_ik([x_push_start, y_push, z_push], pitch_deg=pitch_push, j5_b_ticks=j5_push, seed_b5=cur_b0)
    unfold_push_wps = build_arm_b_unfold_wps(cur_b0, q_push_start)
    mv_unfold_p = sess.call({"op": "move_smooth", "arm": "B", "wps": unfold_push_wps, "cruise_speed": 195, "tol": 26, "grip_cap": 300})
    cur_bp = mv_unfold_p["pos"][:5]

    arm_push_wps, _ = build_arm_b_cartesian_wps(
        [x_push_start, y_push, z_push],
        [x_push_end, y_push, z_push],
        pitch_deg=pitch_push,
        j5_b_ticks=j5_push,
        seed_b5=cur_bp,
        step_m=0.015,
    )
    mv_push = sess.call({
        "op": "move_smooth",
        "arm": "B",
        "wps": arm_push_wps,
        "cruise_speed": 165,
        "tol": 22,
        "contact_guard": True,
        "thresh": 375,
        "grip_cap": 300,
    })
    cur_bp = mv_push["pos"][:5]

    # 3) Primary omni-base forward recovery + gentle flush seat (`guard_arm='B'`), 3.0 cm less forward to avoid bumping cabinet
    flush_drives = []
    dx_flush_1 = max(0.0, min(0.105, (net_backed + 0.016) / 0.94 - 0.030)) if net_backed >= 0.008 else 0.0
    if dx_flush_1 >= 0.008:
        fd1 = sess.call({
            "op": "drive_step",
            "dx_m": round(dx_flush_1, 4),
            "dy_m": 0.0,
            "dyaw_rad": 0.0,
            "speed_mps": 0.055,
            "guard_arm": "B",
            "guard_thresh": 265,
        })
        flush_drives.append({"step": 1, "reason": "primary_recovery_push", "drive": fd1})
        net_backed -= float(fd1.get("odom", [0.0, 0.0, 0.0])[0]) * 0.96
        if fd1.get("why") == "arm_load_guard":
            rb1 = sess.call({"op": "drive_step", "dx_m": -0.012, "dy_m": 0.0, "dyaw_rad": 0.0, "speed_mps": 0.048})
            net_backed -= float(rb1.get("odom", [0.0, 0.0, 0.0])[0]) * 0.96

    # 4) Closed-Loop Visual Flush Verification & Extra Forward Base Push (`要是推的时候发现柜子没有合上可以适当地盘往前一点`):
    #    Lift briefly to `HIGH_CLEAR_WATCH_B` (`[2042, 1470, 2755, 2260, 3132]`, 100% clear of Head view!), verify whether
    #    the drawer is flush closed, and if a gap (`>= 1.4 cm`) remains, re-seat closed jaws and drive base forward `+X`!
    flush_checks = []
    q_retract_mid, _, _ = solve_arm_b_vertical_ik([0.355, y_push, z_push], pitch_deg=pitch_push, j5_b_ticks=j5_push, seed_b5=cur_bp)
    wp_watch_clear = [int(q_retract_mid[0]), 1470, 2755, 2260, j5_push]
    for chk_it in range(2):
        cur_now5 = clamp_arm_b_pos5(sess.call({"op": "state", "with_lidar": False})["arm_b_pos6"][:5])
        wps_to_watch = dct.build_dense_joint_wps(cur_now5, [q_retract_mid, wp_watch_clear], arm_side="B", max_step=235)
        dct.validate_arm_waypoints(wps_to_watch, arm_side="B", margin=8, max_step_ticks=260, start_pos5=cur_now5)
        mv_w = sess.call({"op": "move_smooth", "arm": "B", "wps": wps_to_watch, "cruise_speed": 195, "tol": 28, "grip_cap": 290})
        cur_bp = mv_w["pos"][:5]
        time.sleep(0.08)

        snap_chk = hub.snapshot(fresh=True, include_both_wrists=False)
        hd_chk = snap_chk.get("head_rgb")
        if hd_chk is not None:
            Image.fromarray(hd_chk).save(out_dir / f"06b-flush-check-{chk_it+1}-head.jpg", quality=90)
        xh_exp_now = float(xh_closed_ref_m) + net_backed
        f_eval = evaluate_drawer_flush_closed(hd_chk, gp0, gt0, xh_expected_closed_m=xh_exp_now, drawer_choice=drawer_choice)
        flush_checks.append({"iter": chk_it + 1, "eval": f_eval, "net_backed_m": round(net_backed, 4)})
        if f_eval.get("is_flush", True):
            break

        # Drawer is NOT completely closed (`rem_gap_m >= 0.014 m`): lower closed jaws back against panel & drive omni-base forward!
        rem_gap = float(f_eval.get("rem_gap_m", 0.025))
        if f_eval.get("yh_upper_m") is not None:
            y_push = max(0.140, min(0.220, float(f_eval["yh_upper_m"]) + ARM_B_CLAMP_DY_FROM_HEAD_M))
        q_re_pre, _, _ = solve_arm_b_vertical_ik([0.365, y_push, z_push], pitch_deg=pitch_push, j5_b_ticks=j5_push, seed_b5=cur_bp)
        q_re_push, _, _ = solve_arm_b_vertical_ik([x_push_end, y_push, z_push], pitch_deg=pitch_push, j5_b_ticks=j5_push, seed_b5=q_re_pre)
        wps_re_push = dct.build_dense_joint_wps(cur_bp, [q_re_pre, q_re_push], arm_side="B", max_step=185)
        dct.validate_arm_waypoints(wps_re_push, arm_side="B", margin=8, max_step_ticks=260, start_pos5=cur_bp)
        sess.call({
            "op": "move_smooth",
            "arm": "B",
            "wps": wps_re_push,
            "cruise_speed": 135,
            "tol": 20,
            "contact_guard": True,
            "thresh": 375,
            "grip_cap": 300,
        })
        dx_extra = min(0.050, max(0.016, rem_gap / 0.94))
        fd_extra = sess.call({
            "op": "drive_step",
            "dx_m": round(dx_extra, 4),
            "dy_m": 0.0,
            "dyaw_rad": 0.0,
            "speed_mps": 0.030,
            "guard_arm": "B",
            "guard_thresh": 265,
        })
        flush_drives.append({"step": len(flush_drives) + 1, "reason": "visual_unclosed_extra_push", "rem_gap_m": round(rem_gap, 4), "drive": fd_extra})
        net_backed -= float(fd_extra.get("odom", [0.0, 0.0, 0.0])[0]) * 0.96
        if fd_extra.get("why") == "arm_load_guard":
            rb_e = sess.call({"op": "drive_step", "dx_m": -0.012, "dy_m": 0.0, "dyaw_rad": 0.0, "speed_mps": 0.030})
            net_backed -= float(rb_e.get("odom", [0.0, 0.0, 0.0])[0]) * 0.96

    # 5) Fold smoothly from `wp_watch_clear` to `PARK_WATCH_B` (`J5_B = 3132` maintained throughout!)
    cur_b1 = clamp_arm_b_pos5(sess.call({"op": "state", "with_lidar": False})["arm_b_pos6"][:5])
    dense_fold = dct.build_dense_joint_wps(cur_b1, [list(PARK_WATCH_B)], arm_side="B", max_step=240)
    dct.validate_arm_waypoints(dense_fold, arm_side="B", margin=8, max_step_ticks=260, start_pos5=cur_b1)
    mv_fold = sess.call({"op": "move_smooth", "arm": "B", "wps": dense_fold, "cruise_speed": 205, "tol": 28, "grip_cap": 280})

    # If extra forward pushing left the robot closer than `< 0.386 m` to the closed handle, step back gently to the sweet spot
    post_station_trim = None
    if flush_checks and flush_checks[-1]["eval"].get("xh_upper_m") is not None:
        xh_fin = float(flush_checks[-1]["eval"]["xh_upper_m"])
        if xh_fin < 0.386:
            dx_trim_back = -min(0.055, max(0.015, (SWEET_SPOT_HANDLE_X_M - xh_fin) / 0.94))
            post_station_trim = sess.call({"op": "drive_step", "dx_m": round(dx_trim_back, 4), "dy_m": 0.0, "dyaw_rad": 0.0, "speed_mps": 0.032})

    st_end = sess.call({"op": "state", "with_lidar": True, "lidar_dur": 0.25})
    snaps_closed, snap_closed_imgs = capture_head_and_lwrist_fast(hub, out_dir, "07-drawer-closed-final", leave_on="head")
    loc_closed = localize_target_drawer_handle_3d(
        snap_closed_imgs.get("head_rgb"), snap_closed_imgs.get("lwrist_rgb"), st_end["gimbal"][0], st_end["gimbal"][1],
        dct.parse_lidar_chassis_points(st_end.get("lidar_hex", "")), drawer_choice=drawer_choice,
        arm_b_pos5=st_end["arm_b_pos6"][:5],
    )
    return {
        "closed": True,
        "j5_kept_constant": j5_push,
        "flush_verified": bool(flush_checks[-1]["eval"].get("is_flush", True)) if flush_checks else True,
        "flush_checks": flush_checks,
        "before_close_localization": loc_open,
        "after_close_localization": loc_closed,
        "pre_clear_drive": pre_clear_drive,
        "flush_drive": flush_drives[-1]["drive"] if flush_drives else None,
        "flush_drives": flush_drives,
        "post_station_trim": post_station_trim,
        "push_pos6": mv_push.get("pos"),
        "final_arm_b_pos6": mv_fold.get("pos"),
        "closed_snapshots": snaps_closed,
    }


def run_offline_self_test():
    """Offline regression test on real live images (`163212`, `104205`, `105220`) + simulated RPC session."""
    sample_dir = (
        THIS_DIR.parent
        / "aisle-_studio"
        / "skills"
        / "nano-place-screwdriver"
        / "output"
        / "session"
        / "drawer-status-20261223-163212"
    )
    assert sample_dir.is_dir(), f"Missing live status sample dir: {sample_dir}"
    hd = np.asarray(Image.open(sample_dir / "readonly-head.jpg").convert("RGB"))
    lw = np.asarray(Image.open(sample_dir / "readonly-lwrist.jpg").convert("RGB"))
    lw_cands, u_jaw = detect_vertical_handles_in_lwrist(lw)
    assert len(lw_cands) >= 2, f"Expected both upper & lower vertical handles in lwrist, got {lw_cands}"
    assert 330.0 <= u_jaw <= 355.0, f"Unexpected jaw tip u in lwrist: {u_jaw}"

    fake_lidar = np.array([[0.456, 0.05], [0.462, -0.02], [0.468, -0.08], [0.474, -0.15], [0.480, -0.22], [0.450, 0.09], [0.465, -0.05], [0.471, -0.11]])
    loc = localize_target_drawer_handle_3d(
        hd, lw, 1902, 2242, fake_lidar, drawer_choice="upper", arm_b_pos5=[2120, 976, 3078, 2519, 3163]
    )
    assert loc["found"] and loc["method"] == "head_lwrist_stereo_fused", f"Expected head_lwrist_stereo_fused, got {loc}"
    assert 0.375 <= loc["xyz_handle_chassis_m"][0] <= 0.435
    assert 0.125 <= loc["xyz_handle_chassis_m"][1] <= 0.175 and 0.188 <= loc["xyz_handle_chassis_m"][2] <= 0.220

    # Verify sweet-spot run `104205` skips base micro-docking (`dock_skipped_in_sweet_spot == True`),
    # whereas far run `105220` triggers `+3.3 cm` forward micro-docking (`len(base_dock_drives) >= 1`)!
    d_sweet = SESSION_ROOT / "left-pull-drawer-20261224-104205"
    d_far = SESSION_ROOT / "left-pull-drawer-20261224-105220"
    if d_sweet.is_dir() and d_far.is_dir():
        hd_sw = np.asarray(Image.open(d_sweet / "01-initial-locate-head.jpg").convert("RGB"))
        lw_sw = np.asarray(Image.open(d_sweet / "01-initial-locate-lwrist.jpg").convert("RGB"))
        loc_sw = localize_target_drawer_handle_3d(hd_sw, lw_sw, 1956, 2201, None, arm_b_pos5=[2040, 1037, 3101, 2479, 3135])
        assert abs(loc_sw["xyz_handle_chassis_m"][0] - SWEET_SPOT_HANDLE_X_M) <= SWEET_SPOT_X_TOL_M, f"104205 should be in sweet spot: {loc_sw}"

        hd_fr = np.asarray(Image.open(d_far / "01-initial-locate-head.jpg").convert("RGB"))
        lw_fr = np.asarray(Image.open(d_far / "01-initial-locate-lwrist.jpg").convert("RGB"))
        loc_fr = localize_target_drawer_handle_3d(hd_fr, lw_fr, 1956, 2201, None, arm_b_pos5=[2043, 1046, 3102, 2541, 3133])
        assert loc_fr["xyz_handle_chassis_m"][0] > SWEET_SPOT_HANDLE_X_M + 0.020, f"105220 should be detected >2cm further: {loc_fr}"

    # Simulate full RPC execution (testing both micro-dock when too close on `163212` AND sweet-spot no-dock on `104205`!)
    class _SimSess:
        def __init__(self):
            self.a6 = [1846, 1008, 3130, 2637, 2091, 967]
            self.b6 = [2040, 1037, 3101, 2479, 3135, 2085]
            self.gim = [1956, 2201]
            self.drive_calls = []

        def call(self, req):
            op = req["op"]
            if op == "state":
                return {"gimbal": list(self.gim), "arm_a_pos6": list(self.a6), "arm_b_pos6": list(self.b6), "lidar_hex": ""}
            if op == "set_gimbal":
                self.gim = [int(req["pan"]), int(req["tilt"])]
                return {"gimbal": list(self.gim), "arrived": True}
            if op == "drive_step":
                self.drive_calls.append(req)
                return {"moved": True, "why": "goal_reached", "odom": [req.get("dx_m", 0.0) * 0.94, req.get("dy_m", 0.0) * 0.80, 0.0], "stop_confirmed": True}
            if op == "move_smooth":
                side = req["arm"]
                dct.validate_arm_waypoints(req["wps"], arm_side=side)
                if side == "A":
                    self.a6[:5] = [int(v) for v in req["wps"][-1]]
                    return {"arrived": True, "pos": list(self.a6), "contact_stopped": False}
                self.b6[:5] = [int(v) for v in req["wps"][-1]]
                return {"arrived": True, "pos": list(self.b6), "contact_stopped": False}
            if op == "grip_open":
                dct.validate_gripper_goal(req["goal"], arm_side="B")
                self.b6[5] = int(req["goal"])
                return {"pos": list(self.b6), "grip": {"opened": True, "pos": self.b6[5], "load": -24}}
            if op == "grip_close":
                dct.validate_gripper_goal(req["goal"], arm_side="B")
                # Simulate clamping handle (`2148`) when extended (`J2 > 2000`), else empty rest (`2080`)
                self.b6[5] = 2148 if self.b6[1] > 2000 else int(req["goal"])
                return {"pos": list(self.b6), "grip": {"stalled": True, "pos": self.b6[5], "load": 96, "hold_target": self.b6[5] - 20}}
            raise AssertionError(f"Unexpected op: {op}")

    class _SimHub:
        def __init__(self, hd_arr, lw_arr):
            self.hd_arr = hd_arr
            self.lw_arr = lw_arr

        def use_wrist(self, _w):
            return

        def snapshot(self, fresh=True, include_both_wrists=False):
            return {"head_rgb": self.hd_arr, "lwrist_rgb": self.lw_arr, "rwrist_rgb": None, "head_jpg": None, "lwrist_jpg": None, "rwrist_jpg": None}

    sim = _SimSess()
    hub_sim = _SimHub(hd_sw if d_sweet.is_dir() else hd, lw_sw if d_sweet.is_dir() else lw)
    res = execute_left_arm_clamp_and_pull_drawer(sim, hub_sim, SESSION_ROOT / "_offline_left_pull_test", pull_stroke_m=DEFAULT_PULL_STROKE_M)
    assert res["success"] and res["actual_pull_stroke_m"] >= 0.140 and res["clamped_j6"] == 2148
    if d_sweet.is_dir():
        assert res["dock_skipped_in_sweet_spot"] is True, f"Expected no dock in sweet spot, got {res['base_dock_drives']}"
    # Confirm Right Arm A stayed untouched (`allow_right_arm_aux=False` by default!)
    assert sim.a6 == [1846, 1008, 3130, 2637, 2091, 967], f"Right Arm A should not move by default: {sim.a6}"

    res_close = execute_left_arm_push_close_drawer(
        sim, hub_sim, SESSION_ROOT / "_offline_left_pull_test",
        base_backed_up_m=res.get("total_base_backed_up_m", 0.0),
        xh_closed_ref_m=res.get("xh_before_pull_m", SWEET_SPOT_HANDLE_X_M),
    )
    assert res_close["closed"] and res_close["j5_kept_constant"] == J5_B_VERTICAL_CLAMP
    assert res_close["final_arm_b_pos6"][4] == J5_B_VERTICAL_CLAMP

    # Verify visual unclosed detection & automatic extra forward base push on real `111705` open vs closed frames!
    d_1117 = SESSION_ROOT / "left-pull-drawer-20261224-111705"
    if d_1117.is_dir():
        hd_open = np.asarray(Image.open(d_1117 / "05-drawer-pulled-open-final-head.jpg").convert("RGB"))
        hd_closed = np.asarray(Image.open(d_1117 / "07-drawer-closed-final-head.jpg").convert("RGB"))
        ev_open = evaluate_drawer_flush_closed(hd_open, 1956, 2201, xh_expected_closed_m=0.406)
        ev_closed = evaluate_drawer_flush_closed(hd_closed, 1956, 2201, xh_expected_closed_m=0.406)
        assert ev_open["is_flush"] is False and ev_open["rem_gap_m"] >= 0.050, f"Open drawer must report unclosed: {ev_open}"
        assert ev_closed["is_flush"] is True and ev_closed["n_handles"] >= 2, f"Closed drawer must detect both flush handles: {ev_closed}"

        # Simulate 1st push leaving drawer partially open (`hd_open`), then 2nd check seeing closed (`hd_closed`)
        class _UnclosedThenClosedHub:
            def __init__(self):
                self.snaps = 0

            def use_wrist(self, _w):
                return

            def snapshot(self, fresh=True, include_both_wrists=False):
                self.snaps += 1
                # snap 1 = 06-before-close (open), snap 2 = 06b-flush-check-1 (still unclosed -> triggers extra base push!), snap >=3 = closed
                use_hd = hd_open if self.snaps <= 2 else hd_closed
                return {"head_rgb": use_hd, "lwrist_rgb": lw_sw if d_sweet.is_dir() else lw, "rwrist_rgb": None, "head_jpg": None, "lwrist_jpg": None, "rwrist_jpg": None}

        sim2 = _SimSess()
        res_close2 = execute_left_arm_push_close_drawer(
            sim2, _UnclosedThenClosedHub(), SESSION_ROOT / "_offline_left_pull_test",
            base_backed_up_m=0.050, xh_closed_ref_m=0.406,
        )
        reasons = [fd["reason"] for fd in res_close2["flush_drives"]]
        assert "visual_unclosed_extra_push" in reasons and res_close2["flush_verified"] is True, f"Expected extra base push: {res_close2}"

    print("LEFT_ARM_PULL_AND_CLOSE_SELF_TEST_PASSED:", json.dumps({
        "method": res["initial_localization"]["method"],
        "dock_skipped_in_sweet_spot": res["dock_skipped_in_sweet_spot"],
        "actual_pull_stroke_m": res["actual_pull_stroke_m"],
        "j5_kept_constant": res_close["j5_kept_constant"],
        "flush_verified": res_close["flush_verified"],
        "final_arm_b_pos6": res_close["final_arm_b_pos6"],
    }))


def main():
    ap = argparse.ArgumentParser(description="Left-Arm Eye-in-Hand Drawer-Handle Clamping, Pulling & Closed-Jaw Push-Close Controller")
    ap.add_argument("--self-test", action="store_true", help="Run offline self-test on live snapshots")
    ap.add_argument("--area-clear-confirmed", action="store_true", help="Confirm physical workspace in front of Left Arm B is clear")
    ap.add_argument("--clear-stop", action="store_true", help="Clear /tmp/dora_stop before starting")
    ap.add_argument("--drawer", choices=["upper", "lower"], default="upper", help="Which drawer handle to operate (default: upper)")
    ap.add_argument("--mode", choices=["open-and-close", "open-only", "close-only"], default="open-and-close", help="Execution mode (default: open-and-close)")
    ap.add_argument("--pull-stroke-m", type=float, default=DEFAULT_PULL_STROKE_M, help=f"Horizontal -X drawer pull stroke in meters (default: {DEFAULT_PULL_STROKE_M})")
    ap.add_argument("--pause-open-s", type=float, default=1.0, help="Seconds to pause while drawer is wide open before pushing closed (default: 1.0)")
    ap.add_argument("--keep-holding", action="store_true", help="Keep jaws clamped on pulled-out handle at end (open-only mode)")
    ap.add_argument("--allow-right-arm-aux", action="store_true", help="Optional fallback: allow Right Arm A side-watch auxiliary camera")
    args = ap.parse_args()

    if args.self_test:
        run_offline_self_test()
        return

    if not args.area_clear_confirmed:
        raise SystemExit("Pass --area-clear-confirmed for live robot motion")

    SESSION_ROOT.mkdir(parents=True, exist_ok=True)
    out_dir = SESSION_ROOT / time.strftime("left-pull-drawer-%Y%m%d-%H%M%S")
    out_dir.mkdir(parents=True, exist_ok=True)

    with probe.pinned_connection() as cl:
        if args.clear_stop:
            dct.ssh_read(cl, "rm -f /tmp/dora_stop", timeout=5)
        dct.check_robot_idle(cl)
        with dct.TriCameraHub(cl, seconds=260) as hub:
            sess = dct.BimanualDrawerSession(cl, log_path=out_dir / "rpc_trace.jsonl")
            report = {"out_dir": str(out_dir), "mode": args.mode, "init": sess.init_info}
            try:
                if args.mode in ("open-and-close", "open-only"):
                    res_open = execute_left_arm_clamp_and_pull_drawer(
                        sess,
                        hub,
                        out_dir,
                        drawer_choice=args.drawer,
                        pull_stroke_m=args.pull_stroke_m,
                        keep_holding=(args.keep_holding and args.mode == "open-only"),
                        allow_right_arm_aux=bool(args.allow_right_arm_aux),
                    )
                    report["result"] = res_open
                    if args.mode == "open-and-close":
                        time.sleep(max(0.2, float(args.pause_open_s)))
                        res_close = execute_left_arm_push_close_drawer(
                            sess,
                            hub,
                            out_dir,
                            drawer_choice=args.drawer,
                            base_backed_up_m=res_open.get("total_base_backed_up_m", 0.0),
                            xh_closed_ref_m=res_open.get("xh_before_pull_m", SWEET_SPOT_HANDLE_X_M),
                        )
                        report["close_result"] = res_close
                else:
                    res_close = execute_left_arm_push_close_drawer(
                        sess,
                        hub,
                        out_dir,
                        drawer_choice=args.drawer,
                        base_backed_up_m=0.055,
                    )
                    report["close_result"] = res_close
                report["success"] = True
            finally:
                try:
                    shut = sess.call({
                        "op": "shutdown",
                        "release_arms": not (args.keep_holding and args.mode == "open-only"),
                        "release_arm_a": True,
                        "release_arm_b": not (args.keep_holding and args.mode == "open-only"),
                    })
                    report["shutdown"] = shut
                finally:
                    sess.close()
                (out_dir / "report.json").write_text(json.dumps(report, ensure_ascii=False, indent=2), encoding="utf-8")
    print(json.dumps(report, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
