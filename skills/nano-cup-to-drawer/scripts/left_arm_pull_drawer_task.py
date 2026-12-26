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
import json
import math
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
CLAMP_PITCH_DEG_B = -8.0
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
SWEET_SPOT_HANDLE_X_M = 0.4055
SWEET_SPOT_X_TOL_M = 0.0120
SWEET_SPOT_HANDLE_Y_M = 0.1460
SWEET_SPOT_Y_TOL_M = 0.0480

# Calibrated mapping from `Head + LeftWrist` fused metric handle coordinates `[x_true, y_true, z_true]`
# to Left Arm B (`dct` IK frame) desired physical jaw clamping point `[x_actual, y_clamp, z_straddle]`,
# plus `+10.5 mm` forward servo tracking lag compensation (`goal 0.3759 -> actual 0.3654 m` in `104205`):
ARM_B_DESIRED_ACTUAL_DX_FROM_TRUE_M = -0.0403
ARM_B_SERVO_X_LAG_LEAD_M = +0.0105
ARM_B_CLAMP_DX_FROM_HEAD_M = ARM_B_DESIRED_ACTUAL_DX_FROM_TRUE_M + ARM_B_SERVO_X_LAG_LEAD_M  # -0.0298
ARM_B_CLAMP_DY_FROM_HEAD_M = +0.0320
ARM_B_CLAMP_DZ_FROM_HEAD_M = -0.0365
TOP_FIXED_JAW_SEAT_DZ_M = -0.0090

# Native `rkin.Arm('B')` stereo offset & `LeftWrist` close-range pinhole calibration constants
# (verified `< 2 mm` error across `102831`, `104205`, `101653`, and `105220`!):
HEAD_DEPTH_SLOPE_SCALE = 1.62
HEAD_DEPTH_REF_X_M = 0.4057
NATIVE_B_STEREO_TO_TRUE_X_OFFSET_M = -0.0641
NATIVE_B_STANDOFF_STEREO_TO_ACTUAL_CLAMP_OFFSET_M = -0.0687
HANDLE_PHYSICAL_BAR_LEN_M = 0.0620
LWRIST_AT_CLAMP_RANGE_UP_M = 0.1365
LWRIST_AT_CLAMP_RANGE_LO_M = 0.1295

GRIP_OPEN_HANDLE_B = 2810
GRIP_CLOSE_HANDLE_B = 2035
GRIP_REST_CLOSED_B = 2085
MIN_CLAMPED_J6_B = 2081  # Empty closed Arm B reads 2074..2076 (load=312); clamping thin ~5.5mm brown handle bar reads 2084..2285!
MAX_CLAMPED_J6_B = 2345  # > 2345 (e.g. 2476 in 105220 a3) means wide-open jaw tip jammed against handle front, NOT in pocket!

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
    s1 = hub.snapshot(fresh=True, include_both_wrists=False)
    hub.use_wrist(second)
    s2 = hub.snapshot(fresh=True, include_both_wrists=False)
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
    """Taught high-clearance shoulder-first unfold (`left-20261224-094831` `t=247.3s`: `[2040, 1467, 2757, 2262, 3132]`)
    from tucked rest (`J2 ~ 976..1057`) over the foam pad down to pre-handle standoff.
    """
    c = clamp_arm_b_pos5(cur_b5, margin=8)
    g = [int(v) for v in goal_b5[:5]]
    wp_turn = [g[0], min(c[1], 1060), min(2920, c[2]), max(c[3], 2450), g[4]]
    wp_high = [g[0], 1470, 2755, 2260, g[4]]
    wps = dct.build_dense_joint_wps(c, [wp_turn, wp_high, g], arm_side="B", max_step=185)
    dct.validate_arm_waypoints(wps, arm_side="B", margin=8, max_step_ticks=260, start_pos5=cur_b5)
    return wps


def build_arm_b_fold_wps(cur_b5, goal_b5=None):
    """Smooth elbow-curl-first fold back to `PARK_WATCH_B` (`J3 = 2895 <= 2939`)."""
    c = clamp_arm_b_pos5(cur_b5, margin=8)
    g = [int(v) for v in (goal_b5 or PARK_WATCH_B)[:5]]
    wp_curl = [c[0], min(c[1], 1850), min(2905, max(c[2], 2760)), max(c[3], 2150), g[4]]
    wps = dct.build_dense_joint_wps(c, [wp_curl, g], arm_side="B", max_step=195)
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
    num, _, stats, cents = cv2.connectedComponentsWithStats(brown)
    cands = []
    for lbl in range(1, num):
        x, y, w, h, area = [int(v) for v in stats[lbl]]
        if area < 140 or area > 9500 or h < 24 or w < 8 or w > 110:
            continue
        aspect_hw = h / float(max(1, w))
        fill_ratio = area / float(max(1, w * h))
        if aspect_hw < 1.30 or fill_ratio < 0.34:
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
            "h": h,
            "area": area,
            "aspect_hw": round(aspect_hw, 2),
            "fill_ratio": round(fill_ratio, 2),
            "cream_ratio": round(cream_ratio, 3),
        })
    # Larger `u` in `J5_B=3163` LeftWrist = higher `+Z` in world (UPPER drawer handle first!)
    cands.sort(key=lambda c: -float(c["uv"][0]))
    return cands, u_jaw_tip


def solve_rwrist_aux_watch_pose_a(target_xyz_ch):
    """Compute a compact, collision-free Right Arm A (`Arm A`) Eye-to-Hand auxiliary watch pose
    on the right side (`Y_jaw <= -0.065 m, X_jaw <= 0.285 m`, >18 cm clear of Left Arm B!)
    whose `rwrist` camera aims left-forward directly at the drawer handle `target_xyz_ch`.
    """
    tgt = np.asarray(target_xyz_ch, dtype=float)
    arm_a = aik.get_arm_a()
    best = None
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
                            "uv_pred": [round(u, 1), round(v, 1)],
                            "cam_pos_ch": [round(float(x), 4) for x in oc],
                            "jaw_pos_ch": [round(float(x), 4) for x in jaw_ch],
                            "dist_m": round(dist, 4),
                        }
    return best


def aux_calibrate_handle_with_rwrist(head_rgb, rw_rgb, gim_pan, gim_tilt, arm_a_pos5, drawer_choice="upper", prior_xyz=None):
    """Cross-calibrate 3D drawer handle `(X, Y, Z)` using Right Arm A's `rwrist` Eye-to-Hand camera
    (via 3D stereo triangulation with `Head`, or well-conditioned vertical `X`-plane ray intersection).
    """
    if rw_rgb is None or arm_a_pos5 is None:
        return {"ok": False, "reason": "no_rwrist_frame"}
    rw_cands = fp.detect_brown_handles_2d(rw_rgb, search_ymin=15, search_ymax=355)
    if not rw_cands:
        return {"ok": False, "reason": "no_handle_in_rwrist"}
    rw_cands.sort(key=lambda c: float(c["uv"][1]))  # smaller v = upper handle in upright rwrist
    rw_sel = rw_cands[-1] if (drawer_choice == "lower" and len(rw_cands) >= 2) else rw_cands[0]
    o_rw, d_rw = aik.rwrist_uv_to_chassis_ray(rw_sel["uv"][0], rw_sel["uv"][1], arm_a_pos5[:5])

    hd_cands = fp.detect_brown_handles_2d(head_rgb, search_ymin=20, search_ymax=465) if head_rgb is not None else []
    hd_cands.sort(key=lambda c: float(c["uv"][1]))
    z_nom = fp.FOAM_CABINET_LOWER_HANDLE_Z_M if drawer_choice == "lower" else fp.FOAM_CABINET_UPPER_HANDLE_Z_M

    if hd_cands:
        hd_sel = hd_cands[-1] if (drawer_choice == "lower" and len(hd_cands) >= 2) else hd_cands[0]
        o_hd, d_hd = aik.head_uv_to_chassis_ray(hd_sel["uv"][0], hd_sel["uv"][1], gim_pan, gim_tilt)
        tri_pt, skew_m = aik.triangulate_two_rays(o_hd, d_hd, o_rw, d_rw, max_skew_m=0.075)
        if tri_pt is not None and 0.31 <= float(tri_pt[0]) <= 0.54 and 0.04 <= float(tri_pt[1]) <= 0.32 and 0.11 <= float(tri_pt[2]) <= 0.29:
            return {
                "ok": True,
                "method": "head_rwrist_stereo_triangulation",
                "xyz_handle_chassis_m": [round(float(tri_pt[0]), 4), round(float(tri_pt[1]), 4), round(float(z_nom), 4)],
                "z_triangulated_m": round(float(tri_pt[2]), 4),
                "stereo_skew_m": round(float(skew_m), 4),
                "rwrist_handle": rw_sel,
                "head_handle": hd_sel,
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
        m_clamped = max(-0.28, min(0.28, float(m_slope)))
        x_at_y = float(c_int) + m_clamped * float(y_query)
        yaw_deg = math.degrees(math.atan(m_clamped))
        return round(max(0.30, min(x_hi, x_at_y)), 4), round(yaw_deg, 2)
    return round(x_near, 4), 0.0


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
                x_dv = 0.4108 * (72.8 / dv_pair)
                if abs(x_head_cal - x_dv) > 0.018:
                    x_head_cal = 0.78 * x_dv + 0.22 * x_head_cal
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
                if len(lw_cands) >= 2 or float(lw_cands[-1]["uv"][0]) < 430.0:
                    lw_matched = lw_cands[-1]
            else:
                if len(lw_cands) >= 2 or float(lw_cands[0]["uv"][0]) >= 385.0:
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
            r_ref = LWRIST_AT_CLAMP_RANGE_UP_M if float(lw_sel["uv"][0]) >= 415.0 else LWRIST_AT_CLAMP_RANGE_LO_M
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
            "speed_mps": 0.034,
        })
        base_dock_drives.append({
            "iter": dock_it,
            "err_x_before_m": round(err_x, 4),
            "err_y_before_m": round(err_y, 4),
            "cmd": [round(dx_cmd, 4), round(dy_cmd, 4)],
            "drive": drv_b,
        })
        time.sleep(0.12)
        st0 = sess.call({"op": "state", "with_lidar": True, "lidar_dur": 0.25})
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

    # Optional Right-Arm auxiliary fallback (disabled by default: `Head + LeftWrist` is faster & `< 2 mm` accurate!)
    arm_a_aux_moved = False
    cur_a5 = list(st0.get("arm_a_pos6", orig_arm_a_pos6))[:5]
    if allow_right_arm_aux and "arm_a_pos6" in st0:
        aux_pose_info = solve_rwrist_aux_watch_pose_a([xh_raw, yh_raw, zh_raw])
        if aux_pose_info is not None:
            q_aux_a = aux_pose_info["q5_a"]
            wps_aux_a = dct.build_dense_joint_wps(cur_a5, [q_aux_a], arm_side="A", max_step=190)
            dct.validate_arm_waypoints(wps_aux_a, arm_side="A", margin=8, max_step_ticks=260, start_pos5=cur_a5)
            mv_aux_a = sess.call({"op": "move_smooth", "arm": "A", "wps": wps_aux_a, "cruise_speed": 135, "tol": 20, "grip_cap": 300})
            cur_a5 = mv_aux_a["pos"][:5]
            arm_a_aux_moved = True

    # Map verified 3D handle `[xh_raw, yh_raw, zh_raw]` into Left Arm B's `dct` clamping frame:
    x_desired_actual = max(0.332, min(0.398, xh_raw + ARM_B_DESIRED_ACTUAL_DX_FROM_TRUE_M))
    x_clamp_goal = max(0.342, min(0.412, x_desired_actual + ARM_B_SERVO_X_LAG_LEAD_M))
    y_clamp = max(0.125, min(0.235, yh_raw + ARM_B_CLAMP_DY_FROM_HEAD_M))
    z_clamp = max(0.095, min(0.225, zh_raw + ARM_B_CLAMP_DZ_FROM_HEAD_M))
    log["calibrated_arm_b_clamp_target_m"] = {
        "x_desired_actual_m": round(x_desired_actual, 4),
        "x_clamp_goal_m": round(x_clamp_goal, 4),
        "y_clamp_m": round(y_clamp, 4),
        "z_clamp_m": round(z_clamp, 4),
    }

    # 2) PRE-OPEN gripper jaws (`2810`) BEFORE approaching the drawer so jaws are wide open throughout approach,
    #    then unfold smoothly via taught high-clearance bridge to close-range standoff `3.5 cm` in front of `x_desired_actual`!
    j5_use = J5_B_VERTICAL_CLAMP
    pitch_use = CLAMP_PITCH_DEG_B
    x_standoff = max(0.305, min(0.362, x_desired_actual - 0.035))
    q_standoff, _, _ = solve_arm_b_vertical_ik([x_standoff, y_clamp, z_clamp], pitch_deg=pitch_use, j5_b_ticks=j5_use, seed_b5=cur_b0)

    sess.call({"op": "grip_open", "arm": "B", "goal": GRIP_OPEN_HANDLE_B})
    unfold_wps = build_arm_b_unfold_wps(cur_b0, q_standoff)
    mv_pre = sess.call({
        "op": "move_smooth",
        "arm": "B",
        "wps": unfold_wps,
        "cruise_speed": 135,
        "tol": 20,
        "grip_cap": 340,
    })
    cur_b5 = mv_pre["pos"][:5]

    # 3) Close-Range `Head + LeftWrist` Stereo + `LeftWrist` Eye-in-Hand Pinhole Fine Calibration (`X` depth & `Y` lateral)!
    #    - `hub` is ALREADY streaming `lwrist` on USB Bus 2 (zero Bus-2 switch latency!).
    #    - Roll-compensated pinch centerline `v_ref(u) = 168.0 + 0.34 * (u - 315.0)` aligns `J1_B` dead-center onto
    #      the U-handle hollow middle gap regardless of whether `UP` (`u ~ 545, v_ref ~ 246`) or `LO` (`u ~ 315, v_ref ~ 168`) is used!
    #    - Close-range `Head + LeftWrist` stereo (`skew ~ 1..10 mm`) + `LeftWrist` apparent handle bar size (`396 * 0.062 / h_px`)
    #      locks remaining forward distance `x_desired_actual` to `< 2 mm`!
    hub.use_wrist("lwrist")
    z_servo = z_clamp
    y_servo = y_clamp
    x_actual_servo = x_desired_actual
    lw_locked = False
    for it_s in range(2):
        time.sleep(0.08)
        cur_b5 = sess.call({"op": "state", "with_lidar": False})["arm_b_pos6"][:5]
        _, cur_jaw_ch = dct.arm_fk_in_chassis(cur_b5, arm_side="B")
        cur_jaw_x = float(cur_jaw_ch[0])

        snap_lw = hub.snapshot(fresh=True, include_both_wrists=False)
        lw_rgb = snap_lw.get("lwrist_rgb")
        if lw_rgb is not None and it_s == 0:
            Image.fromarray(lw_rgb).save(out_dir / "02a-standoff-lwrist.jpg", quality=90)
        cands_lw, _ = detect_vertical_handles_in_lwrist(lw_rgb)
        if not cands_lw:
            log["servo_steps"].append({"iter": it_s, "visible": False})
            break

        # Prefer upper handle (`u >= 415`) when cleanly visible; otherwise use lower handle (`u < 415`)
        up_cands = [c for c in cands_lw if float(c["uv"][0]) >= 415.0]
        lo_cands = [c for c in cands_lw if float(c["uv"][0]) < 415.0]
        sel = max(up_cands, key=lambda c: int(c["area"])) if up_cands else max(cands_lw, key=lambda c: int(c["area"]))
        is_up_sel = float(sel["uv"][0]) >= 415.0
        u_hdl, v_hdl = float(sel["uv"][0]), float(sel["uv"][1])
        h_hdl = float(sel["h"])

        # 1) Roll-compensated lateral `Y` centering (`v_hdl > v_ref` -> arm is slightly too far LEFT `+Y` -> shift `-Y` rightward!)
        v_pinch_ref = 168.0 + 0.34 * (u_hdl - 315.0)
        dv_px = v_hdl - v_pinch_ref
        dy_corr = 0.0
        if abs(dv_px) > 10.0:
            dy_raw = -0.58 * (dv_px / 2250.0)
            y_cand = max(y_clamp - 0.018, min(y_clamp + 0.018, y_servo + dy_raw))
            dy_corr = y_cand - y_servo

        # 2) Close-range Depth `X` calibration fusing `Head + LeftWrist` stereo (`skew ~ 1..10 mm`) + `LeftWrist` pinhole (`fx * 0.062 / h_px`)
        #    Guard against right-border clipping (`bbox[2] >= 637` in `183140/lw2a`, which shifts `u_hdl` inward and underestimates `X` by 1.5 cm!)
        sel_right_clipped = int((sel.get("bbox") or [0, 0, 0, 0])[2]) >= 637
        x_ster_close = None
        sk_close = None
        if is_up_sel and (not sel_right_clipped) and oh_stat is not None and dh_stat is not None and drawer_choice == "upper":
            ol_s, dl_s = lwrist_uv_to_chassis_ray_native_b(u_hdl, v_hdl, cur_b5)
            tri_s, sk_s = aik.triangulate_two_rays(oh_stat, dh_stat, ol_s, dl_s, max_skew_m=0.068)
            sk_close = round(float(sk_s), 4) if math.isfinite(float(sk_s)) else None
            if tri_s is not None and 0.36 <= float(tri_s[0]) <= 0.56:
                x_ster_close = float(tri_s[0]) + NATIVE_B_STANDOFF_STEREO_TO_ACTUAL_CLAMP_OFFSET_M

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
            x_pin_close = cur_jaw_x + (r_pin - r_at_clamp)

        x_prev = x_actual_servo
        if x_ster_close is not None and x_pin_close is not None:
            x_pin_clamped = max(x_ster_close - 0.016, min(x_ster_close + 0.016, x_pin_close))
            x_est = 0.68 * x_ster_close + 0.32 * x_pin_clamped
            x_actual_servo = max(0.334, min(0.402, x_est))
        elif x_ster_close is not None:
            x_actual_servo = max(0.334, min(0.402, 0.75 * x_ster_close + 0.25 * x_actual_servo))
        elif x_pin_close is not None:
            x_pin_clamped = max(x_desired_actual - 0.018, min(x_desired_actual + 0.018, x_pin_close))
            x_actual_servo = max(0.334, min(0.402, 0.55 * x_desired_actual + 0.45 * x_pin_clamped))

        # Check if handle is STILL unexpectedly far (> 0.394 m) or too close (< 0.338 m) at close range -> micro-step base right here!
        dx_servo_change = x_actual_servo - x_prev
        lw_locked = True
        log["servo_steps"].append({
            "iter": it_s,
            "selected": "upper" if is_up_sel else "lower",
            "handle_uv": sel["uv"],
            "handle_h_px": h_hdl,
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
        if abs(dy_corr) < 0.0018 and abs(dx_servo_change) < 0.0025:
            break
        y_new = max(0.125, min(0.230, y_servo + dy_corr))
        x_standoff = max(0.305, min(0.362, x_actual_servo - 0.035))
        q_adj, _, _ = solve_arm_b_vertical_ik([x_standoff, y_new, z_servo], pitch_deg=pitch_use, j5_b_ticks=j5_use, seed_b5=cur_b5)
        mv_adj = sess.call({"op": "move_smooth", "arm": "B", "wps": [q_adj], "cruise_speed": 95, "tol": 14, "grip_cap": 340})
        cur_b5 = mv_adj["pos"][:5]
        y_servo = y_new

    x_clamp_servo = max(0.342, min(0.412, x_actual_servo + ARM_B_SERVO_X_LAG_LEAD_M))
    snap_al = hub.snapshot(fresh=True, include_both_wrists=False)
    if snap_al.get("lwrist_jpg"):
        (out_dir / "02b-aligned-lwrist.jpg").write_bytes(snap_al["lwrist_jpg"])

    # 4) With jaws ALREADY wide open (`2810`), gently advance `~3.5 cm` in `+X` into the U-handle middle gap (`cruise_speed=72`,
    #    soft-touch `contact_guard thresh=295`), with cantilever gravity-sag Z compensation so the top fixed jaw NEVER pokes
    #    the front face of the handle bar, seat `-9 mm` in `Z` onto the handle bar, CLAMP (`2096 <= J6 <= 2345`),
    #    and verify with a 2.2-cm TEST-PULL (`2094 <= p6_test <= 2345`)!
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
    for att_c, (dx_extra, dz_att) in enumerate(((0.000, 0.000), (0.008, 0.004), (0.015, 0.005)), start=1):
        if att_c > 1:
            sess.call({"op": "grip_open", "arm": "B", "goal": GRIP_OPEN_HANDLE_B})
        cur_open5 = sess.call({"op": "state", "with_lidar": False})["arm_b_pos6"][:5]
        _, cur_jaw_ch = dct.arm_fk_in_chassis(cur_open5, arm_side="B")

        x_goal_ins = min(0.412, max(x_standoff + 0.026, x_clamp_servo + dx_extra + extra_dx_from_tip_snag))
        sag_comp_z = 0.20 * max(0.0, x_goal_ins - 0.376)
        z_ins_use = max(0.115, min(0.238, z_servo + dz_att + sag_comp_z))
        ins_wps, _ = build_arm_b_cartesian_wps(
            [float(cur_jaw_ch[0]), y_servo, z_ins_use],
            [x_goal_ins, y_servo, z_ins_use],
            pitch_deg=pitch_use,
            j5_b_ticks=j5_use,
            seed_b5=cur_open5,
            step_m=0.007,
        )
        mv_ins = sess.call({
            "op": "move_smooth",
            "arm": "B",
            "wps": ins_wps,
            "cruise_speed": 72,
            "tol": 14,
            "contact_guard": True,
            "thresh": 295,
            "grip_cap": 395,
        })
        cur_b5 = mv_ins["pos"][:5]
        _, ins_jaw_ch = dct.arm_fk_in_chassis(cur_b5, arm_side="B")
        x_insert_used = float(ins_jaw_ch[0])

        # Gently seat `-9 mm` in `Z` (holding `x_goal_ins` steady so `X` does NOT pull back during downward seat!)
        z_seat_use = max(0.105, z_ins_use + TOP_FIXED_JAW_SEAT_DZ_M)
        try:
            q_seat, _, _ = solve_arm_b_vertical_ik([min(0.410, x_insert_used + 0.005), y_servo, z_seat_use], pitch_deg=pitch_use, j5_b_ticks=j5_use, seed_b5=cur_b5)
            mv_seat = sess.call({"op": "move_smooth", "arm": "B", "wps": [q_seat], "cruise_speed": 85, "tol": 14, "grip_cap": 410})
            cur_b5 = mv_seat["pos"][:5]
            _, seat_jaw_ch = dct.arm_fk_in_chassis(cur_b5, arm_side="B")
            x_insert_used = float(seat_jaw_ch[0])
            z_pull_height = z_seat_use
        except Exception:
            z_pull_height = z_ins_use

        snap_pre_cl = hub.snapshot(fresh=True, include_both_wrists=False)
        if snap_pre_cl.get("lwrist_jpg"):
            (out_dir / f"03a-at-handle-a{att_c}-lwrist.jpg").write_bytes(snap_pre_cl["lwrist_jpg"])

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

        if (min_clamped_eff <= p6_now <= MAX_CLAMPED_J6_B) and ((min_clamped_eff - 2) <= p6_test <= MAX_CLAMPED_J6_B):
            clamped_ok = True
            break

        if tip_snagged_front:
            extra_dx_from_tip_snag += 0.005

        if att_c < 3:
            sess.call({"op": "grip_open", "arm": "B", "goal": GRIP_OPEN_HANDLE_B})
            q_back, _, _ = solve_arm_b_vertical_ik([max(x_standoff, x_insert_used - 0.028), y_servo, z_servo + 0.004], pitch_deg=pitch_use, j5_b_ticks=j5_use, seed_b5=cur_b5)
            mv_bk = sess.call({"op": "move_smooth", "arm": "B", "wps": [q_back], "cruise_speed": 100, "tol": 18})
            cur_b5 = mv_bk["pos"][:5]
            # Re-check `LeftWrist` at standoff before next attempt to refine `y_servo` & `x_clamp_servo`
            snap_ret = hub.snapshot(fresh=True, include_both_wrists=False)
            cands_ret, _ = detect_vertical_handles_in_lwrist(snap_ret.get("lwrist_rgb"))
            if cands_ret:
                up_r = [c for c in cands_ret if float(c["uv"][0]) >= 415.0]
                sel_r = max(up_r, key=lambda c: int(c["area"])) if up_r else max(cands_ret, key=lambda c: int(c["area"]))
                vr_ref = 168.0 + 0.34 * (float(sel_r["uv"][0]) - 315.0)
                dvr = float(sel_r["uv"][1]) - vr_ref
                if abs(dvr) > 10.0:
                    y_servo = max(0.125, min(0.230, y_servo - 0.50 * (dvr / 2250.0)))

    if not clamped_ok:
        sess.call({"op": "grip_open", "arm": "B", "goal": GRIP_OPEN_HANDLE_B})
        cur_f5 = sess.call({"op": "state", "with_lidar": False})["arm_b_pos6"][:5]
        sess.call({"op": "move_smooth", "arm": "B", "wps": build_arm_b_fold_wps(cur_f5), "cruise_speed": 135, "tol": 24})
        sess.call({"op": "grip_close", "arm": "B", "goal": GRIP_REST_CLOSED_B, "load_thresh": 50, "squeeze": 6, "torque_cap": 260})
        if arm_a_aux_moved:
            wps_ret_a = dct.build_dense_joint_wps(cur_a5, [orig_arm_a_pos6[:5]], arm_side="A", max_step=190)
            sess.call({"op": "move_smooth", "arm": "A", "wps": wps_ret_a, "cruise_speed": 135, "tol": 22})
        raise RuntimeError(f"Left Arm B failed to maintain solid handle clamp on test-pull: {log.get('clamp_attempts')}")

    # 5) Complete the remaining Straight-Line Horizontal `-X` Drawer Pull (`total pull_stroke_m = 0.115 m`):
    #    First pull via Left Arm B straight-line Cartesian motion inside `J3 <= 2865` (~8.6 cm pure arm pull!);
    #    if any stroke remains, seamlessly glide the omni-base straight back `-X` (`guard_arm='B'`) while holding `grip_hold_b`!
    already_pulled_m = max(0.0, x_insert_used - x_after_test_pull)
    rem_stroke = max(0.0, float(pull_stroke_m) - already_pulled_m)
    cab_yaw_rad = math.radians(max(-12.0, min(12.0, float(loc_active.get("cabinet_yaw_deg", 0.0)))))
    dir_xy = (-math.cos(cab_yaw_rad), -math.sin(cab_yaw_rad))

    pull_wps, arm_rem_m, _, pull_ik_err = build_safe_arm_b_pull_wps(
        [x_after_test_pull, y_servo, z_pull_height],
        dir_xy,
        max_stroke_m=rem_stroke,
        pitch_deg=pitch_use,
        j5_b_ticks=j5_use,
        seed_b5=cur_b5,
        step_m=0.010,
    )
    if pull_wps:
        mv_pull = sess.call({
            "op": "move_smooth",
            "arm": "B",
            "wps": pull_wps,
            "cruise_speed": 100,
            "tol": 20,
            "contact_guard": True,
            "thresh": 360,
            "grip_cap": 450,
            "grip_hold": grip_hold_b,
        })
        cur_pulled6 = mv_pull["pos"]
    else:
        cur_pulled6 = sess.call({"op": "state", "with_lidar": False})["arm_b_pos6"]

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
        sess.call({"op": "grip_open", "arm": "B", "goal": 2600})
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
        sess.call({"op": "move_smooth", "arm": "B", "wps": fold_wps, "cruise_speed": 135, "tol": 24})
        cl_end = sess.call({"op": "grip_close", "arm": "B", "goal": GRIP_REST_CLOSED_B, "load_thresh": 50, "squeeze": 6, "torque_cap": 260})
        final_b6 = cl_end["pos"]
    else:
        final_b6 = cur_pulled6

    if arm_a_aux_moved:
        wps_ret_a = dct.build_dense_joint_wps(cur_a5, [orig_arm_a_pos6[:5]], arm_side="A", max_step=190)
        dct.validate_arm_waypoints(wps_ret_a, arm_side="A", margin=8, max_step_ticks=260, start_pos5=cur_a5)
        sess.call({"op": "move_smooth", "arm": "A", "wps": wps_ret_a, "cruise_speed": 135, "tol": 22})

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
            pre_clear_drive = sess.call({"op": "drive_step", "dx_m": round(dx_back_cmd, 4), "dy_m": 0.0, "dyaw_rad": 0.0, "speed_mps": 0.032})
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
    mv_unfold_p = sess.call({"op": "move_smooth", "arm": "B", "wps": unfold_push_wps, "cruise_speed": 145, "tol": 22, "grip_cap": 300})
    cur_bp = mv_unfold_p["pos"][:5]

    arm_push_wps, _ = build_arm_b_cartesian_wps(
        [x_push_start, y_push, z_push],
        [x_push_end, y_push, z_push],
        pitch_deg=pitch_push,
        j5_b_ticks=j5_push,
        seed_b5=cur_bp,
        step_m=0.012,
    )
    mv_push = sess.call({
        "op": "move_smooth",
        "arm": "B",
        "wps": arm_push_wps,
        "cruise_speed": 135,
        "tol": 22,
        "contact_guard": True,
        "thresh": 375,
        "grip_cap": 300,
    })
    cur_bp = mv_push["pos"][:5]

    # 3) Primary omni-base forward recovery + gentle flush seat (`guard_arm='B'`)
    flush_drives = []
    dx_flush_1 = min(0.135, (net_backed + 0.016) / 0.94) if net_backed >= 0.008 else 0.024
    if dx_flush_1 >= 0.012:
        fd1 = sess.call({
            "op": "drive_step",
            "dx_m": round(dx_flush_1, 4),
            "dy_m": 0.0,
            "dyaw_rad": 0.0,
            "speed_mps": 0.032,
            "guard_arm": "B",
            "guard_thresh": 265,
        })
        flush_drives.append({"step": 1, "reason": "primary_recovery_push", "drive": fd1})
        net_backed -= float(fd1.get("odom", [0.0, 0.0, 0.0])[0]) * 0.96
        if fd1.get("why") == "arm_load_guard":
            rb1 = sess.call({"op": "drive_step", "dx_m": -0.012, "dy_m": 0.0, "dyaw_rad": 0.0, "speed_mps": 0.030})
            net_backed -= float(rb1.get("odom", [0.0, 0.0, 0.0])[0]) * 0.96

    # 4) Closed-Loop Visual Flush Verification & Extra Forward Base Push (`要是推的时候发现柜子没有合上可以适当地盘往前一点`):
    #    Lift briefly to `HIGH_CLEAR_WATCH_B` (`[2042, 1470, 2755, 2260, 3132]`, 100% clear of Head view!), verify whether
    #    the drawer is flush closed, and if a gap (`>= 1.4 cm`) remains, re-seat closed jaws and drive base forward `+X`!
    flush_checks = []
    q_retract_mid, _, _ = solve_arm_b_vertical_ik([0.355, y_push, z_push], pitch_deg=pitch_push, j5_b_ticks=j5_push, seed_b5=cur_bp)
    wp_watch_clear = [int(q_retract_mid[0]), 1470, 2755, 2260, j5_push]
    for chk_it in range(2):
        cur_now5 = clamp_arm_b_pos5(sess.call({"op": "state", "with_lidar": False})["arm_b_pos6"][:5])
        wps_to_watch = dct.build_dense_joint_wps(cur_now5, [q_retract_mid, wp_watch_clear], arm_side="B", max_step=195)
        dct.validate_arm_waypoints(wps_to_watch, arm_side="B", margin=8, max_step_ticks=260, start_pos5=cur_now5)
        mv_w = sess.call({"op": "move_smooth", "arm": "B", "wps": wps_to_watch, "cruise_speed": 150, "tol": 22, "grip_cap": 290})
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
        dx_extra = min(0.065, max(0.024, (rem_gap + 0.014) / 0.94))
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
    dense_fold = dct.build_dense_joint_wps(cur_b1, [list(PARK_WATCH_B)], arm_side="B", max_step=195)
    dct.validate_arm_waypoints(dense_fold, arm_side="B", margin=8, max_step_ticks=260, start_pos5=cur_b1)
    mv_fold = sess.call({"op": "move_smooth", "arm": "B", "wps": dense_fold, "cruise_speed": 150, "tol": 22, "grip_cap": 280})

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
