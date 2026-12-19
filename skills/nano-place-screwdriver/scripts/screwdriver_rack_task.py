#!/usr/bin/env python3
"""Adora Nano Right-Arm Screwdriver Black-Collar Visual-Servo Pick & Perforated-Rack Insertion Controller.

Key Engineering Design (`AGENTS.md`):
- Targets the matte-black rubber collar/neck (`黑色护手颈部`, concave rubber waist between the cyan grip and silver shaft)
  using a 2-stage closed-loop Eye-in-Hand RightWrist camera pipeline:
  1) Coarse 3D ray offset at `SCREW_OBS_STANDBY_A` directly on the segmented black collar (`detect_black_collar_2d`).
  2) Close-up top-down visual servoing at `+2.4 cm` safe clearance hover (`pitch = -85 deg`, open jaws `2082`),
     aligning the black collar pixel center to `(348, 268)` + computing perpendicular wrist roll `J5` via
     `aik.compute_j5_for_object_axis`, followed by an optional in-jaw `(368, 390)` micro-refinement before clamping.
- High-force anti-foldback clamping (`torque_cap = 650, load_thresh = 175, squeeze = 38`, refreshed every `1.05 s < 2.0 s`
  STS3215 overload foldback timer) locks the jaws into the concave black rubber neck without slipping.
- Coaxial straight-line vertical dual-hole insertion below `ANCHOR_B_HOVER_HOLE` (`X=0.4314m, Y=-0.1036m` locked to `<0.2mm`),
  controlled release (`1785`), `+12.6 cm` straight-vertical retract (`Z -> +0.295m` at locked `J1=1800..1801`), and smooth fold home.
- Zero Left Arm B involvement (`PORT_B` 100% untouched), with continuous 3D active Head-gaze tracking on Right Arm A.
"""
import argparse
import json
import math
import pathlib
import sys
import time

import numpy as np

THIS_DIR = pathlib.Path(__file__).resolve().parent
if str(THIS_DIR) not in sys.path:
    sys.path.insert(0, str(THIS_DIR))

import drawer_cup_task as dct
import cv2


# ---------------------------------------------------------------------------
# 1. Calibrated Anchors & Joint Trajectories (`screwdriver-20261218-103033` + Black-Collar Calibration)
# ---------------------------------------------------------------------------
SCREW_OBS_STANDBY_A = [2034, 937, 3123, 2465, 2093]
SCREW_PARK_END_A = [2017, 935, 3125, 2572, 2092]

GRIP_OPEN_SCREW_A = 2145
GRIP_CLOSE_GOAL_SCREW_A = 968
GRIP_RELEASE_IN_RACK_A = 1785
GRIP_EMPTY_PARK_A = 968

SCREW_GRIP_TORQUE_CAP = 650
SCREW_GRIP_LOAD_THRESH = 205
SCREW_GRIP_SQUEEZE = 44
SCREW_GRIP_HOLD_CFG = {
    "min_goal": GRIP_CLOSE_GOAL_SCREW_A,
    "squeeze": SCREW_GRIP_SQUEEZE,
    "relief": 12,
    "torque_cap": SCREW_GRIP_TORQUE_CAP,
}

# Energized standby reference for the matte-black rubber collar (`110040/01-screw-locate-rwrist.jpg` -> `uv_black=(400.2, 152.2)`)
REF_OBS_POSE_103033 = [2034, 937, 3123, 2465, 2093]
REF_BLACK_COLLAR_UV_103033 = (400.2, 152.2)
BOX_HANDLE_Z_CHASSIS_M = 0.172

# User-demonstrated open-jaw solid-handle grasp reference (`z_rk = -0.1312`, `Z_chassis = +0.0726 m`):
# Places jaw tips ~1.1..1.2 cm clear above cardboard box (zero box contact!) AND 4..5 mm below the 16 mm widest equator
# of the 32 mm handle for positive mechanical form-closure capture (prevents upper-hemisphere wedge slip!).
ANCHOR_A_PRE_OPEN_A = [2039, 1140, 3124, 2457, 2093]
ANCHOR_A_BLACK_COLLAR_RK = [0.2685, -0.0162, -0.1312]
ANCHOR_A_GRASP = [
    int(v)
    for v in dct.aik.solve_pose_ik(
        ANCHOR_A_BLACK_COLLAR_RK,
        pitch_deg=-85.0,
        j5_ticks=2092,
        seed_pos5=[2093, 2415, 1855, 2805, 2092],
        allow_pitch_relax=True,
    )[0]
]
GRASP_PITCH_DEG_REF = -85.0
GRASP_J5_REF = 2092

HOVER_HI_DZ_M = 0.056
HOVER_SERVO_DZ_M = 0.026
HOVER_LEFT_PREBIAS_DY_M = 0.028

# Smooth human-demonstrated approach waypoints from `ANCHOR_A_PRE_OPEN_A` into high left-clear hover above the screwdriver
SCREW_FLUID_APPROACH_TO_HOVER_KFS = [
    [2043, 1520, 2715, 2463, 2091],
    [2055, 1765, 2320, 2464, 2091],
    [2055, 1940, 2195, 2610, 2091],
]

# Differential 3D RightWrist-triangulated Row-2 Rightmost-1st Circular Hole (`第二排右侧第 1 个圆孔`) plumb-vertical column:
# 1) High lift & high hover at `Z_chassis = +0.420 m` (`+12.5 cm` tip clearance above rack -> impossible to touch rack during translation!),
#    where Head camera runs CLOSED-LOOP VERTICALITY SERVOING (`J4` wrist pitch relative to live gravity plumb mullion) + hole `(X, Y)` localization!
# 2) Pre-entry mouth alignment at `Z_chassis = +0.328 m` (`tip +3.0 cm` CLEAR ABOVE rack top plate) for sub-2mm tip-to-hole centering!
# 3) Plumb-vertical coaxial dual-plate insertion to `Z_chassis = +0.236 m` (`~6.1 cm` shaft seated cleanly through upper & lower Row-2 holes).
RACK_HOLE_TARGET_RK = [0.3425, 0.0955, 0.0422]
RACK_REF_PITCH_DEG = 10.50
RACK_REF_J5_TICKS = 2065
RACK_ALIGN_GIMBAL = (2144, 2422)
RACK_REF_ROW2_RIGHT1_UV_2422 = (415.8, 355.5)
RACK_REF_SILL_Y_2422 = 328
RACK_REF_HOLE_UV_2422 = RACK_REF_ROW2_RIGHT1_UV_2422


def solve_rack_coaxial_ladder(xy_arm=(RACK_HOLE_TARGET_RK[0], RACK_HOLE_TARGET_RK[1]), pitch_deg=RACK_REF_PITCH_DEG, j5_ticks=RACK_REF_J5_TICKS):
    """Solve plumb-vertical coaxial Row-2 Rightmost-1st Hole ladder at `(x_arm, y_arm)` from `Z_chassis = +0.425 m` to `+0.246 m`
    with progressive forearm anti-sag pitch compensation (`+0.0 .. +1.4 deg`) on the deepest insertion waypoints!
    """
    x_a = max(0.3050, min(0.3680, float(xy_arm[0])))
    y_a = max(0.0680, min(0.1580, float(xy_arm[1])))
    p_cmd = max(-4.0, min(16.0, float(pitch_deg)))
    z_base = float(dct.mcl.A_IN_CHASSIS[2])
    seed = [1810, 1480, 2320, 2220, int(j5_ticks)]
    pts = []
    for z_ch, sag_comp in ((0.425, 0.0), (0.385, 0.3), (0.352, 0.6), (0.312, 0.9), (0.278, 1.2), (0.246, 1.4)):
        q_sol, _, _ = dct.aik.solve_pose_ik(
            [x_a, y_a, z_ch - z_base],
            pitch_deg=max(-4.0, min(16.5, p_cmd + sag_comp)),
            j5_ticks=int(j5_ticks),
            seed_pos5=seed,
            allow_pitch_relax=True,
        )
        q_int = [int(v) for v in q_sol]
        pts.append(q_int)
        seed = q_int
    j1_col = pts[2][0]
    for wp in pts:
        wp[0] = j1_col
    dct.validate_arm_waypoints(pts, arm_side="A", margin=8, max_step_ticks=420)
    return pts[0], pts[2], pts[-1], pts[1:]


ANCHOR_B_HOVER_HOLE, ANCHOR_B_LOW_ALIGN_HOLE, ANCHOR_C_INSERTED, SCREW_VERTICAL_INSERT_KFS = solve_rack_coaxial_ladder()

# 1) Climb straight UP to `Z = +0.405 m` directly over the cardboard box FIRST (locked `J1`, zero swing toward rack),
# 2) Then translate horizontally at `Z = +0.405 m` (`+11.5 cm` 15cm-tip clearance above rack!) to `ANCHOR_B_HOVER_HOLE`.
SCREW_BOX_VERTICAL_LIFT_REF_KFS = [
    [2093, 2240, 1820, 2680, 2092],
    [2093, 1960, 2020, 2500, 2092],
    [2093, 1685, 2220, 2410, 2093],
    [2093, ANCHOR_B_HOVER_HOLE[1], ANCHOR_B_HOVER_HOLE[2], ANCHOR_B_HOVER_HOLE[3], RACK_REF_J5_TICKS],
]
SCREW_HIGH_TRANSLATE_TO_HOLE_REF_KFS = [
    [1994, ANCHOR_B_HOVER_HOLE[1], ANCHOR_B_HOVER_HOLE[2], ANCHOR_B_HOVER_HOLE[3], 2070],
    [1895, ANCHOR_B_HOVER_HOLE[1], ANCHOR_B_HOVER_HOLE[2], ANCHOR_B_HOVER_HOLE[3], 2067],
    ANCHOR_B_HOVER_HOLE,
]
SCREW_LIFT_AND_SWING_TO_HOVER_KFS = SCREW_BOX_VERTICAL_LIFT_REF_KFS + SCREW_HIGH_TRANSLATE_TO_HOLE_REF_KFS

# Coaxial straight-vertical retract (`Z: +0.192 -> +0.405 m` = `+21.3 cm` straight UP at locked `J1` with jaws OPEN)
SCREW_LIFT_STRAIGHT_UP_CLEAR_KFS = list(reversed(SCREW_VERTICAL_INSERT_KFS[:-1])) + [ANCHOR_B_HOVER_HOLE]

# High horizontal turn (`Z = +0.405 m`) back to initial box-facing angle (`J1 = 2039..2045`) BEFORE closing gripper jaws!
SCREW_TURN_TO_BOX_INITIAL_ANGLE_KFS = [
    [1920, ANCHOR_B_HOVER_HOLE[1], ANCHOR_B_HOVER_HOLE[2], ANCHOR_B_HOVER_HOLE[3], 2078],
    [2045, 1585, 2380, 2390, 2092],
    [2044, 1365, 2755, 2425, 2092],
    ANCHOR_A_PRE_OPEN_A,
]

# Final settle into folded standby AFTER gripper jaws have closed at the box-facing angle
SCREW_FOLD_AFTER_GRIP_CLOSE_KFS = [
    [2015, 935, 3121, 2490, 2091],
    SCREW_PARK_END_A,
]
SCREW_NATURAL_TURN_AND_FOLD_HOME_KFS = SCREW_TURN_TO_BOX_INITIAL_ANGLE_KFS + SCREW_FOLD_AFTER_GRIP_CLOSE_KFS


# ---------------------------------------------------------------------------
# 2. Cyan Handle + Direct Matte-Black Rubber Collar Visual Detector
# ---------------------------------------------------------------------------
def detect_cyan_handle_2d(rgb, roi_box=(30, 0, 638, 478), min_area=200):
    """Detect the vivid cyan-teal plastic screwdriver grip (`H in [82..105], S >= 85, V >= 95`)."""
    if rgb is None:
        return None
    hsv = cv2.cvtColor(rgb, cv2.COLOR_RGB2HSV)
    mask = (
        (hsv[:, :, 0] >= 82)
        & (hsv[:, :, 0] <= 105)
        & (hsv[:, :, 1] >= 85)
        & (hsv[:, :, 2] >= 95)
    ).astype(np.uint8) * 255
    if roi_box is not None:
        x0, y0, x1, y1 = [int(v) for v in roi_box]
        cropped = np.zeros_like(mask)
        cropped[max(0, y0) : min(mask.shape[0], y1), max(0, x0) : min(mask.shape[1], x1)] = mask[
            max(0, y0) : min(mask.shape[0], y1), max(0, x0) : min(mask.shape[1], x1)
        ]
        mask = cropped
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, np.ones((7, 7), np.uint8))
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((5, 5), np.uint8))
    num, labels, stats, centroids = cv2.connectedComponentsWithStats(mask)
    best = None
    best_score = -1e9
    for lbl in range(1, num):
        x, y, w, h, area = [int(v) for v in stats[lbl]]
        if area < int(min_area) or w < 14 or h < 16:
            continue
        aspect = h / float(max(w, 1))
        if not (0.45 <= aspect <= 7.0):
            continue
        cu, cv_pt = float(centroids[lbl][0]), float(centroids[lbl][1])
        border_pen = 1800.0 if x <= 3 else 0.0
        score = float(area) - 2.0 * abs(cu - 440.0) - border_pen
        if score > best_score:
            pts = np.column_stack(np.where(labels == lbl))
            vx_p, vy_p = 0.0, 1.0
            if len(pts) >= 20:
                cov = np.cov(pts[:, 1], pts[:, 0])
                _, eigvecs = np.linalg.eigh(cov)
                vx_p, vy_p = float(eigvecs[0, 1]), float(eigvecs[1, 1])
                if vy_p < 0:
                    vx_p, vy_p = -vx_p, -vy_p
            angle_deg = round(math.degrees(math.atan2(vx_p, max(1e-6, vy_p))), 2)
            bot_pts = pts[pts[:, 0] >= (y + int(0.78 * h))]
            u_collar = float(np.median(bot_pts[:, 1])) if len(bot_pts) >= 5 else cu
            v_med = float(np.median(hsv[:, :, 2][labels == lbl]))
            best_score = score
            best = {
                "source": "cyan_handle_hsv",
                "bbox": [x, y, x + w, y + h],
                "area": area,
                "uv_centroid": [round(cu, 1), round(cv_pt, 1)],
                "uv_clamp": [round(cu, 1), round(float(y + 0.55 * h), 1)],
                "uv_collar": [round(u_collar, 1), round(float(y + h), 1)],
                "axis_unit": [round(vx_p, 4), round(vy_p, 4)],
                "cyan_v_med": round(v_med, 1),
                "width_px": w,
                "height_px": h,
                "shaft_tilt_deg": angle_deg,
            }
    return best


def detect_black_collar_2d(rgb, roi_box=(30, 0, 638, 478), min_cyan_area=200):
    """Directly segment the matte-black rubber collar/neck (`黑色护手部分`) immediately ahead of the cyan handle."""
    det_c = detect_cyan_handle_2d(rgb, roi_box=roi_box, min_area=min_cyan_area)
    if det_c is None:
        return None
    hsv = cv2.cvtColor(rgb, cv2.COLOR_RGB2HSV)
    h_im, w_im = rgb.shape[:2]
    h_ch, s_ch, v_ch = hsv[:, :, 0], hsv[:, :, 1], hsv[:, :, 2]

    x0, y0, x1, y1 = det_c["bbox"]
    w_c = max(14, int(det_c["width_px"]))
    u_j, v_j = float(det_c["uv_collar"][0]), float(det_c["uv_collar"][1])
    vx_p, vy_p = float(det_c["axis_unit"][0]), float(det_c["axis_unit"][1])
    v_cyan_med = float(det_c.get("cyan_v_med", 140.0))

    pad_x = max(24, int(round(0.62 * w_c)))
    sx0 = max(0, int(round(u_j - pad_x)))
    sx1 = min(w_im, int(round(u_j + pad_x)))
    sy0 = max(0, int(round(v_j - max(5, 0.06 * w_c))))
    sy1 = min(h_im, int(round(v_j + max(36, 0.72 * w_c))))

    if (sy1 - sy0) >= 6 and (sx1 - sx0) >= 10:
        sub_h = h_ch[sy0:sy1, sx0:sx1]
        sub_s = s_ch[sy0:sy1, sx0:sx1]
        sub_v = v_ch[sy0:sy1, sx0:sx1]
        is_tan_box = (sub_h >= 8) & (sub_h <= 42) & (sub_v >= 88)
        is_white_jaw = (sub_s <= 58) & (sub_v >= 165)
        is_pure_cyan = (sub_h >= 82) & (sub_h <= 104) & (sub_s >= 95) & (sub_v >= max(108, int(0.82 * v_cyan_med)))
        black_collar = (sub_v <= max(116, int(0.88 * v_cyan_med))) & (~is_tan_box) & (~is_white_jaw) & (~is_pure_cyan)

        bmask = (black_collar.astype(np.uint8)) * 255
        bmask = cv2.morphologyEx(bmask, cv2.MORPH_CLOSE, np.ones((5, 5), np.uint8))
        bmask = cv2.morphologyEx(bmask, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))

        # Trim thin metal shaft rows below the flared black guard ring
        min_w = max(9, int(round(0.32 * w_c)))
        row_w = (bmask > 0).sum(axis=1)
        seen_collar = False
        for ri in range(len(row_w)):
            if row_w[ri] >= min_w:
                seen_collar = True
            elif seen_collar and ri >= 5:
                bmask[ri:, :] = 0
                break

        bnum, _, bstats, bcent = cv2.connectedComponentsWithStats(bmask)
        best_b = None
        best_bsc = -1e9
        for bl in range(1, bnum):
            bx, by, bw, bh, barea = [int(v) for v in bstats[bl]]
            if barea < max(45, int(0.04 * w_c * w_c)) or bw < min_w or bh < 5:
                continue
            gu = sx0 + float(bcent[bl][0])
            gv = sy0 + float(bcent[bl][1])
            sc = float(barea) - 3.5 * abs(gu - (u_j + 0.25 * w_c * vx_p)) - 2.0 * abs(gv - (v_j + 0.28 * w_c))
            if sc > best_bsc:
                best_bsc = sc
                best_b = {
                    "source": "black_collar_direct",
                    "uv_black": [round(gu, 1), round(gv, 1)],
                    "bbox_black": [sx0 + bx, sy0 + by, sx0 + bx + bw, sy0 + by + bh],
                    "area_black": barea,
                    "uv_cyan_junction": [round(u_j, 1), round(v_j, 1)],
                    "shaft_tilt_deg": det_c["shaft_tilt_deg"],
                    "axis_unit": det_c["axis_unit"],
                    "cyan": det_c,
                }
        if best_b is not None:
            above_off = 0.33 * float(w_c)
            u_abv = float(max(4.0, min(w_im - 4.0, u_j - above_off * vx_p)))
            v_abv = float(max(4.0, min(h_im - 4.0, v_j - above_off * vy_p)))
            best_b["uv_above_black"] = [round(u_abv, 1), round(v_abv, 1)]
            return best_b

    off = max(11.0, 0.30 * w_c)
    gu = float(max(4.0, min(w_im - 4.0, u_j + off * vx_p)))
    gv = float(max(4.0, min(h_im - 2.0, v_j + off * vy_p)))
    above_off = 0.33 * float(w_c)
    u_abv = float(max(4.0, min(w_im - 4.0, u_j - above_off * vx_p)))
    v_abv = float(max(4.0, min(h_im - 4.0, v_j - above_off * vy_p)))
    return {
        "source": "black_collar_axis_est",
        "uv_black": [round(gu, 1), round(gv, 1)],
        "uv_above_black": [round(u_abv, 1), round(v_abv, 1)],
        "bbox_black": [int(gu - 0.3 * w_c), int(v_j), int(gu + 0.3 * w_c), int(min(h_im, v_j + 2 * off))],
        "area_black": 0,
        "uv_cyan_junction": [round(u_j, 1), round(v_j, 1)],
        "shaft_tilt_deg": det_c["shaft_tilt_deg"],
        "axis_unit": det_c["axis_unit"],
        "cyan": det_c,
    }


def detect_rack_row2_right1_hole_head(head_rgb):
    """Segment the white 2-tier perforated screwdriver rack upper plate in Head camera (`640x480`)
    and localize the user-circled Row-2 Rightmost-1st Circular Hole (`第二排右侧第 1 个圆孔`, `(u_hole, v_hole)`).
    """
    if head_rgb is None:
        return None
    gray = cv2.cvtColor(head_rgb, cv2.COLOR_RGB2GRAY)
    hsv = cv2.cvtColor(head_rgb, cv2.COLOR_RGB2HSV)
    # Unoccluded left window sill (`x=60..155`) cleanly separates window glass reflections from table-level white rack
    sill_left = np.median(gray[220:425, 60:155], axis=1)
    s_idx = np.where(sill_left < 52)[0]
    y_sill_top = int(220 + s_idx[0]) if len(s_idx) > 0 else 295

    white = ((hsv[:, :, 1] <= 52) & (gray >= 118)).astype(np.uint8) * 255
    white[: max(240, y_sill_top - 6), :] = 0
    white[472:, :] = 0
    white[:, :80] = 0
    white[:, 525:] = 0

    tier_closed = cv2.morphologyEx(white, cv2.MORPH_CLOSE, np.ones((7, 35), np.uint8))
    tier_closed = cv2.morphologyEx(tier_closed, cv2.MORPH_OPEN, np.ones((5, 15), np.uint8))
    num, _, stats, _ = cv2.connectedComponentsWithStats(tier_closed)
    tiers = []
    for l in range(1, num):
        x, y, w, h, a = [int(v) for v in stats[l]]
        if a >= 1500 and 170 <= w <= 360 and y <= 410:
            tiers.append((y, x, w, h, a))
    if not tiers:
        return None
    tiers.sort()
    py, px, pw, ph, _ = tiers[0]
    upper_y1 = py + min(54, max(42, ph))

    plate_roi = np.zeros_like(gray)
    plate_roi[py + 2 : upper_y1 - 1, px + 8 : px + pw - 5] = 1
    blur = cv2.GaussianBlur(gray, (31, 31), 0)
    dark_holes = ((gray.astype(int) < blur.astype(int) - 10) & (gray <= 156) & (plate_roi > 0)).astype(np.uint8) * 255

    hnum, _, hstats, hcent = cv2.connectedComponentsWithStats(dark_holes)
    holes = []
    for hl in range(1, hnum):
        hx, hy, hw, hh, ha = [int(v) for v in hstats[hl]]
        cu, cv_pt = float(hcent[hl][0]), float(hcent[hl][1])
        aspect = hw / float(max(hh, 1))
        # Exclude left/right rectangular handle cutouts (`> 0.855 * pw` or `hh > 10`)
        if cu < px + 0.13 * pw or cu > px + 0.855 * pw:
            continue
        if 8 <= ha <= 145 and 4 <= hw <= 22 and 2 <= hh <= 10 and (0.65 <= aspect <= 4.0):
            holes.append({"u": round(cu, 1), "v": round(cv_pt, 1), "a": ha, "wh": [hw, hh]})

    # 1) Anchor on Row-1 Front-Right Largest Hole (`~80.5%` across plate width)
    r1_cands = [
        h for h in holes if h["u"] >= px + 0.65 * pw and h["v"] >= py + 0.35 * (upper_y1 - py) and h["a"] >= 38
    ]
    if not r1_cands:
        return None
    r1_cands.sort(key=lambda h: 2.5 * h["v"] + 1.2 * h["u"] + 0.5 * h["a"], reverse=True)
    r1 = r1_cands[0]

    # 2) Directly localize Row-2 Rightmost-1st Circular Hole right behind Row-1 Rightmost-1st Hole
    r2_cands = [
        h for h in holes if (-18.0 <= (h["v"] - r1["v"]) <= -5.0) and (-20.0 <= (h["u"] - r1["u"]) <= +8.0)
    ]
    if r2_cands:
        r2_cands.sort(key=lambda h: h["u"] + 0.25 * h["a"], reverse=True)
        r2 = r2_cands[0]
        src = "direct_row2_right1"
    else:
        r2 = {"u": round(r1["u"] - 10.5, 1), "v": round(r1["v"] - 9.8, 1), "a": 0, "wh": [0, 0]}
        src = "est_from_row1_right1"

    return {
        "source": src,
        "y_sill_top": y_sill_top,
        "rack_bbox": [px, py, px + pw, upper_y1],
        "hole_uv": [r2["u"], r2["v"]],
        "row1_right1_uv": [r1["u"], r1["v"]],
        "hole_area": r2["a"],
        "hole_wh": r2["wh"],
    }


detect_rack_front_right_large_hole_head = detect_rack_row2_right1_hole_head


def detect_hanging_screwdriver_tip_head(head_rgb, search_u_range=(280, 535), min_v=68, max_v=362):
    """Detect the hanging thin metallic screwdriver shaft line `u = a*v + b` and bottom tip `(u_tip, v_tip)`
    in Head camera (`640x480`), rejecting wide (`~26 px`) dark window mullions and dark horizontal window sill rows.
    """
    if head_rgb is None:
        return None
    gray = cv2.cvtColor(head_rgb, cv2.COLOR_RGB2GRAY)
    u0, u1 = max(12, int(search_u_range[0])), min(head_rgb.shape[1] - 12, int(search_u_range[1]))
    shaft_pts = []
    for y in range(max(10, int(min_v)), min(int(max_v), head_rgb.shape[0] - 4)):
        if float(np.median(gray[y, u0:u1])) < 95.0:
            continue
        row = gray[y, u0 - 8 : u1 + 8].astype(float)
        if len(row) < 22:
            continue
        mid = row[8:-8]
        contrast = np.minimum(row[:-16] - mid, row[16:] - mid)
        bi = int(np.argmax(contrast))
        # Reject wide (`~26 px`) dark architectural window mullion borders (`row[bi+8 +/- 7]` staying dark on one side)
        if contrast[bi] >= 16.0 and mid[bi] <= 138.0:
            left_bright = float(np.max(row[max(0, bi) : bi + 7]))
            right_bright = float(np.max(row[bi + 10 : min(len(row), bi + 17)]))
            if min(left_bright, right_bright) - mid[bi] >= 16.0:
                shaft_pts.append((u0 + bi, y, float(contrast[bi])))
    if len(shaft_pts) < 10:
        return None
    pts = np.array(shaft_pts, dtype=float)
    med_x = float(np.median(pts[:, 0]))
    inliers = pts[np.abs(pts[:, 0] - med_x) <= 22.0]
    if len(inliers) < 8:
        return None
    a, b = np.polyfit(inliers[:, 1], inliers[:, 0], 1)
    line_inliers = inliers[np.abs(inliers[:, 0] - (a * inliers[:, 1] + b)) <= 4.0]
    if len(line_inliers) < 8:
        return None
    a, b = np.polyfit(line_inliers[:, 1], line_inliers[:, 0], 1)
    v_tip = float(np.percentile(line_inliers[:, 1], 97))
    if v_tip < 165.0:
        return None
    u_tip = float(a * v_tip + b)
    return {
        "tip_uv": [round(u_tip, 1), round(v_tip, 1)],
        "line_ab": [round(float(a), 5), round(float(b), 2)],
        "n_pts": int(len(line_inliers)),
        "shaft_tilt_deg": round(math.degrees(math.atan(float(a))), 2),
    }


def detect_vertical_plumb_deg_head(head_rgb):
    """Self-calibrate true gravity vertical (`~ -0.85 deg`) in Head camera directly from the vertical architectural
    black window mullion (`x=290..410, y=25..250`), eliminating any need for external reference photos!
    """
    if head_rgb is None:
        return -0.85
    gray = cv2.cvtColor(head_rgb, cv2.COLOR_RGB2GRAY)
    pts = []
    for y in range(25, 250, 5):
        row = gray[y, 290:410].astype(float)
        dark = np.where(row < 58)[0]
        if 12 <= len(dark) <= 42 and (dark[-1] - dark[0]) <= 45:
            pts.append((290.0 + float(np.mean(dark)), float(y)))
    if len(pts) < 12:
        return -0.85
    arr = np.array(pts, dtype=float)
    a, _ = np.polyfit(arr[:, 1], arr[:, 0], 1)
    deg = math.degrees(math.atan(float(a)))
    return round(deg, 2) if abs(deg) <= 6.0 else -0.85


def check_rack_visible_below_jaws_rwrist(rwrist_rgb):
    """Verify white perforated rack visibility in lower FOV of `RightWrist` camera during rack hover."""
    if rwrist_rgb is None:
        return {"rack_visible": False, "white_area": 0, "u_max": 0}
    gray = cv2.cvtColor(rwrist_rgb, cv2.COLOR_RGB2GRAY)
    hsv = cv2.cvtColor(rwrist_rgb, cv2.COLOR_RGB2HSV)
    # Exclude white gripper jaws (`x in [175..555], y >= 310` has ribbed jaw fingers; rack sits in `x in [40..360], y in [330..478]`)
    mask = ((hsv[320:478, 30:350, 1] <= 48) & (gray[320:478, 30:350] >= 145)).astype(np.uint8)
    ys, xs = np.where(mask > 0)
    area = int(len(xs))
    return {
        "rack_visible": bool(area >= 600),
        "white_area": area,
        "u_max": int(30 + xs.max()) if area > 0 else 0,
    }


# ---------------------------------------------------------------------------
# 3. Black-Collar Inverse Kinematics & Closed-Loop Wrist-Camera Visual Servoing
# ---------------------------------------------------------------------------
def estimate_handle_axis_yaw_in_arm(det_blk, pos5):
    """Project the 2D screwdriver handle axis (`uv_centroid -> uv_black`) onto the horizontal grasp plane in Arm A frame
    to compute perpendicular wrist roll `J5` via verified `aik.compute_j5_for_object_axis`.
    """
    ra = dct.aik.get_arm_a()
    pc, Rc = dct.aik.rwrist_cam_pose_in_arm(pos5, arm=ra)
    intr = dct.aik.RWRIST_INTR_640
    u0, v0 = det_blk["cyan"]["uv_centroid"]
    u1, v1 = det_blk["uv_black"]
    if math.hypot(u1 - u0, v1 - v0) < 8.0:
        return None
    pts_arm = []
    for u, v in ((u0, v0), (u1, v1)):
        rc = np.array([(float(u) - intr["cx"]) / intr["fx"], (float(v) - intr["cy"]) / intr["fy"], 1.0], dtype=float)
        rb = Rc @ rc
        if abs(float(rb[2])) < 1e-4:
            return None
        t = (-0.1610 - float(pc[2])) / float(rb[2])
        if t <= 0.02 or t >= 0.80:
            return None
        pts_arm.append(pc + t * rb)
    vec = pts_arm[1] - pts_arm[0]
    if math.hypot(float(vec[0]), float(vec[1])) < 1e-4:
        return None
    return float(math.atan2(float(vec[1]), float(vec[0])))


def solve_grasp_ik_a(dxy_chassis=(0.0, 0.0), z_extra_m=0.0, j5_ticks=GRASP_J5_REF):
    """Solve 5-DoF grasp pose across expanded cardboard-box workspace (`12.6 cm x 19.5 cm` + wrist roll `J5`)."""
    dx = max(-0.068, min(0.058, float(dxy_chassis[0])))
    dy = max(-0.100, min(0.095, float(dxy_chassis[1])))
    dz = float(z_extra_m)
    j5_clamped = max(1780, min(2400, int(round(j5_ticks))))

    if abs(dx) < 0.0025 and abs(dy) < 0.0025 and abs(dz) < 0.0015 and j5_clamped == GRASP_J5_REF:
        return list(ANCHOR_A_GRASP), {
            "dx_m": 0.0,
            "dy_m": 0.0,
            "dz_m": 0.0,
            "j5_ticks": GRASP_J5_REF,
            "r_rk_m": round(math.hypot(ANCHOR_A_BLACK_COLLAR_RK[0], ANCHOR_A_BLACK_COLLAR_RK[1]), 4),
            "grasp_ik_err_mm": 0.0,
            "grasp_pitch_deg": GRASP_PITCH_DEG_REF,
        }

    tgt_grasp = [
        float(ANCHOR_A_BLACK_COLLAR_RK[0] + dx),
        float(ANCHOR_A_BLACK_COLLAR_RK[1] + dy),
        float(ANCHOR_A_BLACK_COLLAR_RK[2] + dz),
    ]
    r_xy = math.hypot(tgt_grasp[0], tgt_grasp[1])
    if r_xy > 0.2985:
        scale = 0.2985 / r_xy
        tgt_grasp[0] *= scale
        tgt_grasp[1] *= scale
    elif r_xy < 0.1800:
        scale = 0.1800 / max(r_xy, 1e-6)
        tgt_grasp[0] *= scale
        tgt_grasp[1] *= scale

    q_grasp, err_g, pitch_g = dct.aik.solve_pose_ik(
        tgt_grasp,
        pitch_deg=GRASP_PITCH_DEG_REF,
        j5_ticks=j5_clamped,
        seed_pos5=[ANCHOR_A_GRASP[0], ANCHOR_A_GRASP[1], ANCHOR_A_GRASP[2], ANCHOR_A_GRASP[3], j5_clamped],
        allow_pitch_relax=True,
    )
    if float(err_g) > 7.5:
        raise ValueError(f"Screwdriver black-collar IK residual too large: {err_g:.2f}mm")
    q_grasp = [int(v) for v in q_grasp]
    dct.validate_arm_waypoints([q_grasp], arm_side="A", margin=8, max_step_ticks=9999)
    return q_grasp, {
        "dx_m": round(float(tgt_grasp[0] - ANCHOR_A_BLACK_COLLAR_RK[0]), 4),
        "dy_m": round(float(tgt_grasp[1] - ANCHOR_A_BLACK_COLLAR_RK[1]), 4),
        "dz_m": round(dz, 4),
        "j5_ticks": j5_clamped,
        "r_rk_m": round(math.hypot(tgt_grasp[0], tgt_grasp[1]), 4),
        "grasp_ik_err_mm": round(float(err_g), 2),
        "grasp_pitch_deg": round(float(pitch_g), 2),
    }


def solve_grasp_and_hover_ik_a(dxy_chassis=(0.0, 0.0), z_extra_m=0.0, j5_ticks=GRASP_J5_REF, hover_dz_m=HOVER_SERVO_DZ_M):
    """Solve matched `(top-down hover pose, +1.0 cm safe-box-clearance grasp pose, meta)` with aligned turret J1."""
    q_grasp, meta_g = solve_grasp_ik_a(dxy_chassis=dxy_chassis, z_extra_m=z_extra_m, j5_ticks=j5_ticks)
    q_hover, meta_h = solve_grasp_ik_a(
        dxy_chassis=(meta_g["dx_m"], meta_g["dy_m"]),
        z_extra_m=float(z_extra_m) + float(hover_dz_m),
        j5_ticks=GRASP_J5_REF,
    )
    q_hover[0] = q_grasp[0]
    dct.validate_arm_waypoints([q_hover, q_grasp], arm_side="A", margin=8, max_step_ticks=9999)
    meta = dict(meta_g)
    meta["hover_dz_m"] = round(float(hover_dz_m), 4)
    meta["hover_ik_err_mm"] = meta_h["grasp_ik_err_mm"]
    return q_hover, q_grasp, meta


def estimate_dxy_from_standby_wrist(det_blk, arm_a_pos5):
    """Coarse 3D `(dx, dy)` offset of `uv_black` relative to calibrated standby reference."""
    o_ref, d_ref = dct.wrist_cam_ray_in_chassis(
        REF_BLACK_COLLAR_UV_103033[0], REF_BLACK_COLLAR_UV_103033[1], REF_OBS_POSE_103033, arm_side="A"
    )
    p_ref = dct.aik.intersect_ray_z_plane(o_ref, d_ref, BOX_HANDLE_Z_CHASSIS_M)

    uv = det_blk.get("uv_black") or det_blk["uv_collar"]
    o_now, d_now = dct.wrist_cam_ray_in_chassis(uv[0], uv[1], arm_a_pos5, arm_side="A")
    p_now = dct.aik.intersect_ray_z_plane(o_now, d_now, BOX_HANDLE_Z_CHASSIS_M)
    if p_ref is None or p_now is None:
        return (0.0, 0.0), None
    dxy = (1.65 * float(p_now[0] - p_ref[0]), 1.65 * float(p_now[1] - p_ref[1]))
    return dxy, {
        "p_ref_box_m": [round(float(x), 4) for x in p_ref],
        "p_now_box_m": [round(float(x), 4) for x in p_now],
        "raw_dxy_m": [round(dxy[0], 4), round(dxy[1], 4)],
    }


def compute_3d_handle_grasp_dxy(det_blk, hov_pos5):
    """Pitch-invariant 3D Eye-in-Hand target using `uv_cyan_junction` (bright cyan-handle / black-collar boundary,
    immune to bottom-border truncation) intersected with `z_arm = -0.158 m` via live 5-joint FK `hov_pos5`.
    Places `ra.jaw()` TCP `28.5 mm` radially closer and `12.5 mm` left of `p_junc` so the 4-cm ribbed jaws
    clamp squarely across the thick cyan rubber bulb (`+1..3 cm` ahead of the black collar, zero handle pivot/flop!).
    """
    ra = dct.aik.get_arm_a()
    intr = dct.aik.RWRIST_INTR_640
    uv_j = det_blk.get("uv_cyan_junction") or det_blk["uv_black"]
    pc, Rc = dct.aik.rwrist_cam_pose_in_arm(hov_pos5, arm=ra)
    rc = np.array([(float(uv_j[0]) - intr["cx"]) / intr["fx"], (float(uv_j[1]) - intr["cy"]) / intr["fy"], 1.0], dtype=float)
    rb = Rc @ rc
    if abs(float(rb[2])) < 1e-4:
        return None, None
    t = (-0.1580 - float(pc[2])) / float(rb[2])
    if not (0.03 <= t <= 0.65):
        return None, None
    p_junc = pc + t * rb

    yaw = math.atan2(float(p_junc[1]), float(p_junc[0]))
    # Targets the user-circled thick upper textured cyan bulb (`头部第二张截图区域`, widest 32mm rear oval-dotted grip bulb!)
    # while keeping the left jaw tip ~3.0 cm (`~135 px` in RightWrist at J6=2145) clear to the LEFT before descending!
    dr_off = -0.0045
    dl_off = +0.0245
    tgt_x = float(p_junc[0]) + dr_off * math.cos(yaw) - dl_off * math.sin(yaw)
    tgt_y = float(p_junc[1]) + dr_off * math.sin(yaw) + dl_off * math.cos(yaw)
    dx = tgt_x - ANCHOR_A_BLACK_COLLAR_RK[0]
    dy = tgt_y - ANCHOR_A_BLACK_COLLAR_RK[1]
    return (dx, dy), {
        "uv_junc": [round(float(uv_j[0]), 1), round(float(uv_j[1]), 1)],
        "p_junc_arm_m": [round(float(v), 4) for v in p_junc],
        "tgt_xy_arm_m": [round(tgt_x, 4), round(tgt_y, 4)],
        "dxy_m": [round(dx, 4), round(dy, 4)],
    }


# ---------------------------------------------------------------------------
# 4. Full Single-Arm Execution Stages (Closed-Loop Black-Collar Grasp + Coaxial Dual-Hole Insert)
# ---------------------------------------------------------------------------
def stage_pick_screwdriver(sess, hub, out_dir, touch_arm_b=False):
    """Stage 1:
    1) Coarse locate black rubber collar from `SCREW_OBS_STANDBY_A`.
    2) Open jaws (`2082`) at `ANCHOR_A_PRE_OPEN_A` and descend smoothly to `+2.4 cm` top-down hover above the black collar.
    3) Closed-loop Eye-in-Hand wrist-camera adjustment (`01b-screw-hover-black`) to center jaws on `uv_black` + align `J5`.
    4) Descend onto the black collar, verify in-jaw centering (`01b2-screw-preclamp`) if `J5` is near neutral, and clamp firmly (`650`).
    """
    hub.use_wrist("rwrist")
    if touch_arm_b:
        cur_b0 = sess.call({"op": "state", "with_lidar": False})["arm_b_pos6"][:5]
        dct.move_arm_with_gaze(
            sess, "B", cur_b0, [dct.TAUGHT_PARK_B], max_step=220, cruise_speed=140, tol=24, track_gaze=False
        )

    cur_a0 = sess.call({"op": "state", "with_lidar": False})["arm_a_pos6"][:5]
    sess.call({"op": "set_gimbal", "pan": 2335, "tilt": 2305, "speed": 360, "release": False})
    # Safe high vertical liftoff if starting from a low/posed posture on box or rack (`J2 > 1500`)!
    if cur_a0[1] > 1500:
        sess.call({"op": "grip_open", "arm": "A", "goal": GRIP_OPEN_SCREW_A})
        q_high_clear = [cur_a0[0], 1620, 2512, 2028, 2093]
        dct.move_arm_with_gaze(
            sess,
            "A",
            cur_a0,
            [q_high_clear, [2034, 1520, 2715, 2463, 2093], SCREW_OBS_STANDBY_A],
            max_step=190,
            cruise_speed=135,
            tol=18,
            track_gaze=False,
        )
    elif cur_a0[1] > 1180:
        dct.move_arm_with_gaze(
            sess,
            "A",
            cur_a0,
            [[2034, min(cur_a0[1], 1420), 2780, 2465, 2093], SCREW_OBS_STANDBY_A],
            max_step=200,
            cruise_speed=140,
            tol=18,
            track_gaze=False,
        )
    else:
        dct.move_arm_with_gaze(
            sess, "A", cur_a0, [SCREW_OBS_STANDBY_A], max_step=210, cruise_speed=145, tol=18, track_gaze=False
        )
    time.sleep(0.15)

    _, obs_raw = dct.save_triplet_snapshots(hub, out_dir, "01-screw-locate", fresh=True)
    obs_pos5 = sess.call({"op": "state", "with_lidar": False})["arm_a_pos6"][:5]
    det_obs = detect_black_collar_2d(obs_raw["rwrist_rgb"], roi_box=(15, 0, 638, 470), min_cyan_area=130)
    # Wide-box scan fallback: if screwdriver was shifted near far left/right/front edge of box outside standby FOV, sweep 2 poses!
    if det_obs is None:
        for scan_idx, scan_q in enumerate(
            ([2075, 1180, 2950, 2385, 2093], [1965, 1210, 2920, 2440, 2093], [2130, 1210, 2920, 2440, 2093])
        ):
            cur_sc = sess.call({"op": "state", "with_lidar": False})["arm_a_pos6"][:5]
            dct.move_arm_with_gaze(sess, "A", cur_sc, [scan_q], max_step=190, cruise_speed=140, tol=18, track_gaze=False)
            time.sleep(0.15)
            _, obs_raw = dct.save_triplet_snapshots(hub, out_dir, f"01-screw-scan{scan_idx+1}", fresh=True)
            obs_pos5 = sess.call({"op": "state", "with_lidar": False})["arm_a_pos6"][:5]
            det_obs = detect_black_collar_2d(obs_raw["rwrist_rgb"], roi_box=(15, 0, 638, 470), min_cyan_area=130)
            if det_obs is not None:
                break
    if det_obs is None:
        raise RuntimeError("Screwdriver black rubber collar / cyan handle not detected on cardboard box; aborting safely")

    dxy_cur, ray_meta = estimate_dxy_from_standby_wrist(det_obs, obs_pos5)
    # Anti-nudge left-jaw-tip + forward-bulb framing pre-bias:
    # Arrive HIGH (`+5.6 cm` above grasp = `+7.0 cm` above box) shifted `+2.2 cm` radially forward (so the entire upper cyan bulb
    # is framed cleanly inside RightWrist and never clipped above `v=0`!) and `+2.6 cm` LEFT (`~3 cm` left-jaw-tip clearance!).
    dxy_pre_left = (float(dxy_cur[0]) + 0.022, float(dxy_cur[1]) + HOVER_LEFT_PREBIAS_DY_M)
    q_hover0, q_grasp0, plan_meta = solve_grasp_and_hover_ik_a(dxy_pre_left, hover_dz_m=HOVER_HI_DZ_M)

    # Step 1a: Pre-open pose `[2039, 1140, 3124, 2457, 2093]` -> open jaws full wide (`2070`)
    cur_a1 = sess.call({"op": "state", "with_lidar": False})["arm_a_pos6"][:5]
    dct.move_arm_with_gaze(
        sess, "A", cur_a1, [list(ANCHOR_A_PRE_OPEN_A)], max_step=210, cruise_speed=155, tol=22, track_gaze=True
    )
    sess.call({"op": "grip_open", "arm": "A", "goal": GRIP_OPEN_SCREW_A})

    # Step 1b: Smooth approach to high `+5.6 cm` (`+7.0 cm` above box) left-biased hover completely clear above handle top
    dj1 = q_hover0[0] - ANCHOR_A_GRASP[0]
    approach_kfs = [list(wp) for wp in SCREW_FLUID_APPROACH_TO_HOVER_KFS]
    for wp, w_j1 in zip(approach_kfs, (0.35, 0.75, 1.00)):
        wp[0] = max(1930, min(2200, int(round(wp[0] + w_j1 * dj1))))
    approach_kfs.append(q_hover0)

    cur_a2 = sess.call({"op": "state", "with_lidar": False})["arm_a_pos6"][:5]
    mv_hov = dct.move_arm_with_gaze(
        sess, "A", cur_a2, approach_kfs, max_step=195, cruise_speed=135, tol=14, track_gaze=True
    )
    if not mv_hov.get("arrived"):
        raise RuntimeError(f"Arm A failed to reach high visual-servo hover: {mv_hov}")

    # Step 1c: Two-stage closed-loop Eye-in-Hand visual servoing:
    # - Iter 1 at high `+2.6 cm` hover (`+3.6 cm` above box) aligns laterally above handle, then steps to `+1.6 cm` hover
    # - Iter 2 at `+1.6 cm` hover (`+2.6 cm` above box, exact golden calibration plane) refines alignment before `-1.6 cm` drop
    hover_servo_steps = []
    det_hov = None
    j5_goal = GRASP_J5_REF
    q_grasp = q_grasp0

    for srv_idx in range(2):
        time.sleep(0.16)
        tag_h = "01b-screw-hover-above-black" if srv_idx == 0 else "01b2-screw-hover-refined"
        _, hov_raw = dct.save_triplet_snapshots(hub, out_dir, tag_h, fresh=True)
        hov_pos5 = sess.call({"op": "state", "with_lidar": False})["arm_a_pos6"][:5]
        det_cur = detect_black_collar_2d(hov_raw["rwrist_rgb"], roi_box=(15, 0, 638, 476), min_cyan_area=140)
        if det_cur is None:
            break
        det_hov = det_cur
        dxy_3d, step_meta = compute_3d_handle_grasp_dxy(det_cur, hov_pos5)
        if dxy_3d is None:
            break
        # Adapt wrist roll `J5` if screwdriver is rotated > 18 deg on the cardboard box!
        axis_yaw = estimate_handle_axis_yaw_in_arm(det_cur, hov_pos5)
        if axis_yaw is not None and abs(float(det_cur.get("shaft_tilt_deg", 0.0))) > 18.0:
            j5_cand = dct.aik.compute_j5_for_object_axis(hov_pos5[0], axis_yaw, arm=dct.aik.get_arm_a())
            if abs(int(j5_cand) - GRASP_J5_REF) <= 280:
                j5_goal = int(j5_cand)
        prev_dx, prev_dy = plan_meta["dx_m"], plan_meta["dy_m"]
        step_meta["iter"] = srv_idx + 1
        step_meta["uv_black"] = det_cur["uv_black"]
        step_meta["j5_goal"] = j5_goal
        dxy_cur = dxy_3d

        q_hover_aligned, q_grasp, plan_meta = solve_grasp_and_hover_ik_a(
            dxy_cur, j5_ticks=j5_goal, hover_dz_m=HOVER_SERVO_DZ_M
        )
        corr_m = math.hypot(plan_meta["dx_m"] - prev_dx, plan_meta["dy_m"] - prev_dy)
        step_meta["corr_mm"] = round(corr_m * 1000.0, 2)
        hover_servo_steps.append(step_meta)
        if srv_idx == 1 and corr_m < 0.0028:
            break
        cur_ah = sess.call({"op": "state", "with_lidar": False})["arm_a_pos6"][:5]
        dct.move_arm_with_gaze(
            sess, "A", cur_ah, [q_hover_aligned], max_step=95, cruise_speed=95, tol=12, track_gaze=True
        )

    # Pure vertical `-1.6 cm` drop onto the thick textured cyan handle (`+1.0 cm` higher so jaw tips never press cardboard box!)
    cur_a3 = sess.call({"op": "state", "with_lidar": False})["arm_a_pos6"][:5]
    mv_grasp = dct.move_arm_with_gaze(
        sess, "A", cur_a3, [q_grasp], max_step=95, cruise_speed=88, tol=12, track_gaze=True
    )
    if not mv_grasp.get("arrived"):
        raise RuntimeError(f"Arm A failed to descend onto screwdriver handle: {mv_grasp}")

    # Step 1d: High-force deep clamp directly onto the lower textured waist right above the black collar
    grip_res = sess.call({
        "op": "grip_close",
        "arm": "A",
        "goal": GRIP_CLOSE_GOAL_SCREW_A,
        "load_thresh": SCREW_GRIP_LOAD_THRESH,
        "squeeze": SCREW_GRIP_SQUEEZE,
        "torque_cap": SCREW_GRIP_TORQUE_CAP,
        "step_sz": 20,
    })
    p6 = int(grip_res.get("grip", {}).get("pos", 0))
    stalled = bool(grip_res.get("grip", {}).get("stalled"))
    dct.save_triplet_snapshots(hub, out_dir, "01c-screw-grasped", fresh=True)

    # Thin 6mm metal shaft closes to <=1016; handle waist just above black collar (~26..29mm) stalls at >=1035!
    if p6 < 1026:
        sess.call({"op": "grip_open", "arm": "A", "goal": GRIP_OPEN_SCREW_A})
        cur_fail = sess.call({"op": "state", "with_lidar": False})["arm_a_pos6"][:5]
        dct.move_arm_with_gaze(
            sess,
            "A",
            cur_fail,
            [[q_grasp[0], 2006, 1621, 2950, 2091], ANCHOR_A_PRE_OPEN_A, SCREW_PARK_END_A],
            max_step=235,
            cruise_speed=155,
            tol=24,
            track_gaze=True,
        )
        raise RuntimeError(f"Screwdriver handle-above-black grasp verification failed (J6={p6} < 1026, missed handle waist)")

    return {
        "stage": "pick_screwdriver",
        "target_part": "above_black_collar_waist",
        "obs_det": det_obs,
        "ray_offset": ray_meta,
        "hover_det": det_hov,
        "hover_servo": hover_servo_steps,
        "grasp_plan": plan_meta,
        "grasp_q5": q_grasp,
        "grasp_pos6": mv_grasp.get("pos"),
        "grip_pos": p6,
        "grip": grip_res.get("grip"),
    }


def build_pitch_compensated_rack_kfs(
    grasp_pos5, target_xy_arm=(RACK_HOLE_TARGET_RK[0], RACK_HOLE_TARGET_RK[1]), rack_pitch_override=None
):
    """Build decoupled 4-phase rack placement trajectory for the 15 cm screwdriver:
    1) `box_lift_kfs`: Climb straight UP to `Z_chassis = +0.420 m` directly over the cardboard box FIRST (locked `J1`, zero swing);
    2) `translate_hole_kfs`: Translate horizontally at `Z_chassis = +0.420 m` (`+12.5 cm` tip clearance above rack!)
       directly to `q_hover_top` coaxially above the Row-2 Rightmost-1st Hole `(x_arm, y_arm)` with feedforward vertical wrist pitch;
    3) `insert_kfs`: Plumb-vertical coaxial descent (`Z_chassis: +0.420 -> +0.236 m`);
    4) `retract_up_kfs`: Coaxial straight-vertical retract (`+18.4 cm` UP at locked `J1`) with jaws OPEN.
    """
    ra = dct.aik.get_arm_a()
    p_grasp = dct.aik.jaw_pitch_deg(ra, {str(i + 1): int(grasp_pos5[i]) for i in range(5)})
    # Feedforward verticality: horizontal handle grasped at `p_grasp` (~ -75..-83 deg) needs `p_grasp + 90.5 deg` to hang plumb vertical!
    p_rack = (
        float(rack_pitch_override)
        if rack_pitch_override is not None
        else max(2.0, min(14.5, float(p_grasp) + 90.5))
    )
    q_hover_top, q_low_align, q_inserted, insert_kfs = solve_rack_coaxial_ladder(
        xy_arm=target_xy_arm, pitch_deg=p_rack
    )

    j1_g = int(grasp_pos5[0])
    j5_g = int(grasp_pos5[4])
    box_lift_kfs = [
        [j1_g, 2240, 1820, 2680, j5_g],
        [j1_g, 1960, 2000, 2500, int(round(0.65 * j5_g + 0.35 * RACK_REF_J5_TICKS))],
        [j1_g, 1740, 2110, 2360, int(round(0.30 * j5_g + 0.70 * RACK_REF_J5_TICKS))],
        [j1_g, q_hover_top[1], q_hover_top[2], q_hover_top[3], RACK_REF_J5_TICKS],
    ]
    translate_hole_kfs = [
        [int(round(0.66 * j1_g + 0.34 * q_hover_top[0])), q_hover_top[1], q_hover_top[2], q_hover_top[3], RACK_REF_J5_TICKS],
        [int(round(0.33 * j1_g + 0.67 * q_hover_top[0])), q_hover_top[1], q_hover_top[2], q_hover_top[3], RACK_REF_J5_TICKS],
        q_hover_top,
    ]
    retract_up_kfs = list(reversed(insert_kfs[:-1])) + [q_hover_top]
    dct.validate_arm_waypoints(
        [list(grasp_pos5)] + box_lift_kfs + translate_hole_kfs + insert_kfs + retract_up_kfs + SCREW_NATURAL_TURN_AND_FOLD_HOME_KFS,
        arm_side="A",
        margin=8,
        max_step_ticks=420,
    )
    return (
        box_lift_kfs,
        translate_hole_kfs,
        insert_kfs,
        retract_up_kfs,
        {
            "grasp_pitch_deg_measured": round(p_grasp, 2),
            "rack_pitch_deg_cmd": round(p_rack, 2),
            "target_xy_arm_m": [round(float(target_xy_arm[0]), 4), round(float(target_xy_arm[1]), 4)],
            "low_align_q5": q_low_align,
        },
    )


def compute_rack_hole_visual_correction_xy(hole_det, tip_det, cur_xy_arm, at_low_hover=False):
    """TidyBot-style visual alignment onto the user-circled Row-2 Rightmost-1st Hole `(u_hole, v_hole)`:
    1) High-hover rack hole calibration (`at_low_hover=False` at `Z_chassis = +0.379 m`):
       compensates any `(dx_rack, dy_rack)` shift of the rack relative to Pass-2 reference `RACK_REF_ROW2_RIGHT1_UV_2422 = (417.5, 352.5)`
       using window-sill-referenced vertical delta `dv_rel` (immune to gimbal tilt micro-backlash!).
    2) Low-mouth tip-to-hole closed-loop centering (`at_low_hover=True` at `Z_chassis = +0.292 m`, tip `+2.0 cm` right above hole):
       extrapolates fitted hanging shaft line `u(v) = a*v + b` to `v_hole - 8.0` and drives `u_tip -> u_hole`!
    """
    x_cur, y_cur = float(cur_xy_arm[0]), float(cur_xy_arm[1])
    if hole_det is None:
        return (x_cur, y_cur), {"applied": False, "reason": "hole_not_detected"}

    u_h, v_h = float(hole_det["hole_uv"][0]), float(hole_det["hole_uv"][1])
    y_sill = float(hole_det.get("y_sill_top", RACK_REF_SILL_Y_2422))
    if not at_low_hover:
        du_rack = u_h - RACK_REF_ROW2_RIGHT1_UV_2422[0]
        dv_rack = (v_h - y_sill) - (RACK_REF_ROW2_RIGHT1_UV_2422[1] - RACK_REF_SILL_Y_2422)
        dx = max(-0.030, min(0.030, -dv_rack / 720.0))
        dy = max(-0.038, min(0.038, -du_rack / 1140.0))
        nx = max(0.305, min(0.368, RACK_HOLE_TARGET_RK[0] + dx))
        ny = max(0.068, min(0.158, RACK_HOLE_TARGET_RK[1] + dy))
        return (nx, ny), {
            "applied": True,
            "stage": "high_hover_row2_right1_localize",
            "hole_source": hole_det.get("source"),
            "hole_uv": [round(u_h, 1), round(v_h, 1)],
            "y_sill_top": int(y_sill),
            "dxy_rack_mm": [round(dx * 1000.0, 1), round(dy * 1000.0, 1)],
            "xy_arm_m": [round(nx, 4), round(ny, 4)],
        }

    if tip_det is None:
        return (x_cur, y_cur), {"applied": False, "reason": "tip_not_detected_at_low_hover", "hole_uv": [round(u_h, 1), round(v_h, 1)]}

    a_ln, b_ln = float(tip_det["line_ab"][0]), float(tip_det["line_ab"][1])
    v_target_tip = v_h - 8.0
    u_shaft_at_tip = a_ln * v_target_tip + b_ln
    err_u = u_shaft_at_tip - u_h
    # Positive err_u means tip is to the RIGHT of hole -> move LEFT (+Y_arm, damped 0.85 gain to prevent overshoot)!
    ddy = max(-0.022, min(0.022, +0.85 * err_u / 1150.0))
    ny = max(0.068, min(0.158, y_cur + ddy))
    return (x_cur, ny), {
        "applied": True,
        "stage": "low_hover_tip_to_row2_right1_servo",
        "hole_uv": [round(u_h, 1), round(v_h, 1)],
        "tip_uv": tip_det["tip_uv"],
        "u_shaft_at_tip": round(u_shaft_at_tip, 1),
        "err_u_px": round(err_u, 2),
        "ddy_mm": round(ddy * 1000.0, 2),
        "xy_arm_m": [round(x_cur, 4), round(ny, 4)],
    }


def stage_insert_screwdriver_into_rack(sess, hub, out_dir, hover_settle_s=0.45, grasp_pos5=None):
    """Stage 2 (Closed-Loop Dual-Camera Visual Hole Alignment):
    1) Lift straight UP over cardboard box (`Z -> +0.405 m`, locked `J1`);
    2) Translate horizontally at `Z = +0.405 m` (`+11.5 cm` tip clearance) over front-right largest hole;
    3) Visual Stage A (High Hover): Head camera localizes front-right largest hole `(u_hole, v_hole)` + RightWrist checks rack;
    4) Visual Stage B (Low Hover `Z = +0.305 m`, tip `+1.8 cm` above hole): closed-loop aligns hanging screwdriver shaft tip
       directly over `(u_hole, v_hole)` (`|err_u| <= 3.8 px` ~ `3 mm`) before descending;
    5) Coaxial plumb-vertical descent to `+3.0 cm` safe seated height (`Z = +0.192 m`) -> release (`1785`);
    6) Pure vertical lift straight UP (`+21.3 cm`) -> rotate back to initial box-facing angle (`J1 = 2039`) with jaws OPEN ->
       close gripper jaws (`968`) -> settle into `SCREW_PARK_END_A`.
    """
    cur_a0 = sess.call({"op": "state", "with_lidar": False})["arm_a_pos6"][:5]
    xy_arm_cur = (RACK_HOLE_TARGET_RK[0], RACK_HOLE_TARGET_RK[1])
    box_lift_kfs, translate_hole_kfs, insert_kfs, retract_up_kfs, pitch_comp_meta = build_pitch_compensated_rack_kfs(
        grasp_pos5 or cur_a0, target_xy_arm=xy_arm_cur
    )

    # Phase 2a: Lift straight UP over cardboard box FIRST before moving horizontally toward rack
    mv_lift_box = dct.move_arm_with_gaze(
        sess,
        "A",
        cur_a0,
        box_lift_kfs,
        max_step=195,
        cruise_speed=135,
        tol=16,
        grip_cap=SCREW_GRIP_TORQUE_CAP,
        grip_hold=SCREW_GRIP_HOLD_CFG,
        track_gaze=True,
    )
    if not mv_lift_box.get("arrived"):
        raise RuntimeError(f"Arm A failed high vertical lift over cardboard box: {mv_lift_box}")
    if int((mv_lift_box.get("pos") or [0, 0, 0, 0, 0, 1050])[5]) < 1012:
        cur_abort = sess.call({"op": "state", "with_lidar": False})["arm_a_pos6"][:5]
        dct.move_arm_with_gaze(sess, "A", cur_abort, [ANCHOR_A_PRE_OPEN_A, SCREW_PARK_END_A], max_step=205, cruise_speed=145, tol=20, track_gaze=True)
        raise RuntimeError(f"Screwdriver slipped during box high lift (pos6={mv_lift_box.get('pos')}); returned home safely")

    # Pre-slew calibrated rack-inspection Head gimbal `(2144, 2422)` BEFORE horizontal arm translation (`> 2.2 s` total settle!)
    sess.call({"op": "set_gimbal", "pan": RACK_ALIGN_GIMBAL[0], "tilt": RACK_ALIGN_GIMBAL[1], "speed": 480, "release": False})

    # Phase 2b: High-altitude horizontal move (`Z = +0.379 m`) directly above Row-2 Rightmost-1st Hole
    cur_a_hi = sess.call({"op": "state", "with_lidar": False})["arm_a_pos6"][:5]
    mv_hover_hole = dct.move_arm_with_gaze(
        sess,
        "A",
        cur_a_hi,
        translate_hole_kfs,
        max_step=165,
        cruise_speed=125,
        tol=14,
        grip_cap=SCREW_GRIP_TORQUE_CAP,
        grip_hold=SCREW_GRIP_HOLD_CFG,
        track_gaze=False,
    )
    if not mv_hover_hole.get("arrived"):
        raise RuntimeError(f"Arm A failed to reach rack hole hover Anchor B: {mv_hover_hole}")

    sess.call({"op": "set_gimbal", "pan": RACK_ALIGN_GIMBAL[0], "tilt": RACK_ALIGN_GIMBAL[1], "speed": 420, "release": False})
    if float(hover_settle_s) > 0:
        time.sleep(float(hover_settle_s))
    _, hi_raw = dct.save_triplet_snapshots(hub, out_dir, "02-screw-hover-rack-hole", fresh=True)

    visual_hole_log = []
    rack_pitch_cur = float(pitch_comp_meta["rack_pitch_deg_cmd"])
    plumb_deg = detect_vertical_plumb_deg_head(hi_raw["head_rgb"])
    hole_hi = detect_rack_row2_right1_hole_head(hi_raw["head_rgb"])
    tip_hi = detect_hanging_screwdriver_tip_head(
        hi_raw["head_rgb"], search_u_range=(280, 560), min_v=90, max_v=(hole_hi["rack_bbox"][1] - 4) if hole_hi else 325
    )
    rw_check_hi = check_rack_visible_below_jaws_rwrist(hi_raw["rwrist_rgb"])
    xy_arm_cur, hi_corr = compute_rack_hole_visual_correction_xy(hole_hi, tip_hi, xy_arm_cur, at_low_hover=False)
    hi_corr["rwrist_rack"] = rw_check_hi
    hi_corr["plumb_ref_deg"] = plumb_deg
    hi_corr["tip_hi"] = tip_hi

    # Closed-Loop Wrist Verticality Servoing at High Hover (`Z_chassis = +0.420 m`, `+12.5 cm` clear above rack!):
    # Adjust `J4` wrist pitch if hanging screwdriver shaft deviates `> 2.0 deg` from true gravity vertical `plumb_deg`!
    if tip_hi is not None:
        tilt_err_deg = float(tip_hi["shaft_tilt_deg"]) - float(plumb_deg)
        hi_corr["shaft_tilt_err_deg"] = round(tilt_err_deg, 2)
        if abs(tilt_err_deg) > 2.0:
            dpitch = max(-9.0, min(9.0, 1.35 * tilt_err_deg))
            rack_pitch_cur = max(-4.0, min(16.0, rack_pitch_cur + dpitch))
            hi_corr["wrist_pitch_adjusted_to_deg"] = round(rack_pitch_cur, 2)
            q_vert_hi, _, _, _ = solve_rack_coaxial_ladder(xy_arm=xy_arm_cur, pitch_deg=rack_pitch_cur)
            cur_v = sess.call({"op": "state", "with_lidar": False})["arm_a_pos6"][:5]
            dct.move_arm_with_gaze(
                sess,
                "A",
                cur_v,
                [q_vert_hi],
                max_step=90,
                cruise_speed=95,
                tol=12,
                grip_cap=SCREW_GRIP_TORQUE_CAP,
                grip_hold=SCREW_GRIP_HOLD_CFG,
                track_gaze=False,
            )
            time.sleep(0.25)
            _, vert_raw = dct.save_triplet_snapshots(hub, out_dir, "02a-screw-vertical-verified", fresh=True)
            tip_vert = detect_hanging_screwdriver_tip_head(
                vert_raw["head_rgb"], search_u_range=(280, 560), min_v=90, max_v=(hole_hi["rack_bbox"][1] - 4) if hole_hi else 325
            )
            hi_corr["tip_after_vertical_servo"] = tip_vert
    visual_hole_log.append(hi_corr)
    pitch_comp_meta["rack_pitch_deg_final"] = round(rack_pitch_cur, 2)

    q_hov_aligned, q_low_align, _, insert_kfs = solve_rack_coaxial_ladder(xy_arm=xy_arm_cur, pitch_deg=rack_pitch_cur)

    # Phase 2b1: Slow Mid-Descent Closed-Loop Verticality & Hole-Centering Check (`Z_chassis = +0.385 m`, tip `+8.2 cm` above rack!)
    # CRITICAL: Lock `hole_locked = hole_hi` detected at unoccluded high hover (`+0.425 m`) so the descending shaft NEVER self-occludes
    # the rightmost hole and chases neighbor holes leftward!
    hole_locked = hole_hi
    cur_pre_mid = sess.call({"op": "state", "with_lidar": False})["arm_a_pos6"][:5]
    dct.move_arm_with_gaze(
        sess,
        "A",
        cur_pre_mid,
        [insert_kfs[0]],
        max_step=48,
        cruise_speed=48,
        tol=11,
        grip_cap=SCREW_GRIP_TORQUE_CAP,
        grip_hold=SCREW_GRIP_HOLD_CFG,
        track_gaze=False,
    )
    time.sleep(0.28)
    _, mid_raw = dct.save_triplet_snapshots(hub, out_dir, "02b1-screw-mid-descent-servo", fresh=True)
    if hole_locked is None:
        hole_locked = detect_rack_row2_right1_hole_head(mid_raw["head_rgb"])
    if hole_locked is not None:
        mid_min_v = max(145, int(hole_locked["hole_uv"][1] - 145))
        mid_max_v = int(hole_locked["hole_uv"][1] - 10)
        mid_u0 = max(250, int(hole_locked["hole_uv"][0] - 85))
        mid_u1 = min(545, int(hole_locked["hole_uv"][0] + 95))
        tip_mid = detect_hanging_screwdriver_tip_head(
            mid_raw["head_rgb"], search_u_range=(mid_u0, mid_u1), min_v=mid_min_v, max_v=mid_max_v
        )
        if tip_mid is not None:
            mid_tilt_err = float(tip_mid["shaft_tilt_deg"]) - float(plumb_deg)
            if abs(mid_tilt_err) > 1.8:
                rack_pitch_cur = max(-4.0, min(16.0, rack_pitch_cur + max(-5.0, min(5.0, 1.10 * mid_tilt_err))))
                pitch_comp_meta["rack_pitch_deg_final"] = round(rack_pitch_cur, 2)
            xy_arm_cur, mid_corr = compute_rack_hole_visual_correction_xy(hole_locked, tip_mid, xy_arm_cur, at_low_hover=True)
            mid_corr["stage"] = "mid_descent_vertical_and_hole_servo"
            mid_corr["shaft_tilt_err_deg"] = round(mid_tilt_err, 2)
            mid_corr["rack_pitch_deg"] = round(rack_pitch_cur, 2)
            visual_hole_log.append(mid_corr)
            q_hov_aligned, q_low_align, _, insert_kfs = solve_rack_coaxial_ladder(xy_arm=xy_arm_cur, pitch_deg=rack_pitch_cur)

    # Phase 2b2: Slow Pre-Entry Mouth Check (`Z_chassis = +0.352 m`, tip `+3.5..4.5 cm` CLEAR ABOVE rack plate!)
    cur_pre_low = sess.call({"op": "state", "with_lidar": False})["arm_a_pos6"][:5]
    dct.move_arm_with_gaze(
        sess,
        "A",
        cur_pre_low,
        [q_low_align],
        max_step=44,
        cruise_speed=42,
        tol=10,
        grip_cap=SCREW_GRIP_TORQUE_CAP,
        grip_hold=SCREW_GRIP_HOLD_CFG,
        track_gaze=False,
    )
    time.sleep(0.32)
    _, low_raw = dct.save_triplet_snapshots(hub, out_dir, "02b-screw-low-hole-align", fresh=True)
    hole_low = hole_locked or detect_rack_row2_right1_hole_head(low_raw["head_rgb"])
    low_min_v = max(180, int(hole_low["hole_uv"][1] - 115)) if hole_low else 235
    low_max_v = int(hole_low["hole_uv"][1] - 8) if hole_low else 345
    low_u0 = max(255, int(hole_low["hole_uv"][0] - 65)) if hole_low else 340
    low_u1 = min(535, int(hole_low["hole_uv"][0] + 75)) if hole_low else 475
    tip_low = detect_hanging_screwdriver_tip_head(
        low_raw["head_rgb"], search_u_range=(low_u0, low_u1), min_v=low_min_v, max_v=low_max_v
    )
    if tip_low is not None:
        low_tilt_err = float(tip_low["shaft_tilt_deg"]) - float(plumb_deg)
        if abs(low_tilt_err) > 1.8:
            rack_pitch_cur = max(-4.0, min(16.0, rack_pitch_cur + max(-4.5, min(4.5, 1.10 * low_tilt_err))))
            pitch_comp_meta["rack_pitch_deg_final"] = round(rack_pitch_cur, 2)
    xy_arm_cur, low_corr = compute_rack_hole_visual_correction_xy(hole_low, tip_low, xy_arm_cur, at_low_hover=True)
    if tip_low is not None:
        low_corr["shaft_tilt_deg"] = tip_low["shaft_tilt_deg"]
        low_corr["rack_pitch_deg"] = round(rack_pitch_cur, 2)
    visual_hole_log.append(low_corr)

    q_hov_aligned, q_low_align, _, insert_kfs = solve_rack_coaxial_ladder(xy_arm=xy_arm_cur, pitch_deg=rack_pitch_cur)
    if (low_corr.get("applied") and abs(float(low_corr.get("ddy_mm", 0.0))) >= 1.5) or (
        tip_low is not None and abs(float(tip_low["shaft_tilt_deg"]) - float(plumb_deg)) > 1.8
    ):
        cur_low = sess.call({"op": "state", "with_lidar": False})["arm_a_pos6"][:5]
        dct.move_arm_with_gaze(
            sess,
            "A",
            cur_low,
            [q_low_align],
            max_step=38,
            cruise_speed=40,
            tol=9,
            grip_cap=SCREW_GRIP_TORQUE_CAP,
            grip_hold=SCREW_GRIP_HOLD_CFG,
            track_gaze=False,
        )
        time.sleep(0.28)
        dct.save_triplet_snapshots(hub, out_dir, "02c-screw-hole-aligned-verified", fresh=True)

    retract_up_kfs = list(reversed(insert_kfs[:-1])) + [q_hov_aligned]

    # Phase 2c: Ultra-slow coaxial plumb-vertical descent (`cruise_speed = 36, max_step = 32`) with active wrist anti-sag -> release (`1785`)
    cur_a1 = sess.call({"op": "state", "with_lidar": False})["arm_a_pos6"][:5]
    mv_insert = dct.move_arm_with_gaze(
        sess,
        "A",
        cur_a1,
        insert_kfs[2:],
        max_step=32,
        cruise_speed=36,
        tol=11,
        grip_cap=SCREW_GRIP_TORQUE_CAP,
        grip_hold=SCREW_GRIP_HOLD_CFG,
        track_gaze=False,
    )
    time.sleep(0.22)
    rel_a = sess.call({"op": "grip_open", "arm": "A", "goal": GRIP_RELEASE_IN_RACK_A})
    time.sleep(0.25)

    # Phase 2d: Pure coaxial vertical retract (+22.8 cm straight UP at locked J1=1800) WITH JAWS OPEN
    cur_a2 = sess.call({"op": "state", "with_lidar": False})["arm_a_pos6"][:5]
    mv_retract = dct.move_arm_with_gaze(
        sess,
        "A",
        cur_a2,
        retract_up_kfs,
        max_step=185,
        cruise_speed=135,
        tol=18,
        track_gaze=True,
    )

    # Phase 2e: Move arm back to initial angle facing cardboard-box screwdriver (`J1 = 2039`) FIRST with jaws STILL OPEN
    cur_a3 = sess.call({"op": "state", "with_lidar": False})["arm_a_pos6"][:5]
    mv_turn_box = dct.move_arm_with_gaze(
        sess,
        "A",
        cur_a3,
        SCREW_TURN_TO_BOX_INITIAL_ANGLE_KFS,
        max_step=205,
        cruise_speed=145,
        tol=18,
        track_gaze=True,
    )

    # Phase 2f: ONLY AFTER arriving at initial box-facing angle, close gripper jaws (`968`) and fold into standby park
    close_after_turn = sess.call({
        "op": "grip_close",
        "arm": "A",
        "goal": GRIP_EMPTY_PARK_A,
        "load_thresh": 55,
        "squeeze": 6,
        "torque_cap": 250,
    })
    cur_a4 = sess.call({"op": "state", "with_lidar": False})["arm_a_pos6"][:5]
    mv_home = dct.move_arm_with_gaze(
        sess,
        "A",
        cur_a4,
        SCREW_FOLD_AFTER_GRIP_CLOSE_KFS,
        max_step=205,
        cruise_speed=145,
        tol=20,
        track_gaze=True,
    )

    sess.call({"op": "set_gimbal", "pan": 2060, "tilt": 2318, "speed": 380, "release": True})
    time.sleep(0.45)
    dct.save_triplet_snapshots(hub, out_dir, "03-screw-inserted-final", fresh=True)
    return {
        "stage": "insert_screwdriver_into_rack",
        "pitch_compensation": pitch_comp_meta,
        "visual_hole_servo": visual_hole_log,
        "box_high_lift_pos6": mv_lift_box.get("pos"),
        "hover_hole_pos6": mv_hover_hole.get("pos"),
        "inserted_pos6": mv_insert.get("pos"),
        "released": bool(rel_a.get("grip", {}).get("opened") or int(rel_a.get("grip", {}).get("pos", 0)) >= 1720),
        "retract_pos6": mv_retract.get("pos"),
        "box_angle_before_close_pos6": mv_turn_box.get("pos"),
        "grip_closed_at_box_angle": close_after_turn.get("grip"),
        "home_pos6": mv_home.get("pos"),
    }


def cmd_status():
    """Read-only scene check for screwdriver black collar + cyan handle + robot health."""
    summary = dct.cmd_status()
    rw_path = summary.get("snapshots", {}).get("rwrist")
    if rw_path and pathlib.Path(rw_path).exists():
        from PIL import Image
        rgb = np.asarray(Image.open(rw_path).convert("RGB"))
        summary["screwdriver_black_collar"] = detect_black_collar_2d(rgb)
        print("SCREWDRIVER_BLACK_COLLAR:", json.dumps(summary["screwdriver_black_collar"], ensure_ascii=False))
    return summary


def clear_stale_stop_file():
    with dct.probe.pinned_connection() as cl:
        dct.ssh_read(cl, "rm -f /tmp/dora_stop", timeout=8)


def run_live(mode="run", clear_stop=False):
    dct.SESSION_ROOT.mkdir(parents=True, exist_ok=True)
    out_dir = dct.SESSION_ROOT / time.strftime(f"screwdriver-{mode}-%Y%m%d-%H%M%S")
    out_dir.mkdir(parents=True, exist_ok=True)
    log_path = out_dir / "rpc_trace.jsonl"

    if clear_stop:
        clear_stale_stop_file()

    with dct.probe.pinned_connection() as cl:
        dct.check_robot_idle(cl)
        with dct.TriCameraHub(cl, seconds=360) as hub:
            sess = dct.BimanualDrawerSession(cl, log_path=log_path)
            report = {"mode": mode, "out_dir": str(out_dir), "init": sess.init_info}
            try:
                if mode == "run":
                    report["pick"] = stage_pick_screwdriver(sess, hub, out_dir, touch_arm_b=False)
                    g_p5 = (report["pick"].get("grip") and report["pick"].get("grasp_pos6") or report["pick"]["grasp_q5"])[:5]
                    report["insert"] = stage_insert_screwdriver_into_rack(sess, hub, out_dir, grasp_pos5=g_p5)
                elif mode == "step-pick":
                    report["pick"] = stage_pick_screwdriver(sess, hub, out_dir, touch_arm_b=False)
                elif mode == "step-insert":
                    report["insert"] = stage_insert_screwdriver_into_rack(sess, hub, out_dir)
                else:
                    raise ValueError(f"Unsupported mode: {mode}")
                report["success"] = True
            finally:
                try:
                    keep_held = mode == "step-pick" and bool(report.get("success"))
                    shut = sess.call({"op": "shutdown", "release_arms": not keep_held, "release_arm_b": False})
                    report["shutdown"] = shut
                finally:
                    sess.close()
                (out_dir / "report.json").write_text(json.dumps(report, ensure_ascii=False, indent=2), encoding="utf-8")
    print(json.dumps(report, ensure_ascii=False, indent=2))
    return report


def main():
    parser = argparse.ArgumentParser(description="Adora Nano Screwdriver Black-Collar Pick & Rack Insertion Controller")
    parser.add_argument("mode", choices=["status", "run", "step-pick", "step-insert"])
    parser.add_argument("--area-clear-confirmed", action="store_true")
    parser.add_argument("--clear-stop", action="store_true")
    args = parser.parse_args()
    if args.mode == "status":
        if args.clear_stop:
            clear_stale_stop_file()
        cmd_status()
        return
    if not args.area_clear_confirmed:
        raise SystemExit("Refusing live robot motion without --area-clear-confirmed")
    run_live(mode=args.mode, clear_stop=args.clear_stop)


if __name__ == "__main__":
    main()
