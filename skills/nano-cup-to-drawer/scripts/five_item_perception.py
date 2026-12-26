#!/usr/bin/env python3
"""five_item_perception.py: Dual-Camera (Head + RightWrist) + 2D LiDAR Perception Module
for the 5-Item -> 3-Receptacle TidyBot Room-Sorting Task on Adora Nano (192.168.1.164).

Target Routing Table:
  1. `paper_cup`    (印花纸杯)   -> `black_trash_bin`     (右侧橘边黑色垃圾桶)
  2. `blue_cloth`   (蓝色抹布)   -> `blue_basket`         (右侧浅蓝篮筐)
  3. `water_bottle` (蓝色水瓶)   -> `black_trash_bin`     (右侧橘边黑色垃圾桶)
  4. `white_paper`  (白色纸团)   -> `black_trash_bin`     (右侧橘边黑色垃圾桶)
  5. `black_block`  (黑色方块)   -> `left_drawer_cabinet` (左侧泡沫垫高双层小货架：左臂拉抽屉 -> 右臂投放 -> 左臂推合)
"""
import math
import pathlib
import sys

THIS_DIR = pathlib.Path(__file__).resolve().parent
PROJECT_ROOT = THIS_DIR.parent
VISION_LIB = THIS_DIR / "session" / "vision_lib"
if VISION_LIB.is_dir() and str(VISION_LIB) not in sys.path:
    sys.path.insert(0, str(VISION_LIB))

SKILLS_ROOT = PROJECT_ROOT / "octos-service" / "octos-data" / "profiles" / "nano" / "data" / "skills"
for p in (
    THIS_DIR,
    THIS_DIR.parent / "robot",
    THIS_DIR.parent / ".vendor",
    PROJECT_ROOT / "aisle-_studio" / "skills" / "nano-place-screwdriver" / "scripts",
    PROJECT_ROOT / "aisle-_studio" / "skills" / "nano-clean-trash" / "scripts",
    SKILLS_ROOT / "nano-clean-trash" / "scripts",
    SKILLS_ROOT / "nano-mobile-grasp" / "scripts",
    SKILLS_ROOT / "nano-right-ground-grasp" / "robot",
):
    if p.is_dir() and str(p) not in sys.path:
        sys.path.insert(0, str(p))

import cv2  # noqa: E402
import numpy as np  # noqa: E402

import analytical_ik as aik  # noqa: E402
import multi_cam_locator as mcl  # noqa: E402
import rkin  # noqa: E402
import tidy_perception as _base_tp  # noqa: E402

# Authoritative 5-item -> 3-receptacle routing table for this task
ITEM_TO_RECEPTACLE = {
    "paper_cup": "black_trash_bin",
    "blue_cloth": "blue_basket",
    "water_bottle": "black_trash_bin",
    "white_paper": "black_trash_bin",
    "black_block": "left_drawer_cabinet",
}

ITEM_LABEL_CN = {
    "paper_cup": "印花纸杯",
    "blue_cloth": "蓝色抹布",
    "water_bottle": "蓝色水瓶",
    "white_paper": "白色纸团",
    "black_block": "黑色方块",
    "blue_basket": "右侧浅蓝篮筐",
    "black_trash_bin": "右侧黑色垃圾桶",
    "left_drawer_cabinet": "左侧双层小货架",
}

ACTIVE_FIVE_KINDS = ("paper_cup", "water_bottle", "white_paper", "blue_cloth", "black_block")

BLACK_BIN_RIM_Z_M = 0.270
BLUE_BASKET_RIM_Z_M = 0.088
# Calibrated drawer handle heights when the cream 2-drawer cabinet rests on the 2-layer black foam pad
# (`drawer-status-20261217-203759` & `drawer-run-taught-20261217-203844`: upper drawer handle Z = 0.219 m, lower = 0.148 m)
FOAM_CABINET_UPPER_HANDLE_Z_M = 0.219
FOAM_CABINET_LOWER_HANDLE_Z_M = 0.148
FOAM_CABINET_TOP_Z_M = 0.415

OFFSET_B_MINUS_A = [-118, 186, -48, 65, -29]


# ---------------------------------------------------------------------------
# 1. Exact FK Kinematic Self-Mask (Eliminates White Wrist-Camera Hood False Positives!)
# ---------------------------------------------------------------------------
def ray_hits_robot_self_head(u, v, gimbal_pan, gimbal_tilt, arm_a_pos5=None, arm_b_pos5=None, holding_a=False, color_receptacle_only=False):
    """Mask the true robot chassis deck, live Arm A / Arm B 3D kinematic links (`cam`, `jaw`, `fk`),
    AND (when `holding_a=True`) the held-object spheres below Arm A's gripper so a held `blue_cloth`
    in `CARRY_A` (`0.042 m` from held-item sphere) is 100% masked while a real floor `blue_basket` behind (`>= 0.080 m`) stays visible!
    """
    orig, ray_b = aik.head_uv_to_chassis_ray(u, v, gimbal_pan, gimbal_tilt)
    ray_b = ray_b / max(1e-9, float(np.linalg.norm(ray_b)))
    if ray_b[2] >= -0.01:
        return False
    # Stationary shoulder turret towers only occupy `x <= 0.175 m`; everything forward of `0.175 m` is masked
    # dynamically by the live 3D FK spheres (`p_cam, p_jaw, p_fk`) below so upper-quadrant floor receptacles (`v~170..235`) stay unoccluded!
    for z_chk in (0.34, 0.28):
        t_a = (z_chk - orig[2]) / ray_b[2]
        if t_a > 0:
            pa = orig + t_a * ray_b
            if -0.16 <= pa[0] <= 0.175 and (0.205 <= abs(pa[1]) <= 0.345):
                return True
    # Only reject rays landing inside the true physical chassis footprint on the floor (Z=0.02 m)
    tf = (0.02 - orig[2]) / ray_b[2]
    if tf > 0:
        pf = orig + tf * ray_b
        if -0.28 <= pf[0] <= 0.165 and -0.245 <= pf[1] <= 0.245:
            return True
    ra = aik.get_arm_a()
    for side, pos5 in (("A", arm_a_pos5), ("B", arm_b_pos5)):
        if not pos5 or len(pos5) < 5:
            continue
        # When Left Arm B is actively tucked outward-back in `SCAN_CLEAR_B` (`J1_B <= 1520`), its wrist & jaws sit
        # completely outside Head's left FOV (`0 px` visible in `171755/scan-02`), so never let bloated 8.8-cm spheres
        # clip far-left floor items (`u ~ 24 px`)!
        if side == "B" and int(pos5[0]) <= 1520 and int(pos5[1]) <= 1150:
            continue
        p5_a = [int(pos5[i]) - OFFSET_B_MINUS_A[i] for i in range(5)] if side == "B" else [int(pos5[i]) for i in range(5)]
        q_d = {str(i + 1): p5_a[i] for i in range(5)}
        cam_rk = np.asarray(ra.cam(q_d)[0], dtype=float)
        cam_cent_rk = np.asarray(aik.rwrist_cam_pose_in_arm(p5_a, arm=ra)[0], dtype=float)
        fk_rk = np.asarray(ra.fk(q_d)[0], dtype=float)
        base_ch = mcl.A_IN_CHASSIS if side == "A" else np.array([mcl.A_IN_CHASSIS[0], -mcl.A_IN_CHASSIS[1], mcl.A_IN_CHASSIS[2]], dtype=float)
        p_cam = base_ch + cam_rk
        p_cam_cent = base_ch + cam_cent_rk
        p_jaw = base_ch + np.asarray(ra.jaw(q_d), dtype=float)
        p_fk = base_ch + fk_rk
        spheres = []
        if not color_receptacle_only:
            spheres.extend([
                (p_cam,      0.078 if side == "B" else 0.068),
                (p_cam_cent, 0.088 if side == "B" else 0.078),
                (p_jaw,      0.082 if side == "B" else 0.084),
                (p_fk,       0.080 if side == "B" else 0.080),
                # Always mask the lower white triangular jaw tip hanging ~4.5 cm below `p_jaw` (`104846 scan-04` `[0.368, -0.367]`)!
                (p_jaw + np.array([0.0, 0.0, -0.045], dtype=float), 0.076),
            ])
        if side == "A" and holding_a:
            spheres.append((p_jaw + np.array([0.0, 0.0, -0.045], dtype=float), 0.068))
            spheres.append((p_jaw + np.array([0.0, 0.0, -0.108], dtype=float), 0.092))
            spheres.append((p_jaw + np.array([0.0, 0.0, -0.165], dtype=float), 0.095))
        min_z_sphere = 0.06 if (side == "A" and holding_a) else 0.11
        for pt_chk, rad_m in spheres:
            if pt_chk[2] >= min_z_sphere:
                t_c = max(0.0, float(np.dot(pt_chk - orig, ray_b)))
                if float(np.linalg.norm((orig + t_c * ray_b) - pt_chk)) <= rad_m:
                    return True
    return False


def build_head_floor_and_wall_mask(rgb640, arm_a_pos5=None, arm_b_pos5=None, gimbal_pan=2048, gimbal_tilt=2250):
    """Return `(valid_floor_mask, gray, wall_v_per_col)` excluding pixels above the dark glass-partition
    baseboard AND excluding robot's own bright white arm housings & wrist camera hoods.
    """
    H, W = rgb640.shape[:2]
    gray = cv2.cvtColor(rgb640, cv2.COLOR_RGB2GRAY)
    valid = np.ones((H, W), dtype=bool)
    valid[: int(H * 0.14), :] = False
    valid[int(H * 0.992) :, :] = False

    # Trace lowest dark horizontal glass-partition baseboard / wall skirting in upper 60% of image
    dark_frame = gray < 58
    col_step = 16
    n_cols = (W + col_step - 1) // col_step
    wall_vs = [None] * n_cols
    for ci, x0 in enumerate(range(0, W, col_step)):
        x1 = min(W, x0 + col_step)
        band = dark_frame[int(H * 0.10) : int(H * 0.60), x0:x1].mean(axis=1)
        for r_idx in range(len(band) - 6, 4, -1):
            if float(band[r_idx - 4 : r_idx + 3].mean()) >= 0.60:
                wall_vs[ci] = max(int(H * 0.10), int(H * 0.10) + r_idx - 2)
                break

    known = [(ci, v) for ci, v in enumerate(wall_vs) if v is not None]
    full_wall_v = np.zeros(W, dtype=np.int32) + int(H * 0.14)
    if known:
        for ci in range(n_cols):
            if wall_vs[ci] is None:
                nearest = min(known, key=lambda kv: abs(kv[0] - ci))
                wall_vs[ci] = nearest[1]
        for ci, x0 in enumerate(range(0, W, col_step)):
            x1 = min(W, x0 + col_step)
            valid[: wall_vs[ci], x0:x1] = False
            full_wall_v[x0:x1] = wall_vs[ci]

    # Mask genuine bright-white robot arm links protruding from the left/right image borders in WHOLE
    # (NEVER slice an arm component at `0.22*W = 140 px`, which previously severed Left Arm B's camera hood tip
    # `u=141..208` in `175523/scan-01,02` and turned the severed white tip into a phantom `white_paper` ball!)
    center_floor = gray[int(H * 0.55) : int(H * 0.92), int(W * 0.24) : int(W * 0.76)]
    fl_med_est = float(np.median(center_floor)) if center_floor.size > 0 else 130.0
    arm_thresh = max(172.0, min(215.0, fl_med_est + 34.0))
    arm_bright = gray > arm_thresh
    arm_bright[: int(H * 0.20), :] = False
    # Bridge across the ~12-px black USB camera cable so the wrist camera's white PCB bracket stays connected to the border arm link!
    arm_closed = cv2.morphologyEx(arm_bright.astype(np.uint8), cv2.MORPH_CLOSE, np.ones((19, 19), np.uint8))
    num_l, labels, stats, _ = cv2.connectedComponentsWithStats(arm_closed, connectivity=8)
    for lbl_i in range(1, num_l):
        x, y, w, h, area = stats[lbl_i]
        touches_side = (x <= 8) or ((x + w) >= W - 8)
        # Foreground robot arm links (`0.18 m` from Head lens) span >= 82 px and >= 2200 px^2; never erase a 35x60 px (`area~950`) distant paper cup near `x<=8` (`171755 scan-02`)!
        if area >= 2200 and max(w, h) >= 82 and touches_side and w <= int(W * 0.45) and (y + h) >= int(H * 0.30):
            pad_mask = cv2.dilate((labels == lbl_i).astype(np.uint8), np.ones((21, 21), np.uint8)) > 0
            valid[pad_mask] = False

    # Note: 3D wrist-hood self-masking is handled directly in `ray_hits_robot_self_head` via `ra.cam(q)[0]`!
    return valid, gray, full_wall_v


# ---------------------------------------------------------------------------
# 2. Left-Side Cream 2-Drawer Cabinet + Brown U-Handle Detector
# ---------------------------------------------------------------------------
def detect_brown_handles_2d(rgb640, search_ymin=22, search_ymax=474, allow_far_small=False):
    """Detect the horizontal warm reddish-brown U-handles on the cream-ivory 2-drawer cabinet.
    Rejects cool bluish frosted-glass window gaps (`R - B <= 4`), greenish-tan cardboard boxes (`G > R`),
    warm yellow-orange pine wooden tabletops (`surround_rb > 29` or `surround_s > 68`), round cup prints (`aspect < 1.62`),
    and neutral black foam base shadows (`S < 36, |R - B| <= 6`) so handles stay crisp from 0.35 m to 1.85 m!
    """
    if rgb640 is None:
        return []
    H, W = rgb640.shape[:2]
    y0 = max(0, int(search_ymin))
    y1 = min(H, int(search_ymax))
    r_i = rgb640[:, :, 0].astype(np.int16)
    g_i = rgb640[:, :, 1].astype(np.int16)
    b_i = rgb640[:, :, 2].astype(np.int16)
    hsv = cv2.cvtColor(rgb640, cv2.COLOR_RGB2HSV)
    Hh, S, V = hsv[:, :, 0], hsv[:, :, 1], hsv[:, :, 2]

    # Genuine warm reddish-brown plastic handle:
    #   - Dark/mid brown handle core (`V in [16..112], S >= 36`)
    #   - Brighter sunlit far-range brown handle (`V in [113..146], S >= 78`, e.g. `144342` `[134, 110, 83]`)
    #   - Never matches shadowed cream drawer front (`V >= 118, S <= 68`), black foam pad (`S < 36`), or frosted glass!
    brown = (
        ((Hh <= 26) | (Hh >= 152))
        & (V >= 8)
        & (((V <= 112) & (S >= 36)) | ((V <= 146) & (S >= 78)) | (((r_i - g_i) >= 22) & (V <= 125)))
        & ((r_i - b_i) >= 8)
        & ((r_i - g_i) >= 6)
    ).astype(np.uint8) * 255
    brown[:y0, :] = 0
    brown[y1:, :] = 0
    brown[360:, 530:] = 0
    brown = cv2.morphologyEx(brown, cv2.MORPH_CLOSE, np.ones((3, 7 if allow_far_small else 9), np.uint8))
    brown = cv2.morphologyEx(brown, cv2.MORPH_OPEN, np.ones((2, 3 if allow_far_small else 4), np.uint8))

    # Support both warm AWB (`R - B >= 2`) and cold-start bluish AWB (`R - G >= 3, R - B >= -6`, e.g. `094831` `[166,161,168]`)
    cream_white = (S <= 82) & (V >= 102) & (
        ((r_i - b_i) >= 2)
        | (((r_i - g_i) >= 3) & ((r_i - b_i) >= -6))
        | ((S <= 22) & (V >= 118) & ((r_i - g_i) >= -1) & ((r_i - b_i) >= -4))
    )
    min_area = 34 if allow_far_small else 82
    min_w = 12 if allow_far_small else 20
    min_h = 3 if allow_far_small else 4
    num, _, stats, centroids = cv2.connectedComponentsWithStats(brown)
    cands = []
    for lbl in range(1, num):
        x, y, w, h, area = [int(v) for v in stats[lbl]]
        if area < min_area or area > 3600 or w < min_w or w > 145 or h < min_h or h > 58:
            continue
        is_far_small = bool(area < 82 or w < 20 or h < 4)
        aspect = w / float(max(h, 1))
        min_asp = 1.50 if is_far_small else 1.62
        if aspect < min_asp or aspect > 7.2:
            continue
        pad_x = max(8 if is_far_small else 10, w // 3)
        pad_y_up = max(8 if is_far_small else 10, min(24, h))
        pad_y_dn = max(6 if is_far_small else 8, min(16, max(4, h // 2)))
        rx0, ry0 = max(0, x - pad_x), max(0, y - pad_y_up)
        rx1, ry1 = min(W, x + w + pad_x), min(H, y + h + pad_y_dn)
        patch_white = cream_white[ry0:ry1, rx0:rx1]
        white_ratio = float(np.mean(patch_white)) if patch_white.size > 0 else 0.0
        top_white = float(np.mean(cream_white[max(0, y - pad_y_up) : max(1, y), x : x + w])) if y > 2 else 0.0
        bot_white = float(np.mean(cream_white[min(H - 1, y + h) : min(H, y + h + pad_y_dn), x : x + w])) if (y + h) < (H - 1) else 0.25
        lx0, lx1 = max(0, x - max(10 if is_far_small else 12, w // 2)), max(0, x - 2)
        gx0, gx1 = min(W, x + w + 2), min(W, x + w + max(10 if is_far_small else 12, w // 2))
        flank_y0, flank_y1 = max(0, y - 4), min(H, y + min(h, 22))
        left_white = float(np.mean(cream_white[flank_y0:flank_y1, lx0:lx1])) if lx1 > lx0 else 0.0
        right_white = float(np.mean(cream_white[flank_y0:flank_y1, gx0:gx1])) if gx1 > gx0 else 0.0
        # Real drawer handles sit inside a cream drawer front (cream above AND below `bot_white >= 0.18`),
        # rejecting dark cabinet-to-black-foam bottom seam shadows (`bot_white = 0.00..0.08` in `111103/120424`)!
        if white_ratio < 0.24 or top_white < 0.28 or bot_white < 0.18 or (left_white < 0.26 and right_white < 0.26):
            continue
        # Measure surround color on the outer ring excluding `[y:y+h, x:x+w]` so the reddish-brown handle itself
        # never inflates `sur_rb` above 37.5 on warmer Head camera `2609068` (`111103` ring `sur_rb = 36.0` vs box `39.0`)!
        ring_mask = np.ones((ry1 - ry0, rx1 - rx0), dtype=bool)
        ring_mask[max(0, y - ry0) : min(ry1 - ry0, y + h - ry0), max(0, x - rx0) : min(rx1 - rx0, x + w - rx0)] = False
        if not np.any(ring_mask):
            ring_mask[:, :] = True
        sur_r = float(np.median(r_i[ry0:ry1, rx0:rx1][ring_mask]))
        sur_g = float(np.median(g_i[ry0:ry1, rx0:rx1][ring_mask]))
        sur_rb = float(np.median((r_i - b_i)[ry0:ry1, rx0:rx1][ring_mask]))
        sur_s = float(np.median(S[ry0:ry1, rx0:rx1][ring_mask]))
        if sur_rb > 39.5 or sur_s > 72.0:
            continue
        # Far small handle pairs (`12..19 px`) MUST sit on warm ivory-cream cabinet plastic (`sur_rb >= 8.5, sur_s >= 14`),
        # 100% rejecting dark spots/chair bars on cool-white trousers or sneakers (`sur_rb ~ 0..5, sur_s ~ 4..11` in `121750`)!
        if is_far_small and (sur_rb < 8.5 or sur_s < 14.0):
            continue
        handle_rg = float(np.median((r_i - g_i)[y : y + h, x : x + w]))
        warm_awb_ok = (sur_rb >= 4.5) and (sur_g <= sur_r + 0.5)
        cool_awb_ok = (handle_rg >= 22.0) and ((sur_r - sur_g) >= 0.5) and (sur_rb >= -5.5)
        if not (warm_awb_ok or cool_awb_ok):
            continue
        handle_v = float(np.median(V[y : y + h, x : x + w]))
        panel_vals = V[ry0:ry1, rx0:rx1][patch_white]
        panel_v = float(np.median(panel_vals)) if panel_vals.size > 0 else 0.0
        if panel_v - handle_v < (27.0 if is_far_small else 32.0):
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
            "surround_rb": round(sur_rb, 1),
            "contrast_dv": round(panel_v - handle_v, 1),
            "is_far_small": is_far_small,
        })
    cands.sort(key=lambda c: c["area"], reverse=True)
    return cands


def detect_left_drawer_cabinet_head(
    rgb640,
    gimbal_pan,
    gimbal_tilt,
    lidar_front_x_m=None,
    wall_v_per_col=None,
    arm_a_pos5=None,
    arm_b_pos5=None,
    holding_a=False,
):
    """Detect the foam-elevated left-side cream 2-drawer cabinet and its target UPPER drawer handle
    (`Z_upper = 0.219 m`, matching `drawer-run-taught-20261217-203844` where `LEFT_OPEN_HOOK_DOWN_KFS` hooks
    the upper drawer and `PLACE_SWING_AND_DESCEND_IN_DRAWER_KFS` places items inside it!) in Head RGB,
    optionally fused with verified 2D LiDAR cabinet front plane `lidar_front_x_m`.
    """
    if rgb640 is None:
        return {"visible": False}
    raw_cands = detect_brown_handles_2d(rgb640, search_ymin=22, search_ymax=474, allow_far_small=True)
    if not raw_cands:
        return {"visible": False}
    if arm_a_pos5 is not None or arm_b_pos5 is not None:
        cands = [
            c for c in raw_cands
            if not ray_hits_robot_self_head(
                float(c["uv"][0]), float(c["uv"][1]), gimbal_pan, gimbal_tilt,
                arm_a_pos5=arm_a_pos5, arm_b_pos5=arm_b_pos5, holding_a=holding_a,
                color_receptacle_only=True,
            )
        ]
    else:
        cands = raw_cands
    if not cands:
        return {"visible": False}

    # Group handles that stack vertically (upper & lower drawer handles of the 2-drawer cabinet!).
    # Supports far-range (`1.2..1.85 m`) 12..19 px handles ONLY when they form a clean vertically stacked pair!
    r_p = rgb640[:, :, 0].astype(np.int16)
    g_p = rgb640[:, :, 1].astype(np.int16)
    b_p = rgb640[:, :, 2].astype(np.int16)
    hsv_p = cv2.cvtColor(rgb640, cv2.COLOR_RGB2HSV)
    cream_panel_mask = (hsv_p[:, :, 1] <= 84) & (hsv_p[:, :, 2] >= 102) & (
        ((r_p - b_p) >= 2)
        | (((r_p - g_p) >= 3) & ((r_p - b_p) >= -6))
        | ((hsv_p[:, :, 1] <= 22) & (hsv_p[:, :, 2] >= 118) & ((r_p - g_p) >= -1) & ((r_p - b_p) >= -4))
    )
    best_pair = None
    best_pair_score = -1.0
    for i, a in enumerate(cands):
        for b in cands[i + 1 :]:
            up, lo = (a, b) if float(a["uv"][1]) <= float(b["uv"][1]) else (b, a)
            du = abs(float(up["uv"][0]) - float(lo["uv"][0]))
            dv = float(lo["uv"][1]) - float(up["uv"][1])
            w_up, w_lo = float(up["width_px"]), float(lo["width_px"])
            h_up, h_lo = float(up["height_px"]), float(lo["height_px"])
            max_du = max(36.0, min(65.0, 0.92 * max(w_up, w_lo)))
            # True upper+lower drawer handles have ~5.3 cm of cream drawer panel between `up_y1` and `lo_y0`
            # (`dv >= 0.86 * max(w)` even under oblique pan/tilt foreshortening like `203759` `dv=47.5, w=51`),
            # whereas top/bottom strips of a SINGLE split handle have dark handle interior (`between_cream < 0.30`)!
            min_dv = max(13.0, 0.86 * max(w_up, w_lo), 1.65 * max(h_up, h_lo))
            gap_y0 = min(rgb640.shape[0] - 1, int(up["bbox"][3]) + 1)
            gap_y1 = max(gap_y0 + 1, min(rgb640.shape[0], int(lo["bbox"][1])))
            gap_x0 = max(0, int(min(up["bbox"][0], lo["bbox"][0])))
            gap_x1 = min(rgb640.shape[1], int(max(up["bbox"][2], lo["bbox"][2])))
            if int(lo["bbox"][1]) - int(up["bbox"][3]) < max(5, int(0.32 * max(w_up, w_lo))):
                continue
            gap_patch = cream_panel_mask[gap_y0:gap_y1, gap_x0:gap_x1]
            between_cream = float(np.mean(gap_patch)) if gap_patch.size > 0 else 0.0
            if between_cream < 0.38:
                continue
            if du <= max_du and min_dv <= dv <= 148.0 and 0.48 <= (w_up / max(1.0, w_lo)) <= 2.08:
                sc = float(up["area"] + lo["area"]) - 1.5 * du
                if sc > best_pair_score:
                    best_pair_score = sc
                    best_pair = (up, lo)

    if best_pair is not None:
        # Target the UPPER drawer handle (smaller `v`, `Z = 0.219 m`), which `LEFT_OPEN_HOOK_DOWN_KFS` pulls open!
        upper_h, lower_h = best_pair
        target_h = upper_h
        two_handles = True
    else:
        # Single-handle fallback must be full-size (`not is_far_small`), strict `surround_rb <= 28.5` (zero wooden-table FPs!),
        # and not hugging top/bottom border noise!
        max_single_v = 468.0 if (lidar_front_x_m is not None and float(lidar_front_x_m) <= 0.65) else 446.0
        valid_single = [
            c for c in cands
            if (not c.get("is_far_small", False))
            and float(c.get("surround_rb", 0.0)) <= 28.5
            and float(c["uv"][1]) <= max_single_v
            and (float(c["uv"][1]) >= 48.0 or float(c.get("surround_rb", 0.0)) >= 14.0)
        ]
        if not valid_single:
            return {"visible": False}
        target_h = valid_single[0]
        upper_h = target_h
        lower_h = None
        two_handles = False

    uh, vh = float(target_h["uv"][0]), float(target_h["uv"][1])
    oh, dh = aik.head_uv_to_chassis_ray(uh, vh, gimbal_pan, gimbal_tilt)

    # Fuse with 2D LiDAR cabinet front plane when facing the cabinet close-up (`dh[0] > 0.42` and `lidar_front_x_m` valid)
    pt = None
    method = "head_handle_z_plane"
    if lidar_front_x_m is not None and 0.22 <= float(lidar_front_x_m) <= 1.05 and float(dh[0]) > 0.42:
        x_handle_plane = float(lidar_front_x_m) - 0.017
        t = (x_handle_plane - float(oh[0])) / float(dh[0])
        if 0.12 <= t <= 1.25:
            cand_pt = oh + t * dh
            if 0.08 <= float(cand_pt[2]) <= 0.36:
                pt = cand_pt
                method = "head_handle_lidar_plane"

    if pt is None:
        # Intersect directly with calibrated foam-elevated UPPER handle height Z = 0.219 m
        pt_z = aik.intersect_ray_z_plane(oh, dh, target_z_m=FOAM_CABINET_UPPER_HANDLE_Z_M)
        if pt_z is not None and 0.18 <= float(math.hypot(pt_z[0], pt_z[1])) <= 2.45:
            pt = pt_z
            # When BOTH upper & lower handles are cleanly resolved (`two_handles == True`), cross-check/fuse with
            # tilt-backlash-invariant vertical handle spacing `dv_px` (`113638` ground truth: `dist_xy = 0.4359 m` at `dv = 72.9 px`)
            # so downward gimbal gear backlash (`2355 -> 2230`) can NEVER underestimate cabinet distance by 5..15 cm!
            if two_handles and lower_h is not None:
                dv_pair = abs(float(lower_h["uv"][1]) - float(upper_h["uv"][1]))
                if 18.0 <= dv_pair <= 125.0:
                    dist_xy_z = float(math.hypot(pt_z[0], pt_z[1]))
                    dist_xy_dv = 0.4359 * (72.9 / dv_pair)
                    if dist_xy_dv > dist_xy_z + 0.022:
                        w_dv = 0.65 if dv_pair >= 36.0 else 0.45
                        scale_xy = ((1.0 - w_dv) * dist_xy_z + w_dv * dist_xy_dv) / max(dist_xy_z, 1e-4)
                        pt = np.array([float(pt_z[0]) * scale_xy, float(pt_z[1]) * scale_xy, float(pt_z[2])], dtype=float)
                        method = "head_handle_z_plus_dv"
        else:
            dist_w = max(0.25, min(2.20, mcl.HEAD_FX * 0.066 / max(float(target_h["width_px"]), 16.0)))
            pt = oh + dist_w * dh
            method = "head_handle_width"

    dist = float(math.hypot(pt[0], pt[1]))
    if not (0.18 <= dist <= 2.45):
        return {"visible": False}

    # Physical 3D metric width sanity check (`6.2 cm` real handle bar -> apparent `3.2..4.7 cm` inner core;
    # 100% rejects `1.5..2.5 cm` close-range wooden-table / held-cup print specks when `two_handles == False`!)
    if not two_handles:
        ray_len_3d = float(np.linalg.norm(np.asarray(pt, dtype=float) - np.asarray(oh, dtype=float)))
        est_handle_w_m = float(target_h["width_px"]) * ray_len_3d / float(mcl.HEAD_FX)
        if not (0.0285 <= est_handle_w_m <= 0.1200):
            return {"visible": False}

    bx0, by0, bx1, by1 = target_h["bbox"]
    if lower_h is not None:
        lbx0, lby0, lbx1, lby1 = lower_h["bbox"]
        cab_bbox = [max(0, min(bx0, lbx0) - target_h["width_px"]), max(0, by0 - 35),
                    min(640, max(bx1, lbx1) + target_h["width_px"]), min(480, lby1 + 45)]
    else:
        cab_bbox = [max(0, bx0 - target_h["width_px"]), max(0, by0 - 45),
                    min(640, bx1 + target_h["width_px"]), min(480, by1 + 55)]

    return {
        "visible": True,
        "kind": "left_drawer_cabinet",
        "label_cn": ITEM_LABEL_CN["left_drawer_cabinet"],
        "source": method,
        "two_handles_confirmed": two_handles,
        "uv": [round(uh, 1), round(vh, 1)],
        "upper_handle": upper_h,
        "lower_handle": lower_h if lower_h is not None else target_h,
        "bbox_xyxy": [int(v) for v in cab_bbox],
        "xyz_chassis_m": [round(float(pt[0]), 4), round(float(pt[1]), 4), round(float(pt[2]), 4)],
        "distance_m": round(dist, 4),
        "score": round(float(target_h["area"]) * (1.8 if two_handles else 1.0), 1),
    }


# ---------------------------------------------------------------------------
# 3. Receptacle Detectors (False-Positive-Free Black Bin, Blue Basket & Left Cabinet)
# ---------------------------------------------------------------------------
def detect_receptacles_head(rgb640, gimbal_pan, gimbal_tilt, wall_v_per_col=None, lidar_front_x_m=None, arm_a_pos5=None, arm_b_pos5=None, holding_a=False):
    out = {
        "black_trash_bin": {"visible": False},
        "blue_basket": {"visible": False},
        "left_drawer_cabinet": {"visible": False},
    }
    if rgb640 is None:
        return out

    H, W = rgb640.shape[:2]
    if wall_v_per_col is None:
        _, _, wall_v_per_col = build_head_floor_and_wall_mask(rgb640, gimbal_pan=gimbal_pan, gimbal_tilt=gimbal_tilt)

    hsv = cv2.cvtColor(rgb640, cv2.COLOR_RGB2HSV)
    gray = cv2.cvtColor(rgb640, cv2.COLOR_RGB2GRAY)
    r_i = rgb640[:, :, 0].astype(np.int16)
    g_i = rgb640[:, :, 1].astype(np.int16)
    b_i = rgb640[:, :, 2].astype(np.int16)

    # A) Black Trash Bin: Vivid Peach-Orange Rim + Enclosed Pitch-Dark Interior Cavity BELOW Room Wall Baseboard!
    orange_rim = (
        (hsv[:, :, 0] >= 5) & (hsv[:, :, 0] <= 24)
        & (hsv[:, :, 1] >= 95) & (hsv[:, :, 2] >= 105)
        & ((r_i - b_i) >= 65) & ((r_i - g_i) >= 24)
    )
    orange_rim[: int(H * 0.14), :] = False
    orange_rim = cv2.morphologyEx(orange_rim.astype(np.uint8), cv2.MORPH_CLOSE, np.ones((7, 7), np.uint8)) > 0
    dark_bin = gray < 50
    dark_bin[: int(H * 0.14), :] = False

    # Room background wall baseboard height (22nd percentile across columns ignores foreground dark trash-bin cylinder!)
    room_wall_v = int(np.percentile(wall_v_per_col, 22)) if wall_v_per_col is not None and len(wall_v_per_col) > 0 else int(H * 0.22)

    num_o, _, st_o, _ = cv2.connectedComponentsWithStats(orange_rim.astype(np.uint8), connectivity=8)
    best_bin = None
    best_bin_s = -1.0
    for i in range(1, num_o):
        rx, ry, rw, rh, r_area = st_o[i]
        if r_area < 260 or rw < 46:
            continue
        # Note: a 27.5 cm tall foreground trash bin stands IN FRONT OF the wall baseboard (so its top orange rim `ry`
        # can sit higher in the image than `room_wall_v`, while `wall_v_per_col[mid_col]` gets pulled down to the bin's black base!).
        # We validate foreground floor contact via `v_bottom > room_wall_v + 18` below instead of rejecting the top rim!
        if ray_hits_robot_self_head(rx + 0.5 * rw, ry + 0.5 * rh, gimbal_pan, gimbal_tilt, arm_a_pos5=arm_a_pos5, arm_b_pos5=arm_b_pos5, holding_a=holding_a, color_receptacle_only=True):
            continue

        # Must enclose a genuine pitch-dark opening cavity inside/just below the orange rim horizontal bounds
        ix0, ix1 = max(0, rx + 4), min(W, rx + rw - 4)
        iy0, iy1 = max(0, ry + 2), min(H, ry + rh + 26)
        if ix1 <= ix0 or iy1 <= iy0:
            continue
        cav_patch = gray[iy0:iy1, ix0:ix1] < 48
        cav_px = int(cav_patch.sum())
        if cav_px < 160:
            continue

        cy0, cy1 = max(0, ry), min(H, ry + max(rh * 4, 155))
        cx0, cx1 = max(0, rx - 8), min(W, rx + rw + 8)
        dark_px = int(dark_bin[cy0:cy1, cx0:cx1].sum())
        if dark_px < 1100:
            continue

        ys_c, xs_c = np.nonzero(cav_patch)
        u_cav = float(xs_c.mean()) + ix0
        v_cav = float(ys_c.mean()) + iy0

        body_sub = dark_bin[ry : min(H, ry + int(rw * 1.75)), rx : rx + rw]
        by_s, _ = np.nonzero(body_sub)
        v_bottom = float(ry + by_s.max()) if len(by_s) > 50 else float(ry + rh * 2.2)
        if (v_bottom - float(ry + rh)) < 30.0 or v_bottom <= room_wall_v + 18:
            continue

        # Project the bin's floor-contact base (`u_cav, v_bottom`) onto `Z=0.015 m` (4x better conditioned than intersecting
        # a nearly-horizontal top-rim ray with `Z=0.270 m` only 13 cm below the 40 cm Head camera!), then step +9 cm radially to bin center!
        o_b, d_b = aik.head_uv_to_chassis_ray(u_cav, min(H - 2.0, v_bottom), gimbal_pan, gimbal_tilt)
        xyz_base = aik.intersect_ray_z_plane(o_b, d_b, target_z_m=0.015)
        if xyz_base is not None:
            ang_b = math.atan2(float(xyz_base[1]), float(xyz_base[0]))
            xyz_rim = np.array([float(xyz_base[0]) + 0.085 * math.cos(ang_b), float(xyz_base[1]) + 0.085 * math.sin(ang_b), BLACK_BIN_RIM_Z_M], dtype=float)
        else:
            o_h, d_h = aik.head_uv_to_chassis_ray(u_cav, v_cav, gimbal_pan, gimbal_tilt)
            xyz_rim = aik.intersect_ray_z_plane(o_h, d_h, target_z_m=BLACK_BIN_RIM_Z_M)
        if xyz_rim is None:
            continue
        dist = float(math.hypot(xyz_rim[0], xyz_rim[1]))
        if not (0.22 <= dist <= 1.95):
            continue
        # Apparent rim width of ~26 cm trash bin at distance `dist`
        est_rim_m = rw * dist / mcl.HEAD_FX
        if not (0.13 <= est_rim_m <= 0.46):
            continue

        score = float(r_area + 0.4 * min(dark_px, 12000))
        if score > best_bin_s:
            best_bin_s = score
            best_bin = {
                "visible": True,
                "kind": "black_trash_bin",
                "label_cn": ITEM_LABEL_CN["black_trash_bin"],
                "source": "head_rgb_ray",
                "uv": [round(u_cav, 1), round(v_cav, 1)],
                "bbox_xyxy": [int(rx), int(ry), int(rx + rw), int(max(ry + rh, v_bottom))],
                "area": int(r_area + dark_px),
                "xyz_chassis_m": [round(float(xyz_rim[0]), 4), round(float(xyz_rim[1]), 4), BLACK_BIN_RIM_Z_M],
                "rim_height_m": 0.275,
                "distance_m": round(dist, 4),
                "score": round(score, 1),
            }
    if best_bin is not None:
        out["black_trash_bin"] = best_bin

    # B) Blue Basket: Large Pastel Sky-Blue Plastic Tray (rejects cool-gray floor reflections, small rolled blue cloth,
    #    AND dark royal/navy-blue hallway ottoman furniture `[R=1, G=38, B=87, S=252, V=87]` outside rear doorway in `174010`!)
    sky_blue = (
        (hsv[:, :, 0] >= 88) & (hsv[:, :, 0] <= 113)
        & (hsv[:, :, 1] >= 46) & (hsv[:, :, 1] <= 172)
        & (hsv[:, :, 2] >= 132)
        & (r_i >= 32)
        & ((b_i - r_i) >= 28) & ((g_i - r_i) >= 12)
    )
    sky_blue[: int(H * 0.14), :] = False
    # Use a gentle 5x5 close (not 9x9) so a distant floor `blue_basket` never merges across a 9-px gap into a held `blue_cloth`!
    sky_blue = cv2.morphologyEx(sky_blue.astype(np.uint8), cv2.MORPH_CLOSE, np.ones((5, 5), np.uint8)) > 0
    num_b, lbl_b, st_b, _ = cv2.connectedComponentsWithStats(sky_blue.astype(np.uint8), connectivity=8)

    best_bsk = None
    best_bsk_s = -1.0
    for i in range(1, num_b):
        bx, by, bw, bh, b_area = st_b[i]
        if b_area < 520 or max(bw, bh) < 40:
            continue
        if (by + bh) <= room_wall_v + 14:
            continue
        u_mid = float(bx + 0.5 * bw)
        v_mid = float(by + 0.52 * bh)
        if ray_hits_robot_self_head(u_mid, v_mid, gimbal_pan, gimbal_tilt, arm_a_pos5=arm_a_pos5, arm_b_pos5=arm_b_pos5, holding_a=holding_a, color_receptacle_only=True):
            continue
        o_h, d_h = aik.head_uv_to_chassis_ray(u_mid, v_mid, gimbal_pan, gimbal_tilt)
        xyz_b = aik.intersect_ray_z_plane(o_h, d_h, target_z_m=0.035)
        if xyz_b is None:
            continue
        dist = float(math.hypot(xyz_b[0], xyz_b[1]))
        if not (0.20 <= dist <= 1.95):
            continue
        est_span_m = max(bw, bh) * dist / mcl.HEAD_FX
        min_span_m = min(bw, bh) * dist / mcl.HEAD_FX
        touches_border = (bx <= 6) or ((bx + bw) >= W - 6)
        # Physical blue basket on floor is horizontal (`bh <= 1.45 * bw`), NEVER a tall vertical curtain (`bh > 1.45 * bw`, e.g. dangling cloth at right edge!)
        if bh > 1.45 * max(1, bw):
            continue
        near_detected_bin = bool(
            best_bin is not None
            and math.hypot(float(xyz_b[0]) - float(best_bin["xyz_chassis_m"][0]), float(xyz_b[1]) - float(best_bin["xyz_chassis_m"][1])) <= 0.78
        )
        far_horizontal_tray = bool(dist >= 0.98 and bw >= 1.45 * max(1, bh))
        if touches_border and b_area >= 1800:
            if est_span_m < 0.138 or min_span_m < 0.095:
                continue
        elif near_detected_bin or far_horizontal_tray:
            # In `102350/receptacle-search-miss-blue_basket-head.jpg` (`dist=1.20m` across the room from far-left glass corner),
            # foreshortened `blue_basket` (`60x31, area=1355`) next to `black_trash_bin` had `span=(0.149m, 0.077m)`.
            if est_span_m < 0.128 or min_span_m < 0.062:
                continue
        else:
            if est_span_m < 0.158 or min_span_m < 0.088:
                continue

        eroded = cv2.erode((lbl_b == i).astype(np.uint8), np.ones((11, 11), np.uint8))
        if int(eroded.sum()) >= 120:
            ey_s, ex_s = np.nonzero(eroded)
            u_in, v_in = float(ex_s.mean()), float(ey_s.mean())
        else:
            u_in, v_in = u_mid, v_mid
        o_in, d_in = aik.head_uv_to_chassis_ray(u_in, v_in, gimbal_pan, gimbal_tilt)
        xyz_in = aik.intersect_ray_z_plane(o_in, d_in, target_z_m=0.025)
        if xyz_in is None:
            xyz_in = xyz_b

        score = float(b_area)
        if score > best_bsk_s:
            best_bsk_s = score
            best_bsk = {
                "visible": True,
                "kind": "blue_basket",
                "label_cn": ITEM_LABEL_CN["blue_basket"],
                "source": "head_rgb_ray",
                "uv": [round(u_in, 1), round(v_in, 1)],
                "bbox_xyxy": [int(bx), int(by), int(bx + bw), int(by + bh)],
                "area": int(b_area),
                "xyz_chassis_m": [round(float(xyz_in[0]), 4), round(float(xyz_in[1]), 4), 0.025],
                "rim_height_m": BLUE_BASKET_RIM_Z_M,
                "distance_m": round(float(math.hypot(xyz_in[0], xyz_in[1])), 4),
                "score": round(score, 1),
            }
    if best_bsk is not None:
        out["blue_basket"] = best_bsk

    # C) Left Cream 2-Drawer Cabinet on Foam Pad
    out["left_drawer_cabinet"] = detect_left_drawer_cabinet_head(
        rgb640,
        gimbal_pan,
        gimbal_tilt,
        lidar_front_x_m=lidar_front_x_m,
        wall_v_per_col=wall_v_per_col,
        arm_a_pos5=arm_a_pos5,
        arm_b_pos5=arm_b_pos5,
        holding_a=holding_a,
    )
    return out


def detect_receptacles_wrist(rgb640, arm_pos5):
    """Detect `black_trash_bin` or `blue_basket` in RightWrist RGB while masking robot's bottom chassis & jaws,
    and rejecting small floor items (`water_bottle` blue label / `blue_cloth`) whose footprint is far smaller than a basket!
    """
    if rgb640 is None or arm_pos5 is None:
        return {"black_trash_bin": {"visible": False}, "blue_basket": {"visible": False}}
    masked = rgb640.copy()
    H = masked.shape[0]
    # Mask full lower 28% across ENTIRE width (both jaws AND white rounded robot chassis skirt on bottom-left!)
    masked[int(H * 0.72) :, :, :] = 95
    out = _base_tp.detect_receptacles_wrist(masked, arm_pos5)
    for rk in ("black_trash_bin", "blue_basket"):
        det = out.get(rk) or {}
        if not det.get("visible"):
            continue
        bb = det.get("bbox_xyxy") or [0, 0, 0, 0]
        bw = int(bb[2]) - int(bb[0])
        bh = int(bb[3]) - int(bb[1])
        area = int(det.get("area", 0))
        # A real laundry basket / trash bin in close RightWrist view spans >= 145x90 px and area >= 10500 px;
        # small blue labels on `water_bottle` (e.g. 93x77, area ~5600 in run 142346) or `blue_cloth` must NEVER match!
        if rk == "blue_basket" and (area < 10500 or bw < 145 or bh < 90):
            out[rk] = {"visible": False}
            continue
        if rk == "black_trash_bin" and (area < 8500 or bw < 125 or bh < 85):
            out[rk] = {"visible": False}
            continue
        if det.get("xyz_chassis_m"):
            cx, cy = det["xyz_chassis_m"][:2]
            if (-0.28 <= cx <= 0.235) and (-0.265 <= cy <= 0.265):
                out[rk] = {"visible": False}
    return out


# ---------------------------------------------------------------------------
# 4. Five-Item Floor Detector (Supports Bare-Floor `blue_cloth` & FK Self-Mask!)
# ---------------------------------------------------------------------------
def _point_in_receptacles(xy, recepts, margin=0.175):
    for r_key in ("black_trash_bin", "blue_basket", "left_drawer_cabinet"):
        r = (recepts or {}).get(r_key) or {}
        if r.get("visible") and r.get("xyz_chassis_m"):
            rx, ry = r["xyz_chassis_m"][:2]
            if math.hypot(float(xy[0]) - rx, float(xy[1]) - ry) <= margin:
                return True
    return False


def _uv_in_receptacle_bboxes(u, v, recepts, pad=10):
    for r_key in ("black_trash_bin", "blue_basket", "left_drawer_cabinet"):
        r = (recepts or {}).get(r_key) or {}
        bb = r.get("bbox_xyxy") if r.get("visible") else None
        if bb and (bb[0] - pad) <= u <= (bb[2] + pad) and (bb[1] - pad) <= v <= (bb[3] + pad):
            return True
    return False


def detect_items_in_frame(
    rgb640,
    mode="head",
    gimbal_pan=2048,
    gimbal_tilt=2245,
    arm_pos5=None,
    arm_b_pos5=None,
    recepts=None,
    yolo_dets=None,
    holding_a=False,
):
    """Detect all 5 floor items (`paper_cup`, `blue_cloth`, `water_bottle`, `white_paper`, `black_block`)
    in `640x480` Head or RightWrist RGB with accurate bare-floor `blue_cloth` disambiguation from `water_bottle`.
    """
    if rgb640 is None:
        return []
    H, W = rgb640.shape[:2]
    hsv = cv2.cvtColor(rgb640, cv2.COLOR_RGB2HSV)
    r_f = rgb640[:, :, 0].astype(np.float32)
    g_f = rgb640[:, :, 1].astype(np.float32)
    b_f = rgb640[:, :, 2].astype(np.float32)

    if mode == "head":
        valid, gray, wall_v_arr = build_head_floor_and_wall_mask(
            rgb640, arm_a_pos5=arm_pos5, arm_b_pos5=arm_b_pos5, gimbal_pan=gimbal_pan, gimbal_tilt=gimbal_tilt
        )
        src_name = "head_rgb_ray"
    else:
        gray = cv2.cvtColor(rgb640, cv2.COLOR_RGB2GRAY)
        valid = np.ones((H, W), dtype=bool)
        valid[:10, :] = False
        # Mask robot's rounded white/black left-bottom chassis skirt (`v >= 0.58*H, u <= 0.48*W`) AND both gripper jaws (`v >= 0.70*H`)!
        valid[int(H * 0.58) :, : int(W * 0.48)] = False
        valid[int(H * 0.66) :, int(W * 0.22) : int(W * 0.82)] = False
        valid[int(H * 0.70) :, :] = False
        wall_v_arr = np.zeros(W, dtype=np.int32)
        src_name = "rwrist_rgb_ray"

    for r_key in ("black_trash_bin", "blue_basket", "left_drawer_cabinet"):
        r = (recepts or {}).get(r_key) or {}
        bb = r.get("bbox_xyxy") if r.get("visible") else None
        if bb:
            valid[max(0, bb[1] - 8) : min(H, bb[3] + 8), max(0, bb[0] - 8) : min(W, bb[2] + 8)] = False

    def _project_uv(u_px, v_px, z_m):
        if mode == "head":
            if ray_hits_robot_self_head(
                u_px, v_px, gimbal_pan, gimbal_tilt, arm_a_pos5=arm_pos5, arm_b_pos5=arm_b_pos5, holding_a=holding_a
            ):
                return None
            o, d = aik.head_uv_to_chassis_ray(u_px, v_px, gimbal_pan, gimbal_tilt)
        else:
            if arm_pos5 is None:
                return None
            o, d = aik.rwrist_uv_to_chassis_ray(u_px, v_px, arm_pos5)
        p = aik.intersect_ray_z_plane(o, d, target_z_m=z_m)
        if p is None:
            return None
        if (-0.28 <= p[0] <= 0.165) and (-0.245 <= p[1] <= 0.245):
            return None
        dist = float(math.hypot(p[0], p[1]))
        max_d = 2.10 if mode == "head" else 0.54
        if not (0.16 <= dist <= max_d):
            return None
        if _point_in_receptacles(p, recepts, margin=0.165):
            return None
        return p

    g_blur = cv2.medianBlur(cv2.resize(gray, (max(8, W // 20), max(6, H // 20))), 5)
    bg_gray = cv2.resize(g_blur, (W, H), interpolation=cv2.INTER_LINEAR).astype(np.float32)
    valid_fl_vals = gray[valid]
    if valid_fl_vals.size >= 200:
        fl_global = float(np.median(valid_fl_vals))
        bg_gray = np.minimum(bg_gray, fl_global + 7.0)
    gray_f = gray.astype(np.float32)
    fx_cam = mcl.HEAD_FX if mode == "head" else aik.RWRIST_INTR_640["fx"]

    results = []

    # -----------------------------------------------------------------------
    # ITEM 0: `blue_cloth` (Rolled sky-blue microfiber cloth on bare floor OR box!)
    # Disambiguation vs `water_bottle`:
    #   - `blue_cloth` is solid opaque cyan-sky fabric: Hue `93..106.5`, high uniform saturation `med_s >= 96`,
    #     high solid bbox fill `area / (bw * bh) >= 0.40`, `B - R >= 46`, and NO detached blue screw cap nearby!
    #   - `water_bottle` has a royal-blue cap (`Hue ~ 108..122`) separated by clear PET plastic from a label band!
    # -----------------------------------------------------------------------
    cloth_blue = (
        valid
        & (hsv[:, :, 0] >= 90) & (hsv[:, :, 0] <= 115)
        & (hsv[:, :, 1] >= (68 if mode == "rwrist" else 74))
        & (hsv[:, :, 2] >= 75)
        & ((b_f - r_f) >= (32.0 if mode == "rwrist" else 36.0))
    )
    cloth_blue = (cv2.morphologyEx(cloth_blue.astype(np.uint8), cv2.MORPH_CLOSE, np.ones((7, 7), np.uint8)) > 0) & valid
    n_cl, lbl_cl, st_cl, cent_cl = cv2.connectedComponentsWithStats(cloth_blue.astype(np.uint8), connectivity=8)
    cloth_excl = np.zeros((H, W), dtype=bool)
    for i in range(1, n_cl):
        bx, by, bw, bh, area = st_cl[i]
        # Always mask sky-blue slivers clipped at the left/right image border (`104846` `u=0..16`) so they NEVER fall through into `water_bottle`!
        if bx <= 6 or (bx + bw) >= W - 6:
            if area < 420:
                cloth_excl[max(0, by - 10) : min(H, by + bh + 10), max(0, bx - 10) : min(W, bx + bw + 10)] = True
                continue
        if area < (120 if mode == "head" else 300):
            continue
        u_c, v_c = float(cent_cl[i][0]), float(cent_cl[i][1])
        if _uv_in_receptacle_bboxes(u_c, v_c, recepts, pad=12):
            continue
        comp_mask = lbl_cl == i
        med_h = float(np.median(hsv[comp_mask, 0]))
        med_s = float(np.median(hsv[comp_mask, 1]))
        fill_ratio = float(area) / float(max(1, bw * bh))

        # Check if there is a separate small royal-blue bottle cap/label within 16..76 px (characteristic of water_bottle!)
        has_detached_bottle_cap = False
        for j in range(1, n_cl):
            if j == i:
                continue
            _, _, jw, jh, j_area = st_cl[j]
            if 12 <= j_area <= int(1.85 * area):
                d_px = math.hypot(float(cent_cl[j][0]) - u_c, float(cent_cl[j][1]) - v_c)
                if 16.0 <= d_px <= 76.0:
                    has_detached_bottle_cap = True
                    break
        if has_detached_bottle_cap and area < 900:
            continue
        # Bare-floor rolled sky-blue cloth check
        if med_s < (76.0 if mode == "rwrist" else 82.0) or fill_ratio < 0.28 or med_h > 109.5:
            continue

        z_est = 0.032
        ys_m, xs_m = np.nonzero(comp_mask)
        # Aim 55% at the thickest interior fold (`distanceTransform` ridge) + 45% area centroid so partially
        # unfolded/draped cloth (`164050`) is pinched across its thick core rather than a thin single-layer corner!
        sub_mask = comp_mask[by : by + bh, bx : bx + bw].astype(np.uint8)
        dt = cv2.distanceTransform(sub_mask, cv2.DIST_L2, 3)
        dt_max = float(dt.max()) if dt.size > 0 else 0.0
        if dt_max >= 3.0:
            cy_loc, cx_loc = np.nonzero(dt >= 0.72 * dt_max)
            if len(cx_loc) >= 4:
                u_core = float(bx) + float(cx_loc.mean())
                v_core = float(by) + float(cy_loc.mean())
                u_c = 0.55 * u_core + 0.45 * u_c
                v_c = 0.55 * v_core + 0.45 * v_c
        p3 = _project_uv(u_c, v_c, z_est)
        if p3 is None:
            continue
        dist = float(math.hypot(p3[0], p3[1]))
        span_m = max(bw, bh) * dist / fx_cam
        if not (0.044 <= span_m <= 0.235):
            continue

        axis_yaw = None
        if len(xs_m) >= 45:
            pts_2d = np.column_stack([xs_m.astype(float), ys_m.astype(float)])
            eigvals, eigvecs = np.linalg.eigh(np.cov(pts_2d.T))
            if eigvals[1] > 1.32 * max(eigvals[0], 1e-3):
                v_maj = eigvecs[:, 1]
                p_tip = _project_uv(u_c + v_maj[0] * 22.0, v_c + v_maj[1] * 22.0, z_est)
                if p_tip is not None:
                    axis_yaw = round(math.atan2(float(p_tip[1] - p3[1]), float(p_tip[0] - p3[0])), 4)

        cloth_excl[max(0, by - 20) : min(H, by + bh + 20), max(0, bx - 20) : min(W, bx + bw + 20)] = True
        results.append({
            "visible": True,
            "kind": "blue_cloth",
            "label_cn": ITEM_LABEL_CN["blue_cloth"],
            "target_receptacle": ITEM_TO_RECEPTACLE["blue_cloth"],
            "source": src_name,
            "on_cardboard_box": False,
            "uv": [round(u_c, 1), round(v_c, 1)],
            "bottom_uv": [round(u_c, 1), float(by + bh)],
            "bbox_xyxy": [int(bx), int(by), int(bx + bw), int(by + bh)],
            "area": int(area),
            "axis_yaw_rad": axis_yaw,
            "xyz_chassis_m": [round(float(p3[0]), 4), round(float(p3[1]), 4), round(z_est, 4)],
            "distance_m": round(dist, 4),
            "score": round(float(area) * 1.45, 1),
        })

    valid = valid & (~cloth_excl)

    # -----------------------------------------------------------------------
    # ITEM 1: `water_bottle` (Blue screw cap + blue/purple label + clear PET waist)
    # -----------------------------------------------------------------------
    blue_bottle = (
        valid
        & (hsv[:, :, 0] >= 95) & (hsv[:, :, 0] <= 138)
        & (hsv[:, :, 1] >= (58 if mode == "rwrist" else 62))
        & (hsv[:, :, 2] >= 48)
        & ((b_f - r_f) >= (24.0 if mode == "rwrist" else 28.0))
    )
    blue_bottle = cv2.morphologyEx(blue_bottle.astype(np.uint8), cv2.MORPH_CLOSE, np.ones((5, 5), np.uint8)) > 0
    nb, lbl_bl, st_bl, cent_bl = cv2.connectedComponentsWithStats(blue_bottle.astype(np.uint8), connectivity=8)
    blue_parts = []
    for i in range(1, nb):
        bx, by, bw, bh, area = st_bl[i]
        # Reject 1..6 px thin chromatic-aberration fringes along high-contrast edges (e.g. run 153703 46-px chassis skirt fringe!)
        if area < (24 if mode == "head" else 85) or min(bw, bh) < (5 if mode == "head" else 11):
            continue
        u_c, v_c = float(cent_bl[i][0]), float(cent_bl[i][1])
        if _uv_in_receptacle_bboxes(u_c, v_c, recepts, pad=12):
            continue
        p3 = _project_uv(u_c, v_c, 0.026)
        if p3 is None:
            continue
        dist = float(math.hypot(p3[0], p3[1]))
        span_m = max(bw, bh) * dist / fx_cam
        if span_m > 0.135:
            continue
        blue_parts.append({
            "area": int(area),
            "uv": [u_c, v_c],
            "bbox": [int(bx), int(by), int(bx + bw), int(by + bh)],
            "xyz": p3,
            "mask_idx": i,
        })

    blue_parts.sort(key=lambda x: -x["area"])
    used_bp = set()
    for idx_a, bp_a in enumerate(blue_parts):
        if idx_a in used_bp:
            continue
        used_bp.add(idx_a)
        partner = None
        for idx_b, bp_b in enumerate(blue_parts):
            if idx_b in used_bp:
                continue
            d_3d = math.hypot(float(bp_a["xyz"][0] - bp_b["xyz"][0]), float(bp_a["xyz"][1] - bp_b["xyz"][1]))
            if d_3d <= 0.21:
                partner = bp_b
                used_bp.add(idx_b)
                break

        label_p = bp_a
        axis_yaw = None
        x0, y0, x1, y1 = bp_a["bbox"]
        tot_area = bp_a["area"]
        if partner is not None:
            cap_p = partner
            dx_ax = float(cap_p["xyz"][0] - label_p["xyz"][0])
            dy_ax = float(cap_p["xyz"][1] - label_p["xyz"][1])
            if math.hypot(dx_ax, dy_ax) >= 0.024:
                axis_yaw = round(math.atan2(dy_ax, dx_ax), 4)
            x0, y0 = min(x0, cap_p["bbox"][0]), min(y0, cap_p["bbox"][1])
            x1, y1 = max(x1, cap_p["bbox"][2]), max(y1, cap_p["bbox"][3])
            tot_area += cap_p["area"]
            grasp_xyz = 0.82 * label_p["xyz"] + 0.18 * cap_p["xyz"]
            grasp_uv = [0.82 * label_p["uv"][0] + 0.18 * cap_p["uv"][0], 0.82 * label_p["uv"][1] + 0.18 * cap_p["uv"][1]]
        else:
            ys_m, xs_m = np.nonzero(lbl_bl == label_p["mask_idx"])
            if len(xs_m) >= 20:
                pts_2d = np.column_stack([xs_m.astype(float), ys_m.astype(float)])
                eigvals, eigvecs = np.linalg.eigh(np.cov(pts_2d.T))
                if eigvals[1] > 1.5 * max(eigvals[0], 1e-3):
                    v_major = eigvecs[:, 1]
                    p_plus = _project_uv(label_p["uv"][0] - v_major[1] * 18.0, label_p["uv"][1] + v_major[0] * 18.0, 0.026)
                    if p_plus is not None:
                        axis_yaw = round(math.atan2(float(p_plus[1] - label_p["xyz"][1]), float(p_plus[0] - label_p["xyz"][0])), 4)
            grasp_xyz = label_p["xyz"]
            grasp_uv = label_p["uv"]

        if tot_area < (52 if mode == "head" else 165):
            continue
        # Reject single-component border-clipped blue slivers (`104846` side edge `x=0..16`, `144342` bottom-clipped `blue_cloth` `y1 >= H-4`)!
        if partner is None and (x0 <= 6 or x1 >= W - 6 or (mode == "head" and y1 >= H - 4)):
            continue

        results.append({
            "visible": True,
            "kind": "water_bottle",
            "label_cn": ITEM_LABEL_CN["water_bottle"],
            "target_receptacle": ITEM_TO_RECEPTACLE["water_bottle"],
            "source": src_name,
            "uv": [round(float(grasp_uv[0]), 1), round(float(grasp_uv[1]), 1)],
            "bottom_uv": [round(float(grasp_uv[0]), 1), float(y1)],
            "bbox_xyxy": [x0, y0, x1, y1],
            "area": int(tot_area),
            "axis_yaw_rad": axis_yaw,
            "xyz_chassis_m": [round(float(grasp_xyz[0]), 4), round(float(grasp_xyz[1]), 4), 0.030],
            "distance_m": round(float(math.hypot(grasp_xyz[0], grasp_xyz[1])), 4),
            "score": round(float(tot_area) * (2.2 if partner is not None else 1.2), 1),
        })

    bottle_excl = np.zeros((H, W), dtype=bool)
    for r_it in results:
        if r_it["kind"] == "water_bottle":
            bx0, by0, bx1, by1 = r_it["bbox_xyxy"]
            bottle_excl[max(0, by0 - 20) : min(H, by1 + 20), max(0, bx0 - 20) : min(W, bx1 + 20)] = True

    # -----------------------------------------------------------------------
    # ITEM 2: `black_block` (3.5 cm compact dark block -> `left_drawer_cabinet`)
    # -----------------------------------------------------------------------
    dark_blk = valid & (~bottle_excl) & (gray < 58) & ((gray < 40) | (hsv[:, :, 1] < 105))
    nd, lbl_d, st_d, cent_d = cv2.connectedComponentsWithStats(dark_blk.astype(np.uint8), connectivity=8)
    for i in range(1, nd):
        bx, by, bw, bh, area = st_d[i]
        if area < (10 if mode == "head" else 52):
            continue
        if bx <= 8 or (bx + bw) >= W - 8:
            continue
        u_c, v_c = float(cent_d[i][0]), float(cent_d[i][1])
        v_bot = float(by + bh)
        p3 = _project_uv(u_c, v_bot - 2.0, 0.018)
        if p3 is None:
            continue
        dist = float(math.hypot(p3[0], p3[1]))
        exp_lin = fx_cam * 0.042 / max(0.22, dist)
        if max(bw, bh) > max(20.0, 2.20 * exp_lin) or area < max(9, int(0.05 * exp_lin * exp_lin)):
            continue
        aspect = max(bw, bh) / max(1.0, float(min(bw, bh)))
        fill = area / float(max(1, bw * bh))
        if aspect > 4.2 or fill < 0.30:
            continue
        ry0, ry1 = max(0, by - 14), min(H, by + bh + 14)
        rx0, rx1 = max(0, bx - 14), min(W, bx + bw + 14)
        ring_m = np.ones((ry1 - ry0, rx1 - rx0), dtype=bool)
        ring_m[by - ry0 : by + bh - ry0, bx - rx0 : bx + bw - rx0] = False
        ring_vals = gray[ry0:ry1, rx0:rx1][ring_m]
        if ring_vals.size < 25 or float((ring_vals < 72).mean()) > 0.18:
            continue
        above_patch = gray[max(0, by - 22) : max(1, by), max(0, bx - 6) : min(W, bx + bw + 6)]
        if above_patch.size >= 16 and float(np.percentile(above_patch, 90)) >= float(np.median(ring_vals)) + 20.0:
            continue
        contrast = float(np.median(ring_vals)) - float(gray[lbl_d == i].mean())
        if contrast < 36.0:
            continue
        results.append({
            "visible": True,
            "kind": "black_block",
            "label_cn": ITEM_LABEL_CN["black_block"],
            "target_receptacle": ITEM_TO_RECEPTACLE["black_block"],
            "source": src_name,
            "uv": [round(u_c, 1), round(v_c, 1)],
            "bottom_uv": [round(u_c, 1), round(v_bot, 1)],
            "bbox_xyxy": [int(bx), int(by), int(bx + bw), int(by + bh)],
            "area": int(area),
            "xyz_chassis_m": [round(float(p3[0]), 4), round(float(p3[1]), 4), 0.020],
            "distance_m": round(dist, 4),
            "score": round(contrast * (area ** 0.6) * fill, 1),
        })

    blk_excl = np.zeros((H, W), dtype=bool)
    for r_it in results:
        if r_it["kind"] == "black_block":
            bx0, by0, bx1, by1 = r_it["bbox_xyxy"]
            blk_excl[max(0, by0 - 6) : min(H, by1 + 6), max(0, bx0 - 6) : min(W, bx1 + 6)] = True

    # -----------------------------------------------------------------------
    # ITEM 3: `paper_cup` FIRST (Warm cream-white standing cup with warm bowl / printed dots -> `blue_basket`!)
    # Running `paper_cup` before `white_paper` prevents top-down bright cup rims (`tilt=2043`) from being
    # misclassified as cool-white crumpled paper balls!
    # -----------------------------------------------------------------------
    # Allow standing 9-cm tall paper cup's top rim to rise up to 16 px across the background baseboard (`104846 scan-01/02`:
    # `wall_v=192, ry=194, v_bottom=242`), while validating true foreground floor contact via `v_bottom >= wall_v + 14` below!
    cup_valid = valid.copy()
    if mode == "head":
        for cx_i in range(W):
            wv_i = max(int(H * 0.14), int(wall_v_arr[cx_i]) - 16)
            if wv_i < int(wall_v_arr[cx_i]):
                cup_valid[wv_i : int(wall_v_arr[cx_i]), cx_i] = True
    warm_cream_rim = (
        cup_valid & (~bottle_excl) & (~blk_excl)
        & ((gray_f - bg_gray) >= 9.5)
        & (gray >= 130)
        & (
            (((r_f - b_f) >= 6.0) & ((g_f - b_f) >= 5.0) & (hsv[:, :, 1] >= 8) & (hsv[:, :, 1] <= 86))
            | (((gray_f - bg_gray) >= 20.0) & ((r_f - b_f) >= 1.0) & (hsv[:, :, 1] <= 65))
        )
    )
    warm_cream_rim = (cv2.morphologyEx(warm_cream_rim.astype(np.uint8), cv2.MORPH_CLOSE, np.ones((5, 5), np.uint8)) > 0) & cup_valid
    nc, _, st_c, cent_c = cv2.connectedComponentsWithStats(warm_cream_rim.astype(np.uint8), connectivity=8)
    for i in range(1, nc):
        rx, ry, rw, rh, r_area = st_c[i]
        if r_area < (18 if mode == "head" else 36) or rw < 11:
            continue
        if rx <= 1 or (rx + rw) >= W - 2:
            continue
        mid_col = max(0, min(W - 1, int(rx + 0.5 * rw)))
        if mode == "head" and ry <= int(wall_v_arr[mid_col]) - 16:
            continue
        body_y1 = min(H, int(ry + rh + rw * 1.45))
        sub_rb = (r_f - b_f)[ry:body_y1, rx : rx + rw]
        sub_gb = (g_f - b_f)[ry:body_y1, rx : rx + rw]
        sub_s = hsv[ry:body_y1, rx : rx + rw, 1]
        sub_g = gray_f[ry:body_y1, rx : rx + rw]
        # Disambiguate true warm cream cup (+ printed green/orange dots) from cool-white crumpled paper ball (`R - B <= 2`)!
        p88_rb = float(np.percentile(sub_rb, 88)) if sub_rb.size > 0 else 0.0
        warm_dots = int(((sub_s >= 22) & ((sub_rb >= 8.0) | (sub_gb >= 7.0))).sum())
        if p88_rb < 8.5 and warm_dots < 14:
            continue
        fl_rb = float(np.median((r_f - b_f)[max(0, ry - 10) : min(H, body_y1 + 10), max(0, rx - 18) : max(1, rx - 3)])) if rx > 18 else 6.0
        cup_body = (
            ((sub_g - bg_gray[ry:body_y1, rx : rx + rw]) >= 6.5)
            | ((sub_s >= 22) & ((sub_rb >= fl_rb + 4.0) | (sub_gb >= fl_rb + 3.5)))
        )
        by_s, _ = np.nonzero(cup_body)
        v_bottom = float(ry + rh) if len(by_s) < r_area else float(ry + np.percentile(by_s, 96))
        if mode == "head" and v_bottom <= float(wall_v_arr[mid_col]) + 13.0:
            continue
        cup_h = max(float(rh), v_bottom - float(ry))
        u_cup = float(cent_c[i][0])
        v_cup = float(0.5 * (ry + v_bottom))

        p_bot = _project_uv(u_cup, min(H - 2, v_bottom), 0.0)
        if p_bot is None:
            continue
        dist = float(math.hypot(p_bot[0], p_bot[1]))
        exp_w = fx_cam * 0.072 / max(0.20, dist)
        if not (0.40 * exp_w <= rw <= 2.25 * exp_w):
            continue
        # Standing 8.8-cm paper cup top-rim (`Z = 0.086 m`) ray intersection is immune to glossy floor
        # reflections stretching `v_bottom` downward (`133140` `y2=429` reflection made `p_bot` read 3.2 cm too close!).
        p_rim = _project_uv(float(cent_c[i][0]), float(cent_c[i][1]), 0.086) if mode == "head" else None
        if p_rim is not None and 0.16 <= float(math.hypot(p_rim[0], p_rim[1])) <= 1.55:
            xyz_cup = [
                round(float(p_rim[0]), 4),
                round(float(p_rim[1]), 4),
                0.048,
            ]
        else:
            ang = math.atan2(float(p_bot[1]), float(p_bot[0]))
            xyz_cup = [
                round(float(p_bot[0] + 0.032 * math.cos(ang)), 4),
                round(float(p_bot[1] + 0.032 * math.sin(ang)), 4),
                0.048,
            ]
        results.append({
            "visible": True,
            "kind": "paper_cup",
            "label_cn": ITEM_LABEL_CN["paper_cup"],
            "target_receptacle": ITEM_TO_RECEPTACLE["paper_cup"],
            "source": src_name,
            "uv": [round(u_cup, 1), round(v_cup, 1)],
            "rim_uv": [round(float(cent_c[i][0]), 1), round(float(cent_c[i][1]), 1)],
            "bottom_uv": [round(u_cup, 1), round(v_bottom, 1)],
            "bbox_xyxy": [int(rx), int(ry), int(rx + rw), int(round(ry + cup_h))],
            "area": int(len(by_s)),
            "xyz_chassis_m": xyz_cup,
            "distance_m": round(math.hypot(xyz_cup[0], xyz_cup[1]), 4),
            "score": round(float(r_area + 0.5 * len(by_s)) * 1.45, 1),
        })

    cup_excl = np.zeros((H, W), dtype=bool)
    for r_it in results:
        if r_it["kind"] == "paper_cup":
            bx0, by0, bx1, by1 = r_it["bbox_xyxy"]
            cup_excl[max(0, by0 - 10) : min(H, by1 + 10), max(0, bx0 - 10) : min(W, bx1 + 10)] = True

    # -----------------------------------------------------------------------
    # ITEM 4: `white_paper` (Cool-white crumpled paper ball -> `black_trash_bin`)
    # -----------------------------------------------------------------------
    cool_white = (
        valid & (~bottle_excl) & (~blk_excl) & (~cup_excl)
        & ((gray_f - bg_gray) >= 12.0)
        & (gray >= 116)
        & (hsv[:, :, 1] <= 55)
        & ((r_f - b_f) <= 4.0)
    )
    cool_merged = (cv2.dilate(cool_white.astype(np.uint8), np.ones((5, 5), np.uint8)) > 0) & valid
    np_c, lbl_p, st_p, _ = cv2.connectedComponentsWithStats(cool_merged.astype(np.uint8), connectivity=8)
    for i in range(1, np_c):
        bx, by, bw, bh, _ = st_p[i]
        raw_m = (lbl_p == i) & cool_white
        area = int(raw_m.sum())
        if area < (52 if mode == "head" else 34):
            continue
        if max(bw, bh) > 2.05 * max(1, min(bw, bh)):
            continue
        if mode == "head" and (by + bh) >= H - 2:
            continue
        if bx <= 5 or (bx + bw) >= W - 5:
            continue
        # At steep close-dock gaze (`tilt <= 2075`), reject any bright white arm-link tip entering the far right/left 58 px border!
        if mode == "head" and gimbal_tilt <= 2075 and ((bx + bw) >= W - 58 or bx <= 52):
            continue
        mid_col = max(0, min(W - 1, int(bx + 0.5 * bw)))
        if mode == "head" and by <= int(wall_v_arr[mid_col]) + 8:
            continue
        ys_p, xs_p = np.nonzero(raw_m)
        u_c, v_c = float(xs_p.mean()), float(ys_p.mean())
        v_bot = float(ys_p.max() + 2)
        p3 = _project_uv(u_c, v_bot, 0.008)
        if p3 is None:
            continue
        dist = float(math.hypot(p3[0], p3[1]))
        exp_lin = fx_cam * 0.058 / max(0.20, dist)
        if max(bw, bh) > max(26.0, 2.25 * exp_lin):
            continue
        patch_g = gray[max(0, by - 4) : min(H, by + bh + 10), max(0, bx - 5) : min(W, bx + bw + 5)]
        # Reject white plastic rim bordering a pitch-black wrist camera PCB / servo housing (`gray < 48` >= 8% in surrounding 16px box)!
        ring_dark = gray[max(0, by - 18) : min(H, by + bh + 16), max(0, bx - 16) : min(W, bx + bw + 16)]
        if ring_dark.size > 0 and float((ring_dark < 48).mean()) >= 0.08:
            continue
        fl_loc = float(np.median(bg_gray[by : by + bh, bx : bx + bw]))
        shadow_dip = fl_loc - float(np.percentile(patch_g, 10))
        peak_br = float(np.percentile(gray[raw_m], 88)) - fl_loc
        if peak_br < 17.5 or (mode == "head" and shadow_dip < 6.0):
            continue
        ang = math.atan2(float(p3[1]), float(p3[0]))
        xyz_p = [round(float(p3[0] + 0.020 * math.cos(ang)), 4), round(float(p3[1] + 0.020 * math.sin(ang)), 4), 0.028]
        results.append({
            "visible": True,
            "kind": "white_paper",
            "label_cn": ITEM_LABEL_CN["white_paper"],
            "target_receptacle": ITEM_TO_RECEPTACLE["white_paper"],
            "source": src_name,
            "uv": [round(u_c, 1), round(v_c, 1)],
            "bottom_uv": [round(u_c, 1), round(v_bot, 1)],
            "bbox_xyxy": [int(bx), int(by), int(bx + bw), int(by + bh)],
            "area": int(area),
            "xyz_chassis_m": xyz_p,
            "distance_m": round(math.hypot(xyz_p[0], xyz_p[1]), 4),
            "score": round(peak_br * (area ** 0.55) * (1.0 + 0.03 * max(0.0, shadow_dip)), 1),
        })

    # Optional YOLO semantic confirmation / rescue (routing strictly through ITEM_TO_RECEPTACLE!)
    if yolo_dets:
        cls_map = {32: "white_paper", 39: "water_bottle", 41: "paper_cup"}
        for yd in yolo_dets:
            k_y = cls_map.get(yd["cls"])
            if not k_y:
                continue
            yu, yv = yd["uv"]
            x0, y0, x1, y1 = yd["bbox"]
            if _uv_in_receptacle_bboxes(yu, yv, recepts, pad=15):
                continue
            if not valid[max(0, min(H - 1, int(yv))), max(0, min(W - 1, int(yu)))]:
                continue
            matched = False
            for r_it in results:
                if math.hypot(r_it["uv"][0] - yu, r_it["uv"][1] - yv) <= 44.0:
                    if r_it["kind"] == k_y:
                        r_it["score"] = round(r_it["score"] * (1.0 + yd["conf"]), 1)
                        r_it["yolo_confirmed"] = True
                    matched = True
            if not matched and yd["conf"] >= 0.30:
                p_bot = _project_uv(yu, min(H - 2, y1), 0.0 if k_y == "paper_cup" else 0.022)
                if p_bot is not None:
                    rad_off = 0.032 if k_y == "paper_cup" else 0.015
                    ang = math.atan2(float(p_bot[1]), float(p_bot[0]))
                    xyz_y = [
                        round(float(p_bot[0] + rad_off * math.cos(ang)), 4),
                        round(float(p_bot[1] + rad_off * math.sin(ang)), 4),
                        0.048 if k_y == "paper_cup" else 0.032,
                    ]
                    results.append({
                        "visible": True,
                        "kind": k_y,
                        "label_cn": ITEM_LABEL_CN[k_y],
                        "target_receptacle": ITEM_TO_RECEPTACLE[k_y],
                        "source": src_name,
                        "uv": [round(yu, 1), round(yv, 1)],
                        "bottom_uv": [round(yu, 1), round(y1, 1)],
                        "bbox_xyxy": [int(x0), int(y0), int(x1), int(y1)],
                        "area": int((x1 - x0) * (y1 - y0) * 0.5),
                        "yolo_confirmed": True,
                        "xyz_chassis_m": xyz_y,
                        "distance_m": round(math.hypot(xyz_y[0], xyz_y[1]), 4),
                        "score": round(yd["conf"] * 420.0, 1),
                    })

    # Per-kind NMS (12 cm) + cross-kind NMS (6.5 cm)
    kept = []
    for cand in sorted(results, key=lambda d: -d["score"]):
        dup = False
        for k in kept:
            d_xy = math.hypot(cand["xyz_chassis_m"][0] - k["xyz_chassis_m"][0], cand["xyz_chassis_m"][1] - k["xyz_chassis_m"][1])
            if (cand["kind"] == k["kind"] and d_xy < 0.12) or d_xy < 0.065:
                dup = True
                break
        if not dup:
            kept.append(cand)
    kept.sort(key=lambda d: d["distance_m"])
    return kept


def fuse_and_triangulate_five_scene(
    head_rgb,
    rwrist_rgb,
    gimbal_pan,
    gimbal_tilt,
    arm_a_pos5,
    arm_b_pos5=None,
    lidar_front_x_m=None,
    use_yolo=False,
    holding_a=False,
):
    """Dual-camera (Head + RightWrist) + optional 2D LiDAR 3D fusion for all 5 floor items & 3 receptacles."""
    _, _, wall_v = (
        build_head_floor_and_wall_mask(head_rgb, arm_a_pos5=arm_a_pos5, arm_b_pos5=arm_b_pos5, gimbal_pan=gimbal_pan, gimbal_tilt=gimbal_tilt)
        if head_rgb is not None
        else (None, None, None)
    )
    rec_h = detect_receptacles_head(
        head_rgb,
        gimbal_pan,
        gimbal_tilt,
        wall_v_per_col=wall_v,
        lidar_front_x_m=lidar_front_x_m,
        arm_a_pos5=arm_a_pos5,
        arm_b_pos5=arm_b_pos5,
        holding_a=holding_a,
    )
    rec_w = (
        detect_receptacles_wrist(rwrist_rgb, arm_a_pos5)
        if (rwrist_rgb is not None and arm_a_pos5 is not None and not holding_a)
        else {"black_trash_bin": {"visible": False}, "blue_basket": {"visible": False}}
    )

    recepts = {"left_drawer_cabinet": dict(rec_h["left_drawer_cabinet"])}
    for r_key in ("black_trash_bin", "blue_basket"):
        rh, rw = rec_h[r_key], rec_w.get(r_key, {"visible": False})
        if rw.get("visible") and rh.get("visible"):
            d = dict(rw)
            d["xyz_chassis_m"] = [
                round(0.55 * rw["xyz_chassis_m"][0] + 0.45 * rh["xyz_chassis_m"][0], 4),
                round(0.55 * rw["xyz_chassis_m"][1] + 0.45 * rh["xyz_chassis_m"][1], 4),
                rw["xyz_chassis_m"][2],
            ]
            d["distance_m"] = round(math.hypot(d["xyz_chassis_m"][0], d["xyz_chassis_m"][1]), 4)
            d["head_uv"] = rh["uv"]
            d["label_cn"] = ITEM_LABEL_CN[r_key]
            recepts[r_key] = d
        elif rw.get("visible"):
            d = dict(rw)
            d["label_cn"] = ITEM_LABEL_CN[r_key]
            recepts[r_key] = d
        else:
            recepts[r_key] = dict(rh)

    yolo_h = _base_tp._YOLO.detect(head_rgb) if (use_yolo and head_rgb is not None) else None
    # Skip CPU-heavy YOLO on `rwrist` when Right Arm A is folded high (`J2 < 1200`), cutting scan & approach latency in half!
    yolo_w = (
        _base_tp._YOLO.detect(rwrist_rgb)
        if (use_yolo and rwrist_rgb is not None and arm_a_pos5 is not None and int(arm_a_pos5[1]) >= 1200)
        else None
    )

    h_items = detect_items_in_frame(
        head_rgb,
        mode="head",
        gimbal_pan=gimbal_pan,
        gimbal_tilt=gimbal_tilt,
        arm_pos5=arm_a_pos5,
        arm_b_pos5=arm_b_pos5,
        recepts=rec_h,
        yolo_dets=yolo_h,
        holding_a=holding_a,
    )
    w_items = (
        detect_items_in_frame(rwrist_rgb, mode="rwrist", arm_pos5=arm_a_pos5, recepts=rec_w, yolo_dets=yolo_w)
        if (rwrist_rgb is not None and arm_a_pos5 is not None)
        else []
    )

    fused = []
    used_w = set()
    for hi in h_items:
        best_wi = None
        best_d = 0.16
        for w_idx, wi in enumerate(w_items):
            if w_idx in used_w or wi["kind"] != hi["kind"]:
                continue
            d_xy = math.hypot(hi["xyz_chassis_m"][0] - wi["xyz_chassis_m"][0], hi["xyz_chassis_m"][1] - wi["xyz_chassis_m"][1])
            if d_xy <= best_d:
                best_d = d_xy
                best_wi = (w_idx, wi)
        if best_wi is not None:
            w_idx, wi = best_wi
            used_w.add(w_idx)
            # Keep `xyz_chassis_m` strictly in calibrated Head ray frame so taught Head-to-rkin offsets
            # (`dx_cal_m`, `dy_cal_m`) and post-lift `still_on_floor` checks never suffer frame-blend shifts!
            merged = dict(hi)
            merged["head_uv"] = hi["uv"]
            merged["rwrist_uv"] = wi["uv"]
            merged["rwrist_xyz_chassis_m"] = wi["xyz_chassis_m"]
            merged["confirmations"] = 2
            merged["source"] = "head_rwrist_confirmed"
            if wi.get("axis_yaw_rad") is not None and merged.get("axis_yaw_rad") is None:
                merged["axis_yaw_rad"] = wi["axis_yaw_rad"]
            fused.append(merged)
        else:
            d_hi = dict(hi)
            d_hi["confirmations"] = 1
            fused.append(d_hi)

    # Do NOT append unconfirmed `rwrist`-only (`w_items` without a matching Head detection) into global `scene["items"]`!
    # Head RGB is calibrated across the full workspace; RightWrist confirms Head items (`confirmations=2`) and runs
    # close-range Eye-in-Hand centering (`detect_close_wrist_blob`) at hover, preventing wrist edge glare from inventing phantom items!
    fused.sort(key=lambda d: d["distance_m"])
    return {
        "items": fused,
        "receptacles": recepts,
        "black_trash_bin": recepts["black_trash_bin"],
        "blue_basket": recepts["blue_basket"],
        "left_drawer_cabinet": recepts["left_drawer_cabinet"],
        "head_items": h_items,
        "rwrist_items": w_items,
    }


def detect_close_wrist_blob(rgb640, kind, prefer_uv=(360.0, 230.0), gate_px=360.0):
    """Close-range RightWrist 2D blob tracker during hover & slow mid-descent micro-servoing
    (supports bare-floor `blue_cloth`, `paper_cup`, `white_paper`, and `black_block` across full 640x480 view!).
    """
    if rgb640 is None:
        return None
    H, W = rgb640.shape[:2]
    hsv = cv2.cvtColor(rgb640, cv2.COLOR_RGB2HSV)
    gray = cv2.cvtColor(rgb640, cv2.COLOR_RGB2GRAY)
    r_f = rgb640[:, :, 0].astype(np.float32)
    b_f = rgb640[:, :, 2].astype(np.float32)
    roi = np.ones((H, W), dtype=bool)
    roi[:8, :] = False
    roi[int(H * 0.58) :, : int(W * 0.45)] = False
    roi[int(H * 0.70) :, :] = False
    if kind == "paper_cup":
        # Mask robot's white left chassis corner (`v >= 0.50*H, u < 0.42*W`) and bottom-right rack/border corners
        roi[int(H * 0.50) :, : int(W * 0.42)] = False
        roi[int(H * 0.62) :, int(W * 0.74) :] = False

    if kind == "paper_cup":
        # Bare-floor warm cream paper cup rim / bowl in close RightWrist view (e.g. `161720/pick-paper_cup-a1-at-floor-rwrist.jpg`)
        fl_med = float(np.median(gray[roi])) if int(roi.sum()) > 100 else 138.0
        mask = (
            roi
            & (gray.astype(np.float32) >= fl_med + 22.0)
            & ((r_f - b_f) >= 4.0)
            & (hsv[:, :, 1] <= 90)
        )
        mask = cv2.morphologyEx(mask.astype(np.uint8), cv2.MORPH_CLOSE, np.ones((9, 9), np.uint8)) > 0
    elif kind == "white_paper":
        fl_med = float(np.median(gray[roi])) if int(roi.sum()) > 100 else 138.0
        mask = (
            roi
            & (gray.astype(np.float32) >= fl_med + 18.0)
            & (np.abs(r_f - b_f) <= 10.0)
            & (hsv[:, :, 1] <= 55)
        )
        mask = cv2.morphologyEx(mask.astype(np.uint8), cv2.MORPH_CLOSE, np.ones((7, 7), np.uint8)) > 0
    elif kind == "blue_cloth":
        mask = (
            roi
            & (hsv[:, :, 0] >= 90) & (hsv[:, :, 0] <= 116)
            & (hsv[:, :, 1] >= 68)
            & (hsv[:, :, 2] >= 65)
            & ((b_f - r_f) >= 32.0)
        )
        mask = cv2.morphologyEx(mask.astype(np.uint8), cv2.MORPH_CLOSE, np.ones((7, 7), np.uint8)) > 0
    else:
        return _base_tp.detect_close_wrist_blob(rgb640, kind, prefer_uv=prefer_uv, gate_px=gate_px)
    num, lbl_w, stats, cents = cv2.connectedComponentsWithStats(mask.astype(np.uint8), connectivity=8)
    best = None
    best_s = -1e9
    pu, pv = float(prefer_uv[0]), float(prefer_uv[1])
    for i in range(1, num):
        bx, by, bw, bh, area = stats[i]
        if area < 130:
            continue
        if kind == "white_paper":
            # Reject robot's own white chassis corner entering the left/bottom border of RightWrist (`175523 #186->#187`)!
            if area > 9200 or bx < 16 or (by + bh) > int(H * 0.66) or max(bw, bh) > 2.2 * max(1, min(bw, bh)):
                continue
        uc, vc = float(cents[i][0]), float(cents[i][1])
        eig_ratio = 1.0
        major_uv = None
        if kind == "blue_cloth" and area >= 400:
            sub_bool = (lbl_w[by : by + bh, bx : bx + bw] == i)
            sub_m = sub_bool.astype(np.uint8)
            ys_c, xs_c = np.nonzero(sub_bool)
            if len(xs_c) >= 25:
                pts_c = np.column_stack([xs_c.astype(float), ys_c.astype(float)])
                e_vals, e_vecs = np.linalg.eigh(np.cov(pts_c.T))
                eig_ratio = float(e_vals[1] / max(float(e_vals[0]), 1.0))
                vm = e_vecs[:, 1]
                major_uv = [round(float(vm[0]), 4), round(float(vm[1]), 4)]
            dt = cv2.distanceTransform(sub_m, cv2.DIST_L2, 3)
            dt_max = float(dt.max()) if dt.size > 0 else 0.0
            if dt_max >= 4.0:
                cy_l, cx_l = np.nonzero(dt >= 0.72 * dt_max)
                if len(cx_l) >= 6:
                    uc = 0.55 * (float(bx) + float(cx_l.mean())) + 0.45 * uc
                    vc = 0.55 * (float(by) + float(cy_l.mean())) + 0.45 * vc
        d_px = math.hypot(uc - pu, vc - pv)
        if d_px > float(gate_px):
            continue
        sc = float(area) - 2.5 * d_px
        if sc > best_s:
            best_s = sc
            best = {"uv": [round(uc, 1), round(vc, 1)], "area": int(area), "bbox": [int(bx), int(by), int(bx + bw), int(by + bh)]}
            if major_uv is not None:
                best["eig_ratio"] = round(eig_ratio, 2)
                best["major_uv"] = major_uv
    return best
