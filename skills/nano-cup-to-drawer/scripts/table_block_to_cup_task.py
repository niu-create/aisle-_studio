#!/usr/bin/env python3
"""table_block_to_cup_task.py: TidyBot-Inspired Mobile Manipulation Controller for Adora Nano.

Scenario:
  1. Stage 1 (`stage_pick_table_block`):
     - Detects the variable-position black block (`黑色方块`) anywhere on the front wooden low table
       using calibrated Head RGB 3D ray-plane geometry + wooden-table convex-hull segmentation.
     - Decoupled Omni-Base Pre-Alignment (TidyBot paradigm): if the block is placed outside Right Arm A's
       comfortable tabletop grasp sweet spot, the Kiwi holonomic base shifts laterally/longitudinally
       (respecting front table bumper clearance) to bring the block into Arm A's optimal workspace.
     - Unfolds Right Arm A along the collision-free high-clearance bridge (`Z_ch >= +0.31 m`) extracted
       from human demonstration `table-block-20261218-180515`, runs unoccluded Eye-in-Hand RightWrist
       3D ray-plane visual servoing + PCA wrist-roll `J5` alignment, descends vertically to calibrated
       tabletop elevation `TABLE_GRASP_Z_RK = -0.1425 m`, clamps with load verification, lifts vertically,
       and tucks into low-CG `BLOCK_CARRY_A`.
  2. Stage 2 (`stage_plan_and_navigate_to_cup`):
     - Builds a multi-sensor 2D Occupancy Grid (`5 cm` resolution) fusing live YDLIDAR Tmini 2D scans,
       the visually segmented 3D wooden-table obstacle polygon, and the front glass-window baseboard line.
     - Inflates obstacles by robot C-space radius (`0.27 m` hard + `0.40 m` soft proximity gradient) and runs
       8-connected A* path planning + line-of-sight shortcut smoothing (`plan_astar_path`) to back clear of
       the front wooden table and rotate `+90 deg` CCW toward the left-wall receptacle zone (`+Y_world`),
       tracking pose via wheel odometry fused with 2D LiDAR ICP (`ln.icp_2d_match`).
     - Sweeps the 2-axis Head gimbal using **YOLOv8n ONNX (`cls=41 cup`)** + cream 2-drawer box / top-cup
       visual fusion + 2D LiDAR wall cross-checking to localize the distant paper cup in 3D, updates the
       2D Occupancy Grid with the cream-box obstacle footprint, re-plans an A* obstacle-avoidance trajectory
       (saving `astar_path_map.png`), and navigates to the pre-docking standoff pose.
  3. Stage 3 & 4 (`stage_dock_and_drop_into_cup`):
     - Fine closed-loop holonomic visual docking aligns the paper cup into Right Arm A's drop sweet spot
       (`X_ch = 0.355 m, Y_ch = -0.185 m`).
     - Extends Right Arm A (with continuous anti-foldback `grip_hold`) to an unoccluded high wrist-observation
       pose (`dr = -0.050 m, z_rk = +0.105 m`), refines the cup-mouth 3D center `(x_arm, y_arm)` via
       RightWrist + Head visual localization, centers directly above the paper cup rim (`+6.2 cm` safe clearance),
       opens jaws to drop the black block cleanly inside the cup, retracts vertically, folds home, and releases.
"""
import argparse
import heapq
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

import drawer_cup_task as dct  # noqa: E402
import cv2  # noqa: E402


# ---------------------------------------------------------------------------
# 1. Physical Constants & Calibrated Anchors (`table-block-20261218-180515`)
# ---------------------------------------------------------------------------
PARK_HOME_A = [2020, 939, 3124, 2572, 2092]
BLOCK_CARRY_A = [2020, 960, 3085, 2535, 2093]

# High-clearance unfold/fold bridge extracted from demonstration `table-block-20261218-180515`
# (`Z_ch_rkin = +0.335..0.341 m`, keeping forearm & jaws >18 cm clear above the 10 cm wooden low table)
TABLE_HIGH_BRIDGE_A = [
    [2016, 1193, 2727, 2564, 2093],
    [2014, 1477, 2401, 2563, 2093],
    [2014, 1645, 2157, 2563, 2093],
]

GRIP_OPEN_BLOCK_A = 1915          # ~6.3 cm jaw opening straddling ~3.6 cm black block cleanly
GRIP_CLOSE_GOAL_BLOCK_A = 968     # Taught clamped encoder on black block was 1089 (empty closed ~968..982)
GRIP_RELEASE_CUP_A = 1865
GRIP_EMPTY_PARK_A = 975

BLOCK_GRIP_TORQUE_CAP = 460
BLOCK_GRIP_LOAD_THRESH = 78
BLOCK_GRIP_SQUEEZE = 36
BLOCK_GRIP_MIN_VALID_TICKS = 1000  # J6 >= 1000 confirms physical block held between jaws (taught = 1089)
BLOCK_GRIP_HOLD_CFG = {
    "min_goal": GRIP_CLOSE_GOAL_BLOCK_A,
    "squeeze": BLOCK_GRIP_SQUEEZE,
    "relief": 10,
    "torque_cap": BLOCK_GRIP_TORQUE_CAP,
}

# Kinematic elevations (verified across live multi-angle frames `183428` & taught demo `180515`):
#   1) Head camera 3D ray frame (`Z = 0` floor, `HEAD_CAM_POS_CHASSIS[2] = 0.401 m`):
#      - Wooden low table surface:          Z_head = 0.210 m
#      - Black block mid-height on table:   Z_head = 0.228 m (<3.5 mm repeatability across 3 gimbal poses!)
#      - Cream 2-drawer box top on floor:   Z_head = 0.155 m
#      - Paper cup rim on cream box:        Z_head = 0.240 m (+3.0 cm above wooden table surface)
#   2) Arm A `rkin` frame (`ra.jaw` / `aik.solve_pose_ik`):
#      - Wooden low table grasp elevation:  z_rk = -0.1425 m (+1.4 mm above taught -0.1439 m wood contact)
#      - Block mid/top plane in `rkin`:     z_rk = -0.1245 m (~1.8 cm above tabletop)
#      - Paper cup rim on cream box:        z_rk = -0.1125 m (+3.0 cm above wooden table `z_rk = -0.1425 m`)
TABLE_SURFACE_Z_ABOVE_FLOOR_M = 0.210
TABLE_BLOCK_MID_Z_ABOVE_FLOOR_M = 0.228
TABLE_GRASP_Z_RK = -0.1425
TABLE_BLOCK_RAY_Z_RK = -0.1245
TABLE_HOVER_OBS_Z_RK = -0.0450    # +9.8 cm above tabletop for unoccluded RightWrist look-ahead
TABLE_HOVER_PRE_Z_RK = -0.0820    # +6.1 cm directly above block before straight vertical descent
TABLE_GRASP_PITCH_DEG = -60.0

CREAM_BOX_TOP_Z_M = 0.155
PAPER_CUP_HEIGHT_M = 0.085
PAPER_CUP_DIAM_M = 0.073
CUP_RIM_Z_ABOVE_FLOOR_M = CREAM_BOX_TOP_Z_M + PAPER_CUP_HEIGHT_M  # 0.240 m in Head Z=0 floor frame
CUP_RIM_Z_RK_A = TABLE_GRASP_Z_RK + (CUP_RIM_Z_ABOVE_FLOOR_M - TABLE_SURFACE_Z_ABOVE_FLOOR_M)  # -0.1125 m in `rkin`
CUP_OBS_Z_RK_A = -0.0050                                          # +10.8 cm above cup rim (unoccluded wrist view)
CUP_HOVER_Z_RK_A = -0.0320                                        # +8.1 cm above cup rim
CUP_DROP_Z_RK_A = -0.0480                                         # +6.5 cm above cup rim

# Sweet-spot docking coordinates in chassis `base_link` (+X forward, +Y left)
TABLE_SWEET_X_RANGE = (0.275, 0.378)
TABLE_SWEET_Y_RANGE = (-0.285, -0.045)
TABLE_DOCK_TARGET_XY = (0.330, -0.195)

CUP_DOCK_TARGET_XY = (0.355, -0.185)
CUP_DOCK_TOL_X = 0.026
CUP_DOCK_TOL_Y = 0.026

# 2D Occupancy Grid & A* Path Planner parameters
GRID_RES_M = 0.05
GRID_X_BOUNDS = (-1.40, 1.80)
GRID_Y_BOUNDS = (-1.20, 2.50)
ROBOT_HARD_RADIUS_M = 0.265
ROBOT_SOFT_RADIUS_M = 0.420


def wrap_angle(rad):
    return math.atan2(math.sin(float(rad)), math.cos(float(rad)))


# ---------------------------------------------------------------------------
# 2. Hardware-Verified Head Camera 3D Ray Geometry (`dct.aik.head_uv_to_chassis_ray`) & Gaze Helper
# ---------------------------------------------------------------------------
def head_uv_to_chassis_ray_cal(u640, v640, gimbal_pan, gimbal_tilt):
    """Directly reuse hardware-verified `dct.aik.head_uv_to_chassis_ray` (`mcl._head_rot_matrix`).
    Verified <3.5 mm 3D consistency across pan=[2022..2385] and tilt=[2334..2441] in live session `183428`.
    """
    return dct.aik.head_uv_to_chassis_ray(u640, v640, gimbal_pan, gimbal_tilt)


def intersect_z_plane(origin, unit_dir, target_z_m, max_dist_m=3.6):
    dz = float(unit_dir[2])
    if abs(dz) < 1e-5:
        return None
    t = (float(target_z_m) - float(origin[2])) / dz
    if not (0.12 <= t <= float(max_dist_m)):
        return None
    return np.asarray(origin, dtype=float) + t * np.asarray(unit_dir, dtype=float)


def aim_gimbal_at_chassis_xyz(xyz_chassis):
    """Compute `(pan_ticks, tilt_ticks)` matching `mcl._head_rot_matrix` (`tilt < 2266` pitches further DOWN)."""
    d = np.asarray(xyz_chassis, dtype=float) - dct.mcl.HEAD_CAM_POS_CHASSIS
    horiz = max(0.10, float(math.hypot(d[0], d[1])))
    yaw_deg = math.degrees(math.atan2(float(d[1]), float(d[0])))
    pitch_down_deg = math.degrees(math.atan2(-float(d[2]), horiz))
    pan = int(round(dct.mcl.GIMBAL_REF_PAN - (yaw_deg - dct.mcl.HEAD_REF_YAW_DEG) / dct.mcl.STS_DEG_PER_TICK))
    tilt = int(round(dct.mcl.GIMBAL_REF_TILT - (pitch_down_deg - dct.mcl.HEAD_REF_PITCH_DEG) / dct.mcl.STS_DEG_PER_TICK))
    return max(1685, min(2410, pan)), max(2165, min(2385, tilt))


# ---------------------------------------------------------------------------
# 3. Visual Perception: Tabletop Black Block & Distant Paper Cup (YOLOv8 + Multi-Cue)
# ---------------------------------------------------------------------------
def detect_table_and_black_block_head(rgb640, gimbal_pan, gimbal_tilt):
    """Segment the warm light-wood tabletop convex hull + black block (`黑色方块`, including any white top sticker)
    in 640x480 Head RGB and return calibrated 3D block coordinates, principal axis yaw, and 3D table polygon.
    """
    if rgb640 is None:
        return {"table_found": False, "block_found": False}
    H, W = rgb640.shape[:2]
    hsv = cv2.cvtColor(rgb640, cv2.COLOR_RGB2HSV)
    gray = cv2.cvtColor(rgb640, cv2.COLOR_RGB2GRAY)
    r_i = rgb640[:, :, 0].astype(np.int16)
    g_i = rgb640[:, :, 1].astype(np.int16)
    b_i = rgb640[:, :, 2].astype(np.int16)

    # 1) Detect horizontal dark glass-partition baseboard line to bound background
    wall_v = int(H * 0.34)
    dark_band = (gray[int(H * 0.14) : int(H * 0.56), int(W * 0.20) : int(W * 0.80)] < 58).mean(axis=1)
    for idx in range(len(dark_band) - 4, 4, -1):
        if float(dark_band[idx - 3 : idx + 3].mean()) >= 0.55:
            wall_v = int(H * 0.14) + idx + 3
            break

    # 2) Segment warm wooden tabletop (`R > G > B`, `R - B >= 12`, `G - B >= 5`, `R >= 112`)
    wood = ((r_i - b_i) >= 12) & ((g_i - b_i) >= 5) & (r_i >= 112) & (hsv[:, :, 1] <= 155)
    wood[: max(wall_v, 185), :] = False
    wood_u8 = cv2.morphologyEx(wood.astype(np.uint8), cv2.MORPH_CLOSE, np.ones((19, 19), np.uint8))
    wood_u8 = cv2.morphologyEx(wood_u8, cv2.MORPH_OPEN, np.ones((7, 7), np.uint8))
    nl, lbl, st, _ = cv2.connectedComponentsWithStats(wood_u8, connectivity=8)
    best_i = 0
    best_area = 0
    for i in range(1, nl):
        area = int(st[i, 4])
        if area >= 2200 and area > best_area:
            best_area = area
            best_i = i

    if best_i == 0:
        return {"table_found": False, "block_found": False, "wall_v": wall_v}

    pts_yx = np.column_stack(np.nonzero(lbl == best_i))
    pts_xy = pts_yx[:, ::-1].astype(np.int32)
    hull = cv2.convexHull(pts_xy)
    wood_hull_mask = np.zeros((H, W), dtype=np.uint8)
    cv2.fillConvexPoly(wood_hull_mask, hull, 1)

    # Project wooden table hull vertices onto Z = TABLE_SURFACE_Z_ABOVE_FLOOR_M (0.100 m) for A* obstacle map!
    table_poly_ch = []
    for pt in hull.reshape(-1, 2):
        o_t, d_t = head_uv_to_chassis_ray_cal(float(pt[0]), float(pt[1]), gimbal_pan, gimbal_tilt)
        p_t = intersect_z_plane(o_t, d_t, TABLE_SURFACE_Z_ABOVE_FLOOR_M, max_dist_m=1.6)
        if p_t is not None:
            table_poly_ch.append([round(float(p_t[0]), 3), round(float(p_t[1]), 3)])

    #Also project glass baseboard line at Z = 0.02 m
    baseboard_pts_ch = []
    for u_s in (120.0, 240.0, 320.0, 400.0, 520.0):
        o_w, d_w = head_uv_to_chassis_ray_cal(u_s, float(wall_v), gimbal_pan, gimbal_tilt)
        p_w = intersect_z_plane(o_w, d_w, 0.02, max_dist_m=2.2)
        if p_w is not None:
            baseboard_pts_ch.append([round(float(p_w[0]), 3), round(float(p_w[1]), 3)])

    # 3) Detect black block strictly inside eroded wooden tabletop hull (fills any white center sticker via contour fill!)
    inside = cv2.erode(wood_hull_mask, np.ones((11, 11), np.uint8)) > 0
    wood_med_gray = float(np.median(gray[wood > 0])) if int(wood.sum()) > 100 else 168.0
    dark_thr = min(92.0, max(68.0, wood_med_gray - 62.0))
    dark_raw = (inside & (gray < dark_thr)).astype(np.uint8)
    dark_closed = cv2.morphologyEx(dark_raw, cv2.MORPH_CLOSE, np.ones((9, 9), np.uint8))
    contours, _ = cv2.findContours(dark_closed, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

    best_blk = None
    best_score = -1.0
    for cnt in contours:
        area = float(cv2.contourArea(cnt))
        if not (35.0 <= area <= 4500.0):
            continue
        bx, by, bw, bh = cv2.boundingRect(cnt)
        if bw < 6 or bh < 6:
            continue
        aspect = max(bw, bh) / float(max(1, min(bw, bh)))
        if aspect > 4.2:
            continue
        filled = np.zeros((H, W), dtype=np.uint8)
        cv2.drawContours(filled, [cnt], -1, 1, thickness=-1)
        # Verify surrounding ring on wood is bright wood (rejects arm shadow connected to border)
        dil = cv2.dilate(filled, np.ones((13, 13), np.uint8))
        ring = (dil > 0) & (filled == 0) & (wood_hull_mask > 0)
        if int(ring.sum()) < 20:
            continue
        ring_med = float(np.median(gray[ring]))
        blk_dark_q25 = float(np.percentile(gray[filled > 0], 25))
        contrast = ring_med - blk_dark_q25
        if contrast < 42.0:
            continue

        M = cv2.moments(cnt)
        if M["m00"] <= 1e-3:
            continue
        uc = float(M["m10"] / M["m00"])
        vc = float(M["m01"] / M["m00"])
        vb = float(by + bh)
        if dct.mcl._ray_hits_robot_self(uc, vc, gimbal_pan, gimbal_tilt):
            continue

        o_c, d_c = head_uv_to_chassis_ray_cal(uc, vc, gimbal_pan, gimbal_tilt)
        p_mid = intersect_z_plane(o_c, d_c, TABLE_BLOCK_MID_Z_ABOVE_FLOOR_M, max_dist_m=1.2)
        if p_mid is None:
            continue

        # 2D minAreaRect / PCA orientation projected to tabletop plane
        rect = cv2.minAreaRect(cnt)
        box_pts = cv2.boxPoints(rect)
        d01 = np.linalg.norm(box_pts[1] - box_pts[0])
        d12 = np.linalg.norm(box_pts[2] - box_pts[1])
        v_long = (box_pts[1] - box_pts[0]) if d01 >= d12 else (box_pts[2] - box_pts[1])
        v_long = v_long / max(float(np.linalg.norm(v_long)), 1e-6)
        o_t2, d_t2 = head_uv_to_chassis_ray_cal(uc + v_long[0] * 16.0, vc + v_long[1] * 16.0, gimbal_pan, gimbal_tilt)
        p_tip = intersect_z_plane(o_t2, d_t2, TABLE_BLOCK_MID_Z_ABOVE_FLOOR_M, max_dist_m=1.2)
        axis_yaw = (
            round(math.atan2(float(p_tip[1] - p_mid[1]), float(p_tip[0] - p_mid[0])), 4)
            if p_tip is not None
            else 0.0
        )

        sc = contrast * (area ** 0.55)
        if sc > best_score:
            best_score = sc
            best_blk = {
                "uv": [round(uc, 1), round(vc, 1)],
                "bottom_uv": [round(uc, 1), round(vb, 1)],
                "bbox": [int(bx), int(by), int(bx + bw), int(by + bh)],
                "area": int(round(area)),
                "contrast": round(contrast, 1),
                "xyz_chassis_m": [round(float(p_mid[0]), 4), round(float(p_mid[1]), 4), TABLE_BLOCK_MID_Z_ABOVE_FLOOR_M],
                "axis_yaw_rad": axis_yaw,
            }

    return {
        "table_found": True,
        "table_area_px": best_area,
        "table_bbox": [int(v) for v in st[best_i, :4]],
        "table_poly_chassis_m": table_poly_ch,
        "glass_baseboard_chassis_m": baseboard_pts_ch,
        "block_found": best_blk is not None,
        "block": best_blk,
    }


def detect_black_block_rwrist(rwrist_rgb):
    """Detect the black block (filling any white center sticker!) in 640x480 Eye-in-Hand RightWrist RGB
    while hovering over the warm light-wood tabletop. Excludes own white gripper jaws at bottom (`v > 372`).
    """
    if rwrist_rgb is None:
        return None
    H, W = rwrist_rgb.shape[:2]
    gray = cv2.cvtColor(rwrist_rgb, cv2.COLOR_RGB2GRAY)
    r_i = rwrist_rgb[:, :, 0].astype(np.int16)
    g_i = rwrist_rgb[:, :, 1].astype(np.int16)
    b_i = rwrist_rgb[:, :, 2].astype(np.int16)

    # Warm wood mask (`R - B >= 10, R >= 105`) + dark block pixels (`gray < 86`)
    wood = ((r_i - b_i) >= 10) & ((g_i - b_i) >= 4) & (r_i >= 105)
    valid = np.ones((H, W), dtype=bool)
    valid[:24, :] = False
    valid[405:, :] = False  # exclude close-in jaw tips at bottom edge
    # Also exclude bright white plastic gripper fingers (`R>175, G>175, B>175, |R-B|<14`) in lower half
    jaw_white = (gray >= 172) & (np.abs(r_i - b_i) <= 13)
    jaw_white[:285, :] = False
    valid &= ~cv2.dilate(jaw_white.astype(np.uint8), np.ones((11, 11), np.uint8)).astype(bool)

    wood_med = float(np.median(gray[wood & valid])) if int((wood & valid).sum()) >= 200 else 155.0
    thr = min(92.0, max(62.0, wood_med - 52.0))
    dark_u8 = (valid & (gray < thr)).astype(np.uint8)
    dark_closed = cv2.morphologyEx(dark_u8, cv2.MORPH_CLOSE, np.ones((15, 15), np.uint8))
    contours, _ = cv2.findContours(dark_closed, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

    best = None
    best_sc = -1.0
    for cnt in contours:
        area = float(cv2.contourArea(cnt))
        if not (180.0 <= area <= 42000.0):
            continue
        bx, by, bw, bh = cv2.boundingRect(cnt)
        if bx <= 3 or (bx + bw) >= W - 3 or by <= 3:
            continue
        aspect = max(bw, bh) / float(max(1, min(bw, bh)))
        if aspect > 3.6:
            continue
        filled = np.zeros((H, W), dtype=np.uint8)
        cv2.drawContours(filled, [cnt], -1, 1, thickness=-1)
        dil = cv2.dilate(filled, np.ones((17, 17), np.uint8))
        ring = (dil > 0) & (filled == 0) & valid
        if int(ring.sum()) < 40:
            continue
        # Surrounding tabletop should contain warm wood pixels (rejects dark floor gap beyond table edge!)
        wood_ratio = float(wood[ring].mean())
        ring_med = float(np.median(gray[ring]))
        dark_q25 = float(np.percentile(gray[filled > 0], 25))
        contrast = ring_med - dark_q25
        if contrast < 36.0 or wood_ratio < 0.25:
            continue

        M = cv2.moments(cnt)
        if M["m00"] <= 1e-3:
            continue
        uc = float(M["m10"] / M["m00"])
        vc = float(M["m01"] / M["m00"])
        rect = cv2.minAreaRect(cnt)
        box_pts = cv2.boxPoints(rect)
        d01 = np.linalg.norm(box_pts[1] - box_pts[0])
        d12 = np.linalg.norm(box_pts[2] - box_pts[1])
        v_long = (box_pts[1] - box_pts[0]) if d01 >= d12 else (box_pts[2] - box_pts[1])
        v_long = v_long / max(float(np.linalg.norm(v_long)), 1e-6)

        dist_center = math.hypot(uc - 300.0, vc - 250.0)
        sc = contrast * (area ** 0.5) * (0.5 + wood_ratio) - 0.8 * dist_center
        if sc > best_sc:
            best_sc = sc
            best = {
                "uv": [round(uc, 1), round(vc, 1)],
                "bbox": [int(bx), int(by), int(bx + bw), int(by + bh)],
                "area": int(round(area)),
                "wood_ratio": round(wood_ratio, 3),
                "contrast": round(contrast, 1),
                "v_long": [round(float(v_long[0]), 4), round(float(v_long[1]), 4)],
                "aspect": round(aspect, 2),
            }
    return best


def detect_distant_cup_and_cabinet_head(rgb640, gimbal_pan, gimbal_tilt, lidar_pts_chassis=None):
    """Detect the paper cup sitting on the cream 2-drawer box in 640x480 Head RGB by fusing:
      1) YOLOv8n ONNX (`cls == 41 'cup'`, plus `45/75` if upright white cup on cream box),
      2) Cream 2-drawer box (`detect_brown_handle_2d` dark brown horizontal U-handles + warm cream box body)
         with upright white/printed paper cup rising above its top edge against the dark baseboard / wall.
    Returns calibrated 3D `(X_ch, Y_ch, Z_rim)` of the paper cup opening.
    """
    if rgb640 is None:
        return {"found": False}
    H, W = rgb640.shape[:2]
    hsv = cv2.cvtColor(rgb640, cv2.COLOR_RGB2HSV)
    gray = cv2.cvtColor(rgb640, cv2.COLOR_RGB2GRAY)

    # 1) YOLOv8n ONNX semantic cup detection (`cls=41` primary!)
    yolo_dets = dct.tp._YOLO.detect(rgb640, conf_th=0.13)
    yolo_cups = []
    for d in yolo_dets:
        cls_id = int(d["cls"])
        conf = float(d["conf"])
        x1, y1, x2, y2 = [float(v) for v in d["bbox"]]
        bw, bh = max(1.0, x2 - x1), max(1.0, y2 - y1)
        uc, vc = 0.5 * (x1 + x2), 0.5 * (y1 + y2)
        if dct.mcl._ray_hits_robot_self(uc, y2, gimbal_pan, gimbal_tilt):
            continue
        if cls_id == 41 and conf >= 0.14 and 0.45 <= (bh / bw) <= 2.4:
            yolo_cups.append(d)
        elif cls_id in (45, 75) and conf >= 0.22 and 0.65 <= (bh / bw) <= 1.9:
            yolo_cups.append(d)

    # 2) Cream 2-drawer box brown-handle detector (`drawer_cup_task.detect_brown_handle_2d`)
    handles = dct.detect_brown_handle_2d(rgb640, search_ymin=80, search_ymax=468)

    best_cand = None
    best_score = -1.0

    for d in yolo_cups:
        x1, y1, x2, y2 = [float(v) for v in d["bbox"]]
        bw, bh = max(1.0, x2 - x1), max(1.0, y2 - y1)
        u_rim = 0.5 * (x1 + x2)
        v_rim = y1 + 0.14 * bh
        v_bot = y2

        # Check cream box below `y2` (`[y2 .. y2 + 2.4*bh]`) for extra confidence boost!
        by0, by1 = int(max(0, y2 - 4)), int(min(H, y2 + 2.5 * bh))
        bx0, bx1 = int(max(0, u_rim - 1.8 * bw)), int(min(W, u_rim + 1.8 * bw))
        cream_below = 0.0
        if by1 > by0 + 6 and bx1 > bx0 + 6:
            sub_s = hsv[by0:by1, bx0:bx1, 1]
            sub_v = hsv[by0:by1, bx0:bx1, 2]
            cream_below = float(((sub_s <= 68) & (sub_v >= 132)).mean())

        # Localize 3D cup rim by intersecting `(u_rim, v_rim)` with `CUP_RIM_Z_ABOVE_FLOOR_M` (`0.240 m`)
        # AND cross-checking with `(u_rim, v_bot)` on `CREAM_BOX_TOP_Z_M` (`0.155 m`) + apparent cup size!
        o_r, d_r = head_uv_to_chassis_ray_cal(u_rim, v_rim, gimbal_pan, gimbal_tilt)
        p_rim = intersect_z_plane(o_r, d_r, CUP_RIM_Z_ABOVE_FLOOR_M, max_dist_m=2.8)
        o_b, d_b = head_uv_to_chassis_ray_cal(u_rim, v_bot, gimbal_pan, gimbal_tilt)
        p_bot = intersect_z_plane(o_b, d_b, CREAM_BOX_TOP_Z_M, max_dist_m=2.8)

        # Apparent-size distance estimate (`PAPER_CUP_HEIGHT_M = 0.085 m`, `PAPER_CUP_DIAM_M = 0.073 m`)
        dist_app = 0.5 * (dct.mcl.HEAD_FX * PAPER_CUP_HEIGHT_M / max(bh, 10.0) + dct.mcl.HEAD_FX * PAPER_CUP_DIAM_M / max(bw, 8.0))
        p_app = dct.mcl.HEAD_CAM_POS_CHASSIS + dist_app * d_r

        pts_est = [p[:2] for p in (p_rim, p_bot) if p is not None]
        if pts_est:
            xy_ray = np.mean(pts_est, axis=0)
            # Blend 75% calibrated plane ray + 25% apparent size (eliminates small box-height sensitivity at far range)
            xy_fused = 0.75 * xy_ray + 0.25 * p_app[:2]
        else:
            xy_fused = p_app[:2]

        dist_m = float(math.hypot(xy_fused[0], xy_fused[1]))
        if not (0.20 <= dist_m <= 2.45):
            continue

        sc = float(d["conf"]) * 100.0 * (1.35 if cream_below >= 0.32 else 1.0) * (1.25 if int(d["cls"]) == 41 else 0.85)
        if sc > best_score:
            best_score = sc
            best_cand = {
                "found": True,
                "source": "yolov8_cup",
                "conf": round(float(d["conf"]), 3),
                "cls": int(d["cls"]),
                "cream_below_ratio": round(cream_below, 3),
                "uv_rim": [round(u_rim, 1), round(v_rim, 1)],
                "uv_bottom": [round(u_rim, 1), round(v_bot, 1)],
                "bbox": [round(x1, 1), round(y1, 1), round(x2, 1), round(y2, 1)],
                "xyz_rim_chassis_m": [round(float(xy_fused[0]), 4), round(float(xy_fused[1]), 4), round(CUP_RIM_Z_ABOVE_FLOOR_M, 4)],
                "distance_m": round(dist_m, 4),
            }

    # 3) Fallback / reinforcement when brown drawer handles of the cream box are visible
    if best_cand is None and handles:
        top_h = sorted(handles, key=lambda c: float(c["uv"][1]))[0]
        hx1, hy1, hx2, hy2 = top_h["bbox"]
        hw = max(20, hx2 - hx1)
        # Search for bright white/cream standing cup above the upper brown handle (`[hy1 - 3.6*hw .. hy1 - 0.3*hw]`)
        sy0 = max(12, int(hy1 - 3.6 * hw))
        sy1 = max(sy0 + 12, int(hy1 - 0.35 * hw))
        sx0 = max(4, int(0.5 * (hx1 + hx2) - 1.6 * hw))
        sx1 = min(W - 4, int(0.5 * (hx1 + hx2) + 1.6 * hw))
        if sy1 > sy0 + 10 and sx1 > sx0 + 12:
            sub_s = hsv[sy0:sy1, sx0:sx1, 1]
            sub_v = hsv[sy0:sy1, sx0:sx1, 2]
            cup_m = ((sub_s <= 58) & (sub_v >= 152)).astype(np.uint8)
            cup_m = cv2.morphologyEx(cup_m, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
            nc, _, stc, cc = cv2.connectedComponentsWithStats(cup_m)
            for idx in range(1, nc):
                cx, cy, cw, ch_px, area = [int(v) for v in stc[idx]]
                if area < 45 or cw < 8 or ch_px < 8:
                    continue
                if not (0.45 <= (ch_px / float(cw)) <= 2.4):
                    continue
                u_rim = float(sx0 + cc[idx][0])
                v_rim = float(sy0 + cy + 0.15 * ch_px)
                o_r, d_r = head_uv_to_chassis_ray_cal(u_rim, v_rim, gimbal_pan, gimbal_tilt)
                p_rim = intersect_z_plane(o_r, d_r, CUP_RIM_Z_ABOVE_FLOOR_M, max_dist_m=2.6)
                if p_rim is not None:
                    best_cand = {
                        "found": True,
                        "source": "cream_cabinet_handle_plus_cup",
                        "conf": 0.48,
                        "uv_rim": [round(u_rim, 1), round(v_rim, 1)],
                        "bbox": [sx0 + cx, sy0 + cy, sx0 + cx + cw, sy0 + cy + ch_px],
                        "xyz_rim_chassis_m": [round(float(p_rim[0]), 4), round(float(p_rim[1]), 4), round(CUP_RIM_Z_ABOVE_FLOOR_M, 4)],
                        "distance_m": round(float(math.hypot(p_rim[0], p_rim[1])), 4),
                    }
                    break

    return best_cand if best_cand is not None else {"found": False, "n_handles": len(handles)}


def detect_cup_mouth_rwrist(rwrist_rgb):
    """Detect the paper cup top rim / mouth center in 640x480 RightWrist RGB from the unoccluded high observation pose.
    Combines YOLOv8n (`cls=41 cup`) with bright circular rim + inner cavity centroid extraction above the gripper jaws (`v < 345`).
    """
    if rwrist_rgb is None:
        return None
    H, W = rwrist_rgb.shape[:2]
    # Mask bottom self-jaws + held black block (`v >= 342`) so only the unoccluded cup ahead is analyzed!
    cropped = rwrist_rgb.copy()
    cropped[342:, :] = 114

    dets = dct.tp._YOLO.detect(cropped, conf_th=0.14)
    cups = [d for d in dets if int(d["cls"]) in (41, 45) and float(d["bbox"][3]) <= 345]
    if cups:
        cups.sort(key=lambda d: float(d["conf"]), reverse=True)
        b = cups[0]["bbox"]
        x1, y1, x2, y2 = [float(v) for v in b]
        # Refine inner mouth center inside top 55% of YOLO cup bbox
        rx0, ry0 = max(0, int(x1)), max(0, int(y1))
        rx1, ry1 = min(W, int(x2)), min(342, int(y1 + 0.65 * (y2 - y1)))
        u_m = 0.5 * (x1 + x2)
        v_m = y1 + 0.24 * (y2 - y1)
        if rx1 > rx0 + 12 and ry1 > ry0 + 10:
            sub_hsv = cv2.cvtColor(rwrist_rgb[ry0:ry1, rx0:rx1], cv2.COLOR_RGB2HSV)
            rim_white = (sub_hsv[:, :, 1] <= 55) & (sub_hsv[:, :, 2] >= 158)
            if int(rim_white.sum()) >= 60:
                ys, xs = np.nonzero(rim_white)
                u_m = float(rx0 + np.mean(xs))
                v_m = float(ry0 + np.mean(ys))
        return {
            "source": "rwrist_yolo_cup_mouth",
            "conf": round(float(cups[0]["conf"]), 3),
            "uv_mouth": [round(u_m, 1), round(v_m, 1)],
            "bbox": [round(x1, 1), round(y1, 1), round(x2, 1), round(y2, 1)],
        }

    # Geometric bright white cup rim / body contour fallback in unoccluded upper-middle field `[25..338, 60..580]`
    hsv = cv2.cvtColor(rwrist_rgb, cv2.COLOR_RGB2HSV)
    gray = cv2.cvtColor(rwrist_rgb, cv2.COLOR_RGB2GRAY)
    bg_med = float(np.median(gray[30:330, 60:580]))
    cup_mask = (
        (hsv[:, :, 1] <= 54)
        & (hsv[:, :, 2] >= max(158, int(bg_med + 18)))
    ).astype(np.uint8)
    cup_mask[:22, :] = 0
    cup_mask[338:, :] = 0
    cup_mask[:, :45] = 0
    cup_mask[:, 595:] = 0
    cup_mask = cv2.morphologyEx(cup_mask, cv2.MORPH_CLOSE, np.ones((9, 9), np.uint8))
    cup_mask = cv2.morphologyEx(cup_mask, cv2.MORPH_OPEN, np.ones((5, 5), np.uint8))
    num, _, stats, centroids = cv2.connectedComponentsWithStats(cup_mask)
    best = None
    best_sc = -1.0
    for i in range(1, num):
        x, y, w, h, area = [int(v) for v in stats[i]]
        if not (450 <= area <= 36000) or w < 26 or h < 22 or w > 280:
            continue
        aspect = max(w, h) / float(max(1, min(w, h)))
        if aspect > 2.2:
            continue
        uc, vc = float(centroids[i][0]), float(centroids[i][1])
        # Rim opening sits in upper-middle of cup contour when viewed at -52..-56 deg pitch
        v_mouth = y + 0.34 * h
        sc = float(area) - 5.0 * math.hypot(uc - 298.0, v_mouth - 235.0)
        if sc > best_sc:
            best_sc = sc
            best = {
                "source": "rwrist_cup_rim_contour",
                "conf": 0.52,
                "uv_mouth": [round(uc, 1), round(float(v_mouth), 1)],
                "bbox": [x, y, x + w, y + h],
                "area": area,
            }
    return best


# ---------------------------------------------------------------------------
# 4. Multi-Sensor 2D Occupancy Grid & 8-Connected A* Path Planner
# ---------------------------------------------------------------------------
class WorldNavState:
    """Tracks robot SE(2) pose `(x, y, yaw)` in Startup World Frame (+X initial front, +Y initial left)
    and accumulates multi-sensor 2D obstacle geometry (2D LiDAR scans + 3D visual low-table & cabinet polygons).
    """

    def __init__(self):
        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0
        self.ref_lidar_world = None
        self.lidar_world_pts = []
        self.table_poly_world = []
        self.glass_wall_world = []
        self.cup_box_world = None  # [cx, cy]

    def pose(self):
        return (self.x, self.y, self.yaw)

    def chassis_to_world_xy(self, pts_ch):
        pts = np.atleast_2d(np.asarray(pts_ch, dtype=float))
        if len(pts) == 0:
            return np.zeros((0, 2), dtype=float)
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        xw = self.x + c * pts[:, 0] - s * pts[:, 1]
        yw = self.y + s * pts[:, 0] + c * pts[:, 1]
        return np.column_stack([xw, yw])

    def world_to_chassis_xy(self, pt_w):
        dx = float(pt_w[0]) - self.x
        dy = float(pt_w[1]) - self.y
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        return np.array([c * dx + s * dy, -s * dx + c * dy], dtype=float)

    def integrate_odom(self, odom_dx, odom_dy, odom_dyaw_deg):
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        self.x += c * float(odom_dx) - s * float(odom_dy)
        self.y += s * float(odom_dx) + c * float(odom_dy)
        self.yaw = wrap_angle(self.yaw + math.radians(float(odom_dyaw_deg)))

    def fuse_lidar_scan(self, pts_chassis, refine_icp=True):
        if pts_chassis is None or len(pts_chassis) == 0:
            return None
        icp_info = None
        if self.ref_lidar_world is None and len(pts_chassis) >= 35:
            self.ref_lidar_world = self.chassis_to_world_xy(pts_chassis)
        elif refine_icp and self.ref_lidar_world is not None and len(pts_chassis) >= 35:
            xm, ym, yawm, rmse, inl = dct.ln.icp_2d_match(
                pts_chassis,
                self.ref_lidar_world,
                init_pose=(self.x, self.y, self.yaw),
                max_corr_dist=0.28,
            )
            pos_jump = math.hypot(xm - self.x, ym - self.y)
            yaw_jump = abs(wrap_angle(yawm - self.yaw))
            if rmse <= 0.075 and inl >= 0.42 and pos_jump <= 0.16 and yaw_jump <= math.radians(14.0):
                self.x, self.y, self.yaw = float(xm), float(ym), float(yawm)
                icp_info = {"accepted": True, "pose": [round(self.x, 4), round(self.y, 4), round(math.degrees(self.yaw), 2)], "rmse": rmse, "inliers": inl}
            else:
                icp_info = {"accepted": False, "rmse": rmse, "inliers": inl, "jump_m": round(pos_jump, 3)}

        pts_w = self.chassis_to_world_xy(pts_chassis)
        self.lidar_world_pts.append(pts_w)
        if len(self.lidar_world_pts) > 8:
            self.lidar_world_pts = self.lidar_world_pts[-8:]
        return icp_info


def build_occupancy_grid(nav_state, clear_start_radius_m=0.24, goal_xy_world=None, clear_goal_radius_m=0.14):
    """Build 2D obstacle grid (`occ_raw`, `hard_inflated`, `cost_map`) at `GRID_RES_M = 0.05 m`."""
    nx = int(round((GRID_X_BOUNDS[1] - GRID_X_BOUNDS[0]) / GRID_RES_M))
    ny = int(round((GRID_Y_BOUNDS[1] - GRID_Y_BOUNDS[0]) / GRID_RES_M))
    occ = np.zeros((ny, nx), dtype=np.uint8)

    def xy_to_rc(xw, yw):
        c = int(round((float(xw) - GRID_X_BOUNDS[0]) / GRID_RES_M))
        r = int(round((float(yw) - GRID_Y_BOUNDS[0]) / GRID_RES_M))
        return r, c

    # 1) Rasterize accumulated 2D LiDAR world points
    for scan_w in nav_state.lidar_world_pts:
        for px, py in scan_w:
            r, c = xy_to_rc(px, py)
            if 0 <= r < ny and 0 <= c < nx:
                occ[r, c] = 1

    # 2) Rasterize 3D visual wooden low-table polygon (vital because 22 cm LiDAR can skim over 10 cm low table!)
    if len(nav_state.table_poly_world) >= 3:
        poly_rc = []
        for px, py in nav_state.table_poly_world:
            r, c = xy_to_rc(px, py)
            poly_rc.append([c, r])
        cv2.fillConvexPoly(occ, np.asarray(poly_rc, dtype=np.int32), 1)

    # 3) Rasterize front glass-window baseboard barrier (22 cm LiDAR passes through clear glass above 8 cm frame!)
    if len(nav_state.glass_wall_world) >= 2:
        pts_gw = sorted(nav_state.glass_wall_world, key=lambda p: p[1])
        for k in range(len(pts_gw) - 1):
            r0, c0 = xy_to_rc(pts_gw[k][0], pts_gw[k][1])
            r1, c1 = xy_to_rc(pts_gw[k + 1][0], pts_gw[k + 1][1])
            cv2.line(occ, (c0, r0), (c1, r1), 1, thickness=2)

    # 4) Rasterize distant cream 2-drawer cabinet footprint `[cx +- 0.13, cy +- 0.13]`
    if nav_state.cup_box_world is not None:
        cx_b, cy_b = nav_state.cup_box_world
        r0, c0 = xy_to_rc(cx_b - 0.13, cy_b - 0.13)
        r1, c1 = xy_to_rc(cx_b + 0.13, cy_b + 0.13)
        cv2.rectangle(occ, (min(c0, c1), min(r0, r1)), (max(c0, c1), max(r0, r1)), 1, thickness=-1)

    # Ensure robot's immediate center is free of spurious self-returns before C-space inflation
    rs, cs = xy_to_rc(nav_state.x, nav_state.y)
    rad_self_px = max(1, int(round(0.18 / GRID_RES_M)))
    cv2.circle(occ, (cs, rs), rad_self_px, 0, thickness=-1)

    # Distance transform (in meters) from nearest raw obstacle cell
    free_u8 = (occ == 0).astype(np.uint8)
    dist_px = cv2.distanceTransform(free_u8, cv2.DIST_L2, 5)
    dist_m = dist_px * GRID_RES_M

    hard = dist_m < ROBOT_HARD_RADIUS_M
    # Guarantee start cell (and immediate escape bubble if starting tucked right next to low table) is traversable
    rad_start_px = max(1, int(round(clear_start_radius_m / GRID_RES_M)))
    Y_idx, X_idx = np.ogrid[:ny, :nx]
    start_bubble = ((X_idx - cs) ** 2 + (Y_idx - rs) ** 2) <= (rad_start_px ** 2)
    # Never clear raw obstacle cells themselves, only C-space inflation overlap at start pose
    hard[start_bubble & (occ == 0)] = False

    if goal_xy_world is not None:
        rg, cg = xy_to_rc(goal_xy_world[0], goal_xy_world[1])
        rad_goal_px = max(1, int(round(clear_goal_radius_m / GRID_RES_M)))
        goal_bubble = ((X_idx - cg) ** 2 + (Y_idx - rg) ** 2) <= (rad_goal_px ** 2)
        hard[goal_bubble & (occ == 0)] = False

    # Soft proximity traversal penalty (`0` beyond `ROBOT_SOFT_RADIUS_M`, up to `+3.5` near `ROBOT_HARD_RADIUS_M`)
    soft_band = np.clip((ROBOT_SOFT_RADIUS_M - dist_m) / max(1e-4, ROBOT_SOFT_RADIUS_M - ROBOT_HARD_RADIUS_M), 0.0, 1.0)
    cost_map = 1.0 + 3.5 * (soft_band ** 2)
    return occ, hard, cost_map, dist_m


def plan_astar_path(nav_state, goal_xy_world, save_png_path=None):
    """Plan an 8-connected obstacle-avoiding A* path in Startup World Frame from `(nav_state.x, nav_state.y)`
    to `goal_xy_world`, apply line-of-sight shortcut smoothing outside `ROBOT_HARD_RADIUS_M + 0.03 m`,
    and optionally render an annotated diagnostic map `astar_path_map.png`.
    """
    occ, hard, cost_map, dist_m = build_occupancy_grid(nav_state, goal_xy_world=goal_xy_world)
    ny, nx = occ.shape

    def xy_to_rc(xw, yw):
        c = max(0, min(nx - 1, int(round((float(xw) - GRID_X_BOUNDS[0]) / GRID_RES_M))))
        r = max(0, min(ny - 1, int(round((float(yw) - GRID_Y_BOUNDS[0]) / GRID_RES_M))))
        return r, c

    def rc_to_xy(r, c):
        return (
            round(GRID_X_BOUNDS[0] + c * GRID_RES_M, 4),
            round(GRID_Y_BOUNDS[0] + r * GRID_RES_M, 4),
        )

    sr, sc = xy_to_rc(nav_state.x, nav_state.y)
    gr, gc = xy_to_rc(goal_xy_world[0], goal_xy_world[1])

    # Snap start (if needed) and goal into the EXACT 8-connected traversable component of `~hard` containing `(sr, sc)`
    # so an isolated `goal_bubble` pocket or bystander LiDAR cluster can NEVER disconnect `(gr, gc)` and abort Stage 4!
    _, cc_labels = cv2.connectedComponents((~hard).astype(np.uint8), connectivity=8)
    if int(cc_labels[sr, sc]) == 0:
        free_all = np.argwhere(cc_labels > 0)
        if len(free_all) == 0:
            raise RuntimeError("A* occupancy grid has no collision-free cells")
        idx_s = int(np.argmin((free_all[:, 0] - sr) ** 2 + (free_all[:, 1] - sc) ** 2))
        sr, sc = int(free_all[idx_s, 0]), int(free_all[idx_s, 1])
    start_lbl = int(cc_labels[sr, sc])
    if int(cc_labels[gr, gc]) != start_lbl:
        reach_rc = np.argwhere(cc_labels == start_lbl)
        d2 = (reach_rc[:, 0] - gr) ** 2 + (reach_rc[:, 1] - gc) ** 2
        best_idx = int(np.argmin(d2))
        gr, gc = int(reach_rc[best_idx, 0]), int(reach_rc[best_idx, 1])

    neighbors = [
        (-1, 0, 1.0),
        (1, 0, 1.0),
        (0, -1, 1.0),
        (0, 1, 1.0),
        (-1, -1, math.sqrt(2.0)),
        (-1, 1, math.sqrt(2.0)),
        (1, -1, math.sqrt(2.0)),
        (1, 1, math.sqrt(2.0)),
    ]

    g_score = {(sr, sc): 0.0}
    parent = {}
    pq = [(math.hypot(gr - sr, gc - sc), 0.0, sr, sc)]
    visited = set()
    found = False

    while pq:
        _, g_cur, r, c = heapq.heappop(pq)
        if (r, c) in visited:
            continue
        visited.add((r, c))
        if (r, c) == (gr, gc):
            found = True
            break
        for dr, dc, step_len in neighbors:
            nr, nc = r + dr, c + dc
            if not (0 <= nr < ny and 0 <= nc < nx) or hard[nr, nc]:
                continue
            # Prevent diagonal corner-cutting across adjacent hard cells
            if dr != 0 and dc != 0 and (hard[r + dr, c] or hard[r, c + dc]):
                continue
            ng = g_cur + step_len * float(cost_map[nr, nc])
            if ng < g_score.get((nr, nc), 1e18):
                g_score[(nr, nc)] = ng
                parent[(nr, nc)] = (r, c)
                h = math.hypot(gr - nr, gc - nc)
                heapq.heappush(pq, (ng + h, ng, nr, nc))

    if not found:
        raise RuntimeError(f"A* path planner found no collision-free path from {(nav_state.x, nav_state.y)} to {goal_xy_world}")

    raw_rc = []
    cur = (gr, gc)
    while cur in parent:
        raw_rc.append(cur)
        cur = parent[cur]
    raw_rc.append((sr, sc))
    raw_rc.reverse()

    # Line-of-sight shortcut smoothing with extra safety margin (`ROBOT_HARD_RADIUS_M + 0.025 m`)
    def segment_clear(rc_a, rc_b):
        ra_i, ca_i = rc_a
        rb_i, cb_i = rc_b
        n_steps = max(2, int(math.ceil(math.hypot(rb_i - ra_i, cb_i - ca_i) * 2.0)))
        min_clear_req = min(
            ROBOT_HARD_RADIUS_M + 0.020,
            max(0.16, min(float(dist_m[ra_i, ca_i]), float(dist_m[rb_i, cb_i])) - 0.01),
        )
        for k in range(1, n_steps):
            rr = int(round(ra_i + (rb_i - ra_i) * (k / n_steps)))
            cc = int(round(ca_i + (cb_i - ca_i) * (k / n_steps)))
            if hard[rr, cc] or float(dist_m[rr, cc]) < min_clear_req:
                return False
        return True

    smooth_rc = [raw_rc[0]]
    idx = 0
    while idx < len(raw_rc) - 1:
        nxt = len(raw_rc) - 1
        while nxt > idx + 1:
            if segment_clear(raw_rc[idx], raw_rc[nxt]):
                break
            nxt -= 1
        smooth_rc.append(raw_rc[nxt])
        idx = nxt

    raw_xy = [rc_to_xy(r, c) for r, c in raw_rc]
    waypoints_xy = [rc_to_xy(r, c) for r, c in smooth_rc[1:]]

    if save_png_path is not None:
        scale = 6
        vis = np.full((ny, nx, 3), 245, dtype=np.uint8)
        vis[hard] = (255, 218, 185)       # C-space inflated safety zone (peach)
        vis[occ > 0] = (35, 35, 40)       # Raw LiDAR + visual table/box obstacles (charcoal)
        for r, c in raw_rc:
            vis[r, c] = (150, 195, 255)   # Raw A* grid cells (light blue)
        vis_up = cv2.resize(vis, (nx * scale, ny * scale), interpolation=cv2.INTER_NEAREST)
        for k in range(len(smooth_rc) - 1):
            p0 = (int((smooth_rc[k][1] + 0.5) * scale), int((smooth_rc[k][0] + 0.5) * scale))
            p1 = (int((smooth_rc[k + 1][1] + 0.5) * scale), int((smooth_rc[k + 1][0] + 0.5) * scale))
            cv2.line(vis_up, p0, p1, (20, 160, 60), 2)
            cv2.circle(vis_up, p1, 4, (20, 130, 40), -1)
        cv2.circle(vis_up, (int((sc + 0.5) * scale), int((sr + 0.5) * scale)), 6, (30, 90, 230), -1)
        cv2.circle(vis_up, (int((gc + 0.5) * scale), int((gr + 0.5) * scale)), 6, (220, 45, 45), -1)
        # Flip Y up so +Y_world (left wall) is at top of image, +X_world (wooden table) is to the right
        vis_up = cv2.flip(vis_up, 0)
        Image.fromarray(vis_up).save(str(save_png_path))

    path_len_m = sum(
        math.hypot(b[0] - a[0], b[1] - a[1])
        for a, b in zip([(nav_state.x, nav_state.y)] + waypoints_xy[:-1], waypoints_xy)
    )
    return {
        "start_xy": [round(nav_state.x, 4), round(nav_state.y, 4)],
        "goal_xy": list(rc_to_xy(gr, gc)),
        "raw_cells": len(raw_xy),
        "waypoints_xy": [list(p) for p in waypoints_xy],
        "path_length_m": round(float(path_len_m), 4),
    }


# ---------------------------------------------------------------------------
# 5. Arm Motion, Base Tracking & 4-Stage TidyBot Execution Pipeline
# ---------------------------------------------------------------------------
def drive_and_track(sess, nav_state, dx_m=0.0, dy_m=0.0, dyaw_rad=0.0, speed_mps=0.065):
    """Execute chassis `drive_step` RPC(s) (auto-splitting turns > 55 deg or translations > 0.34 m so single-step
    safety clamps `|dx|,|dy| <= 0.45 m, |dyaw| <= 1.65 rad` are NEVER exceeded!) and integrate measured odometry.
    """
    dx_f, dy_f, dyaw_f = float(dx_m), float(dy_m), float(dyaw_rad)
    n_sub = max(
        1,
        int(
            math.ceil(
                max(
                    abs(dx_f) / 0.23,
                    abs(dy_f) / 0.23,
                    abs(dyaw_f) / math.radians(52.0),
                )
            )
        ),
    )
    tot_odom = [0.0, 0.0, 0.0]
    last_res = None
    for _ in range(n_sub):
        res = sess.call(
            {
                "op": "drive_step",
                "dx_m": round(dx_f / n_sub, 4),
                "dy_m": round(dy_f / n_sub, 4),
                "dyaw_rad": round(dyaw_f / n_sub, 4),
                "speed_mps": float(speed_mps),
            }
        )
        odom = res.get("odom") or [0.0, 0.0, 0.0]
        nav_state.integrate_odom(odom[0], odom[1], odom[2])
        for k in range(3):
            tot_odom[k] += float(odom[k])
        last_res = res
    if n_sub > 1 and last_res is not None:
        merged = dict(last_res)
        merged["odom"] = [round(v, 4) for v in tot_odom]
        merged["sub_steps"] = n_sub
        return merged
    return last_res


def follow_astar_waypoints(sess, nav_state, waypoints_xy, final_yaw_world=None, max_seg_m=0.28):
    """Track A* world waypoints `(x_w, y_w)` smoothly with live 2D LiDAR collision checking & ICP pose updates."""
    trace = []
    for wp_idx, (wx, wy) in enumerate(waypoints_xy):
        for _sub in range(6):
            err_ch = nav_state.world_to_chassis_xy((wx, wy))
            dist = float(math.hypot(err_ch[0], err_ch[1]))
            if dist <= 0.032:
                break
            # If moving >= 0.18 m, prefer heading-first orientation when forward travel is dominant
            if dist >= 0.18:
                desired_yaw_w = math.atan2(float(wy - nav_state.y), float(wx - nav_state.x))
                dyaw_align = wrap_angle(desired_yaw_w - nav_state.yaw)
                if abs(dyaw_align) >= math.radians(24.0):
                    step_align = max(-math.radians(52.0), min(math.radians(52.0), dyaw_align))
                    r_rot = drive_and_track(sess, nav_state, dyaw_rad=step_align)
                    trace.append({"wp": wp_idx, "kind": "align_yaw", "res": r_rot, "pose": [round(nav_state.x, 4), round(nav_state.y, 4), round(math.degrees(nav_state.yaw), 2)]})
                    err_ch = nav_state.world_to_chassis_xy((wx, wy))
                    dist = float(math.hypot(err_ch[0], err_ch[1]))

            # Live LiDAR directional safety check before translational step
            st_l = sess.call({"op": "state", "with_lidar": True, "lidar_dur": 0.24})
            pts_ch = dct.parse_lidar_chassis_points(st_l.get("lidar_hex", ""))
            icp_res = nav_state.fuse_lidar_scan(pts_ch, refine_icp=True)
            err_ch = nav_state.world_to_chassis_xy((wx, wy))
            dist = float(math.hypot(err_ch[0], err_ch[1]))
            if dist <= 0.032:
                break

            ux, uy = float(err_ch[0] / dist), float(err_ch[1] / dist)
            step_len = min(dist, float(max_seg_m))
            if len(pts_ch) >= 10:
                # Project obstacle points onto travel unit vector `(ux, uy)` within robot width corridor `+- 0.25 m`
                along = pts_ch[:, 0] * ux + pts_ch[:, 1] * uy
                perp = np.abs(-pts_ch[:, 0] * uy + pts_ch[:, 1] * ux)
                in_corridor = along[(along > 0.16) & (perp < 0.255)]
                if len(in_corridor) >= 3:
                    min_clear = float(np.percentile(in_corridor, 10)) - 0.235
                    if min_clear <= 0.025:
                        trace.append({"wp": wp_idx, "kind": "lidar_corridor_hold", "min_clear_m": round(min_clear, 3)})
                        break
                    step_len = min(step_len, max(0.03, min_clear))

            r_tr = drive_and_track(
                sess,
                nav_state,
                dx_m=ux * step_len,
                dy_m=uy * step_len,
                speed_mps=0.068 if step_len >= 0.14 else 0.045,
            )
            trace.append({
                "wp": wp_idx,
                "kind": "translate",
                "icp": icp_res,
                "res": r_tr,
                "pose": [round(nav_state.x, 4), round(nav_state.y, 4), round(math.degrees(nav_state.yaw), 2)],
            })

    if final_yaw_world is not None:
        for _ in range(3):
            dyaw = wrap_angle(float(final_yaw_world) - nav_state.yaw)
            if abs(dyaw) <= math.radians(3.0):
                break
            step_yaw = max(-math.radians(52.0), min(math.radians(52.0), dyaw))
            r_rot = drive_and_track(sess, nav_state, dyaw_rad=step_yaw)
            trace.append({"kind": "final_yaw", "res": r_rot, "pose": [round(nav_state.x, 4), round(nav_state.y, 4), round(math.degrees(nav_state.yaw), 2)]})
        st_f = sess.call({"op": "state", "with_lidar": True, "lidar_dur": 0.26})
        pts_f = dct.parse_lidar_chassis_points(st_f.get("lidar_hex", ""))
        nav_state.fuse_lidar_scan(pts_f, refine_icp=True)

    return trace


def move_arm_a_smooth(sess, wps5, cruise_speed=145, tol=24, grip_hold=None, gaze_target_ch=None):
    """Validated Arm A smooth trajectory move with optional active Head gaze tracking."""
    st = sess.call({"op": "state", "with_lidar": False})
    cur5 = st["arm_a_pos6"][:5]
    dense = dct.build_dense_joint_wps(cur5, wps5, arm_side="A", max_step=195)
    gaze_wps = None
    if gaze_target_ch is not None:
        gp, gt = aim_gimbal_at_chassis_xyz(gaze_target_ch)
        gaze_wps = [[gp, gt] for _ in dense]
    else:
        gaze_wps = dct.build_gaze_wps(dense, arm_side="A")
    return sess.call(
        {
            "op": "move_smooth",
            "arm": "A",
            "wps": dense,
            "cruise_speed": int(cruise_speed),
            "acc": 6,
            "tol": int(tol),
            "gaze_wps": gaze_wps,
            "grip_hold": grip_hold,
        }
    )


def compute_block_j5_ticks(x_arm, y_arm, axis_yaw_rad):
    """Compute wrist roll `J5` ticks aligning parallel jaws perpendicular to the block's principal axis."""
    if axis_yaw_rad is None:
        return 2093
    ra = dct.aik.get_arm_a()
    arm_yaw = math.atan2(float(y_arm), float(x_arm))
    j1_est = float(ra.mid["1"]) + (-arm_yaw - float(ra.delta[0])) / dct.rkin.TICK
    j5 = int(dct.aik.compute_j5_for_object_axis(float(axis_yaw_rad), j1_est, arm=ra))
    return max(1480, min(2700, j5))


def solve_table_arm_ik(x_arm, y_arm, z_rk, pitch_deg=TABLE_GRASP_PITCH_DEG, j5_ticks=2093, seed_pos5=None):
    """Solve validated 5-DoF Arm A IK for tabletop hover/grasp poses with pitch relaxation fallback."""
    r = math.hypot(float(x_arm), float(y_arm))
    if r > 0.324:
        scale = 0.324 / r
        x_arm, y_arm = float(x_arm) * scale, float(y_arm) * scale
    elif r < 0.195:
        scale = 0.195 / max(r, 1e-4)
        x_arm, y_arm = float(x_arm) * scale, float(y_arm) * scale
    j5_c = max(1350, min(2850, int(round(j5_ticks))))
    seed = seed_pos5 or [1850, 2320, 1850, 2520, j5_c]
    pos5, err_mm, pitch_used = dct.aik.solve_pose_ik(
        [float(x_arm), float(y_arm), float(z_rk)],
        pitch_deg=float(pitch_deg),
        j5_ticks=j5_c,
        seed_pos5=seed,
        allow_pitch_relax=True,
    )
    if float(err_mm) > 8.5:
        raise ValueError(f"Arm A tabletop IK residual {err_mm:.2f} mm > 8.5 mm at ({x_arm:.3f}, {y_arm:.3f}, {z_rk:.3f})")
    dct.validate_arm_waypoints([pos5], arm_side="A", margin=8, max_step_ticks=9999)
    return [int(v) for v in pos5], float(err_mm), float(pitch_used)


def stage_pick_table_block(sess, hub, nav_state, out_dir):
    """Stage 1: Variable-position tabletop black-block localization, decoupled base pre-alignment,
    Eye-in-Hand RightWrist visual servoing, load-verified clamping, and safe fold into `BLOCK_CARRY_A`.
    """
    st0 = sess.call({"op": "state", "with_lidar": True, "lidar_dur": 0.32})
    pts0 = dct.parse_lidar_chassis_points(st0.get("lidar_hex", ""))
    nav_state.fuse_lidar_scan(pts0, refine_icp=False)

    # 1.1) Scan wooden table with Head camera across center / left / right if needed
    det_info = None
    used_gimbal = (2022, 2334)
    for g_pan, g_tilt in ((2022, 2334), (2230, 2334), (1815, 2334)):
        sess.call({"op": "set_gimbal", "pan": g_pan, "tilt": g_tilt})
        snap = hub.snapshot(fresh=True, max_wait=1.2)
        info = detect_table_and_black_block_head(snap["head_rgb"], g_pan, g_tilt)
        if snap["head_jpg"]:
            (out_dir / f"01-table-scan-{g_pan}-head.jpg").write_bytes(snap["head_jpg"])
        if info.get("table_found") and info.get("table_poly_chassis_m"):
            nav_state.table_poly_world = nav_state.chassis_to_world_xy(info["table_poly_chassis_m"]).tolist()
        if info.get("glass_baseboard_chassis_m"):
            nav_state.glass_wall_world = nav_state.chassis_to_world_xy(info["glass_baseboard_chassis_m"]).tolist()
        if info.get("block_found"):
            det_info = info
            used_gimbal = (g_pan, g_tilt)
            break

    if not det_info or not det_info.get("block_found"):
        raise RuntimeError("No black block detected on the front wooden table in Head camera views")

    blk_ch = list(det_info["block"]["xyz_chassis_m"])
    axis_yaw = float(det_info["block"].get("axis_yaw_rad") or 0.0)
    base_align_steps = []

    # 1.2) Decoupled Omni-Base Pre-Alignment if block sits outside Arm A's tabletop grasp sweet spot
    x_arm0 = blk_ch[0] - float(dct.mcl.A_IN_CHASSIS[0])
    y_arm0 = blk_ch[1] - float(dct.mcl.A_IN_CHASSIS[1])
    r_arm0 = math.hypot(x_arm0, y_arm0)
    outside_sweet = (
        not (TABLE_SWEET_X_RANGE[0] <= blk_ch[0] <= TABLE_SWEET_X_RANGE[1])
        or not (TABLE_SWEET_Y_RANGE[0] <= blk_ch[1] <= TABLE_SWEET_Y_RANGE[1])
        or not (0.205 <= r_arm0 <= 0.318)
    )
    if outside_sweet:
        # Respect wooden table front edge so front bumper (X = +0.190 m) never touches table!
        table_min_x = min((p[0] for p in det_info.get("table_poly_chassis_m") or [[blk_ch[0] - 0.06, 0.0]]), default=0.25)
        max_fwd_dx = max(0.0, table_min_x - (dct.CHASSIS_FRONT_BUMPER_X + 0.045))
        dx_shift = max(-0.18, min(max_fwd_dx, blk_ch[0] - TABLE_DOCK_TARGET_XY[0]))
        dy_shift = max(-0.34, min(0.34, blk_ch[1] - TABLE_DOCK_TARGET_XY[1]))
        if math.hypot(dx_shift, dy_shift) >= 0.018:
            r_sh = drive_and_track(sess, nav_state, dx_m=dx_shift, dy_m=dy_shift, speed_mps=0.045)
            base_align_steps.append(r_sh)
            gp_re, gt_re = aim_gimbal_at_chassis_xyz([TABLE_DOCK_TARGET_XY[0], TABLE_DOCK_TARGET_XY[1], TABLE_BLOCK_MID_Z_ABOVE_FLOOR_M])
            sess.call({"op": "set_gimbal", "pan": gp_re, "tilt": gt_re})
            snap_re = hub.snapshot(fresh=True, max_wait=1.2)
            if snap_re["head_jpg"]:
                (out_dir / "01b-table-after-base-align-head.jpg").write_bytes(snap_re["head_jpg"])
            re_info = detect_table_and_black_block_head(snap_re["head_rgb"], gp_re, gt_re)
            if re_info.get("block_found"):
                blk_ch = list(re_info["block"]["xyz_chassis_m"])
                axis_yaw = float(re_info["block"].get("axis_yaw_rad") or axis_yaw)
            else:
                blk_ch[0] -= float(r_sh.get("odom", [0, 0, 0])[0])
                blk_ch[1] -= float(r_sh.get("odom", [0, 0, 0])[1])

    # 1.3) Unfold Arm A over high-clearance bridge, open jaws, and run Eye-in-Hand RightWrist visual servoing
    for attempt in range(2):
        sess.call({"op": "grip_open", "arm": "A", "goal": GRIP_OPEN_BLOCK_A})
        move_arm_a_smooth(sess, TABLE_HIGH_BRIDGE_A, cruise_speed=155, gaze_target_ch=blk_ch)

        x_arm = blk_ch[0] - float(dct.mcl.A_IN_CHASSIS[0])
        y_arm = blk_ch[1] - float(dct.mcl.A_IN_CHASSIS[1])
        j5_goal = compute_block_j5_ticks(x_arm, y_arm, axis_yaw)

        # Step A: Unoccluded look-ahead hover (`4.2 cm` radially closer, `z_rk = -0.045 m`) so block lands in center of RightWrist!
        ang_a = math.atan2(y_arm, x_arm)
        r_obs = max(0.200, min(0.285, math.hypot(x_arm, y_arm) - 0.042))
        q_obs, _, _ = solve_table_arm_ik(
            r_obs * math.cos(ang_a),
            r_obs * math.sin(ang_a),
            TABLE_HOVER_OBS_Z_RK,
            pitch_deg=-58.0,
            j5_ticks=2093,
            seed_pos5=TABLE_HIGH_BRIDGE_A[-1],
        )
        move_arm_a_smooth(sess, [q_obs], cruise_speed=135, tol=20, gaze_target_ch=blk_ch)
        time.sleep(0.16)

        st_w = sess.call({"op": "state", "with_lidar": False})
        cur_p5 = st_w["arm_a_pos6"][:5]
        snap_w = hub.snapshot(fresh=True, max_wait=1.25)
        if snap_w["rwrist_jpg"]:
            (out_dir / f"01c-rwrist-servo-try{attempt}.jpg").write_bytes(snap_w["rwrist_jpg"])
        if snap_w["head_jpg"]:
            (out_dir / f"01c-head-servo-try{attempt}.jpg").write_bytes(snap_w["head_jpg"])

        w_det = detect_black_block_rwrist(snap_w["rwrist_rgb"])
        wrist_refined = False
        if w_det is not None:
            ra = dct.aik.get_arm_a()
            pc_arm, Rc_arm = dct.aik.rwrist_cam_pose_in_arm(cur_p5, arm=ra)
            intr = dct.aik.RWRIST_INTR_640
            u_b, v_b = w_det["uv"]
            rc = np.array([(u_b - intr["cx"]) / intr["fx"], (v_b - intr["cy"]) / intr["fy"], 1.0], dtype=float)
            rb = Rc_arm @ rc
            rb /= max(float(np.linalg.norm(rb)), 1e-9)
            if rb[2] < -0.15:
                t_hit = (TABLE_BLOCK_RAY_Z_RK - float(pc_arm[2])) / float(rb[2])
                if 0.05 <= t_hit <= 0.32:
                    p_blk_arm = pc_arm + t_hit * rb
                    # Sanity gate: wrist refinement within 8.5 cm of Head estimate
                    if math.hypot(float(p_blk_arm[0]) - x_arm, float(p_blk_arm[1]) - y_arm) <= 0.085:
                        x_arm = 0.85 * float(p_blk_arm[0]) + 0.15 * x_arm
                        y_arm = 0.85 * float(p_blk_arm[1]) + 0.15 * y_arm
                        blk_ch[0] = x_arm + float(dct.mcl.A_IN_CHASSIS[0])
                        blk_ch[1] = y_arm + float(dct.mcl.A_IN_CHASSIS[1])
                        wrist_refined = True
                        # Refine J5 orientation if block is clearly rectangular (`aspect >= 1.25`)
                        if float(w_det.get("aspect", 1.0)) >= 1.25:
                            vl = w_det["v_long"]
                            rc2 = np.array([(u_b + vl[0] * 18.0 - intr["cx"]) / intr["fx"], (v_b + vl[1] * 18.0 - intr["cy"]) / intr["fy"], 1.0], dtype=float)
                            rb2 = Rc_arm @ rc2
                            rb2 /= max(float(np.linalg.norm(rb2)), 1e-9)
                            if rb2[2] < -0.15:
                                p_tip_arm = pc_arm + ((TABLE_BLOCK_RAY_Z_RK - float(pc_arm[2])) / float(rb2[2])) * rb2
                                axis_yaw_w = math.atan2(float(p_tip_arm[1] - p_blk_arm[1]), float(p_tip_arm[0] - p_blk_arm[0]))
                                j5_goal = compute_block_j5_ticks(x_arm, y_arm, axis_yaw_w)

        # Step B: Move directly above `(x_arm, y_arm)` at pre-grasp hover (`z_rk = -0.082 m`), then descend vertically to `TABLE_GRASP_Z_RK`!
        q_pre, _, _ = solve_table_arm_ik(x_arm, y_arm, TABLE_HOVER_PRE_Z_RK, pitch_deg=TABLE_GRASP_PITCH_DEG, j5_ticks=j5_goal, seed_pos5=q_obs)
        q_mid, _, _ = solve_table_arm_ik(x_arm, y_arm, -0.1160, pitch_deg=TABLE_GRASP_PITCH_DEG, j5_ticks=j5_goal, seed_pos5=q_pre)
        q_grasp, err_g, pitch_g = solve_table_arm_ik(x_arm, y_arm, TABLE_GRASP_Z_RK, pitch_deg=TABLE_GRASP_PITCH_DEG, j5_ticks=j5_goal, seed_pos5=q_mid)

        move_arm_a_smooth(sess, [q_pre], cruise_speed=125, tol=20, gaze_target_ch=blk_ch)
        sess.call(
            {
                "op": "move_smooth",
                "arm": "A",
                "wps": dct.build_dense_joint_wps(q_pre, [q_mid, q_grasp], arm_side="A", max_step=95),
                "cruise_speed": 85,
                "acc": 5,
                "tol": 20,
                "contact_guard": True,
                "thresh": 255,
            }
        )

        grip_res = sess.call(
            {
                "op": "grip_close",
                "arm": "A",
                "goal": GRIP_CLOSE_GOAL_BLOCK_A,
                "load_thresh": BLOCK_GRIP_LOAD_THRESH,
                "squeeze": BLOCK_GRIP_SQUEEZE,
                "torque_cap": BLOCK_GRIP_TORQUE_CAP,
            }
        )
        g_info = grip_res.get("grip") or {}
        g_pos = int(g_info.get("pos", 0))

        # Lift straight up off the wooden table before checking or folding!
        q_lift1, _, _ = solve_table_arm_ik(x_arm, y_arm, -0.0450, pitch_deg=-52.0, j5_ticks=j5_goal, seed_pos5=q_grasp)
        q_lift2, _, _ = solve_table_arm_ik(x_arm, y_arm, +0.0450, pitch_deg=-38.0, j5_ticks=2093, seed_pos5=q_lift1)
        move_arm_a_smooth(sess, [q_lift1, q_lift2], cruise_speed=125, grip_hold=BLOCK_GRIP_HOLD_CFG, gaze_target_ch=blk_ch)

        st_chk = sess.call({"op": "state", "with_lidar": False})
        g_after = int(st_chk["arm_a_pos6"][5])
        if g_after >= BLOCK_GRIP_MIN_VALID_TICKS:
            # Fold back cleanly over the high-clearance bridge into `BLOCK_CARRY_A`
            fold_kfs = [
                TABLE_HIGH_BRIDGE_A[2],
                TABLE_HIGH_BRIDGE_A[1],
                TABLE_HIGH_BRIDGE_A[0],
                BLOCK_CARRY_A,
            ]
            move_arm_a_smooth(sess, fold_kfs, cruise_speed=145, grip_hold=BLOCK_GRIP_HOLD_CFG)
            snap_done = hub.snapshot(fresh=True, max_wait=1.0)
            if snap_done["head_jpg"]:
                (out_dir / "01d-block-picked-head.jpg").write_bytes(snap_done["head_jpg"])
            return {
                "ok": True,
                "attempt": attempt + 1,
                "initial_head_gimbal": list(used_gimbal),
                "base_align_steps": base_align_steps,
                "wrist_refined": wrist_refined,
                "wrist_det": w_det,
                "target_block_chassis_m": [round(v, 4) for v in blk_ch],
                "grasp_q5": q_grasp,
                "grasp_ik_err_mm": round(err_g, 2),
                "grasp_pitch_deg": round(pitch_g, 2),
                "grip": g_info,
                "grip_pos_after_lift": g_after,
            }

    raise RuntimeError(f"Black-block grasp verification failed after 2 attempts (J6={g_after} < {BLOCK_GRIP_MIN_VALID_TICKS})")


def stage_plan_and_navigate_to_cup(sess, hub, nav_state, out_dir):
    """Stage 2: Multi-sensor 2D Occupancy Grid + A* Obstacle-Avoidance Path Planning & YOLOv8 Active Cup Search."""
    st0 = sess.call({"op": "state", "with_lidar": True, "lidar_dur": 0.32})
    pts0 = dct.parse_lidar_chassis_points(st0.get("lidar_hex", ""))
    nav_state.fuse_lidar_scan(pts0, refine_icp=True)

    # 2.1) Phase-A A* Escape & Turn: Back clear of the front wooden low table and rotate +90 deg CCW toward left wall (+Y_world)
    escape_goal_w = (-0.18, max(0.12, nav_state.y + 0.14))
    plan_escape = plan_astar_path(nav_state, escape_goal_w, save_png_path=out_dir / "02a-astar-escape-map.png")
    trace_escape = follow_astar_waypoints(
        sess,
        nav_state,
        plan_escape["waypoints_xy"],
        final_yaw_world=math.pi * 0.5,  # +90 deg CCW -> facing left wall (+Y_world)!
        max_seg_m=0.22,
    )

    # 2.2) Active Head-Gimbal YOLOv8 + Cream-Cabinet Visual Scan for the Distant Paper Cup
    cup_det = None
    scan_gimbals = [
        (2022, 2260),  # dead straight ahead (+Y_world) medium range
        (2022, 2335),  # dead straight ahead (+Y_world) closer range
        (2235, 2270),  # 19 deg right of +Y_world
        (1815, 2270),  # 19 deg left of +Y_world
        (2395, 2280),  # 33 deg right of +Y_world
        (1690, 2280),  # 30 deg left of +Y_world
    ]

    for search_pass in range(2):
        st_l = sess.call({"op": "state", "with_lidar": True, "lidar_dur": 0.30})
        pts_l = dct.parse_lidar_chassis_points(st_l.get("lidar_hex", ""))
        nav_state.fuse_lidar_scan(pts_l, refine_icp=True)

        for gp, gt in scan_gimbals:
            sess.call({"op": "set_gimbal", "pan": gp, "tilt": gt})
            snap = hub.snapshot(fresh=True, max_wait=1.2)
            det = detect_distant_cup_and_cabinet_head(snap["head_rgb"], gp, gt, lidar_pts_chassis=pts_l)
            if snap["head_jpg"]:
                (out_dir / f"02b-cup-search-p{search_pass}-{gp}-{gt}.jpg").write_bytes(snap["head_jpg"])
            if det.get("found"):
                cup_det = det
                cup_det["gimbal"] = [gp, gt]
                break
        if cup_det is not None:
            break
        # If still >1.8m away or out of initial FOV on pass 0, advance 0.30m safely along A* toward (+0.0, +0.75) in world frame
        if search_pass == 0:
            explore_w = (nav_state.x, min(0.85, nav_state.y + 0.32))
            plan_exp = plan_astar_path(nav_state, explore_w)
            follow_astar_waypoints(sess, nav_state, plan_exp["waypoints_xy"], final_yaw_world=math.pi * 0.5, max_seg_m=0.22)

    if cup_det is None:
        raise RuntimeError("YOLOv8 + multi-cue visual search did not locate the distant paper cup in the left zone")

    # 2.3) Register 3D cup & cream-cabinet obstacle in World Frame and run A* Path Planner to Pre-Dock Standoff Pose!
    cup_ch = np.asarray(cup_det["xyz_rim_chassis_m"][:2], dtype=float)
    cup_w = nav_state.chassis_to_world_xy(cup_ch)[0]
    nav_state.cup_box_world = [float(cup_w[0]), float(cup_w[1])]

    # Compute approach heading from current robot position toward cup, stopping `0.45 m` short and shifted `+0.185 m` left
    # of cup so the cup lands directly in front of Right Arm A (`Y_ch = -0.185 m`)!
    vec_to_cup = cup_w - np.array([nav_state.x, nav_state.y], dtype=float)
    dist_to_cup = max(0.20, float(np.linalg.norm(vec_to_cup)))
    # Prefer cardinal left-wall normal (`+Y_world`, yaw = +90 deg) when cup sits against the `+Y_world` wall
    if cup_w[1] >= nav_state.y + 0.25 and abs(cup_w[0] - nav_state.x) <= 0.85:
        yaw_approach_w = math.pi * 0.5
    else:
        yaw_approach_w = math.atan2(float(vec_to_cup[1]), float(vec_to_cup[0]))

    fwd_u = np.array([math.cos(yaw_approach_w), math.sin(yaw_approach_w)], dtype=float)
    left_u = np.array([-math.sin(yaw_approach_w), math.cos(yaw_approach_w)], dtype=float)
    # In chassis frame at dock: cup_ch = (+0.43 m, -0.185 m) -> robot center = cup_w - 0.43*fwd_u + 0.185*left_u!
    predock_w = cup_w - 0.43 * fwd_u + (-CUP_DOCK_TARGET_XY[1]) * left_u

    plan_cup = plan_astar_path(
        nav_state,
        (float(predock_w[0]), float(predock_w[1])),
        save_png_path=out_dir / "02c-astar-to-cup-map.png",
    )
    trace_cup = follow_astar_waypoints(
        sess,
        nav_state,
        plan_cup["waypoints_xy"],
        final_yaw_world=yaw_approach_w,
        max_seg_m=0.25,
    )

    return {
        "ok": True,
        "escape_plan": plan_escape,
        "escape_trace_steps": len(trace_escape),
        "initial_cup_detection": cup_det,
        "cup_world_xy_m": [round(float(cup_w[0]), 4), round(float(cup_w[1]), 4)],
        "astar_cup_plan": plan_cup,
        "astar_cup_trace_steps": len(trace_cup),
        "pose_after_nav": [round(nav_state.x, 4), round(nav_state.y, 4), round(math.degrees(nav_state.yaw), 2)],
    }


def stage_dock_and_drop_into_cup(sess, hub, nav_state, out_dir, cup_world_hint=None):
    """Stage 3 & 4: Closed-loop visual omni-base docking + unoccluded RightWrist cup-mouth centering + block drop."""
    # 3.1) Closed-Loop Visual Omni-Base Micro-Docking (<= 4 iterations)
    dock_trace = []
    cup_ch_est = (
        nav_state.world_to_chassis_xy(cup_world_hint).tolist()
        if cup_world_hint is not None
        else [CUP_DOCK_TARGET_XY[0] + 0.06, CUP_DOCK_TARGET_XY[1]]
    )

    for dock_it in range(4):
        gp, gt = aim_gimbal_at_chassis_xyz([cup_ch_est[0], cup_ch_est[1], CUP_RIM_Z_ABOVE_FLOOR_M - 0.03])
        sess.call({"op": "set_gimbal", "pan": gp, "tilt": gt})
        snap = hub.snapshot(fresh=True, max_wait=1.2)
        if snap["head_jpg"]:
            (out_dir / f"03-dock-iter{dock_it}-head.jpg").write_bytes(snap["head_jpg"])
        det = detect_distant_cup_and_cabinet_head(snap["head_rgb"], gp, gt)
        if not det.get("found"):
            # Slightly wider look-around if cup shifted near frame edge
            for gp_alt in (max(1685, gp - 165), min(2415, gp + 165)):
                sess.call({"op": "set_gimbal", "pan": gp_alt, "tilt": gt})
                snap_a = hub.snapshot(fresh=True, max_wait=1.1)
                det_a = detect_distant_cup_and_cabinet_head(snap_a["head_rgb"], gp_alt, gt)
                if det_a.get("found"):
                    det = det_a
                    break
        if det.get("found"):
            cup_ch_est = list(det["xyz_rim_chassis_m"][:2])
            nav_state.cup_box_world = nav_state.chassis_to_world_xy(cup_ch_est)[0].tolist()

        ex = float(cup_ch_est[0] - CUP_DOCK_TARGET_XY[0])
        ey = float(cup_ch_est[1] - CUP_DOCK_TARGET_XY[1])
        if abs(ex) <= CUP_DOCK_TOL_X and abs(ey) <= CUP_DOCK_TOL_Y:
            dock_trace.append({"iter": dock_it, "converged": True, "cup_ch_xy": [round(cup_ch_est[0], 4), round(cup_ch_est[1], 4)]})
            break

        # Damped holonomic micro-step (keeps front bumper >= 0.19 m safely clear of cream cabinet!)
        dx_cmd = max(-0.14, min(0.18, 0.82 * ex))
        dy_cmd = max(-0.18, min(0.18, 0.82 * ey))
        # Ensure we never drive closer than `cup_x = 0.30 m` (`11 cm` ahead of front bumper)
        if cup_ch_est[0] - dx_cmd < 0.305:
            dx_cmd = max(-0.12, cup_ch_est[0] - 0.315)
        r_dk = drive_and_track(sess, nav_state, dx_m=dx_cmd, dy_m=dy_cmd, speed_mps=0.036)
        cup_ch_est[0] -= float(r_dk.get("odom", [0, 0, 0])[0])
        cup_ch_est[1] -= float(r_dk.get("odom", [0, 0, 0])[1])
        dock_trace.append({"iter": dock_it, "cmd": [round(dx_cmd, 4), round(dy_cmd, 4)], "cup_ch_xy": [round(cup_ch_est[0], 4), round(cup_ch_est[1], 4)], "res": r_dk})

    # 3.2) Unfold Right Arm A to Unoccluded High Cup-Mouth Observation Pose (`dr = -0.050 m, z_rk = +0.105 m`)
    x_cup_arm = float(cup_ch_est[0] - dct.mcl.A_IN_CHASSIS[0])
    y_cup_arm = float(cup_ch_est[1] - dct.mcl.A_IN_CHASSIS[1])
    ang_c = math.atan2(y_cup_arm, x_cup_arm)
    r_cup = max(0.215, min(0.322, math.hypot(x_cup_arm, y_cup_arm)))
    x_cup_arm = r_cup * math.cos(ang_c)
    y_cup_arm = r_cup * math.sin(ang_c)

    r_obs = max(0.195, r_cup - 0.050)
    q_cup_obs, _, _ = dct.aik.solve_pose_ik(
        [r_obs * math.cos(ang_c), r_obs * math.sin(ang_c), CUP_OBS_Z_RK_A],
        pitch_deg=-56.0,
        j5_ticks=2093,
        seed_pos5=[1935, 1650, 2350, 2680, 2093],
        allow_pitch_relax=True,
    )
    dct.validate_arm_waypoints([q_cup_obs], arm_side="A", margin=8, max_step_ticks=9999)

    gp_c, gt_c = aim_gimbal_at_chassis_xyz([cup_ch_est[0], cup_ch_est[1], CUP_RIM_Z_ABOVE_FLOOR_M])
    sess.call({"op": "set_gimbal", "pan": gp_c, "tilt": gt_c})
    move_arm_a_smooth(
        sess,
        [[2016, 1080, 2860, 2680, 2093], [int(v) for v in q_cup_obs]],
        cruise_speed=135,
        tol=20,
        grip_hold=BLOCK_GRIP_HOLD_CFG,
        gaze_target_ch=[cup_ch_est[0], cup_ch_est[1], CUP_RIM_Z_ABOVE_FLOOR_M],
    )
    time.sleep(0.18)

    # 3.3) Eye-in-Hand RightWrist + Head Closed-Loop Cup-Mouth Refinement
    st_obs = sess.call({"op": "state", "with_lidar": False})
    cur_p5 = st_obs["arm_a_pos6"][:5]
    snap_cup = hub.snapshot(fresh=True, max_wait=1.25)
    if snap_cup["rwrist_jpg"]:
        (out_dir / "04a-cup-mouth-obs-rwrist.jpg").write_bytes(snap_cup["rwrist_jpg"])
    if snap_cup["head_jpg"]:
        (out_dir / "04a-cup-mouth-obs-head.jpg").write_bytes(snap_cup["head_jpg"])

    mouth_det = detect_cup_mouth_rwrist(snap_cup["rwrist_rgb"])
    head_re = detect_distant_cup_and_cabinet_head(snap_cup["head_rgb"], gp_c, gt_c)
    wrist_cup_refined = False

    if mouth_det is not None:
        ra = dct.aik.get_arm_a()
        pc_arm, Rc_arm = dct.aik.rwrist_cam_pose_in_arm(cur_p5, arm=ra)
        intr = dct.aik.RWRIST_INTR_640
        um, vm = mouth_det["uv_mouth"]
        rc = np.array([(um - intr["cx"]) / intr["fx"], (vm - intr["cy"]) / intr["fy"], 1.0], dtype=float)
        rb = Rc_arm @ rc
        rb /= max(float(np.linalg.norm(rb)), 1e-9)
        if rb[2] < -0.15:
            t_hit = (CUP_RIM_Z_RK_A - float(pc_arm[2])) / float(rb[2])
            if 0.05 <= t_hit <= 0.30:
                p_cup_arm = pc_arm + t_hit * rb
                if math.hypot(float(p_cup_arm[0]) - x_cup_arm, float(p_cup_arm[1]) - y_cup_arm) <= 0.090:
                    x_cup_arm = 0.82 * float(p_cup_arm[0]) + 0.18 * x_cup_arm
                    y_cup_arm = 0.82 * float(p_cup_arm[1]) + 0.18 * y_cup_arm
                    wrist_cup_refined = True
    elif head_re.get("found"):
        hx = float(head_re["xyz_rim_chassis_m"][0] - dct.mcl.A_IN_CHASSIS[0])
        hy = float(head_re["xyz_rim_chassis_m"][1] - dct.mcl.A_IN_CHASSIS[1])
        if math.hypot(hx - x_cup_arm, hy - y_cup_arm) <= 0.080:
            x_cup_arm = 0.70 * hx + 0.30 * x_cup_arm
            y_cup_arm = 0.70 * hy + 0.30 * y_cup_arm

    # Clamp drop XY inside Arm A smooth reach envelope
    r_drop = math.hypot(x_cup_arm, y_cup_arm)
    if r_drop > 0.324:
        x_cup_arm *= 0.324 / r_drop
        y_cup_arm *= 0.324 / r_drop
    elif r_drop < 0.200:
        x_cup_arm *= 0.200 / max(r_drop, 1e-4)
        y_cup_arm *= 0.200 / max(r_drop, 1e-4)

    # 3.4) Center Directly Over Paper Cup Mouth (`+7.8 cm` -> `+6.2 cm` above cup rim) & Release Block!
    q_hover, _, _ = dct.aik.solve_pose_ik(
        [x_cup_arm, y_cup_arm, CUP_HOVER_Z_RK_A],
        pitch_deg=-52.0,
        j5_ticks=2093,
        seed_pos5=q_cup_obs,
        allow_pitch_relax=True,
    )
    q_drop, err_drop, pitch_drop = dct.aik.solve_pose_ik(
        [x_cup_arm, y_cup_arm, CUP_DROP_Z_RK_A],
        pitch_deg=-52.0,
        j5_ticks=2093,
        seed_pos5=q_hover,
        allow_pitch_relax=True,
    )
    dct.validate_arm_waypoints([[int(v) for v in q_hover], [int(v) for v in q_drop]], arm_side="A", margin=8, max_step_ticks=260)

    cup_ch_final = [x_cup_arm + float(dct.mcl.A_IN_CHASSIS[0]), y_cup_arm + float(dct.mcl.A_IN_CHASSIS[1]), CUP_RIM_Z_ABOVE_FLOOR_M]
    move_arm_a_smooth(
        sess,
        [[int(v) for v in q_hover], [int(v) for v in q_drop]],
        cruise_speed=95,
        tol=18,
        grip_hold=BLOCK_GRIP_HOLD_CFG,
        gaze_target_ch=cup_ch_final,
    )
    time.sleep(0.22)

    snap_pre_rel = hub.snapshot(fresh=True, max_wait=1.1)
    if snap_pre_rel["head_jpg"]:
        (out_dir / "04b-aligned-over-cup-head.jpg").write_bytes(snap_pre_rel["head_jpg"])
    if snap_pre_rel["rwrist_jpg"]:
        (out_dir / "04b-aligned-over-cup-rwrist.jpg").write_bytes(snap_pre_rel["rwrist_jpg"])

    # Smooth release of black block into paper cup!
    rel_res = sess.call({"op": "grip_open", "arm": "A", "goal": GRIP_RELEASE_CUP_A})
    time.sleep(0.25)

    # Lift straight up +5.5 cm, retract radially, and fold smoothly back to PARK_HOME_A
    q_up, _, _ = dct.aik.solve_pose_ik(
        [x_cup_arm, y_cup_arm, CUP_OBS_Z_RK_A + 0.015],
        pitch_deg=-46.0,
        j5_ticks=2093,
        seed_pos5=q_drop,
        allow_pitch_relax=True,
    )
    move_arm_a_smooth(
        sess,
        [[int(v) for v in q_up], [int(v) for v in q_cup_obs], [2018, 1060, 2920, 2630, 2093], PARK_HOME_A],
        cruise_speed=140,
        tol=24,
        gaze_target_ch=cup_ch_final,
    )
    sess.call({"op": "grip_open", "arm": "A", "goal": GRIP_EMPTY_PARK_A})

    # Capture final verification frame of paper cup with dropped black block inside
    sess.call({"op": "set_gimbal", "pan": gp_c, "tilt": gt_c})
    snap_fin = hub.snapshot(fresh=True, max_wait=1.2)
    if snap_fin["head_jpg"]:
        (out_dir / "04c-final-cup-after-drop-head.jpg").write_bytes(snap_fin["head_jpg"])
    if snap_fin["rwrist_jpg"]:
        (out_dir / "04c-final-cup-after-drop-rwrist.jpg").write_bytes(snap_fin["rwrist_jpg"])

    return {
        "ok": True,
        "dock_trace": dock_trace,
        "wrist_cup_refined": wrist_cup_refined,
        "rwrist_mouth_det": mouth_det,
        "drop_arm_xy_m": [round(x_cup_arm, 4), round(y_cup_arm, 4)],
        "drop_chassis_xyz_m": [round(v, 4) for v in cup_ch_final],
        "drop_q5": [int(v) for v in q_drop],
        "drop_ik_err_mm": round(float(err_drop), 2),
        "drop_pitch_deg": round(float(pitch_drop), 2),
        "release": rel_res,
    }


# ---------------------------------------------------------------------------
# 6. CLI Entrypoint (`status` is 100% Read-Only; motion requires `--area-clear-confirmed`)
# ---------------------------------------------------------------------------
def cmd_status():
    summary = dct.cmd_status()
    head_path = (summary.get("snapshots") or {}).get("head")
    g_pan, g_tilt = summary.get("gimbal") or [2022, 2334]
    if head_path and pathlib.Path(head_path).exists():
        rgb = np.asarray(Image.open(head_path).convert("RGB"))
        tb_info = detect_table_and_black_block_head(rgb, g_pan, g_tilt)
        summary["table_black_block"] = tb_info
        print("TABLE_BLACK_BLOCK:", json.dumps(tb_info, ensure_ascii=False))
    return summary


def run_live(mode="run", clear_stop=False):
    dct.SESSION_ROOT.mkdir(parents=True, exist_ok=True)
    out_dir = dct.SESSION_ROOT / time.strftime(f"table-block-cup-{mode}-%Y%m%d-%H%M%S")
    out_dir.mkdir(parents=True, exist_ok=True)
    log_path = out_dir / "rpc_trace.jsonl"

    if clear_stop:
        with dct.probe.pinned_connection() as cl:
            dct.ssh_read(cl, "rm -f /tmp/dora_stop", timeout=8)

    nav_state = WorldNavState()
    with dct.probe.pinned_connection() as cl:
        dct.check_robot_idle(cl)
        with dct.TriCameraHub(cl, seconds=420) as hub:
            sess = dct.BimanualDrawerSession(cl, log_path=log_path)
            report = {"mode": mode, "out_dir": str(out_dir), "init": sess.init_info}
            try:
                if mode == "run":
                    report["pick"] = stage_pick_table_block(sess, hub, nav_state, out_dir)
                    report["nav"] = stage_plan_and_navigate_to_cup(sess, hub, nav_state, out_dir)
                    report["drop"] = stage_dock_and_drop_into_cup(
                        sess,
                        hub,
                        nav_state,
                        out_dir,
                        cup_world_hint=report["nav"].get("cup_world_xy_m"),
                    )
                elif mode == "step-pick":
                    report["pick"] = stage_pick_table_block(sess, hub, nav_state, out_dir)
                elif mode == "step-nav-drop":
                    report["nav"] = stage_plan_and_navigate_to_cup(sess, hub, nav_state, out_dir)
                    report["drop"] = stage_dock_and_drop_into_cup(
                        sess,
                        hub,
                        nav_state,
                        out_dir,
                        cup_world_hint=report["nav"].get("cup_world_xy_m"),
                    )
                else:
                    raise ValueError(f"Unsupported mode: {mode}")
                report["success"] = True
            finally:
                try:
                    keep_held = mode == "step-pick" and bool(report.get("success"))
                    shut = sess.call({"op": "shutdown", "release_arms": not keep_held, "release_arm_b": True})
                    report["shutdown"] = shut
                finally:
                    sess.close()
                (out_dir / "report.json").write_text(json.dumps(report, ensure_ascii=False, indent=2), encoding="utf-8")
    print(json.dumps(report, ensure_ascii=False, indent=2))
    return report


def main():
    parser = argparse.ArgumentParser(description="Adora Nano TidyBot Tabletop Black-Block Pick, A* Navigation & Paper-Cup Drop Controller")
    parser.add_argument("mode", choices=["status", "run", "step-pick", "step-nav-drop"])
    parser.add_argument("--area-clear-confirmed", action="store_true", help="Confirm physical workspace is clear before robot motion")
    parser.add_argument("--clear-stop", action="store_true", help="Clear stale /tmp/dora_stop before starting")
    args = parser.parse_args()

    if args.mode == "status":
        cmd_status()
        return
    if not args.area_clear_confirmed:
        raise SystemExit("Refusing live robot motion without --area-clear-confirmed")
    run_live(mode=args.mode, clear_stop=args.clear_stop)


if __name__ == "__main__":
    main()
