#!/usr/bin/env python3
"""bimanual_block_cup_to_drawer_task.py: 5-Stage Bimanual + Mobile Manipulation Skill for Adora Nano.

Mission Pipeline (TidyBot Decoupled Omni-Base + Progressive Multi-Camera Closed-Loop Control):
  1. Stage 1 (`stage_left_arm_pick_table_block` — 左臂连续渐进视觉闭环夹取前方桌面黑色方块):
     - Scans the front wooden table with `Head (2609078)` (illumination-invariant wood segmentation + black-block/3M-sticker
       detection) and maps `(u, v)` to native `rkin.Arm('B')` via `143945`-calibrated `HEAD_TO_NATIVE_B_XY_OFFSET`.
     - Conditionally micro-aligns the holonomic omni-base whenever the block lies outside Left Arm B's comfortable
       zero-strain grasp corridor (`rk_B` sweet spot `(0.238, -0.065) m`), respecting 2D LiDAR front bumper clearance.
     - Pre-opens Left Arm B jaws (`2580`) and executes a **slow, progressive 4-height approach** (`High Hover -0.075 m`
       -> `Mid Hover -0.110 m` -> `Pre-Straddle Guard -0.145 m` -> `Gentle Seat -0.165 m`) along the taught shoulder-high
       joint corridor (`J5_B = 2105`), continuously centering the block via `LeftWrist (2609056)` (+ `Head` fallback) onto
       the ground-truth pinch trajectory `(348,336) -> (376,306) -> (435,312) -> (481,304)` and dynamically micro-adjusting
       the omni-base if the target ever drifts near arm reach limits or fails to clamp cleanly!
  2. Stage 2 (`stage_right_arm_pick_table_cup` — 右臂连续渐进径向视觉闭环夹取桌面纸杯):
     - While Left Arm B holds `black_block` tucked safely on the left shoulder deck, `Head` localizes the standing `paper_cup`
       anywhere on the table (`YOLOv8 cls=41 cup` + white-cup cylinder) and conditionally micro-aligns the omni-base into
       Right Arm A's waist-grasp sweet spot (`rk_A = (0.250, +0.085) m`).
     - Pre-opens Right Arm A jaws (`1950`) and executes a **slow, progressive 3-stage radial approach** (`-5.2 cm` standoff
       -> `-2.4 cm` close check -> gentle waist glide at `z_rk_A = -0.0835 m, pitch = -17 deg`), continuously using
       `RightWrist (2609080)` (+ `Head`) to keep the cup centered in the pinch pocket (`u_cup ~ 484 px`, `left_u >= 370 px`
       completely clear of the `u = 330` fixed left jaw!) and refining radial distance without ever bumping the cup.
  3. Stage 3 (`stage_bimanual_place_block_into_cup` — 左手把黑色方块稳准放入右臂持握的纸杯内):
     - Steps the omni-base `-14 cm` straight back clear of the wooden table.
     - Positions Right Arm A in the taught ultra-stable compact upright receive pose `CUP_RECEIVE_TAUGHT_A = [1551, 1123, 3122, 1944, 2092]`.
     - Glides Left Arm B slowly along the taught collision-free high arc (`> 9 cm` wrist separation) above the open cup mouth,
       verifies & micro-centers the circular white cup mouth via `LeftWrist` (`u_mouth ~ 372, v_mouth ~ 298`) + `Head`,
       gently releases `black_block` inside the held `paper_cup`, folds Left Arm B to `PARK_WATCH_B` (`J5_B = 3132`),
       and rotates Right Arm A smoothly to the compact upright carry pose `CUP_WITH_BLOCK_CARRY_A = [1923, 1123, 3122, 1944, 2092]`.
  4. Stage 4 (`stage_navigate_and_dock_left_cabinet` — A* 路径规划导航并停靠左侧双层抽屉柜):
     - Fuses 2D LiDAR + 3D visual wooden-table polygon into a `5 cm` 2D Occupancy Grid, plans an 8-connected A* path
       around the table while rotating `+90 deg` CCW toward the left wall, visually locks onto the foam-padded 2-drawer
       cabinet (`detect_left_drawer_cabinet_head`), and docks to Left Arm B's drawer-pull sweet spot (`X_handle = 0.406 m`).
  5. Stage 5 (`stage_open_drawer_and_place_cup` — 左臂拉开抽屉 + 右臂把盛有方块的纸杯平稳放入柜内):
     - Stage 5A: Reuses hardware-verified `left_arm_pull_drawer_task.execute_left_arm_clamp_and_pull_drawer` (`14.8 cm`
       wide pull via `Head + LeftWrist` depth fusion, `~12.2 cm` open cavity, Left Arm B folds back to `PARK_WATCH_B`).
     - Stage 5B: Smooth leftward holonomic sidestep (`dy ~ +17.5 cm`) centers the wide-open drawer cavity in front of Right Arm A;
       Right Arm A unfolds high over the `0.255 m` foam-elevated drawer rim (`Z_ch = 0.300 m`), lowers vertically onto the open
       drawer floor (`Z_ch = 0.192 m`, hardware-verified `drawer_cup_task` elevation), releases wide, retracts `-3.5 cm` radially
       before lifting `+10.5 cm` vertically clear of the standing cup, and folds home!
"""
import argparse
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
import agent_checkpoint as agc  # noqa: E402
import analytical_ik as aik  # noqa: E402
import drawer_cup_task as dct  # noqa: E402
import left_arm_pull_drawer_task as lpt  # noqa: E402
import multi_cam_locator as mcl  # noqa: E402
import probe  # noqa: E402
import rkin  # noqa: E402
import table_block_to_cup_task as tbc  # noqa: E402
import verified_table_grasp_handoff as vth  # noqa: E402

SESSION_ROOT = THIS_DIR.parent / "output" / "session"

# ---------------------------------------------------------------------------
# 1. Demonstration-Calibrated Dual-Arm & Multi-Camera Physical Constants (`143945` + `113638`)
# ---------------------------------------------------------------------------
PARK_HOME_A = [1846, 1008, 3122, 2636, 2091]
PARK_WATCH_B = list(lpt.PARK_WATCH_B)  # [2042, 1020, 2915, 2515, 3132]

# Upright camera-hood-on-top horizontal jaw rolls (verified in `143945`: `J5_B = 2105`, `J5_A = 2093`)
J5_B_HORIZONTAL_JAWS = 2105
J5_A_HORIZONTAL_JAWS = 2093

# Smooth shoulder-first unfold bridges & compact holding postures (`20261225-105448` taught, all strictly inside live EEPROM limits!)
TABLE_HIGH_BRIDGE_B = [
    [2060, 1140, 2820, 2540, J5_B_HORIZONTAL_JAWS],
    [2095, 1520, 2550, 2490, J5_B_HORIZONTAL_JAWS],
    [2135, 1800, 2330, 2440, J5_B_HORIZONTAL_JAWS],
]
LEFT_HOLD_BLOCK_B = [2058, 1055, 2900, 2545, J5_B_HORIZONTAL_JAWS]  # `105448/f0174` compact shoulder tuck, J3=2900 <= 2939!

CUP_HIGH_BRIDGE_A = [
    [1840, 1290, 3110, 2260, J5_A_HORIZONTAL_JAWS],  # Retracted shoulder unfold (`r_tip = 0.236 m`, 8+ cm behind cup!)
    [1832, 1580, 3085, 1880, J5_A_HORIZONTAL_JAWS],  # Retracted mid bridge (`r_tip = 0.258 m`, NEVER swings over cup top!)
    [1825, 1865, 3045, 1495, J5_A_HORIZONTAL_JAWS],  # Retracted low-chest level (`r_tip = 0.272 m`, vs old 0.362 m!)
    [1820, 2145, 2995, 1115, J5_A_HORIZONTAL_JAWS],  # Clean behind-cup horizontal entry (`J4=1115 >> 837`, zero top press!)
]

# Taught ultra-stable compact cup-receive & upright cup-carry poses (`20261225-105448` `f0221..f0238`, J3<=3121 safe margin!)
CUP_RECEIVE_TAUGHT_A = [1468, 1150, 3060, 2020, 2092]
CUP_RECEIVE_CENTER_A = [1350, 1165, 3045, 2005, 2092]
# Inward-centered forward upright receive pose (`cup_rkB = [0.279, -0.171, 0.042]`, `rB = 0.327 m`, `154941` real-cup verified!):
#   - Moves the paper cup 4.8 cm inside Left Arm B's stiff reach (`J2_B ~ 1272`, ZERO `r_max` saturation, +5 cm forward authority!)
#   - Places Right Arm A's camera PCB 5.6 cm behind-right of the cup (`hood_uv = (445, 374)` vs `cup_uv = (309, 371)` in `LeftWrist`)!
CUP_RECEIVE_FORWARD_A = [1300, 2140, 2535, 1474, 2092]
CUP_FOLD_UPRIGHT_KFS_A = [
    [1500, 1810, 2710, 1635, 2092],
    [1695, 1455, 2915, 1795, 2092],
    [1886, 1095, 3121, 1955, 2092],
]
CUP_WITH_BLOCK_CARRY_A = [1886, 1095, 3121, 1955, 2092]  # < 1.0 deg dead-vertical cup orientation for Stage 4 navigation!

# High-clearance collision-free Left-Arm handover arc over `CUP_RECEIVE_FORWARD_A` (`+14.5 cm` ABOVE cup rim during J1 swing!):
#   1. First lifts high IN PLACE on the left (`J1 = 2062`, `z_blk = +0.187 m`, +14.5 cm above the +0.042 m cup rim!)
#   2. Then rotates `J1` horizontally at that high +14.5 cm altitude over the cup before lowering vertically (ZERO side contact with cup!)
HANDOVER_HIGH_LEFT_B = [2062, 1035, 2585, 2610, J5_B_HORIZONTAL_JAWS]
HANDOVER_LIFT_ARC_B = [
    HANDOVER_HIGH_LEFT_B,
    [2378, 1035, 2585, 2610, J5_B_HORIZONTAL_JAWS],
    [2456, 1325, 2525, 2492, J5_B_HORIZONTAL_JAWS],
]
HANDOVER_OBS_OVER_CUP_B = [2535, 1620, 2465, 2375, J5_B_HORIZONTAL_JAWS]   # High hover (+5.2 cm above cup rim, pitch=-28 deg)
HANDOVER_DROP_IN_CUP_B = [2548, 1745, 2425, 2315, J5_B_HORIZONTAL_JAWS]    # Centered vertical drop (+2.4 cm, jaws clear of rim!)

# Gripper goals & force-controlled hold configs (calibrated from `143945` + `163514` live clamp data:
#   Empty closed Arm B = 2045..2062 (`load ~ 210`); clamped black block narrow face = 2105..2120 (`load = 450`), wide face = 2170..2320!)
GRIP_OPEN_BLOCK_B = 2760
GRIP_CLOSE_BLOCK_B = 2035
GRIP_RELEASE_BLOCK_B = 2420
GRIP_REST_CLOSED_B = 2085
MIN_HELD_BLOCK_J6_B = 2084  # Safely +22..+39 ticks above empty closed (2045..2062), covers narrow 2.0cm & wide 3.6cm block faces!

BLOCK_GRIP_HOLD_B = {
    "min_goal": GRIP_CLOSE_BLOCK_B,
    "squeeze": 26,
    "relief": 6,
    "torque_cap": 450,
}

GRIP_OPEN_CUP_WAIST_A = 2015
GRIP_PRECLOSE_CUP_AIR_A = 1435   # Air pre-close (~7.4 cm > 6.2 cm cup base) clearing J6_A=1542 unloaded linkage friction bump!
GRIP_CLOSE_CUP_WAIST_A = 1140
GRIP_RELEASE_CUP_IN_DRAWER_A = 1965
GRIP_REST_CLOSED_A = 975
MIN_HELD_CUP_WAIST_J6_A = 980   # Compatible with replacement Right Arm A gripper (no narrow 1240 floor)
MAX_HELD_CUP_WAIST_J6_A = 1720

CUP_GRIP_HOLD_A = {
    "min_goal": 980,
    "squeeze": 4,
    "relief": 3,
    "torque_cap": 145,
}

# True stationary-base & stationary-table Head-camera 3D ray -> `native rkin` rigid jaw-pocket calibration
# (Cross-verified `< 1.0 mm` on `143945` stationary demo AND `< 3.5 mm` against `111337` `LeftWrist` + wheel odometry!):
TABLE_Z_HEAD_M = 0.2100
TABLE_BLOCK_Z_HEAD_M = 0.2280
TABLE_CUP_WAIST_Z_HEAD_M = 0.2520
TABLE_CUP_RIM_Z_HEAD_M = 0.2950
HEAD_TABLE_DEPTH_SLOPE = 1.42
HEAD_TABLE_NEAR_DEPTH_SLOPE = 0.72
HEAD_BLK_X_REF_M = 0.3346
HEAD_CUP_X_REF_M = 0.3101

HEAD_TO_NATIVE_B_XY_OFFSET = np.array([-0.0227, +0.1043], dtype=float)
HEAD_TO_NATIVE_A_XY_OFFSET = np.array([+0.0177, -0.0710], dtype=float)

# Hover-first alignment heights & zero-parallax 3D `LeftWrist` pinch-pocket targets (`143945` `f0128..f0134` + `152902` verified):
#   All horizontal `(X, Y)` micro-adjustments happen strictly IN FREE AIR (`z_rk_B >= -0.128 m`, >= +3.7 cm clear above tabletop!),
#   followed by a pure vertical plunge at locked `(X, Y)` so the jaw tips NEVER scrape across the wooden tabletop!
TABLE_HIGH_HOVER_Z_RK_B = -0.0750    # +9.0 cm above tabletop (high entry / base-shift clearance)
TABLE_MID_HOVER_Z_RK_B = -0.1040     # +6.1 cm above tabletop (`pitch = -67 deg`, primary multi-step hover alignment plane)
TABLE_CLEAR_CHECK_Z_RK_B = -0.1280   # +3.7 cm above tabletop (`pitch = -69 deg`, +1.9 cm above block top, fine free-air check!)
TABLE_PRE_STRADDLE_Z_RK_B = -0.1460  # Pure vertical descent intermediate waypoint (no XY motion!)
TABLE_GRASP_Z_RK_B = -0.1638         # Tabletop gentle vertical seat (`f0134`: -0.1648, +1 mm soft wood kiss margin)

LWRIST_X_INVARIANCE_Z_CH_M = 0.0340  # Verified < 5 mm X-invariance plane across all heights f0128..f0135
LWRIST_CAM_DIST_AT_GRASP_M = 0.0640  # True optical depth from LeftWrist lens to tabletop block pinch center at grasp
LWRIST_GRASP_REF_UV = (481.0, 303.0) # `143945/f0134` dead-center pinch-pocket UV between fixed left jaw (335) & right jaw (605)
LWRIST_HIGH_REF_UV = (384.0, 212.0)
LWRIST_MID_REF_UV = (388.0, 216.0)
LWRIST_PRE_REF_UV = (422.0, 246.0)

# Exact 3D Link-5 jaw-pinch-pocket vector (`8.8 cm` from J4, between fixed left jaw & open right jaw, calibrated from
# `143945/f0134` & cross-verified `< 1.8 mm` on `170448` succeeded grasp and `094520` Phase A free-air hover!):
#   All horizontal `(X, Y)` refinement runs strictly in pure free air at `Z_PINCH_MID_HOVER_RK_B = -0.1440 m` (>4.2 cm physical air gap),
#   followed by a pure vertical plunge (`-0.1440 -> -0.1880 -> -0.2102`) with ZERO tabletop scraping!
V_PINCH_LINK5_B = np.array([-0.0093, -0.0278, +0.0176], dtype=float)
V_HELD_BLOCK_LINK5_B = np.array([-0.0071, -0.0109, +0.0218], dtype=float)  # Closed-jaw held block center (`143945/f0154` < 0.8 mm!)
# Calibrated 3D Link-5 vector of the REAL held `paper_cup` circular mouth center in Right Arm A (`154941/03b-it0` + video verified `< 1.5 mm`!):
#   The 7.2 cm paper cup sits in the outer curved pocket of Right Arm A's white jaws (+5.6 cm clear in front of the `RightWrist` camera PCB!).
V_HELD_CUP_MOUTH_LINK5_A = np.array([-0.0711, -0.0976, +0.0522], dtype=float)
A_BASE_IN_RKB = np.array([0.0, -0.4600, -0.0237], dtype=float)             # Includes `floor_h_A (0.2630) - floor_h_B (0.2867) = -0.0237 m`!
B_BASE_IN_HEAD_3D = np.array([0.0823, 0.3047, 0.2705], dtype=float)        # Exact `rkB -> Head` 3D ray origin (`0.0 px` on `150242/03b-head`!)
Z_PINCH_TABLE_RK_B = -0.2106         # Tabletop optical ray-intersection plane in `rkB` (`143945`: -0.2106, `094520`: -0.2106!)
Z_PINCH_HIGH_HOVER_RK_B = -0.1220    # +8.9 cm above tabletop (safe base-shift clearance)
Z_PINCH_MID_HOVER_RK_B = -0.1440     # +6.7 cm kinematic / +4.3 cm physical free-air hover plane (ZERO wood contact!)
Z_PINCH_CLEAR_CHECK_RK_B = -0.1440   # Kept strictly in pure free air (no low scraping phase)
Z_PINCH_PRE_SEAT_RK_B = -0.1650      # +4.6 cm pure vertical intermediate slice above block top (no XY motion!)
Z_PINCH_GRASP_ABOVE_WOOD_RK_B = -0.1855  # +2.51 cm kinematic / >+1.2 cm energized physical air gap above wood (`-0.2106 m`), ZERO table touch!

# Stage 3 `Head + High-LeftWrist` dual closed-loop 3D cup-mouth handover heights in `rkB`
HANDOVER_CUP_MOUTH_Z_RK_B = -0.0100  # `105448/f0232` reference rim plane
HANDOVER_LIVE_MOUTH_Z_RK_B = +0.0280 # Live cup rim elevation in `rkB` at `CUP_RECEIVE_FORWARD_A` (`x_ch = 0.294 m`)
HANDOVER_HOVER_BLK_Z_RK_B = 0.1240   # +9.6 cm HIGH pure air clearance above live cup rim (`185 px` Head separation, zero occlusion!)
HANDOVER_DROP_BLK_Z_RK_B = 0.0920    # +6.4 cm HIGH centered release (+6.8 cm white jaw clearance above cup rim, ZERO rim touch!)

# Progressive 3-stage `native rkin.Arm('A')` solid bottom-base paper-cup trajectory (`20261225-105448` `f0195` taught `-0.0861 m` torque-off:
#   clamps right around the solid bottom disk of the paper cup ~6 mm clear above the wood with +2.5 cm deep pocket embrace!):
TABLE_CUP_STD1_Z_RK_A = +0.0080      # -4.2 cm radial standoff (~6.5 cm physical clearance above table, `pitch=-8.0 deg`)
TABLE_CUP_STD2_Z_RK_A = -0.0550      # -1.8 cm close free-air check (~1.8 cm physical clearance above table, `pitch=-2.2 deg`)
TABLE_CUP_WAIST_Z_RK_A = -0.0710     # Energized solid bottom base of paper cup (~6 mm physical jaw clearance above wood, `J4_A ~ 1230..1495 >> 837`!)
TABLE_CUP_LIFT_Z_RK_A = +0.0320      # +10.3 cm vertical lift keeping cup dead-upright (`pitch=-2.0 deg`)
TABLE_CUP_STD1_PITCH_DEG = -8.0
TABLE_CUP_STD2_PITCH_DEG = -2.2
TABLE_CUP_WAIST_PITCH_DEG = -2.2
RWRIST_CUP_PINCH_U_REF = 478.0
RWRIST_CUP_FIXED_LEFT_JAW_U = 325.0
RWRIST_CUP_STD1_WIDTH_REF_PX = 205.0
RWRIST_CUP_STD2_WIDTH_REF_PX = 275.0
RWRIST_CUP_GRASP_WIDTH_REF_PX = 385.0  # Unclipped 7.2 cm cup waist width at jaw contact (`104708` + `094520` verified!)

# Zero-strain, ample-room grasp sweet spots in local `rkin` coordinates (ensuring >= 4.2 cm radial unfolding room behind near-edge items!)
LEFT_BLOCK_RK_X_WINDOW = (0.222, 0.264)
LEFT_BLOCK_RK_Y_WINDOW = (-0.095, -0.010)
LEFT_BLOCK_RK_R_WINDOW = (0.226, 0.274)
LEFT_BLOCK_RK_TARGET_XY = (0.238, -0.050)

RIGHT_CUP_RK_X_WINDOW = (0.252, 0.284)
RIGHT_CUP_RK_Y_WINDOW = (0.020, 0.105)
RIGHT_CUP_RK_R_WINDOW = (0.262, 0.296)
RIGHT_CUP_RK_TARGET_XY = (0.262, 0.068)

# Foam-elevated 2-layer left drawer cabinet geometry (`113638` + `drawer_cup_task` verified in native `rkin.Arm('A')`)
CABINET_DOCK_HANDLE_X_M = lpt.SWEET_SPOT_HANDLE_X_M  # 0.3800 m
CABINET_DOCK_HANDLE_Y_M = lpt.SWEET_SPOT_HANDLE_Y_M  # 0.1740 m -> places handle middle straight ahead of Left Arm B shoulder (`J1_B ~ 2042`)!
OPEN_DRAWER_SAFE_OVER_Z_CH_A = 0.352   # High over `0.255 m` open drawer wall after `0.378 m` above-roof J1 swing!
OPEN_DRAWER_PLACE_Z_CH_A = 0.232       # Live-verified `111818` centered release (`0.352 -> 0.312 -> 0.278 -> 0.232 m`): clears front wall & seats cup dead-upright!


# ---------------------------------------------------------------------------
# 2. Native Smooth 5-DoF Pose-Constrained IK (`rkin.Arm("A")` & `rkin.Arm("B")`) & Wrist Differential Jacobians
# ---------------------------------------------------------------------------
def solve_arm_pose_ik(arm_side, goal_xyz_arm, pitch_deg=-60.0, j5_ticks=None, seed_pos5=None, allow_pitch_relax=True, max_err_mm=7.5):
    """5-DoF pose-constrained damped Gauss-Newton IK in native `rkin.Arm('A')` or `rkin.Arm('B')` coordinates,
    strictly respecting each arm's live hardware EEPROM limits (`ARM_A_EEPROM_LIMITS` / `ARM_B_EEPROM_LIMITS`).
    """
    if arm_side == "A":
        arm = aik.get_arm_a()
        lims = dct.ARM_A_EEPROM_LIMITS
        default_j5 = J5_A_HORIZONTAL_JAWS
    elif arm_side == "B":
        arm = lpt.get_arm_b_native()
        lims = dct.ARM_B_EEPROM_LIMITS
        default_j5 = J5_B_HORIZONTAL_JAWS
    else:
        raise ValueError(f"Invalid arm_side: {arm_side!r}")

    goal = np.asarray(goal_xyz_arm, dtype=float)
    r_xy = math.hypot(float(goal[0]), float(goal[1]))
    # Pitch-aware 3D spherical workspace clamp: preserves `0.335 m` at steep `-70 deg` tabletop pitch while
    # unlocking full `0.379 m` horizontal arm extension (`+6.0 cm` deeper reach!) at `-7.5..0 deg` open-drawer placement!
    r_arm_span = 0.312 + 0.068 * max(0.0, math.cos(math.radians(float(pitch_deg))))
    r_max_z = min(r_arm_span - 0.004, math.sqrt(max(0.036, r_arm_span * r_arm_span - float(goal[2]) * float(goal[2]))))
    if r_xy > r_max_z:
        sc = r_max_z / r_xy
        goal = np.array([goal[0] * sc, goal[1] * sc, goal[2]], dtype=float)
    elif r_xy < 0.182:
        sc = 0.182 / max(r_xy, 1e-4)
        goal = np.array([goal[0] * sc, goal[1] * sc, goal[2]], dtype=float)

    dx = float(goal[0]) - 0.0388353
    dy = float(goal[1])
    q1_init = -math.atan2(dy, max(0.04, dx))
    j1_est = int(round(arm.mid["1"] + (q1_init - arm.delta[0]) / rkin.TICK))
    lo1, hi1 = lims[1]
    j1_est = max(lo1 + 14, min(hi1 - 14, j1_est))

    lo5, hi5 = lims[5]
    j5_use = max(lo5 + 14, min(hi5 - 14, int(round(default_j5 if j5_ticks is None else j5_ticks))))

    pitches = [float(pitch_deg)]
    if allow_pitch_relax:
        for dp in (5.0, -5.0, 10.0, -10.0, 16.0, -16.0, 24.0):
            cand = max(-89.0, min(25.0, float(pitch_deg) + dp))
            if all(abs(cand - c) > 2.0 for c in pitches):
                pitches.append(cand)

    def _fk_jaw_and_pitch(q5_rad):
        p, R = rkin.CHAIN.forward(q5_rad)
        jaw = p + R @ rkin.G_TCP
        fdir = R @ np.array([0.0, 0.0, 1.0], dtype=float)
        pit = math.atan2(float(fdir[2]), max(math.hypot(float(fdir[0]), float(fdir[1])), 1e-9))
        return jaw, pit

    best_sol = None
    best_cost = 1e9
    for p_idx, p_deg in enumerate(pitches):
        p_goal = math.radians(p_deg)
        w_p = 0.16 if p_idx == 0 else 0.105
        seeds = []
        if seed_pos5 is not None:
            sd = {str(i): int(seed_pos5[i - 1]) for i in range(1, 5)}
            sd["1"] = j1_est
            sd["5"] = j5_use
            seeds.append(sd)
        seeds.append({"1": j1_est, "2": 2350, "3": 2080, "4": 2350, "5": j5_use})
        seeds.append({"1": j1_est, "2": 1720, "3": 2680, "4": 2050, "5": j5_use})

        for s_raw in seeds:
            q = arm.q(s_raw) + arm.delta
            for _ in range(36):
                jaw, pit = _fk_jaw_and_pitch(q)
                e_pos = goal - jaw
                e_pit = (p_goal - pit) * w_p
                if float(np.linalg.norm(e_pos)) < 2.5e-4 and abs(p_goal - pit) < math.radians(1.2):
                    break
                err4 = np.array([e_pos[0], e_pos[1], e_pos[2], e_pit], dtype=float)
                J = np.zeros((4, 4), dtype=float)
                h = 1e-4
                for j in range(4):
                    dq = q.copy()
                    dq[j] += h
                    jh, ph = _fk_jaw_and_pitch(dq)
                    J[:3, j] = (jh - jaw) / h
                    J[3, j] = ((ph - pit) / h) * w_p
                Wt = np.diag([1.0, 1.4, 1.0, 0.8])
                dq4 = np.linalg.solve(J.T @ J + 0.008 * Wt, J.T @ err4)
                mx = float(np.abs(dq4).max())
                if mx > 0.12:
                    dq4 *= 0.12 / mx
                q[:4] += dq4
                r_tmp = arm.raw(q - arm.delta)
                for ki, ks in enumerate("1234"):
                    lo, hi = lims[ki + 1]
                    rc = min(max(r_tmp[ks], lo + 10), hi - 10)
                    if rc != r_tmp[ks]:
                        q[ki] = (rc - arm.mid[ks]) * rkin.TICK + arm.delta[ki]

            r_out = arm.raw(q - arm.delta)
            pos5 = [int(min(max(r_out[str(i)], lims[i][0] + 10), lims[i][1] - 10)) for i in range(1, 5)] + [j5_use]
            chk = {str(i): pos5[i - 1] for i in range(1, 6)}
            j_fin = arm.jaw(chk)
            p_fin = aik.jaw_pitch_deg(arm, chk)
            err_mm = float(np.linalg.norm(j_fin - goal) * 1000.0)
            pit_err = abs(p_fin - float(pitch_deg))
            cant = max(0.0, (pos5[1] - 2820.0) * 0.008) + max(0.0, (1750.0 - pos5[2]) * 0.006)
            cost = err_mm + 0.18 * pit_err + cant
            if cost < best_cost:
                best_cost = cost
                best_sol = (pos5, round(err_mm, 2), round(p_fin, 1))
            if err_mm <= 1.6 and pit_err <= 4.5:
                dct.validate_arm_waypoints([pos5], arm_side=arm_side, margin=8, max_step_ticks=9999)
                return pos5, round(err_mm, 2), round(p_fin, 1)

    if best_sol is None or float(best_sol[1]) > float(max_err_mm):
        raise ValueError(f"Arm {arm_side} IK residual {best_sol[1] if best_sol else 'inf'} mm > {max_err_mm} mm at {goal_xyz_arm}")
    dct.validate_arm_waypoints([best_sol[0]], arm_side=arm_side, margin=8, max_step_ticks=9999)
    return best_sol


def solve_arm_pose_ik_chassis(arm_side, goal_xyz_chassis, pitch_deg=-60.0, j5_ticks=None, seed_pos5=None, allow_pitch_relax=True):
    base = mcl.A_IN_CHASSIS if arm_side == "A" else mcl.B_IN_CHASSIS
    rk = np.asarray(goal_xyz_chassis, dtype=float) - base
    return solve_arm_pose_ik(arm_side, rk, pitch_deg=pitch_deg, j5_ticks=j5_ticks, seed_pos5=seed_pos5, allow_pitch_relax=allow_pitch_relax)


def native_jaw_and_finger_dir_in_chassis(arm_side, pos5):
    arm = aik.get_arm_a() if arm_side == "A" else lpt.get_arm_b_native()
    base = mcl.A_IN_CHASSIS if arm_side == "A" else mcl.B_IN_CHASSIS
    raw = {str(i): int(pos5[i - 1]) for i in range(1, 6)}
    _, R_fk = arm.fk(raw)
    jaw_ch = base + arm.jaw(raw)
    fdir = R_fk @ np.array([0.0, 0.0, 1.0], dtype=float)
    return jaw_ch, fdir


def pinch_pocket_fk_b(pos5):
    """Exact 3D coordinates in `rkB` of Left Arm B's actual white jaw clamping pocket (`8.8 cm` from J4)."""
    arm_b = lpt.get_arm_b_native()
    p_fk, R_fk = arm_b.fk({str(i): int(pos5[i - 1]) for i in range(1, 6)})
    return p_fk + R_fk @ V_PINCH_LINK5_B


def held_block_fk_b(pos5):
    """Exact 3D coordinates in `rkB` of the closed-jaw held `black_block` center (`143945/f0154` < 0.8 mm verified)."""
    arm_b = lpt.get_arm_b_native()
    p_fk, R_fk = arm_b.fk({str(i): int(pos5[i - 1]) for i in range(1, 6)})
    return p_fk + R_fk @ V_HELD_BLOCK_LINK5_B


def held_cup_mouth_rk_b_fk(pos5_a):
    """Exact 3D coordinates in `rkB` of Right Arm A's bottom-grasped `paper_cup` circular mouth (`150242/03b` < 3.7 mm verified!)."""
    arm_a = aik.get_arm_a()
    p_a, R_a = arm_a.fk({str(i): int(pos5_a[i - 1]) for i in range(1, 6)})
    return A_BASE_IN_RKB + p_a + R_a @ V_HELD_CUP_MOUTH_LINK5_A


def _solve_link5_point_ik_b(goal_xyz, v_link5_vec, pitch_deg=-70.0, j5_ticks=None, seed_pos5=None, max_err_mm=9.5):
    """Direct single-pass 5-DoF Gauss-Newton IK on arbitrary Link-5 point `p + R @ v_link5_vec` (~15 ms vs old 2,900 ms nested IK!)."""
    arm_b = lpt.get_arm_b_native()
    lims = dct.ARM_B_EEPROM_LIMITS
    v_l5 = np.asarray(v_link5_vec, dtype=float)
    goal_p = np.asarray(goal_xyz, dtype=float).copy()
    r_horiz_cap = 0.307 + 0.084 * math.cos(math.radians(float(pitch_deg)))
    r_max_p = min(r_horiz_cap, math.sqrt(max(0.04, 0.392 * 0.392 - float(goal_p[2]) * float(goal_p[2]))))
    rp = math.hypot(float(goal_p[0]), float(goal_p[1]))
    if rp > r_max_p:
        goal_p[:2] *= r_max_p / rp
    elif rp < 0.195:
        goal_p[:2] *= 0.195 / max(rp, 1e-4)

    dx = float(goal_p[0]) - 0.0388353
    dy = float(goal_p[1])
    q1_init = -math.atan2(dy, max(0.04, dx))
    lo1, hi1 = lims[1]
    j1_est = max(lo1 + 14, min(hi1 - 14, int(round(arm_b.mid["1"] + (q1_init - arm_b.delta[0]) / rkin.TICK))))
    lo5, hi5 = lims[5]
    j5_use = max(lo5 + 14, min(hi5 - 14, int(round(J5_B_HORIZONTAL_JAWS if j5_ticks is None else j5_ticks))))

    def _fk_pt_and_pitch(q5_rad):
        p, R = rkin.CHAIN.forward(q5_rad)
        pt = p + R @ v_l5
        fdir = R @ np.array([0.0, 0.0, 1.0], dtype=float)
        pit = math.atan2(float(fdir[2]), max(math.hypot(float(fdir[0]), float(fdir[1])), 1e-9))
        return pt, pit

    pitches = [float(pitch_deg)]
    for dp in (5.0, -5.0, 11.0, -11.0, 18.0):
        cand = max(-89.0, min(25.0, float(pitch_deg) + dp))
        if all(abs(cand - c) > 2.0 for c in pitches):
            pitches.append(cand)

    best_sol = None
    best_cost = 1e9
    for p_idx, p_deg in enumerate(pitches):
        p_goal = math.radians(p_deg)
        w_p = 0.16 if p_idx == 0 else 0.105
        seeds = []
        if seed_pos5 is not None:
            sd = {str(i): int(seed_pos5[i - 1]) for i in range(1, 5)}
            sd["1"] = j1_est
            sd["5"] = j5_use
            seeds.append(sd)
        seeds.append({"1": j1_est, "2": 2380, "3": 2020, "4": 2420, "5": j5_use})
        seeds.append({"1": j1_est, "2": 1720, "3": 2650, "4": 2100, "5": j5_use})

        for s_raw in seeds:
            q = arm_b.q(s_raw) + arm_b.delta
            for _ in range(24):
                pt, pit = _fk_pt_and_pitch(q)
                e_pos = goal_p - pt
                e_pit = (p_goal - pit) * w_p
                if float(np.linalg.norm(e_pos)) < 2.5e-4 and abs(p_goal - pit) < math.radians(1.2):
                    break
                err4 = np.array([e_pos[0], e_pos[1], e_pos[2], e_pit], dtype=float)
                J = np.zeros((4, 4), dtype=float)
                h = 1e-4
                for j in range(4):
                    dq = q.copy()
                    dq[j] += h
                    pth, ph = _fk_pt_and_pitch(dq)
                    J[:3, j] = (pth - pt) / h
                    J[3, j] = ((ph - pit) / h) * w_p
                Wt = np.diag([1.0, 1.4, 1.0, 0.8])
                dq4 = np.linalg.solve(J.T @ J + 0.008 * Wt, J.T @ err4)
                mx = float(np.abs(dq4).max())
                if mx > 0.13:
                    dq4 *= 0.13 / mx
                q[:4] += dq4
                r_tmp = arm_b.raw(q - arm_b.delta)
                for ki, ks in enumerate("1234"):
                    lo, hi = lims[ki + 1]
                    rc = min(max(r_tmp[ks], lo + 10), hi - 10)
                    if rc != r_tmp[ks]:
                        q[ki] = (rc - arm_b.mid[ks]) * rkin.TICK + arm_b.delta[ki]

            r_out = arm_b.raw(q - arm_b.delta)
            pos5 = [int(min(max(r_out[str(i)], lims[i][0] + 10), lims[i][1] - 10)) for i in range(1, 5)] + [j5_use]
            chk = {str(i): pos5[i - 1] for i in range(1, 6)}
            p_fk, R_fk = arm_b.fk(chk)
            pt_fin = p_fk + R_fk @ v_l5
            p_fin = aik.jaw_pitch_deg(arm_b, chk)
            err_mm = float(np.linalg.norm(pt_fin - goal_p) * 1000.0)
            pit_err = abs(p_fin - float(pitch_deg))
            cost = err_mm + 0.18 * pit_err
            if cost < best_cost:
                best_cost = cost
                best_sol = (pos5, round(err_mm, 2), round(p_fin, 1))
            if err_mm <= 1.8 and pit_err <= 4.5:
                dct.validate_arm_waypoints([pos5], arm_side="B", margin=8, max_step_ticks=9999)
                return pos5, round(err_mm, 2), round(p_fin, 1)

    if best_sol is None or float(best_sol[1]) > float(max_err_mm):
        raise ValueError(f"Arm B Link-5 IK residual {best_sol[1] if best_sol else 'inf'} mm > {max_err_mm} mm at {goal_xyz}")
    dct.validate_arm_waypoints([best_sol[0]], arm_side="B", margin=8, max_step_ticks=9999)
    return best_sol


def solve_pinch_pocket_ik_b(goal_pinch_xyz, pitch_deg=-70.0, j5_ticks=None, seed_pos5=None):
    """Solve 5-DoF Left Arm B IK so that the TRUE 8.8 cm open-jaw pinch pocket (`pinch_pocket_fk_b`) lands on `goal_pinch_xyz`."""
    return _solve_link5_point_ik_b(goal_pinch_xyz, V_PINCH_LINK5_B, pitch_deg=pitch_deg, j5_ticks=j5_ticks, seed_pos5=seed_pos5)


def solve_held_block_ik_b(goal_blk_xyz, pitch_deg=-28.0, j5_ticks=None, seed_pos5=None):
    """Solve 5-DoF Left Arm B IK so that the closed-jaw held `black_block` (`held_block_fk_b`) lands directly over `goal_blk_xyz`."""
    return _solve_link5_point_ik_b(goal_blk_xyz, V_HELD_BLOCK_LINK5_B, pitch_deg=pitch_deg, j5_ticks=j5_ticks, seed_pos5=seed_pos5)


def compute_lwrist_cup_mouth_step_b(cur_b5, det_uv, z_mouth_rk_b=HANDOVER_CUP_MOUTH_Z_RK_B, gain=0.82, max_step_m=0.042):
    """Zero-parallax 3D pinhole Eye-in-Hand alignment of Left Arm B's held `black_block` (`held_block_fk_b`) directly over
    the circular white cup mouth at elevation `z_mouth_rk_b` (`0.7 mm` accuracy on `143945/f0154`, exact `-2.9 cm` shift on `094520/03b`!).
    """
    p_cur = held_block_fk_b(cur_b5)
    oc_ch, Rc_cur = lpt.lwrist_cam_pose_in_chassis_native_b(cur_b5)
    oc_rk = oc_ch - mcl.B_IN_CHASSIS
    fx = float(aik.RWRIST_INTR_640["fx"])
    fy = float(aik.RWRIST_INTR_640["fy"])
    cx = float(aik.RWRIST_INTR_640["cx"])
    cy = float(aik.RWRIST_INTR_640["cy"])

    pt_under = np.array([float(p_cur[0]), float(p_cur[1]), float(z_mouth_rk_b)], dtype=float)
    v_u = pt_under - oc_rk
    zc_u = max(0.035, float(v_u @ Rc_cur[:, 2]))
    u_target = cx + fx * (float(v_u @ Rc_cur[:, 0]) / zc_u)
    v_target = cy + fy * (float(v_u @ Rc_cur[:, 1]) / zc_u)

    d_rk = Rc_cur @ np.array([(float(det_uv[0]) - cx) / fx, (float(det_uv[1]) - cy) / fy, 1.0], dtype=float)
    s = (float(z_mouth_rk_b) - float(oc_rk[2])) / min(-0.15, float(d_rk[2]))
    pt_mouth = oc_rk + s * d_rk

    dx_raw = float(pt_mouth[0] - p_cur[0])
    dy_raw = float(pt_mouth[1] - p_cur[1])
    err_px = math.hypot(float(det_uv[0]) - float(u_target), float(det_uv[1]) - float(v_target))

    d_xy = float(gain) * np.array([dx_raw, dy_raw], dtype=float)
    nrm = float(np.linalg.norm(d_xy))
    if nrm > float(max_step_m):
        d_xy = d_xy * (float(max_step_m) / nrm)
    return (
        float(d_xy[0]),
        float(d_xy[1]),
        [round(float(u_target), 1), round(float(v_target), 1)],
        round(err_px, 1),
        [round(dx_raw, 4), round(dy_raw, 4)],
    )


def jaw36_xy_to_pinch_xy_b(x_jaw, y_jaw):
    q_ref, _, _ = solve_arm_pose_ik("B", [float(x_jaw), float(y_jaw), TABLE_GRASP_Z_RK_B], pitch_deg=-70.0)
    p_ref = pinch_pocket_fk_b(q_ref)
    return float(p_ref[0]), float(p_ref[1])


def pinch_xy_to_jaw36_xy_b(px, py):
    arm_b = lpt.get_arm_b_native()
    q_ref, _, _ = solve_pinch_pocket_ik_b([float(px), float(py), Z_PINCH_TABLE_RK_B], pitch_deg=-70.0)
    j_ref = arm_b.jaw({str(i): q_ref[i - 1] for i in range(1, 6)})
    return float(j_ref[0]), float(j_ref[1])


def compute_lwrist_hover_pinch_step_b(cur_b5, det_uv, gain=0.82, max_step_m=0.042):
    """Exact 3D pinhole + Link-5 pinch-pocket Eye-in-Hand solver for Left Arm B (`0.4 px / 0.1 mm` on `143945/f0134`,
    `1.8 mm` on `170448`, and eliminates the `+2.5 cm` forward overshoot diagnosed in `091516`):
      1. Projects the tabletop point `[p_cur_x, p_cur_y, Z_PINCH_TABLE_RK_B]` directly vertically below the live encoder
         8.8 cm pinch pocket `p_cur = pinch_pocket_fk_b(cur_b5)` into `LeftWrist` to get exact zero-parallax `(u_target, v_target)`.
      2. Intersects the detected block ray `det_uv` with `z = Z_PINCH_TABLE_RK_B` to measure true 3D tabletop error `raw_err` in meters!
    """
    p_cur = pinch_pocket_fk_b(cur_b5)
    oc_ch, Rc_cur = lpt.lwrist_cam_pose_in_chassis_native_b(cur_b5)
    oc_rk = oc_ch - mcl.B_IN_CHASSIS
    fx = float(aik.RWRIST_INTR_640["fx"])
    fy = float(aik.RWRIST_INTR_640["fy"])
    cx = float(aik.RWRIST_INTR_640["cx"])
    cy = float(aik.RWRIST_INTR_640["cy"])

    pt_under = np.array([float(p_cur[0]), float(p_cur[1]), Z_PINCH_TABLE_RK_B], dtype=float)
    v_u = pt_under - oc_rk
    zc_u = max(0.035, float(v_u @ Rc_cur[:, 2]))
    u_target = cx + fx * (float(v_u @ Rc_cur[:, 0]) / zc_u)
    v_target = cy + fy * (float(v_u @ Rc_cur[:, 1]) / zc_u)

    d_rk = Rc_cur @ np.array([(float(det_uv[0]) - cx) / fx, (float(det_uv[1]) - cy) / fy, 1.0], dtype=float)
    s = (Z_PINCH_TABLE_RK_B - float(oc_rk[2])) / min(-0.15, float(d_rk[2]))
    pt_blk = oc_rk + s * d_rk

    dx_raw = float(pt_blk[0] - p_cur[0])
    dy_raw = float(pt_blk[1] - p_cur[1])
    err_px = math.hypot(float(det_uv[0]) - float(u_target), float(det_uv[1]) - float(v_target))

    d_xy = float(gain) * np.array([dx_raw, dy_raw], dtype=float)
    nrm = float(np.linalg.norm(d_xy))
    if nrm > float(max_step_m):
        d_xy = d_xy * (float(max_step_m) / nrm)
    return (
        float(d_xy[0]),
        float(d_xy[1]),
        [round(float(u_target), 1), round(float(v_target), 1)],
        round(err_px, 1),
        [round(dx_raw, 4), round(dy_raw, 4)],
    )


def fuse_head_and_lwrist_block_depth_b(head_uv, head_gimbal, cur_b5, lw_uv):
    """Triangulate `Head (2609078)` ray and `LeftWrist (2609056)` ray (accounting for the +0.228 m floor-to-deck Z reference
    between `HEAD_CAM_POS_CHASSIS` and `B_IN_CHASSIS`) to measure true 3D object depth & table elevation without fixed-height bias!
    """
    if head_uv is None or head_gimbal is None or lw_uv is None:
        return None
    oh, dh = aik.head_uv_to_chassis_ray(float(head_uv[0]), float(head_uv[1]), int(head_gimbal[0]), int(head_gimbal[1]))
    ow, dw = lpt.lwrist_uv_to_chassis_ray_native_b(float(lw_uv[0]), float(lw_uv[1]), cur_b5)
    ow_floor = ow + np.array([0.0, 0.0, 0.228], dtype=float)
    d1 = dh / max(float(np.linalg.norm(dh)), 1e-9)
    d2 = dw / max(float(np.linalg.norm(dw)), 1e-9)
    w0 = oh - ow_floor
    b = float(np.dot(d1, d2))
    denom = 1.0 - b * b
    if denom < 1e-4:
        return None
    d = float(np.dot(d1, w0))
    e = float(np.dot(d2, w0))
    s1 = (b * e - d) / denom
    s2 = (e - b * d) / denom
    if not (0.15 <= s1 <= 1.50 and 0.03 <= s2 <= 0.65):
        return None
    p1 = oh + s1 * d1
    p2 = ow_floor + s2 * d2
    skew = float(np.linalg.norm(p1 - p2))
    if skew > 0.085:
        return None
    mid = 0.45 * p1 + 0.55 * p2
    z_eff = max(0.185, min(0.275, float(mid[2])))
    p_hd_z = tbc.intersect_z_plane(oh, dh, z_eff, max_dist_m=1.4)
    if p_hd_z is None:
        return None
    rk_bx, rk_by = head_block_xy_to_arm_b_rkin(p_hd_z[:2])
    return {
        "stereo_xyz_head_frame_m": [round(float(mid[0]), 4), round(float(mid[1]), 4), round(z_eff, 4)],
        "skew_m": round(skew, 4),
        "rkin_b_xy_m": [round(rk_bx, 4), round(rk_by, 4)],
    }


def verify_held_block_in_lwrist_and_encoder(lw_rgb, g_close_pos, g_after_lift, close_load):
    """Dual Encoder + `LeftWrist` Visual Grasp Verification at lifted mid-air pose (`z_rk_B = -0.082 m`):
    Prevents ever opening the jaws and dropping a successfully grasped block (like `163514` `try0` where `g_close=2120,
    load=450` compressed 3M foam tape to `g_after=2105` vs empty closed `2050..2061`!).
    """
    visual_dark_ratio = 0.0
    visual_in_jaws = False
    if lw_rgb is not None and lw_rgb.ndim == 3:
        H, W = lw_rgb.shape[:2]
        gray = cv2.cvtColor(lw_rgb, cv2.COLOR_RGB2GRAY)
        y0, y1 = int(H * 0.48), int(H * 0.93)
        x0, x1 = int(W * 0.53), int(W * 0.84)
        roi = gray[y0:y1, x0:x1]
        if roi.size > 100:
            visual_dark_ratio = float((roi < 82).mean())
            visual_in_jaws = visual_dark_ratio >= 0.085

    enc_definite = int(g_after_lift) >= MIN_HELD_BLOCK_J6_B
    enc_with_stall_or_vis = (int(g_after_lift) >= 2073) and (
        visual_in_jaws or (int(g_close_pos) >= 2098 and abs(int(close_load)) >= 320)
    )
    held = bool(enc_definite or enc_with_stall_or_vis)
    return {
        "held": held,
        "g_close_pos": int(g_close_pos),
        "g_after_lift": int(g_after_lift),
        "close_load": int(close_load),
        "lwrist_pinch_dark_ratio": round(visual_dark_ratio, 4),
        "lwrist_visual_in_jaws": visual_in_jaws,
    }


def compute_lwrist_xy_step_native_b(cur_b5, det_uv, ref_uv, z_cam_est=0.11, gain=0.72, max_step_m=0.035):
    """Exact differential Eye-in-Hand XY step `(dx_rk_b, dy_rk_b)` in native `rkin.Arm('B')` coordinates."""
    arm_b = lpt.get_arm_b_native()
    raw = {str(i): int(cur_b5[i - 1]) for i in range(1, 6)}
    _, R_fk = arm_b.fk(raw)
    Rc = R_fk @ aik.RWRIST_RX_CENTERED
    du = float(det_uv[0]) - float(ref_uv[0])
    dv = float(det_uv[1]) - float(ref_uv[1])
    err_px = math.hypot(du, dv)
    scale = float(gain) * (float(z_cam_est) / 396.0)
    d_xy = scale * (du * Rc[:2, 0] + dv * Rc[:2, 1])
    nrm = float(np.linalg.norm(d_xy))
    if nrm > float(max_step_m):
        d_xy = d_xy * (float(max_step_m) / nrm)
    return float(d_xy[0]), float(d_xy[1]), round(err_px, 1)


def compute_arm_b_block_j5_ticks(x_arm_b, y_arm_b, axis_yaw_rad, aspect_ratio=1.0):
    """Keep Left Arm B's wrist camera hood upright at `J5_B_HORIZONTAL_JAWS (2105)` (`+-8 deg` max),
    only applying gentle wrist roll alignment when a block silhouette is genuinely elongated (`>= 2.25`).
    """
    if axis_yaw_rad is None or float(aspect_ratio) < 2.25:
        return J5_B_HORIZONTAL_JAWS
    arm_yaw = math.atan2(float(y_arm_b), float(x_arm_b) - 0.0388353)
    rel = math.atan2(math.sin(float(axis_yaw_rad) - arm_yaw), math.cos(float(axis_yaw_rad) - arm_yaw))
    while rel > 0.25 * math.pi:
        rel -= 0.5 * math.pi
    while rel < -0.25 * math.pi:
        rel += 0.5 * math.pi
    j5 = int(round(J5_B_HORIZONTAL_JAWS - rel / rkin.TICK))
    return max(2015, min(2195, j5))


def head_block_xy_to_arm_b_rkin(head_blk_xy):
    raw_x = float(head_blk_xy[0])
    slope = HEAD_TABLE_NEAR_DEPTH_SLOPE if raw_x < HEAD_BLK_X_REF_M else HEAD_TABLE_DEPTH_SLOPE
    hx = HEAD_BLK_X_REF_M + slope * (raw_x - HEAD_BLK_X_REF_M)
    hy = float(head_blk_xy[1])
    jaw_ch_xy = np.array([hx, hy], dtype=float) + HEAD_TO_NATIVE_B_XY_OFFSET
    rk_xy = jaw_ch_xy - mcl.B_IN_CHASSIS[:2]
    return float(rk_xy[0]), float(rk_xy[1])


def head_cup_xy_to_arm_a_rkin(head_cup_xy):
    raw_x = float(head_cup_xy[0])
    slope = HEAD_TABLE_NEAR_DEPTH_SLOPE if raw_x < HEAD_CUP_X_REF_M else HEAD_TABLE_DEPTH_SLOPE
    hx = HEAD_CUP_X_REF_M + slope * (raw_x - HEAD_CUP_X_REF_M)
    hy = float(head_cup_xy[1])
    jaw_ch_xy = np.array([hx, hy], dtype=float) + HEAD_TO_NATIVE_A_XY_OFFSET
    rk_xy = jaw_ch_xy - mcl.A_IN_CHASSIS[:2]
    return float(rk_xy[0]), float(rk_xy[1])


def move_arm_checked(sess, arm_side, keyframes5, cruise_speed=110, tol=20, grip_cap=360, grip_hold=None, contact_guard=False, thresh=230, max_step=165):
    """Move Arm A or Arm B smoothly & gently along EEPROM-validated dense joint waypoints."""
    st = sess.call({"op": "state", "with_lidar": False})
    cur5 = st["arm_a_pos6"][:5] if arm_side == "A" else st["arm_b_pos6"][:5]
    lims = dct.ARM_A_EEPROM_LIMITS if arm_side == "A" else dct.ARM_B_EEPROM_LIMITS
    c_clamped = [max(lims[i + 1][0] + 8, min(lims[i + 1][1] - 8, int(cur5[i]))) for i in range(5)]
    kfs_use = list(keyframes5)
    if max(abs(int(cur5[i]) - c_clamped[i]) for i in range(5)) > 12:
        kfs_use = [c_clamped] + kfs_use
    dense = dct.build_dense_joint_wps(c_clamped, kfs_use, arm_side=arm_side, max_step=max_step)
    dct.validate_arm_waypoints(dense, arm_side=arm_side, margin=8, max_step_ticks=260, start_pos5=c_clamped)
    req = {
        "op": "move_smooth",
        "arm": arm_side,
        "wps": dense,
        "cruise_speed": int(cruise_speed),
        "acc": 6,
        "tol": int(tol),
        "grip_cap": int(grip_cap),
    }
    if grip_hold is not None:
        req["grip_hold"] = grip_hold
    if contact_guard:
        req["contact_guard"] = True
        req["thresh"] = int(thresh)
    return sess.call(req)


# ---------------------------------------------------------------------------
# 3. Multi-Camera Scene Perception: Wooden Table, Black Block, Paper Cup & Held Cup Mouth
# ---------------------------------------------------------------------------
def detect_table_and_black_block_head_cal(rgb640, gimbal_pan, gimbal_tilt):
    """Illumination-invariant wooden tabletop + `black_block` (+ white 3M sticker) segmentation in Head RGB."""
    if rgb640 is None:
        return {"table_found": False, "block_found": False}
    H, W = rgb640.shape[:2]
    hsv = cv2.cvtColor(rgb640, cv2.COLOR_RGB2HSV)
    gray = cv2.cvtColor(rgb640, cv2.COLOR_RGB2GRAY)
    r_i = rgb640[:, :, 0].astype(np.int16)
    g_i = rgb640[:, :, 1].astype(np.int16)
    b_i = rgb640[:, :, 2].astype(np.int16)

    wall_v = int(H * 0.34)
    dark_band = (gray[int(H * 0.14) : int(H * 0.56), int(W * 0.20) : int(W * 0.80)] < 58).mean(axis=1)
    for idx in range(len(dark_band) - 4, 4, -1):
        if float(dark_band[idx - 3 : idx + 3].mean()) >= 0.55:
            wall_v = int(H * 0.14) + idx + 3
            break

    floor_strip = (r_i - b_i)[int(H * 0.86) : H - 4, int(W * 0.22) : int(W * 0.78)]
    floor_rb_med = float(np.median(floor_strip)) if floor_strip.size > 50 else -30.0
    rb_adaptive_thr = max(8.0, min(14.0, floor_rb_med + 24.0))
    wood_warm = ((r_i - b_i) >= 11) & ((g_i - b_i) >= 4) & (r_i >= 110) & (hsv[:, :, 1] <= 165)
    wood_wb = ((r_i - g_i) >= 5) & ((r_i - b_i) >= rb_adaptive_thr) & (r_i >= 115) & (hsv[:, :, 1] >= 18) & (hsv[:, :, 1] <= 165)
    wood = wood_warm | wood_wb
    wood[: max(wall_v, 185), :] = False

    wood_u8 = cv2.morphologyEx(wood.astype(np.uint8), cv2.MORPH_CLOSE, np.ones((19, 19), np.uint8))
    wood_u8 = cv2.morphologyEx(wood_u8, cv2.MORPH_OPEN, np.ones((7, 7), np.uint8))
    nl, lbl, st, _ = cv2.connectedComponentsWithStats(wood_u8, connectivity=8)
    best_i, best_area = 0, 0
    for i in range(1, nl):
        area = int(st[i, 4])
        if area >= 2200 and area > best_area:
            best_area = area
            best_i = i
    if best_i == 0:
        return {"table_found": False, "block_found": False, "wall_v": wall_v}

    pts_yx = np.column_stack(np.nonzero(lbl == best_i))
    hull = cv2.convexHull(pts_yx[:, ::-1].astype(np.int32))
    wood_hull_mask = np.zeros((H, W), dtype=np.uint8)
    cv2.fillConvexPoly(wood_hull_mask, hull, 1)

    # Project wooden table polygon onto true calibrated chassis tabletop plane (`+0.032 m` true Head->chassis X alignment matching 2D LiDAR!)
    table_poly_ch = []
    for pt in hull.reshape(-1, 2):
        o_t, d_t = aik.head_uv_to_chassis_ray(float(pt[0]), float(pt[1]), gimbal_pan, gimbal_tilt)
        p_t = tbc.intersect_z_plane(o_t, d_t, TABLE_Z_HEAD_M, max_dist_m=1.6)
        if p_t is not None:
            raw_px = float(p_t[0])
            px_cal = (raw_px + 0.032) if raw_px <= HEAD_BLK_X_REF_M else (HEAD_BLK_X_REF_M + 0.032 + HEAD_TABLE_DEPTH_SLOPE * (raw_px - HEAD_BLK_X_REF_M))
            table_poly_ch.append([round(px_cal, 3), round(float(p_t[1]), 3)])

    baseboard_pts_ch = []
    for u_s in (120.0, 240.0, 320.0, 400.0, 520.0):
        o_w, d_w = aik.head_uv_to_chassis_ray(u_s, float(wall_v), gimbal_pan, gimbal_tilt)
        p_w = tbc.intersect_z_plane(o_w, d_w, 0.02, max_dist_m=2.2)
        if p_w is not None:
            baseboard_pts_ch.append([round(float(p_w[0]), 3), round(float(p_w[1]), 3)])

    inside = cv2.erode(wood_hull_mask, np.ones((9, 9), np.uint8)) > 0
    wood_med_gray = float(np.median(gray[wood > 0])) if int(wood.sum()) > 100 else 168.0
    dark_thr = min(92.0, max(68.0, wood_med_gray - 60.0))
    dark_closed = cv2.morphologyEx((inside & (gray < dark_thr)).astype(np.uint8), cv2.MORPH_CLOSE, np.ones((9, 9), np.uint8))
    contours, _ = cv2.findContours(dark_closed, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

    best_blk = None
    best_score = -1.0
    for cnt in contours:
        area = float(cv2.contourArea(cnt))
        if not (35.0 <= area <= 4500.0):
            continue
        bx, by, bw, bh = cv2.boundingRect(cnt)
        if bw < 6 or bh < 6 or (max(bw, bh) / float(max(1, min(bw, bh)))) > 4.2:
            continue
        filled = np.zeros((H, W), dtype=np.uint8)
        cv2.drawContours(filled, [cnt], -1, 1, thickness=-1)
        dil = cv2.dilate(filled, np.ones((13, 13), np.uint8))
        ring = (dil > 0) & (filled == 0) & (wood > 0)
        if int(ring.sum()) < 20:
            continue
        contrast = float(np.median(gray[ring])) - float(np.percentile(gray[filled > 0], 25))
        if contrast < 42.0:
            continue

        near_blk = cv2.dilate(filled, np.ones((13, 13), np.uint8)) > 0
        sticker = (inside & near_blk & (hsv[:, :, 1] <= 58) & (gray >= 152)).astype(np.uint8)
        full_mask = filled
        if 10 <= int(sticker.sum()) <= int(2.2 * area):
            full_mask = cv2.morphologyEx((filled | sticker).astype(np.uint8), cv2.MORPH_CLOSE, np.ones((5, 5), np.uint8))

        ys, xs = np.nonzero(full_mask > 0)
        uc, vc = float(xs.mean()), float(ys.mean())
        vb = float(ys.max())
        if mcl._ray_hits_robot_self(uc, vc, gimbal_pan, gimbal_tilt):
            continue

        o_c, d_c = aik.head_uv_to_chassis_ray(uc, vc, gimbal_pan, gimbal_tilt)
        p_mid = tbc.intersect_z_plane(o_c, d_c, TABLE_BLOCK_Z_HEAD_M, max_dist_m=1.4)
        if p_mid is None:
            continue

        cnts_f, _ = cv2.findContours(full_mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        rect = cv2.minAreaRect(cnts_f[0] if cnts_f else cnt)
        rw_r, rh_r = rect[1]
        aspect_full = max(rw_r, rh_r) / max(1.0, min(rw_r, rh_r))
        box_pts = cv2.boxPoints(rect)
        d01 = np.linalg.norm(box_pts[1] - box_pts[0])
        d12 = np.linalg.norm(box_pts[2] - box_pts[1])
        v_long = (box_pts[1] - box_pts[0]) if d01 >= d12 else (box_pts[2] - box_pts[1])
        v_long = v_long / max(float(np.linalg.norm(v_long)), 1e-6)
        o_t2, d_t2 = aik.head_uv_to_chassis_ray(uc + v_long[0] * 16.0, vc + v_long[1] * 16.0, gimbal_pan, gimbal_tilt)
        p_tip = tbc.intersect_z_plane(o_t2, d_t2, TABLE_BLOCK_Z_HEAD_M, max_dist_m=1.4)
        axis_yaw = round(math.atan2(float(p_tip[1] - p_mid[1]), float(p_tip[0] - p_mid[0])), 4) if p_tip is not None else 0.0

        rk_bx, rk_by = head_block_xy_to_arm_b_rkin(p_mid[:2])
        jaw_ch_b = [round(rk_bx + float(mcl.B_IN_CHASSIS[0]), 4), round(rk_by + float(mcl.B_IN_CHASSIS[1]), 4), round(TABLE_BLOCK_Z_HEAD_M, 4)]

        sc = contrast * (area ** 0.55)
        if sc > best_score:
            best_score = sc
            best_blk = {
                "uv": [round(uc, 1), round(vc, 1)],
                "bottom_uv": [round(uc, 1), round(vb, 1)],
                "bbox": [int(xs.min()), int(ys.min()), int(xs.max()), int(ys.max())],
                "area": int(len(xs)),
                "dark_area": int(round(area)),
                "aspect": round(float(aspect_full), 2),
                "contrast": round(contrast, 1),
                "head_ray_xyz_m": [round(float(p_mid[0]), 4), round(float(p_mid[1]), 4), TABLE_BLOCK_Z_HEAD_M],
                "xyz_chassis_m": jaw_ch_b,
                "rkin_b_xy_m": [round(rk_bx, 4), round(rk_by, 4)],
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


def detect_black_block_on_wood_wrist(wrist_rgb, prefer_uv=None):
    """Detect `black_block` (+ adjacent white 3M sticker) on the wooden tabletop in 640x480 `LeftWrist` RGB.
    Verified across `143945` (`f0125..f0134`), `133221` (`01c`), `114610`, and `142223`.
    """
    if wrist_rgb is None:
        return None
    H, W = wrist_rgb.shape[:2]
    hsv = cv2.cvtColor(wrist_rgb, cv2.COLOR_RGB2HSV)
    gray = cv2.cvtColor(wrist_rgb, cv2.COLOR_RGB2GRAY)
    r_i = wrist_rgb[:, :, 0].astype(np.int16)
    g_i = wrist_rgb[:, :, 1].astype(np.int16)
    b_i = wrist_rgb[:, :, 2].astype(np.int16)

    white_arm = ((hsv[:, :, 1] <= 48) & (gray >= 165)).astype(np.uint8)
    arm_mask = np.zeros((H, W), dtype=np.uint8)
    nl_w, lbl_w, st_w, _ = cv2.connectedComponentsWithStats(white_arm, connectivity=8)
    for i in range(1, nl_w):
        x, y, w, h, area = [int(v) for v in st_w[i]]
        if area >= 1000 and (y + h) >= H - 12:
            arm_mask[lbl_w == i] = 1
    arm_mask = cv2.dilate(arm_mask, np.ones((11, 11), np.uint8))

    floor_rb_w = float(np.median((r_i - b_i)[(arm_mask == 0)])) if int((arm_mask == 0).sum()) > 200 else 0.0
    rb_thr_w = max(-12.0, min(10.0, floor_rb_w + 16.0))
    wood_warm_w = ((r_i - b_i) >= 10) & ((g_i - b_i) >= 3) & (r_i >= 100) & (hsv[:, :, 1] <= 175)
    wood_wb_w = ((r_i - g_i) >= 5) & ((r_i - b_i) >= rb_thr_w) & (r_i >= 105) & (hsv[:, :, 1] >= 14) & (hsv[:, :, 1] <= 175)
    wood = (wood_warm_w | wood_wb_w) & (arm_mask == 0)

    wood_u8 = cv2.morphologyEx(wood.astype(np.uint8), cv2.MORPH_CLOSE, np.ones((23, 23), np.uint8))
    wood_u8 = cv2.morphologyEx(wood_u8, cv2.MORPH_OPEN, np.ones((7, 7), np.uint8))
    nl, lbl, st, _ = cv2.connectedComponentsWithStats(wood_u8, connectivity=8)
    best_i, best_a = 0, 0
    for i in range(1, nl):
        if int(st[i, 4]) >= 3000 and int(st[i, 4]) > best_a:
            best_a = int(st[i, 4])
            best_i = i
    if best_i == 0:
        return None

    pts_yx = np.column_stack(np.nonzero(lbl == best_i))
    hull = cv2.convexHull(pts_yx[:, ::-1].astype(np.int32))
    hull_m = np.zeros((H, W), dtype=np.uint8)
    cv2.fillConvexPoly(hull_m, hull, 1)
    # Strictly stay inside wood hull on near-robot/bottom/right borders (NEVER dilate onto robot top-deck bezel!),
    # while extending top-edge (`y < 36`) upward where a far block partially enters from `y = 0` (`114013/it0`)!
    inside = (hull_m > 0) & (arm_mask == 0)
    top_ext = cv2.dilate(hull_m[:56, :], np.ones((49, 9), np.uint8))
    inside[:36, :] |= (top_ext[:36, :] > 0) & (arm_mask[:36, :] == 0)
    wood_med = float(np.median(gray[wood > 0])) if int(wood.sum()) > 100 else 158.0
    dark_thr = min(92.0, max(62.0, wood_med - 52.0))
    dark_u8 = cv2.morphologyEx((inside & (gray < dark_thr)).astype(np.uint8), cv2.MORPH_CLOSE, np.ones((9, 9), np.uint8))
    contours, _ = cv2.findContours(dark_u8, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

    ref_u, ref_v = prefer_uv if prefer_uv is not None else (445.0, 250.0)
    best_det = None
    best_sc = -1.0
    for cnt in contours:
        area = float(cv2.contourArea(cnt))
        bx, by, bw, bh = cv2.boundingRect(cnt)
        top_edge_partial = (by <= 5) and (bw >= 16) and (bh >= 6) and (area >= 75.0)
        if not top_edge_partial:
            if not (130.0 <= area <= 26000.0):
                continue
            if bw < 10 or bh < 10:
                continue
        max_asp = 7.5 if top_edge_partial else 3.2
        if (max(bw, bh) / float(max(1, min(bw, bh)))) > max_asp or max(bw, bh) > 235:
            continue
        # Reject dark chassis-deck bezel touching right-bottom corner (`170448` `01c-lwrist-hover6cm-try0-it0`: `[340,280,639,419]`)
        if (bx + bw >= W - 4) and (by + bh >= int(H * 0.44)):
            continue

        dark_fill = np.zeros((H, W), dtype=np.uint8)
        cv2.drawContours(dark_fill, [cnt], -1, 1, thickness=-1)
        dil_ring = cv2.dilate(dark_fill, np.ones((19, 19), np.uint8))
        wood_ring = (dil_ring > 0) & (dark_fill == 0) & (wood > 0)
        if int(wood_ring.sum()) < (28 if top_edge_partial else 45):
            continue
        contrast = float(np.median(gray[wood_ring])) - float(np.percentile(gray[dark_fill > 0], 25))
        if contrast < 38.0:
            continue

        # Directional wood-flank verification: a real block sitting ON the wooden table has warm wood on its
        # near-robot (`bottom`, `+v`) and lateral flanks, whereas table-edge shadows & robot-deck borders have 0% wood below!
        uc_raw = bx + 0.5 * bw
        in_deep_jaw_pocket = (by >= 265) and (320.0 <= uc_raw <= 575.0)
        flank_ok_cnt = 0
        flank_total = 0
        bot_y0, bot_y1 = min(H, by + bh + 2), min(H, by + bh + 20)
        if bot_y1 - bot_y0 >= 8 and not in_deep_jaw_pocket:
            flank_total += 1
            bot_patch = wood[bot_y0:bot_y1, max(0, bx - 4) : min(W, bx + bw + 4)]
            bot_ratio = float(bot_patch.mean()) if bot_patch.size > 0 else 0.0
            if bot_ratio < 0.28:
                continue
            flank_ok_cnt += 1
        top_y0, top_y1 = max(0, by - 20), max(0, by - 2)
        if top_y1 - top_y0 >= 8:
            flank_total += 1
            top_patch = wood[top_y0:top_y1, max(0, bx - 4) : min(W, bx + bw + 4)]
            if top_patch.size > 0 and float(top_patch.mean()) >= 0.25:
                flank_ok_cnt += 1
        lft_x0, lft_x1 = max(0, bx - 20), max(0, bx - 2)
        if lft_x1 - lft_x0 >= 8 and not in_deep_jaw_pocket:
            flank_total += 1
            lft_patch = wood[max(0, by - 4) : min(H, by + bh + 4), lft_x0:lft_x1]
            if lft_patch.size > 0 and float(lft_patch.mean()) >= 0.25:
                flank_ok_cnt += 1
        rgt_x0, rgt_x1 = min(W, bx + bw + 2), min(W, bx + bw + 20)
        if rgt_x1 - rgt_x0 >= 8 and not in_deep_jaw_pocket:
            flank_total += 1
            rgt_patch = wood[max(0, by - 4) : min(H, by + bh + 4), rgt_x0:rgt_x1]
            if rgt_patch.size > 0 and float(rgt_patch.mean()) >= 0.25:
                flank_ok_cnt += 1
        if flank_total >= 2 and flank_ok_cnt < max(1, flank_total - 1):
            continue

        near_blk = cv2.dilate(dark_fill, np.ones((17, 17), np.uint8)) > 0
        sticker_cand = (inside & near_blk & (hsv[:, :, 1] <= 58) & (gray >= 152)).astype(np.uint8)
        full_mask = dark_fill
        # Only merge adjacent white 3M sticker when dark top face is small/edge-on (`area < 1500 px`, sticker-side-up block);
        # when full black top face is visible (`area >= 1500 px`), keep pure `dark_fill` so foreshortened side sticker never biases XY!
        if (not top_edge_partial) and area < 1500.0 and (15 <= int(sticker_cand.sum()) <= int(2.4 * area)):
            full_mask = cv2.morphologyEx((dark_fill | sticker_cand).astype(np.uint8), cv2.MORPH_CLOSE, np.ones((7, 7), np.uint8))

        ys, xs = np.nonzero(full_mask > 0)
        uc, vc = float(xs.mean()), float(ys.mean())
        cnts_f, _ = cv2.findContours(full_mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        rect = cv2.minAreaRect(cnts_f[0] if cnts_f else cnt)
        rw_r, rh_r = rect[1]
        aspect_full = max(rw_r, rh_r) / max(1.0, min(rw_r, rh_r))
        if aspect_full > (7.8 if top_edge_partial else 3.2) or max(rw_r, rh_r) > 225.0:
            continue
        box_pts = cv2.boxPoints(rect)
        d01 = np.linalg.norm(box_pts[1] - box_pts[0])
        d12 = np.linalg.norm(box_pts[2] - box_pts[1])
        v_long = (box_pts[1] - box_pts[0]) if d01 >= d12 else (box_pts[2] - box_pts[1])
        v_long = (v_long / max(float(np.linalg.norm(v_long)), 1e-6)).tolist()

        sc = contrast * (area ** 0.55) - 0.18 * math.hypot(uc - float(ref_u), vc - float(ref_v))
        if sc > best_sc:
            best_sc = sc
            best_det = {
                "uv": [round(uc, 1), round(vc, 1)],
                "bbox": [int(xs.min()), int(ys.min()), int(xs.max()), int(ys.max())],
                "area": int(len(xs)),
                "dark_area": int(round(area)),
                "aspect": round(float(aspect_full), 2),
                "v_long": [round(float(v_long[0]), 4), round(float(v_long[1]), 4)],
                "contrast": round(contrast, 1),
            }
    return best_det


def detect_table_paper_cup_head(rgb640, gimbal_pan, gimbal_tilt):
    """Localize the standing `paper_cup` (`印花纸杯`) on the wooden table in Head RGB and map to `native rkin.Arm('A')`."""
    if rgb640 is None:
        return {"found": False}
    det = dct.detect_cup_2d(rgb640, allow_hsv_fallback=True)
    if det is None:
        return {"found": False}

    ub, vb = det["uv_bottom"]
    uw, vw = det["uv_waist"]
    ur, vr = det["uv_rim"]

    ob, db = aik.head_uv_to_chassis_ray(ub, vb, gimbal_pan, gimbal_tilt)
    ow, dw = aik.head_uv_to_chassis_ray(uw, vw, gimbal_pan, gimbal_tilt)
    or_, dr_ = aik.head_uv_to_chassis_ray(ur, vr, gimbal_pan, gimbal_tilt)

    pb = tbc.intersect_z_plane(ob, db, TABLE_Z_HEAD_M, max_dist_m=1.4)
    pw = tbc.intersect_z_plane(ow, dw, TABLE_CUP_WAIST_Z_HEAD_M, max_dist_m=1.4)
    pr = tbc.intersect_z_plane(or_, dr_, TABLE_CUP_RIM_Z_HEAD_M, max_dist_m=1.4)

    pts_xy = [p[:2] for p in (pb, pw, pr) if p is not None]
    if not pts_xy:
        return {"found": False, "head_det": det}

    if pb is not None and pw is not None:
        xy = 0.65 * pw[:2] + 0.25 * pb[:2] + (0.10 * pr[:2] if pr is not None else 0.10 * pw[:2])
    else:
        xy = np.mean(pts_xy, axis=0)

    rk_ax, rk_ay = head_cup_xy_to_arm_a_rkin(xy)
    jaw_ch_a = [round(rk_ax + float(mcl.A_IN_CHASSIS[0]), 4), round(rk_ay + float(mcl.A_IN_CHASSIS[1]), 4), round(TABLE_CUP_WAIST_Z_HEAD_M, 4)]
    return {
        "found": True,
        "head_det": det,
        "head_ray_waist_xy_m": [round(float(xy[0]), 4), round(float(xy[1]), 4)],
        "rkin_a_xy_m": [round(rk_ax, 4), round(rk_ay, 4)],
        "xyz_waist_chassis_m": jaw_ch_a,
        "xyz_rim_chassis_m": [jaw_ch_a[0], jaw_ch_a[1], round(TABLE_CUP_RIM_Z_HEAD_M, 4)],
        "xyz_bottom_chassis_m": [jaw_ch_a[0], jaw_ch_a[1], round(TABLE_Z_HEAD_M, 4)],
    }


def detect_cup_waist_in_rwrist(rwrist_rgb):
    """Detect standing `paper_cup` in 640x480 RightWrist RGB pinch corridor (`left_u >= 348 px` clear of Right Arm A's
    `u = 325` fixed left jaw!), verified across `173608` (`f0244..f0258`), `143945` (`f0095..f0099`), and `170448/02c`
    (strictly rejecting warm wooden-table specular glare and cool below-table floor!).
    """
    if rwrist_rgb is None:
        return None
    H, W = rwrist_rgb.shape[:2]
    jaw_mask = np.zeros((H, W), dtype=np.uint8)
    cv2.fillConvexPoly(jaw_mask, np.array([[155, 479], [306, 318], [350, 318], [345, 479]], dtype=np.int32), 1)

    cropped = rwrist_rgb.copy()
    cropped[jaw_mask > 0] = 114
    dets = dct.tp._YOLO.detect(cropped, conf_th=0.14)
    cups = [d for d in dets if int(d["cls"]) in (41, 45, 75) and float(d["bbox"][2]) >= 260]
    if cups:
        cups.sort(key=lambda d: float(d["conf"]), reverse=True)
        x1, y1, x2, y2 = [float(v) for v in cups[0]["bbox"]]
        return {
            "source": "rwrist_yolo_cup",
            "conf": round(float(cups[0]["conf"]), 3),
            "uv": [round(0.5 * (x1 + x2), 1), round(0.5 * (y1 + y2), 1)],
            "left_u": round(x1, 1),
            "right_u": round(x2, 1),
            "width_px": round(x2 - x1, 1),
            "height_px": round(y2 - y1, 1),
            "right_clipped": bool(x2 >= W - 10),
            "bbox": [round(x1, 1), round(y1, 1), round(x2, 1), round(y2, 1)],
        }

    hsv = cv2.cvtColor(rwrist_rgb, cv2.COLOR_RGB2HSV)
    gray = cv2.cvtColor(rwrist_rgb, cv2.COLOR_RGB2GRAY)
    r_i = rwrist_rgb[:, :, 0].astype(np.int16)
    g_i = rwrist_rgb[:, :, 1].astype(np.int16)
    b_i = rwrist_rgb[:, :, 2].astype(np.int16)

    baseboard_y = 0
    dark_rows = (gray[: int(H * 0.48), int(W * 0.15) : int(W * 0.85)] < 68).mean(axis=1)
    for r_idx in range(len(dark_rows) - 3, 4, -1):
        if float(dark_rows[r_idx - 2 : r_idx + 2].mean()) >= 0.48:
            baseboard_y = r_idx + 2
            break

    # Wood specular glare has warm `(r - b) >= 15..24`; paper cup white has `-18 <= (r - b) <= 13` and `S <= 40, V >= 154`!
    white_cup = (
        (jaw_mask == 0)
        & (hsv[:, :, 1] <= 40)
        & (hsv[:, :, 2] >= 154)
        & ((r_i - g_i) <= 10)
        & ((r_i - b_i) >= -18)
        & ((r_i - b_i) <= 13)
    ).astype(np.uint8)
    if baseboard_y > 0:
        white_cup[:baseboard_y, :] = 0

    wood = ((r_i - b_i) >= 11) & ((g_i - b_i) >= 3) & (r_i >= 105) & (jaw_mask == 0)
    if int(wood.sum()) >= 5000:
        wood_u8 = cv2.morphologyEx(wood.astype(np.uint8), cv2.MORPH_CLOSE, np.ones((21, 21), np.uint8))
        nl_w, lbl_w, st_w, _ = cv2.connectedComponentsWithStats(wood_u8)
        best_wi = max(range(1, nl_w), key=lambda k: int(st_w[k, 4]), default=0)
        if best_wi > 0 and int(st_w[best_wi, 4]) >= 5000:
            pts_yx = np.column_stack(np.nonzero(lbl_w == best_wi))
            hull = cv2.convexHull(pts_yx[:, ::-1].astype(np.int32))
            cup_support = np.zeros((H, W), dtype=np.uint8)
            cv2.fillConvexPoly(cup_support, hull, 1)
            cup_support = cv2.dilate(cup_support, np.ones((15, 15), np.uint8))
            for col in range(W):
                ys_col = np.nonzero(cup_support[:, col] > 0)[0]
                if len(ys_col) > 0:
                    cup_support[: int(ys_col.max()), col] = 1
            cup_support = cv2.dilate(cup_support, np.ones((15, 145), np.uint8))
            white_cup &= cup_support

    white_cup = cv2.morphologyEx(white_cup, cv2.MORPH_CLOSE, np.ones((17, 17), np.uint8))
    white_cup = cv2.morphologyEx(white_cup, cv2.MORPH_OPEN, np.ones((7, 7), np.uint8))
    num, lbl_c, stats, cents = cv2.connectedComponentsWithStats(white_cup)
    best, best_sc = None, -1e9
    for i in range(1, num):
        x, y, w, h, area = [int(v) for v in stats[i]]
        top_partial = (y <= 8) and (w >= 65) and (h >= 35) and (area >= 1400)
        if not top_partial:
            if area < 1100 or w < 44 or h < 44:
                continue
        uc, vc = float(cents[i][0]), float(cents[i][1])
        if uc < 255.0:
            continue
        rb_med = float(np.median((r_i - b_i)[lbl_c == i]))
        if rb_med > 9.5:
            continue
        sc = float(area) - 6.5 * abs(uc - 465.0)
        if sc > best_sc:
            best_sc = sc
            best = {
                "source": "rwrist_white_cup_pinch",
                "uv": [round(uc, 1), round(vc, 1)],
                "left_u": float(x),
                "right_u": float(x + w),
                "width_px": float(w),
                "height_px": float(h),
                "right_clipped": bool((x + w) >= W - 8),
                "rb_med": round(rb_med, 1),
                "area": area,
                "bbox": [x, y, x + w, y + h],
            }
    return best


def compute_rwrist_cup_alignment_a(rw_det, r_arm_actual, dz_above_grasp=0.0):
    """Parallax-free `RightWrist` cup alignment law (`173608` `f0244..f0256` calibrated):
    - Azimuth error `du_px`: keeps the cup's left wall `+1.0..1.2 cm` cleanly to the right of Right Arm A's
      fixed left jaw (`u_jaw_L = 325 px`), immune to `u = 639` right-border clipping at close range!
    - Radial target `r_cup_w`: measured from full unclipped cup width (`rwrist_yolo_cup` or full-width white contour).
    """
    left_u = float(rw_det.get("left_u", 360.0))
    w_px = float(rw_det.get("width_px", RWRIST_CUP_STD1_WIDTH_REF_PX))
    h_px = float(rw_det.get("height_px", w_px))
    right_clipped = bool(rw_det.get("right_clipped", False)) or (float(rw_det.get("right_u", left_u + w_px)) >= 630.0)

    w_eff = max(120.0, min(276.0, w_px))
    left_u_target = RWRIST_CUP_FIXED_LEFT_JAW_U + 0.145 * w_eff
    if right_clipped:
        u_target = left_u_target + 0.5 * 268.0
        du_px = left_u - 360.0
    else:
        u_target = left_u_target + 0.5 * w_eff
        du_px = 0.55 * (float(rw_det["uv"][0]) - u_target) + 0.45 * (left_u - left_u_target)
    if left_u < 344.0:
        du_px = min(du_px, left_u - 358.0)

    full_width_valid = (not right_clipped) and (95.0 <= w_px <= 365.0) and (
        rw_det.get("source") == "rwrist_yolo_cup"
        or (w_px >= 155.0 and (h_px / max(1.0, w_px)) <= 1.52)
    )
    r_cup_w = None
    if full_width_valid:
        # 3D Pythagorean slant-to-horizontal distance law (`150242` & `134828` `< 4.5 mm` verified!):
        #   At elevated standoff (`dz_above_grasp ~ +0.079 m` above bottom-base grasp `-0.0710 m`), `RightWrist` camera
        #   is elevated by `dz_cam = 0.026 + 0.85 * dz_above_grasp` above the cup waist, so `d_slant = 31.6 / w_px`
        #   includes vertical slant height! Subtracting `dz_cam` via Pythagoras + `0.102 m` camera-to-jaw offset
        #   eliminates the old `+5.0 cm` phantom radial overshoot that caused Arm A to push the cup across the table!
        d_slant = 31.6 / w_px
        if float(dz_above_grasp) >= 0.062:
            dz_cam = 0.026 + 0.85 * float(dz_above_grasp)
            d_horiz = math.sqrt(max(0.0, d_slant * d_slant - dz_cam * dz_cam))
            dr_rem = max(0.0, d_horiz - 0.1020)
            r_cup_w = float(r_arm_actual) + min(0.145, dr_rem)
        else:
            dz_eff = max(0.0, float(dz_above_grasp))
            d_horiz = math.sqrt(max(0.0, d_slant * d_slant - dz_eff * dz_eff))
            dr_rem = max(0.0, d_horiz - (31.6 / RWRIST_CUP_GRASP_WIDTH_REF_PX))
            r_cup_w = float(r_arm_actual) + min(0.145, dr_rem)

    return {
        "du_px": round(float(du_px), 1),
        "left_u_target": round(float(left_u_target), 1),
        "u_target": round(float(u_target), 1),
        "right_clipped": right_clipped,
        "full_width_valid": full_width_valid,
        "r_cup_w": round(float(r_cup_w), 4) if r_cup_w is not None else None,
    }


def detect_held_cup_mouth_in_lwrist(lw_rgb):
    """Detect the circular cream-white cup mouth across full 640x480 `LeftWrist` view during Stage 3 handover
    (verified across `094520/03b` `[532.6, 193.6]`, `143945/f0154` `[374.1, 303.4]`, and `143945/f0156`).
    """
    if lw_rgb is None:
        return None
    H, W = lw_rgb.shape[:2]
    jaw_blk_mask = np.zeros((H, W), dtype=np.uint8)
    cv2.fillConvexPoly(jaw_blk_mask, np.array([[155, 479], [285, 315], [445, 315], [560, 479]], dtype=np.int32), 1)
    gray = cv2.cvtColor(lw_rgb, cv2.COLOR_RGB2GRAY)
    held_dark = (
        (gray < 75)
        & (np.arange(H)[:, None] >= 180)
        & (np.arange(W)[None, :] >= 250)
        & (np.arange(W)[None, :] <= 460)
    ).astype(np.uint8)

    # 1) YOLOv8 cup detector on jaw-neutralized frame (rejects low-conf <0.28 & Right Arm A's green acrylic window `G-R>=20`!)
    masked_rgb = lw_rgb.copy()
    masked_rgb[jaw_blk_mask > 0] = 128
    r_m = lw_rgb[:, :, 0].astype(np.int16)
    g_m = lw_rgb[:, :, 1].astype(np.int16)
    dets = dct.tp._YOLO.detect(masked_rgb, conf_th=0.26)
    cups = []
    for d in dets:
        if int(d["cls"]) not in (41, 45, 75) or float(d["bbox"][2]) < 135.0:
            continue
        bx0 = max(0, int(round(float(d["bbox"][0]))))
        by0 = max(0, int(round(float(d["bbox"][1]))))
        bx1 = min(W, int(round(float(d["bbox"][2]))))
        by1 = min(H, int(round(float(d["bbox"][3]))))
        if bx1 - bx0 >= 12 and by1 - by0 >= 12:
            grn_ratio = float((((g_m[by0:by1, bx0:bx1] - r_m[by0:by1, bx0:bx1]) >= 20) & (g_m[by0:by1, bx0:bx1] >= 80)).mean())
            if grn_ratio >= 0.035:
                continue
        cups.append(d)
    if cups:
        cups.sort(key=lambda d: float(d["conf"]), reverse=True)
        x1, y1, x2, y2 = [float(v) for v in cups[0]["bbox"]]
        um = 0.5 * (x1 + x2)
        vm = y1 + 0.40 * (y2 - y1)
        return {
            "source": "lwrist_yolo_cup_mouth",
            "conf": round(float(cups[0]["conf"]), 3),
            "uv": [round(um, 1), round(vm, 1)],
            "bbox": [round(x1, 1), round(y1, 1), round(x2, 1), round(y2, 1)],
            "span_u": [int(round(x1)), int(round(x2))],
        }

    # 2) Dual warm-AWB + wood-shifted cool-AWB paper-cup rim segmentation (`105448/f0234` + `150242/03b` verified!):
    #    - Standard warm cream (`2 <= R-B <= 23`) when no warm wood table dominates `LeftWrist` FOV.
    #    - Cool-AWB paper cup (`S <= 21, V >= 196, -14 <= R-B <= 23, R-G >= -3`) when warm wood table in background shifts UVC AWB cooler,
    #      strictly rejecting cool-white robot arm links (`S >= 25, R-B <= -20, R-G <= -5`), floor/shoes (`V <= 165`), and wood (`S >= 45, R-B >= 30`)!
    hsv = cv2.cvtColor(lw_rgb, cv2.COLOR_RGB2HSV)
    r_i = lw_rgb[:, :, 0].astype(np.int16)
    g_i = lw_rgb[:, :, 1].astype(np.int16)
    b_i = lw_rgb[:, :, 2].astype(np.int16)
    warm_cream = (
        (hsv[:, :, 1] >= 5)
        & (hsv[:, :, 1] <= 48)
        & (hsv[:, :, 2] >= 158)
        & ((r_i - b_i) >= 2)
        & ((r_i - b_i) <= 23)
        & ((r_i - g_i) >= -2)
        & ((r_i - g_i) <= 13)
    )
    cool_awb_cup = (
        (hsv[:, :, 1] <= 21)
        & (hsv[:, :, 2] >= 196)
        & ((r_i - b_i) >= -14)
        & ((r_i - b_i) <= 23)
        & ((r_i - g_i) >= -3)
        & ((r_i - g_i) <= 12)
    )
    for src_name, mask_raw, min_x in (
        ("lwrist_cream_cup_mouth", warm_cream, 150),
        ("lwrist_awb_cup_mouth", warm_cream | cool_awb_cup, 60),
    ):
        cream_cup = ((jaw_blk_mask == 0) & (held_dark == 0) & mask_raw).astype(np.uint8)
        cream_cup[:30, :] = 0
        cream_cup[:, :min_x] = 0
        cream_cup = cv2.morphologyEx(cream_cup, cv2.MORPH_OPEN, np.ones((5, 5), np.uint8))
        cream_cup = cv2.morphologyEx(cream_cup, cv2.MORPH_CLOSE, np.ones((15, 75 if min_x < 100 else 95), np.uint8))
        nl, _, st, cents = cv2.connectedComponentsWithStats(cream_cup)
        best, best_sc = None, -1e9
        for i in range(1, nl):
            x, y, w, h, area = [int(v) for v in st[i]]
            if area < (650 if min_x < 100 else 900) or w < (36 if min_x < 100 else 55) or h < (28 if min_x < 100 else 35):
                continue
            uc, vc = float(cents[i][0]), float(cents[i][1])
            sc = float(area) - 5.0 * abs(vc - 245.0)
            if sc > best_sc:
                best_sc = sc
                best = {
                    "source": src_name,
                    "uv": [round(uc, 1), round(vc, 1)],
                    "area": area,
                    "bbox": [x, y, x + w, y + h],
                    "span_u": [x, x + w],
                }
        if best is not None:
            return best
    return None


def _project_floor_xyz_to_head_uv(pt_xyz_floor, gimbal_pan, gimbal_tilt):
    """Exact pinhole inverse of `aik.head_uv_to_chassis_ray` (`0.00 px` round-trip verified)."""
    o0, dc = aik.head_uv_to_chassis_ray(320.0, 240.0, int(gimbal_pan), int(gimbal_tilt))
    _, dr = aik.head_uv_to_chassis_ray(321.0, 240.0, int(gimbal_pan), int(gimbal_tilt))
    _, dd = aik.head_uv_to_chassis_ray(320.0, 241.0, int(gimbal_pan), int(gimbal_tilt))
    z_ax = dc / max(float(np.linalg.norm(dc)), 1e-9)
    x_ax = dr - dc
    x_ax = x_ax - float(np.dot(x_ax, z_ax)) * z_ax
    nx = max(float(np.linalg.norm(x_ax)), 1e-9)
    x_ax = x_ax / nx
    y_ax = dd - dc
    y_ax = y_ax - float(np.dot(y_ax, z_ax)) * z_ax
    ny = max(float(np.linalg.norm(y_ax)), 1e-9)
    y_ax = y_ax / ny
    nd = float(np.linalg.norm(dc))
    fx, fy = nd / nx, nd / ny
    v = np.asarray(pt_xyz_floor, dtype=float) - o0
    zc = max(0.05, float(np.dot(v, z_ax)))
    return [320.0 + fx * float(np.dot(v, x_ax)) / zc, 240.0 + fy * float(np.dot(v, y_ax)) / zc]


def detect_held_cup_and_block_in_head(head_rgb, gimbal_pan, gimbal_tilt, actual_a5, cur_b5=None):
    """Stage 3 Bird's-Eye `Head` Camera Dual Detector at `CUP_RECEIVE_FORWARD_A`:
      1. Computes exact 3D bottom-grasped cup-mouth prior `held_cup_mouth_rk_b_fk(actual_a5)` (`< 3.7 mm` stereo verified!)
         and projects into `Head` via calibrated `B_BASE_IN_HEAD_3D`.
      2. Detects Right Arm A's unoccluded circular paper-cup mouth `(u_mouth, v_mouth)` near `uv_cup_fk`, AND detects
         Left Arm B's hovering `black_block` (supporting both black faces and white/blue `3M` sticker faces!).
    """
    arm_a = aik.get_arm_a()
    compact_high_pose = int(actual_a5[1]) < 1500
    if compact_high_pose:
        jaw_a_rk = arm_a.jaw({str(i): int(actual_a5[i - 1]) for i in range(1, 6)})
        jaw_a_ch = mcl.A_IN_CHASSIS + jaw_a_rk
        mouth_rk_b_fk = (jaw_a_ch - mcl.B_IN_CHASSIS) + np.array([0.006, 0.0, 0.018], dtype=float)
        mouth_hd_fk = np.array([float(jaw_a_ch[0]) + 0.006, float(jaw_a_ch[1]), float(jaw_a_ch[2]) + 0.018], dtype=float)
        b_base_hd = mcl.B_IN_CHASSIS
    else:
        mouth_rk_b_fk = held_cup_mouth_rk_b_fk(actual_a5)
        b_base_hd = B_BASE_IN_HEAD_3D
        mouth_hd_fk = b_base_hd + mouth_rk_b_fk
    uv_cup_fk = _project_floor_xyz_to_head_uv(mouth_hd_fk, gimbal_pan, gimbal_tilt)

    out = {
        "mouth_rk_b_fk": [round(float(v), 4) for v in mouth_rk_b_fk],
        "uv_cup_fk": [round(float(v), 1) for v in uv_cup_fk],
        "cup_found": False,
        "block_found": False,
        "differential_err_xy_m": None,
    }
    if head_rgb is None:
        return out

    H, W = head_rgb.shape[:2]
    # 1) Detect held paper cup mouth near `uv_cup_fk` (YOLO cup + warm/AWB cream-white rim ellipse fallback)
    dets = dct.tp._YOLO.detect(head_rgb, conf_th=0.14)
    best_cup = None
    best_d = 1e9
    for d in dets:
        if int(d["cls"]) not in (41, 45, 75):
            continue
        x1, y1, x2, y2 = [float(v) for v in d["bbox"]]
        um = 0.5 * (x1 + x2)
        vm = y1 + 0.16 * (y2 - y1)
        dist_fk = math.hypot(um - uv_cup_fk[0], (0.5 * (y1 + y2)) - (uv_cup_fk[1] + 24.0))
        if dist_fk <= 175.0 and dist_fk < best_d:
            best_d = dist_fk
            best_cup = {"source": "head_yolo_held_cup", "conf": round(float(d["conf"]), 3), "uv_mouth": [round(um, 1), round(vm, 1)], "bbox": [round(x1, 1), round(y1, 1), round(x2, 1), round(y2, 1)]}

    if best_cup is None:
        hsv = cv2.cvtColor(head_rgb, cv2.COLOR_RGB2HSV)
        r_i = head_rgb[:, :, 0].astype(np.int16)
        g_i = head_rgb[:, :, 1].astype(np.int16)
        b_i = head_rgb[:, :, 2].astype(np.int16)
        x0 = max(0, int(round(uv_cup_fk[0] - 115)))
        x1 = min(W, int(round(uv_cup_fk[0] + 115)))
        y0 = max(0, int(round(uv_cup_fk[1] - 75)))
        y1 = min(H, int(round(uv_cup_fk[1] + 115)))
        if x1 - x0 >= 40 and y1 - y0 >= 40:
            roi_s = hsv[y0:y1, x0:x1, 1]
            roi_v = hsv[y0:y1, x0:x1, 2]
            roi_rb = r_i[y0:y1, x0:x1] - b_i[y0:y1, x0:x1]
            roi_rg = r_i[y0:y1, x0:x1] - g_i[y0:y1, x0:x1]
            cream = (
                ((roi_s >= 4) & (roi_s <= 46) & (roi_v >= 162) & (roi_rb >= 2) & (roi_rb <= 23) & (roi_rg <= 13))
                | ((roi_s <= 21) & (roi_v >= 196) & (roi_rb >= -14) & (roi_rb <= 23) & (roi_rg >= -3) & (roi_rg <= 12))
            ).astype(np.uint8)
            cream = cv2.morphologyEx(cream, cv2.MORPH_OPEN, np.ones((5, 5), np.uint8))
            cream = cv2.morphologyEx(cream, cv2.MORPH_CLOSE, np.ones((11, 11), np.uint8))
            nl, _, st, _ = cv2.connectedComponentsWithStats(cream)
            best_a = 0
            for i in range(1, nl):
                cx_i, cy_i, cw_i, ch_i, ca_i = [int(v) for v in st[i]]
                if ca_i >= 550 and 32 <= cw_i <= 145 and ch_i >= 22 and ca_i > best_a:
                    best_a = ca_i
                    um = float(x0 + cx_i + 0.5 * cw_i)
                    vm = float(y0 + cy_i + min(0.24 * ch_i, 18.0))
                    best_cup = {"source": "head_cream_held_cup", "area": ca_i, "uv_mouth": [round(um, 1), round(vm, 1)], "bbox": [x0 + cx_i, y0 + cy_i, x0 + cx_i + cw_i, y0 + cy_i + ch_i]}

    pt_mouth_hd = None
    o_cam0, _ = aik.head_uv_to_chassis_ray(320.0, 240.0, gimbal_pan, gimbal_tilt)
    s_cup_fk = float(np.linalg.norm(mouth_hd_fk - o_cam0))
    if best_cup is not None:
        om, dm = aik.head_uv_to_chassis_ray(best_cup["uv_mouth"][0], best_cup["uv_mouth"][1], gimbal_pan, gimbal_tilt)
        dm_u = dm / max(float(np.linalg.norm(dm)), 1e-9)
        pt_mouth_hd = om + s_cup_fk * dm_u
        m_rkb_vis = np.array([float(pt_mouth_hd[0] - b_base_hd[0]), float(pt_mouth_hd[1] - b_base_hd[1])], dtype=float)
        if float(np.linalg.norm(m_rkb_vis - mouth_rk_b_fk[:2])) <= 0.11:
            out["cup_found"] = True
            out["cup_det"] = best_cup
            out["mouth_xy_rk_b_head"] = [round(float(m_rkb_vis[0]), 4), round(float(m_rkb_vis[1]), 4)]

    # 2) If Left Arm B is hovering above, detect held `black_block` (dark faces + blue `3M` sticker text!) in `Head`
    if cur_b5 is not None:
        p_blk_rk = held_block_fk_b(cur_b5)
        blk_hd_fk = b_base_hd + p_blk_rk
        uv_blk_fk = _project_floor_xyz_to_head_uv(blk_hd_fk, gimbal_pan, gimbal_tilt)
        s_blk_fk = float(np.linalg.norm(blk_hd_fk - o_cam0))
        out["uv_blk_fk"] = [round(float(v), 1) for v in uv_blk_fk]
        gray = cv2.cvtColor(head_rgb, cv2.COLOR_RGB2GRAY)
        hsv_b = cv2.cvtColor(head_rgb, cv2.COLOR_RGB2HSV)
        bx0 = max(0, int(round(uv_blk_fk[0] - 90)))
        bx1 = min(W, int(round(uv_blk_fk[0] + 90)))
        v_cap = int(round(best_cup["uv_mouth"][1] - 28)) if best_cup is not None else (H - 40)
        by0 = max(0, int(round(uv_blk_fk[1] - 80)))
        by1 = min(max(by0 + 20, v_cap), int(round(uv_blk_fk[1] + 85)))
        pt_blk_hd = blk_hd_fk
        if bx1 - bx0 >= 24 and by1 - by0 >= 20:
            roi_rgb = head_rgb[by0:by1, bx0:bx1]
            roi_g = gray[by0:by1, bx0:bx1]
            roi_s = hsv_b[by0:by1, bx0:bx1, 1]
            blue_3m = ((roi_rgb[:, :, 2].astype(np.int16) - roi_rgb[:, :, 0].astype(np.int16)) >= 32) & (roi_rgb[:, :, 2] >= 105)
            dark_b = (((roi_g < 78) & (roi_s <= 95)) | blue_3m).astype(np.uint8)
            dark_b = cv2.morphologyEx(dark_b, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
            dark_b = cv2.morphologyEx(dark_b, cv2.MORPH_CLOSE, np.ones((9, 9), np.uint8))
            nl_b, lbl_b, st_b, cents_b = cv2.connectedComponentsWithStats(dark_b)
            best_bi, best_bsc = 0, -1e9
            for bi in range(1, nl_b):
                rx_b, ry_b, rw_b, rh_b, ra_b = [int(v) for v in st_b[bi]]
                if not (45 <= ra_b <= 6500 and rw_b >= 6 and rh_b >= 6 and max(rw_b, rh_b) <= 125):
                    continue
                pad_m = np.zeros_like(dark_b)
                pad_m[lbl_b == bi] = 1
                ring_b = (cv2.dilate(pad_m, np.ones((13, 13), np.uint8)) > 0) & (pad_m == 0)
                if int(ring_b.sum()) < 15 or float((roi_g[ring_b] >= 140).mean()) < 0.16:
                    continue
                ub_i = float(bx0 + cents_b[bi][0])
                vb_i = float(by0 + cents_b[bi][1])
                sc_b = float(ra_b) - 4.0 * math.hypot(ub_i - uv_blk_fk[0], vb_i - uv_blk_fk[1])
                if sc_b > best_bsc:
                    best_bsc = sc_b
                    best_bi = bi
            if best_bi > 0:
                ub_det = float(bx0 + cents_b[best_bi][0])
                vb_det = float(by0 + cents_b[best_bi][1])
                ob_r, db_r = aik.head_uv_to_chassis_ray(ub_det, vb_det, gimbal_pan, gimbal_tilt)
                db_u = db_r / max(float(np.linalg.norm(db_r)), 1e-9)
                pt_blk_hd = ob_r + s_blk_fk * db_u
                out["block_found"] = True
                out["uv_blk_det"] = [round(ub_det, 1), round(vb_det, 1)]
        if pt_mouth_hd is not None and out["cup_found"]:
            diff_xy = pt_mouth_hd[:2] - pt_blk_hd[:2]
            if float(np.linalg.norm(diff_xy)) <= 0.11:
                out["differential_err_xy_m"] = [round(float(diff_xy[0]), 4), round(float(diff_xy[1]), 4)]
    return out


def detect_table_block_and_cup_scene(head_rgb, gimbal_pan, gimbal_tilt):
    tb = detect_table_and_black_block_head_cal(head_rgb, gimbal_pan, gimbal_tilt)
    cup = detect_table_paper_cup_head(head_rgb, gimbal_pan, gimbal_tilt)
    return {"table_and_block": tb, "paper_cup": cup}


def _set_gimbal_anti_backlash(sess, pan, tilt, cur_gimbal=None, speed=330):
    """Always approach target gimbal `tilt` from ABOVE (`tilt - 38 -> tilt`, downward with gravity)
    so upward tilt gear backlash (`e.g. 2233 -> 2205` after Stage 3) NEVER biases Head X depth by -5 cm!
    """
    gp_t, gt_t = int(pan), int(tilt)
    if cur_gimbal is not None and int(cur_gimbal[1]) > gt_t - 4:
        sess.call({"op": "set_gimbal", "pan": gp_t, "tilt": max(2060, gt_t - 38), "speed": int(speed), "release": False})
        time.sleep(0.08)
    rg = sess.call({"op": "set_gimbal", "pan": gp_t, "tilt": gt_t, "speed": int(speed), "release": False})
    time.sleep(0.12)
    return rg["gimbal"]


def _micro_shift_base_checked(sess, nav_state, dx_des, dy_des, speed_mps=0.032):
    """Execute a gentle, LiDAR + 3D visual-table-polygon checked holonomic omni-base micro-adjustment (`dx_m, dy_m`)
    so the robot base actively cooperates forward/backward/left/right with Left Arm B and Right Arm A!
    """
    st_l = sess.call({"op": "state", "with_lidar": True, "lidar_dur": 0.24})
    pts_l = dct.parse_lidar_chassis_points(st_l.get("lidar_hex", ""))
    nav_state.fuse_lidar_scan(pts_l, refine_icp=False)
    surf_l = dct.measure_lidar_front_surfaces(pts_l)
    raw_min_x = surf_l.get("min_front_x_m")
    lidar_min_x = float(raw_min_x) if raw_min_x is not None else 0.34

    # Also enforce clearance against the 3D visual wooden-table near-robot edge (in case 2D LiDAR shoots under the tabletop!)
    table_min_x = 0.42
    if getattr(nav_state, "table_poly_world", None):
        tbl_ch = [nav_state.world_to_chassis_xy(pt) for pt in nav_state.table_poly_world]
        near_pts = [float(p[0]) for p in tbl_ch if abs(float(p[1])) <= 0.32 and float(p[0]) >= 0.16]
        if near_pts:
            table_min_x = min(near_pts)

    max_fwd_lidar = max(0.0, lidar_min_x - (dct.CHASSIS_FRONT_BUMPER_X + 0.036))
    max_fwd_table = max(0.0, table_min_x - (dct.CHASSIS_FRONT_BUMPER_X + 0.030))
    max_fwd = min(max_fwd_lidar, max_fwd_table)
    dx_use = max(-0.22, min(max_fwd, float(dx_des)))
    dy_use = max(-0.24, min(0.24, float(dy_des)))
    if math.hypot(dx_use, dy_use) < 0.010:
        return None
    return tbc.drive_and_track(sess, nav_state, dx_m=dx_use, dy_m=dy_use, speed_mps=float(speed_mps))


# ---------------------------------------------------------------------------
# 4. Stage 1: Left Arm B Progressive Closed-Loop Tabletop `black_block` Pick (`左臂夹住前方黑色方块`)
# ---------------------------------------------------------------------------
def stage_left_arm_pick_table_block(sess, hub, nav_state, out_dir):
    out_dir.mkdir(parents=True, exist_ok=True)
    st0 = sess.call({"op": "state", "with_lidar": True, "lidar_dur": 0.28})
    if hasattr(sess, "live_cup_hold_a"):
        delattr(sess, "live_cup_hold_a")
    pts0 = dct.parse_lidar_chassis_points(st0.get("lidar_hex", ""))
    nav_state.fuse_lidar_scan(pts0, refine_icp=False)

    # Pre-park any arm left across the chest or in carry pose from previous stop so Head has a 100% unoccluded table view
    a0 = st0["arm_a_pos6"][:5]
    if int(a0[0]) < 1720 or int(a0[1]) > 1320 or int(a0[3]) < 2380:
        hi_a = [max(1200, min(2800, int(a0[0]))), min(int(a0[1]), 1180), min(3122, max(int(a0[2]), 2880)), 2250, J5_A_HORIZONTAL_JAWS]
        move_arm_checked(sess, "A", [hi_a, PARK_HOME_A], cruise_speed=88, tol=20, grip_cap=280, max_step=135)
        sess.call({"op": "grip_close", "arm": "A", "goal": GRIP_REST_CLOSED_A, "load_thresh": 50, "squeeze": 6, "torque_cap": 240})
    b0 = st0["arm_b_pos6"][:5]
    if int(b0[0]) > 2250 or int(b0[1]) > 1350 or int(b0[2]) > 2925 or abs(int(b0[4]) - J5_B_HORIZONTAL_JAWS) > 250:
        hi_b = [max(1200, min(2980, int(b0[0]))), min(int(b0[1]), 1200), min(2915, max(int(b0[2]), 2780)), 2450, J5_B_HORIZONTAL_JAWS]
        move_arm_checked(sess, "B", [hi_b, [2058, 1080, 2900, 2520, J5_B_HORIZONTAL_JAWS]], cruise_speed=88, tol=20, grip_cap=300, max_step=135)

    def _scan_head_for_block():
        hub.use_wrist("head")
        st_cur = sess.call({"op": "state", "with_lidar": False})
        cur_g = tuple(st_cur["gimbal"])
        c_hint = None
        seen = set()
        for gp, gt in [(1956, 2205), cur_g, (1825, 2215), (2065, 2225)]:
            key = (int(round(gp / 25)), int(round(gt / 25)))
            if key in seen:
                continue
            seen.add(key)
            if max(abs(int(st_cur["gimbal"][0]) - int(gp)), abs(int(st_cur["gimbal"][1]) - int(gt))) > 8 or int(st_cur["gimbal"][1]) > int(gt) + 3:
                gp, gt = _set_gimbal_anti_backlash(sess, gp, gt, cur_gimbal=st_cur["gimbal"], speed=330)
                st_cur["gimbal"] = [gp, gt]
            snap = hub.snapshot(fresh=True, max_wait=1.2)
            info = detect_table_and_black_block_head_cal(snap["head_rgb"], gp, gt)
            c_inf = detect_table_paper_cup_head(snap["head_rgb"], gp, gt)
            if c_inf.get("found") and c_hint is None:
                c_hint = c_inf
            if info.get("table_found") and info.get("table_poly_chassis_m"):
                nav_state.table_poly_world = nav_state.chassis_to_world_xy(info["table_poly_chassis_m"]).tolist()
            if info.get("glass_baseboard_chassis_m"):
                nav_state.glass_wall_world = nav_state.chassis_to_world_xy(info["glass_baseboard_chassis_m"]).tolist()
            if info.get("block_found"):
                return info, c_hint, (gp, gt), snap
        return None, c_hint, cur_g, None

    det_info, cup_info0, used_gimbal, snap0 = _scan_head_for_block()
    if snap0 and snap0.get("head_jpg"):
        (out_dir / f"01a-left-block-scan-{used_gimbal[0]}-head.jpg").write_bytes(snap0["head_jpg"])
    if not det_info or not det_info.get("block_found"):
        raise RuntimeError("No black block detected on the front wooden table in Head camera views")

    x_rk_b, y_rk_b = det_info["block"]["rkin_b_xy_m"]
    last_head_blk_uv = det_info["block"]["uv"]
    axis_yaw = float(det_info["block"].get("axis_yaw_rad") or 0.0)
    blk_aspect = float(det_info["block"].get("aspect") or 1.0)
    base_align_steps = []

    # 1.2) Active Omni-Base Pre-Docking (`底盘前后左右主动微调`) into Left Arm B's sweet spot + Table Working Distance!
    tbl_pts0 = [float(p[0]) for p in (det_info.get("table_poly_chassis_m") or []) if abs(float(p[1])) <= 0.30 and float(p[0]) >= 0.16]
    tbl_near_x0 = min(tbl_pts0) if tbl_pts0 else 0.270
    r_rk0 = math.hypot(x_rk_b, y_rk_b)
    for pd_it in range(2):
        r_rk0 = math.hypot(x_rk_b, y_rk_b)
        outside_sweet = (
            not (LEFT_BLOCK_RK_X_WINDOW[0] <= x_rk_b <= LEFT_BLOCK_RK_X_WINDOW[1])
            or not (LEFT_BLOCK_RK_Y_WINDOW[0] <= y_rk_b <= LEFT_BLOCK_RK_Y_WINDOW[1])
            or not (LEFT_BLOCK_RK_R_WINDOW[0] <= r_rk0 <= LEFT_BLOCK_RK_R_WINDOW[1])
            or (tbl_near_x0 > 0.292 and x_rk_b > 0.235)
        )
        if not outside_sweet:
            break
        dx_need = x_rk_b - LEFT_BLOCK_RK_TARGET_XY[0]
        if tbl_near_x0 > 0.292 and x_rk_b > 0.235:
            dx_need = max(dx_need, min(0.15, tbl_near_x0 - 0.270))
        dy_need = (y_rk_b - LEFT_BLOCK_RK_TARGET_XY[1]) / 0.88 if abs(y_rk_b - LEFT_BLOCK_RK_TARGET_XY[1]) > 0.024 else 0.0
        r_sh = _micro_shift_base_checked(sess, nav_state, dx_need, dy_need, speed_mps=0.035)
        if r_sh is None:
            break
        base_align_steps.append({"phase": f"pre_dock_{pd_it}", "drive": r_sh})
        odom = r_sh.get("odom") or [0.0, 0.0, 0.0]
        x_rk_b -= float(odom[0])
        y_rk_b -= float(odom[1])
        if cup_info0 and cup_info0.get("found"):
            cup_info0["rkin_a_xy_m"][0] -= float(odom[0])
            cup_info0["rkin_a_xy_m"][1] -= float(odom[1])
            cup_info0["xyz_waist_chassis_m"][0] -= float(odom[0])
            cup_info0["xyz_waist_chassis_m"][1] -= float(odom[1])
        re_info, re_cup, used_gimbal, snap_re = _scan_head_for_block()
        if snap_re and snap_re.get("head_jpg"):
            (out_dir / "01b-left-block-after-align-head.jpg").write_bytes(snap_re["head_jpg"])
        if re_cup and re_cup.get("found"):
            cup_info0 = re_cup
        if re_info and re_info.get("block_found"):
            x_rk_b, y_rk_b = re_info["block"]["rkin_b_xy_m"]
            last_head_blk_uv = re_info["block"]["uv"]
            axis_yaw = float(re_info["block"].get("axis_yaw_rad") or axis_yaw)
            blk_aspect = float(re_info["block"].get("aspect") or blk_aspect)
            tbl_pts_re = [float(p[0]) for p in (re_info.get("table_poly_chassis_m") or []) if abs(float(p[1])) <= 0.30 and float(p[0]) >= 0.16]
            tbl_near_x0 = min(tbl_pts_re) if tbl_pts_re else max(0.24, tbl_near_x0 - float(odom[0]))

    # 1.3) Fast, Fluid Free-Air 3D Pinch-Pocket Hover Alignment (`Head + LeftWrist`) + Smart Pre-Checked Base Assist + Pure Vertical Plunge
    g_after = 0
    servo_trace = []
    last_w_det = None
    px_blk, py_blk = jaw36_xy_to_pinch_xy_b(x_rk_b, y_rk_b)
    hub.use_wrist("lwrist")
    for attempt in range(3):
        sess.call({"op": "grip_open", "arm": "B", "goal": GRIP_OPEN_BLOCK_B})
        if attempt == 0:
            move_arm_checked(sess, "B", TABLE_HIGH_BRIDGE_B, cruise_speed=105, tol=20, grip_cap=340, max_step=155)
            cur_b5 = list(TABLE_HIGH_BRIDGE_B[-1])
        else:
            st_retry = sess.call({"op": "state", "with_lidar": False})
            cur_b5 = st_retry["arm_b_pos6"][:5]

        j5_goal = compute_arm_b_block_j5_ticks(x_rk_b, y_rk_b, axis_yaw, aspect_ratio=blk_aspect)
        px_cmd, py_cmd = float(px_blk), float(py_blk)

        # --- Phase A: Fast Free-Air Hover Alignment (`z_pinch = -0.1440 m`, active high-FOV search if off-top, ZERO blind plunge!) ---
        hover_base_shifts = 0
        fwd_bumper_saturated = False
        lwrist_locked_on = False
        for h_it in range(4):
            px_cmd = max(0.205, min(0.332, px_cmd))
            py_cmd = max(-0.195, min(0.015, py_cmd))
            q_hov, _, _ = solve_pinch_pocket_ik_b([px_cmd, py_cmd, Z_PINCH_MID_HOVER_RK_B], pitch_deg=-68.0, j5_ticks=j5_goal, seed_pos5=cur_b5)
            mv_hov = move_arm_checked(sess, "B", [q_hov], cruise_speed=92, tol=11, grip_cap=340, max_step=125)
            cur_b5 = mv_hov["pos"][:5]
            time.sleep(0.05)

            snap_h = hub.snapshot(fresh=True, max_wait=0.75, include_both_wrists=False)
            if snap_h.get("lwrist_jpg"):
                (out_dir / f"01c-lwrist-hover6cm-try{attempt}-it{h_it}.jpg").write_bytes(snap_h["lwrist_jpg"])
            det_h = detect_black_block_on_wood_wrist(snap_h.get("lwrist_rgb"), prefer_uv=LWRIST_MID_REF_UV)
            if det_h is None and not lwrist_locked_on:
                # Active High-FOV Free-Air Search (`z_pinch = -0.102 m`, +10.8 cm above wood -> 50% wider forward view!)
                for s_idx, (sdx, sdy) in enumerate(((0.046, 0.0), (0.032, -0.032), (0.032, 0.032))):
                    px_s = max(0.220, min(0.322, px_cmd + sdx))
                    py_s = max(-0.190, min(0.012, py_cmd + sdy))
                    q_srch, _, _ = solve_pinch_pocket_ik_b([px_s, py_s, -0.1020], pitch_deg=-62.0, j5_ticks=j5_goal, seed_pos5=cur_b5)
                    mv_srch = move_arm_checked(sess, "B", [q_srch], cruise_speed=90, tol=16, grip_cap=340, max_step=125)
                    cur_b5 = mv_srch["pos"][:5]
                    time.sleep(0.05)
                    snap_s = hub.snapshot(fresh=True, max_wait=0.75, include_both_wrists=False)
                    if snap_s.get("lwrist_jpg"):
                        (out_dir / f"01c-lwrist-search-try{attempt}-s{s_idx}.jpg").write_bytes(snap_s["lwrist_jpg"])
                    det_s = detect_black_block_on_wood_wrist(snap_s.get("lwrist_rgb"), prefer_uv=LWRIST_HIGH_REF_UV)
                    if det_s is not None:
                        det_h = det_s
                        last_head_blk_uv = None
                        servo_trace.append({"attempt": attempt, "stage": f"high_fov_search_s{s_idx}", "uv": det_s["uv"]})
                        break
            if det_h is None:
                break

            lwrist_locked_on = True
            last_w_det = det_h
            p_act_h = pinch_pocket_fk_b(cur_b5)
            dx_s, dy_s, tgt_uv, err_px, raw_err = compute_lwrist_hover_pinch_step_b(cur_b5, det_h["uv"], gain=0.82, max_step_m=0.045)
            px_blk = float(p_act_h[0] + raw_err[0])
            py_blk = float(p_act_h[1] + raw_err[1])

            # Fuse `Head + LeftWrist` 3D stereo depth triangulation on initial hover frame (`h_it == 0`)
            stereo_blk = None
            if h_it == 0 and last_head_blk_uv is not None and hover_base_shifts == 0:
                stereo_blk = fuse_head_and_lwrist_block_depth_b(last_head_blk_uv, used_gimbal, cur_b5, det_h["uv"])
                if stereo_blk is not None:
                    sx_p, sy_p = jaw36_xy_to_pinch_xy_b(*stereo_blk["rkin_b_xy_m"])
                    if math.hypot(sx_p - px_blk, sy_p - py_blk) <= 0.042:
                        px_blk = 0.85 * px_blk + 0.15 * sx_p
                        py_blk = 0.85 * py_blk + 0.15 * sy_p

            x_est_j36, y_est_j36 = pinch_xy_to_jaw36_xy_b(px_blk, py_blk)
            servo_trace.append({
                "attempt": attempt,
                "stage": f"hover6cm_it{h_it}",
                "uv": det_h["uv"],
                "target_uv": tgt_uv,
                "err_px": err_px,
                "raw_err_m": raw_err,
                "pinch_blk_est": [round(px_blk, 4), round(py_blk, 4)],
                "jaw36_est": [round(x_est_j36, 4), round(y_est_j36, 4)],
                "head_lwrist_stereo": stereo_blk,
            })

            # Bidirectional (`±dx, ±dy`) Omni-Base Cooperation when `LeftWrist` sees the block too close, too far, or off-axis!
            dx_base_want = x_est_j36 - LEFT_BLOCK_RK_TARGET_XY[0]
            dy_base_want = (y_est_j36 - LEFT_BLOCK_RK_TARGET_XY[1]) / 0.88 if abs(y_est_j36 - LEFT_BLOCK_RK_TARGET_XY[1]) > 0.026 else 0.0
            need_base = (x_est_j36 > 0.270 and not fwd_bumper_saturated) or (x_est_j36 < 0.220) or (y_est_j36 < -0.112) or (y_est_j36 > 0.005)
            if (hover_base_shifts < 1) and need_base and math.hypot(dx_base_want, dy_base_want) >= 0.016:
                q_safe_air, _, _ = solve_pinch_pocket_ik_b(
                    [max(0.225, min(0.285, px_cmd)), max(-0.155, min(-0.010, py_cmd)), Z_PINCH_HIGH_HOVER_RK_B],
                    pitch_deg=-62.0, j5_ticks=j5_goal, seed_pos5=cur_b5,
                )
                mv_air = move_arm_checked(sess, "B", [q_safe_air], cruise_speed=92, tol=16, grip_cap=340, max_step=125)
                cur_b5 = mv_air["pos"][:5]
                r_dyn = _micro_shift_base_checked(sess, nav_state, dx_base_want, dy_base_want, speed_mps=0.034)
                hover_base_shifts += 1
                if r_dyn is not None:
                    base_align_steps.append({"phase": f"hover_base_micro_try{attempt}_{hover_base_shifts}", "drive": r_dyn})
                    odom_d = r_dyn.get("odom") or [0.0, 0.0, 0.0]
                    if dx_base_want > 0.020 and float(odom_d[0]) < 0.65 * dx_base_want:
                        fwd_bumper_saturated = True
                    px_blk -= float(odom_d[0])
                    py_blk -= float(odom_d[1])
                    px_cmd, py_cmd = px_blk, py_blk
                    last_head_blk_uv = None
                    if cup_info0 and cup_info0.get("found"):
                        cup_info0["rkin_a_xy_m"][0] -= float(odom_d[0])
                        cup_info0["rkin_a_xy_m"][1] -= float(odom_d[1])
                        cup_info0["xyz_waist_chassis_m"][0] -= float(odom_d[0])
                        cup_info0["xyz_waist_chassis_m"][1] -= float(odom_d[1])
                    continue
                fwd_bumper_saturated = True

            if math.hypot(raw_err[0], raw_err[1]) <= 0.0060:
                break
            # Memoryless damped 3D step + J2 forward gravity-droop feedforward (`150242` eliminated 1.0 cm hover steady-state lag!)
            fwd_ff = 0.0045 if float(raw_err[0]) > 0.005 else 0.0
            px_cmd = float(p_act_h[0] + 0.90 * raw_err[0] + fwd_ff)
            py_cmd = float(p_act_h[1] + 0.82 * raw_err[1])

        # STRICT SAFETY GUARD: NEVER plunge blindly into empty wood if `LeftWrist` has not visually locked onto the block!
        if not lwrist_locked_on:
            servo_trace.append({"attempt": attempt, "stage": "skip_blind_plunge_relocate"})
            if attempt < 2:
                move_arm_checked(sess, "B", [TABLE_HIGH_BRIDGE_B[1], TABLE_HIGH_BRIDGE_B[0]], cruise_speed=95, tol=20, grip_cap=320)
                re_m, re_c, used_gimbal, snap_m_hd = _scan_head_for_block()
                hub.use_wrist("lwrist")
                if snap_m_hd and snap_m_hd.get("head_jpg"):
                    (out_dir / f"01e-retry{attempt+1}-relocate-head.jpg").write_bytes(snap_m_hd["head_jpg"])
                if re_c and re_c.get("found"):
                    cup_info0 = re_c
                if re_m and re_m.get("block_found"):
                    x_rk_b, y_rk_b = re_m["block"]["rkin_b_xy_m"]
                    px_blk, py_blk = jaw36_xy_to_pinch_xy_b(x_rk_b, y_rk_b)
                    last_head_blk_uv = re_m["block"]["uv"]
                r_ret0 = _micro_shift_base_checked(
                    sess, nav_state,
                    max(x_rk_b - LEFT_BLOCK_RK_TARGET_XY[0], 0.035),
                    (y_rk_b - LEFT_BLOCK_RK_TARGET_XY[1]) / 0.88,
                    speed_mps=0.032,
                )
                if r_ret0 is not None:
                    base_align_steps.append({"phase": f"no_lwrist_relocate_{attempt+1}", "drive": r_ret0})
                    od0 = r_ret0.get("odom") or [0.0, 0.0, 0.0]
                    x_rk_b -= float(od0[0])
                    y_rk_b -= float(od0[1])
                    px_blk -= float(od0[0])
                    py_blk -= float(od0[1])
                    if cup_info0 and cup_info0.get("found"):
                        cup_info0["rkin_a_xy_m"][0] -= float(od0[0])
                        cup_info0["rkin_a_xy_m"][1] -= float(od0[1])
                        cup_info0["xyz_waist_chassis_m"][0] -= float(od0[0])
                        cup_info0["xyz_waist_chassis_m"][1] -= float(od0[1])
                move_arm_checked(sess, "B", TABLE_HIGH_BRIDGE_B, cruise_speed=95, tol=20, grip_cap=330, max_step=145)
            continue

        # --- Phase B: 4-Slice Locked-(X,Y) Cartesian Vertical Plunge Stopping +2.51 cm Kinematic (>+1.2 cm Physical) ABOVE Wood! ---
        # Advance `+1.20 cm` forward (`+0.95 cm` further forward than `150242`'s `+0.25 cm`!) to center jaws squarely on the black block!
        px_plunge = max(0.205, min(0.334, float(px_blk + 0.0120)))
        py_plunge = max(-0.195, min(0.015, float(py_blk)))
        z_pinch_grasp = Z_PINCH_GRASP_ABOVE_WOOD_RK_B - (0.0025 if attempt >= 1 else 0.0)
        plunge_kfs = []
        seed_pl = cur_b5
        err_g, pitch_g = 0.0, -72.0
        for z_sl in (-0.1530, Z_PINCH_PRE_SEAT_RK_B, -0.1755, z_pinch_grasp):
            q_sl, err_g, pitch_g = solve_pinch_pocket_ik_b([px_plunge, py_plunge, z_sl], pitch_deg=-72.0, j5_ticks=j5_goal, seed_pos5=seed_pl)
            plunge_kfs.append(q_sl)
            seed_pl = q_sl
        q_grasp = plunge_kfs[-1]
        mv_plunge = move_arm_checked(
            sess, "B", plunge_kfs,
            cruise_speed=56, tol=11, grip_cap=380, contact_guard=True, thresh=310, max_step=55,
        )

        # Close gripper IMMEDIATELY upon landing at `q_grasp` (ZERO computation pause before clamping!)
        grip_res = sess.call({
            "op": "grip_close",
            "arm": "B",
            "goal": GRIP_CLOSE_BLOCK_B,
            "load_thresh": 70,
            "squeeze": 26,
            "torque_cap": 450,
            "step_sz": 18,
        })
        j_grasp_b = lpt.get_arm_b_native().jaw({str(i): int(q_grasp[i - 1]) for i in range(1, 6)})
        x_locked, y_locked = float(j_grasp_b[0]), float(j_grasp_b[1])
        x_rk_b, y_rk_b = x_locked, y_locked
        servo_trace.append({
            "attempt": attempt,
            "stage": "vertical_plunge_above_wood",
            "z_pinch_grasp_m": round(z_pinch_grasp, 4),
            "wood_clearance_mm": round((z_pinch_grasp - Z_PINCH_TABLE_RK_B) * 1000.0, 1),
            "locked_pinch_xy": [round(px_blk, 4), round(py_blk, 4)],
            "locked_xy": [round(x_locked, 4), round(y_locked, 4)],
            "contact_stopped": bool(mv_plunge.get("contact_stopped")),
        })
        g_info = grip_res.get("grip") or {}
        g_close_pos = int(g_info.get("pos") or grip_res.get("pos", [0] * 6)[5])
        close_load = int(g_info.get("load") or 0)

        # Pure vertical lift +8.2 cm straight off tabletop FIRST (`q_lift1`), then verify held block via Encoder + `LeftWrist`!
        q_lift1, _, _ = solve_arm_pose_ik("B", [x_locked, y_locked, -0.0820], pitch_deg=-62.0, j5_ticks=j5_goal, seed_pos5=q_grasp)
        mv_lift1 = move_arm_checked(sess, "B", [q_lift1], cruise_speed=82, tol=18, grip_cap=450, grip_hold=BLOCK_GRIP_HOLD_B, max_step=110)
        g_after1 = int(mv_lift1["pos"][5])
        time.sleep(0.06)
        snap_verify = hub.snapshot(fresh=True, max_wait=0.75, include_both_wrists=False)
        if snap_verify.get("lwrist_jpg"):
            (out_dir / f"01d-lwrist-held-verify-try{attempt}.jpg").write_bytes(snap_verify["lwrist_jpg"])
        held_chk = verify_held_block_in_lwrist_and_encoder(snap_verify.get("lwrist_rgb"), g_close_pos, g_after1, close_load)

        q_lift2, _, _ = solve_arm_pose_ik("B", [x_locked, y_locked, -0.0150], pitch_deg=-44.0, j5_ticks=J5_B_HORIZONTAL_JAWS, seed_pos5=q_lift1)
        mv_lift2 = move_arm_checked(sess, "B", [q_lift2], cruise_speed=88, tol=20, grip_cap=450, grip_hold=BLOCK_GRIP_HOLD_B, max_step=115)
        g_after = int(mv_lift2["pos"][5])
        held_chk2 = verify_held_block_in_lwrist_and_encoder(snap_verify.get("lwrist_rgb"), g_close_pos, g_after, close_load)
        servo_trace.append({"attempt": attempt, "stage": "held_verify", "check1": held_chk, "check2": held_chk2})

        if held_chk["held"] and int(g_after) >= 2070:
            fold_b_kfs = [TABLE_HIGH_BRIDGE_B[1], TABLE_HIGH_BRIDGE_B[0], LEFT_HOLD_BLOCK_B]
            move_arm_checked(sess, "B", fold_b_kfs, cruise_speed=105, tol=20, grip_cap=450, grip_hold=BLOCK_GRIP_HOLD_B, max_step=145)
            hub.use_wrist("head")
            snap_done = hub.snapshot(fresh=True, max_wait=1.1)
            if snap_done.get("head_jpg"):
                (out_dir / "01d-left-block-picked-head.jpg").write_bytes(snap_done["head_jpg"])
            target_ch = [round(x_locked + float(mcl.B_IN_CHASSIS[0]), 4), round(y_locked + float(mcl.B_IN_CHASSIS[1]), 4), round(TABLE_BLOCK_Z_HEAD_M, 4)]
            return {
                "ok": True,
                "attempt": attempt + 1,
                "initial_head_gimbal": list(used_gimbal),
                "initial_cup_hint": cup_info0,
                "base_align_steps": base_align_steps,
                "lwrist_refined": len(servo_trace) > 0,
                "lwrist_det": last_w_det,
                "lwrist_servo_trace": servo_trace,
                "target_block_rkin_b_xy_m": [round(x_locked, 4), round(y_locked, 4)],
                "target_block_chassis_m": target_ch,
                "grasp_q5_b": q_grasp,
                "grasp_ik_err_mm": round(err_g, 2),
                "grasp_pitch_deg": round(pitch_g, 2),
                "grip": g_info,
                "held_verify": held_chk2,
                "held_j6_b": g_after,
            }

        # Truly empty jaws (`g_after < 2073` & no block in jaws): open jaws, re-localize with `Head + LeftWrist` + micro-shift base!
        sess.call({"op": "grip_open", "arm": "B", "goal": GRIP_OPEN_BLOCK_B})
        q_retry_hover, _, _ = solve_pinch_pocket_ik_b([px_blk, py_blk, Z_PINCH_MID_HOVER_RK_B], pitch_deg=-68.0, j5_ticks=j5_goal, seed_pos5=q_lift2)
        mv_rh = move_arm_checked(sess, "B", [q_retry_hover], cruise_speed=84, tol=16, grip_cap=340, max_step=120)
        cur_rh5 = mv_rh["pos"][:5]
        if attempt < 2:
            time.sleep(0.06)
            snap_rh = hub.snapshot(fresh=True, max_wait=0.75, include_both_wrists=False)
            det_rh = detect_black_block_on_wood_wrist(snap_rh.get("lwrist_rgb"), prefer_uv=LWRIST_MID_REF_UV)
            if det_rh is not None:
                _, _, _, _, raw_rh = compute_lwrist_hover_pinch_step_b(cur_rh5, det_rh["uv"], gain=1.0, max_step_m=0.055)
                p_rh = pinch_pocket_fk_b(cur_rh5)
                px_blk = float(p_rh[0] + raw_rh[0])
                py_blk = float(p_rh[1] + raw_rh[1])
                x_rk_b, y_rk_b = pinch_xy_to_jaw36_xy_b(px_blk, py_blk)
            else:
                move_arm_checked(sess, "B", [TABLE_HIGH_BRIDGE_B[1], TABLE_HIGH_BRIDGE_B[0]], cruise_speed=95, tol=20, grip_cap=320)
                re_m, re_c, used_gimbal, snap_m_hd = _scan_head_for_block()
                hub.use_wrist("lwrist")
                if snap_m_hd and snap_m_hd.get("head_jpg"):
                    (out_dir / f"01e-retry{attempt+1}-relocate-head.jpg").write_bytes(snap_m_hd["head_jpg"])
                if re_c and re_c.get("found"):
                    cup_info0 = re_c
                if re_m and re_m.get("block_found"):
                    x_rk_b, y_rk_b = re_m["block"]["rkin_b_xy_m"]
                    px_blk, py_blk = jaw36_xy_to_pinch_xy_b(x_rk_b, y_rk_b)
                    last_head_blk_uv = re_m["block"]["uv"]
                    axis_yaw = float(re_m["block"].get("axis_yaw_rad") or axis_yaw)
                    blk_aspect = float(re_m["block"].get("aspect") or blk_aspect)
                move_arm_checked(sess, "B", TABLE_HIGH_BRIDGE_B, cruise_speed=95, tol=20, grip_cap=330, max_step=145)

            r_ret = _micro_shift_base_checked(
                sess,
                nav_state,
                x_rk_b - LEFT_BLOCK_RK_TARGET_XY[0],
                (y_rk_b - LEFT_BLOCK_RK_TARGET_XY[1]) / 0.88,
                speed_mps=0.030,
            )
            if r_ret is not None:
                base_align_steps.append({"phase": f"retry{attempt+1}_base_micro", "drive": r_ret})
                odom_r = r_ret.get("odom") or [0.0, 0.0, 0.0]
                x_rk_b -= float(odom_r[0])
                y_rk_b -= float(odom_r[1])
                px_blk -= float(odom_r[0])
                py_blk -= float(odom_r[1])
                last_head_blk_uv = None
                if cup_info0 and cup_info0.get("found"):
                    cup_info0["rkin_a_xy_m"][0] -= float(odom_r[0])
                    cup_info0["rkin_a_xy_m"][1] -= float(odom_r[1])
                    cup_info0["xyz_waist_chassis_m"][0] -= float(odom_r[0])
                    cup_info0["xyz_waist_chassis_m"][1] -= float(odom_r[1])

    move_arm_checked(sess, "B", [TABLE_HIGH_BRIDGE_B[0], PARK_WATCH_B], cruise_speed=105, tol=22, grip_cap=320)
    sess.call({"op": "grip_close", "arm": "B", "goal": GRIP_REST_CLOSED_B, "load_thresh": 50, "squeeze": 6, "torque_cap": 260})
    hub.use_wrist("head")
    raise RuntimeError(f"Left Arm B tabletop black-block grasp failed after 3 closed-loop attempts (J6_B={g_after} < {MIN_HELD_BLOCK_J6_B})")


# ---------------------------------------------------------------------------
# 5. Stage 2: Right Arm A Progressive Closed-Loop Tabletop `paper_cup` Pick (`之后右臂夹住纸杯`)
# ---------------------------------------------------------------------------
def stage_right_arm_pick_table_cup(sess, hub, nav_state, out_dir, cup_hint=None):
    out_dir.mkdir(parents=True, exist_ok=True)

    def _scan_head_for_cup():
        hub.use_wrist("head")
        gimbals = [(1956, 2205), (2068, 2205), (2140, 2215), (1850, 2210)]
        if cup_hint and cup_hint.get("found") and cup_hint.get("head_ray_waist_xy_m"):
            hx, hy = cup_hint["head_ray_waist_xy_m"]
            gp_h, gt_h = tbc.aim_gimbal_at_chassis_xyz([hx, hy, TABLE_CUP_WAIST_Z_HEAD_M])
            gimbals.insert(0, (max(1830, min(2100, int(gp_h))), max(2202, min(2235, int(gt_h)))))
        st_cg = sess.call({"op": "state", "with_lidar": False})
        cur_cg = st_cg["gimbal"]
        seen = set()
        for gp, gt in gimbals:
            key = (int(round(gp / 25)), int(round(gt / 25)))
            if key in seen:
                continue
            seen.add(key)
            gp_a, gt_a = _set_gimbal_anti_backlash(sess, gp, gt, cur_gimbal=cur_cg, speed=330)
            cur_cg = [gp_a, gt_a]
            snap = hub.snapshot(fresh=True, max_wait=1.2)
            loc = detect_table_paper_cup_head(snap["head_rgb"], gp_a, gt_a)
            if loc.get("found"):
                # Only gently unclip if detected cup genuinely touches Head image border (`<= 18` or `>= 622`),
                # clamping pan to `[1820, 2120]` (`105448` verified `[1956..2068]`) so oblique-pan tilt never biases X!
                hd_det = loc.get("head_det") or {}
                bx1, by1, bx2, by2 = hd_det.get("bbox") or [200.0, 200.0, 440.0, 360.0]
                border_clipped = (float(bx1) <= 18.0) or (float(bx2) >= 622.0) or (float(by1) <= 12.0)
                if border_clipped:
                    hx_c, hy_c = loc["head_ray_waist_xy_m"]
                    gp_c, gt_c = tbc.aim_gimbal_at_chassis_xyz([hx_c, hy_c, TABLE_CUP_WAIST_Z_HEAD_M])
                    gp_c = max(1820, min(2120, int(gp_c)))
                    if max(abs(int(gp_c) - int(gp_a)), abs(int(gt_c) - int(gt_a))) >= 18:
                        rg_c = sess.call({"op": "set_gimbal", "pan": int(gp_c), "tilt": int(gt_c), "speed": 330, "release": False})
                        gp_c2, gt_c2 = rg_c["gimbal"]
                        time.sleep(0.12)
                        snap_c = hub.snapshot(fresh=True, max_wait=1.2)
                        loc_c = detect_table_paper_cup_head(snap_c["head_rgb"], gp_c2, gt_c2)
                        if loc_c.get("found"):
                            return loc_c, (gp_c2, gt_c2), snap_c
                return loc, (gp_a, gt_a), snap
        return None, (1956, 2205), None

    cup_loc, used_g_cup, snap_c0 = _scan_head_for_cup()
    if snap_c0 and snap_c0.get("head_jpg"):
        (out_dir / f"02a-right-cup-scan-{used_g_cup[0]}-head.jpg").write_bytes(snap_c0["head_jpg"])
    if not cup_loc or not cup_loc.get("found"):
        raise RuntimeError("Standing paper cup not detected on the wooden table in Head camera")

    x_rk_a, y_rk_a = cup_loc["rkin_a_xy_m"]
    base_align_steps = []

    # 2.2) Active Omni-Base Pre-Docking (`底盘前后左右主动微调`) into Right Arm A's horizontal-waist sweet spot `(0.252, +0.065) m`
    r_a0 = math.hypot(x_rk_a, y_rk_a)
    outside_sweet = (
        not (RIGHT_CUP_RK_X_WINDOW[0] <= x_rk_a <= RIGHT_CUP_RK_X_WINDOW[1])
        or not (RIGHT_CUP_RK_Y_WINDOW[0] <= y_rk_a <= RIGHT_CUP_RK_Y_WINDOW[1])
        or not (RIGHT_CUP_RK_R_WINDOW[0] <= r_a0 <= RIGHT_CUP_RK_R_WINDOW[1])
    )
    if outside_sweet:
        dx_s = x_rk_a - RIGHT_CUP_RK_TARGET_XY[0]
        dy_s = (y_rk_a - RIGHT_CUP_RK_TARGET_XY[1]) / 0.88 if abs(y_rk_a - RIGHT_CUP_RK_TARGET_XY[1]) > 0.028 else 0.0
        r_sh = _micro_shift_base_checked(sess, nav_state, dx_s, dy_s, speed_mps=0.032)
        if r_sh is not None:
            base_align_steps.append({"phase": "pre_dock_cup", "drive": r_sh})
            odom_c = r_sh.get("odom") or [0.0, 0.0, 0.0]
            x_rk_a -= float(odom_c[0])
            y_rk_a -= float(odom_c[1])
            if cup_hint and cup_hint.get("found") and cup_hint.get("head_ray_waist_xy_m"):
                cup_hint = dict(cup_hint)
                hx_prev = float(cup_hint["head_ray_waist_xy_m"][0])
                sl_c = HEAD_TABLE_NEAR_DEPTH_SLOPE if hx_prev < HEAD_CUP_X_REF_M else HEAD_TABLE_DEPTH_SLOPE
                cup_hint["head_ray_waist_xy_m"] = [
                    hx_prev - float(odom_c[0]) / sl_c,
                    cup_hint["head_ray_waist_xy_m"][1] - float(odom_c[1]),
                ]
            re_cup, used_g_cup, snap_rc = _scan_head_for_cup()
            if snap_rc and snap_rc.get("head_jpg"):
                (out_dir / "02b-right-cup-after-align-head.jpg").write_bytes(snap_rc["head_jpg"])
            if re_cup and re_cup.get("found"):
                x_rk_a, y_rk_a = re_cup["rkin_a_xy_m"]

    # 2.3) Gravity-Compensated Horizontal Upper-Middle Waist Approach (`z_rk_A = +0.020 -> -0.018 -> -0.0275 m`):
    #      - Preserves the clean unoccluded `Head` radial prior `r_head_clean` (NEVER calling `Head` while unfolded Arm A occludes it!)
    #      - Uses damped rotational wrist-camera gain `(1 + r/0.105)*396 px/rad` (ZERO left-right wagging!)
    #      - Uses true unclipped `368 px` cup-width depth + `+1.2 cm` full waist embrace (ZERO stopping short of cup!)
    g_after = 0
    rw_servo_trace = []
    last_rw_det = None
    hub.use_wrist("rwrist")
    for attempt in range(3):
        sess.call({"op": "grip_open", "arm": "A", "goal": GRIP_OPEN_CUP_WAIST_A})
        move_arm_checked(sess, "A", CUP_HIGH_BRIDGE_A, cruise_speed=102, tol=18, grip_cap=310, max_step=155)
        cur_a5 = list(CUP_HIGH_BRIDGE_A[-1])

        ang_c = math.atan2(y_rk_a, x_rk_a)
        r_head_clean = math.hypot(x_rk_a, y_rk_a)
        r_cup = max(0.212, min(0.325, r_head_clean + (0.014 * attempt)))
        cup_base_shifts = 0
        cup_fwd_saturated = False

        # --- Phase 2A: Elevated Horizontal Standoff (`-4.2 cm` radially behind cup, `z_rk_A = +0.012 m`, `pitch = -8.0 deg`) ---
        for s1_it in range(3):
            r_std1 = max(0.194, min(0.276, r_cup - 0.042))
            q_std1, _, _ = solve_arm_pose_ik(
                "A",
                [r_std1 * math.cos(ang_c), r_std1 * math.sin(ang_c), TABLE_CUP_STD1_Z_RK_A],
                pitch_deg=TABLE_CUP_STD1_PITCH_DEG,
                j5_ticks=J5_A_HORIZONTAL_JAWS,
                seed_pos5=cur_a5,
            )
            mv_s1 = move_arm_checked(sess, "A", [q_std1], cruise_speed=88, tol=15, grip_cap=310, max_step=125)
            cur_a5 = mv_s1["pos"][:5]
            time.sleep(0.05)

            snap_rw1 = hub.snapshot(fresh=True, max_wait=0.75, include_both_wrists=False)
            if snap_rw1.get("rwrist_jpg"):
                (out_dir / f"02c-rwrist-cup-std1-try{attempt}-it{s1_it}.jpg").write_bytes(snap_rw1["rwrist_jpg"])
            rw_cup1 = detect_cup_waist_in_rwrist(snap_rw1.get("rwrist_rgb"))

            if rw_cup1 is None:
                rw_servo_trace.append({"attempt": attempt, "stage": f"std1_it{s1_it}", "det": None, "r_head_clean": round(r_head_clean, 4)})
                break

            last_rw_det = rw_cup1
            jaw_a_now = aik.get_arm_a().jaw({str(i): int(cur_a5[i - 1]) for i in range(1, 6)})
            r_std1_actual = math.hypot(float(jaw_a_now[0]), float(jaw_a_now[1]))
            dz_above = max(0.0, float(jaw_a_now[2] - TABLE_CUP_WAIST_Z_RK_A))
            aln1 = compute_rwrist_cup_alignment_a(rw_cup1, r_std1_actual, dz_above_grasp=dz_above)
            du_px = aln1["du_px"]

            dr_w = 0.0
            if aln1["r_cup_w"] is not None:
                r_target_1 = float(aln1["r_cup_w"])
                if abs(r_head_clean - r_target_1) <= 0.048:
                    r_target_1 = 0.65 * r_target_1 + 0.35 * r_head_clean
                r_target_1 = max(r_head_clean - 0.022, min(r_head_clean + 0.024, r_target_1))
                dr_w = max(-0.032, min(0.038, 0.78 * (r_target_1 - r_cup)))
                r_cup = max(0.208, min(0.312, r_cup + dr_w))

            # Damped rotational wrist-camera gain: rotating J1 translates camera by `r*d_theta` AND rotates optical axis by `d_theta`!
            px_per_rad1 = (1.0 + r_std1_actual / 0.105) * 396.0
            d_ang = max(math.radians(-7.5), min(math.radians(7.5), -0.75 * (du_px / px_per_rad1))) if abs(du_px) > 11.0 else 0.0
            ang_c += d_ang
            x_rk_a, y_rk_a = r_cup * math.cos(ang_c), r_cup * math.sin(ang_c)
            rw_servo_trace.append({
                "attempt": attempt,
                "stage": f"std1_it{s1_it}",
                "src": rw_cup1.get("source"),
                "uv": rw_cup1["uv"],
                "left_u": rw_cup1.get("left_u"),
                "w_px": rw_cup1.get("width_px"),
                "align": aln1,
                "r_head_clean": round(r_head_clean, 4),
                "dr_w": round(dr_w, 4),
                "d_ang_deg": round(math.degrees(d_ang), 2),
                "r_cup": round(r_cup, 4),
            })

            # Bidirectional (`±dx, ±dy`) Omni-Base Cooperation when cup is radially too close (`r_cup < 0.256`), too far (`r_cup > 0.288`), or off-axis!
            need_cup_base = ((r_cup > 0.288 or x_rk_a > 0.282) and not cup_fwd_saturated) or (r_cup < 0.256 or x_rk_a < 0.246) or (y_rk_a < 0.008) or (y_rk_a > 0.118)
            if (cup_base_shifts < 1) and need_cup_base:
                q_air_hold, _, _ = solve_arm_pose_ik(
                    "A",
                    [max(0.205, min(0.250, r_std1 * math.cos(ang_c))), r_std1 * math.sin(ang_c), 0.0350],
                    pitch_deg=-3.0,
                    j5_ticks=J5_A_HORIZONTAL_JAWS,
                    seed_pos5=cur_a5,
                )
                mv_air = move_arm_checked(sess, "A", [q_air_hold], cruise_speed=88, tol=16, grip_cap=300, max_step=120)
                cur_a5 = mv_air["pos"][:5]
                dx_cb = x_rk_a - RIGHT_CUP_RK_TARGET_XY[0]
                dy_cb = (y_rk_a - RIGHT_CUP_RK_TARGET_XY[1]) / 0.88 if abs(y_rk_a - RIGHT_CUP_RK_TARGET_XY[1]) > 0.024 else 0.0
                r_cdyn = _micro_shift_base_checked(sess, nav_state, dx_cb, dy_cb, speed_mps=0.034)
                cup_base_shifts += 1
                if r_cdyn is not None:
                    base_align_steps.append({"phase": f"cup_hover_base_micro_try{attempt}_{cup_base_shifts}", "drive": r_cdyn})
                    odom_cd = r_cdyn.get("odom") or [0.0, 0.0, 0.0]
                    if dx_cb > 0.020 and float(odom_cd[0]) < 0.65 * dx_cb:
                        cup_fwd_saturated = True
                    x_rk_a -= float(odom_cd[0])
                    y_rk_a -= float(odom_cd[1])
                    ang_c = math.atan2(y_rk_a, x_rk_a)
                    r_cup = max(0.215, min(0.315, math.hypot(x_rk_a, y_rk_a)))
                    r_head_clean = max(0.215, min(0.315, math.hypot(r_head_clean * math.cos(ang_c) - float(odom_cd[0]), r_head_clean * math.sin(ang_c) - float(odom_cd[1]))))
                    continue
                cup_fwd_saturated = True

            if abs(du_px) <= 15.0 and abs(dr_w) <= 0.0065:
                break

        # --- Phase 2B: Close Free-Air Horizontal Check (`-2.2 cm` standoff behind cup, `tol=8` decisive left-jaw clearance `left_u >= 348`!) ---
        for s2_it in range(3):
            r_std2 = max(0.198, min(0.284, r_cup - 0.022))
            q_std2, _, _ = solve_arm_pose_ik(
                "A",
                [r_std2 * math.cos(ang_c), r_std2 * math.sin(ang_c), TABLE_CUP_STD2_Z_RK_A],
                pitch_deg=TABLE_CUP_STD2_PITCH_DEG,
                j5_ticks=J5_A_HORIZONTAL_JAWS,
                seed_pos5=cur_a5,
            )
            mv_s2 = move_arm_checked(sess, "A", [q_std2], cruise_speed=72, tol=8, grip_cap=310, max_step=95)
            cur_a5 = mv_s2["pos"][:5]
            time.sleep(0.05)

            snap_rw2 = hub.snapshot(fresh=True, max_wait=0.75, include_both_wrists=False)
            if snap_rw2.get("rwrist_jpg"):
                (out_dir / f"02c-rwrist-cup-std2-try{attempt}-it{s2_it}.jpg").write_bytes(snap_rw2["rwrist_jpg"])
            rw_cup2 = detect_cup_waist_in_rwrist(snap_rw2.get("rwrist_rgb"))
            if rw_cup2 is None:
                break
            last_rw_det = rw_cup2
            jaw_a_s2 = aik.get_arm_a().jaw({str(i): int(cur_a5[i - 1]) for i in range(1, 6)})
            r_s2_actual = math.hypot(float(jaw_a_s2[0]), float(jaw_a_s2[1]))
            aln2 = compute_rwrist_cup_alignment_a(rw_cup2, r_s2_actual, dz_above_grasp=max(0.0, float(jaw_a_s2[2] - TABLE_CUP_WAIST_Z_RK_A)))
            du2 = float(aln2["du_px"])
            left_u2 = float(rw_cup2.get("left_u", 360.0))
            if left_u2 < 346.0:
                # Decisive anti-jaw-collision nudge (`161009` `left_u=317` must clear `u=325` fixed left jaw before gliding in!)
                du2 = min(du2, 1.35 * (left_u2 - 368.0))
            dr2 = 0.0
            # Only refine `r_cup` when full unclipped cup is still ahead (`bbox[3] < 468`); if cup already fills bottom pocket, do NOT advance!
            cup_already_in_pocket = bool(rw_cup2.get("right_clipped")) or (float((rw_cup2.get("bbox") or [0, 0, 0, 0])[3]) >= 468.0)
            if aln2["r_cup_w"] is not None and not cup_already_in_pocket:
                r_tgt2 = max(r_head_clean - 0.020, min(r_head_clean + 0.026, float(aln2["r_cup_w"])))
                dr2 = max(-0.012, min(0.020, 0.65 * (r_tgt2 - r_cup)))
                r_cup = max(0.215, min(0.296, r_cup + dr2))
            px_per_rad2 = (1.0 + r_s2_actual / 0.095) * 396.0
            d_ang2 = max(math.radians(-5.5), min(math.radians(5.5), -0.82 * (du2 / px_per_rad2))) if (abs(du2) > 11.0 or left_u2 < 344.0) else 0.0
            rw_servo_trace.append({
                "attempt": attempt,
                "stage": f"std2_it{s2_it}",
                "src": rw_cup2.get("source"),
                "uv": rw_cup2["uv"],
                "left_u": rw_cup2.get("left_u"),
                "w_px": rw_cup2.get("width_px"),
                "in_pocket": cup_already_in_pocket,
                "du2": round(du2, 1),
                "dr2": round(dr2, 4),
                "d_ang2_deg": round(math.degrees(d_ang2), 2),
                "r_cup": round(r_cup, 4),
            })
            if abs(du2) <= 13.5 and abs(dr2) <= 0.0045 and left_u2 >= 346.0:
                break
            ang_c += d_ang2

        # --- Phase 2C: Full Bottom-Base Horizontal Glide (`z_rk_A = -0.0710 m`, `+3.4 cm` compensating `G_TCP=-3.6 cm` so cup seats squarely in jaw pads!) ---
        r_pre_glide = max(0.198, min(0.286, r_cup - 0.016))
        q_waist_pre, _, _ = solve_arm_pose_ik(
            "A",
            [r_pre_glide * math.cos(ang_c), r_pre_glide * math.sin(ang_c), TABLE_CUP_WAIST_Z_RK_A],
            pitch_deg=TABLE_CUP_WAIST_PITCH_DEG,
            j5_ticks=J5_A_HORIZONTAL_JAWS,
            seed_pos5=cur_a5,
        )
        r_seat = min(0.312, r_cup + 0.034)
        x_rk_a, y_rk_a = r_seat * math.cos(ang_c), r_seat * math.sin(ang_c)
        q_waist, err_w, pitch_w = solve_arm_pose_ik(
            "A",
            [x_rk_a, y_rk_a, TABLE_CUP_WAIST_Z_RK_A],
            pitch_deg=TABLE_CUP_WAIST_PITCH_DEG,
            j5_ticks=J5_A_HORIZONTAL_JAWS,
            seed_pos5=q_waist_pre,
        )
        move_arm_checked(sess, "A", [q_waist_pre, q_waist], cruise_speed=50, tol=12, grip_cap=240, contact_guard=True, thresh=255, max_step=60)

        # Two-stage firm-yet-non-crushing bottom-base cup close:
        #   1) Smoothly pre-close through empty air (`2015 -> 1435`, ~7.4 cm wide) past `J6_A ~ 1542` unloaded linkage friction!
        #   2) Firm-gentle contact close (`1435 -> ~1310`) right onto the solid bottom disk of the paper cup!
        sess.call({
            "op": "grip_close",
            "arm": "A",
            "goal": GRIP_PRECLOSE_CUP_AIR_A,
            "load_thresh": 92,
            "squeeze": 0,
            "torque_cap": 235,
            "step_sz": 22,
        })
        grip_res = sess.call({
            "op": "grip_close",
            "arm": "A",
            "goal": GRIP_CLOSE_CUP_WAIST_A,
            "load_thresh": 38,
            "squeeze": 6,
            "torque_cap": 185,
            "step_sz": 11,
        })
        g_info = grip_res.get("grip") or {}
        g_close_a = int(g_info.get("pos") or grip_res.get("pos", [0] * 6)[5])
        close_captured_cup = MIN_HELD_CUP_WAIST_J6_A <= g_close_a <= MAX_HELD_CUP_WAIST_J6_A
        live_cup_hold = (
            {
                "min_goal": max(1235, g_close_a - 8),
                "squeeze": 4,
                "relief": 4,
                "torque_cap": 185,
            }
            if close_captured_cup
            else None
        )
        if live_cup_hold is not None:
            sess.live_cup_hold_a = live_cup_hold

        # Lift straight vertically +10.3 cm off tabletop keeping cup dead-upright (`pitch = -2.0 deg`)!
        q_lift, _, _ = solve_arm_pose_ik(
            "A",
            [max(0.205, x_rk_a - 0.012), y_rk_a, TABLE_CUP_LIFT_Z_RK_A],
            pitch_deg=-2.0,
            j5_ticks=J5_A_HORIZONTAL_JAWS,
            seed_pos5=q_waist,
        )
        mv_lift = move_arm_checked(sess, "A", [q_lift], cruise_speed=78, tol=18, grip_cap=190, grip_hold=live_cup_hold, max_step=105)
        g_after = int(mv_lift["pos"][5])

        if close_captured_cup and (MIN_HELD_CUP_WAIST_J6_A <= g_after <= MAX_HELD_CUP_WAIST_J6_A):
            hub.use_wrist("head")
            time.sleep(0.25)
            snap_done = hub.snapshot(fresh=True, max_wait=1.8)
            if snap_done.get("head_jpg"):
                (out_dir / "02d-both-block-and-cup-held-head.jpg").write_bytes(snap_done["head_jpg"])
            return {
                "ok": True,
                "attempt": attempt + 1,
                "base_align_steps": base_align_steps,
                "rwrist_refined": len(rw_servo_trace) > 0,
                "rwrist_det": last_rw_det,
                "rwrist_servo_trace": rw_servo_trace,
                "target_cup_rkin_a_xy_m": [round(x_rk_a, 4), round(y_rk_a, 4)],
                "target_cup_waist_chassis_m": [round(x_rk_a + float(mcl.A_IN_CHASSIS[0]), 4), round(y_rk_a + float(mcl.A_IN_CHASSIS[1]), 4), round(TABLE_CUP_WAIST_Z_HEAD_M, 4)],
                "grasp_q5_a": q_waist,
                "grasp_ik_err_mm": round(err_w, 2),
                "grasp_pitch_deg": round(pitch_w, 2),
                "grip": g_info,
                "held_j6_a": g_after,
            }

        # Missed: open jaws, retract radially straight back `-5 cm` FIRST (never sweeping sideways into the standing cup!),
        # re-scan with centered Head, micro-shift omni-base if needed, and retry!
        sess.call({"op": "grip_open", "arm": "A", "goal": GRIP_OPEN_CUP_WAIST_A})
        r_ret_safe = max(0.194, r_cup - 0.050)
        q_ret_safe, _, _ = solve_arm_pose_ik(
            "A", [r_ret_safe * math.cos(ang_c), r_ret_safe * math.sin(ang_c), TABLE_CUP_STD1_Z_RK_A],
            pitch_deg=TABLE_CUP_STD1_PITCH_DEG, j5_ticks=J5_A_HORIZONTAL_JAWS, seed_pos5=q_waist,
        )
        move_arm_checked(sess, "A", [q_ret_safe] + list(reversed(CUP_HIGH_BRIDGE_A[:-1])), cruise_speed=92, tol=20, grip_cap=290)
        if attempt < 2:
            re_c2, used_g_cup, snap_rc2 = _scan_head_for_cup()
            if snap_rc2 and snap_rc2.get("head_jpg"):
                (out_dir / f"02e-cup-retry{attempt+1}-relocate-head.jpg").write_bytes(snap_rc2["head_jpg"])
            if re_c2 and re_c2.get("found"):
                x_rk_a, y_rk_a = re_c2["rkin_a_xy_m"]
                r_cret = _micro_shift_base_checked(
                    sess, nav_state,
                    x_rk_a - RIGHT_CUP_RK_TARGET_XY[0],
                    (y_rk_a - RIGHT_CUP_RK_TARGET_XY[1]) / 0.86 if abs(y_rk_a - RIGHT_CUP_RK_TARGET_XY[1]) > 0.025 else 0.0,
                    speed_mps=0.030,
                )
                if r_cret is not None:
                    base_align_steps.append({"phase": f"cup_retry{attempt+1}_base_micro", "drive": r_cret})
                    odom_cr = r_cret.get("odom") or [0.0, 0.0, 0.0]
                    x_rk_a -= float(odom_cr[0])
                    y_rk_a -= float(odom_cr[1])

    move_arm_checked(sess, "A", [CUP_HIGH_BRIDGE_A[0], PARK_HOME_A], cruise_speed=100, tol=22, grip_cap=280)
    sess.call({"op": "grip_close", "arm": "A", "goal": GRIP_REST_CLOSED_A, "load_thresh": 50, "squeeze": 6, "torque_cap": 250})
    raise RuntimeError(f"Right Arm A tabletop paper-cup waist grasp failed after 3 closed-loop attempts (J6_A={g_after})")


# ---------------------------------------------------------------------------
# 6. Stage 3: Bimanual In-Air Handover (`左手把方块放到纸杯里`)
# ---------------------------------------------------------------------------
def stage_bimanual_place_block_into_cup(sess, hub, nav_state, out_dir, back_clear_table_m=0.18):
    """Back `-18 cm` clear of the wooden table, move Right Arm A holding the upright `paper_cup` smoothly to the
    further-forward, lower center-view pose `CUP_RECEIVE_FORWARD_A = [1492, 2310, 2395, 1452, 2092]` (`x_ch ~ 0.294 m`),
    localize & verify alignment using BOTH `Head` bird's-eye differential vision (`185 px` vertical separation, zero occlusion!)
    AND high-altitude `+9.6 cm` `LeftWrist` full-circle rim vision, confirm centered (`<= 7 mm`) BEFORE descending gently
    to `+6.4 cm` elevated release height (white jaws `+6.8 cm` clear above cup rim!), drop `black_block` straight into the cup,
    fold Left Arm B to `PARK_WATCH_B`, and fold Right Arm A upright along `CUP_FOLD_UPRIGHT_KFS_A` to `CUP_WITH_BLOCK_CARRY_A`.
    """
    out_dir.mkdir(parents=True, exist_ok=True)

    # 3.1) Step straight back `-18 cm` clear of the wooden table so forward handover at `x_ch = 0.294 m` has >12 cm table clearance!
    back_drive = None
    if float(back_clear_table_m) >= 0.02:
        back_drive = tbc.drive_and_track(sess, nav_state, dx_m=-float(back_clear_table_m), dy_m=0.0, speed_mps=0.040)

    # 3.2) Move Right Arm A smoothly & dead-upright (`pitch ~ -4 deg`) directly to `CUP_RECEIVE_FORWARD_A`!
    cup_hold = getattr(sess, "live_cup_hold_a", CUP_GRIP_HOLD_A)
    st_a = sess.call({"op": "state", "with_lidar": False})
    cur_a0 = st_a["arm_a_pos6"][:5]
    cur_gim = st_a["gimbal"]
    mid_fwd_a = [
        int(round(0.5 * (int(cur_a0[0]) + CUP_RECEIVE_FORWARD_A[0]))),
        int(round(0.5 * (int(cur_a0[1]) + CUP_RECEIVE_FORWARD_A[1]))),
        int(round(0.5 * (int(cur_a0[2]) + CUP_RECEIVE_FORWARD_A[2]))),
        int(round(0.5 * (int(cur_a0[3]) + CUP_RECEIVE_FORWARD_A[3]))),
        2092,
    ]
    mv_rec_a = move_arm_checked(
        sess, "A", [mid_fwd_a, CUP_RECEIVE_FORWARD_A],
        cruise_speed=76, tol=9, grip_cap=190, grip_hold=cup_hold, max_step=110,
    )
    actual_a5 = mv_rec_a["pos"][:5]

    # 3.2b) Unoccluded `Head` Bird's-Eye 3D Cup-Mouth Localization BEFORE Left Arm B enters the view!
    hub.use_wrist("head")
    gp_m, gt_m = _set_gimbal_anti_backlash(sess, 1935, 2230, cur_gimbal=cur_gim, speed=330)
    cur_gim = [gp_m, gt_m]
    time.sleep(0.18)
    snap_rec = hub.snapshot(fresh=True, max_wait=1.6)
    if snap_rec.get("head_jpg"):
        (out_dir / "03a-cup-receive-pose-head.jpg").write_bytes(snap_rec["head_jpg"])
    hd_pre = detect_held_cup_and_block_in_head(snap_rec.get("head_rgb"), gp_m, gt_m, actual_a5, cur_b5=None)
    mouth_fk = hd_pre["mouth_rk_b_fk"]
    z_mouth_live = float(mouth_fk[2])
    z_hover_blk = round(z_mouth_live + 0.102, 4)   # +10.2 cm HIGH above cup rim!
    z_drop_blk = round(z_mouth_live + 0.064, 4)    # +6.4 cm HIGH above cup rim (+6.8 cm jaw clearance above rim!)

    if hd_pre.get("cup_found") and hd_pre.get("mouth_xy_rk_b_head"):
        hx_m, hy_m = hd_pre["mouth_xy_rk_b_head"]
        bx_cmd = 0.65 * float(hx_m) + 0.35 * float(mouth_fk[0])
        by_cmd = 0.65 * float(hy_m) + 0.35 * float(mouth_fk[1])
    else:
        bx_cmd, by_cmd = float(mouth_fk[0]), float(mouth_fk[1])
    bx_cmd = max(0.165, min(0.340, bx_cmd))
    by_cmd = max(-0.320, min(-0.110, by_cmd))

    # 3.3) Lift-High-First -> Horizontal J1 Turn at +14.5 cm Above Cup Rim -> Pure Vertical Lower to +10.2 cm Hover!
    #      Prevents Left Arm B's lower jaw / held block from EVER brushing the side of the held paper cup during rotation!
    q_hov0, _, _ = solve_held_block_ik_b(
        [bx_cmd, by_cmd, z_hover_blk],
        pitch_deg=-24.0,
        j5_ticks=J5_B_HORIZONTAL_JAWS,
        seed_pos5=HANDOVER_OBS_OVER_CUP_B,
    )
    q_high_left_b = list(HANDOVER_HIGH_LEFT_B)
    q_high_over_cup_b = [int(q_hov0[0]), 1035, 2585, 2610, J5_B_HORIZONTAL_JAWS]
    mv_hb = move_arm_checked(
        sess, "B", [q_high_left_b, q_high_over_cup_b, q_hov0],
        cruise_speed=92, tol=8, grip_cap=450, grip_hold=BLOCK_GRIP_HOLD_B, max_step=115,
    )
    cur_b5 = mv_hb["pos"][:5]
    bx_locked, by_locked = float(bx_cmd), float(by_cmd)
    mouth_trace = [{"stage": "head_pre_cup_locate", "head_pre": hd_pre, "z_mouth_live": round(z_mouth_live, 4)}]
    last_mouth_lw = None

    gp_align, gt_align = _set_gimbal_anti_backlash(sess, 1925, 2232, cur_gimbal=cur_gim, speed=330)
    cur_gim = [gp_align, gt_align]

    for m_it in range(4):
        # (A) Bird's-Eye `Head` Differential Block-to-Cup Measurement (`170+ px` vertical separation, ZERO self-occlusion!)
        hub.use_wrist("head")
        time.sleep(0.16)
        snap_hd_al = hub.snapshot(fresh=True, max_wait=1.4)
        if snap_hd_al.get("head_jpg"):
            (out_dir / f"03b-head-align-it{m_it}.jpg").write_bytes(snap_hd_al["head_jpg"])
        hd_al = detect_held_cup_and_block_in_head(snap_hd_al.get("head_rgb"), gp_align, gt_align, actual_a5, cur_b5=cur_b5)
        hd_diff = hd_al.get("differential_err_xy_m")

        # (B) High-Altitude `+9.4 cm` `LeftWrist` Full-Circle Cup-Mouth Measurement!
        hub.use_wrist("lwrist")
        time.sleep(0.14)
        snap_lw_cup = hub.snapshot(fresh=True, max_wait=0.95, include_both_wrists=False)
        if snap_lw_cup.get("lwrist_jpg"):
            if m_it == 0:
                (out_dir / "03b-lwrist-over-held-cup.jpg").write_bytes(snap_lw_cup["lwrist_jpg"])
            (out_dir / f"03b-lwrist-over-held-cup-it{m_it}.jpg").write_bytes(snap_lw_cup["lwrist_jpg"])
        mouth_lw = detect_held_cup_mouth_in_lwrist(snap_lw_cup.get("lwrist_rgb"))

        p_blk_act = held_block_fk_b(cur_b5)
        raw_err_lw = None
        tgt_uv_m, err_px_m = None, None
        if mouth_lw is not None:
            _, _, tgt_uv_cand, err_px_cand, raw_err_cand = compute_lwrist_cup_mouth_step_b(
                cur_b5, mouth_lw["uv"], z_mouth_rk_b=z_mouth_live, gain=0.90, max_step_m=0.065
            )
            est_cup_xy = [float(p_blk_act[0] + raw_err_cand[0]), float(p_blk_act[1] + raw_err_cand[1])]
            # Kinematic sanity gate: held cup in Right Arm A's closed jaws MUST lie within <= 6.2 cm of `mouth_fk`
            # (rejects background shoes/trousers or forearm links `> 9 cm` away, e.g. `154941/it0` `9.6 cm` forearm false box!)
            if math.hypot(est_cup_xy[0] - float(mouth_fk[0]), est_cup_xy[1] - float(mouth_fk[1])) <= 0.062:
                last_mouth_lw = mouth_lw
                tgt_uv_m, err_px_m, raw_err_lw = tgt_uv_cand, err_px_cand, raw_err_cand
            else:
                mouth_trace.append({"iter": m_it, "rejected_outlier_lwrist": mouth_lw, "est_cup_xy": [round(est_cup_xy[0], 4), round(est_cup_xy[1], 4)]})

        if hd_diff is not None and hd_al.get("block_found") and raw_err_lw is not None:
            # LeftWrist radial X/Y is direct overhead zero-parallax; Head lateral Y (`diff[1]`) cross-checks only when Head sees BOTH!
            fused_err = [0.30 * float(hd_diff[0]) + 0.70 * float(raw_err_lw[0]), 0.35 * float(hd_diff[1]) + 0.65 * float(raw_err_lw[1])]
            src_used = "head_plus_lwrist_fused"
        elif raw_err_lw is not None:
            fused_err = [float(raw_err_lw[0]), float(raw_err_lw[1])]
            src_used = "lwrist_high_only"
        elif hd_diff is not None and hd_al.get("block_found"):
            fused_err = [float(hd_diff[0]), float(hd_diff[1])]
            src_used = "head_differential_only"
        else:
            mouth_trace.append({"iter": m_it, "source": "none_fallback_fk"})
            break

        bx_want = float(p_blk_act[0] + fused_err[0])
        by_want = float(p_blk_act[1] + fused_err[1])
        bx_locked = max(0.165, min(0.340, bx_want))
        by_locked = max(-0.320, min(-0.110, by_want))
        err_norm_m = math.hypot(fused_err[0], fused_err[1])
        mouth_trace.append({
            "iter": m_it,
            "fusion_source": src_used,
            "head_align": hd_al,
            "lwrist_mouth": mouth_lw,
            "lwrist_target_uv": tgt_uv_m,
            "lwrist_err_px": err_px_m,
            "lwrist_raw_err_m": raw_err_lw,
            "fused_err_m": [round(fused_err[0], 4), round(fused_err[1], 4)],
            "locked_blk_xy_rk_b": [round(bx_locked, 4), round(by_locked, 4)],
        })
        lw_px_converged = (err_px_m is None) or (float(err_px_m) <= 28.0)
        if (err_norm_m <= 0.0065 and lw_px_converged) or m_it == 3:
            break

        fwd_ff_b = 0.005 if float(bx_locked - float(p_blk_act[0])) > 0.006 else 0.0
        bx_cmd = max(0.165, min(0.340, float(p_blk_act[0] + 0.92 * (bx_locked - float(p_blk_act[0])) + fwd_ff_b)))
        by_cmd = max(-0.320, min(-0.110, float(p_blk_act[1] + 0.92 * (by_locked - float(p_blk_act[1])))))
        q_hov_next, _, _ = solve_held_block_ik_b(
            [bx_cmd, by_cmd, z_hover_blk],
            pitch_deg=-25.0,
            j5_ticks=J5_B_HORIZONTAL_JAWS,
            seed_pos5=cur_b5,
        )
        mv_hb = move_arm_checked(
            sess, "B", [q_hov_next],
            cruise_speed=72, tol=7, grip_cap=450, grip_hold=BLOCK_GRIP_HOLD_B, max_step=95,
        )
        cur_b5 = mv_hb["pos"][:5]

    # 3.4) Gentle `-3.2 cm` vertical descent to `+6.2 cm` HIGH above cup rim (+7 mm forward J3 gravity-lag compensation -> dead-center in cup!)
    bx_drop = max(0.165, min(0.340, float(bx_locked + 0.0070)))
    by_drop = max(-0.320, min(-0.110, float(by_locked + 0.0020)))
    q_drop_b, err_drop_mm, pit_drop = solve_held_block_ik_b(
        [bx_drop, by_drop, z_drop_blk],
        pitch_deg=-27.0,
        j5_ticks=J5_B_HORIZONTAL_JAWS,
        seed_pos5=cur_b5,
    )
    mouth_adjust = {
        "lwrist_mouth": last_mouth_lw,
        "servo_trace": mouth_trace,
        "drop_blk_xyz_rk_b": [round(bx_drop, 4), round(by_drop, 4), z_drop_blk],
        "drop_ik_err_mm": err_drop_mm,
        "drop_pitch_deg": pit_drop,
    }

    move_arm_checked(sess, "B", [q_drop_b], cruise_speed=52, tol=9, grip_cap=450, grip_hold=BLOCK_GRIP_HOLD_B, max_step=75)
    time.sleep(0.28)

    rel_b = sess.call({"op": "grip_open", "arm": "B", "goal": GRIP_RELEASE_BLOCK_B})
    time.sleep(0.30)

    # Lift purely vertically back up to `+14.5 cm` (`q_high_ret_over_b`) FIRST before rotating `J1` back to left shoulder!
    q_lift_clear_b, _, _ = solve_held_block_ik_b(
        [bx_drop, by_drop, z_hover_blk + 0.008],
        pitch_deg=-23.0,
        j5_ticks=J5_B_HORIZONTAL_JAWS,
        seed_pos5=q_drop_b,
    )
    q_high_ret_over_b = [int(q_drop_b[0]), 1035, 2585, 2610, J5_B_HORIZONTAL_JAWS]
    retract_b_kfs = [
        q_lift_clear_b,
        q_high_ret_over_b,
        list(HANDOVER_HIGH_LEFT_B),
        PARK_WATCH_B,
    ]
    move_arm_checked(sess, "B", retract_b_kfs, cruise_speed=100, tol=20, grip_cap=320, max_step=150)
    sess.call({"op": "grip_close", "arm": "B", "goal": GRIP_REST_CLOSED_B, "load_thresh": 50, "squeeze": 6, "torque_cap": 260})

    # Fold Right Arm A holding upright `paper_cup + black_block` smoothly along upright trajectory `CUP_FOLD_UPRIGHT_KFS_A`!
    move_arm_checked(sess, "A", CUP_FOLD_UPRIGHT_KFS_A, cruise_speed=80, tol=18, grip_cap=190, grip_hold=cup_hold, max_step=115)

    hub.use_wrist("head")
    time.sleep(0.28)
    snap_after = hub.snapshot(fresh=True, max_wait=1.8)
    if snap_after.get("head_jpg"):
        (out_dir / "03c-after-block-in-cup-tucked-head.jpg").write_bytes(snap_after["head_jpg"])

    jaw_a_ch, _ = native_jaw_and_finger_dir_in_chassis("A", actual_a5)
    return {
        "ok": True,
        "back_clear_drive": back_drive,
        "cup_receive_q5_a": actual_a5,
        "cup_mouth_xyz_chassis_m": [round(float(jaw_a_ch[0]) + 0.006, 4), round(float(jaw_a_ch[1]), 4), round(float(jaw_a_ch[2]) + 0.062, 4)],
        "cup_mouth_lwrist_refinement": mouth_adjust,
        "block_drop_q5_b": q_drop_b,
        "block_released": bool(rel_b.get("grip", {}).get("opened", True)),
        "carry_q5_a": list(CUP_WITH_BLOCK_CARRY_A),
    }


# ---------------------------------------------------------------------------
# 7. Stage 4: A* Path Planning & Visual-LiDAR Docking to Left Drawer Cabinet (`再导航到左侧的柜子里`)
# ---------------------------------------------------------------------------
OMNI_ROTATE_SLIP_GAIN = 1.34
MIN_CABINET_BUMPER_CLEARANCE_M = 0.064


class FastBimanualDrawerSession(dct.BimanualDrawerSession):
    """Hardware-verified subclass from `origin/feat/nano-block-to-cup` permitting smooth single-motion continuous
    omni glides (`<= 0.72 m`, pre-gated by LiDAR clearance!) and single-motion continuous turns (`<= 115 deg`)
    without 0.12..0.22 m start-stop pauses!
    """

    def call(self, payload):
        op = payload.get("op")
        if op == "drive_step":
            dx = float(payload.get("dx_m", 0.0))
            dy = float(payload.get("dy_m", 0.0))
            dyaw = float(payload.get("dyaw_rad", 0.0))
            if math.hypot(dx, dy) > 0.72 or abs(math.degrees(dyaw)) > 115.0:
                raise ValueError(f"FastBimanualDrawerSession safety clamp exceeded: dx={dx}, dy={dy}, dyaw={dyaw}")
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
                with self.log_path.open("a", encoding="utf-8") as fp_log:
                    fp_log.write(json.dumps(rec, ensure_ascii=False) + "\n")
            if res.get("aborted"):
                raise RuntimeError(f"RPC {op} aborted: {res['aborted']}")
            return res
        return super().call(payload)


def _filter_held_cup_lidar_pts(pts_ch, holding_cup_a=True):
    """Mask Right Arm A's held upright `paper_cup` (`CUP_WITH_BLOCK_CARRY_A`, sitting at `x ~ 0.25..0.35 m, y ~ -0.28..-0.12 m`
    right in the 22 cm 2D LiDAR horizontal plane!) so `min_front_x_m` NEVER falsely reads `0.259 m` in open space (`170518` fix)!
    """
    if pts_ch is None or len(pts_ch) == 0 or not holding_cup_a:
        return pts_ch
    keep = ~((pts_ch[:, 0] < 0.375) & (pts_ch[:, 1] > -0.365) & (pts_ch[:, 1] < -0.085))
    return pts_ch[keep]


def fit_front_wall_ransac_yaw_deg(pts):
    """Hardware-verified back-wall RANSAC line fit (`x = a + slope * y`) from `origin/feat/nano-block-to-cup`:
    Excludes close-in cabinet protrusion (`< 60th percentile X - 14 cm`) when fitting the 2.5 m flat white wall
    so RANSAC NEVER bridges a diagonal step-edge from the cabinet front face to the back wall!
    """
    if pts is None or len(pts) < 10:
        return None
    cand = pts[(pts[:, 0] >= 0.20) & (pts[:, 0] <= 2.35) & (pts[:, 1] >= -0.52) & (pts[:, 1] <= 0.52)]
    if len(cand) < 10:
        return None
    wall_x_ref = float(np.percentile(cand[:, 0], 60))
    cand = cand[cand[:, 0] >= wall_x_ref - 0.14]
    if len(cand) < 10:
        return None
    cand = cand[np.argsort(cand[:, 1])]
    n = len(cand)
    stride = max(1, n // 28)
    sample_idxs = list(range(0, n, stride))

    best_inliers = None
    best_count = 0
    for ii in range(len(sample_idxs)):
        p1 = cand[sample_idxs[ii]]
        for jj in range(ii + 1, len(sample_idxs)):
            p2 = cand[sample_idxs[jj]]
            dy = float(p2[1] - p1[1])
            if dy < 0.16:
                continue
            slope = float(p2[0] - p1[0]) / dy
            if abs(slope) > 1.04:
                continue
            a = float(p1[0]) - slope * float(p1[1])
            perp = np.abs(cand[:, 0] - (a + slope * cand[:, 1])) / math.sqrt(1.0 + slope * slope)
            inl = perp <= 0.022
            cnt = int(inl.sum())
            if cnt > best_count:
                ys_in = cand[inl, 1]
                if float(ys_in.max() - ys_in.min()) >= 0.17:
                    best_count = cnt
                    best_inliers = inl

    if best_inliers is None or best_count < 8:
        return None
    inl_pts = cand[best_inliers]
    slope_ref, _ = np.polyfit(inl_pts[:, 1], inl_pts[:, 0], 1)
    yaw_deg = math.degrees(math.atan(float(slope_ref)))
    return round(yaw_deg, 2) if abs(yaw_deg) <= 46.0 else None


def measure_nearfield_cabinet_lidar(lidar_hex, holding_cup_a=True):
    """Parse YDLIDAR Tmini scan WITHOUT masking out `0.195 <= x <= 0.255 m` in front of the `0.190 m` bumper,
    while masking Right Arm A's held paper cup (`170518` fix), and measure RANSAC back-wall yaw up to 2.35 m!
    """
    if not lidar_hex:
        return {"ok": False, "n_pts": 0}
    angs, rngs = dct.ln.parse_ydlidar_tmini_packets(bytes.fromhex(lidar_hex), min_range=0.05, max_range=3.00)
    if len(angs) == 0:
        return {"ok": False, "n_pts": 0}
    pts_lid = dct.ln.scan_to_xy(angs, rngs)
    pts_ch = pts_lid + dct.LIDAR_XY_IN_CHASSIS[None, :]
    self_body = (pts_ch[:, 0] < 0.192) & (np.abs(pts_ch[:, 1]) < 0.270)
    self_arm_r = (pts_ch[:, 0] < (0.375 if holding_cup_a else 0.280)) & (pts_ch[:, 1] >= -0.365) & (pts_ch[:, 1] <= (-0.085 if holding_cup_a else -0.175))
    self_arm_l = (pts_ch[:, 0] < 0.295) & (pts_ch[:, 1] >= 0.110) & (pts_ch[:, 1] <= 0.390)
    pts = pts_ch[~(self_body | self_arm_r | self_arm_l)]

    front_corridor = pts[(pts[:, 0] >= 0.192) & (pts[:, 0] <= 1.15) & (pts[:, 1] >= -0.185) & (pts[:, 1] <= 0.195)]
    min_x = float(np.percentile(front_corridor[:, 0], 5)) if len(front_corridor) >= 4 else 1.50
    return {
        "ok": True,
        "pts": pts,
        "n_pts": int(len(pts)),
        "front_pts": int(len(front_corridor)),
        "min_front_x_m": round(min_x, 4),
        "bumper_clearance_m": round(min_x - dct.CHASSIS_FRONT_BUMPER_X, 4),
        "surface_yaw_deg": fit_front_wall_ransac_yaw_deg(pts),
    }


def _fast_omni_glide(
    sess,
    nav_state,
    dx_m=0.0,
    dy_m=0.0,
    dyaw_deg=0.0,
    speed_mps=0.125,
    min_clearance_m=MIN_CABINET_BUMPER_CLEARANCE_M,
    known_clearance_m=None,
    holding_cup_a=True,
):
    """Hardware-proven continuous omni-base glide from `origin/feat/nano-block-to-cup`:
      - Pure `dy` (`dx=0`) then pure `dx` (`dy=0`) when both axes >= 3.2 cm (eliminates 3-wheel diagonal roller scrub yaw drift!).
      - Up to 0.68 m in ONE single smooth straight glide at 0.125..0.135 m/s (eliminates choppy 12-cm stops!).
      - Falls back cleanly to `tbc.drive_and_track` on offline unit-test mock sessions.
    """
    is_fast_sess = isinstance(sess, FastBimanualDrawerSession)
    if abs(float(dyaw_deg)) >= 0.8 and math.hypot(float(dx_m), float(dy_m)) < 0.005:
        if is_fast_sess:
            res = sess.call({"op": "drive_step", "dx_m": 0.0, "dy_m": 0.0, "dyaw_rad": round(math.radians(float(dyaw_deg)), 4), "speed_mps": 0.075})
            odom = res.get("odom") or [0.0, 0.0, 0.0]
            nav_state.integrate_odom(odom[0], odom[1], odom[2])
            return [res]
        return [tbc.drive_and_track(sess, nav_state, dyaw_rad=math.radians(float(dyaw_deg)), speed_mps=0.065)]

    total = math.hypot(float(dx_m), float(dy_m))
    if total < 0.005:
        return []

    if abs(float(dx_m)) >= 0.032 and abs(float(dy_m)) >= 0.032:
        logs = []
        # CRITICAL: Always execute FORWARD (`dx_m`) FIRST before lateral (`dy_m`) so after turning +90 deg left from the
        # wooden table (leaving the wooden table on our RIGHT `-Y`), the robot advances clear of the table before moving right!
        logs.extend(
            _fast_omni_glide(
                sess, nav_state, dx_m=dx_m, dy_m=0.0,
                speed_mps=speed_mps, min_clearance_m=min_clearance_m,
                known_clearance_m=known_clearance_m, holding_cup_a=holding_cup_a,
            )
        )
        logs.extend(
            _fast_omni_glide(
                sess, nav_state, dx_m=0.0, dy_m=dy_m,
                speed_mps=min(0.115, float(speed_mps)), holding_cup_a=holding_cup_a,
            )
        )
        return logs

    if not is_fast_sess:
        return [tbc.drive_and_track(sess, nav_state, dx_m=dx_m, dy_m=dy_m, speed_mps=min(0.085, float(speed_mps)))]

    n_steps = max(1, int(math.ceil(total / 0.68)))
    sx, sy = float(dx_m) / n_steps, float(dy_m) / n_steps
    logs = []
    yaw_drift_deg = 0.0
    for step_i in range(n_steps):
        actual_sx = sx
        if actual_sx > 0.005:
            if step_i == 0 and known_clearance_m is not None:
                clr = float(known_clearance_m)
            else:
                st = sess.call({"op": "state", "with_lidar": True, "lidar_dur": 0.16})
                lid = measure_nearfield_cabinet_lidar(st.get("lidar_hex", ""), holding_cup_a=holding_cup_a)
                clr = float(lid["bumper_clearance_m"]) if (lid.get("ok") and lid["front_pts"] >= 4) else 9.9
            max_allowed_dx = clr - float(min_clearance_m)
            if max_allowed_dx <= 0.005:
                logs.append({"clamped_by_lidar": True, "clearance_m": round(clr, 4)})
                break
            actual_sx = min(actual_sx, max_allowed_dx)
        res = sess.call({
            "op": "drive_step",
            "dx_m": round(actual_sx, 4),
            "dy_m": round(sy, 4),
            "dyaw_rad": 0.0,
            "speed_mps": float(speed_mps),
        })
        odom = res.get("odom") or [0.0, 0.0, 0.0]
        nav_state.integrate_odom(odom[0], odom[1], odom[2])
        logs.append(res)
        if len(odom) >= 3:
            yaw_drift_deg += float(odom[2])
    if abs(yaw_drift_deg) >= 3.6:
        res_yc = sess.call({"op": "drive_step", "dx_m": 0.0, "dy_m": 0.0, "dyaw_rad": round(math.radians(-yaw_drift_deg), 4), "speed_mps": 0.065})
        odom_yc = res_yc.get("odom") or [0.0, 0.0, 0.0]
        nav_state.integrate_odom(odom_yc[0], odom_yc[1], odom_yc[2])
        logs.append(res_yc)
    return logs


def _square_body_to_left_wall(sess, nav_state, dock_log, holding_cup_a=True, tol_deg=2.8, max_iters=3):
    """Closed-loop 2D LiDAR RANSAC body-squaring at ~1.1..1.5 m right after turning left (`origin/feat/nano-block-to-cup`):
    Rotates in place with `OMNI_ROTATE_SLIP_GAIN = 1.34` until the front bumper is strictly parallel (`<= 2.8 deg`)
    to the left wall BEFORE driving forward!
    """
    last_yaw = None
    for sq_i in range(max_iters):
        st_w = sess.call({"op": "state", "with_lidar": True, "lidar_dur": 0.17})
        lid_w = measure_nearfield_cabinet_lidar(st_w.get("lidar_hex", ""), holding_cup_a=holding_cup_a)
        yaw = lid_w.get("surface_yaw_deg")
        last_yaw = yaw
        if yaw is None or abs(float(yaw)) <= float(tol_deg):
            dock_log.append({"phase": "wall_squared", "iter": sq_i, "surface_yaw_deg": yaw})
            break
        cmd_deg = max(-48.0, min(48.0, -float(yaw) * OMNI_ROTATE_SLIP_GAIN))
        drv_sq = _fast_omni_glide(sess, nav_state, dyaw_deg=cmd_deg, holding_cup_a=holding_cup_a)
        dock_log.append({"phase": "wall_squaring_turn", "iter": sq_i, "surface_yaw_deg": yaw, "cmd_deg": round(cmd_deg, 2), "drive": drv_sq})
    return last_yaw


def _detect_cream_cabinet_body_coarse(head_rgb, gim_pan, gim_tilt):
    """3-ms cream cabinet body + dark foam-pedestal coarse localizer (`origin/feat/nano-block-to-cup` lines 585-635):
    Provides instant far-range (`0.75..1.75 m`) cabinet lock without waiting for multi-gaze gimbal sweeps!
    """
    if head_rgb is None:
        return {"visible": False}
    hsv_h = cv2.cvtColor(head_rgb, cv2.COLOR_RGB2HSV)
    gray_h = cv2.cvtColor(head_rgb, cv2.COLOR_RGB2GRAY)
    cab_mask = (
        (hsv_h[:, :, 0] >= 14) & (hsv_h[:, :, 0] <= 42)
        & (hsv_h[:, :, 1] >= 14) & (hsv_h[:, :, 1] <= 98)
        & (hsv_h[:, :, 2] >= 118)
    )
    cab_mask[:50, :] = False
    cab_mask[185:, 475:] = False  # Mask Right Arm A + held cup on far right
    cab_mask = cv2.morphologyEx(cab_mask.astype(np.uint8) * 255, cv2.MORPH_OPEN, np.ones((7, 7), np.uint8)) > 0
    num_c, _, st_c, _ = cv2.connectedComponentsWithStats(cab_mask.astype(np.uint8))
    best_box = None
    best_area = 0
    for i in range(1, num_c):
        x, y, w, h, area = [int(v) for v in st_c[i]]
        if area < 1500 or w < 56 or h < 34 or y + h >= 468:
            continue
        # Must rest on the dark black foam pedestal directly below (`y+h .. y+h+42`) — 100% rejects wooden table / wall!
        by0, by1 = max(0, y + h - 3), min(480, y + h + 42)
        bx0, bx1 = max(0, x - 12), min(640, x + w + 12)
        foam_patch = gray_h[by0:by1, bx0:bx1]
        if foam_patch.size < 120 or float(np.mean(foam_patch < 72)) < 0.24:
            continue
        if area > best_area:
            best_area = area
            best_box = (x, y, x + w, y + h)
    if best_box is None:
        return {"visible": False}
    x0, y0, x1, y1 = best_box
    u_mid = 0.5 * (x0 + x1)
    v_up_est = y0 + 0.34 * (y1 - y0)
    oh, dh = aik.head_uv_to_chassis_ray(u_mid, v_up_est, gim_pan, gim_tilt)
    pt = aik.intersect_ray_z_plane(oh, dh, target_z_m=fp.FOAM_CABINET_UPPER_HANDLE_Z_M)
    if pt is None or not (0.35 <= float(math.hypot(pt[0], pt[1])) <= 2.15):
        return {"visible": False}
    return {
        "visible": True,
        "kind": "left_drawer_cabinet",
        "source": "cream_cabinet_body_on_foam",
        "two_handles_confirmed": False,
        "uv": [round(u_mid, 1), round(v_up_est, 1)],
        "bbox_xyxy": [x0, y0, x1, y1],
        "xyz_chassis_m": [round(float(pt[0]), 4), round(float(pt[1]), 4), fp.FOAM_CABINET_UPPER_HANDLE_Z_M],
        "distance_m": round(float(math.hypot(pt[0], pt[1])), 4),
    }


def _estimate_cabinet_front_yaw_deg(pts_ch):
    """RANSAC planar front-face yaw estimator on the left drawer cabinet / black foam pedestal (`y in [-0.08, +0.44] m`,
    `x in [0.27, 1.25] m`). Accurately measures oblique chassis angles up to +-42 deg (where a fixed 3.5 cm median band fails!).
    Returns `(yaw_deg, x_at_y015_m)` or `(None, None)`.
    """
    if pts_ch is None or len(pts_ch) < 8:
        return None, None
    roi = pts_ch[(pts_ch[:, 0] >= 0.27) & (pts_ch[:, 0] <= 1.25) & (pts_ch[:, 1] >= -0.08) & (pts_ch[:, 1] <= 0.44)]
    if len(roi) < 6:
        return None, None
    x_near = float(np.percentile(roi[:, 0], 12))
    band = roi[roi[:, 0] <= x_near + 0.20]
    if len(band) < 6 or float(band[:, 1].max() - band[:, 1].min()) < 0.075:
        return None, None
    best_inl = None
    n_b = len(band)
    step = max(1, n_b // 18)
    for i in range(0, n_b - 1, step):
        for j in range(i + 1, n_b, step):
            dy = float(band[j, 1] - band[i, 1])
            if abs(dy) < 0.065:
                continue
            m = float(band[j, 0] - band[i, 0]) / dy
            if abs(m) > 0.92:  # > 42.6 deg
                continue
            c = float(band[i, 0]) - m * float(band[i, 1])
            resid = np.abs(band[:, 0] - (m * band[:, 1] + c))
            inl = band[resid <= 0.022]
            if len(inl) >= 6 and (best_inl is None or len(inl) > len(best_inl)):
                best_inl = inl
    if best_inl is None or float(best_inl[:, 1].max() - best_inl[:, 1].min()) < 0.075:
        return None, None
    m_fit, c_fit = np.polyfit(best_inl[:, 1], best_inl[:, 0], 1)
    yaw_deg = round(math.degrees(math.atan(float(m_fit))), 2)
    x_at_015 = round(float(m_fit * 0.150 + c_fit), 4)
    return yaw_deg, x_at_015


def stage_navigate_and_dock_left_cabinet(sess, hub, nav_state, out_dir):
    """Visual-first active-tracking + fast pure-axis left-cabinet navigation & docking, combining:
      1. `111103` single continuous `+108 deg` left turn (`+90 deg` physical on 3-wheel omni rollers) + `(1955, 2295)` pre-gaze,
         WITHOUT blind wide-corridor pre-drive wall RANSAC (preventing left-side chair/desk false yaw turns!).
      2. `five_item_sort_task.dock_and_bimanual_place_block_in_drawer` active 3D Head-gimbal tracking (`az_deg -> pan_c, tilt_c`)
         so BOTH drawer handles stay centered in the Head FOV from 1.2 m down to 0.4055 m, plus lateral sanity gate rejecting
         left-side chair/bystander distractions (`hy > +0.36 m` at `hx > 0.62 m`).
      3. Pure-`dy` then pure-`dx` continuous omni glide at `0.130 m/s`, close-range protruding-cabinet parallel squaring
         (`measure_lidar_front_surfaces` `left_cabinet` yaw when `hx <= 0.64 m, |hy - 0.15| <= 0.20 m`), and fine pure-axis trim
         directly into Left Arm B's `0.4055 m` drawer-pull sweet spot!
    """
    out_dir.mkdir(parents=True, exist_ok=True)
    hub.use_wrist("head")
    dock_log = []

    st0 = sess.call({"op": "state", "with_lidar": True, "lidar_dur": 0.22})
    cur_a_carry = [int(v) for v in (st0.get("arm_a_pos6") or CUP_WITH_BLOCK_CARRY_A)[:5]]
    cur_b_carry = [int(v) for v in (st0.get("arm_b_pos6") or PARK_WATCH_B)[:5]]
    if int(cur_b_carry[1]) > 1320:
        fold_b0 = lpt.build_arm_b_fold_wps(cur_b_carry, PARK_WATCH_B)
        mv_fb0 = sess.call({"op": "move_smooth", "arm": "B", "wps": fold_b0, "cruise_speed": 120, "tol": 20, "grip_cap": 300})
        cur_b_carry = [int(v) for v in mv_fb0["pos"][:5]]
        sess.call({"op": "grip_close", "arm": "B", "goal": lpt.GRIP_REST_CLOSED_B, "load_thresh": 100, "squeeze": 5, "torque_cap": 260})
        sess.call({"op": "release_arm", "arm": "B"})
    g_a0 = int((st0.get("arm_a_pos6") or [0] * 6)[5])
    holding_cup_a = MIN_HELD_CUP_WAIST_J6_A <= g_a0 <= MAX_HELD_CUP_WAIST_J6_A
    if not hasattr(sess, "live_cup_hold_a") and holding_cup_a:
        sess.live_cup_hold_a = {"min_goal": max(980, g_a0 - 16), "squeeze": 4, "relief": 4, "torque_cap": 185}
    if hasattr(sess, "live_cup_hold_a"):
        holding_cup_a = True
        move_arm_checked(sess, "A", [cur_a_carry], cruise_speed=75, tol=16, grip_cap=190, grip_hold=sess.live_cup_hold_a, max_step=90)

    lid0 = measure_nearfield_cabinet_lidar(st0.get("lidar_hex", ""), holding_cup_a=holding_cup_a)
    if lid0.get("ok"):
        nav_state.fuse_lidar_scan(lid0["pts"], refine_icp=True)

    def _detect_cab(rgb_img, g_pan, g_tilt, lidar_x=None, allow_coarse_body=False):
        det_h = fp.detect_left_drawer_cabinet_head(
            rgb_img,
            g_pan,
            g_tilt,
            lidar_front_x_m=lidar_x,
            arm_a_pos5=cur_a_carry,
            arm_b_pos5=cur_b_carry,
            holding_a=holding_cup_a,
        )
        if det_h.get("visible"):
            return det_h
        if allow_coarse_body:
            return _detect_cream_cabinet_body_coarse(rgb_img, g_pan, g_tilt)
        return det_h

    gim = list(st0.get("gimbal") or [1955, 2245])
    starting_from_table = bool(getattr(nav_state, "table_poly_world", None))
    already_facing_cabinet = False
    snap_init = {}

    # In `step-nav-open-place` (not starting right after Stage 3 at table), check immediately if already facing the cabinet!
    if not starting_from_table:
        rg_chk = sess.call({"op": "set_gimbal", "pan": 1955, "tilt": 2255, "speed": 380, "release": False})
        gim = rg_chk["gimbal"]
        time.sleep(0.08)
        snap_init = hub.snapshot(fresh=True, max_wait=1.0)
        cand_init = _detect_cab(snap_init["head_rgb"], gim[0], gim[1], allow_coarse_body=True)
        if cand_init.get("visible") and (cand_init.get("two_handles_confirmed") or cand_init.get("source") == "cream_cabinet_body_on_foam" or float(cand_init.get("distance_m", 9.0)) <= 0.78):
            already_facing_cabinet = True
            dock_log.append({"phase": "already_facing_cabinet", "det": cand_init})
        else:
            tb0 = detect_table_and_black_block_head_cal(snap_init["head_rgb"], gim[0], gim[1])
            if tb0.get("table_found") and tb0.get("table_poly_chassis_m"):
                nav_state.table_poly_world = nav_state.chassis_to_world_xy(tb0["table_poly_chassis_m"]).tolist()
                starting_from_table = True

    escape_plan = None
    is_fast_live = isinstance(sess, FastBimanualDrawerSession)
    if starting_from_table or not already_facing_cabinet:
        # 1) Single continuous +108 deg left turn (physical +90 deg on 3-wheel omni rollers, exact `111103`!) + pre-aim Head (1955, 2295).
        #    NEVER run blind wide-corridor wall RANSAC here (`five_item_sort_task.py` principle: visual cabinet lock FIRST!).
        rg_pre = sess.call({"op": "set_gimbal", "pan": 1955, "tilt": 2295, "speed": 390, "release": False})
        gim = rg_pre["gimbal"]
        turn_deg_cmd = 90.5 if is_fast_live else 90.0
        drv_turn = _fast_omni_glide(sess, nav_state, dyaw_deg=turn_deg_cmd, holding_cup_a=holding_cup_a)
        dock_log.append({"phase": "fast_left_90_turn", "cmd_deg": turn_deg_cmd, "drive": drv_turn})

    # 2) Active-Gimbal-Tracked Visual + Close-Cabinet-LiDAR Pure-Axis Navigation (`five_item_sort_task` + `111103` glide):
    arrived = False
    last_hxy = [0.415, 0.150]
    cab_w = None
    cabinet_squared = False

    def _is_valid_cabinet_lock(det):
        if not det or not det.get("visible") or not det.get("xyz_chassis_m"):
            return False
        cx, cy = float(det["xyz_chassis_m"][0]), float(det["xyz_chassis_m"][1])
        # Right after turning +90 deg CCW from the front wooden table, the left cabinet is in front or slightly right
        # (`hy in [-0.45, +0.34] m`); far candidates at `hy > +0.36 m` sit in the left office-chair / bystander zone!
        if starting_from_table and cab_w is None and cx > 0.62 and cy > 0.36:
            return False
        return True

    for nav_it in range(5):
        # Active 3D Head-gimbal tracking (`five_item_sort_task.py` lines 2184-2191): keep tracked cabinet handles centered in FOV!
        if cab_w is not None:
            hx_pred, hy_pred = [float(v) for v in nav_state.world_to_chassis_xy(cab_w)]
            if hx_pred <= 0.50 and abs(hy_pred - CABINET_DOCK_HANDLE_Y_M) <= 0.085:
                pan_aim, tilt_aim = 1955, 2205
            else:
                az_deg = math.degrees(math.atan2(hy_pred, max(0.25, hx_pred - 0.088)))
                pan_aim = max(1765, min(2350, int(round(1953.0 - 11.38 * az_deg))))
                tilt_aim = 2295 if hx_pred > 0.78 else (2250 if hx_pred > 0.54 else 2208)
            if abs(gim[0] - pan_aim) > 12 or abs(gim[1] - tilt_aim) > 8:
                gp_c, gt_c = _set_gimbal_anti_backlash(sess, pan_aim, tilt_aim, cur_gimbal=gim, speed=380)
                gim = [gp_c, gt_c]
                time.sleep(0.08)

        st_i = sess.call({"op": "state", "with_lidar": True, "lidar_dur": 0.24})
        gim = list(st_i.get("gimbal") or gim)
        lid_i = measure_nearfield_cabinet_lidar(st_i.get("lidar_hex", ""), holding_cup_a=holding_cup_a)
        lid_clear = float(lid_i["bumper_clearance_m"]) if (lid_i.get("ok") and lid_i.get("front_pts", 0) >= 4) else 9.9
        min_fx = lid_i.get("min_front_x_m")
        if lid_i.get("ok"):
            nav_state.fuse_lidar_scan(lid_i["pts"], refine_icp=False)

        snap_i = hub.snapshot(fresh=True, max_wait=0.95)
        allow_coarse = (nav_it <= 1) and (cab_w is None or float(nav_state.world_to_chassis_xy(cab_w)[0]) > 0.58)
        cab_det = _detect_cab(snap_i["head_rgb"], gim[0], gim[1], allow_coarse_body=allow_coarse)
        if not _is_valid_cabinet_lock(cab_det):
            cab_det = {"visible": False}

        if not cab_det.get("visible"):
            # Wide right-first unoccluded gaze sweep (`2105..2255` right toward cabinet BEFORE `1825` left!)
            if cab_w is None:
                sweep_gazes = ((2105, 2290), (2255, 2285), (1825, 2290), (1955, 2225))
            else:
                p_cur = int(gim[0])
                sweep_gazes = (
                    (max(1765, min(2350, p_cur + 135)), 2260),
                    (max(1765, min(2350, p_cur - 135)), 2260),
                    (1955, 2205),
                    (2140, 2285),
                )
            for p_sw, t_sw in sweep_gazes:
                rg_sw = sess.call({"op": "set_gimbal", "pan": p_sw, "tilt": t_sw, "speed": 390, "release": False})
                gim = rg_sw["gimbal"]
                time.sleep(0.09)
                snap_i = hub.snapshot(fresh=True, max_wait=0.9)
                cand_sw = _detect_cab(snap_i["head_rgb"], gim[0], gim[1], allow_coarse_body=allow_coarse)
                if _is_valid_cabinet_lock(cand_sw):
                    cab_det = cand_sw
                    break

        if not cab_det.get("visible"):
            if cab_w is None:
                # Check -26 deg (right toward cabinet) FIRST before +48 deg (left) if outside initial FOV
                nudge_deg = -26.0 if (nav_it % 2 == 0) else 48.0
                _fast_omni_glide(sess, nav_state, dyaw_deg=nudge_deg, holding_cup_a=holding_cup_a)
                continue
            hx, hy = nav_state.world_to_chassis_xy(cab_w).tolist()
        else:
            hx, hy = float(cab_det["xyz_chassis_m"][0]), float(cab_det["xyz_chassis_m"][1])
            cab_w = nav_state.chassis_to_world_xy([hx, hy])[0]
            nav_state.cup_box_world = [float(cab_w[0]), float(cab_w[1])]

        last_hxy = [hx, hy]
        ex = hx - CABINET_DOCK_HANDLE_X_M
        ey = hy - CABINET_DOCK_HANDLE_Y_M
        handle_w_px = int((cab_det.get("upper_handle") or {}).get("width_px", 0)) if cab_det.get("visible") else None
        dv_handles_px = None
        if cab_det.get("visible") and cab_det.get("two_handles_confirmed") and cab_det.get("lower_handle") and cab_det.get("upper_handle"):
            dv_handles_px = round(abs(float(cab_det["lower_handle"]["uv"][1]) - float(cab_det["upper_handle"]["uv"][1])), 1)

        # Close-range protruding-cabinet parallel squaring (only when `hx <= 0.48 m` so far-range ray clipping at `0.82 m` never triggers a bogus spin!):
        cab_surf_yaw = None
        if (not cabinet_squared) and cab_det.get("visible") and hx <= 0.48 and abs(hy - CABINET_DOCK_HANDLE_Y_M) <= 0.22:
            pts_f = _filter_held_cup_lidar_pts(dct.parse_lidar_chassis_points(st_i.get("lidar_hex", "")), holding_cup_a)
            surf_c = dct.measure_lidar_front_surfaces(pts_f)
            if surf_c.get("yaw_source") == "left_cabinet" and surf_c.get("surface_yaw_deg") is not None:
                cab_surf_yaw = float(surf_c["surface_yaw_deg"])
            else:
                narrow_pts = pts_f[(pts_f[:, 0] >= 0.24) & (pts_f[:, 0] <= 0.76) & (pts_f[:, 1] >= -0.16) & (pts_f[:, 1] <= 0.36)] if len(pts_f) > 0 else pts_f
                est_y, _ = _estimate_cabinet_front_yaw_deg(narrow_pts)
                cab_surf_yaw = est_y
            vis_cab_yaw = lpt.estimate_visual_cabinet_yaw_deg(snap_i.get("head_rgb"), gim[0], gim[1])
            if vis_cab_yaw is not None and abs(float(vis_cab_yaw)) >= 2.0:
                cab_surf_yaw = float(vis_cab_yaw) * 1.42
            elif cab_surf_yaw is not None and vis_cab_yaw is not None:
                cab_surf_yaw = 0.40 * float(cab_surf_yaw) + 0.60 * (float(vis_cab_yaw) * 1.42)

            if cab_surf_yaw is not None:
                cabinet_squared = True
                if 2.6 < abs(float(cab_surf_yaw)) <= 34.0:
                    yaw_gain = (OMNI_ROTATE_SLIP_GAIN * 0.90) if is_fast_live else 0.90
                    cmd_sq = max(-34.0, min(34.0, -float(cab_surf_yaw) * yaw_gain))
                    drv_sq = _fast_omni_glide(sess, nav_state, dyaw_deg=cmd_sq, holding_cup_a=holding_cup_a)
                    dock_log.append({
                        "phase": "close_cabinet_parallel_square",
                        "iter": nav_it,
                        "cab_yaw_deg": round(float(cab_surf_yaw), 2),
                        "vis_cab_yaw_deg": vis_cab_yaw,
                        "cmd_deg": round(cmd_sq, 2),
                        "drive": drv_sq,
                    })
                    continue

        dock_log.append({
            "iter": nav_it,
            "vis": bool(cab_det.get("visible")),
            "source": cab_det.get("source"),
            "two_handles": bool(cab_det.get("two_handles_confirmed")),
            "dv_px": dv_handles_px,
            "w_px": handle_w_px,
            "hx_hy": [round(hx, 4), round(hy, 4)],
            "err_xy": [round(ex, 4), round(ey, 4)],
            "min_front_x_m": min_fx,
            "lid_clear_m": round(lid_clear, 4) if lid_clear < 9.0 else None,
        })

        scale_close_ok = (
            (not is_fast_live)
            or (dv_handles_px is not None and dv_handles_px >= 60.0)
            or (handle_w_px is not None and handle_w_px >= 42)
        )
        can_advance = max(0.0, lid_clear - MIN_CABINET_BUMPER_CLEARANCE_M)
        if cab_det.get("visible") and (abs(ex) <= 0.018 or (ex > 0 and can_advance <= 0.010)) and abs(ey) <= 0.024 and scale_close_ok:
            arrived = True
            break

        if hx > 0.54 and ex > 0.065:
            # COARSE PURE-DX FIRST CONTINUOUS GLIDE straight toward cabinet:
            # Suppress rightward (`ey < 0`) shift while still far (`hx > 0.54 m`, alongside wooden table on right!)
            dx_glide = min(0.66, ex * 0.94, max(0.0, can_advance - 0.012))
            dy_glide = max(0.0, min(0.45, ey * 0.96)) if (ey > 0.022) else 0.0
            _fast_omni_glide(
                sess,
                nav_state,
                dx_m=dx_glide,
                dy_m=dy_glide,
                speed_mps=0.145,
                min_clearance_m=MIN_CABINET_BUMPER_CLEARANCE_M,
                known_clearance_m=lid_clear,
                holding_cup_a=holding_cup_a,
            )
        else:
            # FINE TERMINAL PURE-AXIS ADJUSTMENT (`pure-dx` FIRST to clear table on right, then `pure-dy`!)
            dy_fine = max(-0.22, min(0.22, ey * 1.00)) if abs(ey) > 0.018 else 0.0
            dx_want = ex * 0.98 if abs(ex) > 0.016 else (0.028 if (cab_det.get("visible") and not scale_close_ok) else 0.0)
            dx_fine = max(-0.08, min(0.24, dx_want, can_advance)) if dx_want >= 0.0 else max(-0.08, dx_want)
            moved_any = False
            if abs(dx_fine) >= 0.012:
                _fast_omni_glide(
                    sess,
                    nav_state,
                    dx_m=dx_fine,
                    speed_mps=0.082,
                    min_clearance_m=MIN_CABINET_BUMPER_CLEARANCE_M,
                    known_clearance_m=lid_clear,
                    holding_cup_a=holding_cup_a,
                )
                moved_any = True
            if abs(dy_fine) >= 0.014:
                _fast_omni_glide(sess, nav_state, dy_m=dy_fine, speed_mps=0.082, holding_cup_a=holding_cup_a)
                moved_any = True
            if not moved_any:
                arrived = bool(cab_det.get("visible"))
                break

    if cab_w is None and not arrived:
        if snap_init.get("head_jpg"):
            (out_dir / "04-cabinet-search-miss-head.jpg").write_bytes(snap_init["head_jpg"])
        raise RuntimeError("Left 2-drawer cabinet not found during fast square-body navigation")

    # Ensure Head is settled at `[1955, 2205]` for Stage 5A's `Head + LeftWrist` stereo clamp!
    if abs(gim[0] - 1955) > 6 or abs(gim[1] - 2205) > 5:
        gp_f, gt_f = _set_gimbal_anti_backlash(sess, 1955, 2205, cur_gimbal=gim, speed=360)
        gim = [gp_f, gt_f]
    snap_docked = hub.snapshot(fresh=True, max_wait=1.0)
    if snap_docked.get("head_jpg"):
        (out_dir / "04c-cabinet-docked-head.jpg").write_bytes(snap_docked["head_jpg"])

    return {
        "ok": True,
        "arrived_cabinet": arrived,
        "last_handle_xy_m": [round(last_hxy[0], 4), round(last_hxy[1], 4)],
        "escape_plan": escape_plan,
        "astar_cabinet_plan": None,
        "dock_log": dock_log,
    }


# ---------------------------------------------------------------------------
# 8. Stage 5: Left Arm Pulls Open Drawer + Right Arm Places Upright Cup Inside (`左臂拉开柜子右臂把纸杯再放到柜子里`)
# ---------------------------------------------------------------------------
def stage_open_drawer_and_place_cup(sess, hub, nav_state, out_dir, close_after=True):
    out_dir.mkdir(parents=True, exist_ok=True)

    # Ensure Right Arm A starts tucked on the right (`CUP_WITH_BLOCK_CARRY_A`) via high above-roof arc if resuming mid-Stage-5
    st_pre5 = sess.call({"op": "state", "with_lidar": False})
    cur_a_pre5 = st_pre5["arm_a_pos6"]
    if int(cur_a_pre5[0]) < 1760 and 980 <= int(cur_a_pre5[5]) <= 1720:
        hold_pre5 = getattr(sess, "live_cup_hold_a", None) or {"min_goal": max(980, int(cur_a_pre5[5]) - 22), "squeeze": 10, "relief": 3, "torque_cap": 210}
        sess.live_cup_hold_a = hold_pre5
        move_arm_checked(
            sess, "A",
            [[int(cur_a_pre5[0]), 1187, 2776, 2124, J5_A_HORIZONTAL_JAWS], [1886, 1187, 2776, 2124, J5_A_HORIZONTAL_JAWS], CUP_WITH_BLOCK_CARRY_A],
            cruise_speed=85, tol=18, grip_cap=215, grip_hold=hold_pre5, max_step=115,
        )

    # 5A) Persistent closed-loop drawer pull: NEVER proceed to Stage 5B cup placement unless the drawer is
    #     genuinely pulled open (`pulled_holding_j6 >= MIN_CLAMPED_J6_B` AND `visual_open_verified == True`)!
    pull_res = None
    retry_y_biases = (0.000, +0.010, -0.010, +0.020)
    for pull_try, dy_retry_bias in enumerate(retry_y_biases):
        try:
            pull_res = lpt.execute_left_arm_clamp_and_pull_drawer(
                sess,
                hub,
                out_dir,
                drawer_choice="upper",
                pull_stroke_m=lpt.DEFAULT_PULL_STROKE_M,
                keep_holding=False,
                allow_right_arm_aux=True,
                extra_y_bias_m=dy_retry_bias,
            )
        except Exception as exc_pull:
            pull_res = {"success": False, "visual_open_verified": False, "pulled_holding_j6": 0, "error": str(exc_pull)}
        held_end_ok = int(pull_res.get("pulled_holding_j6", 0)) >= lpt.MIN_CLAMPED_J6_B
        vis_open_ok = bool(pull_res.get("visual_open_verified", False))
        if held_end_ok and vis_open_ok:
            break
        backed_undo = float(pull_res.get("total_base_backed_up_m", 0.0))
        if backed_undo >= 0.015 and pull_try < len(retry_y_biases) - 1:
            tbc.drive_and_track(sess, nav_state, dx_m=min(0.14, backed_undo / 0.95), dy_m=0.0, speed_mps=0.036)
    if not (int((pull_res or {}).get("pulled_holding_j6", 0)) >= lpt.MIN_CLAMPED_J6_B and bool((pull_res or {}).get("visual_open_verified", False))):
        raise RuntimeError(f"Upper drawer not verified open after {len(retry_y_biases)} full pull cycles (aborted Stage 5B cup placement): {pull_res}")

    hub.use_wrist("head")
    st_open = sess.call({"op": "state", "with_lidar": True, "lidar_dur": 0.25})
    gp_o, gt_o = st_open["gimbal"]
    snap_open = hub.snapshot(fresh=True, max_wait=1.1)
    loc_open = lpt.localize_target_drawer_handle_3d(
        snap_open.get("head_rgb"), None, gp_o, gt_o,
        dct.parse_lidar_chassis_points(st_open.get("lidar_hex", "")),
        drawer_choice="upper", arm_b_pos5=st_open["arm_b_pos6"][:5],
    )
    if loc_open.get("found"):
        _, yh_open, _ = [float(v) for v in loc_open["xyz_handle_chassis_m"]]
        xz_open = float(loc_open.get("x_z_plane_m") or loc_open["xyz_handle_chassis_m"][0])
    else:
        xz_open, yh_open = 0.365, 0.146

    # Lift Right Arm A vertically IN PLACE on the right ABOVE the `0.345 m` cabinet roof (`Z_cup = 0.378 m`) BEFORE
    # driving the omni-base forward/left, so `sidestep_drive` can safely advance `+8.5..+14 cm` without ever touching the roof!
    cup_hold_5 = getattr(sess, "live_cup_hold_a", CUP_GRIP_HOLD_A)
    q_lift_right_above_roof = [1886, 1187, 2776, 2124, J5_A_HORIZONTAL_JAWS]
    move_arm_checked(
        sess, "A", [q_lift_right_above_roof],
        cruise_speed=125, tol=18, grip_cap=215, grip_hold=cup_hold_5, max_step=140,
    )

    # Close-in & slightly further-left omni-base stationing (`target_xz_open = 0.275 m, target_yh_open = -0.028 m`):
    # Aligns the open drawer directly ahead of Right Arm A so `J1_A ~ 1620..1665` rotates ~20 deg LESS to the left
    # and extends straight forward + higher over the front drawer wall right into the center of the open cavity!
    target_xz_open = 0.275
    target_yh_open = -0.028
    odom_s = [0.0, 0.0, 0.0]
    side_drive = {}
    xz_use, yh_use = xz_open, yh_open
    loc_post = loc_open
    snap_side = snap_open
    gp_p, gt_p = gp_o, gt_o
    for side_it in range(2):
        err_sx = xz_use - target_xz_open
        err_sy = yh_use - target_yh_open
        if side_it > 0 and abs(err_sx) <= 0.020 and abs(err_sy) <= 0.024:
            break
        dx_side = max(-0.045, min(0.145, err_sx / 0.95)) if abs(err_sx) > 0.012 else 0.0
        dy_side = max(-0.080, min(0.270, err_sy / 0.78)) if abs(err_sy) > 0.014 else 0.0
        if abs(dx_side) < 0.010 and abs(dy_side) < 0.012:
            break
        drv_s = dict(tbc.drive_and_track(sess, nav_state, dx_m=dx_side, dy_m=dy_side, speed_mps=0.062))
        od_now = list(drv_s.get("odom") or [dx_side, dy_side, 0.0])
        odom_s[0] += float(od_now[0])
        odom_s[1] += float(od_now[1])
        odom_s[2] += float(od_now[2])
        side_drive = drv_s
        xz_pred = xz_use - float(od_now[0]) * 0.95
        yh_pred = yh_use - float(od_now[1]) * 0.78

        gp_p, gt_p = tbc.aim_gimbal_at_chassis_xyz([max(0.24, xz_pred), yh_pred, fp.FOAM_CABINET_UPPER_HANDLE_Z_M])
        rg_p = sess.call({"op": "set_gimbal", "pan": gp_p, "tilt": gt_p, "speed": 340, "release": False})
        gp_p, gt_p = rg_p["gimbal"]
        time.sleep(0.10)
        snap_side = hub.snapshot(fresh=True, max_wait=1.0)
        if snap_side.get("head_jpg"):
            (out_dir / "05b-after-sidestep-for-right-arm-head.jpg").write_bytes(snap_side["head_jpg"])

        loc_post = lpt.localize_target_drawer_handle_3d(
            snap_side.get("head_rgb"), None, gp_p, gt_p, None, drawer_choice="upper"
        )
        if loc_post.get("found"):
            xz_cand = float(loc_post.get("x_z_plane_m") or loc_post["xyz_handle_chassis_m"][0])
            yh_cand = float(loc_post["xyz_handle_chassis_m"][1])
            if math.hypot(xz_cand - xz_pred, yh_cand - yh_pred) <= 0.105:
                xz_use, yh_use = xz_cand, yh_cand
            else:
                xz_use, yh_use = xz_pred, yh_pred
        else:
            xz_use, yh_use = xz_pred, yh_pred

    side_drive["odom"] = [round(v, 4) for v in odom_s]

    # Less-left, higher (`Z = 0.246 m, pitch = -2.5 deg`), and deeper (`+5.6 cm` jaw -> `+8.8 cm` true cup pocket past handle!)
    # placement pose (`+9.0 cm` deeper than `v2_cup` video, dead-center inside the `14.6 cm` open drawer cavity!):
    x_cav = max(0.312, min(0.388, xz_use + 0.056))
    y_cav = max(-0.095, min(0.025, yh_use - 0.024))

    # 5B.3) Rotate `J1_A` less far left above roof height, reach out high (`0.352 m`) over the drawer cavity, then lower to `0.246 m`!
    z_place_use = OPEN_DRAWER_PLACE_Z_CH_A
    q_over_cav, _, _ = solve_arm_pose_ik_chassis(
        "A", [x_cav, y_cav, OPEN_DRAWER_SAFE_OVER_Z_CH_A], pitch_deg=0.0, j5_ticks=J5_A_HORIZONTAL_JAWS
    )
    q_turn_above_roof = [int(q_over_cav[0]), 1187, 2776, 2124, J5_A_HORIZONTAL_JAWS]
    q_mid1_cav, _, _ = solve_arm_pose_ik_chassis(
        "A", [x_cav, y_cav, 0.312], pitch_deg=-1.5, j5_ticks=J5_A_HORIZONTAL_JAWS, seed_pos5=q_over_cav
    )
    q_mid_cav, _, _ = solve_arm_pose_ik_chassis(
        "A", [x_cav, y_cav, 0.278], pitch_deg=-2.0, j5_ticks=J5_A_HORIZONTAL_JAWS, seed_pos5=q_mid1_cav
    )
    q_in_drawer, err_in, pit_in = solve_arm_pose_ik_chassis(
        "A", [x_cav, y_cav, z_place_use], pitch_deg=-2.5, j5_ticks=J5_A_HORIZONTAL_JAWS, seed_pos5=q_mid_cav
    )

    move_arm_checked(
        sess, "A", [q_turn_above_roof, q_over_cav],
        cruise_speed=135, tol=18, grip_cap=215, grip_hold=cup_hold_5, max_step=155,
    )

    mv_place = move_arm_checked(
        sess, "A", [q_mid1_cav, q_mid_cav, q_in_drawer],
        cruise_speed=58, tol=15, grip_cap=215, grip_hold=cup_hold_5,
        contact_guard=True, thresh=235, max_step=80,
    )
    time.sleep(0.16)

    snap_in = hub.snapshot(fresh=True, max_wait=1.0)
    if snap_in.get("head_jpg"):
        (out_dir / "05c-cup-inside-drawer-before-release-head.jpg").write_bytes(snap_in["head_jpg"])

    # Pre-Trigger Final-Moment Visual & 3D-Depth Checkpoint (`5_cup_in_drawer_prerelease`):
    # Compares true `rkin.Arm('A')` cup pocket `p_fk_ch[0]` directly against unwarped `xz_use` (`x_z_plane_m`, target `+6.5..+9.0 cm`!),
    # and in `Head` the brown drawer handle must sit unobstructed near `v ~ 320..380 px` WELL BELOW Right Arm A's white wrist!
    place_agent_rounds = []
    if agc.is_checkpoint_enabled("5_cup_in_drawer_prerelease"):
        arm_a_chk = aik.get_arm_a()

        def _draw_head_drawer_depth_guide(p_im):
            try:
                R_h = mcl._head_rot_matrix(gp_p, gt_p)
                oc_h = mcl.HEAD_CAM_POS_CHASSIS
                pts_fw = []
                for yy in (-0.08, 0.0, 0.08):
                    vc = R_h @ (np.array([xz_use, yh_use + yy, 0.232]) - oc_h)
                    if vc[2] > 0.10:
                        pts_fw.append((int(round(0.5 * (mcl.HEAD_CX + mcl.HEAD_FX * vc[0] / vc[2]))), int(round(0.5 * (mcl.HEAD_CY + mcl.HEAD_FX * vc[1] / vc[2])))))
                if len(pts_fw) >= 2:
                    cv2.line(p_im, pts_fw[0], pts_fw[-1], (40, 235, 255), 1, cv2.LINE_AA)
                vc_c = R_h @ (np.array([xz_use + 0.077, yh_use, 0.232]) - oc_h)
                if vc_c[2] > 0.10:
                    uc = int(round(0.5 * (mcl.HEAD_CX + mcl.HEAD_FX * vc_c[0] / vc_c[2])))
                    vc2 = int(round(0.5 * (mcl.HEAD_CY + mcl.HEAD_FX * vc_c[1] / vc_c[2])))
                    cv2.drawMarker(p_im, (uc, vc2), (40, 245, 80), cv2.MARKER_CROSS, 14, 1)
                # Top-down 2D metric radar mini-map (top-right 96x86 px): GREEN=open drawer cavity, CYAN=front lip, MAGENTA=7.2cm cup!
                cur_a_m = (mv_place.get("pos") or q_in_drawer)[:5]
                pfk_m, _ = arm_a_chk.fk({str(i): int(cur_a_m[i - 1]) for i in range(1, 6)})
                cp_m = mcl.A_IN_CHASSIS + pfk_m
                ox, oy = 220, 22
                p_im[oy:oy + 78, ox:ox + 96] = (p_im[oy:oy + 78, ox:ox + 96] // 3)
                # Map world X (up: xz_use-0.05..xz_use+0.17) and world Y (left: yh_use+0.12..yh_use-0.12) at 340 px/m
                def _w2r(wx, wy):
                    rx = int(round(ox + 48 - (float(wy) - float(yh_use)) * 320.0))
                    ry = int(round(oy + 64 - (float(wx) - float(xz_use)) * 320.0))
                    return max(ox + 2, min(ox + 94, rx)), max(oy + 2, min(oy + 76, ry))
                x0r, y0r = _w2r(xz_use + 0.145, yh_use + 0.095)
                x1r, y1r = _w2r(xz_use, yh_use - 0.095)
                cv2.rectangle(p_im, (x0r, y0r), (x1r, y1r), (50, 220, 80), 1)
                cv2.line(p_im, (x0r, y1r), (x1r, y1r), (40, 240, 255), 2)
                cxr, cyr = _w2r(cp_m[0], cp_m[1])
                cv2.circle(p_im, (cxr, cyr), 11, (255, 70, 235), 2)
            except Exception:
                pass

        def _panels_place():
            sn = hub.snapshot(fresh=True, min_advance=1, max_wait=0.35, include_both_wrists=False)
            return [
                (sn.get("head_rgb") if sn.get("head_rgb") is not None else snap_in.get("head_rgb"), "Head(Cyan=FrontLip,Grn=Center)", _draw_head_drawer_depth_guide),
                (sn.get("rwrist_rgb") if sn.get("rwrist_rgb") is not None else snap_in.get("rwrist_rgb"), "RWrist(CupInDrawer)", None),
            ]

        def _state_place():
            cur_a_now = (mv_place.get("pos") or q_in_drawer)[:5]
            pfk_now, _ = arm_a_chk.fk({str(i): int(cur_a_now[i - 1]) for i in range(1, 6)})
            cup_pkt_now = mcl.A_IN_CHASSIS + pfk_now
            depth_cm = (float(cup_pkt_now[0]) - float(xz_use)) * 100.0
            return {
                "open_handle_x_z_plane_m": round(float(xz_use), 4),
                "open_handle_y_m": round(float(yh_use), 4),
                "jaw_goal_xyz_m": [round(float(x_cav), 4), round(float(y_cav), 4), round(float(z_place_use), 4)],
                "true_cup_pocket_xyz_m": [round(float(v), 4) for v in cup_pkt_now],
                "cup_past_front_handle_cm": round(depth_cm, 2),
                "inside_cavity_geometry_ok": bool(5.8 <= depth_cm <= 10.8),
            }

        def _apply_place(dx_ag, dy_ag, dz_ag):
            nonlocal x_cav, y_cav, z_place_use, xz_use, q_over_cav, q_mid1_cav, q_mid_cav, q_in_drawer, err_in, pit_in, mv_place
            q_mid1_prev = list(q_mid1_cav)
            want_x = float(x_cav) + dx_ag
            if want_x > 0.376:
                move_arm_checked(sess, "A", [q_mid1_prev, q_over_cav], cruise_speed=85, tol=16, grip_cap=215, grip_hold=cup_hold_5, max_step=110)
                dx_b_add = min(0.10, (want_x - 0.330) / 0.95)
                drv_add = tbc.drive_and_track(sess, nav_state, dx_m=dx_b_add, dy_m=0.0, speed_mps=0.048)
                od_add = (drv_add.get("odom") or [dx_b_add, 0.0, 0.0])[0]
                odom_s[0] += float(od_add)
                side_drive["odom"] = [round(v, 4) for v in odom_s]
                xz_use -= float(od_add) * 0.95
                want_x -= float(od_add) * 0.95
            x_cav = max(0.285, min(0.390, want_x))
            y_cav = max(-0.115, min(0.065, float(y_cav) + dy_ag))
            z_place_use = max(0.205, min(0.285, float(z_place_use) + dz_ag))
            q_over_cav, _, _ = solve_arm_pose_ik_chassis(
                "A", [x_cav, y_cav, OPEN_DRAWER_SAFE_OVER_Z_CH_A], pitch_deg=0.0, j5_ticks=J5_A_HORIZONTAL_JAWS, seed_pos5=q_over_cav
            )
            q_mid1_cav, _, _ = solve_arm_pose_ik_chassis(
                "A", [x_cav, y_cav, max(z_place_use + 0.058, 0.312)], pitch_deg=-1.5, j5_ticks=J5_A_HORIZONTAL_JAWS, seed_pos5=q_over_cav
            )
            q_mid_cav, _, _ = solve_arm_pose_ik_chassis(
                "A", [x_cav, y_cav, max(z_place_use + 0.028, 0.278)], pitch_deg=-2.0, j5_ticks=J5_A_HORIZONTAL_JAWS, seed_pos5=q_mid1_cav
            )
            q_in_drawer, err_in, pit_in = solve_arm_pose_ik_chassis(
                "A", [x_cav, y_cav, z_place_use], pitch_deg=-2.5, j5_ticks=J5_A_HORIZONTAL_JAWS, seed_pos5=q_mid_cav
            )
            if math.hypot(dx_ag, dy_ag) >= 0.008:
                mv_place = move_arm_checked(
                    sess, "A", [q_mid1_prev, q_mid1_cav, q_mid_cav, q_in_drawer],
                    cruise_speed=72, tol=15, grip_cap=215, grip_hold=cup_hold_5,
                    contact_guard=True, thresh=235, max_step=95,
                )
            else:
                mv_place = move_arm_checked(
                    sess, "A", [q_in_drawer],
                    cruise_speed=62, tol=14, grip_cap=215, grip_hold=cup_hold_5,
                    contact_guard=True, thresh=235, max_step=80,
                )
            sn_after = hub.snapshot(fresh=True, max_wait=0.6)
            if sn_after.get("head_jpg"):
                (out_dir / "05c-cup-inside-drawer-before-release-head.jpg").write_bytes(sn_after["head_jpg"])
            return _state_place()

        def _auto_place():
            if mv_place.get("contact_stopped"):
                return {"auto_pass": False}
            st_p = _state_place()
            d_cm = float(st_p.get("cup_past_front_handle_cm", 0.0))
            cp_y = float((st_p.get("true_cup_pocket_xyz_m") or [0.0, 9.9, 0.0])[1])
            if 6.4 <= d_cm <= 10.6 and abs(cp_y - float(yh_use)) <= 0.045:
                return {"auto_pass": True, "reason": f"cup_centered_in_open_drawer(past_front_cm={d_cm:.2f})"}
            return {"auto_pass": False}

        place_agent_rounds = agc.run_visual_checkpoint(
            sess, out_dir, "5_cup_in_drawer_prerelease", "A", _panels_place, _state_place, _apply_place, auto_pass_fn=_auto_place
        )

    rel_cup = sess.call({"op": "grip_open", "arm": "A", "goal": GRIP_RELEASE_CUP_IN_DRAWER_A})
    time.sleep(0.35)

    # Retract open fingers `-3.8 cm` straight back & `+2.4 cm` up BEFORE lifting clear so open jaws NEVER tip the placed cup!
    q_ret_back, _, _ = solve_arm_pose_ik_chassis(
        "A", [max(0.292, x_cav - 0.038), y_cav - 0.014, z_place_use + 0.024],
        pitch_deg=-4.5, j5_ticks=J5_A_HORIZONTAL_JAWS, seed_pos5=q_in_drawer,
    )
    q_lift_clear, _, _ = solve_arm_pose_ik_chassis(
        "A", [max(0.292, x_cav - 0.038), y_cav - 0.018, OPEN_DRAWER_SAFE_OVER_Z_CH_A + 0.006],
        pitch_deg=-6.0, j5_ticks=J5_A_HORIZONTAL_JAWS, seed_pos5=q_ret_back,
    )
    move_arm_checked(sess, "A", [q_ret_back, q_lift_clear], cruise_speed=115, tol=18, grip_cap=280, max_step=135)
    move_arm_checked(sess, "A", [CUP_HIGH_BRIDGE_A[0], PARK_HOME_A], cruise_speed=175, tol=22, grip_cap=270, max_step=195)
    sess.call({"op": "grip_close", "arm": "A", "goal": GRIP_REST_CLOSED_A, "load_thresh": 50, "squeeze": 6, "torque_cap": 250})

    close_res = None
    if close_after:
        tbc.drive_and_track(sess, nav_state, dx_m=-float(odom_s[0]), dy_m=-float(odom_s[1]), speed_mps=0.062)
        close_res = lpt.execute_left_arm_push_close_drawer(
            sess,
            hub,
            out_dir,
            drawer_choice="upper",
            base_backed_up_m=pull_res.get("total_base_backed_up_m", 0.0),
            xh_closed_ref_m=pull_res.get("xh_before_pull_m", lpt.SWEET_SPOT_HANDLE_X_M),
        )

    snap_fin, _ = lpt.capture_head_and_lwrist_fast(hub, out_dir, "05d-cup-placed-in-drawer-final", leave_on="head")
    return {
        "ok": True,
        "drawer_pull": pull_res,
        "sidestep_drive": side_drive,
        "post_sidestep_handle": loc_post,
        "target_drawer_cavity_xy_m": [round(x_cav, 4), round(y_cav, 4)],
        "target_drawer_cavity_xyz_m": [round(x_cav, 4), round(y_cav, 4), round(z_place_use, 4)],
        "agent_assist_rounds": place_agent_rounds,
        "place_q5_a": mv_place.get("pos"),
        "place_ik_err_mm": err_in,
        "place_pitch_deg": pit_in,
        "cup_released": bool(rel_cup.get("grip", {}).get("opened", True)),
        "drawer_close": close_res,
        "final_snapshots": snap_fin,
    }


# ---------------------------------------------------------------------------
# 9. Read-Only Status, Offline Self-Test & CLI Entrypoint
# ---------------------------------------------------------------------------
def cmd_status():
    summary = dct.cmd_status()
    head_path = (summary.get("snapshots") or {}).get("head")
    g_pan, g_tilt = summary.get("gimbal") or [1956, 2204]
    if head_path and pathlib.Path(head_path).exists():
        rgb = np.asarray(Image.open(head_path).convert("RGB"))
        scene = detect_table_block_and_cup_scene(rgb, g_pan, g_tilt)
        summary["table_scene"] = scene
        print("BIMANUAL_TABLE_SCENE:", json.dumps(scene, ensure_ascii=False, indent=2))
    return summary


def run_offline_self_test():
    """Offline end-to-end verification on real captured hardware snapshots (`143945` demo + `114610` + `113638`)."""
    d_demo = THIS_DIR / "demonstrations" / "bimanual-table-20261224-143945"
    d_table = SESSION_ROOT / "drawer-status-20261224-114610"
    d_cab = SESSION_ROOT / "left-pull-drawer-20261224-113638"
    assert d_demo.is_dir() and d_table.is_dir() and d_cab.is_dir()

    hd_table = np.asarray(Image.open(d_demo / "start-overview-head.jpg").convert("RGB"))
    lw_mid = np.asarray(Image.open(d_demo / "frames" / "f0128_lwrist.jpg").convert("RGB"))
    rw_cup = np.asarray(Image.open(d_demo / "frames" / "f0096_rwrist.jpg").convert("RGB"))
    lw_mouth = np.asarray(Image.open(d_demo / "frames" / "f0154_lwrist.jpg").convert("RGB"))
    hd_cab_closed = np.asarray(Image.open(d_cab / "01-initial-locate-head.jpg").convert("RGB"))
    lw_cab_closed = np.asarray(Image.open(d_cab / "01-initial-locate-lwrist.jpg").convert("RGB"))
    hd_cab_open = np.asarray(Image.open(d_cab / "05-drawer-pulled-open-final-head.jpg").convert("RGB"))

    sc = detect_table_block_and_cup_scene(hd_table, 1957, 2204)
    assert sc["table_and_block"]["table_found"] and sc["table_and_block"]["block_found"]
    assert sc["paper_cup"]["found"]

    class _SimSess5:
        def __init__(self):
            self.a6 = [1836, 1015, 3122, 2636, 2091, 967]
            self.b6 = [2042, 1020, 2915, 2515, 3132, 2085]
            self.gim = [1957, 2204]
            self.stage = "table"

        def call(self, req):
            op = req["op"]
            if op == "state":
                return {"gimbal": list(self.gim), "arm_a_pos6": list(self.a6), "arm_b_pos6": list(self.b6), "lidar_hex": ""}
            if op == "set_gimbal":
                self.gim = [int(req["pan"]), int(req["tilt"])]
                return {"gimbal": list(self.gim), "arrived": True}
            if op == "drive_step":
                return {
                    "moved": True,
                    "why": "goal_reached",
                    "odom": [req.get("dx_m", 0.0) * 0.98, req.get("dy_m", 0.0) * 0.98, math.degrees(req.get("dyaw_rad", 0.0)) * 0.98],
                    "stop_confirmed": True,
                }
            if op == "move_smooth":
                side = req["arm"]
                dct.validate_arm_waypoints(req["wps"], arm_side=side)
                if side == "A":
                    self.a6[:5] = [int(v) for v in req["wps"][-1]]
                    return {"arrived": True, "pos": list(self.a6), "contact_stopped": False}
                self.b6[:5] = [int(v) for v in req["wps"][-1]]
                return {"arrived": True, "pos": list(self.b6), "contact_stopped": False}
            if op == "grip_open":
                side = req["arm"]
                dct.validate_gripper_goal(req["goal"], arm_side=side)
                if side == "A":
                    self.a6[5] = int(req["goal"])
                    return {"pos": list(self.a6), "grip": {"opened": True, "pos": self.a6[5], "load": -30}}
                self.b6[5] = int(req["goal"])
                return {"pos": list(self.b6), "grip": {"opened": True, "pos": self.b6[5], "load": -30}}
            if op == "grip_close":
                side = req["arm"]
                dct.validate_gripper_goal(req["goal"], arm_side=side)
                if side == "A":
                    self.a6[5] = max(int(req["goal"]), 1342) if self.a6[1] > 2100 else int(req["goal"])
                    return {"pos": list(self.a6), "grip": {"stalled": True, "pos": self.a6[5], "load": 92, "hold_target": self.a6[5] - 5}}
                if self.b6[1] > 2100:
                    self.b6[5] = 2120 if self.b6[4] > 2800 else 2170
                else:
                    self.b6[5] = int(req["goal"])
                return {"pos": list(self.b6), "grip": {"stalled": True, "pos": self.b6[5], "load": 115, "hold_target": self.b6[5] - 30}}
            raise AssertionError(f"Unexpected op: {op}")

    class _SimHub5:
        def __init__(self, sess_ref):
            self.sess = sess_ref
            self.pulled_open = False

        def use_wrist(self, _w):
            return

        def snapshot(self, fresh=True, max_wait=1.2, include_both_wrists=False):
            if self.sess.stage == "table":
                lw_use = lw_mouth if self.sess.b6[0] > 2450 else lw_mid
                return {"head_rgb": hd_table, "lwrist_rgb": lw_use, "rwrist_rgb": rw_cup, "head_jpg": None, "lwrist_jpg": None, "rwrist_jpg": None}
            if self.pulled_open:
                return {"head_rgb": hd_cab_open, "lwrist_rgb": lw_cab_closed, "rwrist_rgb": None, "head_jpg": None, "lwrist_jpg": None, "rwrist_jpg": None}
            return {"head_rgb": hd_cab_closed, "lwrist_rgb": lw_cab_closed, "rwrist_rgb": None, "head_jpg": None, "lwrist_jpg": None, "rwrist_jpg": None}

    sim = _SimSess5()
    hub_sim = _SimHub5(sim)
    nav = tbc.WorldNavState()
    out_test = SESSION_ROOT / "_offline_bimanual_block_cup_drawer_test"

    r1 = stage_left_arm_pick_table_block(sim, hub_sim, nav, out_test)
    assert r1["ok"] and r1["held_j6_b"] >= MIN_HELD_BLOCK_J6_B
    r2 = stage_right_arm_pick_table_cup(sim, hub_sim, nav, out_test, cup_hint=r1.get("initial_cup_hint"))
    assert r2["ok"] and r2["held_j6_a"] >= MIN_HELD_CUP_WAIST_J6_A
    r3 = stage_bimanual_place_block_into_cup(sim, hub_sim, nav, out_test)
    assert r3["ok"] and r3["block_released"]

    sim.stage = "cabinet"
    r4 = stage_navigate_and_dock_left_cabinet(sim, hub_sim, nav, out_test)
    assert r4["ok"]
    r5 = stage_open_drawer_and_place_cup(sim, hub_sim, nav, out_test, close_after=False)
    assert r5["ok"] and r5["cup_released"] and r5["drawer_pull"]["actual_pull_stroke_m"] >= 0.140

    print("BIMANUAL_BLOCK_CUP_TO_DRAWER_SELF_TEST_PASSED:", json.dumps({
        "stage1_block_rkB": r1["target_block_rkin_b_xy_m"],
        "stage1_grasp_q5_b": r1["grasp_q5_b"],
        "stage2_cup_rkA": r2["target_cup_rkin_a_xy_m"],
        "stage2_grasp_q5_a": r2["grasp_q5_a"],
        "stage3_drop_q5_b": r3["block_drop_q5_b"],
        "stage4_dock_handle_xy": r4["last_handle_xy_m"],
        "stage5_pull_m": r5["drawer_pull"]["actual_pull_stroke_m"],
        "stage5_cavity_xy": r5["target_drawer_cavity_xy_m"],
    }))


def run_live(mode="run", clear_stop=False, close_drawer_after=True):
    agc.reset_checkpoint_seq()
    SESSION_ROOT.mkdir(parents=True, exist_ok=True)
    out_dir = SESSION_ROOT / time.strftime(f"bimanual-block-cup-drawer-{mode}-%Y%m%d-%H%M%S")
    out_dir.mkdir(parents=True, exist_ok=True)

    # Dedicated Dual-SSH Transport Isolation:
    #   - `cl_ctrl` is 100% dedicated to `BimanualDrawerSession` real-time RPCs (zero `exec_command` churn).
    #   - `cl_cam` is 100% dedicated to `TriCameraHub` USB Bus-2 camera switching & JPEG streaming.
    with probe.pinned_connection() as cl_ctrl, probe.pinned_connection() as cl_cam:
        for _cl in (cl_ctrl, cl_cam):
            tr = _cl.get_transport()
            if tr is not None:
                tr.set_keepalive(15)
        if clear_stop:
            dct.ssh_read(cl_cam, "rm -f /tmp/dora_stop", timeout=6)
        dct.check_robot_idle(cl_cam)
        nav_state = tbc.WorldNavState()
        cam_sec = 1400 if (os.environ.get("NANO_FULL_AGENT_ASSIST") or os.environ.get("NANO_AGENT_ASSIST")) else 720
        with dct.TriCameraHub(cl_cam, seconds=cam_sec) as hub:
            sess = FastBimanualDrawerSession(cl_ctrl, log_path=out_dir / "rpc_trace.jsonl")
            report = {"mode": mode, "out_dir": str(out_dir), "init": sess.init_info}
            keep_holding_a = False
            keep_holding_b = False
            try:
                if mode == "run":
                    t_run0 = time.monotonic()
                    t_st = time.monotonic()
                    tbl_res = vth.execute_verified_table_cup_and_block_handoff(
                        sess,
                        hub,
                        nav_state,
                        out_dir,
                        park_b_goal=PARK_WATCH_B,
                        carry_a_goal=CUP_WITH_BLOCK_CARRY_A,
                    )
                    dt_tbl = round(time.monotonic() - t_st, 1)
                    print(f"STAGE_SPEED_HINT:桌面抓杯+抓黑块入杯+退离桌面完成 | 阶段耗时={dt_tbl}s | 累计={round(time.monotonic()-t_run0,1)}s", flush=True)
                    report["stage1_right_pick_cup"] = tbl_res["stage1_cup"]
                    report["stage2_left_block_into_cup"] = tbl_res["stage2_block_into_cup"]
                    report["stage3_table_escape"] = tbl_res["table_escape"]
                    keep_holding_a = True
                    t_st = time.monotonic()
                    report["stage4_nav_dock_cabinet"] = stage_navigate_and_dock_left_cabinet(sess, hub, nav_state, out_dir)
                    dt_nav = round(time.monotonic() - t_st, 1)
                    print(f"STAGE_SPEED_HINT:左转导航+车身平行摆正停靠完成 | 阶段耗时={dt_nav}s | 累计={round(time.monotonic()-t_run0,1)}s", flush=True)
                    t_st = time.monotonic()
                    report["stage5_open_and_place_cup"] = stage_open_drawer_and_place_cup(
                        sess, hub, nav_state, out_dir, close_after=close_drawer_after
                    )
                    dt_drw = round(time.monotonic() - t_st, 1)
                    tot_s = round(time.monotonic() - t_run0, 1)
                    print(f"STAGE_SPEED_HINT:拉抽屉+放杯+推回抽屉收臂全部完成 | 阶段耗时={dt_drw}s | 全流程总耗时={tot_s}s", flush=True)
                    report["stage_timings_s"] = {"table_cup_block_s": dt_tbl, "nav_dock_square_s": dt_nav, "drawer_open_place_close_s": dt_drw, "total_s": tot_s}
                    keep_holding_a = False
                elif mode == "step-table-and-handover":
                    tbl_res = vth.execute_verified_table_cup_and_block_handoff(
                        sess,
                        hub,
                        nav_state,
                        out_dir,
                        park_b_goal=PARK_WATCH_B,
                        carry_a_goal=CUP_WITH_BLOCK_CARRY_A,
                    )
                    report["stage1_right_pick_cup"] = tbl_res["stage1_cup"]
                    report["stage2_left_block_into_cup"] = tbl_res["stage2_block_into_cup"]
                    report["stage3_table_escape"] = tbl_res["table_escape"]
                    keep_holding_a = True
                elif mode == "step-left-pick-block":
                    report["stage1_left_pick_block"] = stage_left_arm_pick_table_block(sess, hub, nav_state, out_dir)
                    keep_holding_b = True
                elif mode == "step-nav-open-place":
                    keep_holding_a = True
                    st_s4 = sess.call({"op": "state", "with_lidar": False})
                    cur_a_s4 = st_s4["arm_a_pos6"]
                    if int(cur_a_s4[0]) < 1760 and 980 <= int(cur_a_s4[5]) <= 1720:
                        hold_s4 = {"min_goal": max(980, int(cur_a_s4[5]) - 22), "squeeze": 10, "relief": 3, "torque_cap": 210}
                        sess.live_cup_hold_a = hold_s4
                        move_arm_checked(
                            sess, "A",
                            [[int(cur_a_s4[0]), 1187, 2776, 2124, J5_A_HORIZONTAL_JAWS], [1886, 1187, 2776, 2124, J5_A_HORIZONTAL_JAWS], CUP_WITH_BLOCK_CARRY_A],
                            cruise_speed=85, tol=18, grip_cap=215, grip_hold=hold_s4, max_step=115,
                        )
                    report["stage4_nav_dock_cabinet"] = stage_navigate_and_dock_left_cabinet(sess, hub, nav_state, out_dir)
                    report["stage5_open_and_place_cup"] = stage_open_drawer_and_place_cup(
                        sess, hub, nav_state, out_dir, close_after=close_drawer_after
                    )
                    keep_holding_a = False
                elif mode == "step-close-drawer":
                    prev_sidestep = [0.0, 0.16, 0.0]
                    prev_backed = 0.08
                    prev_xh_ref = lpt.SWEET_SPOT_HANDLE_X_M
                    prev_dirs = sorted(SESSION_ROOT.glob("bimanual-block-cup-drawer-step-nav-open-place-*"))
                    if prev_dirs:
                        prev_rep_p = prev_dirs[-1] / "report.json"
                        if prev_rep_p.is_file():
                            prev_rep = json.loads(prev_rep_p.read_text(encoding="utf-8"))
                            s5_prev = prev_rep.get("stage5_open_and_place_cup") or {}
                            od_prev = (s5_prev.get("sidestep_drive") or {}).get("odom")
                            if od_prev:
                                prev_sidestep = [float(od_prev[0]), float(od_prev[1]), 0.0]
                            dp_prev = s5_prev.get("drawer_pull") or {}
                            prev_backed = float(dp_prev.get("total_base_backed_up_m", prev_backed))
                            prev_xh_ref = float(dp_prev.get("xh_before_pull_m", prev_xh_ref))
                    unstep = tbc.drive_and_track(
                        sess, nav_state, dx_m=-float(prev_sidestep[0]), dy_m=-float(prev_sidestep[1]), speed_mps=0.034
                    )
                    report["unstep_drive"] = unstep
                    report["close_drawer"] = lpt.execute_left_arm_push_close_drawer(
                        sess,
                        hub,
                        out_dir,
                        drawer_choice="upper",
                        base_backed_up_m=prev_backed,
                        xh_closed_ref_m=prev_xh_ref,
                    )
                else:
                    raise ValueError(f"Unsupported mode: {mode}")
                report["success"] = True
            finally:
                try:
                    if not report.get("success"):
                        st_fin = sess.call({"op": "state", "with_lidar": False})
                        cur_b_fin = [int(v) for v in (st_fin.get("arm_b_pos6") or [2042, 1020, 2915, 2515, 3132, 2086])]
                        cur_a_fin = [int(v) for v in (st_fin.get("arm_a_pos6") or [1846, 1008, 3122, 2636, 2091, 980])]
                        if cur_b_fin[1] > 1220:
                            fold_b_fin = lpt.build_arm_b_fold_wps(cur_b_fin[:5], PARK_WATCH_B)
                            sess.call({"op": "move_smooth", "arm": "B", "wps": fold_b_fin, "cruise_speed": 120, "tol": 20, "grip_cap": 280})
                            sess.call({"op": "grip_close", "arm": "B", "goal": lpt.GRIP_REST_CLOSED_B, "load_thresh": 95, "squeeze": 5, "torque_cap": 250})
                        if cur_a_fin[1] > 1220:
                            a_has_cup = 1020 <= cur_a_fin[5] <= 1720
                            if a_has_cup:
                                hold_fin_a = getattr(sess, "live_cup_hold_a", None) or {
                                    "min_goal": max(980, cur_a_fin[5] - 20),
                                    "squeeze": 8,
                                    "relief": 3,
                                    "torque_cap": 200,
                                }
                                kfs_a_ret = [
                                    [max(1350, min(1920, cur_a_fin[0])), 1550, 3030, 1650, 2092],
                                    CUP_WITH_BLOCK_CARRY_A,
                                ]
                                wps_a_ret = dct.build_dense_joint_wps(cur_a_fin[:5], kfs_a_ret, arm_side="A", max_step=160)
                                sess.call({"op": "move_smooth", "arm": "A", "wps": wps_a_ret, "cruise_speed": 125, "tol": 18, "grip_cap": 205, "grip_hold": hold_fin_a})
                                sess.call({"op": "cool_hold", "arm": "A", "cap": 195})
                                keep_holding_a = True
                            else:
                                kfs_a_home = [
                                    [max(1600, min(1950, cur_a_fin[0])), 1550, 3030, 1750, 2092],
                                    PARK_HOME_A,
                                ]
                                wps_a_home = dct.build_dense_joint_wps(cur_a_fin[:5], kfs_a_home, arm_side="A", max_step=170)
                                sess.call({"op": "move_smooth", "arm": "A", "wps": wps_a_home, "cruise_speed": 130, "tol": 18, "grip_cap": 240})
                                sess.call({"op": "grip_close", "arm": "A", "goal": GRIP_REST_CLOSED_A, "load_thresh": 85, "squeeze": 4, "torque_cap": 210})
                                keep_holding_a = False
                    release_all = not (keep_holding_a or keep_holding_b)
                    shut = sess.call({
                        "op": "shutdown",
                        "release_arms": release_all,
                        "release_arm_a": not keep_holding_a,
                        "release_arm_b": not keep_holding_b,
                    })
                    report["shutdown"] = shut
                except Exception as exc_shut:
                    report["shutdown_error"] = str(exc_shut)
                finally:
                    sess.close()
                (out_dir / "report.json").write_text(json.dumps(report, ensure_ascii=False, indent=2), encoding="utf-8")
    print(json.dumps(report, ensure_ascii=False, indent=2))
    return report


def main():
    ap = argparse.ArgumentParser(description="5-Stage Bimanual Block->Cup->Left-Cabinet-Drawer Skill for Adora Nano")
    ap.add_argument(
        "mode",
        nargs="?",
        default="status",
        choices=["status", "run", "step-table-and-handover", "step-left-pick-block", "step-nav-open-place", "step-close-drawer"],
        help="Execution mode (default: status read-only)",
    )
    ap.add_argument("--self-test", action="store_true", help="Run offline end-to-end self-test on live snapshots")
    ap.add_argument("--area-clear-confirmed", action="store_true", help="Confirm physical workspace is clear for motion")
    ap.add_argument("--clear-stop", action="store_true", help="Clear /tmp/dora_stop before starting")
    ap.add_argument("--agent-assist", action="store_true", help="Pause at drawer handle standoff for multimodal Agent verification")
    ap.add_argument("--full-agent-assist", action="store_true", help="Pause at all 5 physical stages for full multimodal Agent supervision")
    ap.add_argument("--close-drawer-after", dest="close_drawer_after", action="store_true", default=True, help="Push drawer closed after placing cup (default: True)")
    ap.add_argument("--no-close-drawer-after", dest="close_drawer_after", action="store_false", help="Leave drawer open after placing cup")
    args = ap.parse_args()

    if args.full_agent_assist:
        os.environ["NANO_FULL_AGENT_ASSIST"] = "1"
    if args.agent_assist:
        os.environ["NANO_AGENT_ASSIST"] = "1"

    if args.self_test:
        run_offline_self_test()
        return

    if args.mode == "status":
        if args.clear_stop:
            with probe.pinned_connection() as cl_clr:
                dct.ssh_read(cl_clr, "rm -f /tmp/dora_stop", timeout=6)
        cmd_status()
        return

    if not args.area_clear_confirmed:
        raise SystemExit("Refusing live robot motion without --area-clear-confirmed")

    run_live(mode=args.mode, clear_stop=args.clear_stop, close_drawer_after=args.close_drawer_after)


if __name__ == "__main__":
    main()
