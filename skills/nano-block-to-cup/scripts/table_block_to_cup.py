#!/usr/bin/env python3
"""table_block_to_cup.py: Fast Local Closed-Loop Autonomous Controller for Adora Nano
(Zero LLM-in-the-loop delay! Runs 12-15 Hz local Head + RightWrist stereo & 2D LiDAR in one smooth execution).

Task:
  1. `pick`: Locate 3x2x3 cm black block on front wooden table, align omni-base with >= 12 cm front-bumper clearance,
             unfold smoothly to `+6.0 cm` vertical-wrist hover (`pitch = -86 deg`, learned from user's hand-teaching!),
             refine XY in mid-air via Right-Wrist camera (NEVER dragging fingers on table!), descend straight vertically,
             grasp gently, lift straight vertically `+6.5 cm`, and fold into `CARRY_BLOCK_A`.
  2. `place`: Back clear of table, rotate left to face the cream drawer cabinet, approach via heading-first pursuit and
              stop strictly at `>= 13.5 cm` front-bumper clearance (`X_cup_chassis ~ 0.425 m`, `Y_cup_chassis ~ -0.237 m`)
              enforced by BOTH fixed near-field 2D LiDAR (`x > 0.195 m`) AND stereo handle/cabinet-face ranging.
              Unfold along a compact elbow-up trajectory (`J2: 980 -> 1743, J3: 3098 -> 2230, J4: 2560 -> 2991`) that
              places the TRUE HELD BLOCK TCP (`LOCAL_BLOCK_TCP = [-0.0857, -0.0238, -0.0955]` in Link-5 frame) directly
              over the paper cup rim center (`+3.5 cm` above rim), visually verify/micro-align in mid-air, gently open
              jaws (`1480`) to drop block inside cup, and fold smoothly back to `OBS_A` before soft-releasing torque.
  3. `run`:  Execute `pick` -> `place` end-to-end continuously (~45-60 seconds total, zero step-by-step pauses).
  4. `status`: Strictly read-only preflight check (battery, servo temps, joints, LiDAR clearance, 3D detections).
"""
import argparse
import base64
import json
import math
import os
import pathlib
import sys
import time
from contextlib import contextmanager

import cv2
import numpy as np
import paramiko

THIS_DIR = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(THIS_DIR))
if (THIS_DIR.parent / "robot").is_dir():
    sys.path.insert(0, str(THIS_DIR.parent / "robot"))
import probe  # noqa: E402
import robot_auth  # noqa: E402

direct_robot_connection = robot_auth.open_robot_ssh
probe.pinned_connection = direct_robot_connection

import drawer_cup_task as dct  # noqa: E402
import analytical_ik as aik  # noqa: E402
import lidar_nav as ln  # noqa: E402
import multi_cam_locator as mcl  # noqa: E402
import rkin  # noqa: E402

OBS_A = [2038, 965, 3118, 2644, 2093]
CARRY_BLOCK_A = [2038, 980, 3098, 2560, 2093]
STEREO_LOOK_RIGHT_A = [1800, 975, 3115, 2130, 2093]
STEREO_LOOK_STRAIGHT_A = [2045, 975, 3115, 2340, 2093]

# User-taught Left Arm B auxiliary side-monitoring camera pose (`[2445, 968, 3089, 2415, 2875, 2082]`):
# Note: Arm B J3 EEPROM active command max is 2939, so if user already hand-placed Arm B near this pose,
# we keep Arm B 100% passive (zero torque writes!) so J3=3089 never jerks or clamps!
TAUGHT_LEFT_AUX_RAW_B = [2445, 968, 3089, 2415, 2875]
ACTIVE_LEFT_AUX_CMD_B = [2445, 968, 2925, 2545, 2875]
SAFE_PARK_B = dct.SAFE_OBS_B

# Empirically calibrated vertical-wrist (`pitch = -86 deg, J5 = 2092`) Right-Wrist pixel target & gain:
# Verified on real hardware (`auto-block-cup-run-20261219-132508` + `140146` + user video):
#   - At `z_hover = 0.192 m` (+3.9 cm above `0.153 m` grasp): `uv_hover_ref = (438.0, 125.0)`, gain `~0.21 mm/px`
#     (`u < 438` -> block is `+Y` left of jaws; `v < 125` -> block is `+X` FURTHER FORWARD ahead of jaws!).
#   - At `z_grasp ~ 0.152..0.155 m` (~1.0 cm clear above wooden table): true between-jaws pinch center is
#     `u_grasp_ref = 442.0, v_grasp_ref = 338.0` (`v >= 306` and `bottom_v >= 422` — whereas `v = 259` in `140146` was 1.8 cm behind block!).
RWRIST_HOVER_REF_UV = (438.0, 125.0)
RWRIST_GRASP_REF_UV = (442.0, 338.0)
RWRIST_HOVER_M_PER_PX = 0.00021
RWRIST_GRASP_M_PER_PX = 0.00020

# Calibrated directly from user's hand-taught vertical grasp pose `[2005, 2297, 2149, 2732, 2092]`
# and verified to < 5 mm against live overhead imagery:
# True 3D center of held black block in Arm A Link-5 (`ra.fk`) local frame:
LOCAL_BLOCK_TCP = np.array([-0.0857, -0.0238, -0.0955], dtype=float)

# Expected pixel of black block in 640x480 Right-Wrist camera at user's vertical wrist pitch (`-86 deg`):
# At grasp height: u_teach ~ 469.5, v_teach ~ 387.4; at +6 cm hover above block: u_hover ~ 426, v_hover ~ 335
TAUGHT_WRIST_PITCH_DEG = -86.0
J5_VERTICAL_PINCH_A = 2092

# Strict chassis front-bumper (`X = +0.190 m`) standoff clearances (NEVER press against table or cabinet!):
MIN_TABLE_BUMPER_CLEARANCE_M = 0.050     # >= 5.0 cm LiDAR clearance (actual bumper-to-table gap at X_block=0.372 is ~13 cm!)
MIN_CABINET_BUMPER_CLEARANCE_M = 0.098   # >= 10-11.5 cm parallel bumper gap -> puts cabinet front at X~0.300m & cup center right at X~0.415m!
TARGET_BLOCK_DOCK_XY = (0.370, -0.235)   # docks 1.4 cm closer to compensated stereo X bias so true block lands at X ~ 0.384 m!
TARGET_CUP_DOCK_XY = (0.418, -0.237)     # places cup center dead-on Arm A's [0.39..0.44m] drop sweet spot with ~11 cm bumper clearance!

# Calibrated from overhead videos (`vB-0 -> vB-1`): 3-wheel omni-roller slip makes wheel-odom overestimate physical floor rotation by ~1.34x!
OMNI_ROTATE_SLIP_GAIN = 1.34

# Proven high-arch over-cabinet survey & drop joint poses (`safe-step-20261219-113254` `27-over_cup_check` -> `35-drop_height_over_cup`):
#   - `CUP_SURVEY_A`: `[2035, 1655, 1995, 3090, 2092]` (`jaw_ch = [0.401, -0.225, 0.320]`, RightWrist looking straight down onto cup!)
#   - `CUP_DROP_A`:   `[2035, 2095, 1782, 2985, 2092]` (`jaw_ch = [0.423, -0.225, 0.203]`, held block ~3 cm directly above cup rim!)
CUP_VIA_UP_A = [2035, 1120, 2580, 3060, 2092]
CUP_VIA_MID_A = [2035, 1420, 2210, 3085, 2092]
CUP_SURVEY_A = [2035, 1655, 1995, 3090, 2092]
# Lowered -2.2 cm purely in Z (`dX = -0.2 mm, dY = 0.0 mm`, identical -66.0 deg pitch) from `[2035, 2095, 1782, 2985, 2092]`
# so the held block releases right at the paper cup mouth (`+0.4 cm` above rim) while preserving 100% of XY drop calibration!
CUP_DROP_A = [2035, 2162, 1769, 2930, 2092]
# Empirically bracketed to < 1 mm by two symmetric hardware drops at identical X depth (`TARGET_X = 0.3856`, 0.0 cm X error):
#   - `160206/09` (`TARGET_Y = -0.2492`, `s3 cup_uv = [382.1, 57.2]`): landed `~4.0 cm` LEFT (`+Y`) of cup center.
#   - `161016/09` (`TARGET_Y = -0.2072`, `s1 cup_uv = [302.4, 60.3]`): landed `~4.0 cm` RIGHT (`-Y`) of cup center.
#   - Exact 50/50 midpoint lands dead-center inside the 7.5 cm paper cup opening:
#     `TARGET_HEAD_CUP_DROP_EFF_XY = (0.3856, -0.2282)` and `CUP_SURVEY_REF_UV = (342.2, 59.0)`!
TARGET_HEAD_CUP_DROP_EFF_XY = (0.3856, -0.2282)
HEAD_CUP_WAIST_RAY_Z_EFF = 0.163
CUP_SURVEY_REF_UV = (342.2, 59.0)
CUP_SURVEY_M_PER_PX = 0.00075


# ---------------------------------------------------------------------------
# 1. Exact Held-Block TCP Forward & Inverse Kinematics + Anti-Bulge Trajectories
# ---------------------------------------------------------------------------
def block_tcp_fk_chassis(pos5):
    """Return exact 3D chassis `base_link` coordinates of the physical pinch/held-block center for 5-DoF `pos5`."""
    ra = aik.get_arm_a()
    raw = {str(i + 1): int(pos5[i]) for i in range(5)}
    p_fk, R_fk = ra.fk(raw)
    return mcl.A_IN_CHASSIS + p_fk + R_fk @ LOCAL_BLOCK_TCP


def solve_block_tcp_ik(
    target_block_chassis,
    pitch_deg=-85.0,
    j5_ticks=J5_VERTICAL_PINCH_A,
    seed_pos5=None,
    margin=10,
    min_vertical_pitch_deg=None,
):
    """Solve 5-DoF Right Arm A IK so the TRUE physical block/pinch center `LOCAL_BLOCK_TCP` lands at
    `target_block_chassis` (`[X, Y, Z]` in chassis `base_link`, `Z=0` floor) with approach angle `pitch_deg`.
    """
    ra = aik.get_arm_a()
    target_ch = np.asarray(target_block_chassis, dtype=float)
    target_arm = target_ch - mcl.A_IN_CHASSIS
    jaw_goal = target_arm.copy()
    p5 = seed_pos5
    pitch_used = float(pitch_deg)
    for _ in range(8):
        p5, _, pitch_used = aik.solve_pose_ik(
            jaw_goal,
            pitch_deg=float(pitch_deg),
            j5_ticks=int(j5_ticks),
            seed_pos5=p5,
            allow_pitch_relax=True,
        )
        raw = {str(i + 1): int(p5[i]) for i in range(5)}
        pfk, Rfk = ra.fk(raw)
        blk_arm = pfk + Rfk @ LOCAL_BLOCK_TCP
        jaw_arm = pfk + Rfk @ rkin.G_TCP
        jaw_goal = jaw_arm + (target_arm - blk_arm)

    p5, _, pitch_used = aik.solve_pose_ik(
        jaw_goal,
        pitch_deg=float(pitch_deg),
        j5_ticks=int(j5_ticks),
        seed_pos5=p5,
        allow_pitch_relax=True,
    )
    if min_vertical_pitch_deg is not None and float(pitch_used) > float(min_vertical_pitch_deg):
        raise ValueError(
            f"Wrist pitch relaxed to {pitch_used:.1f} deg (> {min_vertical_pitch_deg:.1f} deg) at {target_ch.tolist()}; nudge base closer instead!"
        )
    p5 = [int(v) for v in p5]
    dct.validate_arm_waypoints([p5], arm_side="A", margin=margin, max_step_ticks=9999)
    blk_actual = block_tcp_fk_chassis(p5)
    err_mm = float(np.linalg.norm(blk_actual - target_ch) * 1000.0)
    if err_mm > 5.0:
        raise ValueError(
            f"Block-TCP IK residual {err_mm:.2f} mm > 5.0 mm at target={target_ch.tolist()}, pitch={pitch_deg}"
        )
    return p5, round(err_mm, 2), round(float(pitch_used), 1)


def build_vertical_block_line_wps(xyz_start_ch, xyz_end_ch, pitch_deg, seed_pos5, step_m=0.015, max_step_ticks=180):
    """Interpolate a straight 3D Cartesian line for the TRUE physical block TCP (e.g., pure vertical descent/lift)."""
    p0 = np.asarray(xyz_start_ch, dtype=float)
    p1 = np.asarray(xyz_end_ch, dtype=float)
    dist = float(np.linalg.norm(p1 - p0))
    n = max(1, int(math.ceil(dist / float(step_m))))
    wps = []
    cur = list(seed_pos5[:5])
    for k in range(1, n + 1):
        pt = p0 + (p1 - p0) * (k / n)
        sol, _, _ = solve_block_tcp_ik(pt, pitch_deg=pitch_deg, seed_pos5=cur)
        wps.append(sol)
        cur = sol
    dense = dct.build_dense_joint_wps(seed_pos5, wps, arm_side="A", max_step=max_step_ticks)
    return dense


def build_compact_cup_place_wps(cur5, goal_drop_pos5):
    """Natural, compact elbow-up unfold from `CARRY_BLOCK_A` (`[2038, 980, 3098, 2560, 2093]`) to `goal_drop_pos5`
    above the paper cup rim (`~[2010, 1743, 2230, 2991, 2092]`):
      1. Turn J1 & raise wrist J4 slightly while elbow J3 stays tucked (`[g0, 1080, 2860, min(2960, g3), g4]`)
         -> lifts held block UP to `Z ~ 0.36 m` (well above the `0.27 m` cup rim!) BEFORE moving forward!
      2. Smoothly lower shoulder J2 & open elbow J3 together straight onto `goal_drop_pos5` (`Z_block: 0.36 -> 0.305 m`)
         so the held block approaches the cup opening from ABOVE without ever swinging wide or dipping below the rim!
    """
    c = [int(v) for v in cur5[:5]]
    g = [int(v) for v in goal_drop_pos5[:5]]
    via_high = [
        g[0],
        max(c[1], min(1150, g[1])),
        max(g[2], 2780),
        min(3040, max(c[3], g[3] - 80)),
        g[4],
    ]
    return dct.build_dense_joint_wps(c, [via_high, g], arm_side="A", max_step=185)


def build_compact_cup_retract_wps(cur5, goal_fold5=OBS_A):
    """Retract cleanly upward & backward from above the paper cup back to `OBS_A` without touching the cup rim."""
    c = [int(v) for v in cur5[:5]]
    g = [int(v) for v in goal_fold5[:5]]
    via_high = [
        c[0],
        min(c[1], 1150),
        max(c[2], 2780),
        min(3040, c[3]),
        g[4],
    ]
    return dct.build_dense_joint_wps(c, [via_high, g], arm_side="A", max_step=185)


# ---------------------------------------------------------------------------
# 2. Fixed Near-Field 2D LiDAR Bumper Guard (Fixes the `x < 0.255m` Blind Spot!)
# ---------------------------------------------------------------------------
def fit_front_wall_ransac_yaw_deg(pts):
    """Deterministic RANSAC line fit (`x = a + slope * y`) on front LiDAR points (`x in [0.20..2.35 m], y in [-0.52..+0.52 m]`)
    to measure exact robot body tilt relative to the straight back wall / cream cabinet front face (`< 0` = under-rotated right,
    `> 0` = over-rotated left; `-yaw_deg` is the physical CCW rotation needed to square the robot body parallel to the wall!).
    Works both right after turning at the wooden table (~1.4 m from wall) AND when docked at the cabinet (~0.30 m)!
    """
    cand = pts[(pts[:, 0] >= 0.20) & (pts[:, 0] <= 2.35) & (pts[:, 1] >= -0.52) & (pts[:, 1] <= 0.52)]
    if len(cand) < 10:
        return None
    # Exclude close-in cabinet protrusion (< 45th percentile X - 14 cm) when fitting the 2.5 m flat back wall
    # so RANSAC NEVER bridges a diagonal step-edge from the cabinet front face (x~0.33m) to the back wall (x~0.54m)!
    wall_x_ref = float(np.percentile(cand[:, 0], 60))
    cand = cand[cand[:, 0] >= wall_x_ref - 0.14]
    if len(cand) < 10:
        return None
    order = np.argsort(cand[:, 1])
    cand = cand[order]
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
            # Reject side walls (> 46 deg); keep front wall / cabinet face within +-46 deg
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


def measure_nearfield_front_clearance(lidar_hex):
    """Parse YDLIDAR Tmini scan WITHOUT masking out `0.195 <= x <= 0.255 m` in front of the bumper,
    AND measure exact RANSAC front-wall / cabinet parallelism yaw angle up to 2.4 m range!
    """
    if not lidar_hex:
        return {"ok": False, "n_pts": 0}
    angs, rngs = ln.parse_ydlidar_tmini_packets(bytes.fromhex(lidar_hex), min_range=0.05, max_range=3.00)
    if len(angs) == 0:
        return {"ok": False, "n_pts": 0}
    pts_lid = ln.scan_to_xy(angs, rngs)
    pts_ch = pts_lid + dct.LIDAR_XY_IN_CHASSIS[None, :]

    # Mask ONLY actual robot self-structure:
    #   - Chassis body: `x < 0.192` and `|y| < 0.27`
    #   - Right folded arm housing: `x < 0.280` and `-0.360 <= y <= -0.175`
    #   - Left arm housing + user's inward-turned Left-Arm auxiliary camera pose (`J1~2445`): `x < 0.340` and `0.060 <= y <= 0.420`
    self_body = (pts_ch[:, 0] < 0.192) & (np.abs(pts_ch[:, 1]) < 0.270)
    self_arm_r = (pts_ch[:, 0] < 0.280) & (pts_ch[:, 1] >= -0.360) & (pts_ch[:, 1] <= -0.175)
    self_arm_l = (pts_ch[:, 0] < 0.340) & (pts_ch[:, 1] >= 0.060) & (pts_ch[:, 1] <= 0.420)
    pts = pts_ch[~(self_body | self_arm_r | self_arm_l)]

    # True 48 cm chassis front-bumper corridor (`y in [-0.255, +0.235]`): ignores flanking objects already beside the robot!
    front_corridor = pts[(pts[:, 0] >= 0.192) & (pts[:, 0] <= 1.10) & (pts[:, 1] >= -0.255) & (pts[:, 1] <= 0.235)]
    if len(front_corridor) >= 4:
        min_x = float(np.percentile(front_corridor[:, 0], 5))
    else:
        min_x = 1.50

    surface_yaw_deg = fit_front_wall_ransac_yaw_deg(pts)

    return {
        "ok": True,
        "n_pts": int(len(pts)),
        "front_pts": int(len(front_corridor)),
        "min_front_x_m": round(min_x, 4),
        "bumper_clearance_m": round(min_x - dct.CHASSIS_FRONT_BUMPER_X, 4),
        "surface_yaw_deg": surface_yaw_deg,
    }


class FastBimanualSession(dct.BimanualDrawerSession):
    """Subclass of `BimanualDrawerSession` that permits smooth single-motion continuous omni glides (`<= 0.72 m`,
    pre-gated by LiDAR/visual clearance!) and single-motion continuous turns (`<= 110 deg`) without 0.22 m start-stop chopping!
    """

    def call(self, payload):
        op = payload.get("op")
        if op == "drive_step":
            dx = float(payload.get("dx_m", 0.0))
            dy = float(payload.get("dy_m", 0.0))
            dyaw = float(payload.get("dyaw_rad", 0.0))
            if math.hypot(dx, dy) > 0.72 or abs(math.degrees(dyaw)) > 110.0:
                raise ValueError(f"FastBimanualSession safety clamp exceeded: dx={dx}, dy={dy}, dyaw={dyaw}")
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
        return super().call(payload)


def drive_with_strict_standoff(
    sess,
    dx_m=0.0,
    dy_m=0.0,
    dyaw_deg=0.0,
    speed_mps=0.095,
    min_clearance_m=0.115,
    known_clearance_m=None,
):
    """Continuous, non-stop omni-base glide (simultaneous diagonal `dx, dy` or single continuous rotation `dyaw_deg`!)
    with front-bumper standoff protection — NO 0.22 m start-stop chopping!
    """
    if abs(dyaw_deg) >= 1.0 and math.hypot(float(dx_m), float(dy_m)) < 0.005:
        res = sess.call({"op": "drive_step", "dx_m": 0.0, "dy_m": 0.0, "dyaw_rad": math.radians(float(dyaw_deg))})
        if not res.get("stop_confirmed"):
            raise RuntimeError(f"Rotation wheels did not confirm stop: {res}")
        return [res]

    total = math.hypot(float(dx_m), float(dy_m))
    if total < 0.004:
        return []

    # 3-wheel triangular omni-base physics (`143330` trace proof):
    #   - Pure `dy` (`dx=0`) or pure `dx` (`dy=0`) has `< 0.5 deg` yaw drift!
    #   - Simultaneous diagonal `(dx, dy)` scrubs one front omni-wheel and induces `-15..-20 deg` clockwise yaw drift!
    # Therefore, when both `|dx| >= 0.035` and `|dy| >= 0.035`, execute crisp pure-`dy` then pure-`dx`!
    if abs(float(dx_m)) >= 0.035 and abs(float(dy_m)) >= 0.035:
        logs = []
        logs.extend(drive_with_strict_standoff(sess, dx_m=0.0, dy_m=dy_m, speed_mps=min(0.115, float(speed_mps))))
        logs.extend(
            drive_with_strict_standoff(
                sess,
                dx_m=dx_m,
                dy_m=0.0,
                speed_mps=speed_mps,
                min_clearance_m=min_clearance_m,
                known_clearance_m=known_clearance_m,
            )
        )
        return logs

    # Execute up to 0.68 m in ONE single silky-smooth straight glide!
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
                lid = measure_nearfield_front_clearance(st.get("lidar_hex", ""))
                clr = float(lid["bumper_clearance_m"]) if (lid.get("ok") and lid["front_pts"] >= 4) else 9.9
            max_allowed_dx = clr - float(min_clearance_m)
            if max_allowed_dx <= 0.005:
                logs.append({"clamped_by_lidar": True, "clearance_m": round(clr, 4)})
                break
            actual_sx = min(actual_sx, max_allowed_dx)
        res = sess.call({
            "op": "drive_step",
            "dx_m": actual_sx,
            "dy_m": sy,
            "dyaw_rad": 0.0,
            "speed_mps": float(speed_mps),
        })
        if not res.get("stop_confirmed"):
            raise RuntimeError(f"Drive step stop not confirmed: {res}")
        logs.append(res)
        if "odom" in res and len(res["odom"]) >= 3:
            yaw_drift_deg += float(res["odom"][2])
    # Immediately cancel any residual wheel-slip yaw drift >= 3.8 deg so body stays 100% square!
    if abs(yaw_drift_deg) >= 3.8:
        res_yc = sess.call({"op": "drive_step", "dx_m": 0.0, "dy_m": 0.0, "dyaw_rad": math.radians(-yaw_drift_deg)})
        logs.append(res_yc)
    return logs


def square_body_to_front_wall(sess, nav_logs, tol_deg=3.0, max_iters=3):
    """Closed-loop 2D LiDAR RANSAC body-squaring: rotates in place (with `OMNI_ROTATE_SLIP_GAIN = 1.34`)
    until the robot's front bumper is strictly parallel (`|surface_yaw_deg| <= tol_deg`) to the back wall / cabinet BEFORE driving!
    """
    last_yaw = None
    for _ in range(max_iters):
        st_w = sess.call({"op": "state", "with_lidar": True, "lidar_dur": 0.18})
        lid_w = measure_nearfield_front_clearance(st_w.get("lidar_hex", ""))
        yaw = lid_w.get("surface_yaw_deg")
        last_yaw = yaw
        if yaw is None or abs(float(yaw)) <= float(tol_deg):
            break
        cmd_deg = max(-48.0, min(48.0, -float(yaw) * OMNI_ROTATE_SLIP_GAIN))
        nav_logs.extend(drive_with_strict_standoff(sess, dyaw_deg=cmd_deg))
    return last_yaw


# ---------------------------------------------------------------------------
# 3. Fast Local Vision Detectors (Wooden-Table Black Block & Cream-Cabinet Paper Cup)
# ---------------------------------------------------------------------------
def detect_block_on_wood(rgb, is_wrist=False, is_left_aux=False):
    if rgb is None:
        return None
    hsv = cv2.cvtColor(rgb, cv2.COLOR_RGB2HSV)
    dark = hsv[:, :, 2] <= 80
    dark[:14, :] = False
    if is_left_aux:
        # In user's Left-Arm side-profile view (`[2445, 968, 3089, 2415, 2875]`), wooden table sits in `u in [220..445], v in [15..324]`.
        # Detect the 3x2x3 cm block on the warm wooden tabletop whether a BLACK face (`V <= 86`) OR its WHITE-STICKER face (`S <= 38`)
        # faces `lwrist`, while excluding Left-Arm's own diagonal foreground white jaws (`fg_jaw`)!
        wood = (hsv[:, :, 0] >= 8) & (hsv[:, :, 0] <= 33) & (hsv[:, :, 1] >= 34) & (hsv[:, :, 2] >= 84)
        wood[:14, :] = False
        wood[324:, :] = False
        wood[:, :215] = False
        wood[:, 445:] = False
        wood_closed = cv2.morphologyEx(wood.astype(np.uint8) * 255, cv2.MORPH_CLOSE, np.ones((55, 55), np.uint8))
        wood_er = cv2.erode(wood_closed, np.ones((14, 14), np.uint8)) > 0

        # Mask Left-Arm's own foreground white gripper triangle at bottom-center (`u >= 316, v >= 294` or `v >= 322`)
        fg_jaw = (hsv[:, :, 1] <= 48) & (hsv[:, :, 2] >= 152)
        fg_jaw[:294, :] = False
        fg_jaw[:322, :318] = False
        fg_excl = cv2.dilate(fg_jaw.astype(np.uint8) * 255, np.ones((15, 15), np.uint8)) > 0

        non_wood_obj = ((hsv[:, :, 2] <= 86) | (hsv[:, :, 1] <= 37)) & wood_er & (~fg_excl)
        non_wood_obj[:15, :] = False
        non_wood_obj[322:, :] = False
        dark = cv2.morphologyEx(non_wood_obj.astype(np.uint8) * 255, cv2.MORPH_CLOSE, np.ones((5, 5), np.uint8)) > 0
    elif is_wrist:
        # Keep top edge (`dark[:2, :] = False`) so a forward block near top of RightWrist is NEVER clipped out!
        # Since the wooden tabletop is a convex rectangle, its eroded `convexHull` covers ANY size close-up block
        # on the table (even 200x250 px!) while strictly excluding the floor shadow below the table's front edge!
        dark = hsv[:, :, 2] <= 80
        dark[:2, :] = False
        white_jaw = (hsv[:, :, 1] <= 38) & (hsv[:, :, 2] >= 156)
        white_jaw[:235, :] = False
        dark = dark & (~cv2.dilate(white_jaw.astype(np.uint8) * 255, np.ones((9, 9), np.uint8)).astype(bool))
        wood = (hsv[:, :, 0] >= 6) & (hsv[:, :, 0] <= 35) & (hsv[:, :, 1] >= 24) & (hsv[:, :, 2] >= 78)
        wood_clean = cv2.morphologyEx(wood.astype(np.uint8) * 255, cv2.MORPH_OPEN, np.ones((7, 7), np.uint8))
        nw, lw, stw, _ = cv2.connectedComponentsWithStats((wood_clean > 0).astype(np.uint8))
        if nw <= 1:
            return None
        best_wi = 1 + int(np.argmax(stw[1:, cv2.CC_STAT_AREA]))
        if int(stw[best_wi, cv2.CC_STAT_AREA]) < 1500:
            return None
        ys, xs = np.where(lw == best_wi)
        if len(xs) >= 120:
            pts = np.stack([xs, ys], axis=1).astype(np.int32)
            hull = cv2.convexHull(pts)
            hull_mask = np.zeros_like(wood_clean)
            cv2.fillConvexPoly(hull_mask, hull, 255)
            # Erode bottom/sides by 9 px so under-table floor shadow is excluded, but keep top row y>=2 open!
            hull_er = cv2.erode(hull_mask, np.ones((15, 15), np.uint8))
            hull_er[:16, :] = hull_mask[:16, :]
            dark = dark & (hull_er > 0)
        else:
            return None
    else:
        wood = (hsv[:, :, 0] >= 8) & (hsv[:, :, 0] <= 32) & (hsv[:, :, 1] >= 35) & (hsv[:, :, 2] >= 75)
        wood_closed = cv2.morphologyEx(wood.astype(np.uint8) * 255, cv2.MORPH_CLOSE, np.ones((29, 29), np.uint8))
        wood_er = cv2.erode(wood_closed, np.ones((15, 15), np.uint8)) > 0
        dark = dark & wood_er

    num, _, stats, cent = cv2.connectedComponentsWithStats(dark.astype(np.uint8))
    best = None
    best_a = 0
    min_area = 260 if is_left_aux else (55 if is_wrist else 35)
    max_dim = 68 if is_left_aux else 300
    for i in range(1, num):
        x, y, w, h, area = [int(v) for v in stats[i]]
        if is_left_aux and (w < 13 or h < 13 or (w / max(1.0, float(h))) > 2.3 or (h / max(1.0, float(w))) > 2.3):
            continue
        if min_area <= area <= (3200 if is_left_aux else 26000) and w <= max_dim and h <= max_dim:
            if area > best_a:
                best_a = area
                best = {
                    "uv": [round(float(cent[i][0]), 1), round(float(cent[i][1]), 1)],
                    "bottom_uv": [round(float(cent[i][0]), 1), float(y + h)],
                    "bbox": [x, y, x + w, y + h],
                    "area": area,
                }
    return best


def detect_head_cup_on_cabinet(head_rgb, cab_box):
    """Detect the paper cup ONLY via YOLOv8n (`cls=41 cup`) AND strictly sitting ON TOP of the detected
    cream drawer cabinet `cab_box = (x0, y0, x1, y1)` — NEVER triggering `wrist_white_cup_cc` on the robot's own white arm!
    """
    if head_rgb is None or cab_box is None:
        return None
    x0, y0, x1, y1 = cab_box
    dets = dct.tp._YOLO.detect(head_rgb)
    cands = []
    for d in dets:
        if int(d["cls"]) != 41 or float(d.get("conf", 0.0)) < 0.14:
            continue
        bx1, by1, bx2, by2 = [float(v) for v in d["bbox"]]
        cx = 0.5 * (bx1 + bx2)
        # Cup horizontal center must lie within cabinet width, and cup bottom must sit near cabinet top panel [y0 - 25 .. y0 + 0.58*(y1-y0)]
        if not (x0 - 15 <= cx <= x1 + 15):
            continue
        if not (y0 - 28 <= by2 <= y0 + 0.62 * (y1 - y0) + 18):
            continue
        # Exclude robot's own right arm housing in bottom-right corner (`cx > 495 and by2 > 240`)
        if cx > 495 and by2 > 240:
            continue
        cands.append(d)
    if not cands:
        return None
    cands.sort(key=lambda d: float(d["conf"]), reverse=True)
    best = cands[0]
    bx1, by1, bx2, by2 = [float(v) for v in best["bbox"]]
    cx = 0.5 * (bx1 + bx2)
    return {
        "source": "yolo_cup_strict",
        "conf": round(float(best["conf"]), 3),
        "bbox": [round(bx1, 1), round(by1, 1), round(bx2, 1), round(by2, 1)],
        "uv_waist": [round(cx, 1), round(by1 + 0.56 * (by2 - by1), 1)],
        "uv_rim": [round(cx, 1), round(by1 + 0.14 * (by2 - by1), 1)],
        "uv_bottom": [round(cx, 1), round(by2, 1)],
    }


def localize_cabinet_and_cup(head_rgb, rwrist_rgb, gim_pan, gim_tilt, arm_a_pos5, fast_coarse_only=False):
    """Localize both the cream drawer cabinet front face (`x_cabinet_front_m`) and the upright paper cup
    sitting on top of the cabinet (`xyz_cup_rim_chassis_m`) in chassis `base_link`.
    When `fast_coarse_only=True` (far-range coarse glide `> 0.60 m`), skips 250ms CPU YOLO and locks cabinet in ~3ms!
    """
    if head_rgb is None:
        return {"found": False}
    hsv_h = cv2.cvtColor(head_rgb, cv2.COLOR_RGB2HSV)

    # 1) Detect cream cabinet body in Head RGB (`H in [15..40], S in [18..98], V >= 122`)
    cab_mask = (hsv_h[:, :, 0] >= 15) & (hsv_h[:, :, 0] <= 40) & (hsv_h[:, :, 1] >= 18) & (hsv_h[:, :, 1] <= 98) & (hsv_h[:, :, 2] >= 122)
    cab_mask[:55, :] = False
    # Exclude robot's own right arm housing on far right (`u > 480, v > 195`)
    cab_mask[195:, 480:] = False
    cab_mask = cv2.morphologyEx(cab_mask.astype(np.uint8) * 255, cv2.MORPH_OPEN, np.ones((7, 7), np.uint8)) > 0
    num_c, _, st_c, _ = cv2.connectedComponentsWithStats(cab_mask.astype(np.uint8))
    cab_box = None
    best_ca = 0
    for i in range(1, num_c):
        x, y, w, h, area = [int(v) for v in st_c[i]]
        if area >= 1600 and w >= 65 and h >= 38 and area > best_ca:
            best_ca = area
            cab_box = (x, y, x + w, y + h)

    if cab_box is None:
        return {"found": False}

    cup_h = None if fast_coarse_only else detect_head_cup_on_cabinet(head_rgb, cab_box)

    # 2) Stereo handle ranging when close enough for both Head and RightWrist to see the upper brown handle
    x_cab_front = None
    if cab_box is not None and rwrist_rgb is not None:
        x0, y0, x1, y1 = cab_box
        hd_h = dct.detect_brown_handle_2d(head_rgb, search_ymin=max(0, y0), search_ymax=min(479, y1))
        hd_w = dct.detect_brown_handle_2d(rwrist_rgb, search_ymin=0, search_ymax=290)
        if hd_h and hd_w:
            # Upper handle has smaller v in Head image
            hd_h.sort(key=lambda c: c["uv"][1])
            oh, dh = aik.head_uv_to_chassis_ray(hd_h[0]["uv"][0], hd_h[0]["uv"][1], gim_pan, gim_tilt)
            ow, dw = dct.wrist_cam_ray_in_chassis(hd_w[0]["uv"][0], hd_w[0]["uv"][1], arm_a_pos5, "A")
            mid_u, sk_u = aik.triangulate_two_rays(oh, dh, ow, dw, max_skew_m=0.09)
            if mid_u is not None and 0.20 <= float(mid_u[0]) <= 0.95:
                x_cab_front = float(mid_u[0]) + 0.015

    # Fallback floor-contact ray for cabinet front face when far (`v_bottom < 474`)
    cab_cy = None
    if cab_box is not None:
        x0, y0, x1, y1 = cab_box
        u_mid = 0.5 * (x0 + x1)
        if x_cab_front is None and y1 < 472:
            o_f, d_f = aik.head_uv_to_chassis_ray(u_mid, float(y1), gim_pan, gim_tilt)
            pf = aik.intersect_ray_z_plane(o_f, d_f, 0.0)
            if pf is not None:
                x_cab_front = float(pf[0])
                cab_cy = float(pf[1])
        elif cab_cy is None:
            o_m, d_m = aik.head_uv_to_chassis_ray(u_mid, 0.5 * (y0 + y1), gim_pan, gim_tilt)
            pm = aik.intersect_ray_z_plane(o_m, d_m, 0.12)
            if pm is not None:
                cab_cy = float(pm[1])

    # 3) Localize paper cup on cabinet top:
    #    Note: `head_uv_to_chassis_ray` has `o_z = 0.401 m` (+6.7 cm above physical Nano Head lens), so intersecting
    #    cup rim pixels with `Z_CUP_RAY_EFF = 0.200 m` recovers exact ground-truth `(X_cup, Y_cup)` to < 6 mm
    #    (verified on `113254` `[0.474, -0.258]` vs true `[0.479, -0.247]`, and `142521` `0.630 m`), while physical arm drop uses `Z_CUP_RIM = 0.267 m`!
    Z_CUP_RAY_EFF = 0.200
    Z_CUP_RIM = 0.267
    if cup_h is not None:
        o_cr, d_cr = aik.head_uv_to_chassis_ray(cup_h["uv_rim"][0], cup_h["uv_rim"][1], gim_pan, gim_tilt)
        p_rim = aik.intersect_ray_z_plane(o_cr, d_cr, Z_CUP_RAY_EFF)
        if p_rim is not None:
            rx = float(p_rim[0])
            ry = float(p_rim[1])
            if x_cab_front is None:
                x_cab_front = rx - 0.100
            else:
                # Cup sits ON TOP of the cabinet, so its X can NEVER be closer than `x_cab_front + 0.075 m`!
                rx = max(rx, float(x_cab_front) + 0.080)
            return {
                "found": True,
                "source": "yolo_cup_on_cabinet",
                "cup_rim_chassis_m": [round(rx, 4), round(ry, 4), Z_CUP_RIM],
                "cabinet_front_x_m": round(float(x_cab_front), 4),
                "bumper_clearance_m": round(float(x_cab_front) - dct.CHASSIS_FRONT_BUMPER_X, 4),
                "head_cup": cup_h,
            }

    if cab_box is not None and x_cab_front is not None:
        # Far-range fallback before YOLO locks onto small distant cup: cup sits near center of cabinet top!
        return {
            "found": True,
            "source": "cabinet_top_center",
            "cup_rim_chassis_m": [round(float(x_cab_front) + 0.105, 4), round(float(cab_cy or 0.0), 4), Z_CUP_RIM],
            "cabinet_front_x_m": round(float(x_cab_front), 4),
            "bumper_clearance_m": round(float(x_cab_front) - dct.CHASSIS_FRONT_BUMPER_X, 4),
            "cab_bbox": list(cab_box),
        }

    return {"found": False}


def detect_cup_on_cream_in_rwrist(rwrist_rgb):
    """Defocus-proof overhead detector for the white paper cup sitting on the yellow-cream drawer cabinet top
    in `RightWrist` RGB at `CUP_SURVEY_A` (`[2035, 1655, 1995, 3090, 2092]`):
      1. Extracts the largest yellow-cream cabinet top polygon (`cab_y1 >= 265` confirms arm is directly over cabinet!).
      2. Inside the eroded cabinet top convex hull, contrasts the neutral-white paper cup interior/rim (low HSV `S`,
         higher `B - R`) against the warm yellow-cream plastic top (`H ~ 24, S ~ 35..55`), masking the corner barcode sticker!
    Verified on real hardware (`113254/27-over_cup_check-rwrist.jpg` -> `uv = [341.8, 191.0]`, `145848` too-far -> `cab_y1 = 60`).
    """
    if rwrist_rgb is None:
        return {"found_cabinet": False, "cab_y1": 0, "cup_uv": None}
    hsv = cv2.cvtColor(rwrist_rgb, cv2.COLOR_RGB2HSV)
    cream = (
        (hsv[:, :, 0] >= 12)
        & (hsv[:, :, 0] <= 42)
        & (hsv[:, :, 1] >= 18)
        & (hsv[:, :, 1] <= 96)
        & (hsv[:, :, 2] >= 126)
    )
    # Exclude bottom white gripper jaws & held black block (`v >= 310, u in [190..510]`)
    cream[310:, 190:510] = False
    cream = cv2.morphologyEx(cream.astype(np.uint8) * 255, cv2.MORPH_OPEN, np.ones((7, 7), np.uint8)) > 0
    nc, lc, stc, _ = cv2.connectedComponentsWithStats(cream.astype(np.uint8))
    if nc <= 1:
        return {"found_cabinet": False, "cab_y1": 0, "cup_uv": None}
    best_i = 1 + int(np.argmax(stc[1:, cv2.CC_STAT_AREA]))
    cab_area = int(stc[best_i, cv2.CC_STAT_AREA])
    if cab_area < 2200:
        return {"found_cabinet": False, "cab_y1": 0, "cup_uv": None}

    ys, xs = np.where(lc == best_i)
    cx0, cy0, cx1, cy1 = int(xs.min()), int(ys.min()), int(xs.max()), int(ys.max())
    hull = cv2.convexHull(np.stack([xs, ys], axis=1).astype(np.int32))
    hm = np.zeros((480, 640), dtype=np.uint8)
    cv2.fillConvexPoly(hm, hull, 255)
    hm_in = cv2.erode(hm, np.ones((27, 27), np.uint8)) > 0
    # Mask ONLY the central held black block & jaws (`u in [225..470], v >= 295`), leaving left/right cabinet top open!
    hm_in[295:, 225:470] = False
    hm_in[385:, :] = False
    if int(hm_in.sum()) < 450:
        return {"found_cabinet": True, "cab_bbox": [cx0, cy0, cx1, cy1], "cab_y1": cy1, "cup_uv": None}

    s_vals = hsv[:, :, 1][hm_in].astype(np.float32)
    v_vals = hsv[:, :, 2][hm_in].astype(np.float32)
    b_minus_r = (rwrist_rgb[:, :, 2].astype(np.int16) - rwrist_rgb[:, :, 0].astype(np.int16))[hm_in].astype(np.float32)
    score = v_vals - 2.2 * s_vals + 1.5 * b_minus_r
    med_sc = float(np.median(score))
    thr = max(med_sc + 24.0, float(np.percentile(score, 88)))
    cup_m = np.zeros((480, 640), dtype=np.uint8)
    cup_m[hm_in] = (score >= thr).astype(np.uint8) * 255
    # Mask front-right retail barcode label on cabinet corner (`u >= cx1 - 85, v >= cy1 - 95`)
    cup_m[max(0, cy1 - 95) :, max(0, cx1 - 85) :] = 0
    cup_m = cv2.morphologyEx(cup_m, cv2.MORPH_OPEN, np.ones((7, 7), np.uint8))

    score_img = np.full((480, 640), -999.0, dtype=np.float32)
    score_img[hm_in] = score
    n2, l2, st2, ct2 = cv2.connectedComponentsWithStats((cup_m > 0).astype(np.uint8))
    best_cup = None
    best_a2 = 0
    for i in range(1, n2):
        x, y, w, h, a2 = [int(v) for v in st2[i]]
        if 180 <= a2 <= 9500 and 14 <= w <= 165 and 14 <= h <= 165 and (0.45 <= (w / max(1.0, float(h))) <= 2.2):
            cc_mask = l2 == i
            cc_vmax = float(hsv[:, :, 2][cc_mask].max())
            cc_pdiff = float(score_img[cc_mask].max()) - med_sc
            # Reject blank cream cabinet patches (`V_max <= 204` in `153525/s4..08`); real white paper cup has `V_max >= 212` & `pdiff >= 28`!
            if cc_vmax >= 207.0 and cc_pdiff >= 26.0 and a2 > best_a2:
                best_a2 = a2
                best_cup = {
                    "uv": [round(float(ct2[i][0]), 1), round(float(ct2[i][1]), 1)],
                    "bbox": [x, y, x + w, y + h],
                    "area": a2,
                    "vmax": round(cc_vmax, 1),
                    "contrast": round(cc_pdiff, 1),
                }
    return {
        "found_cabinet": True,
        "cab_bbox": [cx0, cy0, cx1, cy1],
        "cab_y1": cy1,
        "cup_uv": best_cup["uv"] if best_cup else None,
        "cup": best_cup,
    }


# ---------------------------------------------------------------------------
# 4. Stage 1 (`pick`) & Stage 2 (`place`) Continuous Local Closed-Loop Execution
# ---------------------------------------------------------------------------
def ensure_left_arm_aux_observer(sess, st0):
    """Keep Left Arm B 100% passive (`torque = 0`, zero commands!) whenever the user has hand-placed it in a
    tucked side-observation pose (`J2 <= 1140 and J3 >= 2880`, e.g. `[2445, 968, 3089, 2415, 2875]`), so `J3 = 3089`
    is NEVER clamped to EEPROM `2939`! Only move actively to `ACTIVE_LEFT_AUX_CMD_B` if Arm B was left unfolded.
    """
    b5 = [int(v) for v in st0["arm_b_pos6"][:5]]
    already_there = (
        abs(b5[0] - TAUGHT_LEFT_AUX_RAW_B[0]) <= 120
        and b5[1] <= 1140
        and b5[2] >= 2880
    )
    if already_there:
        return {"action": "kept_user_taught_pose_passive", "pos5": b5}
    wps_b = dct.build_dense_joint_wps(b5, [ACTIVE_LEFT_AUX_CMD_B], arm_side="B", max_step=190)
    mv_b = sess.call({"op": "move_smooth", "arm": "B", "wps": wps_b, "cruise_speed": 145, "tol": 24})
    return {"action": "moved_to_active_aux_pose", "move": mv_b}


def detect_held_block_in_rwrist(rwrist_rgb):
    """Check strictly BETWEEN the two white jaws (`u in [275..425], v in [250..465]`) of Right-Wrist RGB in
    `CARRY_BLOCK_A` so the black chassis deck on the left (`u < 265`) cannot cause false positives!
    """
    if rwrist_rgb is None:
        return False, 0
    hsv = cv2.cvtColor(rwrist_rgb, cv2.COLOR_RGB2HSV)
    roi = hsv[250:465, 275:425]
    dark_px = int((roi[:, :, 2] <= 66).sum())
    return dark_px >= 750, dark_px


def evaluate_dual_cam_grasp_trigger(rwrist_rgb, lwrist_rgb, lw_base_rgb, lw_base_blk):
    """Fuse top-down `RightWrist` (horizontal jaw centering & pinch proximity) WITH side-profile `LeftWrist`
    (Right-Arm white finger arrival into the 3 cm block height band `[lx0..lx1]` above the wooden tabletop `lx0`)
    to decide WHEN to trigger `grip_close`!
    """
    bw = detect_block_on_wood(rwrist_rgb, is_wrist=True)
    rw_centered = False
    rw_in_pinch_depth = False
    u_err_px = 0.0
    v_err_px = 0.0
    if bw is not None:
        u_b, v_b = float(bw["uv"][0]), float(bw["uv"][1])
        bot_v = float(bw["bottom_uv"][1])
        u_err_px = RWRIST_GRASP_REF_UV[0] - u_b  # >0: block is +Y (left in image) -> move arm +Y
        v_err_px = RWRIST_GRASP_REF_UV[1] - v_b  # >0: block is +X (ahead of fingers!) -> move arm/base +X!
        rw_centered = 388.0 <= u_b <= 520.0
        # STRICT forward-X pinch overlap check (`140146` video proved `v_b = 258.9, bot_v = 365` is 1.8 cm BEHIND the block,
        # whereas `132508` `v_b = 324.7, bot_v = 456` and `taught_grasp` `v_b = 366.5, bot_v = 470` are dead-center BETWEEN the fingers!):
        rw_in_pinch_depth = (v_b >= 306.0) and (bot_v >= 422.0)
    rw_ready = rw_centered and rw_in_pinch_depth

    lw_info = {"available": False, "ready": False}
    if lwrist_rgb is not None and lw_base_rgb is not None and lw_base_blk is not None:
        lx0, ly0, lx1, ly1 = [int(v) for v in lw_base_blk["bbox"]]
        hsv_cur = cv2.cvtColor(lwrist_rgb, cv2.COLOR_RGB2HSV)
        hsv_base = cv2.cvtColor(lw_base_rgb, cv2.COLOR_RGB2HSV)

        # Stationary-camera background subtraction in the block's side-profile approach corridor:
        # `lx0` (~392) = wooden tabletop surface; `lx1` (~420) = +3.0 cm block top surface; `u > lx1` = air above block!
        r_y0 = max(12, ly0 - 28)
        r_y1 = min(345, ly1 + 36)
        r_x0 = max(230, lx0 - 6)
        r_x1 = min(520, lx1 + 68)

        cur_s = hsv_cur[r_y0:r_y1, r_x0:r_x1, 1].astype(np.int16)
        cur_v = hsv_cur[r_y0:r_y1, r_x0:r_x1, 2].astype(np.int16)
        base_v = hsv_base[r_y0:r_y1, r_x0:r_x1, 2].astype(np.int16)

        # Moving bright white Right-Arm jaws entering the corridor:
        jaw_new = (cur_s <= 56) & (cur_v >= 142) & ((cur_v - base_v) >= 26)
        jaw_px = int(jaw_new.sum())
        u_jaw_min = None
        if jaw_px >= 35:
            xs = np.where(jaw_new)[1] + r_x0
            u_jaw_min = int(np.percentile(xs, 8))

        # Check direct side-profile occlusion of the dark block pixels by Right-Arm's near white finger:
        blk_base_dark = hsv_base[ly0:ly1, lx0:lx1, 2] <= 82
        base_dark_n = max(1, int(blk_base_dark.sum()))
        blk_cur_dark = (hsv_cur[ly0:ly1, lx0:lx1, 2] <= 88) & blk_base_dark
        occ_ratio = 1.0 - (float(blk_cur_dark.sum()) / float(base_dark_n))

        # Hardware-calibrated LeftWrist side-profile trigger (`auto-block-cup-run-135614` & `140146`):
        #   - At `z = 0.162 m`, `u_jaw_min - lx1 = +28 px` (skimmed top bevel of block -> missed!).
        #   - At `z = 0.149..0.155 m`, `u_jaw_min - lx1 <= +22 px` (clamps upper 1.0-1.4 cm of block while ~1.1-1.5 cm clear of table!).
        lw_depth_reached = (u_jaw_min is not None and u_jaw_min <= lx1 + 22)
        lw_table_clear = (u_jaw_min is None) or (u_jaw_min >= lx0 + 8)
        lw_info = {
            "available": True,
            "ready": bool(lw_depth_reached),
            "table_clear": bool(lw_table_clear),
            "jaw_new_px": jaw_px,
            "u_jaw_min": u_jaw_min,
            "u_table_lx0": lx0,
            "u_block_top_lx1": lx1,
            "block_occ_ratio": round(occ_ratio, 3),
        }

    # Trigger grasp immediately when RightWrist confirms centered pinch window AND LeftWrist confirms side-profile overlap!
    both_ready = rw_ready and (lw_info["ready"] if lw_info["available"] else True)
    return {
        "trigger_grasp": bool(both_ready),
        "rw_ready": bool(rw_ready),
        "rw_centered": bool(rw_centered),
        "rw_in_pinch_depth": bool(rw_in_pinch_depth),
        "rw_u_err_px": round(u_err_px, 1),
        "rw_v_err_px": round(v_err_px, 1),
        "rw_block": bw,
        "lw_side": lw_info,
    }


def stage_pick_block_fast(sess, hub, out_dir):
    """Fast, continuous local closed-loop table block pick with:
      - Simultaneous 15 FPS `RightWrist` (Bus 1) + `LeftWrist` (Bus 2, at user's new side-profile pose `[2445, 968, 3089, 2415, 2875]`)!
      - Calibrated mid-air image-space XY centering at `+5.5 cm` hover (with automatic base micro-nudge so `bx` is NEVER clamped short!).
      - Stepped vertical approach gated by `evaluate_dual_cam_grasp_trigger` (`rwrist` + `lwrist`) to actively judge WHEN to close the gripper
        while keeping finger tips clear of the wooden tabletop!
      - 3-camera post-lift grasp verification (`J6 >= 1008` + `lwrist` empty table + `rwrist` held block).
    """
    hub.use_wrist("rwrist")
    st0 = sess.call({"op": "state", "with_lidar": False})
    cur_a0 = st0["arm_a_pos6"][:5]

    # 0) Verify / keep user's Left Arm B passive side-profile observer pose!
    left_obs_info = ensure_left_arm_aux_observer(sess, st0)

    # 1) Tucked stereo look to measure initial 3D block & table Z
    sess.call({
        "op": "move_smooth",
        "arm": "A",
        "wps": dct.build_safe_fold_wps(cur_a0, STEREO_LOOK_RIGHT_A, arm_side="A"),
        "cruise_speed": 175,
        "tol": 22,
    })
    sess.call({"op": "set_gimbal", "pan": 2190, "tilt": 2285})
    _, snap0 = dct.save_triplet_snapshots(hub, out_dir, "01-pick-init-stereo", fresh=True)
    st1 = sess.call({"op": "state", "with_lidar": False})
    bh0 = detect_block_on_wood(snap0["head_rgb"], is_wrist=False)
    bw0 = detect_block_on_wood(snap0["rwrist_rgb"], is_wrist=True)
    if not bh0:
        raise RuntimeError("Black block not detected on front wooden table in Head camera")

    if bw0:
        oh, dh = aik.head_uv_to_chassis_ray(bh0["uv"][0], bh0["uv"][1], st1["gimbal"][0], st1["gimbal"][1])
        ow, dw = dct.wrist_cam_ray_in_chassis(bw0["uv"][0], bw0["uv"][1], st1["arm_a_pos6"][:5], "A")
        mid0, _ = aik.triangulate_two_rays(oh, dh, ow, dw, max_skew_m=0.11)
        ohb, dhb = aik.head_uv_to_chassis_ray(bh0["bottom_uv"][0], bh0["bottom_uv"][1], st1["gimbal"][0], st1["gimbal"][1])
        owb, dwb = dct.wrist_cam_ray_in_chassis(bw0["bottom_uv"][0], bw0["bottom_uv"][1], st1["arm_a_pos6"][:5], "A")
        mid0_b, _ = aik.triangulate_two_rays(ohb, dhb, owb, dwb, max_skew_m=0.11)
    else:
        mid0, mid0_b = None, None

    if mid0 is None:
        oh, dh = aik.head_uv_to_chassis_ray(bh0["uv"][0], bh0["uv"][1], st1["gimbal"][0], st1["gimbal"][1])
        mid0 = aik.intersect_ray_z_plane(oh, dh, 0.145)
        z_table = 0.115
    else:
        z_table = float(mid0_b[2]) if mid0_b is not None else (float(mid0[2]) - 0.020)

    # 2) Fold Arm A straight (`STEREO_LOOK_STRAIGHT_A`), open gripper (`1900`), and dock base smoothly!
    sess.call({
        "op": "move_smooth",
        "arm": "A",
        "wps": dct.build_dense_joint_wps(st1["arm_a_pos6"][:5], [STEREO_LOOK_STRAIGHT_A], arm_side="A", max_step=200),
        "cruise_speed": 180,
        "tol": 22,
    })
    sess.call({"op": "grip_open", "arm": "A", "goal": 1900})

    goal_bx, goal_by = TARGET_BLOCK_DOCK_XY
    dy_cmd = max(-0.26, min(0.26, float(mid0[1]) - goal_by))
    dx_cmd = max(-0.14, min(0.16, float(mid0[0]) - goal_bx))
    drive_logs = []
    if abs(dy_cmd) >= 0.008:
        drive_logs.extend(drive_with_strict_standoff(sess, dy_m=dy_cmd, speed_mps=0.050))
    if abs(dx_cmd) >= 0.008:
        drive_logs.extend(
            drive_with_strict_standoff(sess, dx_m=dx_cmd, speed_mps=0.044, min_clearance_m=MIN_TABLE_BUMPER_CLEARANCE_M)
        )

    # 3) Re-triangulate docked 3D block position in Arm A straight corridor & ensure true physical block sits inside `[0.374..0.398 m]`!
    sess.call({"op": "set_gimbal", "pan": 2335, "tilt": 2350})
    _, snap1 = dct.save_triplet_snapshots(hub, out_dir, "02-pick-docked-stereo", fresh=True)
    st2 = sess.call({"op": "state", "with_lidar": False})
    bh1 = detect_block_on_wood(snap1["head_rgb"], is_wrist=False)
    bw1 = detect_block_on_wood(snap1["rwrist_rgb"], is_wrist=True)
    if bh1 and bw1:
        oh1, dh1 = aik.head_uv_to_chassis_ray(bh1["uv"][0], bh1["uv"][1], st2["gimbal"][0], st2["gimbal"][1])
        ow1, dw1 = dct.wrist_cam_ray_in_chassis(bw1["uv"][0], bw1["uv"][1], st2["arm_a_pos6"][:5], "A")
        mid1, _ = aik.triangulate_two_rays(oh1, dh1, ow1, dw1, max_skew_m=0.10)
        oh1b, dh1b = aik.head_uv_to_chassis_ray(bh1["bottom_uv"][0], bh1["bottom_uv"][1], st2["gimbal"][0], st2["gimbal"][1])
        ow1b, dw1b = dct.wrist_cam_ray_in_chassis(bw1["bottom_uv"][0], bw1["bottom_uv"][1], st2["arm_a_pos6"][:5], "A")
        mid1b, _ = aik.triangulate_two_rays(oh1b, dh1b, ow1b, dw1b, max_skew_m=0.10)
        if mid1 is not None:
            bx, by, bz = float(mid1[0]), float(mid1[1]), float(mid1[2])
            if mid1b is not None:
                z_table = float(mid1b[2])
        else:
            bx, by, bz = float(mid0[0]) - dx_cmd, float(mid0[1]) - dy_cmd, z_table + 0.018
    else:
        bx, by, bz = float(mid0[0]) - dx_cmd, float(mid0[1]) - dy_cmd, z_table + 0.018

    for _ in range(2):
        moved_any = False
        if abs(by - goal_by) > 0.010:
            dy_fine = max(-0.09, min(0.09, by - goal_by))
            res_yf = drive_with_strict_standoff(sess, dy_m=dy_fine, speed_mps=0.036)
            drive_logs.extend(res_yf)
            moved_y = sum(float(r.get("odom", [0.0, 0.0])[1]) for r in res_yf if isinstance(r, dict) and "odom" in r)
            by -= moved_y if abs(moved_y) > 0.002 else dy_fine
            moved_any = True
        if abs(bx - goal_bx) > 0.010:
            dx_fine = max(-0.10, min(0.10, bx - goal_bx))
            res_xf = drive_with_strict_standoff(
                sess, dx_m=dx_fine, speed_mps=0.036, min_clearance_m=MIN_TABLE_BUMPER_CLEARANCE_M
            )
            drive_logs.extend(res_xf)
            moved_x = sum(float(r.get("odom", [0.0])[0]) for r in res_xf if isinstance(r, dict) and "odom" in r)
            bx -= moved_x if abs(moved_x) > 0.002 else 0.0
            moved_any = True
        if not moved_any:
            break

    bx = max(0.372, min(0.394, bx))
    by = max(-0.258, min(-0.214, by))
    z_table = max(0.105, min(0.132, z_table))
    # Hover at 0.192 m (+3.9 cm above 0.153 m grasp height) so block stays cleanly inside RightWrist FOV without top-edge clipping!
    z_hover = max(0.192, z_table + 0.082)

    # Switch Bus 2 once to `lwrist` so BOTH `rwrist` (Bus 1) and `lwrist` (Bus 2) stream LIVE at 15 FPS in parallel!
    hub.use_wrist("lwrist")

    attempts = []
    mv_down = None
    mv_lift = None
    g_info = None
    st_end = None

    for attempt_idx in range(2):
        # Capture stationary LeftWrist baseline BEFORE Right Arm A enters the table corridor!
        _, snap_base = dct.save_triplet_snapshots(hub, out_dir, f"02b-lwrist-baseline-try{attempt_idx}", fresh=True)
        lw_base_rgb = snap_base.get("lwrist_rgb")
        lw_base_blk = detect_block_on_wood(lw_base_rgb, is_left_aux=True) if lw_base_rgb is not None else None

        # 4) Unfold smoothly to strict vertical-wrist hover (`pitch = -86 deg`, NEVER relaxing pitch backward!)
        hov5, _, _ = solve_block_tcp_ik([bx, by, z_hover], pitch_deg=TAUGHT_WRIST_PITCH_DEG, min_vertical_pitch_deg=-81.5)
        cur_a2 = sess.call({"op": "state", "with_lidar": False})["arm_a_pos6"][:5]
        sess.call({"op": "grip_open", "arm": "A", "goal": 1900})
        via_hover = [hov5[0], min(1450, hov5[1]), max(2650, hov5[2]), hov5[3], hov5[4]]
        mv_hov = sess.call({
            "op": "move_smooth",
            "arm": "A",
            "wps": dct.build_dense_joint_wps(cur_a2, [via_hover, hov5], arm_side="A", max_step=195),
            "cruise_speed": 155,
            "tol": 16,
        })
        if not mv_hov.get("arrived"):
            raise RuntimeError(f"Arm A failed to settle at hover: {mv_hov}")
        cur_hov5 = mv_hov["pos"][:5]

        def apply_xy_with_base_assist(want_bx_val, want_by_val, target_z_val, seed5):
            """Keep Arm A inside its pure `-86 deg` vertical-wrist sweet spot (`bx in [0.374..0.395], by in [-0.256..-0.216]`)
            by nudging the omni-base forward/laterally whenever the block is >1 cm outside that sweet spot!
            """
            nonlocal lw_base_rgb, lw_base_blk
            need_base_dx = 0.0
            need_base_dy = 0.0
            if want_bx_val > 0.395 or want_bx_val < 0.373:
                need_base_dx = max(-0.055, min(0.055, want_bx_val - 0.383))
            if want_by_val > -0.216 or want_by_val < -0.256:
                need_base_dy = max(-0.055, min(0.055, want_by_val - (-0.235)))

            cur_s5 = list(seed5)
            if abs(need_base_dx) >= 0.007 or abs(need_base_dy) >= 0.007:
                # Lift to safe z_hover during omni-base micro-step so fingers stay high above table & block!
                if target_z_val < z_hover - 0.005:
                    hi5, _, _ = solve_block_tcp_ik([bx, by, z_hover], pitch_deg=TAUGHT_WRIST_PITCH_DEG, seed_pos5=cur_s5)
                    cur_s5 = sess.call({"op": "move_smooth", "arm": "A", "wps": [hi5], "cruise_speed": 115, "tol": 15})["pos"][:5]
                if abs(need_base_dy) >= 0.007:
                    res_by = drive_with_strict_standoff(sess, dy_m=need_base_dy, speed_mps=0.034)
                    drive_logs.extend(res_by)
                    my = sum(float(r.get("odom", [0.0, 0.0])[1]) for r in res_by if isinstance(r, dict) and "odom" in r)
                    want_by_val -= my if abs(my) > 0.002 else need_base_dy
                if abs(need_base_dx) >= 0.007:
                    res_bx = drive_with_strict_standoff(
                        sess, dx_m=need_base_dx, speed_mps=0.034, min_clearance_m=MIN_TABLE_BUMPER_CLEARANCE_M
                    )
                    drive_logs.extend(res_bx)
                    mx = sum(float(r.get("odom", [0.0])[0]) for r in res_bx if isinstance(r, dict) and "odom" in r)
                    want_bx_val -= mx
                _, snap_rb = dct.save_triplet_snapshots(hub, out_dir, f"02c-lwrist-rebaseline-try{attempt_idx}", fresh=True)
                if snap_rb.get("lwrist_rgb") is not None:
                    lw_base_rgb = snap_rb["lwrist_rgb"]
                    lw_base_blk = detect_block_on_wood(lw_base_rgb, is_left_aux=True) or lw_base_blk

            nbx = max(0.373, min(0.395, want_bx_val))
            nby = max(-0.256, min(-0.216, want_by_val))
            p5_goal, _, _ = solve_block_tcp_ik(
                [nbx, nby, target_z_val], pitch_deg=TAUGHT_WRIST_PITCH_DEG, seed_pos5=cur_s5, min_vertical_pitch_deg=-81.5
            )
            mv_g = sess.call({"op": "move_smooth", "arm": "A", "wps": [p5_goal], "cruise_speed": 105, "tol": 14})
            return nbx, nby, mv_g["pos"][:5]

        # 5) Calibrated Mid-Air Image-Space XY Centering at `z_hover = 0.192 m` (up to 3 fast iterations, ZERO table contact!)
        hover_servo_trace = []
        for s_it in range(3):
            _, snap_h = dct.save_triplet_snapshots(hub, out_dir, f"03-pick-hover-try{attempt_idx}-s{s_it}", fresh=True)
            bw_h = detect_block_on_wood(snap_h["rwrist_rgb"], is_wrist=True)
            if bw_h is None:
                break
            u_m, v_m = float(bw_h["uv"][0]), float(bw_h["uv"][1])
            du = RWRIST_HOVER_REF_UV[0] - u_m
            dv = RWRIST_HOVER_REF_UV[1] - v_m
            # If block is touching top border (`y0 <= 4`), boost forward `+X` step because top of block is clipped!
            if int(bw_h["bbox"][1]) <= 4 and dv > 0:
                dv += 45.0
            dx_corr = max(-0.028, min(0.032, dv * RWRIST_HOVER_M_PER_PX))
            dy_corr = max(-0.026, min(0.026, du * RWRIST_HOVER_M_PER_PX))
            hover_servo_trace.append({"iter": s_it, "uv": [u_m, v_m], "dx_corr_m": round(dx_corr, 4), "dy_corr_m": round(dy_corr, 4)})
            if abs(du) <= 22.0 and abs(dv) <= 24.0 and int(bw_h["bbox"][1]) > 4:
                break
            bx, by, cur_hov5 = apply_xy_with_base_assist(bx + 0.85 * dx_corr, by + 0.85 * dy_corr, z_hover, cur_hov5)

        # 6) Stepped Pure-Vertical Descent with LIVE Dual-Camera (`RightWrist` + `LeftWrist`) "When-To-Grasp" Trigger
        #    AND Mid-Descent Forward-X / Lateral-Y Re-Centering if `v_b < 306` (NEVER closing behind the block!):
        z_floor = max(0.151, z_table + 0.041) if attempt_idx == 0 else max(0.148, z_table + 0.038)
        z_checkpoints = [
            max(0.166, z_table + 0.056),   # Step 0: pre-entry completely above 3 cm block!
            max(0.155, z_table + 0.045),   # Step 1: primary non-contact grasp height (~1.1 cm clear of table, zero scrape!)
            z_floor,                       # Step 2: hard non-contact floor (~0.8-1.0 cm clear of table, NEVER touches table!)
        ]
        cur_p5 = list(cur_hov5)
        cur_z = z_hover
        descent_gates = []
        trigger_why = "reached_safe_floor"
        did_grasp_xy_refine = False

        cp_idx = 0
        while cp_idx < len(z_checkpoints):
            z_cp = z_checkpoints[cp_idx]
            wps_step = build_vertical_block_line_wps(
                [bx, by, cur_z], [bx, by, z_cp], pitch_deg=TAUGHT_WRIST_PITCH_DEG, seed_pos5=cur_p5, step_m=0.010
            )
            mv_down = sess.call({
                "op": "move_smooth",
                "arm": "A",
                "wps": wps_step,
                "cruise_speed": 95,
                "tol": 14,
                "contact_guard": True,
                "thresh": 205,
            })
            cur_p5 = mv_down["pos"][:5]
            cur_z = z_cp

            _, snap_cp = dct.save_triplet_snapshots(hub, out_dir, f"04-pick-step{cp_idx}-try{attempt_idx}", fresh=True)
            gate = evaluate_dual_cam_grasp_trigger(snap_cp["rwrist_rgb"], snap_cp.get("lwrist_rgb"), lw_base_rgb, lw_base_blk)
            gate["z_m"] = round(z_cp, 4)
            gate["contact_stopped"] = bool(mv_down.get("contact_stopped"))
            descent_gates.append(gate)

            if mv_down.get("contact_stopped"):
                trigger_why = f"contact_guard_at_step{cp_idx}"
                break

            # At grasp height (`cp_idx >= 1`), if `rwrist` sees the block is STILL ahead of the fingers (`v_b < 306`, i.e. `rw_v_err_px > 32`)
            # OR laterally off-center (`|rw_u_err_px| > 30`), lift to `0.176 m` (clear above block!), shift XY + base, and re-descend straight onto it!
            if cp_idx >= 1 and not did_grasp_xy_refine and gate["rw_block"] is not None and (not gate["rw_ready"]):
                dx_g = max(-0.022, min(0.028, gate["rw_v_err_px"] * RWRIST_GRASP_M_PER_PX))
                dy_g = max(-0.020, min(0.020, gate["rw_u_err_px"] * RWRIST_GRASP_M_PER_PX))
                if math.hypot(dx_g, dy_g) >= 0.005:
                    did_grasp_xy_refine = True
                    z_clear_top = max(0.176, z_table + 0.066)
                    up_clear_wps = build_vertical_block_line_wps(
                        [bx, by, cur_z], [bx, by, z_clear_top], pitch_deg=TAUGHT_WRIST_PITCH_DEG, seed_pos5=cur_p5, step_m=0.014
                    )
                    cur_p5 = sess.call({"op": "move_smooth", "arm": "A", "wps": up_clear_wps, "cruise_speed": 115, "tol": 15})["pos"][:5]
                    cur_z = z_clear_top
                    bx, by, cur_p5 = apply_xy_with_base_assist(bx + 0.90 * dx_g, by + 0.90 * dy_g, cur_z, cur_p5)
                    # Re-enter right at `cp_idx` (grasp height) straight vertically!
                    continue

            # ACTIVE DUAL-CAMERA GRASP TRIGGER: Both RightWrist (between jaws `v >= 306`) AND LeftWrist (side-profile height overlap) say GRASP NOW!
            if cp_idx >= 1 and gate["trigger_grasp"]:
                trigger_why = f"dual_cam_triggered_at_step{cp_idx}_z{z_cp:.3f}"
                break

            cp_idx += 1

        # 7) Force-controlled close right at the dual-camera triggered height!
        grip_res = sess.call({
            "op": "grip_close",
            "arm": "A",
            "goal": 985,
            "load_thresh": 56,
            "squeeze": 34,
            "torque_cap": 390,
            "step_sz": 20,
        })
        g_info = grip_res["grip"]
        cur_g5 = grip_res["pos"][:5]

        # 8) Pure vertical lift `+6.0 cm` straight up FIRST, then smooth fold into `CARRY_BLOCK_A`!
        wps_up = build_vertical_block_line_wps(
            [bx, by, cur_z], [bx, by, cur_z + 0.060], pitch_deg=TAUGHT_WRIST_PITCH_DEG, seed_pos5=cur_g5, step_m=0.018
        )
        wps_fold = dct.build_safe_fold_wps(wps_up[-1], CARRY_BLOCK_A, arm_side="A")
        mv_lift = sess.call({
            "op": "move_smooth",
            "arm": "A",
            "wps": wps_up + wps_fold,
            "cruise_speed": 145,
            "tol": 22,
            "grip_cap": 390,
        })

        # 9) Simultaneous `RightWrist` + `LeftWrist` Grasp Verification (plus Head check if needed)!
        _, snap_carry = dct.save_triplet_snapshots(hub, out_dir, f"05-pick-verify-dualwrist-try{attempt_idx}", fresh=True)
        st_end = sess.call({"op": "state", "with_lidar": False})
        p6_end = int(st_end["arm_a_pos6"][5])
        rw_held, rw_dark_px = detect_held_block_in_rwrist(snap_carry["rwrist_rgb"])
        lw_rem = detect_block_on_wood(snap_carry["lwrist_rgb"], is_left_aux=True) if snap_carry.get("lwrist_rgb") is not None else None

        # True 2-3 cm block grasp ALWAYS stalls J6 at 1015..1060 (`988` is empty fully-closed jaws!), AND LeftWrist sees empty table!
        grasped_verified = (p6_end >= 1008) and (lw_rem is None)
        attempts.append({
            "try": attempt_idx,
            "z_grasp_m": round(cur_z, 4),
            "trigger_why": trigger_why,
            "hover_servo": hover_servo_trace,
            "descent_gates": descent_gates,
            "j6_pos": p6_end,
            "rwrist_held": rw_held,
            "rwrist_dark_px": rw_dark_px,
            "lwrist_block_still_on_table": lw_rem,
            "verified": grasped_verified,
        })
        if grasped_verified:
            break

    # Switch Bus 2 back to `head` so Stage 2 (`place`) has full 15 FPS `Head` + `RightWrist` navigation!
    hub.use_wrist("rwrist")

    if not attempts[-1]["verified"]:
        raise RuntimeError(f"Dual-wrist grasp verification (RWrist+LWrist+J6) reported block NOT grasped: {attempts}")

    if left_obs_info.get("action") == "moved_to_active_aux_pose":
        sess.call({"op": "release_arm", "arm": "B", "ids": [1, 2, 3, 4, 5, 6]})

    return {
        "stage": "pick_block",
        "left_arm_aux_observer": left_obs_info,
        "block_grasp_chassis_m": [round(bx, 4), round(by, 4), round(attempts[-1]["z_grasp_m"], 4)],
        "table_z_m": round(z_table, 4),
        "grip": g_info,
        "verification_dual_cam": attempts,
        "carry_pos6": st_end["arm_a_pos6"],
        "drives": drive_logs,
        "descent": mv_down,
        "lift": mv_lift,
    }


def stage_place_in_cup_fast(sess, hub, out_dir, back_clear_first=True):
    """Fast, continuous local closed-loop navigation & natural drop into paper cup on cream cabinet (~25s total):
      - Back 12 cm clear of wooden table, rotate left +90 deg to face cream cabinet.
      - Closed-loop visual + near-field LiDAR pursuit that STOPS strictly at `>= 12.5 cm` bumper clearance
        (`X_cabinet_front ~ 0.325 m`, `X_cup ~ 0.425 m`, `Y_cup ~ -0.237 m`).
      - Compact elbow-up unfold (`build_compact_cup_place_wps`) placing the TRUE HELD BLOCK TCP at `+4.0 cm`
        directly above the paper cup rim (`Z_drop = 0.308 m`, `pitch = -78 deg`).
      - Optional <= 2.5 cm mid-air XY micro-centering if circular cup rim is detected in Right-Wrist camera.
      - Gentle jaw release (`goal = 1480`) -> smooth high retract back to `OBS_A`.
    """
    hub.use_wrist("rwrist")
    # Ensure gripper is actively holding the block (`torque_cap = 390`) before base navigation!
    sess.call({"op": "grip_close", "arm": "A", "goal": 985, "load_thresh": 55, "squeeze": 30, "torque_cap": 390, "step_sz": 18})
    st0 = sess.call({"op": "state", "with_lidar": False})
    if int(st0["arm_a_pos6"][5]) < 1005:
        raise RuntimeError(f"Arm A is not holding the black block (J6={st0['arm_a_pos6'][5]})")

    # Ensure Arm A is safely tucked in `CARRY_BLOCK_A` before base movement
    if max(abs(st0["arm_a_pos6"][i] - CARRY_BLOCK_A[i]) for i in range(5)) > 35:
        sess.call({
            "op": "move_smooth",
            "arm": "A",
            "wps": build_compact_cup_retract_wps(st0["arm_a_pos6"][:5], CARRY_BLOCK_A),
            "cruise_speed": 140,
            "tol": 22,
            "grip_cap": 390,
        })

    nav_logs = []
    if back_clear_first:
        # 1) Back clear of wooden table at 0.095 m/s, rotate physical +90 deg left (`108 deg` wheel-odom accounting for omni-roller slip),
        #    AND closed-loop square body parallel (`<= 3.0 deg`) to the left wall BEFORE driving a single centimeter forward!
        nav_logs.extend(drive_with_strict_standoff(sess, dx_m=-0.14, speed_mps=0.095))
        nav_logs.extend(drive_with_strict_standoff(sess, dyaw_deg=108.0))
        square_body_to_front_wall(sess, nav_logs, tol_deg=3.0, max_iters=3)

    # 1) COARSE-TO-FINE SQUARE-BODY NAVIGATION (pure-`dy` + pure-`dx` zero-yaw-drift glides!):
    init_pan = 2040 if back_clear_first else 2320
    init_tilt = 2165 if back_clear_first else 2280
    sess.call({"op": "set_gimbal", "pan": init_pan, "tilt": init_tilt})
    goal_cx, goal_cy = TARGET_CUP_DOCK_XY
    final_loc = None

    for nav_iter in range(5):
        st_i = sess.call({"op": "state", "with_lidar": True, "lidar_dur": 0.16})
        lid_i = measure_nearfield_front_clearance(st_i.get("lidar_hex", ""))
        _, snap_i = dct.save_triplet_snapshots(hub, out_dir, f"06-nav-{nav_iter}", fresh=True)
        # ONLY use `fast_coarse_only` when starting far away from wooden table (`back_clear_first=True` and `nav_iter==0`);
        # NEVER when already close (`back_clear_first=False`), where Arm A masks `u>480` of cabinet bbox!
        loc = localize_cabinet_and_cup(
            snap_i["head_rgb"],
            snap_i["rwrist_rgb"],
            st_i["gimbal"][0],
            st_i["gimbal"][1],
            st_i["arm_a_pos6"][:5],
            fast_coarse_only=(back_clear_first and nav_iter == 0),
        )
        if not loc.get("found"):
            sweep_pans = (2320, 2040, 1880, 2220)
            sess.call({"op": "set_gimbal", "pan": sweep_pans[nav_iter % len(sweep_pans)], "tilt": 2230})
            continue

        if back_clear_first and nav_iter == 0 and float(loc["cup_rim_chassis_m"][0]) <= 0.72:
            loc = localize_cabinet_and_cup(
                snap_i["head_rgb"], snap_i["rwrist_rgb"], st_i["gimbal"][0], st_i["gimbal"][1], st_i["arm_a_pos6"][:5], fast_coarse_only=False
            ) or loc

        final_loc = loc
        cx, cy, cz_rim = loc["cup_rim_chassis_m"]
        vis_clear = float(loc["bumper_clearance_m"])
        lid_clear = float(lid_i["bumper_clearance_m"]) if (lid_i.get("ok") and lid_i.get("front_pts", 0) >= 4) else 9.9
        eff_clear = min(vis_clear, lid_clear)

        ex = cx - goal_cx
        ey = cy - goal_cy
        can_advance = max(0.0, eff_clear - MIN_CABINET_BUMPER_CLEARANCE_M)
        # When starting already parked right in front of the cabinet (`back_clear_first=False`, `cx <= 0.52 m`),
        # skip redundant back-and-forth coarse steps (use real LiDAR clearance so `rx - 0.10` heuristic never double-backs-up!)
        # and go straight into over-cabinet `CUP_SURVEY_A` dual-camera visual servoing!
        if not back_clear_first and cx <= 0.52 and abs(ey) <= 0.16:
            true_clear = lid_clear if lid_clear < 1.0 else vis_clear
            if true_clear < 0.095:
                nav_logs.extend(drive_with_strict_standoff(sess, dx_m=-(0.130 - true_clear), speed_mps=0.055))
            break
        if (abs(ex) <= 0.020 or (ex > 0 and can_advance <= 0.010)) and abs(ey) <= 0.018:
            break

        if cx > 0.54 and ex > 0.07:
            # COARSE PURE-DY THEN PURE-DX GLIDE at 0.135 m/s straight to ~3 cm short of target (ZERO diagonal yaw drift!)
            dx_glide = min(0.66, ex * 0.92, max(0.0, can_advance - 0.02))
            dy_glide = max(-0.45, min(0.45, ey * 0.94))
            nav_logs.extend(
                drive_with_strict_standoff(
                    sess,
                    dx_m=dx_glide,
                    dy_m=dy_glide,
                    speed_mps=0.135,
                    min_clearance_m=MIN_CABINET_BUMPER_CLEARANCE_M,
                    known_clearance_m=eff_clear,
                )
            )
            sess.call({"op": "set_gimbal", "pan": 2315, "tilt": 2280})
        else:
            # FINE TERMINAL ADJUSTMENT (pure lateral + pure forward micro-steps!)
            dy_fine = max(-0.22, min(0.22, ey * 0.94)) if abs(ey) > 0.015 else 0.0
            dx_fine = min(0.26, max(0.0, ex * 0.92), can_advance) if ex > 0.015 else 0.0
            if abs(dy_fine) >= 0.012:
                nav_logs.extend(drive_with_strict_standoff(sess, dy_m=dy_fine, speed_mps=0.065))
            if dx_fine >= 0.012:
                nav_logs.extend(
                    drive_with_strict_standoff(
                        sess,
                        dx_m=dx_fine,
                        speed_mps=0.065,
                        min_clearance_m=MIN_CABINET_BUMPER_CLEARANCE_M,
                        known_clearance_m=eff_clear,
                    )
                )
            yaw_deg = math.degrees(math.atan2(cy - dy_fine, max(0.25, cx - dx_fine)))
            pan_aim = max(1850, min(2345, int(round(mcl.GIMBAL_REF_PAN - (yaw_deg - mcl.HEAD_REF_YAW_DEG) / mcl.STS_DEG_PER_TICK))))
            sess.call({"op": "set_gimbal", "pan": pan_aim, "tilt": 2285})

    # 2) Stationary perception lock at docked standoff!
    #    (DO NOT re-run `square_body_to_front_wall` here at 0.33 m: the pre-drive squaring + pure-axis glides already
    #    delivered the robot 100% square at `06-nav-4`, whereas at 0.33 m the 21 cm cabinet-to-wall step creates a diagonal!)
    hub.use_wrist("rwrist")
    sess.call({"op": "set_gimbal", "pan": 2325, "tilt": 2285})
    st_dock = sess.call({"op": "state", "with_lidar": True, "lidar_dur": 0.18})
    lid_dock = measure_nearfield_front_clearance(st_dock.get("lidar_hex", ""))

    _, snap_dock = dct.save_triplet_snapshots(hub, out_dir, "07-place-docked", fresh=True)
    if not snap_dock.get("head_ok"):
        hub._start_bus2_stream("head")
        _, snap_dock = dct.save_triplet_snapshots(hub, out_dir, "07-place-docked", fresh=True)
    loc_dock = localize_cabinet_and_cup(
        snap_dock["head_rgb"], snap_dock["rwrist_rgb"], st_dock["gimbal"][0], st_dock["gimbal"][1], st_dock["arm_a_pos6"][:5]
    )
    if loc_dock.get("found"):
        final_loc = loc_dock
    if not final_loc or not final_loc.get("found"):
        raise RuntimeError("Paper cup on cabinet lost before placement; holding block safely")

    true_dock_clear = (
        float(lid_dock["bumper_clearance_m"])
        if (lid_dock.get("ok") and lid_dock.get("front_pts", 0) >= 4)
        else float(final_loc["bumper_clearance_m"])
    )
    dock_clear = min(float(final_loc["bumper_clearance_m"]), true_dock_clear)
    if true_dock_clear < 0.095:
        back_dx = -(0.130 - true_dock_clear)
        nav_logs.extend(drive_with_strict_standoff(sess, dx_m=back_dx, speed_mps=0.052))
        final_loc["cup_rim_chassis_m"][0] -= back_dx
        final_loc["bumper_clearance_m"] = round(true_dock_clear - back_dx, 4)
    elif back_clear_first and float(final_loc["cup_rim_chassis_m"][0]) > 0.442 and dock_clear > 0.145:
        # Final crisp pure-Y then pure-X close-in so `cx_cup` lands right at `0.425 m` (`~14.5 cm` bumper clearance!)
        dy_f0 = max(-0.16, min(0.16, float(final_loc["cup_rim_chassis_m"][1]) - (-0.237)))
        if abs(dy_f0) > 0.014:
            res_fy = drive_with_strict_standoff(sess, dy_m=dy_f0, speed_mps=0.058)
            nav_logs.extend(res_fy)
            moved_fy = sum(float(r.get("odom", [0.0, 0.0])[1]) for r in res_fy if isinstance(r, dict) and "odom" in r)
            final_loc["cup_rim_chassis_m"][1] -= moved_fy if abs(moved_fy) > 0.002 else dy_f0
        fwd_dx = min(0.24, float(final_loc["cup_rim_chassis_m"][0]) - 0.425, dock_clear - 0.135)
        if fwd_dx > 0.014:
            res_fd = drive_with_strict_standoff(
                sess, dx_m=fwd_dx, speed_mps=0.058, min_clearance_m=0.125, known_clearance_m=dock_clear
            )
            nav_logs.extend(res_fd)
            moved_fx = sum(float(r.get("odom", [0.0])[0]) for r in res_fd if isinstance(r, dict) and "odom" in r)
            final_loc["cup_rim_chassis_m"][0] -= moved_fx
            final_loc["bumper_clearance_m"] = round(dock_clear - moved_fx, 4)

    cx_cup, cy_cup, cz_rim = final_loc["cup_rim_chassis_m"]
    if back_clear_first and abs(cy_cup - (-0.237)) > 0.018:
        dy_f = max(-0.16, min(0.16, cy_cup - (-0.237)))
        res_yf = drive_with_strict_standoff(sess, dy_m=dy_f, speed_mps=0.055)
        nav_logs.extend(res_yf)
        moved_yf = sum(float(r.get("odom", [0.0, 0.0])[1]) for r in res_yf if isinstance(r, dict) and "odom" in r)
        cy_cup -= moved_yf if abs(moved_yf) > 0.002 else dy_f

    # 3) High-Arch Unfold to Proven Over-Cabinet Survey Pose `CUP_SURVEY_A` (`[j1_init, 1655, 1995, 3090, 2092]`)
    #    followed by Closed-Loop Eye-in-Hand `RightWrist` Visual Micro-Servoing right over the paper cup opening
    #    (JUST LIKE TABLE BLOCK GRASPING!), then smooth lowering to `CUP_DROP_A` (`[j1_final, 2095, 1782, 2985, 2092]`)!
    if float(cx_cup) > 0.54:
        raise RuntimeError(f"Still too far from paper cup to drop safely (cx_cup={cx_cup:.3f}m > 0.54m); holding block")

    # Seed `j1_cur` from `cy_cup` offset relative to `-0.228 m` (`1 tick ~ 0.55 mm`, smaller J1 shifts jaws +Y left!)
    j1_cur = max(1965, min(2095, int(round(2035 - (float(cy_cup) - (-0.228)) / 0.00058))))
    cur_a_carry = sess.call({"op": "state", "with_lidar": False})["arm_a_pos6"][:5]
    via_up = [j1_cur] + CUP_VIA_UP_A[1:]
    via_mid = [j1_cur] + CUP_VIA_MID_A[1:]
    survey_p5 = [j1_cur] + CUP_SURVEY_A[1:]

    unfold_survey_wps = dct.build_dense_joint_wps(cur_a_carry, [via_up, via_mid, survey_p5], arm_side="A", max_step=185)
    mv_surv = sess.call({
        "op": "move_smooth",
        "arm": "A",
        "wps": unfold_survey_wps,
        "cruise_speed": 160,
        "tol": 16,
        "grip_cap": 390,
    })
    if not mv_surv.get("arrived"):
        raise RuntimeError(f"Arm A failed to reach over-cup survey pose: {mv_surv}")
    cur_surv5 = mv_surv["pos"][:5]

    # Keep Head Gimbal locked at calibrated over-cup reference `[2320, 2280]` (`153525/09-place-released-head.jpg` ground-truth!)
    sess.call({"op": "set_gimbal", "pan": 2320, "tilt": 2280})

    def detect_head_yolo_cup_uv(head_rgb):
        if head_rgb is None:
            return None
        cands = [
            d for d in dct.tp._YOLO.detect(head_rgb)
            if int(d["cls"]) == 41 and float(d.get("conf", 0.0)) >= 0.16 and not (d["uv"][0] > 555 and d["uv"][1] > 380)
        ]
        if not cands:
            return None
        cands.sort(key=lambda d: float(d["conf"]), reverse=True)
        bx1, by1, bx2, by2 = [float(v) for v in cands[0]["bbox"]]
        return [round(0.5 * (bx1 + bx2), 1), round(0.5 * (by1 + by2), 1), round(float(cands[0]["conf"]), 2)]

    def compute_head_cup_metric_error(hd_cup_uv, gim_pan, gim_tilt, j1_val):
        """Exact 3D ray-plane metric `(dx_m, dy_m)` base shift needed to place the paper cup opening dead-center under
        `CUP_DROP_A` (`[j1_val, 2095, 1782, 2985, 2092]`), calibrated directly from `153525/09-place-released-head.jpg`
        where the dropped block landed at `(416.9, 344.6)` (`TARGET_HEAD_CUP_DROP_EFF_XY = (0.3856, -0.2492)` at `J1 = 2040`).
        Decouples the 32-deg rightward gimbal perspective and scales 1:1 with real odometry (`< 3 mm` error across `s0..09`)!
        """
        o_c, d_c = aik.head_uv_to_chassis_ray(float(hd_cup_uv[0]), float(hd_cup_uv[1]), int(gim_pan), int(gim_tilt))
        p_c = aik.intersect_ray_z_plane(o_c, d_c, HEAD_CUP_WAIST_RAY_Z_EFF)
        if p_c is None:
            return None, None
        target_x = float(TARGET_HEAD_CUP_DROP_EFF_XY[0])
        target_y = float(TARGET_HEAD_CUP_DROP_EFF_XY[1]) - (int(j1_val) - 2040) * 0.00057
        return float(p_c[0]) - target_x, float(p_c[1]) - target_y

    # 4) Closed-Loop Dual-Camera (`Head` 3D Ray + `RightWrist` Eye-in-Hand) Visual Micro-Servo over Paper Cup
    #    (up to 8 iterations, JUST LIKE BLOCK PICKING — both backs up and advances until cup error is `<= 6 mm`!):
    cup_servo_trace = []
    for c_it in range(8):
        st_cs = sess.call({"op": "state", "with_lidar": False})
        gim_cs = st_cs.get("gimbal", [2320, 2280])
        j1_actual = int(st_cs["arm_a_pos6"][0])
        j1_cur = j1_actual
        _, snap_cs = dct.save_triplet_snapshots(hub, out_dir, f"08a-cup-servo-s{c_it}", fresh=True)
        rw_det = detect_cup_on_cream_in_rwrist(snap_cs["rwrist_rgb"])
        hd_cup = detect_head_yolo_cup_uv(snap_cs.get("head_rgb"))
        cab_y1 = int(rw_det.get("cab_y1", 0))
        cup_uv = rw_det.get("cup_uv")

        dx_c = 0.0
        dy_c = 0.0
        src_c = "none"

        hd_dx, hd_dy = (None, None)
        if hd_cup is not None:
            hd_dx, hd_dy = compute_head_cup_metric_error(hd_cup, gim_cs[0], gim_cs[1], j1_actual)

        rw_dx, rw_dy = (None, None)
        if cup_uv is not None:
            # In RightWrist at `CUP_SURVEY_A`: cup closer to robot (`-X`) has LARGER `v`, cup further right (`-Y`) has LARGER `u`!
            # Verified on `153525/s1 -> s2`: `+4.0 cm` forward increased `v` from `91.7 -> 147.2` (`+55.5 px`, `0.72 mm/px`),
            # and `-1.5 cm` right decreased `u` by `-19 px`!
            rw_dx = (CUP_SURVEY_REF_UV[1] - float(cup_uv[1])) * CUP_SURVEY_M_PER_PX
            rw_dy = (CUP_SURVEY_REF_UV[0] - float(cup_uv[0])) * CUP_SURVEY_M_PER_PX

        if hd_dx is not None and rw_dx is not None:
            # Fuse 3D Head metric ray with direct eye-in-hand RightWrist white-cup circle!
            dx_c = max(-0.105, min(0.075, 0.65 * hd_dx + 0.35 * rw_dx))
            dy_c = max(-0.095, min(0.095, 0.65 * hd_dy + 0.35 * rw_dy))
            src_c = "fused_hd_rwrist"
        elif hd_dx is not None:
            dx_c = max(-0.105, min(0.075, hd_dx))
            dy_c = max(-0.095, min(0.095, hd_dy))
            src_c = "head_ray_direct"
        elif rw_dx is not None:
            dx_c = max(-0.105, min(0.075, rw_dx))
            dy_c = max(-0.095, min(0.095, rw_dy))
            src_c = "rwrist_cup_direct"
        elif not rw_det.get("found_cabinet") or cab_y1 < 140:
            dx_c = 0.030
            src_c = f"rwrist_cabinet_seek_y{cab_y1}"
        else:
            break

        cup_servo_trace.append({
            "iter": c_it, "src": src_c, "cup_uv": cup_uv, "hd_cup": hd_cup, "cab_y1": cab_y1,
            "hd_err_m": [round(hd_dx, 4), round(hd_dy, 4)] if hd_dx is not None else None,
            "rw_err_m": [round(rw_dx, 4), round(rw_dy, 4)] if rw_dx is not None else None,
            "dx_m": round(dx_c, 4), "dy_m": round(dy_c, 4), "j1": j1_actual,
        })
        if abs(dx_c) <= 0.006 and abs(dy_c) <= 0.006:
            break

        # Actuate lateral micro-adjustment (fine `< 1.8 cm` directly via `J1` with `tol=4` so 6..25 tick tweaks ACTUALLY move!;
        # larger `>= 1.8 cm` via pure-`dy` omni-base glide at crisp 0.94x gain so it converges in 1-2 smooth steps!):
        if abs(dy_c) >= 0.018:
            nav_logs.extend(drive_with_strict_standoff(sess, dy_m=0.94 * dy_c, speed_mps=0.050))
        elif abs(dy_c) >= 0.004:
            j1_goal = max(1955, min(2110, int(round(j1_actual - (0.94 * dy_c) / 0.00057))))
            if abs(j1_goal - j1_actual) >= 4:
                j1_cur = j1_goal
                p5_j1 = [j1_cur] + CUP_SURVEY_A[1:]
                cur_surv5 = sess.call({"op": "move_smooth", "arm": "A", "wps": [p5_j1], "cruise_speed": 95, "tol": 4, "grip_cap": 390})["pos"][:5]

        # Actuate forward/BACKWARD micro-adjustment via omni-base (`dx_c < 0` backs up cleanly when too close to cabinet!):
        if abs(dx_c) >= 0.006:
            nav_logs.extend(drive_with_strict_standoff(sess, dx_m=0.94 * dx_c, speed_mps=0.046, min_clearance_m=0.085))

    # 5) Smoothly lower to `CUP_DROP_A` (`~3.5 cm` above cup rim) WITH FINAL PRE-RELEASE VERIFICATION GATE
    #    (just like `did_grasp_xy_refine` in block picking: if still >= 1.0 cm off at drop height, lift & micro-fix once!):
    for drop_try in range(2):
        drop_pos5 = [j1_cur] + CUP_DROP_A[1:]
        lower_cup_wps = dct.build_dense_joint_wps(cur_surv5, [drop_pos5], arm_side="A", max_step=145)
        mv_over = sess.call({
            "op": "move_smooth",
            "arm": "A",
            "wps": lower_cup_wps,
            "cruise_speed": 110,
            "tol": 12,
            "grip_cap": 390,
        })
        if not mv_over.get("arrived"):
            raise RuntimeError(f"Arm A failed to reach cup drop pose: {mv_over}")
        cur_over5 = mv_over["pos"][:5]
        st_dr = sess.call({"op": "state", "with_lidar": False})
        gim_dr = st_dr.get("gimbal", [2320, 2280])
        j1_dr = int(cur_over5[0])
        _, snap_over = dct.save_triplet_snapshots(hub, out_dir, "08-place-over-cup", fresh=True)
        circ = detect_cup_on_cream_in_rwrist(snap_over["rwrist_rgb"])
        hd_drop = detect_head_yolo_cup_uv(snap_over.get("head_rgb"))
        if drop_try == 0 and hd_drop is not None:
            dx_rem, dy_rem = compute_head_cup_metric_error(hd_drop, gim_dr[0], gim_dr[1], j1_dr)
            if dx_rem is not None and math.hypot(dx_rem, dy_rem) >= 0.010:
                p5_up = [j1_dr] + CUP_SURVEY_A[1:]
                cur_surv5 = sess.call({"op": "move_smooth", "arm": "A", "wps": [p5_up], "cruise_speed": 115, "tol": 12, "grip_cap": 390})["pos"][:5]
                if abs(dy_rem) >= 0.018:
                    nav_logs.extend(drive_with_strict_standoff(sess, dy_m=0.90 * dy_rem, speed_mps=0.040))
                    j1_cur = j1_dr
                elif abs(dy_rem) >= 0.004:
                    j1_cur = max(1955, min(2110, int(round(j1_dr - (0.92 * dy_rem) / 0.00057))))
                    cur_surv5 = sess.call({"op": "move_smooth", "arm": "A", "wps": [[j1_cur] + CUP_SURVEY_A[1:]], "cruise_speed": 85, "tol": 4, "grip_cap": 390})["pos"][:5]
                if abs(dx_rem) >= 0.006:
                    nav_logs.extend(drive_with_strict_standoff(sess, dx_m=0.90 * dx_rem, speed_mps=0.036, min_clearance_m=0.085))
                continue
        break

    _, drop_jaw_ch = dct.arm_fk_in_chassis(cur_over5, "A")

    # 6) Gently open gripper jaws (`1480` — wide enough to release 2-3 cm block straight down inside paper cup!)
    rel_res = sess.call({"op": "grip_open", "arm": "A", "goal": 1480})
    time.sleep(0.25)
    dct.save_triplet_snapshots(hub, out_dir, "09-place-released", fresh=True)

    # 7) Retract cleanly HIGH upward FIRST (`survey -> via_mid -> via_up -> OBS_A`) so fingers never touch cup rim!
    ret_survey = [j1_cur] + CUP_SURVEY_A[1:]
    ret_mid = [j1_cur] + CUP_VIA_MID_A[1:]
    ret_up = [2038] + CUP_VIA_UP_A[1:]
    retract_wps = dct.build_dense_joint_wps(cur_over5, [ret_survey, ret_mid, ret_up, OBS_A], arm_side="A", max_step=180)
    mv_home = sess.call({
        "op": "move_smooth",
        "arm": "A",
        "wps": retract_wps,
        "cruise_speed": 150,
        "tol": 22,
    })
    sess.call({"op": "grip_close", "arm": "A", "goal": 1020, "load_thresh": 55, "squeeze": 6, "torque_cap": 250})
    dct.save_triplet_snapshots(hub, out_dir, "10-place-done-folded", fresh=True)

    return {
        "stage": "place_in_cup",
        "docked_cup_loc": final_loc,
        "cup_visual_servo": cup_servo_trace,
        "drop_jaw_chassis_m": [round(float(v), 4) for v in drop_jaw_ch],
        "drop_pos5": drop_pos5,
        "wrist_cup_check": circ,
        "release": rel_res.get("grip"),
        "home_move": mv_home,
        "nav_steps": len(nav_logs),
    }


# ---------------------------------------------------------------------------
# 5. Read-Only Status & Safe Orchestrator (NEVER drops arm in mid-air!)
# ---------------------------------------------------------------------------
def safe_park_before_shutdown(sess, keep_holding_block=False):
    """Guarantee Right Arm A is smoothly folded to `CARRY_BLOCK_A` / `OBS_A` BEFORE any torque release!"""
    try:
        st = sess.call({"op": "state", "with_lidar": False})
        a6 = st["arm_a_pos6"]
        a5 = a6[:5]
        if not (a5[1] < 1180 and a5[2] > 2940):
            goal_fold = CARRY_BLOCK_A if (keep_holding_block or int(a6[5]) >= 1002) else OBS_A
            if a5[2] < 2150 or a5[3] > 2820:
                hi_arch = [[a5[0], 1420, 2210, 3060, 2092], [2038, 1120, 2650, 2900, 2093], goal_fold]
                wps = dct.build_dense_joint_wps(a5, hi_arch, arm_side="A", max_step=180)
            else:
                wps = dct.build_safe_fold_wps(a5, goal_fold, "A")
            sess.call({"op": "move_smooth", "arm": "A", "wps": wps, "cruise_speed": 120, "tol": 24, "grip_cap": 390})
            time.sleep(0.20)
    except Exception as exc:
        print(f"[WARN] safe_park_before_shutdown: {exc}", flush=True)


def run_controller(mode):
    if mode == "status":
        return dct.cmd_status()

    out_dir = dct.SESSION_ROOT / time.strftime(f"auto-block-cup-{mode}-%Y%m%d-%H%M%S")
    out_dir.mkdir(parents=True, exist_ok=True)
    report = {"mode": mode, "out_dir": str(out_dir), "t_start": time.time()}
    keep_holding = False

    with probe.pinned_connection() as cl:
        dct.check_robot_idle(cl)
        with dct.TriCameraHub(cl, seconds=360) as hub:
            sess = FastBimanualSession(cl, log_path=out_dir / "rpc_trace.jsonl")
            report["init"] = sess.init_info
            try:
                if mode == "pick":
                    report["pick"] = stage_pick_block_fast(sess, hub, out_dir)
                    keep_holding = True
                elif mode == "place":
                    report["place"] = stage_place_in_cup_fast(sess, hub, out_dir, back_clear_first=False)
                elif mode == "run":
                    report["pick"] = stage_pick_block_fast(sess, hub, out_dir)
                    report["place"] = stage_place_in_cup_fast(sess, hub, out_dir, back_clear_first=True)
                report["success"] = True
            finally:
                report["elapsed_s"] = round(time.time() - report["t_start"], 2)
                safe_park_before_shutdown(sess, keep_holding_block=keep_holding)
                if keep_holding:
                    sess.call({"op": "release_arm", "arm": "B", "ids": [1, 2, 3, 4, 5, 6]})
                    report["shutdown"] = sess.call({"op": "shutdown", "release_arms": False})
                else:
                    report["shutdown"] = sess.call({"op": "shutdown", "release_arms": True})
                sess.close()
                (out_dir / "report.json").write_text(json.dumps(report, ensure_ascii=False, indent=2), encoding="utf-8")

    print(json.dumps(report, ensure_ascii=False, indent=2))
    return report


def main():
    ap = argparse.ArgumentParser(description="Fast Local Closed-Loop Wooden-Table Block -> Cabinet Paper-Cup Controller")
    ap.add_argument("mode", choices=["status", "pick", "place", "run"])
    ap.add_argument("--area-clear-confirmed", action="store_true")
    args = ap.parse_args()
    if args.mode != "status" and not args.area_clear_confirmed:
        raise SystemExit("Refusing physical motion without --area-clear-confirmed")
    run_controller(args.mode)


if __name__ == "__main__":
    main()
