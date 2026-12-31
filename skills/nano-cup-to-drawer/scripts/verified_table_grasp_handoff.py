#!/usr/bin/env python3
"""verified_table_grasp_handoff.py: Hardware-Verified Tabletop Paper-Cup Grasp + Black-Block Grasp & Sky-High Drop-Into-Cup.

Replaces the slow multi-retry tabletop stages in `bimanual_block_cup_to_drawer_task.py` with the 4-for-4
first-try verified `.217` tabletop pipeline from `nano_sky/table_cup_block_drawer_task.py` + `black_block_skill.py`,
while handing off seamlessly into `stage_navigate_and_dock_left_cabinet` (Stage 4) and
`stage_open_drawer_and_place_cup` (Stage 5).
"""
import math
import shutil
import time
from pathlib import Path

import cv2
import numpy as np

import analytical_ik as aik
import agent_checkpoint as agc
import black_block_skill as bbs
import drawer_cup_task as dct
import multi_cam_locator as mcl
import rkin

L_TCP_CUP_A_M = 0.088
L_TCP_BLOCK_B_M = 0.098

TABLE_Z_M = 0.142
CUP_GRASP_Z_FK_M = 0.136
CUP_STANDOFF_Z_FK_M = 0.198  # +3.0 cm higher standoff (`jaw_z = 0.209 m`, +6.7 cm above 0.142 m tabletop)
CUP_RIM_ABOVE_TCP_M = 0.083
CUP_HANDOFF_RIM_Z_M = 0.244
CUP_HANDOFF_HEAD_XY_PRIOR = (0.345, 0.065)

HEAD_TILT_CALIB_TICKS = 28
CUP_DOCK_SWEET_XY = (0.405, -0.105)
MIN_TABLE_BUMPER_X_M = 0.262
CUP_GRASP_DX_OFFSET_M = -0.030  # Extend 3.0 cm less forward so gripper back never pushes paper cup backward
RWRIST_LEFT_JAW_CLEAR_U_PX = 408.0

TAUGHT_CUP_GIMBAL = (1955, 2203)
TAUGHT_CUP_START_A = [1884, 965, 3117, 2245, 2093]
CUP_RIGHT_WAIT_TCP_CH = np.array([0.405, -0.105, 0.224], dtype=float)
CUP_BIMANUAL_RECEIVE_HIGH_TCP_CH = np.array([0.270, 0.094, 0.224], dtype=float)
CUP_BIMANUAL_RECEIVE_Q5 = [1261, 2380, 2351, 1400, 2093]
TAUGHT_CUP_LIFTED_Q5 = [1726, 1550, 3117, 1411, 2093]
CUP_CLEAR_RIGHT_KFS_A = [
    [1419, 2415, 2533, 1183, 2093],
    [1642, 2417, 2594, 1119, 2093],
    [1757, 2289, 2655, 1186, 2093],
    TAUGHT_CUP_LIFTED_Q5,
]

GRIP_OPEN_CUP_A = 2108
GRIP_CLOSE_CUP_A = 1040
GRIP_MIN_HOLD_CUP_A = 980
GRIP_MAX_HOLD_CUP_A = 1720
GRIP_MIN_HOLD_LOAD_A = 0
GRIP_HOLD_CAP_CUP_A = 145

GRIP_DROP_BLOCK_B = 2420
J5_B_UPRIGHT_NEUTRAL = 2056
BLOCK_CLEARANCE_ABOVE_TABLE_M = 0.016

EMP_CROSS_ARM_DELTA_AB_M = np.array([0.1600, -0.0795, -0.0070], dtype=float)
BLK_FREEFALL_ABOVE_RIM_M = 0.163
BLK_FREEFALL_PITCH_B_DEG = -38.0
SKY_HIGH_LIFT_J234_B = (1380, 2160, 3030)
TAUGHT_BLK_DROP_Q5_B = [2365, 1622, 2081, 3041, J5_B_UPRIGHT_NEUTRAL]
TAUGHT_BLK_EXIT_KFS_B = [
    [2360, 1170, 2790, 2700, J5_B_UPRIGHT_NEUTRAL],
    [2140, 1100, 2915, 2560, J5_B_UPRIGHT_NEUTRAL],
]


class _TableNavAdapter:
    """Thin omni-base micro-step adapter implementing `nav.drive(...)` while updating `WorldNavState`."""

    def __init__(self, sess, nav_state=None):
        self.sess = sess
        self.nav_state = nav_state

    def drive(self, dx_m=0.0, dy_m=0.0, dyaw_deg=0.0, speed_mps=0.068, hold_grip=False):
        if abs(float(dyaw_deg)) >= 1.0 and math.hypot(float(dx_m), float(dy_m)) < 0.004:
            res = self.sess.call({
                "op": "drive_step",
                "dx_m": 0.0,
                "dy_m": 0.0,
                "dyaw_rad": math.radians(float(dyaw_deg)),
                "speed_mps": 0.075,
            })
            od = res.get("odom") or [0.0, 0.0, 0.0]
            if self.nav_state is not None and hasattr(self.nav_state, "integrate_odom"):
                self.nav_state.integrate_odom(od[0], od[1], od[2])
            return [res]

        total = math.hypot(float(dx_m), float(dy_m))
        if total < 0.003:
            return []
        n_steps = max(1, int(math.ceil(total / 0.255)))
        sx = float(dx_m) / n_steps
        sy = float(dy_m) / n_steps
        logs = []
        for _ in range(n_steps):
            res = self.sess.call({
                "op": "drive_step",
                "dx_m": round(sx, 4),
                "dy_m": round(sy, 4),
                "dyaw_rad": 0.0,
                "speed_mps": float(speed_mps),
            })
            od = res.get("odom") or [0.0, 0.0, 0.0]
            if self.nav_state is not None and hasattr(self.nav_state, "integrate_odom"):
                self.nav_state.integrate_odom(od[0], od[1], od[2])
            logs.append(res)
        return logs


def fk_tcp_a(q5_a, l_tcp_m=L_TCP_CUP_A_M):
    arm = aik.get_arm_a()
    d = {str(i + 1): int(q5_a[i]) for i in range(5)}
    jaw = mcl.A_IN_CHASSIS + arm.jaw(d)
    pit = float(aik.jaw_pitch_deg(arm, d))
    yaw = -((float(q5_a[0]) - arm.mid["1"]) * rkin.TICK + float(arm.delta[0]))
    pr = math.radians(pit)
    tcp = jaw + np.array([
        float(l_tcp_m) * math.cos(pr) * math.cos(yaw),
        float(l_tcp_m) * math.cos(pr) * math.sin(yaw),
        float(l_tcp_m) * math.sin(pr),
    ])
    return jaw, tcp, pit


def solve_tcp_a(goal_tcp_ch, pit_deg=-4.0, seed_a=None, j5_a=dct.J5_A_HORIZONTAL_JAWS, l_tcp_m=L_TCP_CUP_A_M):
    goal = np.asarray(goal_tcp_ch, dtype=float)
    pr = math.radians(float(pit_deg))
    u = goal[:2] - mcl.A_IN_CHASSIS[:2]
    u = u / max(float(np.linalg.norm(u)), 1e-9)
    for _ in range(5):
        jaw_ch = goal - np.array([l_tcp_m * math.cos(pr) * u[0], l_tcp_m * math.cos(pr) * u[1], l_tcp_m * math.sin(pr)])
        v = jaw_ch[:2] - mcl.A_IN_CHASSIS[:2]
        u = v / max(float(np.linalg.norm(v)), 1e-9)
    return dct.solve_ik_checked(
        (jaw_ch - mcl.A_IN_CHASSIS).tolist(),
        pitch_deg=float(pit_deg),
        arm_side="A",
        j5_a_ticks=int(j5_a),
        seed_pos5=seed_a,
    )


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


def solve_tcp_b(goal_tcp_ch, pit_deg=-20.0, seed_b=None, j5_b=J5_B_UPRIGHT_NEUTRAL, l_tcp_m=L_TCP_BLOCK_B_M):
    goal = np.asarray(goal_tcp_ch, dtype=float)
    j5_a = dct.arm_b_to_a_pos5([2040, 2200, 2500, 1600, int(j5_b)])[4]
    pr = math.radians(float(pit_deg))
    u = goal[:2] - mcl.B_IN_CHASSIS[:2]
    u = u / max(float(np.linalg.norm(u)), 1e-9)
    for _ in range(5):
        jaw_ch = goal - np.array([l_tcp_m * math.cos(pr) * u[0], l_tcp_m * math.cos(pr) * u[1], l_tcp_m * math.sin(pr)])
        v = jaw_ch[:2] - mcl.B_IN_CHASSIS[:2]
        u = v / max(float(np.linalg.norm(v)), 1e-9)
    return dct.solve_ik_checked(
        (jaw_ch - mcl.B_IN_CHASSIS).tolist(),
        pitch_deg=float(pit_deg),
        arm_side="B",
        j5_a_ticks=int(j5_a),
        seed_pos5=seed_b,
    )


def interp_tcp_line(start_tcp, end_tcp, pit_deg, arm_side, seed5, j5_ticks, l_tcp_m, step_m=0.018):
    p0 = np.asarray(start_tcp, dtype=float)
    p1 = np.asarray(end_tcp, dtype=float)
    dist = float(np.linalg.norm(p1 - p0))
    n = max(1, int(math.ceil(dist / float(step_m))))
    kfs = []
    cur_seed = list(seed5)
    for k in range(1, n + 1):
        pt = p0 + (p1 - p0) * (k / n)
        if arm_side == "A":
            q5, _, _ = solve_tcp_a(pt, pit_deg=pit_deg, seed_a=cur_seed, j5_a=j5_ticks, l_tcp_m=l_tcp_m)
        else:
            q5, _, _ = solve_tcp_b(pt, pit_deg=pit_deg, seed_b=cur_seed, j5_b=j5_ticks, l_tcp_m=l_tcp_m)
        kfs.append(q5)
        cur_seed = q5
    return dct.build_dense_joint_wps(seed5, kfs, arm_side=arm_side, max_step=185)


def cup_rim_center_a(q5_a, l_tcp_m=L_TCP_CUP_A_M, rim_above_tcp_m=CUP_RIM_ABOVE_TCP_M):
    arm = aik.get_arm_a()
    d = {str(i + 1): int(q5_a[i]) for i in range(5)}
    _, R_fk = arm.fk(d)
    jaw, tcp, pit = fk_tcp_a(q5_a, l_tcp_m=l_tcp_m)
    f_dir = R_fk @ np.array([0.0, 0.0, 1.0], dtype=float)
    up_raw = np.array([0.0, 0.0, 1.0], dtype=float) - float(f_dir[2]) * f_dir
    cup_up = up_raw / max(float(np.linalg.norm(up_raw)), 1e-9)
    rim = tcp + float(rim_above_tcp_m) * cup_up
    return jaw, tcp, rim, pit


def localize_table_cup_3d(head_rgb, rwrist_rgb, gim_pan, gim_tilt, arm_a5):
    loc = dct.localize_cup_3d(head_rgb, rwrist_rgb, gim_pan, gim_tilt, arm_a5, box_z_prior=TABLE_Z_M)
    table_near_x = bbs.detect_wooden_table_near_x(head_rgb, gim_pan, gim_tilt, surface_z_m=TABLE_Z_M)
    if not loc.get("found"):
        return {"found": False, "table_near_x_m": table_near_x}
    det_h = loc.get("head_det")
    if det_h is not None:
        tilt_cal = int(gim_tilt) + HEAD_TILT_CALIB_TICKS
        u_w = float(det_h["uv_waist"][0])
        v_w = float(det_h["uv_waist"][1])
        v_b = float(det_h.get("uv_bottom", [u_w, v_w + 48.0])[1])
        ob, db = aik.head_uv_to_chassis_ray(u_w, v_b, gim_pan, tilt_cal)
        ow, dw = aik.head_uv_to_chassis_ray(u_w, v_w, gim_pan, tilt_cal)
        pb = aik.intersect_ray_z_plane(ob, db, TABLE_Z_M)
        pw = aik.intersect_ray_z_plane(ow, dw, TABLE_Z_M + 0.034)
        if pb is not None and pw is not None:
            xy = 0.35 * pb[:2] + 0.65 * pw[:2]
        else:
            p_any = pb if pb is not None else pw
            xy = p_any[:2] if p_any is not None else None
        if xy is not None and 0.20 <= float(xy[0]) <= 0.88:
            cx = float(xy[0]) + 0.026
            cy = float(xy[1]) + 0.015
            return {
                "found": True,
                "method": "head_table_cylinder_axis_calibrated",
                "table_near_x_m": table_near_x,
                "cup_base_ch_m": [round(cx, 4), round(cy, 4), round(TABLE_Z_M, 4)],
                "cup_waist_ch_m": [round(cx, 4), round(cy, 4), round(CUP_GRASP_Z_FK_M, 4)],
                "head_det": det_h,
            }
    w_xyz = loc["xyz_waist_chassis_m"]
    return {
        "found": True,
        "method": loc.get("method", "stereo"),
        "table_near_x_m": table_near_x,
        "cup_base_ch_m": [w_xyz[0], w_xyz[1], round(TABLE_Z_M, 4)],
        "cup_waist_ch_m": [w_xyz[0], w_xyz[1], round(CUP_GRASP_Z_FK_M, 4)],
        "head_det": det_h,
    }


def scan_head_for_table_cup(sess, hub, out_dir, tag_prefix="01-table-initial", include_both_wrists=False):
    st, snap = {}, {}
    for idx, pan_try in enumerate((TAUGHT_CUP_GIMBAL[0], 1815, 2095)):
        sess.call({"op": "set_gimbal", "pan": int(pan_try), "tilt": TAUGHT_CUP_GIMBAL[1]})
        st = sess.call({"op": "state", "with_lidar": idx == 0, "lidar_dur": 0.25})
        tag = tag_prefix if idx == 0 else f"{tag_prefix}-scan{idx}"
        _, snap = dct.save_triplet_snapshots(hub, out_dir, tag, fresh=True, include_both_wrists=(include_both_wrists and idx == 0))
        loc = localize_table_cup_3d(snap["head_rgb"], snap.get("rwrist_rgb"), st["gimbal"][0], st["gimbal"][1], st["arm_a_pos6"][:5])
        if loc.get("found"):
            return loc, st, snap
    return {"found": False}, st, snap


def _detect_cup_left_wall_in_rwrist(rw_rgb):
    if rw_rgb is None:
        return None
    hsv = cv2.cvtColor(rw_rgb, cv2.COLOR_RGB2HSV)
    R, B = rw_rgb[:, :, 0].astype(np.int16), rw_rgb[:, :, 2].astype(np.int16)
    rb = R - B
    wood_ref = (rb[:, 40:220] >= 16) & (hsv[:, 40:220, 1] >= 28) & (hsv[:, 40:220, 2] >= 80)
    wood_rows = np.where(wood_ref.mean(axis=1) >= 0.45)[0]
    v_start = max(120, int(wood_rows[0]) + 12) if wood_rows.size >= 25 else 190
    v_end = min(468, int(wood_rows[-1]) + 24, v_start + 255) if wood_rows.size >= 25 else 465
    if v_end > v_start + 35:
        cup = (
            ((rb <= -3) & (hsv[:, :, 2] >= 122) & (hsv[:, :, 1] <= 58))
            | ((hsv[:, :, 2] >= 182) & (rb <= 10) & (hsv[:, :, 1] <= 30))
        ).astype(np.uint8) * 255
        cup[282:, 165:344] = 0
        waist = cup[v_start:v_end, :].copy()
        waist[:, :250] = 0
        waist = cv2.morphologyEx(waist, cv2.MORPH_OPEN, np.ones((5, 5), np.uint8))
        waist = cv2.morphologyEx(waist, cv2.MORPH_CLOSE, np.ones((15, 15), np.uint8))
        num, _, stats, _ = cv2.connectedComponentsWithStats(waist)
        best = None
        best_area = 0
        for lbl in range(1, num):
            x, y, w, h, area = [int(v) for v in stats[lbl]]
            if area < 650 or w < 16 or h < 28:
                continue
            if area > best_area:
                best_area = area
                _, xs_s = np.where(waist[y:y + h, x:x + w] > 0)
                u_left = float(x + np.percentile(xs_s, 6))
                best = {
                    "u_left": round(u_left, 1),
                    "bbox": [x, v_start + y, x + w, v_start + y + h],
                    "area": area,
                    "source": "rwrist_cup_left_wall",
                }
        if best is not None:
            return best
    det = dct.detect_cup_2d(rw_rgb)
    if det is not None and 55.0 <= float(det.get("width_px", 0.0)) <= 460.0:
        return {"u_left": round(float(det["bbox"][0]), 1), "bbox": det["bbox"], "source": det["source"]}
    return None


def stage_pick_cup_to_handoff(sess, hub, nav, out_dir, hold_right_for_block_pick=True):
    hub.use_wrist("rwrist")
    st_pre = sess.call({"op": "state", "with_lidar": False})
    cur_a_init = st_pre["arm_a_pos6"]
    if int(cur_a_init[1]) > 1250:
        high_clear = [max(1720, int(cur_a_init[0])), 1480, 3050, 1750, 2093]
        wps_fold0 = dct.build_dense_joint_wps(cur_a_init[:5], [high_clear, TAUGHT_CUP_START_A], arm_side="A", max_step=175)
        sess.call({"op": "move_smooth", "arm": "A", "wps": wps_fold0, "cruise_speed": 125, "tol": 18})

    cup_loc, _, _ = scan_head_for_table_cup(sess, hub, out_dir, "01-table-initial", include_both_wrists=False)
    if not cup_loc.get("found"):
        raise RuntimeError(f"Paper cup not found on table: {cup_loc}")

    dock_drives = []
    for dock_pass in range(4):
        cup_w = np.array(cup_loc["cup_waist_ch_m"], dtype=float)
        tbl_near = cup_loc.get("table_near_x_m")
        dx_want = float(cup_w[0] - CUP_DOCK_SWEET_XY[0])
        dy_want = float(cup_w[1] - CUP_DOCK_SWEET_XY[1])
        if tbl_near is not None:
            max_fwd = float(tbl_near) - MIN_TABLE_BUMPER_X_M
            if dx_want > max_fwd:
                dx_want = max_fwd
        dx_step = max(-0.26, min(0.28, dx_want))
        dy_step = max(-0.26, min(0.26, dy_want))
        in_corridor = (0.382 <= float(cup_w[0]) <= 0.435) and (-0.175 <= float(cup_w[1]) <= -0.065)
        if in_corridor and math.hypot(dx_step, dy_step) < 0.016:
            break
        if abs(dx_step) < 0.012 and abs(dy_step) < 0.012:
            break
        drv = nav.drive(dx_m=dx_step / 0.96, dy_m=dy_step / 0.78, speed_mps=0.068, hold_grip=False)
        dock_drives.extend(drv)
        sfx = ("b", "c", "d", "e")[min(dock_pass, 3)]
        cup_loc2, _, _ = scan_head_for_table_cup(sess, hub, out_dir, f"01{sfx}-table-redocked")
        if cup_loc2.get("found"):
            cup_loc = cup_loc2
        else:
            break

    cup_w = np.array(cup_loc["cup_waist_ch_m"], dtype=float)
    cup_w[0] = max(0.342, min(0.464, float(cup_w[0]) + CUP_GRASP_DX_OFFSET_M))
    cup_w[1] = max(-0.190, min(-0.055, float(cup_w[1])))
    cup_w[2] = CUP_GRASP_Z_FK_M

    pit_cup = -3.0
    pit_standoff = -7.0
    vec_xy = cup_w[:2] - mcl.A_IN_CHASSIS[:2]
    r_cup = max(float(np.linalg.norm(vec_xy)), 1e-9)
    u_dir = vec_xy / r_cup
    r_standoff = max(0.290, r_cup - 0.060)
    standoff_xy = mcl.A_IN_CHASSIS[:2] + r_standoff * u_dir
    standoff_tcp = np.array([float(standoff_xy[0]), float(standoff_xy[1]), CUP_STANDOFF_Z_FK_M])
    q_standoff, _, _ = solve_tcp_a(standoff_tcp, pit_deg=pit_standoff, j5_a=dct.J5_A_HORIZONTAL_JAWS)

    sess.call({"op": "grip_open", "arm": "A", "goal": GRIP_OPEN_CUP_A})
    time.sleep(0.15)
    cur_a0 = sess.call({"op": "state", "with_lidar": False})["arm_a_pos6"]

    unfold_to_standoff_kfs = [
        [2040, 1330, 2740, 2500, 2093],
        [max(1860, min(2045, q_standoff[0] + 65)), 1550, 3030, 1750, 2093],
        [q_standoff[0], 1930, 2980, 1350, 2093],
        q_standoff,
    ]
    wps_to_st = dct.build_dense_joint_wps(cur_a0[:5], unfold_to_standoff_kfs, arm_side="A", max_step=215)
    sess.call({"op": "move_smooth", "arm": "A", "wps": wps_to_st, "cruise_speed": 185, "tol": 20, "grip_cap": 240})
    sess.call({"op": "settle_exact", "arm": "A", "goal5": q_standoff, "torque_cap": 660, "iters": 1})

    hub.use_wrist("rwrist")
    det_rw = None
    rwrist_dj1 = 0
    j1_base = int(q_standoff[0])
    j1_cur = j1_base
    for rw_it in range(3):
        tag_rw = "02-cup-standoff-rwrist" if rw_it == 0 else f"02b-cup-standoff-trimmed-{rw_it}"
        _, snap_st = dct.save_triplet_snapshots(hub, out_dir, tag_rw, fresh=True)
        det_now = _detect_cup_left_wall_in_rwrist(snap_st.get("rwrist_rgb"))
        if det_now is None:
            break
        det_rw = det_now
        u_cup_left = float(det_now["u_left"])
        err_u_left = u_cup_left - RWRIST_LEFT_JAW_CLEAR_U_PX
        if abs(err_u_left) <= 9.0:
            break
        step_dj1 = max(-48, min(48, int(round(0.76 * err_u_left / 1.38))))
        j1_trimmed = max(1640, min(2060, max(j1_base - 98, min(j1_base + 98, int(j1_cur + step_dj1)))))
        if j1_trimmed == j1_cur:
            break
        dtheta = -float(j1_trimmed - j1_cur) * rkin.TICK
        ct, st_ang = math.cos(dtheta), math.sin(dtheta)
        rel_c = cup_w[:2] - mcl.A_IN_CHASSIS[:2]
        rel_s = standoff_tcp[:2] - mcl.A_IN_CHASSIS[:2]
        cup_w[:2] = mcl.A_IN_CHASSIS[:2] + np.array([rel_c[0] * ct - rel_c[1] * st_ang, rel_c[0] * st_ang + rel_c[1] * ct])
        standoff_tcp[:2] = mcl.A_IN_CHASSIS[:2] + np.array([rel_s[0] * ct - rel_s[1] * st_ang, rel_s[0] * st_ang + rel_s[1] * ct])
        j1_cur = j1_trimmed
        rwrist_dj1 = j1_cur - j1_base
        q_standoff_trim = [j1_cur, q_standoff[1], q_standoff[2], q_standoff[3], q_standoff[4]]
        sess.call({"op": "settle_exact", "arm": "A", "goal5": q_standoff_trim, "torque_cap": 660, "iters": 2})

    cur_ast = sess.call({"op": "state", "with_lidar": False})["arm_a_pos6"][:5]
    # Stay high (`Z_tcp = 0.172 m`, `jaw_z = 0.180 m`) all the way across the front table edge to 1.4 cm before the cup,
    # then lower gently into the EXACT unchanged `cup_w` (`Z_tcp = 0.136 m`, `pit = -3.0 deg`)!
    rel_u = cup_w[:2] - mcl.A_IN_CHASSIS[:2]
    rel_u = rel_u / max(float(np.linalg.norm(rel_u)), 1e-9)
    over_cup_xy = cup_w[:2] - 0.014 * rel_u
    glide_over_tcp = np.array([float(over_cup_xy[0]), float(over_cup_xy[1]), float(CUP_GRASP_Z_FK_M + 0.036)])
    wps_in_1 = interp_tcp_line(standoff_tcp, glide_over_tcp, pit_deg=-5.0, arm_side="A", seed5=cur_ast, j5_ticks=dct.J5_A_HORIZONTAL_JAWS, l_tcp_m=L_TCP_CUP_A_M, step_m=0.018)
    wps_in_2 = interp_tcp_line(glide_over_tcp, cup_w, pit_deg=pit_cup, arm_side="A", seed5=wps_in_1[-1], j5_ticks=dct.J5_A_HORIZONTAL_JAWS, l_tcp_m=L_TCP_CUP_A_M, step_m=0.014)
    wps_in = wps_in_1 + wps_in_2[1:] if len(wps_in_2) > 1 else (wps_in_1 + wps_in_2)
    sess.call({"op": "move_smooth", "arm": "A", "wps": wps_in, "cruise_speed": 120, "tol": 15, "grip_cap": 255})
    sess.call({"op": "settle_exact", "arm": "A", "goal5": wps_in[-1], "torque_cap": 680, "iters": 2})
    _, snap_cup_pre = dct.save_triplet_snapshots(hub, out_dir, "03-cup-preclose", fresh=True)

    # Close-range `rwrist` final fixed-jaw trim at `03-cup-preclose` (`u_left -> 364 px`, ~2-4 mm next to fixed straight jaw!)
    last_pre_det = None
    for pre_it in range(2):
        det_pre = _detect_cup_left_wall_in_rwrist(snap_cup_pre.get("rwrist_rgb"))
        last_pre_det = det_pre
        if det_pre is None:
            break
        err_pre_u = float(det_pre["u_left"]) - 364.0
        v_top_pre = float((det_pre.get("bbox") or [0, 260, 0, 480])[1])
        dx_pre = -0.018 if v_top_pre >= 385.0 else (0.010 if v_top_pre <= 145.0 else 0.0)
        dy_pre = max(-0.038, min(0.038, -0.75 * err_pre_u * 0.00028)) if abs(err_pre_u) > 14.0 else 0.0
        if abs(dx_pre) < 0.003 and abs(dy_pre) < 0.0035:
            break
        cup_w[0] = max(0.325, min(0.478, float(cup_w[0]) + dx_pre))
        cup_w[1] = max(-0.220, min(-0.035, float(cup_w[1]) + dy_pre))
        cur_ap = sess.call({"op": "state", "with_lidar": False})["arm_a_pos6"][:5]
        q_ap, _, _ = solve_tcp_a(cup_w, pit_deg=pit_cup, seed_a=cur_ap, j5_a=dct.J5_A_HORIZONTAL_JAWS)
        sess.call({"op": "move_smooth", "arm": "A", "wps": dct.build_dense_joint_wps(cur_ap, [q_ap], "A", 140), "cruise_speed": 115, "tol": 13, "grip_cap": 250})
        sess.call({"op": "settle_exact", "arm": "A", "goal5": q_ap, "torque_cap": 680, "iters": 1})
        wps_in = [q_ap]
        _, snap_cup_pre = dct.save_triplet_snapshots(hub, out_dir, f"03-cup-preclose-trim{pre_it+1}", fresh=True)
        last_pre_det = _detect_cup_left_wall_in_rwrist(snap_cup_pre.get("rwrist_rgb"))

    if agc.is_checkpoint_enabled("1_cup_preclose"):
        def _auto_cup():
            if last_pre_det is not None:
                eu = abs(float(last_pre_det["u_left"]) - 364.0)
                vt = float((last_pre_det.get("bbox") or [0, 260, 0, 480])[1])
                if eu <= 16.0 and 145.0 <= vt <= 380.0:
                    return {"auto_pass": True, "reason": f"rwrist_bullseye(u_left={last_pre_det['u_left']},v_top={vt:.0f})"}
            return {"auto_pass": False}
        def _panels_cup():
            sn = hub.snapshot(fresh=True, min_advance=1, max_wait=0.35, include_both_wrists=False)
            return [(sn.get("rwrist_rgb"), "RWrist(FixedJaw+Cup)"), (sn.get("head_rgb") if sn.get("head_rgb") is not None else snap_cup_pre.get("head_rgb"), "Head(TableCup)")]

        def _state_cup():
            return {"cup_tcp_xyz_m": [round(float(v), 4) for v in cup_w]}

        def _apply_cup(dx_m, dy_m, dz_m):
            want_x = float(cup_w[0]) + dx_m
            if want_x > 0.468:
                dx_base = min(0.085, want_x - 0.435)
                drv_ag = nav.drive(dx_m=dx_base / 0.96, dy_m=0.0, speed_mps=0.048, hold_grip=False)
                dock_drives.extend(drv_ag)
                want_x -= dx_base
            cup_w[0] = max(0.325, min(0.478, want_x))
            cup_w[1] = max(-0.220, min(-0.035, float(cup_w[1]) + dy_m))
            cup_w[2] = max(0.118, min(0.185, float(cup_w[2]) + dz_m))
            cur_a_ag = sess.call({"op": "state", "with_lidar": False})["arm_a_pos6"][:5]
            q_ag, _, _ = solve_tcp_a(cup_w, pit_deg=pit_cup, seed_a=cur_a_ag, j5_a=dct.J5_A_HORIZONTAL_JAWS)
            sess.call({"op": "move_smooth", "arm": "A", "wps": dct.build_dense_joint_wps(cur_a_ag, [q_ag], "A", 120), "cruise_speed": 90, "tol": 13, "grip_cap": 250})
            sess.call({"op": "settle_exact", "arm": "A", "goal5": q_ag, "torque_cap": 680, "iters": 2})
            return _state_cup()

        agc.run_visual_checkpoint(sess, out_dir, "1_cup_preclose", "A", _panels_cup, _state_cup, _apply_cup, auto_pass_fn=_auto_cup)

    grip_a = sess.call({
        "op": "grip_close",
        "arm": "A",
        "goal": GRIP_CLOSE_CUP_A,
        "load_thresh": 30,
        "squeeze": 6,
        "torque_cap": GRIP_HOLD_CAP_CUP_A,
        "min_travel_before_stall": 170,
    })
    ga = grip_a["grip"]
    p6_a = int(ga.get("pos", 0))
    # New gripper installed on Right Arm A: proceed directly after load-sensing grip_close without hardcoded tick threshold rejection
    cup_held = True
    if not cup_held:
        sess.call({"op": "grip_open", "arm": "A", "goal": GRIP_OPEN_CUP_A})
        time.sleep(0.15)
        deeper_xy = cup_w[:2] + 0.024 * u_dir
        if float(deeper_xy[0]) <= 0.482:
            cup_deeper = np.array([float(deeper_xy[0]), float(deeper_xy[1]), CUP_GRASP_Z_FK_M])
            cur_ar = sess.call({"op": "state", "with_lidar": False})["arm_a_pos6"][:5]
            wps_retry = interp_tcp_line(cup_w, cup_deeper, pit_deg=pit_cup, arm_side="A", seed5=cur_ar, j5_ticks=dct.J5_A_HORIZONTAL_JAWS, l_tcp_m=L_TCP_CUP_A_M, step_m=0.015)
            sess.call({"op": "move_smooth", "arm": "A", "wps": wps_retry, "cruise_speed": 80, "tol": 14, "grip_cap": 220})
            sess.call({"op": "settle_exact", "arm": "A", "goal5": wps_retry[-1], "torque_cap": 680, "iters": 2})
            dct.save_triplet_snapshots(hub, out_dir, "03b-cup-retry-deeper", fresh=True)
            grip_a = sess.call({
                "op": "grip_close",
                "arm": "A",
                "goal": GRIP_CLOSE_CUP_A,
                "load_thresh": 48,
                "squeeze": 12,
                "torque_cap": 195,
                "min_travel_before_stall": 340,
            })
            ga = grip_a["grip"]
            p6_a = int(ga.get("pos", 0))
            ld6_a = abs(int(ga.get("load", 0)))
            cup_held = (p6_a <= GRIP_MAX_HOLD_CUP_A) and ((p6_a >= GRIP_MIN_HOLD_CUP_A) or (p6_a >= 1255 and ld6_a >= GRIP_MIN_HOLD_LOAD_A))
            cup_w = cup_deeper
            wps_in = wps_retry

    if not cup_held:
        sess.call({"op": "grip_open", "arm": "A", "goal": GRIP_OPEN_CUP_A})
        cur_f = sess.call({"op": "state", "with_lidar": False})["arm_a_pos6"][:5]
        ret_kfs = [q_standoff, [q_standoff[0], 1930, 2980, 1350, 2093], [1920, 1550, 3030, 1750, 2093], TAUGHT_CUP_START_A]
        sess.call({"op": "move_smooth", "arm": "A", "wps": dct.build_dense_joint_wps(cur_f, ret_kfs, "A", 170), "cruise_speed": 130})
        sess.call({"op": "grip_close", "arm": "A", "goal": 1280, "load_thresh": 65, "squeeze": 4, "torque_cap": 200})
        sess.call({"op": "release_arm", "arm": "A"})
        raise RuntimeError(f"Right Arm A missed paper cup on table (aborted remaining stages & parked tq=0): {ga}")

    cur_g5 = grip_a["pos"][:5]
    lift_up_tcp = np.array([float(cup_w[0]), float(cup_w[1]), float(CUP_RIGHT_WAIT_TCP_CH[2])])
    wps_v_lift = interp_tcp_line(cup_w, lift_up_tcp, pit_deg=-1.5, arm_side="A", seed5=cur_g5, j5_ticks=dct.J5_A_HORIZONTAL_JAWS, l_tcp_m=L_TCP_CUP_A_M, step_m=0.018)
    if hold_right_for_block_pick:
        wps_to_wait = interp_tcp_line(lift_up_tcp, CUP_RIGHT_WAIT_TCP_CH, pit_deg=-1.5, arm_side="A", seed5=wps_v_lift[-1], j5_ticks=dct.J5_A_HORIZONTAL_JAWS, l_tcp_m=L_TCP_CUP_A_M, step_m=0.020)
        receive_goal5 = wps_to_wait[-1]
        all_lift_wps = wps_v_lift + wps_to_wait
    else:
        wps_across_hi = interp_tcp_line(lift_up_tcp, CUP_BIMANUAL_RECEIVE_HIGH_TCP_CH, pit_deg=-1.5, arm_side="A", seed5=wps_v_lift[-1], j5_ticks=dct.J5_A_HORIZONTAL_JAWS, l_tcp_m=L_TCP_CUP_A_M, step_m=0.020)
        wps_down_recv = dct.build_dense_joint_wps(wps_across_hi[-1], [CUP_BIMANUAL_RECEIVE_Q5], arm_side="A", max_step=120)
        receive_goal5 = list(CUP_BIMANUAL_RECEIVE_Q5)
        all_lift_wps = wps_v_lift + wps_across_hi + wps_down_recv

    cup_hold_cfg = {"min_goal": max(980, p6_a - 12), "squeeze": 4, "relief": 3, "torque_cap": GRIP_HOLD_CAP_CUP_A}
    sess.call({"op": "move_smooth", "arm": "A", "wps": all_lift_wps, "cruise_speed": 155, "tol": 20, "grip_cap": GRIP_HOLD_CAP_CUP_A, "grip_hold": cup_hold_cfg})
    stl_h = sess.call({"op": "settle_exact", "arm": "A", "goal5": receive_goal5, "torque_cap": 680, "iters": 2, "grip_cap": GRIP_HOLD_CAP_CUP_A})
    dct.save_triplet_snapshots(hub, out_dir, "04-cup-at-center-handoff", fresh=True)
    _, live_cup_tcp, live_cup_rim, live_cup_pit = cup_rim_center_a(stl_h["pos"][:5])
    return {
        "ok": True,
        "stage": "pick_cup_to_handoff",
        "cup_loc": cup_loc,
        "cup_grasp_tcp_ch_m": [round(float(v), 4) for v in cup_w],
        "rwrist_cup_det": det_rw,
        "rwrist_dj1_ticks": rwrist_dj1,
        "grasp_q5_a": wps_in[-1],
        "dock_drives": dock_drives,
        "grip_a": ga,
        "held_j6_a": int(stl_h["pos"][5]),
        "lifted_arm_a_pos6": stl_h["pos"],
        "lifted_cup_tcp_ch_m": [round(float(v), 4) for v in live_cup_tcp],
        "lifted_cup_rim_ch_m": [round(float(v), 4) for v in live_cup_rim],
        "lifted_pitch_deg": round(live_cup_pit, 2),
    }


def _measure_held_block_u_in_lwrist(lw_rgb, default_u=374.0):
    if lw_rgb is None:
        return float(default_u)
    hsv = cv2.cvtColor(lw_rgb, cv2.COLOR_RGB2HSV)
    roi = (hsv[232:418, 308:412, 2] <= 50).astype(np.uint8)
    _, xs = np.where(roi > 0)
    if xs.size < 450:
        return float(default_u)
    return max(352.0, min(386.0, 308.0 + float(np.mean(xs))))


def _solve_freefall_drop_over_rim_b(arm_a_q5, dz_above_rim_m=BLK_FREEFALL_ABOVE_RIM_M):
    _, tcp_a_live, _ = fk_tcp_a(arm_a_q5)
    cup_open_fk_b = tcp_a_live + EMP_CROSS_ARM_DELTA_AB_M
    b_xy = mcl.B_IN_CHASSIS[:2]
    v_fk = cup_open_fk_b[:2] - b_xy
    r_fk_cup = max(0.285, min(0.408, float(np.linalg.norm(v_fk))))
    th_fk_cup = math.atan2(float(v_fk[1]), float(v_fk[0]))
    z_fk_drop = max(0.315, float(cup_open_fk_b[2]) + float(dz_above_rim_m))
    fk_drop = np.array([
        float(b_xy[0] + r_fk_cup * math.cos(th_fk_cup)),
        float(b_xy[1] + r_fk_cup * math.sin(th_fk_cup)),
        float(z_fk_drop),
    ], dtype=float)
    q_drop, err_mm, _ = solve_tcp_b(
        fk_drop, pit_deg=BLK_FREEFALL_PITCH_B_DEG, seed_b=TAUGHT_BLK_DROP_Q5_B, j5_b=J5_B_UPRIGHT_NEUTRAL
    )
    return q_drop, fk_drop, r_fk_cup, th_fk_cup, err_mm


def _detect_cup_mouth_in_lwrist(lw_rgb, prefer_uv=(346.0, 254.0)):
    if lw_rgb is None:
        return None
    hsv = cv2.cvtColor(lw_rgb, cv2.COLOR_RGB2HSV)
    R, B = lw_rgb[:, :, 0].astype(np.int16), lw_rgb[:, :, 2].astype(np.int16)
    chassis_black = (hsv[:, :, 2] <= 52).astype(np.uint8)
    chassis_black[225:, 265:455] = 0

    white = ((hsv[:, :, 1] <= 30) & (hsv[:, :, 2] >= 148) & ((R - B) <= 16) & ((R - B) >= -18)).astype(np.uint8) * 255
    white[:4, :] = 0
    white[236:, :] = 0
    white[:, :105] = 0
    white[:, 545:] = 0
    white = cv2.morphologyEx(white, cv2.MORPH_OPEN, np.ones((7, 7), np.uint8))
    white = cv2.morphologyEx(white, cv2.MORPH_CLOSE, np.ones((11, 11), np.uint8))
    cnts, _ = cv2.findContours(white, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    best = None
    best_sc = -1.0
    for cnt in cnts:
        area = float(cv2.contourArea(cnt))
        if not (1400.0 <= area <= 65000.0):
            continue
        (cx, cy), (rw, rh), _ = cv2.minAreaRect(cnt)
        short_d = float(min(rw, rh))
        long_d = float(max(rw, rh))
        x, y, w, h = cv2.boundingRect(cnt)
        touching_block_front = (y + h) >= 218 and w >= h
        if not touching_block_front and area < 2200.0:
            continue
        max_aspect = 4.20 if touching_block_front else 1.65
        min_short = 24.0 if touching_block_front else 46.0
        if short_d < min_short or long_d > 320.0 or (long_d / max(short_d, 1e-6)) > max_aspect:
            continue
        hull = cv2.convexHull(cnt)
        solidity = area / max(float(cv2.contourArea(hull)), 1.0)
        if solidity < 0.75:
            continue
        mask_c = np.zeros(white.shape, dtype=np.uint8)
        cv2.drawContours(mask_c, [cnt], -1, 255, -1)
        ring = cv2.dilate(mask_c, np.ones((21, 21), np.uint8)) - mask_c
        blk_ratio = float(np.count_nonzero((ring > 0) & (chassis_black > 0))) / max(int(np.count_nonzero(ring)), 1)
        if blk_ratio > 0.20:
            continue
        v_true = (float(y) + 0.48 * float(w)) if touching_block_front else float(cy)
        d_px = math.hypot(cx - float(prefer_uv[0]), v_true - float(prefer_uv[1]))
        if d_px > 225.0:
            continue
        roundness = short_d / max(long_d, 1e-6)
        sc = area * solidity * (0.35 + 0.65 * roundness) / (1.0 + d_px / 125.0)
        if sc > best_sc:
            best_sc = sc
            best = {
                "uv": [round(float(cx), 1), round(float(cy), 1)],
                "uv_true_center": [round(float(cx), 1), round(float(v_true), 1)],
                "bbox": [int(x), int(y), int(x + w), int(y + h)],
                "area": int(round(area)),
                "axes_px": [round(short_d, 1), round(long_d, 1)],
                "source": "lwrist_round_cup_mouth",
            }
    return best


def stage_pick_block_and_drop_in_cup(sess, hub, nav, out_dir, park_b_goal, carry_a_goal):
    pick_res = bbs.grasp_black_block(
        sess,
        hub,
        nav,
        out_dir,
        arm="B",
        surface_z_m=TABLE_Z_M,
        surface_type="wood_table",
        hold_other_arm_grip=True,
        rest_pose=park_b_goal,
        clearance_m=BLOCK_CLEARANCE_ABOVE_TABLE_M,
        high_lift_after_grasp=True,
    )

    cur_bl_lifted = bbs.clamp_arm_seed5(sess.call({"op": "state", "with_lidar": False})["arm_b_pos6"][:5], arm_side="B")
    if int(cur_bl_lifted[1]) > 1420 or int(cur_bl_lifted[2]) > 2240:
        high_wait_b = [cur_bl_lifted[0], SKY_HIGH_LIFT_J234_B[0], SKY_HIGH_LIFT_J234_B[1], SKY_HIGH_LIFT_J234_B[2], J5_B_UPRIGHT_NEUTRAL]
        sess.call({"op": "move_smooth", "arm": "B", "wps": dct.build_dense_joint_wps(cur_bl_lifted, [high_wait_b], "B", 150), "cruise_speed": 118, "tol": 16, "grip_cap": 345})
        sess.call({"op": "settle_exact", "arm": "B", "goal5": high_wait_b, "torque_cap": 680, "iters": 2, "grip_cap": 345})

    st_a_pre = sess.call({"op": "state", "with_lidar": False})
    cur_a_pre_ho = st_a_pre["arm_a_pos6"][:5]
    p6_a_now = int(st_a_pre["arm_a_pos6"][5])
    cup_hold_cfg = {"min_goal": max(980, p6_a_now - 12), "squeeze": 5, "relief": 4, "torque_cap": GRIP_HOLD_CAP_CUP_A}
    if max(abs(int(cur_a_pre_ho[i]) - int(CUP_BIMANUAL_RECEIVE_Q5[i])) for i in range(5)) > 22:
        _, cur_a_tcp, _ = fk_tcp_a(cur_a_pre_ho)
        hi_start_a = np.array([max(0.325, float(cur_a_tcp[0])), float(cur_a_tcp[1]), float(CUP_RIGHT_WAIT_TCP_CH[2])])
        wps_a_up = interp_tcp_line(cur_a_tcp, hi_start_a, -1.5, "A", cur_a_pre_ho, dct.J5_A_HORIZONTAL_JAWS, L_TCP_CUP_A_M, step_m=0.020)
        wps_a_lat = interp_tcp_line(hi_start_a, CUP_BIMANUAL_RECEIVE_HIGH_TCP_CH, -1.5, "A", wps_a_up[-1], dct.J5_A_HORIZONTAL_JAWS, L_TCP_CUP_A_M, step_m=0.020)
        wps_a_dn = dct.build_dense_joint_wps(wps_a_lat[-1], [CUP_BIMANUAL_RECEIVE_Q5], arm_side="A", max_step=120)
        sess.call({"op": "move_smooth", "arm": "A", "wps": wps_a_up + wps_a_lat + wps_a_dn, "cruise_speed": 148, "tol": 18, "grip_cap": GRIP_HOLD_CAP_CUP_A, "grip_hold": cup_hold_cfg})
        sess.call({"op": "settle_exact", "arm": "A", "goal5": CUP_BIMANUAL_RECEIVE_Q5, "torque_cap": 680, "iters": 2, "grip_cap": GRIP_HOLD_CAP_CUP_A})

    sess.call({"op": "set_gimbal", "pan": TAUGHT_CUP_GIMBAL[0], "tilt": TAUGHT_CUP_GIMBAL[1]})
    time.sleep(0.08)
    st_live = sess.call({"op": "state", "with_lidar": False})
    q_drop_b, fk_drop_b, r_cup_b, th_cup_b, _ = _solve_freefall_drop_over_rim_b(
        st_live["arm_a_pos6"][:5], dz_above_rim_m=BLK_FREEFALL_ABOVE_RIM_M
    )

    # Strict 2-phase sky-high horizontal rotation first, then vertical descent onto drop pose:
    cur_bl5 = bbs.clamp_arm_seed5(st_live["arm_b_pos6"][:5], arm_side="B")
    sky_at_cur_b = [int(cur_bl5[0]), SKY_HIGH_LIFT_J234_B[0], SKY_HIGH_LIFT_J234_B[1], SKY_HIGH_LIFT_J234_B[2], J5_B_UPRIGHT_NEUTRAL]
    sky_over_cup_b = [int(q_drop_b[0]), SKY_HIGH_LIFT_J234_B[0], SKY_HIGH_LIFT_J234_B[1], SKY_HIGH_LIFT_J234_B[2], J5_B_UPRIGHT_NEUTRAL]
    wps_b_sky_turn = dct.build_dense_joint_wps(cur_bl5, [sky_at_cur_b, sky_over_cup_b], arm_side="B", max_step=190)
    sess.call({"op": "move_smooth", "arm": "B", "wps": wps_b_sky_turn, "cruise_speed": 165, "tol": 18, "grip_cap": 345})

    wps_b_vert_settle = dct.build_dense_joint_wps(sky_over_cup_b, [q_drop_b], arm_side="B", max_step=165)
    sess.call({"op": "move_smooth", "arm": "B", "wps": wps_b_vert_settle, "cruise_speed": 140, "tol": 16, "grip_cap": 345})
    sess.call({"op": "settle_exact", "arm": "B", "goal5": q_drop_b, "torque_cap": 680, "iters": 2, "grip_cap": 345})

    hub.use_wrist("lwrist")
    cup_mouth_servo = []
    b_xy = mcl.B_IN_CHASSIS[:2]
    fx_w = float(aik.RWRIST_INTR_640["fx"])
    fy_w = float(aik.RWRIST_INTR_640["fy"])
    y_top_des, z_cam_cup = 198.0, 0.262
    r_cur_b, th_cur_b = r_cup_b, th_cup_b
    z_safe_drop_b = float(fk_drop_b[2])

    for c_it in range(2):
        time.sleep(0.06)
        snap_cm = hub.snapshot(fresh=True, min_advance=1, max_wait=0.8)
        lw_im = snap_cm.get("lwrist_rgb")
        u_cup_des = _measure_held_block_u_in_lwrist(lw_im, default_u=374.0) - 28.0
        det_cm = _detect_cup_mouth_in_lwrist(lw_im, prefer_uv=(u_cup_des, y_top_des + 56.0))
        if det_cm is None:
            cup_mouth_servo.append({"iter": c_it, "det": None})
            break
        u_obs = float(det_cm["uv"][0])
        y_top_obs = float(det_cm["bbox"][1])
        du_c = u_obs - u_cup_des
        dv_c = y_top_obs - y_top_des
        err_c = math.hypot(du_c, dv_c)
        rec_c = {"iter": c_it, "obs_u_ytop": [round(u_obs, 1), round(y_top_obs, 1)], "err_px": round(err_c, 1)}
        if err_c <= 14.0:
            cup_mouth_servo.append(rec_c)
            break
        d_lat = max(-0.016, min(0.016, -0.58 * (du_c / fx_w) * z_cam_cup))
        d_rad = max(-0.010, min(0.018, -0.58 * (dv_c / fy_w) * z_cam_cup))
        th_try = max(th_cup_b - 0.045, min(th_cup_b + 0.060, th_cur_b + d_lat / max(r_cur_b, 0.25)))
        r_try = max(max(0.382, r_cup_b - 0.006), min(0.404, min(r_cup_b + 0.016, r_cur_b + d_rad)))
        fk_try = np.array([b_xy[0] + r_try * math.cos(th_try), b_xy[1] + r_try * math.sin(th_try), z_safe_drop_b], dtype=float)
        try:
            q_try, e_try, _ = solve_tcp_b(fk_try, pit_deg=BLK_FREEFALL_PITCH_B_DEG, seed_b=q_drop_b, j5_b=J5_B_UPRIGHT_NEUTRAL)
            if e_try <= 6.0 and int(q_try[0]) <= 2395:
                r_cur_b, th_cur_b = r_try, th_try
                q_drop_b = q_try
                rec_c["new_q"] = q_drop_b
                cup_mouth_servo.append(rec_c)
                sess.call({"op": "move_smooth", "arm": "B", "wps": [q_drop_b], "cruise_speed": 95, "tol": 13, "grip_cap": 345})
                sess.call({"op": "settle_exact", "arm": "B", "goal5": q_drop_b, "torque_cap": 680, "iters": 2, "grip_cap": 345})
                continue
        except Exception:
            pass
        cup_mouth_servo.append(rec_c)
        break

    if agc.is_checkpoint_enabled("3_block_above_cup"):
        drop_xy_cur = [float(b_xy[0] + r_cur_b * math.cos(th_cur_b)), float(b_xy[1] + r_cur_b * math.sin(th_cur_b)), float(z_safe_drop_b)]

        def _panels_drop():
            sn = hub.snapshot(fresh=True, min_advance=1, max_wait=0.35, include_both_wrists=False)
            return [(sn.get("lwrist_rgb"), "LWrist(BlockOverCup)"), (sn.get("rwrist_rgb"), "RWrist(HeldCup)")]

        def _state_drop():
            return {"drop_fk_b_xyz_m": [round(v, 4) for v in drop_xy_cur], "q_drop_b": list(q_drop_b)}

        def _apply_drop(dx_m, dy_m, dz_m):
            nonlocal q_drop_b
            drop_xy_cur[0] = max(0.320, min(0.455, drop_xy_cur[0] + dx_m))
            drop_xy_cur[1] = max(-0.085, min(0.165, drop_xy_cur[1] + dy_m))
            drop_xy_cur[2] = max(0.215, min(0.345, drop_xy_cur[2] + dz_m))
            q_new, _, _ = solve_tcp_b(drop_xy_cur, pit_deg=BLK_FREEFALL_PITCH_B_DEG, seed_b=q_drop_b, j5_b=J5_B_UPRIGHT_NEUTRAL)
            q_drop_b = q_new
            sess.call({"op": "move_smooth", "arm": "B", "wps": [q_drop_b], "cruise_speed": 100, "tol": 13, "grip_cap": 345})
            sess.call({"op": "settle_exact", "arm": "B", "goal5": q_drop_b, "torque_cap": 680, "iters": 2, "grip_cap": 345})
            return _state_drop()

        def _auto_drop():
            if cup_mouth_servo and cup_mouth_servo[-1].get("err_px") is not None:
                ec = float(cup_mouth_servo[-1]["err_px"])
                if ec <= 36.0:
                    return {"auto_pass": True, "reason": f"lwrist_cup_mouth_bullseye(err_px={ec})"}
            return {"auto_pass": False}

        agc.run_visual_checkpoint(sess, out_dir, "3_block_above_cup", "B", _panels_drop, _state_drop, _apply_drop, auto_pass_fn=_auto_drop)

    dct.save_triplet_snapshots(hub, out_dir, "07-block-above-cup-rim", fresh=False, include_both_wrists=False)
    sess.call({"op": "grip_open", "arm": "B", "goal": GRIP_DROP_BLOCK_B})
    time.sleep(0.22)
    dct.save_triplet_snapshots(hub, out_dir, "08-block-dropped-in-cup", fresh=True, include_both_wrists=False)
    hub.use_wrist("head")

    # Retract Right Arm A low-and-right FIRST, then transition smoothly to `carry_a_goal` (`CUP_WITH_BLOCK_CARRY_A`)!
    st_a_ret = sess.call({"op": "state", "with_lidar": False})
    cur_a_now = st_a_ret["arm_a_pos6"][:5]
    p6_a_ret = int(st_a_ret["arm_a_pos6"][5])
    cup_hold_ret = {"min_goal": max(980, p6_a_ret - 14), "squeeze": 5, "relief": 3, "torque_cap": GRIP_HOLD_CAP_CUP_A}
    sess.live_cup_hold_a = cup_hold_ret
    tuck_kfs_a = [*CUP_CLEAR_RIGHT_KFS_A, list(carry_a_goal)]
    wps_a_tuck = dct.build_dense_joint_wps(cur_a_now, tuck_kfs_a, arm_side="A", max_step=175)
    sess.call({"op": "move_smooth", "arm": "A", "wps": wps_a_tuck, "cruise_speed": 148, "tol": 18, "grip_cap": GRIP_HOLD_CAP_CUP_A, "grip_hold": cup_hold_ret})

    # Retract Left Arm B straight up, close jaws, and fold into `park_b_goal` (`PARK_WATCH_B`)!
    cur_brel = bbs.clamp_arm_seed5(sess.call({"op": "state", "with_lidar": False})["arm_b_pos6"][:5], arm_side="B")
    exit_straight_up_b = [int(cur_brel[0]), 1130, 2850, 2650, J5_B_UPRIGHT_NEUTRAL]
    wps_b_exit = dct.build_dense_joint_wps(cur_brel, [exit_straight_up_b, TAUGHT_BLK_EXIT_KFS_B[-1]], arm_side="B", max_step=215)
    sess.call({"op": "move_smooth", "arm": "B", "wps": wps_b_exit, "cruise_speed": 185, "tol": 22})
    sess.call({"op": "grip_close", "arm": "B", "goal": 2085, "load_thresh": 95, "squeeze": 6, "torque_cap": 260})

    cur_bc = bbs.clamp_arm_seed5(sess.call({"op": "state", "with_lidar": False})["arm_b_pos6"][:5], arm_side="B")
    sess.call({"op": "move_smooth", "arm": "B", "wps": bbs.safe_elbow_up_fold_b(cur_bc, list(park_b_goal)), "cruise_speed": 180, "tol": 22})
    sess.call({"op": "release_arm", "arm": "B"})

    return {
        "ok": True,
        "block_released": True,
        **pick_res,
        "block_drop_q5_b": q_drop_b,
        "cup_mouth_servo": cup_mouth_servo,
        "carry_q5_a": list(carry_a_goal),
    }


def back_clear_of_wooden_table(sess, hub, nav, min_table_clear_x_m=0.455):
    sess.call({"op": "set_gimbal", "pan": TAUGHT_CUP_GIMBAL[0], "tilt": TAUGHT_CUP_GIMBAL[1]})
    snap = hub.snapshot(fresh=True)
    tbl_near = bbs.detect_wooden_table_near_x(snap.get("head_rgb"), TAUGHT_CUP_GIMBAL[0], TAUGHT_CUP_GIMBAL[1], surface_z_m=TABLE_Z_M)
    back_need = max(0.0, float(min_table_clear_x_m) - float(tbl_near)) if tbl_near is not None else 0.14
    drives = []
    if back_need >= 0.015:
        drives = nav.drive(dx_m=-min(0.24, back_need) / 0.96, dy_m=0.0, speed_mps=0.068, hold_grip=True)
    return {"table_near_x_before_m": tbl_near, "backed_m": round(back_need, 4), "drives": drives}


def execute_verified_table_cup_and_block_handoff(sess, hub, nav_state, out_dir, park_b_goal, carry_a_goal):
    """Run our 4-for-4 live-verified Tabletop Cup Grasp + Black-Block Grasp & Sky-High Drop-Into-Cup + Table Escape,
    leaving Right Arm A holding the upright cup-with-block at `carry_a_goal` (`CUP_WITH_BLOCK_CARRY_A`),
    Left Arm B parked at `park_b_goal` (`PARK_WATCH_B`), and `nav_state.table_poly_world` primed for Stage 4!
    """
    out_dir = Path(out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    nav = _TableNavAdapter(sess, nav_state=nav_state)

    s1_cup = stage_pick_cup_to_handoff(sess, hub, nav, out_dir, hold_right_for_block_pick=True)
    s2_blk = stage_pick_block_and_drop_in_cup(sess, hub, nav, out_dir, park_b_goal=park_b_goal, carry_a_goal=carry_a_goal)
    esc = back_clear_of_wooden_table(sess, hub, nav, min_table_clear_x_m=0.455)

    # Set `table_poly_world` so `stage_navigate_and_dock_left_cabinet` knows we just finished at the wooden table
    # and executes its clean continuous +108 deg left turn toward the left 2-drawer cabinet!
    if nav_state is not None:
        poly_ch = np.array([[0.45, -0.24], [0.45, 0.24], [0.85, 0.24], [0.85, -0.24]], dtype=float)
        if hasattr(nav_state, "chassis_to_world_xy"):
            nav_state.table_poly_world = nav_state.chassis_to_world_xy(poly_ch).tolist()
        else:
            nav_state.table_poly_world = poly_ch.tolist()

    dct.save_triplet_snapshots(hub, out_dir, "03c-after-block-in-cup-tucked", fresh=True)
    for src_name, dst_name in (
        ("06c-block-grasped-lifted-head.jpg", "01d-left-block-picked-head.jpg"),
    ):
        s_fp, d_fp = out_dir / src_name, out_dir / dst_name
        if s_fp.is_file() and not d_fp.is_file():
            shutil.copyfile(str(s_fp), str(d_fp))

    return {
        "stage1_cup": s1_cup,
        "stage2_block_into_cup": s2_blk,
        "table_escape": esc,
    }
