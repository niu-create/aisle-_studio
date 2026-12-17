#!/usr/bin/env python3
"""agent_ctrl.py: Agent-Guided Visual Closed-Loop + 2D LiDAR ICP Navigation Controller
for Adora Nano (Dual-Arm + Head/RightWrist Stereo + YDLIDAR Tmini).

Workflow:
  1. `start [--clear-stop]`  -> starts persistent robot daemon on 192.168.1.109:18771 (LiDAR + Base + Arm A + Arm B).
  2. `look [--pan P --tilt T]` -> captures fresh Head + RightWrist JPEGs (`output/agent_head.jpg`, `output/agent_rwrist.jpg`)
                                  and returns LiDAR-corrected pose (x, y, yaw_deg), front clearance, & arm state.
  3. `drive --dx ... --dy ... --dyaw ...` (or `--goto-x X --goto-y Y --goto-yaw YAW`)
                               -> drives base & re-localizes via 2D LiDAR ICP.
  4. `arm --arm A|B ...`     -> moves Arm A or B by named pose, absolute rkin XYZ, or relative (--dx --dy --dz) delta
                                  with offline IK safety gate + ACC=6 smooth motion + contact_guard.
  5. `grip --arm A|B --action open|close` -> opens or closes gripper with load/stall telemetry.
  6. `stop`                  -> parks both arms smoothly, soft-releases torques, stops LiDAR, exits daemon.
"""
import argparse
import json
import math
import sys
import time
import urllib.request
from pathlib import Path
import numpy as np

HERE = Path(__file__).resolve().parent
SKILL = HERE.parent
OUT = SKILL / "output"
SKILLS_ROOT = SKILL.parent

if Path(r"D:\nano控制\NanoPad\lib").exists():
    sys.path.insert(0, r"D:\nano控制\NanoPad\lib")
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(SKILLS_ROOT / "nano-mobile-grasp" / "scripts"))
sys.path.insert(0, str(SKILLS_ROOT / "nano-right-ground-grasp" / "robot"))

import analytical_ik as aik  # noqa: E402
import lidar_nav as ln  # noqa: E402
import mobile_grasp as mg  # noqa: E402
import multi_cam_locator as mcl  # noqa: E402

OBS_A = [2038, 965, 3118, 2644, 2093]
CARRY_A = [2038, 980, 3098, 2560, 2093]
TRACK_FWD_A = [2038, 965, 3118, 2335, 2093]
TRACK_NEAR_A = [2038, 965, 3118, 2480, 2093]
OBS_B = [1920, 1151, 3070, 2709, 2064]
CARRY_B = [1920, 1166, 3050, 2625, 2064]
GRIP_OPEN_B = 2740
GRIP_CLOSE_B = 2045
OFFSET_B_MINUS_A = [-118, 186, -48, 65, -29]


def arm_b_to_a_pose(pos5_b):
    if pos5_b is None:
        return None
    return [int(round(pos5_b[idx])) - OFFSET_B_MINUS_A[idx] for idx in range(5)]


def arm_a_to_b_pose(pos5_a):
    if pos5_a is None:
        return None
    return [int(round(pos5_a[idx])) + OFFSET_B_MINUS_A[idx] for idx in range(5)]


def safe_lift_wps(cur5, goal5):
    c = [int(v) for v in cur5[:5]]
    g = [int(v) for v in goal5[:5]]
    if not (g[1] < 1400 and g[2] > 2750):
        return [g]
    hi_j2, hi_j3 = g[1] + 380, g[2] - 330
    wps = []
    if c[1] > hi_j2 + 60 or c[2] < hi_j3 - 60:
        wps.append([c[0], hi_j2 if c[1] > hi_j2 else c[1], hi_j3 if c[2] < hi_j3 else c[2], c[3], c[4]])
    base = wps[-1] if wps else c
    if max(abs(base[0] - g[0]), abs(base[3] - g[3]), abs(base[4] - g[4])) > 25:
        wps.append([g[0], base[1], base[2], g[3], g[4]])
    wps.append(g)
    return wps


def solve_arm_ik(xyz_rkin, pitch_deg, object_axis_yaw_rad=None, j5_ticks=None, seed_pos5=None, allow_pitch_relax=False, arm_side="A"):
    seed_a = arm_b_to_a_pose(seed_pos5) if (arm_side == "B" and seed_pos5 is not None) else seed_pos5
    pos5_a, err, pitch_used = aik.solve_pose_ik(
        xyz_rkin, pitch_deg=pitch_deg, object_axis_yaw_rad=object_axis_yaw_rad,
        j5_ticks=j5_ticks, seed_pos5=seed_a, allow_pitch_relax=allow_pitch_relax,
    )
    pos5 = arm_a_to_b_pose(pos5_a) if arm_side == "B" else pos5_a
    return pos5, err, pitch_used


def fetch_camera_jpegs():
    base = mcl.cam_preview_base()
    if not base:
        return {}
    op = urllib.request.build_opener(urllib.request.ProxyHandler({}))
    out = {}
    for key, slot in (("head_jpg", 6), ("rwrist_jpg", 14)):
        try:
            out[key] = op.open(f"{base}/frame/{slot}", timeout=1.8).read()
        except Exception:
            pass
    return out


REMOTE_DAEMON_CODE = r"""
import fcntl, json, math, os, serial, socket, struct, sys, time
import numpy as np
sys.path.insert(0, "/tmp")
import sts

HOST, PORT = "127.0.0.1", 18771
WHEEL_IDS = (7, 8, 9)
ANGLES = {7: 300.0, 8: 180.0, 9: 60.0}
LIN_SCALE, ANG_SCALE = 13350.0, 1660.0
ARM_CAPS = (750, 750, 750, 750, 750, 380)
IDS = [1, 2, 3, 4, 5]
OBS_A = [2038, 965, 3118, 2644, 2093]
OBS_B = [1920, 1151, 3070, 2709, 2064]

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
    return {
        sid: (-math.sin(math.radians(ANGLES[sid])) * vx + math.cos(math.radians(ANGLES[sid])) * vy) * LIN_SCALE + wz * ANG_SCALE
        for sid in WHEEL_IDS
    }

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
    time.sleep(0.04)
    for sid in WHEEL_IDS:
        try: retry(b_base.w1, sid, 40, 0)
        except Exception: pass
    return True

def read_pos6(bus):
    return [retry(bus.r2, i, sts.PRESENT_POS) for i in range(1, 7)]

def read_loads_234(bus):
    return [sts.signed(retry(bus.r2, i, sts.PRESENT_LOAD), 10) for i in (2, 3, 4)]

def arm_enable_6(bus, grip_cap=380):
    pos0 = read_pos6(bus)
    for idx, (i, c) in enumerate(zip(IDS, ARM_CAPS[:5])):
        retry(bus.w1, i, sts.ACC, 6)
        retry(bus.w2, i, sts.GOAL_SPEED, 210)
        retry(bus.w2, i, sts.TORQUE_LIMIT, c)
        if retry(bus.r1, i, sts.TORQUE_ENABLE) != 1:
            retry(bus.w2, i, sts.GOAL_POS, pos0[idx])
            retry(bus.w1, i, sts.TORQUE_ENABLE, 1)
    retry(bus.w1, 6, sts.ACC, 20)
    retry(bus.w2, 6, sts.GOAL_SPEED, 520)
    retry(bus.w2, 6, sts.TORQUE_LIMIT, int(grip_cap))
    if retry(bus.r1, 6, sts.TORQUE_ENABLE) != 1:
        retry(bus.w2, 6, sts.GOAL_POS, pos0[5])
        retry(bus.w1, 6, sts.TORQUE_ENABLE, 1)
    return pos0

def safe_lift_wps(cur5, goal5):
    c = [int(v) for v in cur5[:5]]
    g = [int(v) for v in goal5[:5]]
    if not (g[1] < 1400 and g[2] > 2750):
        return [g]
    hi_j2, hi_j3 = g[1] + 380, g[2] - 330
    wps = []
    if c[1] > hi_j2 + 60 or c[2] < hi_j3 - 60:
        wps.append([c[0], hi_j2 if c[1] > hi_j2 else c[1], hi_j3 if c[2] < hi_j3 else c[2], c[3], c[4]])
    base = wps[-1] if wps else c
    if max(abs(base[0] - g[0]), abs(base[3] - g[3]), abs(base[4] - g[4])) > 25:
        wps.append([g[0], base[1], base[2], g[3], g[4]])
    wps.append(g)
    return wps

def soft_release(bus, ids=(1, 2, 3, 4, 5, 6)):
    for cap in (380, 220, 110):
        for i in ids:
            try: retry(bus.w2, i, sts.TORQUE_LIMIT, cap)
            except Exception: pass
        time.sleep(0.10)
    for i in ids:
        try: retry(bus.w1, i, sts.TORQUE_ENABLE, 0)
        except Exception: pass

def move_smooth(bus, wps, cruise_speed=155, acc=6, tol=20, vel_tol=2, max_wait=4.5, contact_guard=True, thresh=215):
    contact_stopped = False
    err = 0
    vel = 0
    base_spd = int(cruise_speed)
    n_wps = len(wps)
    for w_idx, wp in enumerate(wps):
        is_last = (w_idx == n_wps - 1)
        pos = [retry(bus.r2, i, sts.PRESENT_POS) for i in IDS]
        deltas = [abs(int(b) - int(a)) for a, b in zip(pos, wp)]
        max_d = max(deltas) if deltas else 0
        if max_d <= (tol if is_last else 18):
            err = max_d
            continue
        base_ld = read_loads_234(bus) if contact_guard else None
        for idx, i in enumerate(IDS):
            spd_i = max(60, min(310, int(round(base_spd * deltas[idx] / max(max_d, 1))))) if deltas[idx] > 3 else 60
            retry(bus.w1, i, sts.ACC, int(acc))
            retry(bus.w2, i, sts.GOAL_SPEED, spd_i)
        for i, v in zip(IDS, wp):
            retry(bus.w2, i, sts.GOAL_POS, int(v))
        t0 = time.monotonic()
        wait_lim = max(float(max_wait), (max_d / float(max(base_spd, 60))) + 1.8)
        prev_p = list(pos)
        settled = 0
        still_cnt = 0
        while time.monotonic() - t0 < wait_lim:
            time.sleep(0.028)
            cur = [retry(bus.r2, i, sts.PRESENT_POS) for i in IDS]
            if os.path.exists("/tmp/dora_stop"):
                for i, v in zip(IDS, cur):
                    retry(bus.w2, i, sts.GOAL_POS, v)
                return {"pos": read_pos6(bus), "arrived": False, "err_ticks": 999, "contact_stopped": False, "aborted": "dora_stop_latched"}
            if contact_guard and (time.monotonic() - t0) > 0.14:
                cur_ld = read_loads_234(bus)
                if max(abs(c - b) for c, b in zip(cur_ld, base_ld)) > thresh:
                    for i, v in zip(IDS, cur):
                        retry(bus.w2, i, sts.GOAL_POS, v)
                    contact_stopped = True
                    err = max(abs(a - int(b)) for a, b in zip(cur, wp))
                    break
            err = max(abs(a - int(b)) for a, b in zip(cur, wp))
            vel = max(abs(a - b) for a, b in zip(cur, prev_p))
            prev_p = cur
            if not is_last:
                if err <= 46 or (err <= 68 and vel <= 2 and (time.monotonic() - t0) > 0.25):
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
    return {"pos": read_pos6(bus), "arrived": (err <= 42) or contact_stopped, "err_ticks": err, "contact_stopped": contact_stopped}

def grab_lidar_raw(lidar_ser, dur=0.22):
    if lidar_ser is None:
        return ""
    lidar_ser.reset_input_buffer()
    buf = bytearray()
    t0 = time.monotonic()
    while time.monotonic() - t0 < dur:
        n = lidar_ser.in_waiting
        buf.extend(lidar_ser.read(max(256, n)))
        time.sleep(0.02)
    return buf.hex()

lock_b = open("/tmp/dora-control-base.lock", "w")
lock_a = open("/tmp/dora-control-arma.lock", "w")
fcntl.flock(lock_b, fcntl.LOCK_EX | fcntl.LOCK_NB)
fcntl.flock(lock_a, fcntl.LOCK_EX | fcntl.LOCK_NB)

b_base = sts.Bus("/dev/serial/by-id/usb-1a86_USB_Single_Serial_5B79015830-if00").__enter__()
b_arm = sts.Bus("/dev/serial/by-id/usb-1a86_USB_Single_Serial_5B8E112751-if00").__enter__()
b_left = None
for cand_b in ("/dev/serial/by-id/usb-1a86_USB_Single_Serial_5B79018536-if00",):
    if os.path.exists(cand_b):
        try:
            b_left = sts.Bus(cand_b).__enter__()
            for sid_b in range(1, 7):
                try: retry(b_left.w1, sid_b, sts.TORQUE_ENABLE, 0)
                except Exception: pass
            break
        except Exception:
            b_left = None

lidar_ser = None
lidar_path = "/dev/serial/by-id/usb-Silicon_Labs_CP2102_USB_to_UART_Bridge_Controller_0001-if00-port0"
if os.path.exists(lidar_path):
    try:
        lidar_ser = serial.Serial(lidar_path, 230400, timeout=0.2)
        lidar_ser.write(b"\xA5\x60")
        time.sleep(1.0)
    except Exception:
        lidar_ser = None

srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
srv.bind((HOST, PORT))
srv.listen(4)
srv.settimeout(1.0)
print("AGENT_CTRL_DAEMON_READY", flush=True)

try:
    while True:
        try:
            conn, _ = srv.accept()
        except socket.timeout:
            continue
        with conn:
            data = b""
            while not data.endswith(b"\n"):
                chunk = conn.recv(65536)
                if not chunk:
                    break
                data += chunk
            if not data:
                continue
            cmd = json.loads(data.decode("utf-8").strip())
            op = cmd.get("op")
            resp = {}
            if op == "ping":
                resp = {"ok": True, "lidar": lidar_ser is not None, "arm_b": b_left is not None}
            elif op == "state":
                g = [retry(b_base.r2, 10, 56), retry(b_base.r2, 11, 56)]
                a = read_pos6(b_arm)
                b = read_pos6(b_left) if b_left else None
                lhex = grab_lidar_raw(lidar_ser, float(cmd.get("lidar_dur", 0.14))) if cmd.get("with_lidar", True) else ""
                resp = {"gimbal": g, "arm_a": a, "arm_b": b, "lidar_hex": lhex}
            elif op == "set_gimbal":
                stop_wheels(b_base)
                c10, c11 = retry(b_base.r2, 10, 56), retry(b_base.r2, 11, 56)
                g10 = max(1760, min(2360, int(c10 if cmd.get("pan") is None else cmd["pan"])))
                g11 = max(1720, min(2440, int(c11 if cmd.get("tilt") is None else cmd["tilt"])))
                for sid, cv in ((10, c10), (11, c11)):
                    retry(b_base.w1, sid, sts.ACC, 10)
                    retry(b_base.w2, sid, sts.GOAL_SPEED, 320)
                    if retry(b_base.r1, sid, sts.TORQUE_ENABLE) != 1:
                        retry(b_base.w2, sid, sts.GOAL_POS, cv)
                        retry(b_base.w1, sid, sts.TORQUE_ENABLE, 1)
                time.sleep(0.025)
                retry(b_base.w2, 10, sts.GOAL_POS, g10)
                retry(b_base.w2, 11, sts.GOAL_POS, g11)
                t0 = time.monotonic()
                while time.monotonic() - t0 < 1.5:
                    time.sleep(0.03)
                    if abs(retry(b_base.r2, 10, 56) - g10) <= 14 and abs(retry(b_base.r2, 11, 56) - g11) <= 14:
                        break
                time.sleep(0.10)
                resp = {"gimbal": [retry(b_base.r2, 10, 56), retry(b_base.r2, 11, 56)]}
            elif op == "drive_step":
                if os.path.exists("/tmp/dora_stop"):
                    resp = {"aborted": "dora_stop_latched"}
                else:
                    dx, dy, dyaw = float(cmd.get("dx_m", 0.0)), float(cmd.get("dy_m", 0.0)), float(cmd.get("dyaw_rad", 0.0))
                    L = math.hypot(dx, dy)
                    if L < 0.004 and abs(dyaw) < math.radians(1.2):
                        resp = {"moved": False, "odom": [0.0, 0.0, 0.0]}
                    else:
                        if abs(dyaw) >= math.radians(1.5) and L < 0.006:
                            max_wz = 0.42 if abs(dyaw) >= math.radians(24.0) else 0.22
                            wz_cmd = math.copysign(min(max_wz, max(0.09, abs(dyaw) * 0.78)), dyaw)
                            vx_cmd = vy_cmd = 0.0
                            target_rot = abs(dyaw)
                            tmax = min(18.0, target_rot / abs(wz_cmd) * 1.65 + 1.0)
                            mk = "rotate"
                        else:
                            spd = 0.035 if L < 0.085 else (0.055 if L < 0.28 else 0.085)
                            vx_cmd, vy_cmd = spd * (dx / max(L, 1e-6)), spd * (dy / max(L, 1e-6))
                            wz_cmd = max(-0.18, min(0.18, dyaw * 0.55))
                            target_rot = 0.0
                            tmax = min(9.5, (L / spd) * 1.65 + 1.0)
                            mk = "translate"
                        rates = wheel_rates(vx_cmd, vy_cmd, wz_cmd)
                        ox = oy = oyaw = 0.0
                        why = "goal_reached"
                        try:
                            for sid in WHEEL_IDS: retry(b_base.w2, sid, 46, 0)
                            for sid in WHEEL_IDS: retry(b_base.w1, sid, 40, 1)
                            for sid in WHEEL_IDS: retry(b_base.w2, sid, 46, enc_speed(rates[sid]))
                            t0 = last = time.monotonic()
                            while True:
                                time.sleep(0.035)
                                now = time.monotonic()
                                dt = now - last; last = now
                                if os.path.exists("/tmp/dora_stop"):
                                    why = "dora_stop"; break
                                sp = {sid: dec_speed(retry(b_base.r2, sid, 58)) for sid in WHEEL_IDS}
                                fx, fy, fw = body_vel(sp)
                                ox += fx * dt; oy += fy * dt; oyaw += fw * dt
                                if mk == "rotate" and abs(oyaw) >= target_rot - 0.010: break
                                if mk == "translate" and math.hypot(ox, oy) >= L - 0.003: break
                                if now - t0 >= tmax: why = "timeout"; break
                        finally:
                            stop_wheels(b_base)
                        time.sleep(0.12)
                        lhex = grab_lidar_raw(lidar_ser, 0.14)
                        resp = {"moved": True, "mode": mk, "why": why, "odom": [round(ox,4), round(oy,4), round(math.degrees(oyaw),2)], "lidar_hex": lhex}
            elif op == "move_arm":
                bus = b_left if (cmd.get("arm", "A") == "B" and b_left is not None) else b_arm
                stop_wheels(b_base)
                arm_enable_6(bus, grip_cap=int(cmd.get("grip_cap", 390)))
                resp = move_smooth(
                    bus, cmd["wps"],
                    cruise_speed=int(cmd.get("cruise_speed", 145)),
                    acc=int(cmd.get("acc", 6)),
                    tol=int(cmd.get("tol", 18)),
                    contact_guard=bool(cmd.get("contact_guard", True)),
                    thresh=int(cmd.get("thresh", 215)),
                )
            elif op == "grip":
                bus = b_left if (cmd.get("arm", "A") == "B" and b_left is not None) else b_arm
                stop_wheels(b_base)
                arm_enable_6(bus, grip_cap=int(cmd.get("torque_cap", 390)))
                if cmd.get("action") == "open":
                    g_open = int(cmd.get("goal", 1950))
                    retry(bus.w2, 6, sts.GOAL_POS, g_open)
                    t0 = time.monotonic()
                    while time.monotonic() - t0 < 1.5:
                        time.sleep(0.03)
                        if abs(retry(bus.r2, 6, sts.PRESENT_POS) - g_open) <= 35:
                            break
                    resp = {"pos": read_pos6(bus), "grip_pos": retry(bus.r2, 6, sts.PRESENT_POS)}
                else:
                    g_goal = int(cmd.get("goal", 980))
                    load_thr = int(cmd.get("load_thresh", 52))
                    sq = int(cmd.get("squeeze", 32))
                    g_cur = retry(bus.r2, 6, sts.PRESENT_POS)
                    p6_prev = g_cur
                    stall = 0
                    p6 = g_cur
                    ld6 = 0
                    for _ in range(56):
                        g_cur += max(-26, min(26, g_goal - g_cur))
                        retry(bus.w2, 6, sts.GOAL_POS, g_cur)
                        time.sleep(0.036)
                        p6 = retry(bus.r2, 6, sts.PRESENT_POS)
                        ld6 = sts.signed(retry(bus.r2, 6, sts.PRESENT_LOAD), 10)
                        if abs(p6 - p6_prev) <= 2 and ((abs(p6 - g_cur) >= 16 and abs(ld6) >= load_thr) or abs(p6 - g_goal) <= 12):
                            stall += 1
                        else:
                            stall = 0
                        p6_prev = p6
                        if stall >= 3:
                            break
                    retry(bus.w2, 6, sts.GOAL_POS, max(g_goal, p6 - sq))
                    time.sleep(0.08)
                    resp = {"pos": read_pos6(bus), "stalled": stall >= 3, "grip_pos": retry(bus.r2, 6, sts.PRESENT_POS), "load": ld6}
            elif op == "stop":
                stop_wheels(b_base)
                for bus, obs in ((b_arm, OBS_A), (b_left, OBS_B)):
                    if bus is not None:
                        cur = read_pos6(bus)[:5]
                        if max(abs(a - b) for a, b in zip(cur, obs)) > 24:
                            arm_enable_6(bus)
                            move_smooth(bus, safe_lift_wps(cur, obs), cruise_speed=155, tol=24, contact_guard=False)
                        soft_release(bus)
                resp = {"stopped": True}
                conn.sendall((json.dumps(resp) + "\n").encode("utf-8"))
                break
            conn.sendall((json.dumps(resp) + "\n").encode("utf-8"))
finally:
    if lidar_ser is not None:
        try:
            lidar_ser.write(b"\xA5\x65")
            lidar_ser.close()
        except Exception:
            pass
    srv.close()
"""

STATE_FILE = OUT / "agent_nav_state.json"


def rpc_robot(cl, payload, timeout=30.0):
    b64 = __import__("base64").b64encode(json.dumps(payload).encode("utf-8")).decode("ascii")
    code = f"""
import base64, socket
s = socket.create_connection(('127.0.0.1', 18771), timeout={float(timeout)})
s.sendall(base64.b64decode('{b64}') + b'\\n')
buf = b''
while not buf.endswith(b'\\n'):
    c = s.recv(65536)
    if not c: break
    buf += c
s.close()
print('JSON:' + buf.decode('utf-8').strip())
"""
    _, out, err = mg.run_remote_py(cl, code, timeout=int(timeout) + 5)
    for ln in out.splitlines():
        if ln.startswith("JSON:"):
            return json.loads(ln[5:])
    raise RuntimeError(f"RPC failed: out={out} err={err}")


def save_nav_state(st):
    OUT.mkdir(parents=True, exist_ok=True)
    STATE_FILE.write_text(json.dumps(st, ensure_ascii=False, indent=2), encoding="utf-8")


def load_nav_state():
    if STATE_FILE.exists():
        return json.loads(STATE_FILE.read_text(encoding="utf-8"))
    return {"pose_world": [0.0, 0.0, 0.0], "ref_pts": []}


def update_lidar_pose(st, lidar_hex, odom_delta=(0.0, 0.0, 0.0)):
    px, py, pyaw_deg = st["pose_world"]
    pyaw = math.radians(pyaw_deg)
    odx, ody, odyaw_deg = odom_delta
    c, s = math.cos(pyaw), math.sin(pyaw)
    pred_x = px + odx * c - ody * s
    pred_y = py + odx * s + ody * c
    pred_yaw = math.atan2(math.sin(pyaw + math.radians(odyaw_deg)), math.cos(pyaw + math.radians(odyaw_deg)))

    if not lidar_hex:
        st["pose_world"] = [round(pred_x, 4), round(pred_y, 4), round(math.degrees(pred_yaw), 2)]
        return {"pose_world": st["pose_world"], "lidar_pts": 0}

    angs, rngs = ln.parse_ydlidar_tmini_packets(bytes.fromhex(lidar_hex))
    pts = ln.scan_to_xy(angs, rngs)
    front_mask = (np.abs(angs) <= math.radians(26.0)) if len(angs) else np.zeros((0,), dtype=bool)
    front_clr = round(float(rngs[front_mask].min()), 3) if int(front_mask.sum()) > 0 else 9.9
    if not st.get("ref_pts") and len(pts) >= 40:
        st["ref_pts"] = [[round(float(p[0]), 4), round(float(p[1]), 4)] for p in pts]
        st["pose_world"] = [0.0, 0.0, 0.0]
        return {"pose_world": [0.0, 0.0, 0.0], "lidar_pts": len(pts), "front_clearance_m": front_clr, "icp": "ref_initialized"}

    ref = np.asarray(st["ref_pts"], dtype=float)
    x_icp, y_icp, yaw_icp, rmse, inl = ln.icp_2d_match(pts, ref, init_pose=(pred_x, pred_y, pred_yaw))
    if inl >= 0.45 and rmse <= 0.12:
        st["pose_world"] = [x_icp, y_icp, round(math.degrees(yaw_icp), 2)]
    else:
        st["pose_world"] = [round(pred_x, 4), round(pred_y, 4), round(math.degrees(pred_yaw), 2)]
    return {"pose_world": st["pose_world"], "lidar_pts": len(pts), "front_clearance_m": front_clr, "icp_rmse_m": rmse, "icp_inlier": inl}


def cmd_start(args):
    OUT.mkdir(parents=True, exist_ok=True)
    with mg.open_paramiko() as cl:
        if args.clear_stop:
            mg.run_remote_py(cl, "import os\ntry: os.remove('/tmp/dora_stop')\nexcept FileNotFoundError: pass\n")
        # Launch daemon detached on robot
        sts_b64 = __import__("base64").b64encode((SKILLS_ROOT / "nano-right-ground-grasp" / "robot" / "sts.py").read_bytes()).decode("ascii")
        b64_d = __import__("base64").b64encode(REMOTE_DAEMON_CODE.encode("utf-8")).decode("ascii")
        mg.run_remote_py(cl, f"""
import base64, socket, subprocess, sys, time
subprocess.run(['pkill', '-f', '/tmp/agent_ctrl_daemon.py'], capture_output=True)
time.sleep(0.2)
open('/tmp/sts.py', 'wb').write(base64.b64decode('{sts_b64}'))
open('/tmp/agent_ctrl_daemon.py', 'wb').write(base64.b64decode('{b64_d}'))
subprocess.Popen([sys.executable, '/tmp/agent_ctrl_daemon.py'], stdout=open('/tmp/agent_ctrl.log','w'), stderr=subprocess.STDOUT, start_new_session=True)
for _ in range(25):
    try:
        s = socket.create_connection(('127.0.0.1', 18771), timeout=0.3)
        s.close()
        break
    except Exception:
        time.sleep(0.2)
else:
    print('LOG:', open('/tmp/agent_ctrl.log').read())
print('LAUNCHED')
""")
        ping = rpc_robot(cl, {"op": "ping"})
        st_raw = rpc_robot(cl, {"op": "state", "with_lidar": True, "lidar_dur": 0.35})
    st = {"pose_world": [0.0, 0.0, 0.0], "ref_pts": []}
    import numpy as np  # noqa
    l_info = update_lidar_pose(st, st_raw.get("lidar_hex", ""))
    save_nav_state(st)
    print(json.dumps({"success": True, "ping": ping, "lidar": l_info, "gimbal": st_raw["gimbal"], "arm_a": st_raw["arm_a"], "arm_b": st_raw["arm_b"]}, ensure_ascii=False))


def cmd_look(args):
    with mg.open_paramiko() as cl:
        if args.pan is not None or args.tilt is not None:
            rpc_robot(cl, {"op": "set_gimbal", "pan": args.pan, "tilt": args.tilt})
        st_raw = rpc_robot(cl, {"op": "state", "with_lidar": True, "lidar_dur": 0.14})
    time.sleep(0.08)
    snap = fetch_camera_jpegs()
    OUT.mkdir(parents=True, exist_ok=True)
    h_path = OUT / "agent_head.jpg"
    w_path = OUT / "agent_rwrist.jpg"
    if snap.get("head_jpg"):
        h_path.write_bytes(snap["head_jpg"])
    if snap.get("rwrist_jpg"):
        w_path.write_bytes(snap["rwrist_jpg"])
    st = load_nav_state()
    l_info = update_lidar_pose(st, st_raw.get("lidar_hex", ""))
    save_nav_state(st)

    arm_a_pos5 = st_raw["arm_a"][:5]
    arm_a_xyz = [round(float(v), 4) for v in aik.get_arm_a().jaw({str(i + 1): int(arm_a_pos5[i]) for i in range(5)})]
    print(json.dumps({
        "success": True,
        "head_jpg": str(h_path),
        "rwrist_jpg": str(w_path),
        "lidar": l_info,
        "gimbal": st_raw["gimbal"],
        "arm_a_pos6": st_raw["arm_a"],
        "arm_a_rkin_xyz": arm_a_xyz,
        "arm_b_pos6": st_raw["arm_b"],
    }, ensure_ascii=False))


def cmd_drive(args):
    st = load_nav_state()
    px, py, pyaw_deg = st["pose_world"]
    if args.goto_x is not None or args.goto_y is not None or args.goto_yaw is not None:
        gx = px if args.goto_x is None else float(args.goto_x)
        gy = py if args.goto_y is None else float(args.goto_y)
        gyaw = pyaw_deg if args.goto_yaw is None else float(args.goto_yaw)
        wx_d, wy_d = gx - px, gy - py
        c, s = math.cos(math.radians(pyaw_deg)), math.sin(math.radians(pyaw_deg))
        dx_m = wx_d * c + wy_d * s
        dy_m = -wx_d * s + wy_d * c
        dyaw_rad = math.atan2(math.sin(math.radians(gyaw - pyaw_deg)), math.cos(math.radians(gyaw - pyaw_deg)))
    else:
        dx_m = float(args.dx or 0.0)
        dy_m = float(args.dy or 0.0)
        dyaw_rad = math.radians(float(args.dyaw or 0.0))

    with mg.open_paramiko() as cl:
        res = rpc_robot(cl, {"op": "drive_step", "dx_m": dx_m, "dy_m": dy_m, "dyaw_rad": dyaw_rad}, timeout=25.0)
    if res.get("aborted"):
        print(json.dumps({"success": False, "aborted": res["aborted"]}, ensure_ascii=False))
        return
    import numpy as np  # noqa
    l_info = update_lidar_pose(st, res.get("lidar_hex", ""), odom_delta=res.get("odom", (0, 0, 0)))
    save_nav_state(st)
    print(json.dumps({"success": True, "drive": {k: v for k, v in res.items() if k != "lidar_hex"}, "lidar": l_info}, ensure_ascii=False))


def cmd_arm(args):
    arm_side = args.arm.upper()
    with mg.open_paramiko() as cl:
        st_raw = rpc_robot(cl, {"op": "state", "with_lidar": False})
        cur6 = st_raw["arm_b"] if arm_side == "B" else st_raw["arm_a"]
        cur5 = cur6[:5]
        if args.pose:
            pose_map = {
                "obs": OBS_B if arm_side == "B" else OBS_A,
                "carry": CARRY_B if arm_side == "B" else CARRY_A,
                "track_fwd": TRACK_FWD_A,
                "track_near": TRACK_NEAR_A,
            }
            goal5 = pose_map[args.pose]
            wps = safe_lift_wps(cur5, goal5)
            res = rpc_robot(cl, {"op": "move_arm", "arm": arm_side, "wps": wps, "cruise_speed": args.speed, "contact_guard": False})
            print(json.dumps({"success": not res.get("aborted"), "arm": arm_side, "res": res}, ensure_ascii=False))
            return

        cur_a5 = arm_b_to_a_pose(cur5) if arm_side == "B" else cur5
        cur_xyz = [float(v) for v in aik.get_arm_a().jaw({str(i + 1): int(cur_a5[i]) for i in range(5)})]
        tx = (cur_xyz[0] + float(args.dx or 0.0)) if args.x is None else float(args.x)
        ty = (cur_xyz[1] + float(args.dy or 0.0)) if args.y is None else float(args.y)
        tz = (cur_xyz[2] + float(args.dz or 0.0)) if args.z is None else float(args.z)
        pitch = float(args.pitch if args.pitch is not None else -68.0)

        dist3 = math.sqrt((tx - cur_xyz[0]) ** 2 + (ty - cur_xyz[1]) ** 2 + (tz - cur_xyz[2]) ** 2)
        n_steps = max(1, int(math.ceil(dist3 / 0.025)))
        wps, worst_err, seed = [], 0.0, list(cur5)
        for k in range(1, n_steps + 1):
            frac = k / float(n_steps)
            px = cur_xyz[0] + (tx - cur_xyz[0]) * frac
            py = cur_xyz[1] + (ty - cur_xyz[1]) * frac
            pz = cur_xyz[2] + (tz - cur_xyz[2]) * frac
            wp, p_err, _ = solve_arm_ik([px, py, pz], pitch_deg=pitch, j5_ticks=cur_a5[4], seed_pos5=seed, arm_side=arm_side)
            wps.append(wp)
            seed = wp
            worst_err = max(worst_err, float(p_err))
        if worst_err > 12.0:
            print(json.dumps({"success": False, "error": "ik_err_too_large", "ik_err_mm": round(worst_err, 2)}, ensure_ascii=False))
            return
        use_guard = (tz < -0.10 and tz < cur_xyz[2] - 0.015)
        res = rpc_robot(cl, {"op": "move_arm", "arm": arm_side, "wps": wps, "cruise_speed": args.speed, "contact_guard": use_guard, "thresh": args.thresh})
        print(json.dumps({"success": not res.get("aborted"), "arm": arm_side, "target_rkin_xyz": [round(tx, 4), round(ty, 4), round(tz, 4)], "ik_err_mm": round(worst_err, 2), "res": res}, ensure_ascii=False))


def cmd_grip(args):
    arm_side = args.arm.upper()
    default_open = GRIP_OPEN_B if arm_side == "B" else 2015
    default_close = GRIP_CLOSE_B if arm_side == "B" else 980
    goal = int(args.goal if args.goal is not None else (default_open if args.action == "open" else default_close))
    with mg.open_paramiko() as cl:
        res = rpc_robot(cl, {"op": "grip", "arm": arm_side, "action": args.action, "goal": goal, "load_thresh": args.load_thresh, "squeeze": args.squeeze})
    print(json.dumps({"success": True, "arm": arm_side, "res": res}, ensure_ascii=False))


def cmd_stop(_args):
    with mg.open_paramiko() as cl:
        res = rpc_robot(cl, {"op": "stop"}, timeout=20.0)
    print(json.dumps({"success": True, "res": res}, ensure_ascii=False))


def main():
    p = argparse.ArgumentParser(description="Agent-Guided LiDAR+Visual Control CLI")
    sp = p.add_subparsers(dest="cmd", required=True)
    p_s = sp.add_parser("start"); p_s.add_argument("--clear-stop", action="store_true")
    p_l = sp.add_parser("look"); p_l.add_argument("--pan", type=int); p_l.add_argument("--tilt", type=int)
    p_d = sp.add_parser("drive")
    p_d.add_argument("--dx", type=float); p_d.add_argument("--dy", type=float); p_d.add_argument("--dyaw", type=float)
    p_d.add_argument("--goto-x", type=float); p_d.add_argument("--goto-y", type=float); p_d.add_argument("--goto-yaw", type=float)
    p_a = sp.add_parser("arm")
    p_a.add_argument("--arm", default="A", choices=["A", "B", "a", "b"])
    p_a.add_argument("--pose", choices=["obs", "carry", "track_fwd", "track_near"])
    p_a.add_argument("--x", type=float); p_a.add_argument("--y", type=float); p_a.add_argument("--z", type=float)
    p_a.add_argument("--dx", type=float); p_a.add_argument("--dy", type=float); p_a.add_argument("--dz", type=float)
    p_a.add_argument("--pitch", type=float); p_a.add_argument("--speed", type=int, default=175); p_a.add_argument("--thresh", type=int, default=215)
    p_g = sp.add_parser("grip")
    p_g.add_argument("--arm", default="A", choices=["A", "B", "a", "b"])
    p_g.add_argument("--action", required=True, choices=["open", "close"])
    p_g.add_argument("--goal", type=int); p_g.add_argument("--load-thresh", type=int, default=52); p_g.add_argument("--squeeze", type=int, default=32)
    sp.add_parser("stop")

    args = p.parse_args()
    {"start": cmd_start, "look": cmd_look, "drive": cmd_drive, "arm": cmd_arm, "grip": cmd_grip, "stop": cmd_stop}[args.cmd](args)


if __name__ == "__main__":
    main()
