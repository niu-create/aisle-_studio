#!/usr/bin/env python3
"""tidy_sort.py: Upgraded 4-Item -> 2-Receptacle Autonomous Mobile Sorting Controller
for Adora Nano (TidyBot++ Inspired Pipeline: Async Dual-Bus Vision + Heading-First Base + 12 Hz Polar Visual Servo Arm).

Sorting Rules:
  1) `white_paper`  (白色纸团)   -> `black_trash_bin` (黑色垃圾桶: throw/drop from high +37 cm clear arc)
  2) `water_bottle` (矿泉水瓶)   -> `black_trash_bin` (黑色垃圾桶: J5 cylinder-axis roll grasp + high +37 cm drop)
  3) `black_block`  (黑色方块)   -> `blue_basket`     (浅蓝篮筐:   drop into inner basket tray)
  4) `paper_cup`    (印花纸杯)   -> `blue_basket`     (浅蓝篮筐:   upright rim-wall grasp + gentle vertical place)
"""
import argparse
import base64
import json
import math
import os
import sys
import time
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
SKILL = HERE.parent
OUT = SKILL / "output"
EPISODES_DIR = OUT / "episodes"
SKILLS_ROOT = SKILL.parent

if Path(r"D:\nano控制\NanoPad\lib").exists():
    sys.path.insert(0, r"D:\nano控制\NanoPad\lib")
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(SKILLS_ROOT / "nano-mobile-grasp" / "scripts"))
sys.path.insert(0, str(SKILLS_ROOT / "nano-right-ground-grasp" / "robot"))
sys.path.insert(0, str(SKILLS_ROOT / "nano-right-ground-grasp" / "scripts"))

import analytical_ik as aik  # noqa: E402
import mobile_grasp as mg  # noqa: E402
import multi_cam_locator as mcl  # noqa: E402
import tidy_perception as tp  # noqa: E402

OBS_A = [2038, 965, 3118, 2644, 2093]
CARRY_A = [2038, 980, 3098, 2560, 2093]
CARRY_CUP_A = [2038, 1280, 2860, 2260, 2093]  # keeps paper cup upright (~-75 deg jaw pitch) during transport!
TRACK_FWD_A = [2038, 965, 3118, 2335, 2093]   # forward wrist stereo view (0.36..0.95 m ahead)
TRACK_NEAR_A = [2038, 965, 3118, 2480, 2093]  # near wrist stereo view (0.27..0.55 m ahead)
TRACK_LEFT_CAL_A = [2580, 965, 3118, 2440, 2093]  # Right Arm A turned left to calibrate Left Arm B workspace!

# Left Arm B calibration (`left_arm_calib.json`): same joint directions as A, offset [-118, +186, -48, +65, -29]
OFFSET_B_MINUS_A = [-118, 186, -48, 65, -29]
ARM_B_LIMITS = [(1169, 3028), (900, 3200), (798, 3150), (873, 3166), (727, 3344)]
OBS_B = [1920, 1151, 3070, 2709, 2064]
CARRY_B = [1920, 1166, 3050, 2625, 2064]
GRIP_OPEN_B = 2740
GRIP_CLOSE_B = 2045

# Dual-arm turret pivots in chassis base_link (+X forward, +Y left, Z=0 floor)
TURRET_A_CHASSIS_XY = (0.1111, -0.2300)
TURRET_B_CHASSIS_XY = (0.1111, 0.2300)

# Chassis docking sweet spots in Arm A (-0.224 m) and Arm B (+0.224 m) straight-forward corridors
ITEM_DOCK_X = 0.292
ITEM_DOCK_X_BY_KIND = {
    "blue_cloth": 0.304,
    "paper_cup": 0.296,
    "water_bottle": 0.286,
    "black_block": 0.284,
    "white_paper": 0.284,
}
ITEM_DOCK_Y = -0.224
ITEM_DOCK_Y_B = 0.224
ITEM_DOCK_TOL_X = 0.022
ITEM_DOCK_TOL_Y = 0.022

ITEM_ARM_SIDE = {
    "black_block": "B",
}
ACTIVE_SORT_KINDS = {"blue_cloth", "black_block", "water_bottle", "paper_cup"}

RECEPTACLE_STANDOFF = {
    "black_trash_bin": (0.365, -0.225),
    "blue_basket": (0.345, -0.225),
}

# Fixed right-side receptacle priors in startup world frame (+X front, -Y right); refined live upon visual detection!
INITIAL_RECEPTACLE_PRIORS_WORLD = {
    "black_trash_bin": [0.14, -0.56],
    "blue_basket": [-0.24, -0.56],
}

# Item-specific grasp & gripper profiles (calibrated against real SO-101 Arm A limits & episode telemetry)
ITEM_GRASP_PROFILES = {
    "blue_cloth": {
        "grip_open": 2025,   # wide 7.2 cm opening straddles rolled blue microfiber cloth cleanly!
        "grip_close": 980,
        "load_thresh": 52,
        "squeeze": 34,
        "torque_cap": 390,
        "z_hover": -0.058,
        "z_grasp": -0.179,   # 0.5 cm shallower than -0.184 as requested
        "pitch_deg": -68.0,
        "rad_trim_m": 0.108,
        "elevated_box": True,
    },
    "white_paper": {
        "grip_open": 1820,
        "grip_close": 1002,
        "load_thresh": 42,
        "squeeze": 26,
        "torque_cap": 320,
        "z_hover": -0.120,
        "z_grasp": -0.241,
        "pitch_deg": -66.0,
        "rad_trim_m": 0.064,
    },
    "water_bottle": {
        "grip_open": 2025,   # wide 7.2 cm jaw opening straddles 5.8 cm PET bottle waist cleanly!
        "grip_close": 975,
        "load_thresh": 80,
        "squeeze": 44,
        "torque_cap": 460,
        "z_hover": -0.116,
        "z_grasp": -0.235,
        "pitch_deg": -66.0,
        "rad_trim_m": 0.062,
    },
    "black_block": {
        "grip_open": 1800,
        "grip_close": 985,
        "load_thresh": 64,
        "squeeze": 38,
        "torque_cap": 390,
        "z_hover": -0.120,
        "z_grasp": -0.244,
        "pitch_deg": -66.0,
        "rad_trim_m": 0.065,
    },
    "paper_cup": {
        "grip_open": 2015,   # left fixed jaw inside cup center, right moving jaw outside right cup wall!
        "grip_close": 1008,
        "load_thresh": 36,
        "squeeze": 20,
        "torque_cap": 285,
        "z_hover": -0.082,
        "z_grasp": -0.174,   # ~4.8 cm down along 8.5 cm upright cup wall (never touches floor!)
        "pitch_deg": -72.0,
        "rad_trim_m": 0.062,
    },
}


def wrap_angle(rad):
    return math.atan2(math.sin(float(rad)), math.cos(float(rad)))


def emit_and_exit(obj, code=0):
    print(json.dumps(obj, ensure_ascii=False))
    sys.exit(code)


def save_hub_snapshots(hub, tag, fresh=True):
    OUT.mkdir(parents=True, exist_ok=True)
    snap = hub.snapshot(fresh=fresh, max_wait=1.30, min_advance=(3 if fresh else 1))
    stamp = time.strftime("%Y%m%d-%H%M%S")
    paths = {}
    for k in ("head", "rwrist"):
        jpg = snap.get(f"{k}_jpg")
        if jpg:
            p = OUT / f"{stamp}-{tag}-{k}.jpg"
            p.write_bytes(jpg)
            paths[k] = str(p)
        else:
            paths[k] = "unavailable"
    return paths, snap


def write_episode_feedback(payload):
    EPISODES_DIR.mkdir(parents=True, exist_ok=True)
    stamp = time.strftime("%Y%m%d-%H%M%S")
    ep_id = f"tidy-ep-{stamp}"
    fb = {
        "contract_version": "2.0.0",
        "skill": "nano-clean-trash",
        "skill_name_cn": "四物分类整理",
        "episode_id": ep_id,
        "timestamp": time.strftime("%Y-%m-%dT%H:%M:%S+08:00"),
        **payload,
    }
    p = EPISODES_DIR / f"{ep_id}-feedback.json"
    p.write_text(json.dumps(fb, ensure_ascii=False, indent=2), encoding="utf-8")
    return str(p)


# ---------------------------------------------------------------------------
# 1. Persistent Dual-Bus + Continuous 15 Hz Arm Servo SSH Daemon
# ---------------------------------------------------------------------------
class TidySortSession:
    """Persistent SSH hardware daemon on `192.168.1.109` keeping `PORT_BASE` (wheels 7,8,9 + gimbal 10,11)
    and `PORT_A` (Right Arm 1..6) open while passively monitoring `PORT_B` (Left Arm 1..6 safely torque-off).

    Key upgrades:
      - `servo_arm_tick`: non-blocking ~18 ms real-time joint goal streaming (`ACC=6`, coordinated per-joint speed,
        and live `J2/J3/J4` floor-contact load guard) enabling continuous slow 12-15 Hz visual servoing!
      - Proper STS3215 torque-enable sequence (`GOAL_POS = cur` -> `TORQUE_ENABLE = 1` -> `GOAL_POS = target`).
      - Smooth heading-first chassis rotation & forward pursuit with wheel zero-torque interlocks before arm motion.
    """

    def __init__(self, cl):
        sts_src = (SKILLS_ROOT / "nano-right-ground-grasp" / "robot" / "sts.py").read_text(encoding="utf-8")
        daemon_py = f"""
import fcntl, json, math, os, pathlib, select, sys, time
d = pathlib.Path({mg.RDIR!r}); d.mkdir(parents=True, exist_ok=True)
s = d / "sts.py"
if not s.exists():
    s.write_text({sts_src!r}, encoding="utf-8")
sys.path.insert(0, str(d))
import sts

WHEEL_IDS = (7, 8, 9)
ANGLES = {{7: 300.0, 8: 180.0, 9: 60.0}}
LIN_SCALE = 13350.0
ANG_SCALE = 1660.0
# Torque caps + servo PID are EXACTLY the profile that ran cleanly yesterday (J2/J3 P=48,D=52; J4 P=32,D=32).
# Do NOT write servo EEPROM PID from this daemon.
ARM_CAPS = [700, 620, 520, 500, 500, 380]
IDS = [1, 2, 3, 4, 5]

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
    return {{
        sid: (-math.sin(math.radians(ANGLES[sid])) * vx + math.cos(math.radians(ANGLES[sid])) * vy) * LIN_SCALE + wz * ANG_SCALE
        for sid in WHEEL_IDS
    }}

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
    if b_base is None:
        return True
    for sid in WHEEL_IDS:
        try: retry(b_base.w2, sid, 46, 0)
        except Exception: pass
    time.sleep(0.045)
    for sid in WHEEL_IDS:
        try: retry(b_base.w1, sid, 40, 0)
        except Exception: pass
    ok = True
    for sid in WHEEL_IDS:
        try:
            if retry(b_base.r1, sid, 40) != 0:
                ok = False
        except Exception:
            ok = False
    return ok

def read_pos6(b_arm):
    return [retry(b_arm.r2, i, sts.PRESENT_POS) for i in range(1, 7)]

def read_loads_234(b_arm):
    return [sts.signed(retry(b_arm.r2, i, sts.PRESENT_LOAD), 10) for i in (2, 3, 4)]

def arm_enable_6(b_arm, grip_cap=380):
    # Same enable sequence as yesterday's clean_trash daemon: ACC=6, GOAL_SPEED=230, hold current pose BEFORE torque-on.
    pos0 = read_pos6(b_arm)
    for idx, (i, c) in enumerate(zip(IDS, ARM_CAPS[:5])):
        retry(b_arm.w1, i, sts.ACC, 6)
        retry(b_arm.w2, i, sts.GOAL_SPEED, 230)
        retry(b_arm.w2, i, sts.TORQUE_LIMIT, c)
        if retry(b_arm.r1, i, sts.TORQUE_ENABLE) != 1:
            retry(b_arm.w2, i, sts.GOAL_POS, pos0[idx])
            retry(b_arm.w1, i, sts.TORQUE_ENABLE, 1)
    retry(b_arm.w1, 6, sts.ACC, 20)
    retry(b_arm.w2, 6, sts.GOAL_SPEED, 520)
    retry(b_arm.w2, 6, sts.TORQUE_LIMIT, int(grip_cap))
    if retry(b_arm.r1, 6, sts.TORQUE_ENABLE) != 1:
        retry(b_arm.w2, 6, sts.GOAL_POS, pos0[5])
        retry(b_arm.w1, 6, sts.TORQUE_ENABLE, 1)
    return pos0

def safe_lift_wps(cur5, goal5):
    # 3-stage smooth fold (lift with wrist frozen -> align J1/J4/J5 in the air -> short J2/J3 settle)
    c = [int(v) for v in cur5[:5]]
    g = [int(v) for v in goal5[:5]]
    folded_goal = (g[1] < 1400 and g[2] > 2750)
    if not folded_goal:
        return [g]
    hi_j2 = g[1] + 380
    hi_j3 = g[2] - 330
    wps = []
    if c[1] > hi_j2 + 60 or c[2] < hi_j3 - 60:
        wps.append([c[0], hi_j2 if c[1] > hi_j2 else c[1], hi_j3 if c[2] < hi_j3 else c[2], c[3], c[4]])
    base = wps[-1] if wps else c
    if max(abs(base[0] - g[0]), abs(base[3] - g[3]), abs(base[4] - g[4])) > 25:
        wps.append([g[0], base[1], base[2], g[3], g[4]])
    wps.append(g)
    return wps

def soft_release(bus, ids=(1, 2, 3, 4, 5)):
    # ramp holding torque down before switching it off -> arm eases onto its rest instead of clunking
    for cap in (380, 220, 110):
        for i in ids:
            try: retry(bus.w2, i, sts.TORQUE_LIMIT, cap)
            except Exception: pass
        time.sleep(0.12)
    for i in ids:
        try: retry(bus.w1, i, sts.TORQUE_ENABLE, 0)
        except Exception: pass

def move_smooth(bus, wps, cruise_speed=None, acc=6, tol=24, vel_tol=3, max_wait=4.5, contact_guard=False, thresh=170):
    # Faithful port of yesterday's proven `move_wait` (clean_trash.py): ACC=6, hardware-interpolated per-joint
    # GOAL_SPEED scaled by delta (min 42 so no stick-slip crawl), fly-by through intermediate waypoints.
    contact_stopped = False
    arrived = True
    err = 0
    vel = 0
    base_spd = int(cruise_speed) if cruise_speed else (165 if contact_guard else 235)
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
        wait_lim = max(float(max_wait), (max_d / float(max(base_spd, 55))) + 1.8)
        prev_p = list(pos)
        settled = 0
        still_cnt = 0
        while time.monotonic() - t0 < wait_lim:
            time.sleep(0.028)
            cur = [retry(bus.r2, i, sts.PRESENT_POS) for i in IDS]
            if os.path.exists("/tmp/dora_stop"):
                for i, v in zip(IDS, cur):
                    retry(bus.w2, i, sts.GOAL_POS, v)
                return {{"pos": read_pos6(bus), "arrived": False, "err_ticks": 999, "vel_ticks": 0, "contact_stopped": False, "aborted": "dora_stop_latched"}}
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
        arrived = (err <= 42) or contact_stopped
        if contact_stopped:
            break
    return {{"pos": read_pos6(bus), "arrived": arrived, "err_ticks": err, "vel_ticks": vel, "contact_stopped": contact_stopped}}

lock_b = open("/tmp/dora-control-base.lock", "w")
lock_a = open("/tmp/dora-control-arma.lock", "w")
fcntl.flock(lock_b, fcntl.LOCK_EX | fcntl.LOCK_NB)
fcntl.flock(lock_a, fcntl.LOCK_EX | fcntl.LOCK_NB)

b_base = sts.Bus({mg.PORT_BASE!r}).__enter__()
b_arm = sts.Bus({mg.PORT_A!r}).__enter__()
b_left = None
arm_b_init = None
for cand_b in ({mg.PORT_B!r}, "/dev/serial/by-id/usb-1a86_USB_Single_Serial_5B79018536-if00", "/dev/serial/by-id/usb-1a86_USB_Single_Serial_5B79015346-if00"):
    if os.path.exists(cand_b):
        try:
            b_left = sts.Bus(cand_b).__enter__()
            for sid_b in range(1, 7):
                try: retry(b_left.w1, sid_b, sts.TORQUE_ENABLE, 0)
                except Exception: pass
            arm_b_init = [retry(b_left.r2, i, 56) for i in range(1, 7)]
            break
        except Exception:
            b_left = None

try:
    for sid in WHEEL_IDS:
        if retry(b_base.r1, sid, 33) != 1:
            retry(b_base.w1, sid, 40, 0)
            retry(b_base.w1, sid, 33, 1)
    stop_wheels(b_base)
    volt0 = min(retry(b_base.r1, sid, 62) for sid in WHEEL_IDS) / 10.0
    g0 = [retry(b_base.r2, 10, 56), retry(b_base.r2, 11, 56)]
    a0 = read_pos6(b_arm)
    print("RPC:" + json.dumps({{"ready": True, "battery_v": volt0, "gimbal": g0, "arm_pos6": a0, "arm_b_pos6": arm_b_init}}), flush=True)

    stdin_buf = bytearray()
    stdin_eof = False
    while not stdin_eof:
        while b"\\n" not in stdin_buf:
            rdy, _, _ = select.select([0], [], [], 0.45)
            if rdy:
                chunk = os.read(0, 8192)
                if not chunk:
                    stdin_eof = True
                    break
                stdin_buf.extend(chunk)
        if stdin_eof and b"\\n" not in stdin_buf:
            break
        nl_idx = stdin_buf.find(b"\\n")
        line = bytes(stdin_buf[:nl_idx]).decode("utf-8", errors="replace").strip()
        del stdin_buf[:nl_idx + 1]
        if not line:
            continue
        cmd = json.loads(line)
        op = cmd.get("op")
        if os.path.exists("/tmp/dora_stop") and op not in ("shutdown",):
            stop_wheels(b_base)
            print("RPC:" + json.dumps({{"aborted": "dora_stop_latched"}}), flush=True)
            continue

        if op == "set_gaze_and_arm":
            stop_wheels(b_base)
            cur10 = retry(b_base.r2, 10, 56)
            cur11 = retry(b_base.r2, 11, 56)
            goal10 = max(1760, min(2350, int(cmd.get("pan", cur10))))
            goal11 = max(2070, min(2395, int(cmd.get("tilt", cur11))))
            for sid, cur_v in ((10, cur10), (11, cur11)):
                retry(b_base.w1, sid, sts.ACC, 10)
                retry(b_base.w2, sid, sts.GOAL_SPEED, 320)
                if retry(b_base.r1, sid, sts.TORQUE_ENABLE) != 1:
                    retry(b_base.w2, sid, sts.GOAL_POS, cur_v)
                    retry(b_base.w1, sid, sts.TORQUE_ENABLE, 1)
            time.sleep(0.030)
            retry(b_base.w2, 10, sts.GOAL_POS, goal10)
            retry(b_base.w2, 11, sts.GOAL_POS, goal11)

            pose_a = cmd.get("pose_a")
            pose_b = cmd.get("pose_b")
            hold_grip = bool(cmd.get("hold_grip", False))
            if pose_a is not None:
                cur_a = arm_enable_6(b_arm)[:5]
                wps = safe_lift_wps(cur_a, pose_a) if cmd.get("safe_lift", True) else [pose_a]
                move_smooth(b_arm, wps, cruise_speed=int(cmd.get("arm_speed", 210)), acc=6, tol=22)
            if pose_b is not None and b_left is not None:
                cur_b = arm_enable_6(b_left)[:5]
                wps_b = safe_lift_wps(cur_b, pose_b) if cmd.get("safe_lift", True) else [pose_b]
                move_smooth(b_left, wps_b, cruise_speed=int(cmd.get("arm_speed", 210)), acc=6, tol=22)

            # Wait for gimbal to settle within 14 ticks
            t0 = time.monotonic()
            prev10, prev11 = cur10, cur11
            while time.monotonic() - t0 < 1.8:
                time.sleep(0.032)
                p10 = retry(b_base.r2, 10, 56)
                p11 = retry(b_base.r2, 11, 56)
                if abs(p10 - goal10) <= 16 and abs(p11 - goal11) <= 16 and abs(p10 - prev10) <= 3 and abs(p11 - prev11) <= 3:
                    break
                prev10, prev11 = p10, p11
            time.sleep(float(cmd.get("settle_s", 0.14)))
            p10 = retry(b_base.r2, 10, 56)
            p11 = retry(b_base.r2, 11, 56)
            if cmd.get("release_gimbal", True):
                retry(b_base.w1, 10, sts.TORQUE_ENABLE, 0)
                retry(b_base.w1, 11, sts.TORQUE_ENABLE, 0)
            if not cmd.get("keep_arm_torque", True) and not hold_grip:
                for i in IDS:
                    try: retry(b_arm.w1, i, sts.TORQUE_ENABLE, 0)
                    except Exception: pass
            a_now = read_pos6(b_arm)
            print("RPC:" + json.dumps({{"gimbal": [p10, p11], "arm_pos5": a_now[:5], "arm_pos6": a_now}}), flush=True)

        elif op == "drive_step":
            dx = float(cmd.get("dx_m", 0.0))
            dy = float(cmd.get("dy_m", 0.0))
            dyaw = float(cmd.get("dyaw_rad", 0.0))
            L = math.hypot(dx, dy)
            if L < 0.004 and abs(dyaw) < math.radians(1.3):
                print("RPC:" + json.dumps({{"moved": False, "odom": [0.0, 0.0, 0.0], "stop_confirmed": True}}), flush=True)
                continue
            volt = min(retry(b_base.r1, sid, 62) for sid in WHEEL_IDS) / 10.0
            max_tmp = max(retry(b_base.r1, sid, 63) for sid in WHEEL_IDS)
            if volt < 10.5 or max_tmp >= 54:
                stop_wheels(b_base)
                print("RPC:" + json.dumps({{"aborted": f"power_or_temp_v{{volt}}_t{{max_tmp}}"}}), flush=True)
                continue

            if abs(dyaw) >= math.radians(1.5) and L < 0.006:
                # Pure in-place chassis rotation (heading-first Stage 1!)
                max_wz = 0.44 if abs(dyaw) >= math.radians(24.0) else 0.22
                wz_cmd = math.copysign(min(max_wz, max(0.09, abs(dyaw) * 0.78)), dyaw)
                vx_cmd, vy_cmd = 0.0, 0.0
                target_rot = abs(dyaw)
                tmax = min(20.0, target_rot / abs(wz_cmd) * 1.65 + 1.0)
                mode_kind = "rotate"
            else:
                # Forward pursuit with proportional heading hold (`wz_hold`)!
                spd = 0.032 if L < 0.085 else (0.058 if L < 0.28 else 0.098)
                vx_cmd = spd * (dx / max(L, 1e-6))
                vy_cmd = spd * (dy / max(L, 1e-6))
                wz_cmd = max(-0.18, min(0.18, dyaw * 0.55))
                target_rot = 0.0
                tmax = min(9.5, (L / spd) * 1.65 + 1.0)
                mode_kind = "translate"

            rates = wheel_rates(vx_cmd, vy_cmd, wz_cmd)
            ox = oy = oyaw = 0.0
            why = "goal_reached"
            try:
                for sid in WHEEL_IDS: retry(b_base.w2, sid, 46, 0)
                for sid in WHEEL_IDS: retry(b_base.w1, sid, 40, 1)
                for sid in WHEEL_IDS: retry(b_base.w2, sid, 46, enc_speed(rates[sid]))
                t0 = last = time.monotonic()
                while True:
                    time.sleep(0.040)
                    now = time.monotonic()
                    dt = now - last
                    last = now
                    if os.path.exists("/tmp/dora_stop"):
                        why = "dora_stop"
                        break
                    sp = {{sid: dec_speed(retry(b_base.r2, sid, 58)) for sid in WHEEL_IDS}}
                    fx, fy, fw = body_vel(sp)
                    ox += fx * dt; oy += fy * dt; oyaw += fw * dt
                    if mode_kind == "rotate" and abs(oyaw) >= target_rot - 0.010:
                        break
                    if mode_kind == "translate" and math.hypot(ox, oy) >= L - 0.003:
                        break
                    if now - t0 >= tmax:
                        why = "step_timeout"
                        break
            finally:
                stop_ok = stop_wheels(b_base)
            time.sleep(0.12)
            print("RPC:" + json.dumps({{
                "moved": True, "mode": mode_kind, "why": why,
                "cmd": [round(dx, 4), round(dy, 4), round(math.degrees(dyaw), 2)],
                "odom": [round(ox, 4), round(oy, 4), round(math.degrees(oyaw), 2)],
                "stop_confirmed": stop_ok,
            }}), flush=True)

        elif op == "arm_prepare":
            stop_ok = stop_wheels(b_base)
            bus = b_left if (cmd.get("arm", "A") == "B" and b_left is not None) else b_arm
            pos6 = arm_enable_6(bus, grip_cap=int(cmd.get("grip_cap", 380)))
            g_open = cmd.get("grip_open")
            if g_open is not None:
                g_open = int(g_open)
                retry(bus.w2, 6, sts.GOAL_POS, g_open)
                t0 = time.monotonic()
                prev6 = pos6[5]
                while time.monotonic() - t0 < 1.5:
                    time.sleep(0.030)
                    p6 = retry(bus.r2, 6, sts.PRESENT_POS)
                    if abs(p6 - g_open) <= 35 and abs(p6 - prev6) <= 3:
                        break
                    prev6 = p6
                pos6 = read_pos6(bus)
            lds = read_loads_234(bus)
            print("RPC:" + json.dumps({{"wheels_stopped": stop_ok, "pos": pos6, "loads_234": lds}}), flush=True)

        elif op == "servo_arm_tick":
            # Non-blocking 15 Hz continuous slow arm streaming tick (~18 ms round-trip)
            goal5 = [int(v) for v in cmd["goal5"]]
            max_spd = int(cmd.get("max_speed", 130))
            acc = int(cmd.get("acc", 6))
            cur5 = [retry(b_arm.r2, i, sts.PRESENT_POS) for i in IDS]
            lds = read_loads_234(b_arm)
            base_ld = cmd.get("base_loads")
            thresh = int(cmd.get("contact_thresh", 175))
            if base_ld is not None and max(abs(c - int(b)) for c, b in zip(lds, base_ld)) > thresh:
                for i, v in zip(IDS, cur5):
                    retry(b_arm.w2, i, sts.GOAL_POS, v)
                print("RPC:" + json.dumps({{"pos5": cur5, "err_ticks": 0, "loads_234": lds, "contact_stopped": True}}), flush=True)
                continue
            deltas = [abs(g - c) for g, c in zip(goal5, cur5)]
            max_d = max(deltas) if deltas else 0
            if max_d >= 2:
                for idx, i in enumerate(IDS):
                    spd_i = max(34, min(max_spd, int(round(max_spd * deltas[idx] / max(max_d, 1)))))
                    retry(b_arm.w1, i, sts.ACC, acc)
                    retry(b_arm.w2, i, sts.GOAL_SPEED, spd_i)
                    retry(b_arm.w2, i, sts.GOAL_POS, goal5[idx])
            print("RPC:" + json.dumps({{"pos5": cur5, "err_ticks": max_d, "loads_234": lds, "contact_stopped": False}}), flush=True)

        elif op == "move_smooth":
            stop_wheels(b_base)
            bus = b_left if (cmd.get("arm", "A") == "B" and b_left is not None) else b_arm
            if cmd.get("ensure_enabled", True):
                arm_enable_6(bus, grip_cap=int(cmd.get("grip_cap", 380)))
            res = move_smooth(
                bus, cmd["wps"],
                cruise_speed=(int(cmd["cruise_speed"]) if cmd.get("cruise_speed") else None),
                acc=6,
                tol=int(cmd.get("tol", 24)),
                vel_tol=int(cmd.get("vel_tol", 3)),
                max_wait=float(cmd.get("max_wait", 4.5)),
                contact_guard=bool(cmd.get("contact_guard", False)),
                thresh=int(cmd.get("thresh", 170)),
            )
            print("RPC:" + json.dumps(res), flush=True)

        elif op == "grip_close":
            stop_wheels(b_base)
            bus = b_left if (cmd.get("arm", "A") == "B" and b_left is not None) else b_arm
            g_goal = int(cmd["goal"])
            load_thresh = int(cmd.get("load_thresh", 55))
            squeeze = int(cmd.get("squeeze", 32))
            torque_cap = int(cmd.get("torque_cap", 380))
            step_sz = int(cmd.get("step_sz", 26))
            retry(bus.w2, 6, sts.TORQUE_LIMIT, torque_cap)
            g_cur = retry(bus.r2, 6, sts.PRESENT_POS)
            p6_prev = g_cur
            stall = 0
            p6 = g_cur
            ld6 = 0
            for _ in range(56):
                step = max(-step_sz, min(step_sz, g_goal - g_cur))
                g_cur += step
                retry(bus.w2, 6, sts.GOAL_POS, g_cur)
                time.sleep(0.036)
                p6 = retry(bus.r2, 6, sts.PRESENT_POS)
                ld6 = sts.signed(retry(bus.r2, 6, sts.PRESENT_LOAD), 10)
                v6 = abs(p6 - p6_prev)
                p6_prev = p6
                if v6 <= 2 and ((abs(p6 - g_cur) >= 16 and abs(ld6) >= load_thresh) or abs(p6 - g_goal) <= 12):
                    stall += 1
                else:
                    stall = 0
                if stall >= 3:
                    break
            hold_target = max(g_goal, p6 - squeeze)
            retry(bus.w2, 6, sts.GOAL_POS, hold_target)
            time.sleep(0.08)
            p6 = retry(bus.r2, 6, sts.PRESENT_POS)
            ld6 = sts.signed(retry(bus.r2, 6, sts.PRESENT_LOAD), 10)
            stalled = bool(stall >= 3 or (p6 >= g_goal + 18 and abs(ld6) >= int(0.7 * load_thresh)))
            print("RPC:" + json.dumps({{"pos": read_pos6(bus), "grip": {{"stalled": stalled, "pos": p6, "load": ld6, "hold_target": hold_target}}}}), flush=True)

        elif op == "grip_open":
            stop_wheels(b_base)
            bus = b_left if (cmd.get("arm", "A") == "B" and b_left is not None) else b_arm
            g_open = int(cmd.get("goal", 1850))
            retry(bus.w2, 6, sts.TORQUE_LIMIT, 380)
            retry(bus.w2, 6, sts.GOAL_POS, g_open)
            prev6 = retry(bus.r2, 6, sts.PRESENT_POS)
            t0 = time.monotonic()
            p6 = prev6
            while time.monotonic() - t0 < 1.8:
                time.sleep(0.032)
                p6 = retry(bus.r2, 6, sts.PRESENT_POS)
                if abs(p6 - g_open) <= 38 and abs(p6 - prev6) <= 3:
                    break
                prev6 = p6
            ld6 = sts.signed(retry(bus.r2, 6, sts.PRESENT_LOAD), 10)
            print("RPC:" + json.dumps({{"pos": read_pos6(bus), "grip": {{"opened": abs(p6 - g_open) <= 45, "pos": p6, "load": ld6}}}}), flush=True)

        elif op == "shutdown":
            stop_ok = stop_wheels(b_base)
            for sid in (10, 11):
                try: retry(b_base.w1, sid, 40, 0)
                except Exception: pass
            if cmd.get("park_obs_a", True):
                arm_enable_6(b_arm)
                cur_a = [retry(b_arm.r2, i, sts.PRESENT_POS) for i in IDS]
                if max(abs(a - b) for a, b in zip(cur_a, {OBS_A!r})) > 24:
                    move_smooth(b_arm, safe_lift_wps(cur_a, {OBS_A!r}), cruise_speed=150, acc=6, tol=24)
            soft_release(b_arm, ids=(1, 2, 3, 4, 5, 6))
            if b_left is not None:
                if cmd.get("park_obs_a", True):
                    cur_b = [retry(b_left.r2, i, sts.PRESENT_POS) for i in IDS]
                    if max(abs(a - b) for a, b in zip(cur_b, {OBS_B!r})) > 24:
                        arm_enable_6(b_left)
                        move_smooth(b_left, safe_lift_wps(cur_b, {OBS_B!r}), cruise_speed=150, acc=6, tol=24)
                soft_release(b_left, ids=(1, 2, 3, 4, 5, 6))
            gim_end = [retry(b_base.r2, 10, 56), retry(b_base.r2, 11, 56)]
            arm_end = read_pos6(b_arm)
            print("RPC:" + json.dumps({{"stopped": stop_ok, "arm_pos5": arm_end[:5], "gimbal": gim_end}}), flush=True)
            break
finally:
    try: stop_wheels(b_base)
    except Exception: pass
    for sid in (10, 11):
        try: b_base.w1(sid, 40, 0)
        except Exception: pass
    for sid in range(1, 7):
        try: b_arm.w1(sid, 40, 0)
        except Exception: pass
    if b_left is not None:
        for sid in range(1, 7):
            try: b_left.w1(sid, 40, 0)
            except Exception: pass
        try: b_left.__exit__()
        except Exception: pass
    try: b_base.__exit__()
    except Exception: pass
    try: b_arm.__exit__()
    except Exception: pass
"""
        b64 = base64.b64encode(daemon_py.encode("utf-8")).decode("ascii")
        self.cl = cl
        self.sin, self.sout, self.serr = cl.exec_command(
            f'"{mg.RPY}" -I -B -u -c "import base64; exec(base64.b64decode(\'{b64}\').decode())"',
            timeout=480,
        )
        self.init_info = self._recv()
        self.on_drive_odom = None

    def _recv(self):
        lines = []
        while True:
            line = self.sout.readline()
            if not line:
                err_tail = self.serr.read().decode("utf-8", errors="replace")[-500:]
                raise RuntimeError("TidySortSession EOF: " + "\n".join(lines[-10:]) + "\n" + err_tail)
            s = line.strip()
            if s.startswith("RPC:"):
                return json.loads(s[4:])
            lines.append(s)

    def call(self, payload):
        self.sin.write(json.dumps(payload) + "\n")
        self.sin.flush()
        res = self._recv()
        if payload.get("op") == "drive_step" and res.get("odom") and callable(self.on_drive_odom):
            try:
                self.on_drive_odom(res["odom"])
            except Exception:
                pass
        return res

    def close(self):
        try:
            self.sin.close()
        except Exception:
            pass


# ---------------------------------------------------------------------------
# 2. World Memory for 4 Items + 2 Fixed Right-Side Receptacles
# ---------------------------------------------------------------------------
class TidyWorldMap:
    """2D odometry + visual-landmark world map in startup coordinates (+X front, -Y right, +Y left)."""

    def __init__(self):
        self.rx = 0.0
        self.ry = 0.0
        self.ryaw = 0.0
        self.receptacles = {
            "black_trash_bin": {"wx": INITIAL_RECEPTACLE_PRIORS_WORLD["black_trash_bin"][0], "wy": INITIAL_RECEPTACLE_PRIORS_WORLD["black_trash_bin"][1], "observed": False},
            "blue_basket": {"wx": INITIAL_RECEPTACLE_PRIORS_WORLD["blue_basket"][0], "wy": INITIAL_RECEPTACLE_PRIORS_WORLD["blue_basket"][1], "observed": False},
        }
        self.items = []          # [{kind, label_cn, target_receptacle, wx, wy, axis_yaw_world, score, cleaned}]
        self.cleaned_spots = []  # [(kind, wx, wy)]

    def integrate_odom(self, odom):
        if not odom or len(odom) < 3:
            return
        dx_b = float(odom[0]) * 0.96
        dy_b = float(odom[1]) * 0.75
        dyaw = math.radians(float(odom[2]) * 0.83)
        mid_yaw = self.ryaw + 0.5 * dyaw
        cm, sm = math.cos(mid_yaw), math.sin(mid_yaw)
        self.rx += dx_b * cm - dy_b * sm
        self.ry += dx_b * sm + dy_b * cm
        self.ryaw = wrap_angle(self.ryaw + dyaw)

    def chassis_to_world(self, cx, cy):
        c, s = math.cos(self.ryaw), math.sin(self.ryaw)
        return (self.rx + float(cx) * c - float(cy) * s, self.ry + float(cx) * s + float(cy) * c)

    def world_to_chassis(self, wx, wy):
        dx = float(wx) - self.rx
        dy = float(wy) - self.ry
        c, s = math.cos(self.ryaw), math.sin(self.ryaw)
        return (dx * c + dy * s, -dx * s + dy * c)

    def update_receptacles(self, recept_dict):
        for r_key in ("black_trash_bin", "blue_basket"):
            det = (recept_dict or {}).get(r_key) or {}
            if not det.get("visible") or not det.get("xyz_chassis_m"):
                continue
            wx, wy = self.chassis_to_world(det["xyz_chassis_m"][0], det["xyz_chassis_m"][1])
            entry = self.receptacles[r_key]
            if not entry["observed"]:
                entry["wx"], entry["wy"] = wx, wy
                entry["observed"] = True
            else:
                alpha = 0.55 if det.get("source") == "rwrist_rgb_ray" else 0.35
                entry["wx"] = (1.0 - alpha) * entry["wx"] + alpha * wx
                entry["wy"] = (1.0 - alpha) * entry["wy"] + alpha * wy

    def is_inside_receptacle_or_cleaned(self, cx, cy, kind=None):
        wx, wy = self.chassis_to_world(cx, cy)
        for r_key, r_ent in self.receptacles.items():
            if r_ent["observed"] and math.hypot(wx - r_ent["wx"], wy - r_ent["wy"]) <= 0.24:
                return True
        for c_kind, c_wx, c_wy in self.cleaned_spots:
            if (kind is None or c_kind == kind) and math.hypot(wx - c_wx, wy - c_wy) <= 0.16:
                return True
        return False

    def ingest_scene(self, scene):
        self.update_receptacles(scene.get("receptacles"))
        cloth_world_pts = [
            (m["wx"], m["wy"]) for m in self.items if not m["cleaned"] and m["kind"] == "blue_cloth"
        ]
        for it in (scene.get("items") or []):
            if it["kind"] == "blue_cloth":
                cx_b, cy_b = it["xyz_chassis_m"][:2]
                cloth_world_pts.append(self.chassis_to_world(cx_b, cy_b))
        for it in (scene.get("items") or []):
            if it["kind"] not in ACTIVE_SORT_KINDS:
                continue
            cx, cy = it["xyz_chassis_m"][:2]
            if math.hypot(cx, cy) > 1.25:
                continue
            if self.is_inside_receptacle_or_cleaned(cx, cy, kind=it["kind"]):
                continue
            wx, wy = self.chassis_to_world(cx, cy)
            if it["kind"] in ("white_paper", "paper_cup") and any(
                math.hypot(wx - cwx, wy - cwy) <= 0.24 for cwx, cwy in cloth_world_pts
            ):
                continue
            ax_w = wrap_angle(self.ryaw + float(it["axis_yaw_rad"])) if it.get("axis_yaw_rad") is not None else None
            matched = None
            for m in self.items:
                if m["cleaned"]:
                    continue
                d_m = math.hypot(m["wx"] - wx, m["wy"] - wy)
                if m["kind"] == it["kind"] and d_m <= 0.28:
                    matched = m
                    break
            if matched is not None:
                alpha = 0.60 if it.get("confirmations", 1) >= 2 else 0.42
                matched["wx"] = (1.0 - alpha) * matched["wx"] + alpha * wx
                matched["wy"] = (1.0 - alpha) * matched["wy"] + alpha * wy
                if ax_w is not None:
                    matched["axis_yaw_world"] = ax_w
                matched["score"] = max(matched["score"], float(it.get("score", 100.0)))
            else:
                self.items.append({
                    "kind": it["kind"],
                    "label_cn": it["label_cn"],
                    "target_receptacle": it["target_receptacle"],
                    "wx": wx,
                    "wy": wy,
                    "axis_yaw_world": ax_w,
                    "score": float(it.get("score", 100.0)),
                    "cleaned": False,
                })

    def mark_cleaned(self, kind, cx, cy):
        wx, wy = self.chassis_to_world(cx, cy)
        self.cleaned_spots.append((kind, wx, wy))
        best_m = None
        best_d = 0.35
        for m in self.items:
            if not m["cleaned"] and m["kind"] == kind:
                d = math.hypot(m["wx"] - wx, m["wy"] - wy)
                if d <= best_d:
                    best_d = d
                    best_m = m
        if best_m is not None:
            best_m["cleaned"] = True

    def next_uncleaned_item(self):
        # Purge any phantom white_paper/paper_cup within 0.28 m of an uncleaned blue_cloth (cardboard box)
        cloth_pts = [(m["wx"], m["wy"]) for m in self.items if not m["cleaned"] and m["kind"] == "blue_cloth"]
        for m in self.items:
            if not m["cleaned"] and m["kind"] in ("white_paper", "paper_cup", "water_bottle"):
                if any(math.hypot(m["wx"] - cwx, m["wy"] - cwy) <= 0.24 for cwx, cwy in cloth_pts):
                    m["cleaned"] = True
        cands = []
        for m in self.items:
            if m["cleaned"]:
                continue
            cx, cy = self.world_to_chassis(m["wx"], m["wy"])
            dist = math.hypot(cx, cy)
            # Prioritize blue_cloth on cardboard box when nearby (< 0.95 m) so center obstacle is cleared first!
            prio = (0 if (m["kind"] == "blue_cloth" and dist <= 0.95) else 1, dist)
            cands.append((prio, dist, cx, cy, m))
        if not cands:
            return None
        cands.sort(key=lambda t: t[0])
        _, dist, cx, cy, m = cands[0]
        ax_c = wrap_angle(m["axis_yaw_world"] - self.ryaw) if m.get("axis_yaw_world") is not None else None
        return {
            "kind": m["kind"],
            "label_cn": m["label_cn"],
            "target_receptacle": m["target_receptacle"],
            "pred_chassis_xy": [round(cx, 4), round(cy, 4)],
            "pred_dist_m": round(dist, 4),
            "axis_yaw_rad": ax_c,
            "world_ref": m,
        }

    def receptacle_in_chassis(self, r_key):
        ent = self.receptacles[r_key]
        cx, cy = self.world_to_chassis(ent["wx"], ent["wy"])
        return [round(cx, 4), round(cy, 4)], ent["observed"]

    def snapshot(self):
        return {
            "robot_pose_world": [round(self.rx, 4), round(self.ry, 4), round(math.degrees(self.ryaw), 2)],
            "receptacles": {
                k: {"world_xy": [round(v["wx"], 4), round(v["wy"], 4)], "observed": v["observed"]}
                for k, v in self.receptacles.items()
            },
            "items": [
                {
                    "kind": m["kind"],
                    "target_receptacle": m["target_receptacle"],
                    "world_xy": [round(m["wx"], 4), round(m["wy"], 4)],
                    "cleaned": m["cleaned"],
                }
                for m in self.items
            ],
        }


# ---------------------------------------------------------------------------
# 3. Panoramic Scene Scan & Heading-First Chassis Navigation
# ---------------------------------------------------------------------------
def aim_head_gimbal_for_xy(cx, cy):
    yaw_deg = math.degrees(math.atan2(float(cy), max(0.18, float(cx))))
    pan = max(1775, min(2335, int(round(mcl.GIMBAL_REF_PAN - (yaw_deg - mcl.HEAD_REF_YAW_DEG) / mcl.STS_DEG_PER_TICK))))
    dist = math.hypot(float(cx), float(cy))
    tilt = 2195 if dist >= 1.20 else (2250 if dist >= 0.62 else 2325)
    return pan, tilt


def observe_live(hub, gim_pan, gim_tilt, arm_pos5, world=None, fresh=True, use_yolo=True):
    snap = hub.snapshot(fresh=fresh, max_wait=1.35, min_advance=(3 if fresh else 1))
    scene = tp.fuse_and_triangulate_scene(
        snap["head_rgb"], snap["rwrist_rgb"], gim_pan, gim_tilt, arm_pos5, use_yolo=use_yolo
    )
    if world is not None:
        world.ingest_scene(scene)
        scene["items"] = [
            it for it in scene["items"]
            if not world.is_inside_receptacle_or_cleaned(it["xyz_chassis_m"][0], it["xyz_chassis_m"][1], kind=it["kind"])
        ]
    return scene, snap


def panoramic_head_scan(sess, hub, world, expected_min_items=4):
    """Smart centered-first scene scan (`gimbal=[2060, 2255]`, `OBS_A`).
    Because `[2060, 2255]` covers the entire fixed front sorting zone (`y in [-0.62, +0.62] m`), it locks all 4 items
    in one still, zero-motion-blur frame! Only sweeps `left`/`right` with full pipeline settle if `< expected_min_items` found.
    """
    gazes = [
        ("center", 2060, 2255, OBS_A),
        ("left",   1865, 2265, OBS_A),
        ("right",  2295, 2300, OBS_A),
    ]
    scan_log = []
    last_gim = [2060, 2255]
    last_arm = list(OBS_A)
    for idx, (name, pan, tilt, arm_p) in enumerate(gazes):
        rp = sess.call({
            "op": "set_gaze_and_arm",
            "pan": pan,
            "tilt": tilt,
            "pose_a": arm_p if idx == 0 else None,
            "keep_arm_torque": True,
            "settle_s": 0.48 if idx == 0 else 0.58,
        })
        if rp.get("aborted"):
            break
        last_gim = rp["gimbal"]
        last_arm = rp["arm_pos5"]
        sc, _ = observe_live(hub, last_gim[0], last_gim[1], last_arm, world=world, fresh=True, use_yolo=True)
        scan_log.append({
            "gaze": name,
            "gimbal": last_gim,
            "items": [{"kind": x["kind"], "xyz": x["xyz_chassis_m"], "src": x["source"]} for x in sc["items"]],
            "bin_vis": sc["black_trash_bin"].get("visible", False),
            "basket_vis": sc["blue_basket"].get("visible", False),
        })
        uncleaned_n = sum(1 for m in world.items if not m["cleaned"])
        if idx == 0 and uncleaned_n >= expected_min_items:
            break
    return scan_log, last_gim, last_arm


def compute_corridor_turn_rad(tx, ty, corridor_y=ITEM_DOCK_Y):
    """Exact in-place chassis rotation angle `dyaw_rad` (+CCW/left, -CW/right) so target `(tx, ty)`
    rotates directly onto Right Arm A's straight-forward line `(x > 0, y = corridor_y)`!
    """
    r = math.hypot(float(tx), float(ty))
    psi_cur = math.atan2(float(ty), float(tx))
    sin_goal = max(-0.78, min(0.78, float(corridor_y) / max(r, 0.27)))
    psi_goal = -math.asin(-sin_goal)  # psi_goal = asin(corridor_y / r), negative since corridor_y = -0.222
    return wrap_angle(psi_cur - psi_goal)


def navigate_heading_first(
    sess,
    hub,
    world,
    mode,
    target_kind,
    init_xy,
    hold_grip=False,
    carry_pose=None,
    max_iters=11,
    arm_side="A",
):
    """3-Stage Heading-First Visual Navigation (`mode='item'` or `mode='receptacle'`):
      Stage 1: Rotate in-place (`dx=0, dy=0, dyaw`) so target aligns with Arm A (`y ≈ -0.224 m`) or Arm B (`y ≈ +0.224 m`).
      Stage 2: Drive straight forward (`dx > 0, dy = 0`, gentle `dyaw` heading hold) with corridor obstacle detour.
      Stage 3: EMA-smoothed final micro-docking (`<= 2.4 cm`) with zero lateral crabbing oscillation!
    """
    goal_x = ITEM_DOCK_X_BY_KIND.get(target_kind, ITEM_DOCK_X) if mode == "item" else RECEPTACLE_STANDOFF[target_kind][0]
    if arm_side == "B":
        goal_y = ITEM_DOCK_Y_B if mode == "item" else abs(RECEPTACLE_STANDOFF[target_kind][1])
    else:
        goal_y = ITEM_DOCK_Y if mode == "item" else RECEPTACLE_STANDOFF[target_kind][1]
    tol_x = ITEM_DOCK_TOL_X if mode == "item" else 0.048
    tol_y = ITEM_DOCK_TOL_Y if mode == "item" else 0.055

    est_x, est_y = float(init_xy[0]), float(init_xy[1])
    target_world = list(world.chassis_to_world(est_x, est_y))
    last_det = None
    nav_steps = []
    gim = [2060, 2260]
    arm_p = list((carry_pose if (hold_grip and arm_side == "A") else TRACK_FWD_A))

    for it_idx in range(1, max_iters + 1):
        # Predict current target XY from odometry-updated world coordinates before sensing
        est_x, est_y = world.world_to_chassis(target_world[0], target_world[1])
        dist_now = math.hypot(est_x, est_y)

        # Stage 1A: Rotate directly toward target/receptacle (up to 78 deg per step)
        turn_pre = compute_corridor_turn_rad(est_x, est_y, corridor_y=goal_y)
        if abs(turn_pre) >= math.radians(24.0):
            step_yaw = max(math.radians(-78.0), min(math.radians(78.0), turn_pre))
            drv = sess.call({"op": "drive_step", "dx_m": 0.0, "dy_m": 0.0, "dyaw_rad": step_yaw})
            nav_steps.append({"iter": it_idx, "stage": "blind_align_turn", "pred_xy": [round(est_x, 3), round(est_y, 3)], "drive": drv})
            if drv.get("aborted"):
                return {"arrived": False, "aborted": drv["aborted"], "steps": nav_steps, "target": last_det, "gimbal": gim, "arm_pos5": arm_p}
            continue

        # Aim Head Gimbal + choose distance-appropriate folded wrist pose (unless Arm A is holding an item!)
        pan_g, tilt_g = aim_head_gimbal_for_xy(max(0.22, est_x), est_y)
        if hold_grip and arm_side == "A":
            pose_want = carry_pose
        elif arm_side == "B" and mode == "item":
            pose_want = TRACK_LEFT_CAL_A
        else:
            pose_want = OBS_A if est_x <= 0.40 else (TRACK_NEAR_A if est_x <= 0.56 else TRACK_FWD_A)

        g_delta = max(abs(pan_g - gim[0]), abs(tilt_g - gim[1]))
        rp = sess.call({
            "op": "set_gaze_and_arm",
            "pan": pan_g,
            "tilt": tilt_g,
            "pose_a": pose_want,
            "hold_grip": (hold_grip and arm_side == "A"),
            "keep_arm_torque": True,
            "settle_s": 0.38 if g_delta >= 35 else 0.16,
        })
        if rp.get("aborted"):
            return {"arrived": False, "aborted": rp["aborted"], "steps": nav_steps, "target": last_det, "gimbal": gim, "arm_pos5": arm_p}
        gim = rp["gimbal"]
        arm_p = rp["arm_pos5"]

        sc, _ = observe_live(hub, gim[0], gim[1], arm_p if not hold_grip else None, world=(None if hold_grip else world), fresh=True, use_yolo=(it_idx <= 3))

        # Match live visual target
        vis_det = None
        if mode == "receptacle":
            r_det = sc.get(target_kind) or {}
            if r_det.get("visible"):
                vis_det = r_det
        else:
            same_kind = [x for x in sc["items"] if x["kind"] == target_kind]
            if same_kind:
                same_kind.sort(key=lambda c: math.hypot(c["xyz_chassis_m"][0] - est_x, c["xyz_chassis_m"][1] - est_y))
                if math.hypot(same_kind[0]["xyz_chassis_m"][0] - est_x, same_kind[0]["xyz_chassis_m"][1] - est_y) <= 0.36 or it_idx <= 2:
                    vis_det = same_kind[0]

        if vis_det is not None:
            vx, vy = float(vis_det["xyz_chassis_m"][0]), float(vis_det["xyz_chassis_m"][1])
            # EMA smooth at close range (< 0.48 m) to suppress single-frame pixel jitter & oscillation!
            alpha = 0.62 if dist_now < 0.48 else 0.85
            est_x = (1.0 - alpha) * est_x + alpha * vx
            est_y = (1.0 - alpha) * est_y + alpha * vy
            target_world = list(world.chassis_to_world(est_x, est_y))
            last_det = dict(vis_det)
            last_det["xyz_chassis_m"] = [round(est_x, 4), round(est_y, 4), vis_det["xyz_chassis_m"][2]]
        elif it_idx >= 2 and last_det is None:
            # Wide ±42 deg head look-around rescue so target/receptacle is re-locked even after big turns
            found_rescue = False
            for d_pan in (-150, 150, -285, 285):
                rp2 = sess.call({
                    "op": "set_gaze_and_arm",
                    "pan": max(1775, min(2335, pan_g + d_pan)),
                    "tilt": 2290,
                    "pose_a": None,
                    "hold_grip": hold_grip,
                    "keep_arm_torque": True,
                    "settle_s": 0.13,
                })
                if rp2.get("aborted"):
                    return {"arrived": False, "aborted": rp2["aborted"], "steps": nav_steps, "target": last_det, "gimbal": gim, "arm_pos5": arm_p}
                gim = rp2["gimbal"]
                sc2, _ = observe_live(hub, gim[0], gim[1], arm_p if not hold_grip else None, world=world, fresh=True, use_yolo=True)
                cand2 = (sc2.get(target_kind) if mode == "receptacle" else next((x for x in sc2["items"] if x["kind"] == target_kind), None))
                if cand2 and cand2.get("visible"):
                    est_x, est_y = float(cand2["xyz_chassis_m"][0]), float(cand2["xyz_chassis_m"][1])
                    target_world = list(world.chassis_to_world(est_x, est_y))
                    last_det = dict(cand2)
                    found_rescue = True
                    break
            if not found_rescue and mode == "item":
                return {"arrived": False, "why": "target_lost", "steps": nav_steps, "target": last_det, "gimbal": gim, "arm_pos5": arm_p}

        ex = est_x - goal_x
        ey = est_y - goal_y
        turn_err = compute_corridor_turn_rad(est_x, est_y, corridor_y=goal_y)
        if abs(ex) <= tol_x and abs(ey) <= tol_y:
            # Ensure Right Arm A is settled in OBS_A before Arm A floor grasp (keep TRACK_LEFT_CAL_A for Arm B calibration!)
            if mode == "item" and not hold_grip and arm_side == "A" and max(abs(a - b) for a, b in zip(arm_p, OBS_A)) > 18:
                rp_obs = sess.call({"op": "set_gaze_and_arm", "pan": gim[0], "tilt": gim[1], "pose_a": OBS_A, "keep_arm_torque": True, "settle_s": 0.12})
                if rp_obs.get("aborted"):
                    return {"arrived": False, "aborted": rp_obs["aborted"], "steps": nav_steps, "target": last_det, "gimbal": gim, "arm_pos5": arm_p}
                arm_p = rp_obs["arm_pos5"]
                sc_f, _ = observe_live(hub, gim[0], gim[1], arm_p, world=world, fresh=True, use_yolo=False)
                sk_f = [x for x in sc_f["items"] if x["kind"] == target_kind]
                if sk_f:
                    sk_f.sort(key=lambda c: math.hypot(c["xyz_chassis_m"][0] - est_x, c["xyz_chassis_m"][1] - est_y))
                    if math.hypot(sk_f[0]["xyz_chassis_m"][0] - est_x, sk_f[0]["xyz_chassis_m"][1] - est_y) <= 0.14:
                        last_det = sk_f[0]
            return {
                "arrived": True,
                "final_xy": [round(est_x, 4), round(est_y, 4)],
                "err_xy": [round(ex, 4), round(ey, 4)],
                "steps": nav_steps,
                "target": last_det or {"visible": True, "kind": target_kind, "xyz_chassis_m": [round(est_x, 4), round(est_y, 4), 0.03]},
                "gimbal": gim,
                "arm_pos5": arm_p,
            }

        if abs(turn_err) >= math.radians(7.0) and (est_x > (0.48 if mode == "receptacle" else 0.38) or (mode == "item" and abs(ey) > 0.055)):
            cmd_yaw = max(math.radians(-55.0), min(math.radians(55.0), turn_err * 0.88))
            drv = sess.call({"op": "drive_step", "dx_m": 0.0, "dy_m": 0.0, "dyaw_rad": cmd_yaw})
            stage = "visual_turn_in_place"
        elif est_x - goal_x > 0.065:
            # Stage 2: Check forward chassis corridor for other uncleaned items (e.g. blue_cloth on cardboard box!)
            step_x = min(0.24, max(0.035, (est_x - goal_x) * 0.68))
            blocking_obs = None
            for wm in world.items:
                if wm["cleaned"]:
                    continue
                ox_c, oy_c = world.world_to_chassis(wm["wx"], wm["wy"])
                if math.hypot(ox_c - est_x, oy_c - est_y) <= 0.16:
                    continue
                if 0.14 <= ox_c <= min(est_x - 0.10, step_x + 0.28) and abs(oy_c) <= 0.27:
                    blocking_obs = (ox_c, oy_c, wm["kind"])
                    break
            if blocking_obs is not None:
                detour_cnt = sum(1 for s in nav_steps if str(s.get("stage", "")).startswith("corridor_detour"))
                detour_y = 0.16 if blocking_obs[1] <= 0.0 else -0.16
                if detour_cnt == 0:
                    drv = sess.call({"op": "drive_step", "dx_m": 0.0, "dy_m": detour_y, "dyaw_rad": 0.0})
                else:
                    drv = sess.call({"op": "drive_step", "dx_m": min(0.18, step_x), "dy_m": 0.5 * detour_y, "dyaw_rad": 0.0})
                stage = f"corridor_detour_{blocking_obs[2]}"
            else:
                # Straight-Forward Pursuit (`dy_m = 0.0` — NO lateral crabbing!) with gentle heading hold!
                hold_yaw = max(math.radians(-8.0), min(math.radians(8.0), turn_err * 0.55))
                drv = sess.call({"op": "drive_step", "dx_m": step_x, "dy_m": 0.0, "dyaw_rad": hold_yaw})
                stage = "forward_pursuit"
        else:
            # Stage 3: Final short-range micro-dock (<= 4.5 cm damped step, no ping-pong!)
            step_x = max(-0.055, min(0.060, ex * 0.68))
            step_y = max(-0.042, min(0.042, ey * 0.62)) if abs(ey) > tol_y else 0.0
            drv = sess.call({"op": "drive_step", "dx_m": step_x, "dy_m": step_y, "dyaw_rad": 0.0})
            stage = "micro_dock"

        nav_steps.append({
            "iter": it_idx,
            "stage": stage,
            "est_xy": [round(est_x, 4), round(est_y, 4)],
            "err_xy": [round(ex, 4), round(ey, 4)],
            "turn_err_deg": round(math.degrees(turn_err), 1),
            "vis_src": vis_det.get("source") if vis_det else "odom_memory",
            "drive": drv,
        })
        if drv.get("aborted"):
            return {"arrived": False, "aborted": drv["aborted"], "steps": nav_steps, "target": last_det, "gimbal": gim, "arm_pos5": arm_p}

    ok_near = abs(est_x - goal_x) <= (tol_x + 0.025) and abs(est_y - goal_y) <= (tol_y + 0.028)
    return {
        "arrived": ok_near,
        "why": "near_enough" if ok_near else "max_iters",
        "final_xy": [round(est_x, 4), round(est_y, 4)],
        "steps": nav_steps,
        "target": last_det or {"visible": True, "kind": target_kind, "xyz_chassis_m": [round(est_x, 4), round(est_y, 4), 0.03]},
        "gimbal": gim,
        "arm_pos5": arm_p,
    }


# ---------------------------------------------------------------------------
# 4. Continuous Slow 12 Hz Polar Visual-Servo Grasp (All 4 Items!)
# ---------------------------------------------------------------------------
def arm_a_to_b_pose(pos5_a):
    out = []
    for idx in range(5):
        v = int(round(pos5_a[idx])) + OFFSET_B_MINUS_A[idx]
        lo, hi = ARM_B_LIMITS[idx]
        out.append(max(lo, min(hi, v)))
    return out


def arm_b_to_a_pose(pos5_b):
    if pos5_b is None:
        return None
    return [int(round(pos5_b[idx])) - OFFSET_B_MINUS_A[idx] for idx in range(5)]


def solve_arm_ik(xyz_rkin, pitch_deg, object_axis_yaw_rad=None, j5_ticks=None, seed_pos5=None, allow_pitch_relax=False, arm_side="A"):
    seed_a = arm_b_to_a_pose(seed_pos5) if (arm_side == "B" and seed_pos5 is not None) else seed_pos5
    pos5_a, err, pitch_used = aik.solve_pose_ik(
        xyz_rkin,
        pitch_deg=pitch_deg,
        object_axis_yaw_rad=object_axis_yaw_rad,
        j5_ticks=j5_ticks,
        seed_pos5=seed_a,
        allow_pitch_relax=allow_pitch_relax,
    )
    pos5 = arm_a_to_b_pose(pos5_a) if arm_side == "B" else pos5_a
    return pos5, err, pitch_used


def chassis_xy_to_rkin_polar(cx, cy, kind, arm_side="A"):
    """Map chassis floor point `(cx, cy)` to calibrated `rkin` turret-polar `(r_rkin, theta_rkin)`
    for either Right Arm A (`TURRET_A_CHASSIS_XY`) or Left Arm B (`TURRET_B_CHASSIS_XY`).
    """
    prof = ITEM_GRASP_PROFILES[kind]
    turret_xy = TURRET_B_CHASSIS_XY if arm_side == "B" else TURRET_A_CHASSIS_XY
    dx = float(cx) - turret_xy[0]
    dy = float(cy) - turret_xy[1]
    r_phys = math.hypot(dx, dy)
    theta_phys = math.atan2(dy, max(0.05, dx))
    r_rkin = max(0.062, min(0.180, r_phys - prof["rad_trim_m"]))
    # Bias blue_cloth +0.175 rad (~10 deg left, matching user teach demo +11.2 deg); mild +0.035 for other Arm A items
    th_bias = -0.020 if arm_side == "B" else (0.125 if kind == "blue_cloth" else 0.035)
    theta_rkin = max(-0.48, min(0.48, theta_phys + th_bias))
    return r_rkin, theta_rkin, r_phys


def polar_to_rkin_xy(r_rkin, theta_rkin):
    return (
        0.0388353 + float(r_rkin) * math.cos(float(theta_rkin)),
        float(r_rkin) * math.sin(float(theta_rkin)),
    )


def elbow_first_wps(cur5, goal5):
    """Smooth 3-stage fold (replaces yesterday's 2-stage version whose last segment swung the wrist hundreds of
    ticks while J2/J3 crawled at 42 ticks/s near the gravity-flip zone -> visible shaking at the very end):
      1) LIFT  : J2/J3 move to a raised pose near the fold, J1/J4 frozen -> gripper rises first, never scrapes floor.
      2) ALIGN : J1/J4/J5 rotate to their final values while the arm is still raised.
      3) SETTLE: only J2/J3 travel the last ~350 ticks together at normal speed.
    """
    c = [int(v) for v in cur5[:5]]
    g = [int(v) for v in goal5[:5]]
    folded_goal = (g[1] < 1400 and g[2] > 2750)
    if not folded_goal:
        return [g]
    hi_j2 = g[1] + 380
    hi_j3 = g[2] - 330
    wps = []
    if c[1] > hi_j2 + 60 or c[2] < hi_j3 - 60:
        wps.append([c[0], hi_j2 if c[1] > hi_j2 else c[1], hi_j3 if c[2] < hi_j3 else c[2], c[3], c[4]])
    base = wps[-1] if wps else c
    if max(abs(base[0] - g[0]), abs(base[3] - g[3]), abs(base[4] - g[4])) > 25:
        wps.append([g[0], base[1], base[2], g[3], g[4]])
    wps.append(g)
    return wps


def safe_lift_for_carry(cur5, carry_pose):
    return elbow_first_wps(cur5, carry_pose)


def safe_lift_for_obs(cur5, arm_side="A"):
    return elbow_first_wps(cur5, OBS_B if arm_side == "B" else OBS_A)


def build_vertical_wps(gx, gy, z_from, z_to, pitch_deg, j5, seed_pos5, max_dz=0.035, arm_side="A"):
    """Cartesian-straight vertical descent/ascent as a list of dense IK waypoints (<= `max_dz` apart),
    each seeded from the previous solution (no elbow-branch flips) at a FIXED jaw pitch and FIXED `J5`.
    Returns `(wps, worst_ik_err_mm)`.
    """
    n = max(1, int(math.ceil(abs(float(z_from) - float(z_to)) / float(max_dz))))
    wps, cur, worst = [], list(seed_pos5), 0.0
    j5_a = (int(j5) - OFFSET_B_MINUS_A[4]) if (arm_side == "B" and j5 is not None) else j5
    for k in range(1, n + 1):
        z = float(z_from) + (float(z_to) - float(z_from)) * k / n
        pos5, err, _ = solve_arm_ik(
            [gx, gy, z], pitch_deg=pitch_deg, j5_ticks=j5_a, seed_pos5=cur, allow_pitch_relax=False, arm_side=arm_side,
        )
        wps.append(pos5)
        worst = max(worst, float(err))
        cur = pos5
    return wps, worst


def check_descent_plan(wps, start5, gx, gy, z_floor_goal, max_step_ticks=520, max_err_mm=12.0, worst_err_mm=0.0, arm_side="A"):
    """Offline safety gate run BEFORE any arm motion. Returns `(ok, reason, stats)`."""
    arm = aik.get_arm_a()
    prev = list(arm_b_to_a_pose(start5) if arm_side == "B" else start5)
    max_step = 0
    max_lat = 0.0
    min_z = 9.0
    for wp in wps:
        wp_a = arm_b_to_a_pose(wp) if arm_side == "B" else wp
        max_step = max(max_step, max(abs(int(a) - int(b)) for a, b in zip(wp_a, prev)))
        prev = list(wp_a)
        jaw = arm.jaw({str(i + 1): int(wp_a[i]) for i in range(5)})
        max_lat = max(max_lat, math.hypot(float(jaw[0]) - gx, float(jaw[1]) - gy))
        min_z = min(min_z, float(jaw[2]))
    stats = {"max_joint_step": max_step, "max_lateral_mm": round(max_lat * 1000, 1), "min_jaw_z": round(min_z, 4), "worst_ik_err_mm": round(worst_err_mm, 2), "n_wps": len(wps)}
    if worst_err_mm > max_err_mm:
        return False, "ik_error_too_large", stats
    if max_step > max_step_ticks:
        return False, "joint_jump_too_large", stats
    if max_lat > 0.030:
        return False, "jaw_leaves_vertical_line", stats
    if min_z < float(z_floor_goal) - 0.012:
        return False, "jaw_below_grasp_plane", stats
    return True, "ok", stats


def execute_continuous_grasp(sess, hub, target_det, gim_pan, gim_tilt, arm_side="A"):
    """Dual-arm grasp controller (`arm_side='A'` Right Arm or `'B'` Left Arm):
      Gate 0  open gripper at the tucked `OBS_A`/`OBS_B` pose.
      Gate 1  `yaw_pose` (only J1 turns to the target bearing) -> compact hover pose, `ACC=6`, cruise 215.
      Gate 2  visual alignment at hover:
                - Arm A: Right Wrist camera blob centering (`<= 2` moves, fresh frames, still arm).
                - Arm B: Head + Right Wrist (`TRACK_LEFT_CAL_A`) simultaneous 3D stereo calibration while
                         Left Arm B slowly approaches & refines hover XY (`cruise_speed=115`).
      Gate 3  descent = dense vertical IK waypoints (3.5 cm apart), one fly-by `move_smooth`, cruise 150,
              load-based contact guard 225.
      Gate 4  material-aware gripper close.
      Gate 5  shoulder/elbow-UP-FIRST lift (`safe_lift_for_carry`) into the carry pose.
    Every plan passes `check_descent_plan` offline before the arm moves.
    """
    kind = target_det["kind"]
    prof = ITEM_GRASP_PROFILES[kind]
    obs_pose = OBS_B if arm_side == "B" else OBS_A
    g_open = GRIP_OPEN_B if arm_side == "B" else prof["grip_open"]
    g_close = GRIP_CLOSE_B if arm_side == "B" else prof["grip_close"]
    cx0, cy0 = float(target_det["xyz_chassis_m"][0]), float(target_det["xyz_chassis_m"][1])
    cz0 = float(target_det["xyz_chassis_m"][2]) if len(target_det["xyz_chassis_m"]) >= 3 else 0.03
    axis_yaw = target_det.get("axis_yaw_rad")

    if prof.get("elevated_box") or cz0 >= 0.068:
        z_grasp_goal = max(-0.188, min(-0.118, float(prof["z_grasp"]) if prof.get("elevated_box") else (-0.235 + (cz0 - 0.015))))
        z_hover_goal = min(0.025, z_grasp_goal + 0.125)
    else:
        z_grasp_goal = float(prof["z_grasp"])
        z_hover_goal = float(prof["z_hover"])
    elevated = bool(prof.get("elevated_box") or cz0 >= 0.068)

    r_rk, th_rk, r_phys = chassis_xy_to_rkin_polar(cx0, cy0, kind, arm_side=arm_side)
    r_init, th_init = r_rk, th_rk
    u_pinch, v_pinch, _ = aik.PINCH_UVZ_640[kind]
    fx_w = aik.RWRIST_INTR_640["fx"]
    fy_w = aik.RWRIST_INTR_640["fy"]
    pitch = float(prof["pitch_deg"])
    # Keep J5 neutral (2093) for blue_cloth so wrist roll never twists sideways at startup!
    use_axis = axis_yaw if kind == "water_bottle" else None

    snap_before, _ = save_hub_snapshots(hub, f"pick-{kind}-before")

    # ---- Gate 0: open gripper while the arm is still tucked in OBS_A/OBS_B ----
    prep = sess.call({"op": "arm_prepare", "arm": arm_side, "grip_open": g_open, "grip_cap": prof["torque_cap"]})
    if prep.get("aborted"):
        return {"grasped": False, "aborted": prep["aborted"]}
    cur_pos5 = prep["pos"][:5]
    if max(abs(a - b) for a, b in zip(cur_pos5, obs_pose)) > 40:
        mv0 = sess.call({"op": "move_smooth", "arm": arm_side, "wps": safe_lift_for_obs(cur_pos5, arm_side), "cruise_speed": 200, "tol": 24})
        if mv0.get("aborted"):
            return {"grasped": False, "aborted": mv0["aborted"]}
        cur_pos5 = mv0["pos"][:5]

    # ---- Gate 1: yaw first (J1 only), then compact hover pose ----
    hx, hy = polar_to_rkin_xy(r_rk, th_rk)
    hover_pos5, hover_err, _ = solve_arm_ik(
        [hx, hy, z_hover_goal], pitch_deg=pitch, object_axis_yaw_rad=use_axis, seed_pos5=obs_pose, allow_pitch_relax=False, arm_side=arm_side,
    )
    j5_lock = hover_pos5[4]
    vert_wps, worst_err = build_vertical_wps(hx, hy, z_hover_goal, z_grasp_goal, pitch, j5_lock, hover_pos5, arm_side=arm_side)
    ok_plan, why_plan, plan_stats = check_descent_plan(
        vert_wps, hover_pos5, hx, hy, z_grasp_goal, worst_err_mm=max(worst_err, float(hover_err)), arm_side=arm_side,
    )
    if not ok_plan:
        return {"grasped": False, "result": f"unsafe_plan_{why_plan}", "plan_stats": plan_stats, "arm_untouched": True}

    yaw_pose = [hover_pos5[0], obs_pose[1], obs_pose[2], obs_pose[3], hover_pos5[4]]
    mv_h = sess.call({
        "op": "move_smooth",
        "arm": arm_side,
        "wps": [yaw_pose, hover_pos5],
        "cruise_speed": 150 if arm_side == "B" else 185,
        "acc": 6,
        "tol": 18,
        "vel_tol": 2,
    })
    if mv_h.get("aborted"):
        return {"grasped": False, "aborted": mv_h["aborted"]}
    cur_pos5 = mv_h["pos"][:5]

    # ---- Gate 2: visual alignment at hover ----
    servo_trace = []
    h_rem = max(0.04, z_hover_goal - z_grasp_goal)
    z_cam_est = 0.145 + h_rem
    v_target_hover = 215.0 if kind == "blue_cloth" else (v_pinch - (h_rem / max(z_cam_est, 0.12)) * 165.0)
    u_target_hover = u_pinch
    prefer_uv = (u_target_hover, v_target_hover)
    moved_align = False
    if arm_side == "B":
        # Head (/frame/6) + Right Wrist (/frame/14 at TRACK_LEFT_CAL_A) simultaneous 3D calibration while Left Arm B slowly refines!
        for align_k in range(2):
            time.sleep(0.25)
            sc_cal, _ = observe_live(hub, gim_pan, gim_tilt, TRACK_LEFT_CAL_A, world=None, fresh=True, use_yolo=False)
            cands_b = [x for x in sc_cal["items"] if x["kind"] == kind]
            if not cands_b:
                servo_trace.append({"align_k": align_k, "cal_src": "none"})
                break
            cands_b.sort(key=lambda c: math.hypot(c["xyz_chassis_m"][0] - cx0, c["xyz_chassis_m"][1] - cy0))
            vx, vy = float(cands_b[0]["xyz_chassis_m"][0]), float(cands_b[0]["xyz_chassis_m"][1])
            r_cand, th_cand, _ = chassis_xy_to_rkin_polar(vx, vy, kind, arm_side="B")
            th_new = max(th_init - 0.14, min(th_init + 0.14, th_cand))
            r_new = max(0.060, min(0.185, max(r_init - 0.032, min(r_init + 0.032, r_cand))))
            servo_trace.append({"align_k": align_k, "cal_src": cands_b[0].get("source"), "live_xy": [round(vx, 4), round(vy, 4)], "r_rk": round(r_new, 4), "th_deg": round(math.degrees(th_new), 2)})
            if abs(r_new - r_rk) <= 0.005 and abs(th_new - th_rk) <= 0.015:
                break
            ax_xy = polar_to_rkin_xy(r_new, th_new)
            j5_a = j5_lock - OFFSET_B_MINUS_A[4]
            align_pos5, a_err, _ = solve_arm_ik(
                [ax_xy[0], ax_xy[1], z_hover_goal], pitch_deg=pitch, j5_ticks=j5_a, seed_pos5=cur_pos5, allow_pitch_relax=False, arm_side="B",
            )
            if a_err > 12.0 or max(abs(a - b) for a, b in zip(align_pos5, cur_pos5)) > 260:
                servo_trace[-1]["skipped"] = "align_ik_unsafe"
                break
            r_rk, th_rk = r_new, th_new
            mv_al = sess.call({"op": "move_smooth", "arm": "B", "wps": [align_pos5], "cruise_speed": 115, "tol": 14, "vel_tol": 2})
            if mv_al.get("aborted"):
                return {"grasped": False, "aborted": mv_al["aborted"], "servo_trace": servo_trace}
            cur_pos5 = mv_al["pos"][:5]
            moved_align = True
    else:
        for align_k in range(3):
            time.sleep(0.26)
            sc_h, raw_h = observe_live(hub, gim_pan, gim_tilt, cur_pos5, world=None, fresh=True, use_yolo=False)
            blob = tp.detect_close_wrist_blob(raw_h["rwrist_rgb"], kind, prefer_uv=prefer_uv, gate_px=235.0)
            if blob is None:
                # Fallback to Head + RightWrist stereo 3D fusion if close blob misses
                cands_a = [x for x in sc_h["items"] if x["kind"] == kind]
                if not cands_a:
                    servo_trace.append({"align_k": align_k, "blob_uv": None})
                    break
                cands_a.sort(key=lambda c: math.hypot(c["xyz_chassis_m"][0] - cx0, c["xyz_chassis_m"][1] - cy0))
                vx, vy = float(cands_a[0]["xyz_chassis_m"][0]), float(cands_a[0]["xyz_chassis_m"][1])
                r_new, th_new, _ = chassis_xy_to_rkin_polar(vx, vy, kind, arm_side="A")
                th_new = max(th_init - 0.14, min(th_init + 0.14, th_new))
                r_new = max(0.060, min(0.185, max(r_init - 0.032, min(r_init + 0.032, r_new))))
                servo_trace.append({"align_k": align_k, "cal_src": cands_a[0].get("source"), "r_rk": round(r_new, 4), "th_deg": round(math.degrees(th_new), 2)})
                if abs(r_new - r_rk) <= 0.005 and abs(th_new - th_rk) <= 0.015:
                    break
            else:
                prefer_uv = blob["uv"]
                du = float(blob["uv"][0]) - u_target_hover
                dv = float(blob["uv"][1]) - v_target_hover
                err_px = math.hypot(du, dv)
                servo_trace.append({"align_k": align_k, "blob_uv": blob["uv"], "err_px": round(err_px, 1), "r_rk": round(r_rk, 4), "th_deg": round(math.degrees(th_rk), 2)})
                if err_px <= 12.0:
                    break
                d_lat_m = -(du / fx_w) * z_cam_est
                d_rad_m = -(dv / fy_w) * z_cam_est * 1.12
                d_th = max(-0.055, min(0.055, 0.65 * (d_lat_m / max(r_phys, 0.18))))
                d_r = max(-0.015, min(0.015, 0.65 * d_rad_m))
                th_new = max(th_init - 0.14, min(th_init + 0.14, th_rk + d_th))
                r_hi = r_init + (0.005 if kind == "blue_cloth" else 0.018)
                r_new = max(0.060, min(0.185, max(r_init - 0.020, min(r_hi, r_rk + d_r))))
            ax_xy = polar_to_rkin_xy(r_new, th_new)
            align_pos5, a_err, _ = solve_arm_ik(
                [ax_xy[0], ax_xy[1], z_hover_goal], pitch_deg=pitch, j5_ticks=j5_lock, seed_pos5=cur_pos5, allow_pitch_relax=False, arm_side="A",
            )
            if a_err > 12.0 or max(abs(a - b) for a, b in zip(align_pos5, cur_pos5)) > 260:
                servo_trace[-1]["skipped"] = "align_ik_unsafe"
                break
            r_rk, th_rk = r_new, th_new
            mv_al = sess.call({"op": "move_smooth", "arm": "A", "wps": [align_pos5], "cruise_speed": 125, "acc": 6, "tol": 12, "vel_tol": 2})
            if mv_al.get("aborted"):
                return {"grasped": False, "aborted": mv_al["aborted"], "servo_trace": servo_trace}
            cur_pos5 = mv_al["pos"][:5]
            moved_align = True

    # ---- Gate 3: smooth fly-by vertical descent (ACC=6, speed 125 eliminates stick-slip shudder!) + contact guard ----
    gx, gy = polar_to_rkin_xy(r_rk, th_rk)
    if kind == "blue_cloth" and arm_side == "A":
        z_stages = [z_grasp_goal]
    else:
        z_stages = [
            z_hover_goal + (z_grasp_goal - z_hover_goal) / 3.0,
            z_hover_goal + 2.0 * (z_grasp_goal - z_hover_goal) / 3.0,
            z_grasp_goal,
        ]
    z_prev = z_hover_goal
    contact_hit = False
    plan_stats = {}
    for st_idx, z_next in enumerate(z_stages):
        vert_seg, err_seg = build_vertical_wps(gx, gy, z_prev, z_next, pitch, j5_lock, cur_pos5, arm_side=arm_side)
        ok_seg, why_seg, plan_stats = check_descent_plan(vert_seg, cur_pos5, gx, gy, z_next, worst_err_mm=err_seg, arm_side=arm_side)
        if not ok_seg:
            sess.call({"op": "move_smooth", "arm": arm_side, "wps": safe_lift_for_obs(cur_pos5, arm_side), "cruise_speed": 140, "tol": 24})
            return {"grasped": False, "result": f"unsafe_plan_{why_seg}", "plan_stats": plan_stats, "servo_trace": servo_trace}

        seg_spd = 125
        mv_seg = sess.call({
            "op": "move_smooth",
            "arm": arm_side,
            "wps": vert_seg,
            "cruise_speed": seg_spd,
            "acc": 6,
            "tol": 15,
            "vel_tol": 2,
            "contact_guard": True,
            "thresh": 215 if elevated else 225,
        })
        if mv_seg.get("aborted"):
            return {"grasped": False, "aborted": mv_seg["aborted"], "servo_trace": servo_trace}
        cur_pos5 = mv_seg["pos"][:5]
        contact_hit = bool(mv_seg.get("contact_stopped", False))
        if contact_hit:
            break
        z_prev = z_next

        # Visual re-calibration pause between descent stages (skip st_idx==1 for blue_cloth so wrist stays steady before closing)
        if st_idx < len(z_stages) - 1 and not (kind == "blue_cloth" and st_idx == 1):
            time.sleep(0.24)
            if arm_side == "A":
                snap_mid = hub.snapshot(fresh=True, max_wait=1.1, min_advance=2)
                h_rem_s = max(0.03, z_next - z_grasp_goal)
                v_exp_s = (265.0 if st_idx == 0 else 320.0) if kind == "blue_cloth" else (v_pinch - (h_rem_s / (0.145 + h_rem_s)) * 165.0)
                blob_mid = tp.detect_close_wrist_blob(snap_mid["rwrist_rgb"], kind, prefer_uv=(u_pinch, v_exp_s), gate_px=210.0)
                if blob_mid is not None:
                    du_m = float(blob_mid["uv"][0]) - u_pinch
                    dv_m = float(blob_mid["uv"][1]) - v_exp_s
                    if math.hypot(du_m, dv_m) > 12.0:
                        z_m_cam = 0.145 + h_rem_s
                        d_th_m = max(-0.035, min(0.035, 0.55 * (-(du_m / fx_w) * z_m_cam / max(r_phys, 0.18))))
                        d_r_m = max(-0.010, min(0.010, 0.55 * (-(dv_m / fy_w) * z_m_cam)))
                        th_rk = max(th_init - 0.14, min(th_init + 0.14, th_rk + d_th_m))
                        r_rk = max(0.060, min(0.185, max(r_init - 0.032, min(r_init + 0.032, r_rk + d_r_m))))
                        gx, gy = polar_to_rkin_xy(r_rk, th_rk)
                        servo_trace.append({"stage": st_idx, "cal_uv": blob_mid["uv"], "r_rk": round(r_rk, 4), "th_deg": round(math.degrees(th_rk), 2)})
            else:
                sc_mid, _ = observe_live(hub, gim_pan, gim_tilt, TRACK_LEFT_CAL_A, world=None, fresh=True, use_yolo=False)
                c_mid = [x for x in sc_mid["items"] if x["kind"] == kind]
                if c_mid:
                    c_mid.sort(key=lambda c: math.hypot(c["xyz_chassis_m"][0] - cx0, c["xyz_chassis_m"][1] - cy0))
                    r_c, th_c, _ = chassis_xy_to_rkin_polar(c_mid[0]["xyz_chassis_m"][0], c_mid[0]["xyz_chassis_m"][1], kind, arm_side="B")
                    th_rk = max(th_init - 0.14, min(th_init + 0.14, 0.5 * th_rk + 0.5 * th_c))
                    r_rk = max(0.060, min(0.185, max(r_init - 0.032, min(r_init + 0.032, 0.5 * r_rk + 0.5 * r_c))))
                    gx, gy = polar_to_rkin_xy(r_rk, th_rk)
                    servo_trace.append({"stage": st_idx, "cal_src": c_mid[0].get("source"), "r_rk": round(r_rk, 4), "th_deg": round(math.degrees(th_rk), 2)})

    time.sleep(0.16)
    snap_contact, _ = save_hub_snapshots(hub, f"pick-{kind}-contact", fresh=False)

    # ---- Gate 4: material-specific close ----
    grip_res = sess.call({
        "op": "grip_close",
        "arm": arm_side,
        "goal": g_close,
        "load_thresh": prof["load_thresh"],
        "squeeze": prof["squeeze"],
        "torque_cap": prof["torque_cap"],
    })
    if grip_res.get("aborted"):
        return {"grasped": False, "aborted": grip_res["aborted"]}
    grip_info = grip_res["grip"]

    # ---- Gate 5: shoulder/elbow-UP-FIRST lift into carry ----
    carry_target = CARRY_B if arm_side == "B" else (CARRY_CUP_A if kind == "paper_cup" else CARRY_A)
    lift_wps = safe_lift_for_carry(cur_pos5, carry_target)
    mv_lift = sess.call({
        "op": "move_smooth",
        "arm": arm_side,
        "wps": lift_wps,
        "cruise_speed": 170 if kind == "paper_cup" else 205,
        "tol": 26,
        "vel_tol": 3,
        "grip_cap": prof["torque_cap"],
    })
    if mv_lift.get("aborted"):
        return {"grasped": False, "aborted": mv_lift["aborted"], "grip": grip_info}

    if arm_side == "B":
        # Return Right Arm A smoothly from TRACK_LEFT_CAL_A back to OBS_A before chassis rotation
        sess.call({"op": "move_smooth", "arm": "A", "wps": safe_lift_for_obs(TRACK_LEFT_CAL_A, "A"), "cruise_speed": 185, "tol": 24})

    time.sleep(0.15)
    snap_carry, raw_carry = save_hub_snapshots(hub, f"pick-{kind}-carry")
    sc_after = tp.fuse_and_triangulate_scene(raw_carry["head_rgb"], None, gim_pan, gim_tilt, None, use_yolo=False)
    still_there = any(
        x["kind"] == kind and math.hypot(x["xyz_chassis_m"][0] - cx0, x["xyz_chassis_m"][1] - cy0) <= 0.085
        for x in sc_after["items"]
    )
    jaw_holding = bool(grip_info["stalled"] or grip_info["pos"] >= g_close + 16)
    grasped_ok = bool(jaw_holding and (not still_there or grip_info["pos"] >= g_close + 38))

    if not grasped_ok:
        sess.call({"op": "grip_open", "arm": arm_side, "goal": g_open})
        sess.call({"op": "move_smooth", "arm": arm_side, "wps": safe_lift_for_obs(mv_lift["pos"][:5], arm_side), "cruise_speed": 200, "tol": 24})

    return {
        "grasped": grasped_ok,
        "kind": kind,
        "contact_hit": contact_hit,
        "grip": grip_info,
        "still_on_floor": still_there,
        "carry_pose": carry_target,
        "plan_stats": plan_stats,
        "servo_trace": servo_trace,
        "snapshots": {"before": snap_before, "contact": snap_contact, "carry": snap_carry},
    }


# ---------------------------------------------------------------------------
# 5. Receptacle-Specific Release (High +37cm Bin Drop & Gentle Upright Cup Place)
# ---------------------------------------------------------------------------
def execute_receptacle_release(sess, hub, item_kind, recept_kind, recept_det, arm_side="A"):
    """Execute collision-free release into `black_trash_bin` (27.5 cm tall) or `blue_basket` (8.8 cm tall)
    from either Right Arm A or Left Arm B.
    """
    turret_xy = TURRET_B_CHASSIS_XY if arm_side == "B" else TURRET_A_CHASSIS_XY
    obs_pose = OBS_B if arm_side == "B" else OBS_A
    rx = float((recept_det or {}).get("xyz_chassis_m", RECEPTACLE_STANDOFF[recept_kind] + (0.1,))[0])
    ry = float((recept_det or {}).get("xyz_chassis_m", RECEPTACLE_STANDOFF[recept_kind] + (0.1,))[1])
    dx = rx - turret_xy[0]
    dy = ry - turret_xy[1]
    th_init = max(-0.42, min(0.42, math.atan2(dy, max(0.10, dx)) + (0.0 if arm_side == "B" else 0.08)))

    if recept_kind == "black_trash_bin":
        # 1) High vertical clearance waypoint FIRST (clears 27.5 cm tall bin wall completely!)
        pre_high5, _, _ = solve_arm_ik([0.165, 0.015, 0.175], pitch_deg=-26.0, j5_ticks=aik.J5_NEUTRAL_A, arm_side=arm_side)
        r_drop = max(0.185, min(0.255, math.hypot(dx, dy) - 0.045))
        gx, gy = polar_to_rkin_xy(r_drop, th_init)
        drop_pos5, _, _ = solve_arm_ik([gx, gy, 0.168], pitch_deg=-32.0, j5_ticks=aik.J5_NEUTRAL_A, seed_pos5=pre_high5, arm_side=arm_side)

        mv1 = sess.call({
            "op": "move_smooth",
            "arm": arm_side,
            "wps": [pre_high5, drop_pos5],
            "cruise_speed": 155,
            "acc": 6,
            "tol": 22,
            "grip_cap": ITEM_GRASP_PROFILES[item_kind]["torque_cap"],
        })
        cur5 = mv1["pos"][:5]

        # 2) Live wrist orange-rim / black-cavity visual centering (`u_goal=330, v_goal=242`) for Arm A
        servo_log = []
        if arm_side == "A":
            for k in range(3):
                snap = hub.snapshot(fresh=True, max_wait=1.10, min_advance=2)
                rec_w = tp.detect_receptacles_wrist(snap["rwrist_rgb"], cur5).get("black_trash_bin") or {}
                if not rec_w.get("visible"):
                    break
                du = float(rec_w["uv"][0]) - 330.0
                dv = float(rec_w["uv"][1]) - 242.0
                servo_log.append({"k": k, "uv": rec_w["uv"], "err_px": [round(du, 1), round(dv, 1)]})
                if math.hypot(du, dv) <= 18.0:
                    break
                th_init = max(-0.45, min(0.45, th_init - 0.35 * (du / 396.0)))
                r_drop = max(0.175, min(0.265, r_drop - 0.35 * (dv / 396.0) * 0.22))
                gx, gy = polar_to_rkin_xy(r_drop, th_init)
                drop_pos5, _, _ = solve_arm_ik([gx, gy, 0.168], pitch_deg=-32.0, j5_ticks=aik.J5_NEUTRAL_A, seed_pos5=cur5, arm_side=arm_side)
                tk = sess.call({"op": "move_smooth", "arm": arm_side, "wps": [drop_pos5], "cruise_speed": 140, "acc": 6, "tol": 18})
                if tk.get("aborted"):
                    break
                cur5 = tk["pos"][:5]

        time.sleep(0.14)
        snap_above, _ = save_hub_snapshots(hub, f"drop-{item_kind}-black_bin-above")
        open_goal = GRIP_OPEN_B if arm_side == "B" else (2025 if item_kind in ("water_bottle", "blue_cloth") else 1860)
        op_res = sess.call({"op": "grip_open", "arm": arm_side, "goal": open_goal})
        time.sleep(0.22)
        snap_after, _ = save_hub_snapshots(hub, f"drop-{item_kind}-black_bin-after")

        # 3) Retract HIGH FIRST (`pre_high5`) before folding down to `obs_pose` so jaws never clip the 27.5 cm bin rim!
        sess.call({"op": "move_smooth", "arm": arm_side, "wps": [pre_high5, obs_pose], "cruise_speed": 170, "acc": 6, "tol": 24})
        return {
            "released": True,
            "receptacle": "black_trash_bin",
            "mode": "high_clear_drop",
            "drop_rkin_xyz": [round(gx, 4), round(gy, 4), 0.168],
            "grip_open": op_res.get("grip", {"aborted": op_res.get("aborted")}),
            "servo": servo_log,
            "snapshots": {"above": snap_above, "after": snap_after},
        }

    # --- Blue Basket (`blue_cloth` / `black_block` drop OR `paper_cup` gentle upright placement!) ---
    r_bsk = max(0.140, min(0.215, math.hypot(dx, dy) - 0.075))
    gx, gy = polar_to_rkin_xy(r_bsk, th_init)
    hover_bsk5, _, _ = solve_arm_ik([gx, gy, -0.020], pitch_deg=-74.0, j5_ticks=aik.J5_NEUTRAL_A, arm_side=arm_side)
    mv_b = sess.call({
        "op": "move_smooth",
        "arm": arm_side,
        "wps": [hover_bsk5],
        "cruise_speed": 140 if item_kind == "paper_cup" else 165,
        "acc": 6,
        "tol": 22,
        "grip_cap": ITEM_GRASP_PROFILES[item_kind]["torque_cap"],
    })
    cur5 = mv_b["pos"][:5]

    # Live wrist sky-blue inner tray visual centering (`u_goal=330, v_goal=255`) for Arm A
    servo_log = []
    if arm_side == "A":
        for k in range(3):
            snap = hub.snapshot(fresh=True, max_wait=1.10, min_advance=2)
            rec_w = tp.detect_receptacles_wrist(snap["rwrist_rgb"], cur5).get("blue_basket") or {}
            if not rec_w.get("visible"):
                break
            du = float(rec_w["uv"][0]) - 330.0
            dv = float(rec_w["uv"][1]) - 255.0
            servo_log.append({"k": k, "uv": rec_w["uv"], "err_px": [round(du, 1), round(dv, 1)]})
            if math.hypot(du, dv) <= 20.0:
                break
            th_init = max(-0.45, min(0.45, th_init - 0.32 * (du / 396.0)))
            r_bsk = max(0.125, min(0.225, r_bsk - 0.32 * (dv / 396.0) * 0.20))
            gx, gy = polar_to_rkin_xy(r_bsk, th_init)
            hover_bsk5, _, _ = solve_arm_ik([gx, gy, -0.020], pitch_deg=-74.0, j5_ticks=aik.J5_NEUTRAL_A, seed_pos5=cur5, arm_side=arm_side)
            tk = sess.call({"op": "move_smooth", "arm": arm_side, "wps": [hover_bsk5], "cruise_speed": 140, "acc": 6, "tol": 18})
            if tk.get("aborted"):
                break
            cur5 = tk["pos"][:5]

    z_release = -0.146 if item_kind == "paper_cup" else -0.068
    rel_pos5, _, _ = solve_arm_ik([gx, gy, z_release], pitch_deg=-76.0, j5_ticks=aik.J5_NEUTRAL_A, seed_pos5=cur5, arm_side=arm_side)
    sess.call({
        "op": "move_smooth",
        "arm": arm_side,
        "wps": [rel_pos5],
        "cruise_speed": 135 if item_kind == "paper_cup" else 150,
        "acc": 6,
        "tol": 20,
        "grip_cap": ITEM_GRASP_PROFILES[item_kind]["torque_cap"],
    })
    time.sleep(0.18)
    snap_above, _ = save_hub_snapshots(hub, f"place-{item_kind}-blue_basket-above")

    open_goal = GRIP_OPEN_B if arm_side == "B" else (2020 if item_kind in ("paper_cup", "blue_cloth") else 1840)
    op_res = sess.call({"op": "grip_open", "arm": arm_side, "goal": open_goal})
    time.sleep(0.20)
    snap_after, _ = save_hub_snapshots(hub, f"place-{item_kind}-blue_basket-after")

    # Lift straight vertically up along `-76 deg` FIRST so fingers slide cleanly out before folding!
    up_pos5, _, _ = solve_arm_ik([gx, gy, -0.015], pitch_deg=-75.0, j5_ticks=aik.J5_NEUTRAL_A, seed_pos5=rel_pos5, arm_side=arm_side)
    sess.call({"op": "move_smooth", "arm": arm_side, "wps": safe_lift_for_obs(up_pos5, arm_side), "cruise_speed": 150, "acc": 6, "tol": 24})
    return {
        "released": True,
        "receptacle": "blue_basket",
        "mode": "gentle_upright_place" if item_kind == "paper_cup" else "basket_drop",
        "drop_rkin_xyz": [round(gx, 4), round(gy, 4), z_release],
        "grip_open": op_res.get("grip", {"aborted": op_res.get("aborted")}),
        "servo": servo_log,
        "snapshots": {"above": snap_above, "after": snap_after},
    }


# ---------------------------------------------------------------------------
# 6. CLI Commands (`status` and `run`)
# ---------------------------------------------------------------------------
def cmd_status(args):
    hub = tp.get_hub()
    with mg.open_paramiko() as cl:
        if getattr(args, "clear_stop", False):
            mg.run_remote_py(cl, "import os\ntry: os.remove('/tmp/dora_stop')\nexcept FileNotFoundError: pass\nprint('ok')\n")
        _, out_chk, _ = mg.run_remote_py(cl, "import os; print('1' if os.path.exists('/tmp/dora_stop') else '0')")
        if out_chk.strip() == "1":
            emit_and_exit({"success": False, "status": "emergency_stop_latched", "output": "/tmp/dora_stop is active; pass --clear-stop"}, 1)

        sess = TidySortSession(cl)
        try:
            world = TidyWorldMap()
            if getattr(args, "no_head_scan", False):
                gim = sess.init_info["gimbal"]
                arm_p = sess.init_info["arm_pos6"][:5]
                sc, _ = observe_live(hub, gim[0], gim[1], arm_p, world=world, fresh=True, use_yolo=True)
                scan_log = [{"gaze": "current", "gimbal": gim, "items_count": len(sc["items"])}]
            else:
                scan_log, gim, arm_p = panoramic_head_scan(sess, hub, world, expected_min_items=4)
                sc, _ = observe_live(hub, gim[0], gim[1], arm_p, world=world, fresh=False, use_yolo=True)
            snap_paths, _ = save_hub_snapshots(hub, "tidy-status", fresh=False)
            shut = sess.call({"op": "shutdown", "park_obs_a": False})
        finally:
            sess.close()

    emit_and_exit({
        "success": True,
        "status": "ready",
        "skill": "四物分类整理",
        "battery_v": sess.init_info.get("battery_v"),
        "left_arm_parked_pos6": sess.init_info.get("arm_b_pos6"),
        "world_map": world.snapshot(),
        "detected_count": len(world.items),
        "scan_log": scan_log,
        "snapshots": snap_paths,
        "shutdown": shut,
    })


def cmd_run(args):
    if not args.dry_run and not args.area_clear_confirmed:
        emit_and_exit({"success": False, "output": "Pass --area-clear-confirmed or --dry-run"}, 2)

    hub = tp.get_hub()
    max_items = int(getattr(args, "max_items", 4))
    max_dock_iters = int(getattr(args, "max_dock_iters", 11))

    with mg.open_paramiko() as cl:
        if getattr(args, "clear_stop", False):
            mg.run_remote_py(cl, "import os\ntry: os.remove('/tmp/dora_stop')\nexcept FileNotFoundError: pass\nprint('ok')\n")
        _, out_chk, _ = mg.run_remote_py(cl, "import os; print('1' if os.path.exists('/tmp/dora_stop') else '0')")
        if out_chk.strip() == "1":
            emit_and_exit({"success": False, "status": "emergency_stop_latched", "output": "/tmp/dora_stop is active; pass --clear-stop"}, 1)

        sess = TidySortSession(cl)
        world = TidyWorldMap()
        sess.on_drive_odom = world.integrate_odom
        cleaned_items = []
        cycles = []
        abort_reason = None
        shut = None

        try:
            # Initial panoramic scan from startup doorway/origin to lock all 4 floor items into TidyWorldMap!
            init_scan, gim, arm_p = panoramic_head_scan(sess, hub, world, expected_min_items=max_items)

            if args.dry_run:
                snap_paths, _ = save_hub_snapshots(hub, "tidy-dryrun")
                shut = sess.call({"op": "shutdown", "park_obs_a": True})
                emit_and_exit({
                    "success": True,
                    "dry_run": True,
                    "battery_v": sess.init_info.get("battery_v"),
                    "initial_scan": init_scan,
                    "world_map": world.snapshot(),
                    "planned_items": len(world.items),
                    "snapshots": snap_paths,
                })

            for cyc_idx in range(1, max_items + 3):
                if len(cleaned_items) >= max_items:
                    break

                nxt = world.next_uncleaned_item()
                if nxt is None:
                    # Return near startup heading (0 deg) and re-scan once to verify no remaining items
                    back_yaw = wrap_angle(0.0 - world.ryaw)
                    if abs(back_yaw) >= math.radians(15.0):
                        for part in ([back_yaw * 0.5, back_yaw * 0.5] if abs(back_yaw) > math.radians(82.0) else [back_yaw]):
                            d_r = sess.call({"op": "drive_step", "dx_m": 0.0, "dy_m": 0.0, "dyaw_rad": part})
                            if d_r.get("aborted"):
                                abort_reason = d_r["aborted"]
                                break
                    if abort_reason:
                        break
                    panoramic_head_scan(sess, hub, world, expected_min_items=1)
                    nxt = world.next_uncleaned_item()
                    if nxt is None:
                        break

                kind = nxt["kind"]
                arm_side = ITEM_ARM_SIDE.get(kind, "A")
                recept_kind = nxt["target_receptacle"]
                cyc_log = {
                    "cycle": cyc_idx,
                    "arm": arm_side,
                    "kind": kind,
                    "label_cn": nxt["label_cn"],
                    "target_receptacle": recept_kind,
                    "target_receptacle_cn": tp.ITEM_LABEL_CN[recept_kind],
                    "planned_from_world": nxt["pred_chassis_xy"],
                }

                # 1) Heading-first chassis navigation to target floor item
                nav_item = navigate_heading_first(
                    sess, hub, world,
                    mode="item",
                    target_kind=kind,
                    init_xy=nxt["pred_chassis_xy"],
                    hold_grip=False,
                    max_iters=max_dock_iters,
                    arm_side=arm_side,
                )
                cyc_log["nav_to_item"] = nav_item
                if nav_item.get("aborted"):
                    abort_reason = nav_item["aborted"]
                    cycles.append(cyc_log)
                    break
                if not nav_item.get("arrived"):
                    # Mark unreachable/phantom spot and move to next item rather than getting stuck
                    nxt["world_ref"]["cleaned"] = True
                    cyc_log["skipped"] = nav_item.get("why", "nav_failed")
                    cycles.append(cyc_log)
                    continue

                tgt_det = dict(nav_item["target"])
                if tgt_det.get("axis_yaw_rad") is None and nxt.get("axis_yaw_rad") is not None:
                    tgt_det["axis_yaw_rad"] = nxt["axis_yaw_rad"]

                # 2) Continuous slow visual-servo grasp (with 1 automatic micro-retry if missed)
                grasp_res = execute_continuous_grasp(
                    sess, hub, tgt_det, nav_item["gimbal"][0], nav_item["gimbal"][1], arm_side=arm_side,
                )
                if grasp_res.get("aborted"):
                    abort_reason = grasp_res["aborted"]
                    cyc_log["grasp"] = grasp_res
                    cycles.append(cyc_log)
                    break

                if not grasp_res.get("grasped"):
                    # Re-observe and try one clean retry
                    sc_rt, _ = observe_live(hub, nav_item["gimbal"][0], nav_item["gimbal"][1], (TRACK_LEFT_CAL_A if arm_side == "B" else OBS_A), world=world, fresh=True, use_yolo=True)
                    rt_cands = [x for x in sc_rt["items"] if x["kind"] == kind]
                    if rt_cands:
                        nav_rt = navigate_heading_first(
                            sess, hub, world, mode="item", target_kind=kind,
                            init_xy=rt_cands[0]["xyz_chassis_m"][:2], hold_grip=False, max_iters=5, arm_side=arm_side,
                        )
                        if nav_rt.get("arrived"):
                            grasp_res = execute_continuous_grasp(
                                sess, hub, nav_rt["target"], nav_rt["gimbal"][0], nav_rt["gimbal"][1], arm_side=arm_side,
                            )

                cyc_log["grasp"] = grasp_res
                if grasp_res.get("aborted"):
                    abort_reason = grasp_res["aborted"]
                    cycles.append(cyc_log)
                    break
                if not grasp_res.get("grasped"):
                    nxt["world_ref"]["cleaned"] = True
                    cycles.append(cyc_log)
                    continue

                world.mark_cleaned(kind, tgt_det["xyz_chassis_m"][0], tgt_det["xyz_chassis_m"][1])

                # 3) Back up 8 cm slightly if close to front glass wall before rotating right toward receptacles!
                sess.call({"op": "drive_step", "dx_m": -0.08, "dy_m": 0.0, "dyaw_rad": 0.0})

                # 4) Heading-first navigation to the assigned right-side receptacle (`black_trash_bin` or `blue_basket`)
                rec_xy, _ = world.receptacle_in_chassis(recept_kind)
                nav_rec = navigate_heading_first(
                    sess, hub, world,
                    mode="receptacle",
                    target_kind=recept_kind,
                    init_xy=rec_xy,
                    hold_grip=True,
                    carry_pose=grasp_res["carry_pose"],
                    max_iters=max_dock_iters + 4,
                    arm_side=arm_side,
                )
                cyc_log["nav_to_receptacle"] = nav_rec
                if nav_rec.get("aborted"):
                    abort_reason = nav_rec["aborted"]
                    cycles.append(cyc_log)
                    break
                if not nav_rec.get("arrived") and not ((nav_rec.get("target") or {}).get("visible") and (nav_rec.get("target") or {}).get("source") != "odom_memory"):
                    abort_reason = f"receptacle_not_found_{recept_kind}"
                    cycles.append(cyc_log)
                    break

                # 5) Receptacle-specific drop (high +37cm arc for black_trash_bin) or basket placement
                rel_res = execute_receptacle_release(
                    sess, hub, item_kind=kind, recept_kind=recept_kind, recept_det=nav_rec.get("target"), arm_side=arm_side,
                )
                cyc_log["release"] = rel_res
                cleaned_items.append({
                    "cycle": cyc_idx,
                    "arm": arm_side,
                    "arm_cn": "左臂" if arm_side == "B" else "右臂",
                    "kind": kind,
                    "label_cn": nxt["label_cn"],
                    "target_receptacle": recept_kind,
                    "target_receptacle_cn": tp.ITEM_LABEL_CN[recept_kind],
                    "release_mode": rel_res["mode"],
                    "picked_from_chassis_m": tgt_det["xyz_chassis_m"],
                    "dropped_at_arm_m": rel_res["drop_rkin_xyz"],
                })

                # Back off 10 cm from receptacle before rotating back CCW toward the front workspace for the next item!
                if len(cleaned_items) < max_items:
                    sess.call({"op": "drive_step", "dx_m": -0.10, "dy_m": 0.0, "dyaw_rad": 0.0})

                cyc_log["world_after"] = world.snapshot()
                cycles.append(cyc_log)

            shut = sess.call({"op": "shutdown", "park_obs_a": True})
        finally:
            sess.close()

    ok = len(cleaned_items) > 0 and abort_reason is None
    partial_ok = len(cleaned_items) > 0 and abort_reason is not None
    result_code = (
        "cleaned_all_trash"
        if (ok and len(cleaned_items) >= min(max_items, max(1, len(world.items))))
        else ("partial_cleaned" if (ok or partial_ok) else (abort_reason or "no_trash_found_in_room"))
    )
    fb_path = write_episode_feedback({
        "success": ok or partial_ok,
        "result": result_code,
        "cleaned_count": len(cleaned_items),
        "cleaned_items": cleaned_items,
        "abort_reason": abort_reason,
        "world_final": world.snapshot(),
        "cycles": cycles,
        "shutdown": shut,
    })
    emit_and_exit(
        {
            "success": ok or partial_ok,
            "result": result_code,
            "skill": "清扫垃圾",
            "cleaned_count": len(cleaned_items),
            "cleaned_items": cleaned_items,
            "abort_reason": abort_reason,
            "world_final": world.snapshot(),
            "cycles": cycles,
            "episode_feedback_json": fb_path,
        },
        0 if (ok or partial_ok) else 1,
    )


def main():
    ap = argparse.ArgumentParser(description="4-Item -> 2-Receptacle Autonomous Mobile Sorting Skill")
    sub = ap.add_subparsers(dest="cmd", required=True)
    sub.add_parser("stop")
    st = sub.add_parser("status")
    st.add_argument("--clear-stop", action="store_true")
    st.add_argument("--no-head-scan", action="store_true")
    rn = sub.add_parser("run")
    rn.add_argument("--area-clear-confirmed", action="store_true")
    rn.add_argument("--dry-run", action="store_true")
    rn.add_argument("--clear-stop", action="store_true")
    rn.add_argument("--max-items", type=int, default=4)
    rn.add_argument("--max-dock-iters", type=int, default=11)
    a = ap.parse_args()
    if a.cmd == "stop":
        mg.cmd_stop(a)
    elif a.cmd == "status":
        cmd_status(a)
    elif a.cmd == "run":
        cmd_run(a)


if __name__ == "__main__":
    try:
        main()
    except SystemExit:
        raise
    except Exception as exc:  # noqa: BLE001
        emit_and_exit({"success": False, "output": f"{type(exc).__name__}: {exc}"}, 1)
