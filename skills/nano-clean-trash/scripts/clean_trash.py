#!/usr/bin/env python3
"""clean_trash.py: Full autonomous room trash-cleaning skill (`清扫垃圾` / `nano-clean-trash`)
for the untethered Adora Nano robot.

Workflow (`run`):
  1) Starting from the room doorway, scans the floor using the 2-axis Head RGB camera (`cam6`, gimbal IDs 10/11),
     Right-Wrist Orbbec Gemini 335 RGB-D (`CP1Z842000EX`), Left-Wrist Orbbec Gemini 335 RGB-D (`CP1Z842000W0`),
     and 360-deg omni-chassis rotation to detect floor trash (`black_block` 黑色方块 & `white_paper` 白色纸团)
     outside the open cardboard trash bin (`trash_bin` 小盒子垃圾桶).
  2) Closed-loop omni-directional visual docking parks each trash item into the right-arm 3D stereo grasp sweet spot.
  3) Material-aware 3D closed-loop right-arm grasp (firm clamp for `black_block`, gentle anti-crush clamp + floor-lift
     verification for soft `white_paper`) lifts the trash into a safe folded carry pose (`CARRY_A`).
  4) Searches toward the right side of the room for the open cardboard `trash_bin`, navigates to a collision-free
     standoff in front of the box (`[0.405, -0.235] m`), moves the gripper 11-13 cm clear above the box rim directly
     over the 3D inner cavity center, opens the jaws to drop the trash into the bin, retracts, and repeats until clean.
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
MOBILE_GRASP_SCRIPTS = SKILLS_ROOT / "nano-mobile-grasp" / "scripts"
RIGHT_GRASP_SKILL = SKILLS_ROOT / "nano-right-ground-grasp"

if Path(r"D:\nano控制\NanoPad\lib").exists():
    sys.path.insert(0, r"D:\nano控制\NanoPad\lib")
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(MOBILE_GRASP_SCRIPTS))
sys.path.insert(0, str(RIGHT_GRASP_SKILL / "robot"))
sys.path.insert(0, str(RIGHT_GRASP_SKILL / "scripts"))

import mobile_grasp as mg  # noqa: E402
import multi_cam_locator as mcl  # noqa: E402
import right_ground_grasp as rgg  # noqa: E402
import rkin  # noqa: E402
import trash_perception as tp  # noqa: E402

OBS_A = [2038, 965, 3118, 2644, 2093]
CARRY_A = [2038, 985, 3095, 2580, 2093]
TRACK_FWD_A = [2038, 965, 3118, 2350, 2093]   # raised forward 3D view (0.35..0.90 m floor ahead)
TRACK_NEAR_A = [2038, 965, 3118, 2475, 2093]  # mid-near 3D view (0.28..0.58 m floor ahead)
SCAN_LEFT_A = [1945, 965, 3118, 2360, 2093]
SCAN_RIGHT_A = [2145, 965, 3118, 2360, 2093]

# Left Arm B active floor-scanning, raised forward tracking & carry poses (J1 ~1042 is straight forward; B.j2/j3 rest folded!)
OBS_B = [1042, 1015, 3046, 2680, 2001]
CARRY_B = [1042, 1005, 3046, 2620, 2001]
TRACK_FWD_B = [1042, 1015, 3046, 2370, 2001]  # raised forward 3D view (0.35..0.90 m floor ahead)
TRACK_NEAR_B = [1042, 1015, 3046, 2490, 2001] # mid-near 3D view (0.28..0.58 m floor ahead)
SCAN_LEFT_B = [948, 1015, 3046, 2380, 2001]
SCAN_IN_B = [1120, 1015, 3046, 2380, 2001]
ARM_B_J1_OFFSET = 960  # rkin.Arm('B') mid['1']=1999.5 vs physical B.j1 forward=1039

PERISCOPE_NEAR_A = mg.PERISCOPE_NEAR_A
PERISCOPE_MID_A = mg.PERISCOPE_MID_A

# Left Arm B is DISABLED by default when hardware-offline/faulty (`NANO_ENABLE_LEFT_ARM=1` to re-enable)
ENABLE_LEFT_ARM = os.environ.get("NANO_ENABLE_LEFT_ARM", "0") == "1"

# Proven docking sweet spots for Right Arm A (`y = -0.222`) and Left Arm B (`y = +0.200`, keeping B.j1 ~980..1060 well inside lo=922)
# Dock ~4.0 cm closer (`0.324 m`) so Right Arm A keeps elbow folded inward with minimal cantilevered shoulder load!
TRASH_DOCK_X = 0.324
TRASH_DOCK_Y = -0.222
LEFT_TRASH_DOCK_X = 0.324
LEFT_TRASH_DOCK_Y = 0.200
TRASH_SWEET_TOL_M = 0.016

# Fixed around-the-robot layout priors in startup world frame (`+X` start-front, `-Y` start-right, `+Y` start-left):
FIXED_RIGHT_BIN_WORLD_XY = [0.08, -0.58]
FIXED_LEFT_PAPER_WORLD_XY = [0.10, 0.58]

# Centered standoff & wrist-RGB bullseye for dropping dead-center into the right-side open cardboard trash box
BIN_DOCK_X = 0.352
BIN_DOCK_Y = -0.232
LEFT_BIN_DOCK_X = 0.352
LEFT_BIN_DOCK_Y = 0.205
BIN_SWEET_TOL_M = 0.028
BIN_LOCK_TOL_M = 0.044
BIN_EMA_ALPHA = 0.45
BIN_DROP_BULLSEYE_U = 326.0  # centered on single-lens wrist RGB gripper (`385 -> 326` shifts drop +4.0 cm RIGHT to box center!)
BIN_DROP_BULLSEYE_V = 286.0  # pulled back 1.0 cm (`306 -> 286`) so items drop cleanly inside box without overshooting far rim!

GRIP_OPEN = 1755
GRIP_CLOSE_HARD = 990
GRIP_CLOSE_PAPER = 990
# Left Arm B gripper EEPROM limits: lo=2027 (closed), open rest=2715..2735, hi=3207
GRIP_OPEN_B = 2735
GRIP_CLOSE_HARD_B = 2042
GRIP_CLOSE_PAPER_B = 2042
# Extra radial pullback & lateral offset (m) per trash kind, evaluated strictly at calibrated OBS_A (J1=2038).
# Photo-calibrated across ep-111513/111900 (white_paper) and ep-112659/112840/113013/113331 (black_block):
#   - black_block: TRIM=0.031 puts pinch line dead-center radially on block (matching 112825 v=395);
#                  TAN_EXTRA=0.025 (at clean OBS_A, without Gate-1 fake shift) places fixed finger 10 mm clear of block left face.
#   - white_paper: TRIM=0.038 pulls 111458 back 1.3 cm onto 111649's winning straddle center;
#                  TAN_EXTRA=0.021 places fixed finger cleanly on the +Y side of a 5-6 cm paper ball.
FLOOR_GRASP_TRIM_M = {
    "black_block": float(os.environ.get("NANO_GRASP_TRIM_BLOCK_M", "0.027")),
    "white_paper": float(os.environ.get("NANO_GRASP_TRIM_PAPER_M", "0.033")),
}
FLOOR_GRASP_TAN_EXTRA_M = {
    "white_paper": float(os.environ.get("NANO_GRASP_TAN_PAPER_M", "-0.017")),
    "black_block": float(os.environ.get("NANO_GRASP_TAN_BLOCK_M", "-0.020")),
}
GRIP_CLOSE_HARD = 990
GRIP_CLOSE_PAPER = 990


def emit_and_exit(obj, code=0):
    print(json.dumps(obj, ensure_ascii=False))
    sys.exit(code)


def save_clean_snapshots(tag, raw_bundle=None):
    OUT.mkdir(parents=True, exist_ok=True)
    if raw_bundle is None:
        return mg.save_3cam_snapshots(tag, out_dir=OUT)
    stamp = time.strftime("%Y%m%d-%H%M%S")
    paths = {}
    if raw_bundle.get("head_jpg"):
        p = OUT / f"{stamp}-{tag}-head.jpg"
        p.write_bytes(raw_bundle["head_jpg"])
        paths["head"] = str(p)
    else:
        paths["head"] = f"unavailable: {raw_bundle.get('head_err', 'no_frame')}"
    for k in ("rwrist", "lwrist"):
        tup = raw_bundle.get(k)
        if tup is not None and len(tup) >= 2 and tup[1]:
            p = OUT / f"{stamp}-{tag}-{k}.jpg"
            p.write_bytes(tup[1])
            paths[k] = str(p)
        else:
            paths[k] = f"unavailable: {raw_bundle.get(k + '_err', 'no_frame')}"
    return paths, {}, raw_bundle


def write_episode_feedback(payload):
    EPISODES_DIR.mkdir(parents=True, exist_ok=True)
    stamp = time.strftime("%Y%m%d-%H%M%S")
    ep_id = f"clean-ep-{stamp}"
    fb = {
        "contract_version": "1.0.0",
        "skill": "nano-clean-trash",
        "skill_name_cn": "清扫垃圾",
        "episode_id": ep_id,
        "timestamp": time.strftime("%Y-%m-%dT%H:%M:%S+08:00"),
        **payload,
    }
    p = EPISODES_DIR / f"{ep_id}-feedback.json"
    p.write_text(json.dumps(fb, ensure_ascii=False, indent=2), encoding="utf-8")
    return str(p)


class CleanTrashSession:
    """Persistent SSH session keeping BOTH `PORT_BASE` (omni-wheels 7,8,9 + gimbal 10,11) AND
    `PORT_A` (right arm 1..6) open simultaneously across multiple search -> dock -> grasp -> carry -> bin-drop cycles.
    Enforces strict wheel zero-speed & zero-torque interlocks before every arm grasp/drop motion.
    """

    def __init__(self, cl):
        sts_src = (RIGHT_GRASP_SKILL / "robot" / "sts.py").read_text(encoding="utf-8")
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
ARM_CAPS = [700, 620, 520, 500, 500, 350]
IDS = [1, 2, 3, 4, 5]

def retry(fn, *a):
    for k in range(4):
        try:
            return fn(*a)
        except Exception:
            if k == 3:
                raise
            time.sleep(0.02)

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
    time.sleep(0.05)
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

def arm_enable_6(b_arm):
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
    retry(b_arm.w2, 6, sts.TORQUE_LIMIT, 380)
    if retry(b_arm.r1, 6, sts.TORQUE_ENABLE) != 1:
        retry(b_arm.w2, 6, sts.GOAL_POS, pos0[5])
        retry(b_arm.w1, 6, sts.TORQUE_ENABLE, 1)
    return pos0

def move_wait(bus, wps, step_div=11, dt=0.038, tol=24, vel_tol=3, max_wait=4.5, contact_guard=False, thresh=170, cruise_speed=None):
    # Hardware-interpolated 1 kHz smooth trapezoidal motion (ACC=8 + coordinated per-joint GOAL_SPEED)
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
        base_ld = [sts.signed(retry(bus.r2, i, sts.PRESENT_LOAD), 10) for i in (2, 3, 4)] if contact_guard else None
        for idx, i in enumerate(IDS):
            spd_i = max(42, min(310, int(round(base_spd * deltas[idx] / max(max_d, 1)))))
            retry(bus.w1, i, sts.ACC, 6)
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
                cur_ld = [sts.signed(retry(bus.r2, i, sts.PRESENT_LOAD), 10) for i in (2, 3, 4)]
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
lock_l = None
if {ENABLE_LEFT_ARM!r}:
    try:
        lock_l = open("/tmp/dora-control-armb.lock", "w")
        fcntl.flock(lock_l, fcntl.LOCK_EX | fcntl.LOCK_NB)
        b_left = sts.Bus({mg.PORT_B!r}).__enter__()
        arm_b_init = [retry(b_left.r2, i, 56) for i in range(1, 6)]
    except Exception:
        if b_left is not None:
            try: b_left.__exit__()
            except Exception: pass
        b_left = None

CAPS_B = [500, 480, 320, 420, 400, 480]  # gentle torque cap on Left Arm B J3 (320) + firm gripper J6 (480)
def arm_b_enable_5(bus):
    p5 = [retry(bus.r2, i, sts.PRESENT_POS) for i in IDS]
    for idx, i in enumerate(IDS):
        retry(bus.w2, i, sts.TORQUE_LIMIT, CAPS_B[idx])
        retry(bus.w1, i, sts.ACC, 12)
        retry(bus.w2, i, sts.GOAL_SPEED, 0)
        retry(bus.w2, i, sts.GOAL_POS, p5[idx])
        retry(bus.w1, i, sts.TORQUE_ENABLE, 1)
    return p5

def arm_b_enable_6(bus):
    p6 = [retry(bus.r2, i, sts.PRESENT_POS) for i in range(1, 7)]
    for idx, i in enumerate(range(1, 7)):
        retry(bus.w2, i, sts.TORQUE_LIMIT, CAPS_B[idx])
        retry(bus.w1, i, sts.ACC, 12)
        retry(bus.w2, i, sts.GOAL_SPEED, 0)
        retry(bus.w2, i, sts.GOAL_POS, p6[idx])
        retry(bus.w1, i, sts.TORQUE_ENABLE, 1)
    return p6

def arm_b_release_1_5(bus):
    if bus is None:
        return
    for i in range(1, 6):
        try: retry(bus.w1, i, sts.TORQUE_ENABLE, 0)
        except Exception: pass

def arm_b_release_all(bus):
    if bus is None:
        return
    for i in range(1, 7):
        try: retry(bus.w1, i, sts.TORQUE_ENABLE, 0)
        except Exception: pass

def select_arm_bus(arm_name):
    if arm_name == "B":
        if b_left is None:
            raise RuntimeError("Left Arm B serial bus unavailable")
        return b_left
    return b_arm

def safe_lift_wps(cur5, goal5):
    c = [int(v) for v in cur5[:5]]
    g = [int(v) for v in goal5[:5]]
    # Elbow/shoulder-first floor-safe lift: hold wrist j4 (c[3]) & base j1 (c[0]) FIXED until arm is lifted high!
    if (c[1] > 1650 or c[2] < 2650) and (g[1] < c[1] - 120 or g[2] > c[2] + 120):
        wp1 = [c[0], max(1450, c[1] - 820), min(2980, c[2] + 720), c[3], c[4]]
        wp2 = [c[0], min(1350, max(g[1], 1150)), max(2950, min(g[2], 3080)), c[3], g[4]]
        return [wp1, wp2, g]
    return [g]

try:
    for sid in WHEEL_IDS:
        if retry(b_base.r1, sid, 33) != 1:
            retry(b_base.w1, sid, 40, 0)
            retry(b_base.w1, sid, 33, 1)
    stop_wheels(b_base)
    g0 = [retry(b_base.r2, 10, 56), retry(b_base.r2, 11, 56)]
    a0 = [retry(b_arm.r2, i, 56) for i in range(1, 6)]
    print("RPC:" + json.dumps({{"ready": True, "gimbal": g0, "arm_pos5": a0, "arm_b_pos5": arm_b_init}}), flush=True)

    stream_active = False
    stream_deadline = 0.0
    stream_last_t = 0.0
    stream_ox = 0.0
    stream_oy = 0.0
    stream_oyaw = 0.0
    stream_tick_n = 0
    stream_hold_b = False
    stdin_buf = bytearray()
    stdin_eof = False

    def sample_stream_odom():
        global stream_last_t, stream_ox, stream_oy, stream_oyaw
        if not stream_active:
            return
        now_s = time.monotonic()
        dt_s = max(0.0, min(0.35, now_s - stream_last_t))
        stream_last_t = now_s
        if dt_s > 1e-4:
            sp_s = {{sid: dec_speed(retry(b_base.r2, sid, 58)) for sid in WHEEL_IDS}}
            fx_s, fy_s, fw_s = body_vel(sp_s)
            stream_ox += fx_s * dt_s
            stream_oy += fy_s * dt_s
            stream_oyaw += fw_s * dt_s

    def pop_stream_odom():
        global stream_ox, stream_oy, stream_oyaw
        sample_stream_odom()
        od_out = [round(stream_ox, 4), round(stream_oy, 4), round(math.degrees(stream_oyaw), 2)]
        stream_ox = stream_oy = stream_oyaw = 0.0
        return od_out

    def halt_stream(release_servos=True):
        global stream_active
        od_out = pop_stream_odom() if stream_active else [0.0, 0.0, 0.0]
        s_ok = stop_wheels(b_base)
        stream_active = False
        if release_servos:
            for sid in (10, 11):
                try: retry(b_base.w1, sid, sts.TORQUE_ENABLE, 0)
                except Exception: pass
            for sid in (1, 4):
                try: retry(b_arm.w1, sid, sts.TORQUE_ENABLE, 0)
                except Exception: pass
            if stream_hold_b:
                arm_b_release_1_5(b_left)
            else:
                arm_b_release_all(b_left)
        return od_out, s_ok

    while not stdin_eof:
        while b"\\n" not in stdin_buf:
            rdy, _, _ = select.select([0], [], [], 0.055 if stream_active else 0.45)
            if stream_active:
                sample_stream_odom()
                if time.monotonic() > stream_deadline or os.path.exists("/tmp/dora_stop"):
                    halt_stream(release_servos=True)
            if rdy:
                chunk = os.read(0, 8192)
                if not chunk:
                    stdin_eof = True
                    break
                stdin_buf.extend(chunk)
        if stdin_eof and b"\\n" not in stdin_buf:
            break
        nl_idx = stdin_buf.find(b"\\n")
        raw_line = bytes(stdin_buf[:nl_idx]).decode("utf-8", errors="replace")
        del stdin_buf[:nl_idx + 1]
        line = raw_line.strip()
        if not line:
            continue
        cmd = json.loads(line)
        op = cmd.get("op")
        if os.path.exists("/tmp/dora_stop") and op not in ("shutdown",):
            halt_stream(release_servos=True)
            print("RPC:" + json.dumps({{"aborted": "dora_stop_latched"}}), flush=True)
            continue
        if stream_active and op not in ("drive_track_tick", "stop_stream_drive"):
            halt_stream(release_servos=False)

        if op == "drive_track_tick":
            hold_a = bool(cmd.get("hold_grip_a", False))
            hold_b = bool(cmd.get("hold_grip_b", False))
            stream_hold_b = hold_b
            od_now = pop_stream_odom()
            if stream_tick_n % 6 == 0:
                volt = min(retry(b_base.r1, sid, 62) for sid in WHEEL_IDS) / 10.0
                max_tmp = max(retry(b_base.r1, sid, 63) for sid in WHEEL_IDS)
                if volt < 10.5 or max_tmp >= 53:
                    halt_stream(release_servos=True)
                    print("RPC:" + json.dumps({{"aborted": f"power_or_temp_v{{volt}}_t{{max_tmp}}", "odom": od_now}}), flush=True)
                    continue
            vx_c = max(-0.14, min(0.14, float(cmd.get("vx", 0.0))))
            vy_c = max(-0.12, min(0.12, float(cmd.get("vy", 0.0))))
            wz_c = max(-0.36, min(0.36, float(cmd.get("wz", 0.0))))
            rates_c = wheel_rates(vx_c, vy_c, wz_c)
            if not stream_active:
                for sid in WHEEL_IDS: retry(b_base.w1, sid, 40, 1)
                stream_active = True
                stream_last_t = time.monotonic()
            for sid in WHEEL_IDS:
                retry(b_base.w2, sid, 46, enc_speed(rates_c[sid]))
            stream_deadline = time.monotonic() + 1.40
            stream_tick_n += 1

            # Non-blocking real-time Head Gimbal tracking while rolling!
            p10 = retry(b_base.r2, 10, 56)
            p11 = retry(b_base.r2, 11, 56)
            g10 = max(1780, min(2340, int(cmd.get("pan", p10))))
            g11 = max(2075, min(2400, int(cmd.get("tilt", p11))))
            if abs(g10 - p10) >= 8 or abs(g11 - p11) >= 8:
                n10 = p10 + max(-52, min(52, g10 - p10))
                n11 = p11 + max(-42, min(42, g11 - p11))
                for sid, gv in ((10, n10), (11, n11)):
                    retry(b_base.w1, sid, sts.ACC, 14)
                    retry(b_base.w2, sid, sts.GOAL_SPEED, 250)
                    retry(b_base.w2, sid, sts.GOAL_POS, gv)
                    retry(b_base.w1, sid, sts.TORQUE_ENABLE, 1)

            # Non-blocking real-time Dual-Wrist tracking (pan j1 + pitch j4; B.j2/j3 stay at 0 torque so B.j3 stays cool!)
            pa_goal = None if hold_a else cmd.get("pose_a")
            pb_goal = None if hold_b else cmd.get("pose_b")
            a_cur = [retry(b_arm.r2, i, 56) for i in range(1, 6)]
            if pa_goal:
                for idx, sid in ((0, 1), (3, 4)):
                    dv = int(pa_goal[idx]) - a_cur[idx]
                    if abs(dv) >= 10:
                        nv = a_cur[idx] + max(-120, min(120, dv))
                        retry(b_arm.w1, sid, sts.ACC, 18)
                        retry(b_arm.w2, sid, sts.GOAL_SPEED, 360)
                        retry(b_arm.w2, sid, sts.TORQUE_LIMIT, 550)
                        retry(b_arm.w1, sid, sts.TORQUE_ENABLE, 1)
                        retry(b_arm.w2, sid, sts.GOAL_POS, nv)
            b_cur = arm_b_init
            if b_left is not None:
                try:
                    b_cur = [retry(b_left.r2, i, 56) for i in range(1, 6)]
                    if pb_goal:
                        for idx, sid in ((0, 1), (3, 4)):
                            dv = int(pb_goal[idx]) - b_cur[idx]
                            if abs(dv) >= 10:
                                nv = b_cur[idx] + max(-120, min(120, dv))
                                retry(b_left.w1, sid, sts.ACC, 18)
                                retry(b_left.w2, sid, sts.GOAL_SPEED, 340)
                                retry(b_left.w2, sid, sts.TORQUE_LIMIT, 460)
                                retry(b_left.w1, sid, sts.TORQUE_ENABLE, 1)
                                retry(b_left.w2, sid, sts.GOAL_POS, nv)
                        for sid_idle in (2, 3, 5):
                            try: retry(b_left.w1, sid_idle, sts.TORQUE_ENABLE, 0)
                            except Exception: pass
                except Exception:
                    pass
            print("RPC:" + json.dumps({{
                "moved": True, "streaming": True, "odom": od_now,
                "cmd_vel": [round(vx_c, 4), round(vy_c, 4), round(wz_c, 4)],
                "gimbal": [p10, p11], "arm_pos5": a_cur, "arm_b_pos5": b_cur,
            }}), flush=True)

        elif op == "stop_stream_drive":
            stream_hold_b = bool(cmd.get("hold_grip_b", False))
            od_end, s_ok = halt_stream(release_servos=bool(cmd.get("release_servos", False)))
            time.sleep(0.10)
            p10 = retry(b_base.r2, 10, 56)
            p11 = retry(b_base.r2, 11, 56)
            a_cur = [retry(b_arm.r2, i, 56) for i in range(1, 6)]
            b_cur = arm_b_init
            if b_left is not None:
                try: b_cur = [retry(b_left.r2, i, 56) for i in range(1, 6)]
                except Exception: pass
            print("RPC:" + json.dumps({{
                "stopped": s_ok, "odom": od_end,
                "gimbal": [p10, p11], "arm_pos5": a_cur, "arm_b_pos5": b_cur,
            }}), flush=True)

        elif op == "set_arm_pose":
            stop_wheels(b_base)
            arm_nm = cmd.get("arm", "A")
            t_bus = select_arm_bus(arm_nm)
            cur_p = arm_b_enable_6(t_bus)[:5] if arm_nm == "B" else arm_enable_6(t_bus)[:5]
            res = move_wait(t_bus, safe_lift_wps(cur_p, cmd["pose5"]), step_div=10, dt=0.036, tol=24, vel_tol=3)
            if not cmd.get("keep_torque", False):
                for i in range(1, 6):
                    try: retry(t_bus.w1, i, sts.TORQUE_ENABLE, 0)
                    except Exception: pass
            g_now = [retry(b_base.r2, 10, 56), retry(b_base.r2, 11, 56)]
            print("RPC:" + json.dumps({{"arm_pos5": res["pos"][:5], "gimbal": g_now, "arrived": res["arrived"]}}), flush=True)

        elif op == "release_joints_keep_grip":
            t_bus = select_arm_bus(cmd.get("arm", "A"))
            for i in range(1, 6):
                try: retry(t_bus.w1, i, sts.TORQUE_ENABLE, 0)
                except Exception: pass
            print("RPC:" + json.dumps({{"released_1_5": True}}), flush=True)

        elif op == "set_dual_scan_pose":
            stop_wheels(b_base)
            hold_a = bool(cmd.get("hold_grip_a", False))
            hold_b = bool(cmd.get("hold_grip_b", False))
            # 1) Move Head Gimbal
            cur10 = retry(b_base.r2, 10, 56)
            cur11 = retry(b_base.r2, 11, 56)
            goal10 = max(1780, min(2340, int(cmd.get("pan", cur10))))
            goal11 = max(2075, min(2400, int(cmd.get("tilt", cur11))))
            s10 = max(1770, min(2355, cur10))
            s11 = max(2055, min(2415, cur11))
            for sid, s_pos in ((10, s10), (11, s11)):
                retry(b_base.w1, sid, sts.ACC, 12)
                retry(b_base.w2, sid, sts.GOAL_SPEED, 260)
                retry(b_base.w2, sid, sts.GOAL_POS, s_pos)
                retry(b_base.w1, sid, sts.TORQUE_ENABLE, 1)

            # 2) Simultaneously interpolate Head Gimbal + any non-carrying wrist!
            pose_a = None if hold_a else cmd.get("pose_a")
            pose_b = None if hold_b else cmd.get("pose_b")
            cur_a = arm_enable_6(b_arm)[:5] if pose_a else None
            if cur_a and pose_a and (cur_a[1] > 1650 or cur_a[2] < 2650) and (pose_a[1] < cur_a[1] - 120 or pose_a[2] > cur_a[2] + 120):
                move_wait(b_arm, safe_lift_wps(cur_a, pose_a), step_div=10, dt=0.038, tol=24, vel_tol=3)
                cur_a = [retry(b_arm.r2, i, 56) for i in IDS]
            cur_b = None
            if pose_b and b_left is not None:
                try:
                    cur_b = arm_b_enable_5(b_left)
                except Exception:
                    cur_b = None

            max_d = max(
                abs(goal10 - s10),
                abs(goal11 - s11),
                max((abs(a - b) for a, b in zip(cur_a, pose_a)), default=0) if (cur_a and pose_a) else 0,
                max((abs(a - b) for a, b in zip(cur_b, pose_b)), default=0) if (cur_b and pose_b) else 0,
            )
            steps = max(1, min(22, max_d // 14))
            aborted_stop = False
            for k in range(1, steps + 1):
                if os.path.exists("/tmp/dora_stop"):
                    aborted_stop = True
                    break
                frac = k / steps
                retry(b_base.w2, 10, sts.GOAL_POS, int(round(s10 + (goal10 - s10) * frac)))
                retry(b_base.w2, 11, sts.GOAL_POS, int(round(s11 + (goal11 - s11) * frac)))
                if cur_a and pose_a:
                    for idx, sid in enumerate(IDS):
                        retry(b_arm.w2, sid, sts.GOAL_POS, int(round(cur_a[idx] + (pose_a[idx] - cur_a[idx]) * frac)))
                if cur_b and pose_b and b_left is not None:
                    for idx, sid in enumerate(IDS):
                        try: retry(b_left.w2, sid, sts.GOAL_POS, int(round(cur_b[idx] + (pose_b[idx] - cur_b[idx]) * frac)))
                        except Exception: pass
                time.sleep(0.030)
            p10_prev = retry(b_base.r2, 10, 56)
            p11_prev = retry(b_base.r2, 11, 56)
            for _ in range(10):
                time.sleep(0.035)
                p10 = retry(b_base.r2, 10, 56)
                p11 = retry(b_base.r2, 11, 56)
                if abs(p10 - p10_prev) <= 3 and abs(p11 - p11_prev) <= 3 and abs(p10 - goal10) <= 18:
                    break
                p10_prev, p11_prev = p10, p11
            time.sleep(0.18)  # flush cam6 pipeline so frame matches settled gimbal encoders!
            p10 = retry(b_base.r2, 10, 56)
            p11 = retry(b_base.r2, 11, 56)
            retry(b_base.w1, 10, sts.TORQUE_ENABLE, 0)
            retry(b_base.w1, 11, sts.TORQUE_ENABLE, 0)
            if not cmd.get("keep_torque_a", False) and not hold_a:
                for i in range(1, 6):
                    try: retry(b_arm.w1, i, sts.TORQUE_ENABLE, 0)
                    except Exception: pass
            if hold_b:
                arm_b_release_1_5(b_left)  # keep B.j6 gripper locked holding trash, B.j1..j5 cool at 0 torque!
            else:
                arm_b_release_all(b_left)
            a_end = [retry(b_arm.r2, i, 56) for i in range(1, 6)]
            b_end = arm_b_init
            if b_left is not None:
                try: b_end = [retry(b_left.r2, i, 56) for i in range(1, 6)]
                except Exception: pass
            print("RPC:" + json.dumps({{
                "gimbal": [p10, p11],
                "arm_pos5": a_end,
                "arm_b_pos5": b_end,
                "aborted": "dora_stop_latched" if aborted_stop else None,
            }}), flush=True)

        elif op == "set_gimbal_pose":
            cur10 = retry(b_base.r2, 10, 56)
            cur11 = retry(b_base.r2, 11, 56)
            goal10 = max(1780, min(2340, int(cmd.get("pan", cur10))))
            goal11 = max(2075, min(2400, int(cmd.get("tilt", cur11))))
            s10 = max(1770, min(2355, cur10))
            s11 = max(2055, min(2415, cur11))
            for sid, s_pos in ((10, s10), (11, s11)):
                retry(b_base.w1, sid, sts.ACC, 10)
                retry(b_base.w2, sid, sts.GOAL_SPEED, 220)
                retry(b_base.w2, sid, sts.GOAL_POS, s_pos)
                retry(b_base.w1, sid, sts.TORQUE_ENABLE, 1)
            steps = max(1, max(abs(goal10 - s10), abs(goal11 - s11)) // 12)
            aborted_stop = False
            for k in range(1, steps + 1):
                if os.path.exists("/tmp/dora_stop"):
                    aborted_stop = True
                    break
                retry(b_base.w2, 10, sts.GOAL_POS, int(round(s10 + (goal10 - s10) * (k / steps))))
                retry(b_base.w2, 11, sts.GOAL_POS, int(round(s11 + (goal11 - s11) * (k / steps))))
                time.sleep(0.028)
            time.sleep(0.16)
            p10 = retry(b_base.r2, 10, 56)
            p11 = retry(b_base.r2, 11, 56)
            if aborted_stop or cmd.get("release", False):
                retry(b_base.w1, 10, sts.TORQUE_ENABLE, 0)
                retry(b_base.w1, 11, sts.TORQUE_ENABLE, 0)
            print("RPC:" + json.dumps({{"gimbal": [p10, p11], "aborted": "dora_stop_latched" if aborted_stop else None}}), flush=True)

        elif op == "drive_step":
            dx = float(cmd.get("dx_m", 0.0))
            dy = float(cmd.get("dy_m", 0.0))
            dyaw = float(cmd.get("dyaw_rad", 0.0))
            L = math.hypot(dx, dy)
            if L < 0.004 and abs(dyaw) < math.radians(1.2):
                print("RPC:" + json.dumps({{"moved": False, "odom": [0.0, 0.0, 0.0], "stop_confirmed": True}}), flush=True)
                continue
            volt = min(retry(b_base.r1, sid, 62) for sid in WHEEL_IDS) / 10.0
            max_tmp = max(retry(b_base.r1, sid, 63) for sid in WHEEL_IDS)
            if volt < 10.5 or max_tmp >= 53:
                stop_wheels(b_base)
                print("RPC:" + json.dumps({{"aborted": f"power_or_temp_v{{volt}}_t{{max_tmp}}"}}), flush=True)
                continue
            if abs(dyaw) >= math.radians(1.5) and L < 0.005:
                max_wz = 0.45 if abs(dyaw) >= math.radians(28.0) else 0.18
                wz_cmd = math.copysign(min(max_wz, max(0.08, abs(dyaw) * 0.72)), dyaw)
                vx_cmd, vy_cmd = 0.0, 0.0
                target_rot = abs(dyaw) / 0.83
                tmax = min(22.0, target_rot / abs(wz_cmd) * 1.6 + 1.0)
                mode_kind = "rotate"
            else:
                spd = 0.030 if L < 0.085 else (0.048 if L < 0.32 else 0.092)
                vx_cmd = spd * (dx / max(L, 1e-6))
                vy_cmd = spd * (dy / max(L, 1e-6))
                wz_cmd = 0.0
                tmax = min(9.5, (L / spd) * 1.6 + 1.0)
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
                    time.sleep(0.045)
                    now = time.monotonic()
                    dt = now - last
                    last = now
                    if os.path.exists("/tmp/dora_stop"):
                        why = "dora_stop"
                        break
                    sp = {{sid: dec_speed(retry(b_base.r2, sid, 58)) for sid in WHEEL_IDS}}
                    fx, fy, fw = body_vel(sp)
                    ox += fx * dt; oy += fy * dt; oyaw += fw * dt
                    if mode_kind == "rotate" and abs(oyaw) >= target_rot - 0.012:
                        break
                    if mode_kind == "translate" and math.hypot(ox, oy) >= L - 0.003:
                        break
                    if now - t0 >= tmax:
                        why = "step_timeout"
                        break
            finally:
                stop_ok = stop_wheels(b_base)
            time.sleep(0.16)
            print("RPC:" + json.dumps({{
                "moved": True, "mode": mode_kind, "why": why,
                "cmd": [round(dx, 4), round(dy, 4), round(math.degrees(dyaw), 2)],
                "odom": [round(ox, 4), round(oy, 4), round(math.degrees(oyaw), 2)],
                "stop_confirmed": stop_ok,
            }}), flush=True)

        elif op == "arm_enable_and_open":
            stop_ok = stop_wheels(b_base)
            arm_nm = cmd.get("arm", "A")
            t_bus = select_arm_bus(arm_nm)
            pos6 = arm_b_enable_6(t_bus) if arm_nm == "B" else arm_enable_6(t_bus)
            g_open = int(cmd.get("grip_open", 2735 if arm_nm == "B" else 1755))
            if pos6[5] < g_open - 35:
                retry(t_bus.w2, 6, sts.GOAL_POS, g_open)
                t0 = time.monotonic()
                prev6 = pos6[5]
                while time.monotonic() - t0 < 1.6:
                    time.sleep(0.032)
                    p6 = retry(t_bus.r2, 6, sts.PRESENT_POS)
                    if p6 >= g_open - 35 and abs(p6 - prev6) <= 3:
                        break
                    prev6 = p6
                pos6 = read_pos6(t_bus)
            print("RPC:" + json.dumps({{"wheels_stopped": stop_ok, "pos": pos6}}), flush=True)

        elif op == "move_wait":
            stop_wheels(b_base)
            arm_nm = cmd.get("arm", "A")
            t_bus = select_arm_bus(arm_nm)
            if cmd.get("ensure_enabled", False):
                if arm_nm == "B":
                    arm_b_enable_6(t_bus)
                else:
                    arm_enable_6(t_bus)
            res = move_wait(
                t_bus, cmd["wps"],
                step_div=cmd.get("step_div", 10),
                dt=cmd.get("dt", 0.038),
                tol=cmd.get("tol", 24),
                vel_tol=cmd.get("vel_tol", 3),
                max_wait=cmd.get("max_wait", 4.5),
                contact_guard=cmd.get("contact_guard", False),
                thresh=cmd.get("thresh", 170),
                cruise_speed=cmd.get("cruise_speed"),
            )
            print("RPC:" + json.dumps(res), flush=True)

        elif op == "close_trash_grip":
            arm_nm = cmd.get("arm", "A")
            t_bus = select_arm_bus(arm_nm)
            g_goal = int(cmd["goal"])
            is_soft = bool(cmd.get("soft", False))
            load_thresh = 45 if is_soft else 65
            step_sz = 24 if is_soft else 32
            g_cur = retry(t_bus.r2, 6, sts.PRESENT_POS)
            p6_prev = g_cur
            stall = 0
            p6 = g_cur
            ld6 = 0
            v6 = 0
            for _ in range(58):
                step = max(-step_sz, min(step_sz, g_goal - g_cur))
                g_cur += step
                retry(t_bus.w2, 6, sts.GOAL_POS, g_cur)
                time.sleep(0.040)
                p6 = retry(t_bus.r2, 6, sts.PRESENT_POS)
                ld6 = sts.signed(retry(t_bus.r2, 6, sts.PRESENT_LOAD), 10)
                v6 = abs(p6 - p6_prev)
                p6_prev = p6
                if v6 <= 2 and ((abs(p6 - g_cur) >= (16 if is_soft else 22) and abs(ld6) >= load_thresh) or abs(p6 - g_goal) <= 12):
                    stall += 1
                else:
                    stall = 0
                if stall >= (3 if is_soft else 4):
                    break
            squeeze = 26 if is_soft else 38
            hold_target = max(g_goal, p6 - squeeze)
            retry(t_bus.w2, 6, sts.GOAL_POS, hold_target)
            time.sleep(0.08)
            p6 = retry(t_bus.r2, 6, sts.PRESENT_POS)
            ld6 = sts.signed(retry(t_bus.r2, 6, sts.PRESENT_LOAD), 10)
            min_hold_pos = (g_goal + 18) if is_soft else (g_goal + 36)
            stalled = bool(stall >= 3 or (p6 >= min_hold_pos and abs(ld6) >= (30 if is_soft else 50)))
            print("RPC:" + json.dumps({{"pos": read_pos6(t_bus), "grip": {{"stalled": stalled, "pos": p6, "load": ld6, "hold_target": hold_target}}}}), flush=True)

        elif op == "open_grip_wait":
            stop_wheels(b_base)
            arm_nm = cmd.get("arm", "A")
            t_bus = select_arm_bus(arm_nm)
            g_open = int(cmd.get("goal", 2735 if arm_nm == "B" else 1755))
            retry(t_bus.w2, 6, sts.GOAL_POS, g_open)
            prev6 = retry(t_bus.r2, 6, sts.PRESENT_POS)
            t0 = time.monotonic()
            p6 = prev6
            while time.monotonic() - t0 < 2.0:
                time.sleep(0.035)
                p6 = retry(t_bus.r2, 6, sts.PRESENT_POS)
                if p6 >= g_open - 35 and abs(p6 - prev6) <= 3:
                    break
                prev6 = p6
            ld6 = sts.signed(retry(t_bus.r2, 6, sts.PRESENT_LOAD), 10)
            print("RPC:" + json.dumps({{"pos": read_pos6(t_bus), "grip": {{"opened": p6 >= g_open - 40, "pos": p6, "load": ld6}}}}), flush=True)

        elif op == "shutdown":
            stop_ok = stop_wheels(b_base)
            for sid in (10, 11):
                try: retry(b_base.w1, sid, 40, 0)
                except Exception: pass
            gim_end = [retry(b_base.r2, 10, 56), retry(b_base.r2, 11, 56)]
            if cmd.get("park_obs_a", True):
                arm_enable_6(b_arm)
                cur_a = [retry(b_arm.r2, i, sts.PRESENT_POS) for i in range(1, 6)]
                if max(abs(a - b) for a, b in zip(cur_a, {OBS_A!r})) > 24:
                    move_wait(b_arm, safe_lift_wps(cur_a, {OBS_A!r}), step_div=10, dt=0.040, tol=24, vel_tol=3)
                if b_left is not None:
                    try:
                        arm_b_enable_6(b_left)
                        cur_b = [retry(b_left.r2, i, sts.PRESENT_POS) for i in range(1, 6)]
                        if max(abs(a - b) for a, b in zip(cur_b, {OBS_B!r})) > 24:
                            move_wait(b_left, [{OBS_B!r}], step_div=10, dt=0.040, tol=24, vel_tol=3)
                    except Exception:
                        pass
            for sid in range(1, 7):
                try: retry(b_arm.w1, sid, 40, 0)
                except Exception: pass
            arm_b_release_all(b_left)
            arm_end = [retry(b_arm.r2, i, sts.PRESENT_POS) for i in range(1, 6)]
            print("RPC:" + json.dumps({{"stopped": stop_ok, "arm_pos5": arm_end, "gimbal": gim_end}}), flush=True)
            break
finally:
    try: stop_wheels(b_base)
    except Exception: pass
    try:
        if not os.path.exists("/tmp/dora_stop"):
            cur_a_fin = [retry(b_arm.r2, i, sts.PRESENT_POS) for i in range(1, 6)]
            if max(abs(a - b) for a, b in zip(cur_a_fin, {OBS_A!r})) > 40:
                arm_enable_6(b_arm)
                move_wait(b_arm, safe_lift_wps(cur_a_fin, {OBS_A!r}), step_div=10, dt=0.040, tol=28, vel_tol=3)
    except Exception:
        pass
    for sid in (10, 11):
        try: b_base.w1(sid, 40, 0)
        except Exception: pass
    for sid in range(1, 7):
        try: b_arm.w1(sid, 40, 0)
        except Exception: pass
    try: arm_b_release_all(b_left)
    except Exception: pass
    try: b_base.__exit__()
    except Exception: pass
    try: b_arm.__exit__()
    except Exception: pass
    if b_left is not None:
        try: b_left.__exit__()
        except Exception: pass
"""
        b64 = base64.b64encode(daemon_py.encode("utf-8")).decode("ascii")
        self.cl = cl
        self.sin, self.sout, self.serr = cl.exec_command(
            f'"{mg.RPY}" -I -B -u -c "import base64; exec(base64.b64decode(\'{b64}\').decode())"',
            timeout=360,
        )
        self.init_info = self._recv()
        self.on_drive_odom = None

    def _recv(self):
        lines = []
        while True:
            line = self.sout.readline()
            if not line:
                err_tail = self.serr.read().decode("utf-8", errors="replace")[-400:]
                raise RuntimeError("CleanTrashSession EOF: " + "\n".join(lines[-10:]) + "\n" + err_tail)
            s = line.strip()
            if s.startswith("RPC:"):
                return json.loads(s[4:])
            lines.append(s)

    def call(self, payload):
        self.sin.write(json.dumps(payload) + "\n")
        self.sin.flush()
        res = self._recv()
        if payload.get("op") in ("drive_step", "drive_track_tick", "stop_stream_drive") and res.get("odom") and callable(self.on_drive_odom):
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


# Rigid camera-frame pinch center `(u_pinch, v_pinch, z_pinch_m)` directly measured from real floor-contact wrist photos
# (`112825-grasp-contact-rwrist.jpg` where fixed finger tip sits at (408, 400) & `111649-grasp-contact-rwrist.jpg` winning grasp).
# Because both wrist camera and jaws are rigidly bolted to link 5, this avoids rkin.G_TCP / arm.tx calibration bias completely!
SERVO_PINCH_UVZ = {
    "black_block": (
        float(os.environ.get("NANO_SERVO_U_BLOCK", "585.0")),
        float(os.environ.get("NANO_SERVO_V_BLOCK", "410.0")),
        0.146,
    ),
    "white_paper": (
        float(os.environ.get("NANO_SERVO_U_PAPER", "585.0")),
        float(os.environ.get("NANO_SERVO_V_PAPER", "410.0")),
        0.146,
    ),
}
SERVO_PINCH_UVZ_RGB = {
    "black_block": (
        float(os.environ.get("NANO_SERVO_RGB_U_BLOCK", "392.0")),
        float(os.environ.get("NANO_SERVO_RGB_V_BLOCK", "386.0")),
        0.146,
    ),
    "white_paper": (
        float(os.environ.get("NANO_SERVO_RGB_U_PAPER", "404.0")),
        float(os.environ.get("NANO_SERVO_RGB_V_PAPER", "386.0")),
        0.146,
    ),
}
SERVO_FLOOR_JAW_Z = {"black_block": -0.236, "white_paper": -0.232}


def _pinch_cam_xyz(kind, intr, rgb_only=False):
    tbl = SERVO_PINCH_UVZ_RGB if rgb_only else SERVO_PINCH_UVZ
    u_p, v_p, z_p = tbl.get(kind, tbl["black_block"])
    return np.array([
        (u_p - intr["cx"]) * z_p / intr["fx"],
        (v_p - intr["cy"]) * z_p / intr["fy"],
        z_p,
    ], dtype=float)


def _to_rkin_raw(pos5, bot="A"):
    raw = {str(i): int(pos5[i - 1]) for i in range(1, 6)}
    if bot == "B" and int(pos5[0]) < 1550:
        raw["1"] = int(pos5[0]) + ARM_B_J1_OFFSET
    return raw


def solve_arm_xyz_goal(bot, seed_phys5, goal_xyz, steps=45):
    """Unified Cartesian jaw IK solver for Right Arm A (`bot='A'`) or Left Arm B (`bot='B'`).
    Always accepts and returns physical servo ticks `j1..j5` (accounting for Arm B's +960 J1 offset and lo=922 limit).
    """
    if bot == "A":
        return rgg.solve_xyz_goal(seed_phys5, goal_xyz)
    arm_b = rkin.Arm("B")
    cur = _to_rkin_raw(seed_phys5, bot="B")
    goal_arr = np.asarray(goal_xyz, dtype=float)
    for _ in range(steps):
        st = arm_b.ik_step(cur, goal_arr, iters=3, lam=0.018, point="jaw")
        # Physical B.j1 EEPROM limits are [922, 2935] -> keep >=20 ticks safety margin [942, 1955] -> rkin [1902, 2915]
        st["1"] = max(942 + ARM_B_J1_OFFSET, min(2915, int(st["1"])))
        cur.update(st)
    err_mm = float(np.linalg.norm(arm_b.jaw(cur) - goal_arr) * 1000.0)
    phys5 = [int(cur["1"]) - ARM_B_J1_OFFSET, int(cur["2"]), int(cur["3"]), int(cur["4"]), int(cur["5"])]
    return phys5, round(err_mm, 2)


def fetch_wrist_rgbd_for_arm(bot="A", fresh=False):
    if bot == "B":
        return tp.fetch_lwrist_rgbd_fresh(fresh=fresh)
    return mcl.fetch_rwrist_rgbd(fresh=fresh)


def _project_jaw_target(arm, pos5, z_now, kind, intr, z_grasp_ref=None, rgb_only=False):
    raw = _to_rkin_raw(pos5, bot=arm.bot)
    _, Rc = arm.cam(raw)
    z_ref = float(z_grasp_ref) if z_grasp_ref is not None else SERVO_FLOOR_JAW_Z.get(kind, -0.236)
    h = max(0.0, float(z_now) - z_ref)
    p_pinch_c = _pinch_cam_xyz(kind, intr, rgb_only=rgb_only)
    Xc = p_pinch_c + (Rc.T @ np.array([0.0, 0.0, -h], dtype=float)) / arm.S
    zc = max(0.06, float(Xc[2]))
    u = intr["fx"] * float(Xc[0]) / zc + intr["cx"]
    v = intr["fy"] * float(Xc[1]) / zc + intr["cy"]
    return float(u), float(v), zc, Rc, h, Xc


SERVO_DRY = os.environ.get("NANO_SERVO_DRY", "0") == "1"
SERVO_MAX_TOTAL_M = 0.026      # <= 2.6 cm total closed-loop trim around calibrated 3D OBS_A/OBS_B plan
SERVO_MAX_STEP_M = 0.013       # <= 13 mm smooth micro-nudge per iteration
SERVO_MAX_BODY_SIDE_M = 0.012  # HARD SAFETY CAP toward robot body!


def servo_align(sess, arm, cur_pos, target_xy, z_now, kind, z_grasp_ref=None, max_iter=3, tol_px=12.0, bot="A"):
    """Closed-loop wrist-camera alignment at hover height for either Right Arm A (`bot='A'`) or Left Arm B (`bot='B'`)."""
    log = []
    prefer = None
    target_xy = np.asarray(target_xy, dtype=float)
    start_xy = target_xy.copy()
    prev_err = None
    for k in range(max_iter):
        try:
            im, _, dep, intr, cal = fetch_wrist_rgbd_for_arm(bot=bot, fresh=True)
        except Exception as exc:
            log.append({"iter": k, "error": str(exc)[:120]})
            break
        is_rgb_only = bool((cal or {}).get("rgb_only")) or (dep is None) or (float(np.max(dep)) <= 0.0)
        u_t, v_t, z_model, Rc, h, Xc_target = _project_jaw_target(
            arm, cur_pos, z_now, kind, intr, z_grasp_ref=z_grasp_ref, rgb_only=is_rgb_only
        )
        blob = tp.detect_close_blob(
            im, kind, prefer_uv=prefer or (u_t, v_t), depth_m=(None if is_rgb_only else dep),
            gate_px=(120.0 if prefer else 260.0), intr=intr, arm_pos5=cur_pos, bot=bot,
        )
        entry = {"iter": k, "bot": bot, "h_m": round(h, 3), "target_uv": [round(u_t, 1), round(v_t, 1)]}
        if blob is None:
            entry["blob"] = None
            log.append(entry)
            break
        prefer = blob["uv"]
        du, dv = blob["uv"][0] - u_t, blob["uv"][1] - v_t
        err = math.hypot(du, dv)

        # Exact horizontal ray-plane intersection (eliminates 35-deg wrist camera tilt distortion completely!)
        P_t_arm = Rc @ (Xc_target * arm.S)
        ray_b_c = np.array([
            (blob["uv"][0] - intr["cx"]) / intr["fx"],
            (blob["uv"][1] - intr["cy"]) / intr["fy"],
            1.0,
        ], dtype=float)
        ray_b_arm = Rc @ (ray_b_c * arm.S)
        if abs(float(ray_b_arm[2])) > 0.08 and (P_t_arm[2] / ray_b_arm[2]) > 0.04:
            zc_hit = float(P_t_arm[2] / ray_b_arm[2])
            d_arm_xy = (ray_b_arm * zc_hit - P_t_arm)[:2]
        else:
            zc_fb = blob["depth_m"] if blob["depth_m"] else z_model
            d_arm_xy = (Rc @ (np.array([du * zc_fb / intr["fx"], dv * zc_fb / intr["fy"], 0.0]) * arm.S))[:2]
            zc_hit = zc_fb

        d_xy = 0.72 * d_arm_xy
        n = float(np.linalg.norm(d_xy))
        if n > SERVO_MAX_STEP_M:
            d_xy *= SERVO_MAX_STEP_M / n
        new_xy = target_xy + d_xy
        tot = new_xy - start_xy
        if bot == "A":
            tot[1] = min(float(tot[1]), SERVO_MAX_BODY_SIDE_M)
        else:
            tot[1] = max(float(tot[1]), -SERVO_MAX_BODY_SIDE_M)
            tot[1] = min(float(tot[1]), 0.018)  # keep B.j1 comfortably above lo=922
        if float(np.linalg.norm(tot)) > SERVO_MAX_TOTAL_M:
            tot *= SERVO_MAX_TOTAL_M / float(np.linalg.norm(tot))
        new_xy = start_xy + tot
        # Hard chassis collision wall for Right Arm A or Left Arm B!
        if bot == "A":
            if float(mcl.A_IN_CHASSIS[0] + new_xy[0]) < 0.175 and float(mcl.A_IN_CHASSIS[1] + new_xy[1]) > -0.155:
                new_xy[1] = min(float(new_xy[1]), -0.155 - float(mcl.A_IN_CHASSIS[1]))
        else:
            if float(mcl.B_IN_CHASSIS[0] + new_xy[0]) < 0.195 and float(mcl.B_IN_CHASSIS[1] + new_xy[1]) < 0.165:
                new_xy[1] = max(float(new_xy[1]), 0.165 - float(mcl.B_IN_CHASSIS[1]))
        move_vec = new_xy - target_xy
        entry.update({
            "blob_uv": [round(blob["uv"][0], 1), round(blob["uv"][1], 1)],
            "blob_area": blob["area"],
            "err_px": [round(du, 1), round(dv, 1)],
            "depth_m": round(float(blob["depth_m"] or zc_hit), 3),
            "raw_dxy_mm": [round(float(d_arm_xy[0]) * 1000, 1), round(float(d_arm_xy[1]) * 1000, 1)],
            "move_mm": [round(float(move_vec[0]) * 1000, 1), round(float(move_vec[1]) * 1000, 1)],
        })
        log.append(entry)
        if err <= tol_px:
            break
        if prev_err is not None and err > 0.90 * prev_err:
            entry["stop"] = "error_not_shrinking"
            break
        if SERVO_DRY or float(np.linalg.norm(move_vec)) < 0.002:
            entry["stop"] = "dry_run" if SERVO_DRY else "safety_clamped"
            break
        prev_err = err
        target_xy = new_xy
        wp, _ = solve_arm_xyz_goal(bot, cur_pos, [target_xy[0], target_xy[1], z_now])
        cur_pos = sess.call({"op": "move_wait", "arm": bot, "wps": [wp], "step_div": 12, "dt": 0.045, "tol": 14, "vel_tol": 2})["pos"][:5]
    return cur_pos, target_xy, log


def _nearest_same_target(cands, ref):
    """Wrist detectors now return several objects per kind; keep following the one we already committed to
    (closest in the arm frame to the reference detection) instead of jumping to whichever is nearest the chassis."""
    if not cands or not ref or not ref.get("xyz_arm_m"):
        return cands
    r = ref["xyz_arm_m"]
    return sorted(cands, key=lambda c: math.hypot(c["xyz_arm_m"][0] - r[0], c["xyz_arm_m"][1] - r[1]) if c.get("xyz_arm_m") else 9.9)


def _wrist_side_hint(arm_pos5, arm_b_pos5, gim_pan, gim_tilt):
    """Head/left-wrist/right-wrist cooperation: if a wrist already sees trash, return the side ('left'/'right')
    so the head sweep starts on that side instead of the default order. Never raises."""
    try:
        obs, _ = tp.observe_clean_scene(arm_pos5, gim_pan, gim_tilt, arm_b_pos5=arm_b_pos5)
        wr = [x for x in (obs.get("trash_items") or []) if x.get("source") != "head_rgb_ray"]
        if wr:
            return wr[0].get("side")
    except Exception:
        pass
    return None


def scan_gimbal_for_scene(set_gimbal_fn, start_pan, start_tilt, want="trash", prefer_right=False, target_kind=None, max_steps=2, arm_pos5=None, arm_b_pos5=None):
    """Fast 2-turn wide-angle head camera scan (`max_steps=2` by default).
    Because `cam6` is a ~100-deg wide-angle lens, 2 head turns (left-sector + right-sector) cover the frontal
    floor without grinding through 20 gimbal steps; if still not found after 2 head turns, the caller immediately
    rotates the omni-chassis in-place in coordination with all 3 cameras!
    """
    cur_pan, cur_tilt = int(start_pan), int(start_tilt)
    # Note: in Head Gimbal kinematics (`mcl._head_rot_matrix`), pan > 2048 looks RIGHT (-Y), pan < 2048 looks LEFT (+Y)!
    if prefer_right:
        candidates = [(2265, 2185), (2065, 2205), (1865, 2190), (2210, 2285)]
    else:
        # Order left (1865 -> +Y) and right (2245 -> -Y) floor gazes so 2 turns sweep across the full frontal wide-angle FOV
        pair = [(1865, 2190), (2245, 2190)]
        if abs(cur_pan - 1865) < abs(cur_pan - 2245):
            pair = [(2245, 2190), (1865, 2190)]
        if want == "trash" and arm_pos5 is not None:
            hint = _wrist_side_hint(arm_pos5, arm_b_pos5, cur_pan, cur_tilt)
            if hint == "left":
                pair = [(1865, 2190), (2245, 2190)]
            elif hint == "right":
                pair = [(2245, 2190), (1865, 2190)]
        candidates = pair + [(2048, 2280), (2048, 2105)]

    waypoints = candidates[:max(1, int(max_steps))]
    steps = 0
    seen_bin = None
    for goal_pan, goal_tilt in waypoints:
        cur_pan, cur_tilt, aborted = set_gimbal_fn(goal_pan, goal_tilt, False)
        steps += 1
        if aborted:
            return {"found": False, "aborted": aborted, "steps_count": steps, "gimbal": [cur_pan, cur_tilt], "seen_bin": seen_bin}

        if arm_pos5 is not None:
            # Synchronized 3-camera (head fresh + rwrist + lwrist) check!
            h_im, _ = mcl.fetch_head_rgb(fresh=True)
            obs_s, _ = tp.observe_clean_scene(arm_pos5, cur_pan, cur_tilt, arm_b_pos5=arm_b_pos5)
            b_det = obs_s.get("trash_bin") or tp.detect_head_trash_bin(h_im, gimbal_pan=cur_pan, gimbal_tilt=cur_tilt)
            it_list = list(obs_s.get("trash_items") or [])
            h_only = tp.detect_head_trash_items(h_im, gimbal_pan=cur_pan, gimbal_tilt=cur_tilt, bin_det=b_det)
            if not it_list and h_only:
                it_list = h_only
        else:
            h_im, _ = mcl.fetch_head_rgb(fresh=True)
            b_det = tp.detect_head_trash_bin(h_im, gimbal_pan=cur_pan, gimbal_tilt=cur_tilt)
            it_list = tp.detect_head_trash_items(h_im, gimbal_pan=cur_pan, gimbal_tilt=cur_tilt, bin_det=b_det)

        if b_det.get("visible"):
            seen_bin = {"bin": b_det, "gimbal": [cur_pan, cur_tilt]}
        if target_kind:
            it_list = [x for x in it_list if x["kind"] == target_kind]

        matched = (b_det.get("visible") if want == "bin" else bool(it_list))
        if matched:
            tgt_obj = b_det if want == "bin" else it_list[0]
            tgt_uv = tgt_obj.get("head_uv") or (tgt_obj.get("uv") if tgt_obj.get("source") == "head_rgb_ray" else None)
            if tgt_uv:
                c_pan = max(1780, min(2340, int(round(cur_pan + (tgt_uv[0] - 320.0) * 0.55))))
                c_tilt = max(2075, min(2360, int(round(cur_tilt - (tgt_uv[1] - 250.0) * 0.55))))
                if abs(c_pan - cur_pan) >= 16 or abs(c_tilt - cur_tilt) >= 16:
                    cur_pan, cur_tilt, _ = set_gimbal_fn(c_pan, c_tilt, True)
                    h_im2, _ = mcl.fetch_head_rgb(fresh=True)
                    b_det2 = tp.detect_head_trash_bin(h_im2, gimbal_pan=cur_pan, gimbal_tilt=cur_tilt)
                    it_list2 = tp.detect_head_trash_items(h_im2, gimbal_pan=cur_pan, gimbal_tilt=cur_tilt, bin_det=b_det2)
                    if target_kind:
                        it_list2 = [x for x in it_list2 if x["kind"] == target_kind]
                    if want == "bin" and b_det2.get("visible"):
                        b_det = b_det2
                    elif want != "bin" and it_list2:
                        it_list = it_list2
                else:
                    set_gimbal_fn(cur_pan, cur_tilt, True)
            else:
                set_gimbal_fn(cur_pan, cur_tilt, True)
            return {
                "found": True,
                "steps_count": steps,
                "gimbal": [cur_pan, cur_tilt],
                "head_bin": b_det,
                "head_items": it_list,
                "seen_bin": seen_bin,
            }

    # Park head to balanced forward gaze so the subsequent in-place chassis rotation sweeps cleanly!
    fwd_pan = 2145 if prefer_right else 1995
    cur_pan, cur_tilt, _ = set_gimbal_fn(fwd_pan, 2195, True)
    return {"found": False, "steps_count": steps, "gimbal": [cur_pan, cur_tilt], "seen_bin": seen_bin}


def aim_head_pan_tilt_for_xy(cx, cy):
    """Compute Head Gimbal `(pan, tilt)` so optical center `(320, 240)` aims directly at chassis floor point `(cx, cy)`."""
    yaw_deg = math.degrees(math.atan2(float(cy), max(0.20, float(cx))))
    pan = max(1790, min(2320, int(round(mcl.GIMBAL_REF_PAN - (yaw_deg - mcl.HEAD_REF_YAW_DEG) / mcl.STS_DEG_PER_TICK))))
    dist = math.hypot(float(cx), float(cy))
    tilt = 2175 if dist >= 1.35 else (2202 if dist >= 0.72 else 2250)
    return pan, tilt


def rotate_chassis_by_deg(sess, total_deg):
    """Rotate omni-chassis smoothly in-place by `total_deg` (+CCW/left, -CW/right), splitting large turns (>92 deg)
    into two clean steps so wheel odometry stays accurate and never hits single-step timeout."""
    rem = float(total_deg)
    steps_out = []
    n_parts = 2 if abs(rem) > 92.0 else 1
    part_deg = rem / n_parts
    for _ in range(n_parts):
        if abs(part_deg) < 2.0:
            break
        drv = sess.call({"op": "drive_step", "dx_m": 0.0, "dy_m": 0.0, "dyaw_rad": math.radians(part_deg)})
        steps_out.append(drv)
        if drv.get("aborted"):
            return steps_out, drv["aborted"]
    return steps_out, None


class RoomWorldMemory:
    """2D odometry-integrated physical world map (`+X` startup forward, `+Y` startup left) that remembers:
      1) All floor trash items (`black_block`, `white_paper`) scanned during the startup 180-deg panoramic sweep
         and subsequent observations, so after dropping item 1 into the right-side trash box (facing away from item 2!),
         the robot immediately knows item 2's physical world position behind it and turns straight toward item 2!
      2) The physical world position `bin_world_xy` of the open cardboard trash box, so Cycle 2+ NEVER re-picks items
         already sitting inside/under the trash box AND rotates straight back to the trash box after grasping item 2!
    """

    def __init__(self):
        self.rx = 0.0
        self.ry = 0.0
        self.ryaw = 0.0
        self.bin_world_xy = None
        self.bin_locked_3d = False
        self.items = []          # [{kind, label_cn, wx, wy, score, cleaned}]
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
        self.ryaw = math.atan2(math.sin(self.ryaw + dyaw), math.cos(self.ryaw + dyaw))

    def chassis_to_world(self, cx, cy):
        c, s = math.cos(self.ryaw), math.sin(self.ryaw)
        return (self.rx + float(cx) * c - float(cy) * s, self.ry + float(cx) * s + float(cy) * c)

    def world_to_chassis(self, wx, wy):
        dx = float(wx) - self.rx
        dy = float(wy) - self.ry
        c, s = math.cos(self.ryaw), math.sin(self.ryaw)
        return (dx * c + dy * s, -dx * s + dy * c)

    def update_bin(self, bin_det):
        if not bin_det or not bin_det.get("visible") or not bin_det.get("xyz_chassis_m"):
            return
        wx, wy = self.chassis_to_world(bin_det["xyz_chassis_m"][0], bin_det["xyz_chassis_m"][1])
        is_3d = bin_det.get("source") in ("rwrist_rgbd_3d", "lwrist_rgbd_3d")
        if self.bin_world_xy is None or (is_3d and not self.bin_locked_3d):
            self.bin_world_xy = [wx, wy]
            self.bin_locked_3d = bool(is_3d)
        elif is_3d or not self.bin_locked_3d:
            alpha = 0.65 if is_3d else 0.30
            self.bin_world_xy = [
                (1.0 - alpha) * self.bin_world_xy[0] + alpha * wx,
                (1.0 - alpha) * self.bin_world_xy[1] + alpha * wy,
            ]
        # Any previously remembered "trash" sitting inside the discovered trash bin footprint is already binned!
        for it in self.items:
            if math.hypot(it["wx"] - self.bin_world_xy[0], it["wy"] - self.bin_world_xy[1]) <= 0.27:
                it["cleaned"] = True

    def is_near_bin_or_cleaned(self, cx, cy, kind=None):
        wx, wy = self.chassis_to_world(cx, cy)
        if self.bin_world_xy is not None:
            if math.hypot(wx - self.bin_world_xy[0], wy - self.bin_world_xy[1]) <= 0.27:
                return True
        for c_kind, c_wx, c_wy in self.cleaned_spots:
            if (kind is None or c_kind == kind) and math.hypot(wx - c_wx, wy - c_wy) <= 0.20:
                return True
        return False

    def filter_items(self, items):
        return [
            it for it in (items or [])
            if float(it["xyz_chassis_m"][0]) >= 0.18
            and math.hypot(float(it["xyz_chassis_m"][0]), float(it["xyz_chassis_m"][1])) <= 1.85
            and not self.is_near_bin_or_cleaned(it["xyz_chassis_m"][0], it["xyz_chassis_m"][1], it.get("kind"))
        ]

    def ingest_items(self, items):
        for it in self.filter_items(items):
            cx, cy = float(it["xyz_chassis_m"][0]), float(it["xyz_chassis_m"][1])
            if math.hypot(cx, cy) > 1.85:
                continue
            wx, wy = self.chassis_to_world(cx, cy)
            kind = it["kind"]
            is_3d = it.get("source") != "head_rgb_ray"
            matched = None
            best_d = 0.30
            for m in self.items:
                if not m["cleaned"] and m["kind"] == kind:
                    d = math.hypot(wx - m["wx"], wy - m["wy"])
                    if d <= best_d:
                        best_d = d
                        matched = m
            if matched is not None:
                alpha = 0.75 if is_3d else (0.50 if math.hypot(cx, cy) < 0.85 else 0.30)
                matched["wx"] = (1.0 - alpha) * matched["wx"] + alpha * wx
                matched["wy"] = (1.0 - alpha) * matched["wy"] + alpha * wy
                matched["score"] = max(float(matched["score"]), float(it.get("score", 0.0)))
            else:
                self.items.append({
                    "kind": kind,
                    "label_cn": it.get("label_cn", kind),
                    "wx": wx,
                    "wy": wy,
                    "score": float(it.get("score", 0.0)),
                    "cleaned": False,
                })

    def mark_cleaned_world(self, kind, world_pts):
        for wx, wy in world_pts:
            self.cleaned_spots.append((kind, float(wx), float(wy)))
            for m in self.items:
                if m["cleaned"]:
                    continue
                d = math.hypot(m["wx"] - wx, m["wy"] - wy)
                if (m["kind"] == kind and d <= 0.40) or d <= 0.14:
                    m["cleaned"] = True

    def mark_stale_near(self, wx, wy, kind=None):
        for m in self.items:
            if not m["cleaned"] and (kind is None or m["kind"] == kind):
                if math.hypot(m["wx"] - wx, m["wy"] - wy) <= 0.38:
                    m["cleaned"] = True

    def uncleaned_items(self, only_kind=None):
        cands = [
            m for m in self.items
            if (not m["cleaned"])
            and (only_kind is None or m["kind"] == only_kind)
            and (self.bin_world_xy is None or math.hypot(m["wx"] - self.bin_world_xy[0], m["wy"] - self.bin_world_xy[1]) > 0.27)
        ]
        out = []
        for m in cands:
            d = dict(m)
            cx, cy = self.world_to_chassis(m["wx"], m["wy"])
            d["pred_chassis_xy"] = [round(cx, 4), round(cy, 4)]
            d["turn_deg"] = round(math.degrees(math.atan2(cy, cx)), 2)
            out.append(d)
        out.sort(key=lambda x: math.hypot(x["pred_chassis_xy"][0], x["pred_chassis_xy"][1]))
        return out

    def next_uncleaned(self, only_kind=None):
        lst = self.uncleaned_items(only_kind=only_kind)
        return lst[0] if lst else None

    def turn_away_from_bin_deg(self):
        """Compute turn angle back toward the open room interior `(0.80, 0.10)` in startup world frame,
        guaranteeing we turn our back on the trash bin instead of staring into the box/wall after a drop!"""
        cx, cy = self.world_to_chassis(0.80, 0.10)
        if math.hypot(cx, cy) >= 0.25:
            ang = math.degrees(math.atan2(cy, cx))
        else:
            ang = math.degrees(-self.ryaw)
        if self.bin_world_xy is not None:
            bx, by = self.world_to_chassis(self.bin_world_xy[0], self.bin_world_xy[1])
            bin_ang = math.degrees(math.atan2(by, bx))
            diff = ((ang - bin_ang + 180.0) % 360.0) - 180.0
            if abs(diff) < 105.0:
                ang = ((bin_ang + 150.0 + 180.0) % 360.0) - 180.0
        return round(ang, 2)

    def snapshot(self):
        return {
            "pose_world": [round(self.rx, 4), round(self.ry, 4), round(math.degrees(self.ryaw), 2)],
            "bin_world_xy": [round(self.bin_world_xy[0], 4), round(self.bin_world_xy[1], 4)] if self.bin_world_xy else None,
            "remembered_items": [
                {
                    "kind": m["kind"],
                    "world_xy": [round(m["wx"], 4), round(m["wy"], 4)],
                    "cleaned": m["cleaned"],
                }
                for m in self.items
            ],
        }


def panoramic_180_dual_wrist_scan(sess, arm_pos5, arm_b_pos5, gim_pan, gim_tilt, target_kind=None, world=None, hold_grip_a=False, hold_grip_b=False):
    """Coordinated ~180-deg frontal panoramic scan combining Head (`cam6`), Left Wrist (`W0`), and Right Wrist (`EX`).
    If either arm is already holding a grasped trash item (`hold_grip_a` / `hold_grip_b`), that arm stays safely folded
    in its carry pose with gripper locked while the other wrist + head camera sweep normally!
    """
    # pan < 2048 looks LEFT (+Y); pan > 2048 looks RIGHT (-Y); keep Right Arm A steady at TRACK_FWD_A (no excessive swinging!)
    waypoints = [
        (1790, 2158, TRACK_FWD_A, OBS_B),
        (1915, 2168, TRACK_FWD_A, OBS_B),
        (2048, 2178, TRACK_FWD_A, OBS_B),
        (2180, 2168, TRACK_FWD_A, OBS_B),
        (2315, 2158, TRACK_FWD_A, OBS_B),
    ]
    if int(gim_pan) > 2100:
        waypoints = list(reversed(waypoints))

    raw_batches = []
    best_bin = {"visible": False}
    left_wall_m = 1.80
    front_wall_m = 2.60
    right_wall_m = 1.80
    sweep_log = []
    rwrist_ok_count = 0

    for p_goal, t_goal, pa_goal, pb_goal in waypoints:
        rp = sess.call({
            "op": "set_dual_scan_pose",
            "pan": p_goal,
            "tilt": t_goal,
            "pose_a": pa_goal,
            "pose_b": pb_goal,
            "hold_grip_a": hold_grip_a,
            "hold_grip_b": hold_grip_b,
        })
        gim_pan, gim_tilt = rp["gimbal"]
        arm_pos5 = rp["arm_pos5"]
        if rp.get("arm_b_pos5"):
            arm_b_pos5 = rp["arm_b_pos5"]
        if rp.get("aborted"):
            return {
                "found": False,
                "items": [],
                "all_items": [],
                "bin": best_bin,
                "wall": {"left_m": round(left_wall_m, 3), "front_m": round(front_wall_m, 3), "right_m": round(right_wall_m, 3)},
                "steps": sweep_log,
                "gimbal": [gim_pan, gim_tilt],
                "arm_pos5": arm_pos5,
                "arm_b_pos5": arm_b_pos5,
                "rwrist_online": rwrist_ok_count > 0,
                "aborted": rp["aborted"],
            }

        obs_i, _ = tp.observe_clean_scene(arm_pos5, gim_pan, gim_tilt, arm_b_pos5=arm_b_pos5, fresh=True)
        if obs_i.get("rwrist_online", True):
            rwrist_ok_count += 1
        wc = obs_i.get("wall_clearance") or {}
        left_wall_m = min(left_wall_m, float(wc.get("left_y_m", 1.5)))
        right_wall_m = min(right_wall_m, float(wc.get("right_y_m", 1.5)))
        if 1955 <= gim_pan <= 2140:
            front_wall_m = min(front_wall_m, float(wc.get("front_x_m", 2.6)))
        f_obs = (obs_i.get("front_clearance") or {}).get("nearest_obstacle_x_m")
        if f_obs is not None:
            front_wall_m = min(front_wall_m, float(f_obs))

        b_i = obs_i.get("trash_bin") or {}
        if b_i.get("visible"):
            if world is not None:
                world.update_bin(b_i)
            if (not best_bin.get("visible")) or (
                b_i.get("source") in ("rwrist_rgbd_3d", "lwrist_rgbd_3d") and best_bin.get("source") == "head_rgb_ray"
            ) or float(b_i.get("score", 0.0)) > float(best_bin.get("score", 0.0)):
                best_bin = dict(b_i)
                best_bin["seen_gimbal"] = [gim_pan, gim_tilt]

        step_items = []
        raw_step = world.filter_items(obs_i.get("trash_items") or []) if world is not None else (obs_i.get("trash_items") or [])
        for it in raw_step:
            it_c = dict(it)
            it_c["seen_gimbal"] = [gim_pan, gim_tilt]
            # Prefer detections closer to wide-angle optical center (u=320) where barrel distortion is minimal!
            if it_c.get("source") == "head_rgb_ray" and it_c.get("uv"):
                center_w = max(0.55, 1.0 - abs(float(it_c["uv"][0]) - 320.0) / 480.0)
                it_c["score"] = round(float(it_c.get("score", 1.0)) * center_w, 2)
            step_items.append(it_c)
        if step_items:
            raw_batches.append(step_items)

        sweep_log.append({
            "gimbal": [gim_pan, gim_tilt],
            "items": len(step_items),
            "lwrist_items": len((obs_i.get("lwrist") or {}).get("trash_items") or []),
            "rwrist_items": len((obs_i.get("rwrist") or {}).get("trash_items") or []),
            "bin_visible": bool(b_i.get("visible")),
        })

    fused_all = tp.fuse_trash_items(raw_batches, best_bin, radius=0.22) if raw_batches else []
    if world is not None:
        fused_all = world.filter_items(fused_all)
        world.ingest_items(fused_all)
    matched_items = [x for x in fused_all if x["kind"] == target_kind] if target_kind else list(fused_all)

    # Park both arms to calibrated OBS_A / OBS_B and aim Head Camera directly at the chosen item (or straight ahead)
    aim_pan, aim_tilt = 2048, 2198
    focus_list = matched_items if matched_items else fused_all
    if focus_list:
        ch_xy = focus_list[0]["xyz_chassis_m"]
        aim_pan, aim_tilt = aim_head_pan_tilt_for_xy(ch_xy[0], ch_xy[1])

    rp_end = sess.call({
        "op": "set_dual_scan_pose",
        "pan": aim_pan,
        "tilt": aim_tilt,
        "pose_a": OBS_A,
        "pose_b": OBS_B,
        "hold_grip_a": hold_grip_a,
        "hold_grip_b": hold_grip_b,
    })
    gim_pan, gim_tilt = rp_end["gimbal"]
    arm_pos5 = rp_end["arm_pos5"]
    if rp_end.get("arm_b_pos5"):
        arm_b_pos5 = rp_end["arm_b_pos5"]

    return {
        "found": bool(matched_items),
        "items": matched_items,
        "all_items": fused_all,
        "bin": best_bin,
        "wall": {
            "left_m": round(left_wall_m, 3),
            "front_m": round(front_wall_m, 3),
            "right_m": round(right_wall_m, 3),
        },
        "steps": sweep_log,
        "gimbal": [gim_pan, gim_tilt],
        "arm_pos5": arm_pos5,
        "arm_b_pos5": arm_b_pos5,
        "rwrist_online": rwrist_ok_count > 0,
        "aborted": rp_end.get("aborted"),
    }


def startup_chassis_45_sweep(sess, arm_pos5, arm_b_pos5, gim_pan, gim_tilt, target_kind=None, world=None):
    """Startup ±45-deg back-and-forth omni-chassis + 3-camera sweep (`0° -> +45° Left -> -45° Right -> 0° Center`):
      - Physically rotates the robot body left +45° and right -45° so the Head wide-angle camera + Left/Right 3D wrist
        cameras directly face both sides of the room without edge barrel distortion, reliably detecting small white paper
        balls, black blocks, AND the right-side cardboard trash box into `RoomWorldMemory` before any driving begins.
    """
    legs = [
        ("center_0", 0.0, 2048, 2175, TRACK_FWD_A, OBS_B),
    ]
    best_bin = {"visible": False}
    left_wall_m = 1.80
    front_wall_m = 2.60
    right_wall_m = 1.80
    sweep_log = []
    rwrist_ok_count = 0
    last_center_obs = None

    for leg_name, rot_deg, p_goal, t_goal, pa_goal, pb_goal in legs:
        rot_drives = []
        if abs(rot_deg) >= 1.5:
            rot_drives, rot_ab = rotate_chassis_by_deg(sess, rot_deg)
            if rot_ab:
                return {
                    "found": False,
                    "items": [],
                    "all_items": [],
                    "bin": best_bin,
                    "wall": {"left_m": round(left_wall_m, 3), "front_m": round(front_wall_m, 3), "right_m": round(right_wall_m, 3)},
                    "steps": sweep_log,
                    "gimbal": [gim_pan, gim_tilt],
                    "arm_pos5": arm_pos5,
                    "arm_b_pos5": arm_b_pos5,
                    "rwrist_online": rwrist_ok_count > 0,
                    "aborted": rot_ab,
                }

        rp = sess.call({
            "op": "set_dual_scan_pose",
            "pan": p_goal,
            "tilt": t_goal,
            "pose_a": pa_goal,
            "pose_b": pb_goal,
            "hold_grip_a": False,
            "hold_grip_b": False,
            "keep_torque_a": True,
        })
        gim_pan, gim_tilt = rp["gimbal"]
        arm_pos5 = rp["arm_pos5"]
        if rp.get("arm_b_pos5"):
            arm_b_pos5 = rp["arm_b_pos5"]
        if rp.get("aborted"):
            return {
                "found": False,
                "items": [],
                "all_items": [],
                "bin": best_bin,
                "wall": {"left_m": round(left_wall_m, 3), "front_m": round(front_wall_m, 3), "right_m": round(right_wall_m, 3)},
                "steps": sweep_log,
                "gimbal": [gim_pan, gim_tilt],
                "arm_pos5": arm_pos5,
                "arm_b_pos5": arm_b_pos5,
                "rwrist_online": rwrist_ok_count > 0,
                "aborted": rp["aborted"],
            }

        obs_i, _ = tp.observe_clean_scene(arm_pos5, gim_pan, gim_tilt, arm_b_pos5=arm_b_pos5, fresh=True)
        if obs_i.get("rwrist_online", True):
            rwrist_ok_count += 1
        if leg_name in ("center_0", "return_center_0"):
            last_center_obs = obs_i
            wc = obs_i.get("wall_clearance") or {}
            left_wall_m = min(left_wall_m, float(wc.get("left_y_m", 1.5)))
            right_wall_m = min(right_wall_m, float(wc.get("right_y_m", 1.5)))
            front_wall_m = min(front_wall_m, float(wc.get("front_x_m", 2.6)))
            f_obs = (obs_i.get("front_clearance") or {}).get("nearest_obstacle_x_m")
            if f_obs is not None:
                front_wall_m = min(front_wall_m, float(f_obs))

        b_i = obs_i.get("trash_bin") or {}
        if b_i.get("visible") and world is not None:
            world.update_bin(b_i)

        raw_step = world.filter_items(obs_i.get("trash_items") or []) if world is not None else (obs_i.get("trash_items") or [])
        if world is not None and raw_step:
            world.ingest_items(raw_step)

        sweep_log.append({
            "leg": leg_name,
            "rot_deg": rot_deg,
            "drives": rot_drives,
            "gimbal": [gim_pan, gim_tilt],
            "items": len(raw_step),
            "item_kinds": [x["kind"] for x in raw_step],
            "lwrist_items": len((obs_i.get("lwrist") or {}).get("trash_items") or []),
            "rwrist_items": len((obs_i.get("rwrist") or {}).get("trash_items") or []),
            "bin_visible": bool(b_i.get("visible")),
        })

    # Reconstruct all discovered items in the current returned 0-deg chassis frame (live center view + remembered ±45° items)
    fused_all = []
    if last_center_obs is not None:
        live_c = last_center_obs.get("trash_items") or []
        fused_all = list(world.filter_items(live_c) if world is not None else live_c)
        b_c = last_center_obs.get("trash_bin") or {}
        if b_c.get("visible"):
            best_bin = dict(b_c)
    if world is not None:
        for m in world.uncleaned_items():
            px, py = m["pred_chassis_xy"]
            if all(math.hypot(px - float(c["xyz_chassis_m"][0]), py - float(c["xyz_chassis_m"][1])) > 0.24 for c in fused_all):
                fused_all.append({
                    "visible": True,
                    "kind": m["kind"],
                    "label_cn": m.get("label_cn", m["kind"]),
                    "source": "head_rgb_ray",
                    "xyz_chassis_m": [px, py, 0.03],
                    "distance_m": round(math.hypot(px, py), 4),
                    "score": m.get("score", 60.0),
                })
        if not best_bin.get("visible"):
            if world.bin_world_xy is None:
                # Fixed right-side cardboard trash box prior (`[0.08, -0.58]`); refined live once turned right!
                world.bin_world_xy = list(FIXED_RIGHT_BIN_WORLD_XY)
                world.bin_locked_3d = False
            bx, by = world.world_to_chassis(world.bin_world_xy[0], world.bin_world_xy[1])
            best_bin = {
                "visible": True,
                "kind": "trash_bin",
                "source": "world_memory",
                "xyz_chassis_m": [round(bx, 4), round(by, 4), 0.08],
                "distance_m": round(math.hypot(bx, by), 4),
                "score": 80.0,
            }

    fused_all.sort(key=lambda c: math.hypot(float(c["xyz_chassis_m"][0]), float(c["xyz_chassis_m"][1])))
    matched_items = [x for x in fused_all if x["kind"] == target_kind] if target_kind else list(fused_all)
    return {
        "found": bool(matched_items),
        "items": matched_items,
        "all_items": fused_all,
        "bin": best_bin,
        "wall": {
            "left_m": round(left_wall_m, 3),
            "front_m": round(front_wall_m, 3),
            "right_m": round(right_wall_m, 3),
        },
        "steps": sweep_log,
        "gimbal": [gim_pan, gim_tilt],
        "arm_pos5": arm_pos5,
        "arm_b_pos5": arm_b_pos5,
        "rwrist_online": rwrist_ok_count > 0,
        "aborted": None,
    }


def trash_cam_to_jaw_top(arm, pos5, xyz_cam_m, kind=None):
    """Floor-calibrated turret-polar mapping from right- or left-wrist 3D point to `rkin` jaw target."""
    raw = _to_rkin_raw(pos5, bot=arm.bot)
    pc, Rc = arm.cam(raw)
    zc = float(xyz_cam_m[2])
    p_raw = pc + Rc @ (np.asarray(xyz_cam_m, dtype=float) * arm.S)
    dx = float(p_raw[0]) - rgg.J1_TURRET_XY[0]
    dy = float(p_raw[1]) - rgg.J1_TURRET_XY[1]
    r_turret = math.hypot(dx, dy)
    theta_blk = math.atan2(dy, dx)
    d_theta = math.asin(max(-0.50, min(0.50, (rgg.POLAR_TAN_OFFSET_M + FLOOR_GRASP_TAN_EXTRA_M.get(kind, 0.0)) / max(r_turret, 0.12))))
    theta_ik = theta_blk + d_theta
    extra_pullback = max(0.0, min(0.028, (zc - 0.195) * 0.30))
    rad_off = rgg.POLAR_RAD_OFFSET_M + extra_pullback + FLOOR_GRASP_TRIM_M.get(kind, 0.0)
    r_ik = max(0.045, r_turret - rad_off)
    return np.array([
        rgg.J1_TURRET_XY[0] + r_ik * math.cos(theta_ik),
        rgg.J1_TURRET_XY[1] + r_ik * math.sin(theta_ik),
        float(p_raw[2]) + rgg.POLAR_Z_OFFSET_M,
    ], dtype=float)


def build_elbow_first_retract_wps(cur5, goal5):
    """Floor-safe shoulder/elbow-first retract trajectory:
    Lifts shoulder (j2) and folds elbow (j3) UP FIRST while holding wrist pitch (j4) and base (j1) FIXED,
    so the gripper rises vertically >25 cm off the ground before wrist j4 ever rotates!
    """
    c = [int(v) for v in cur5[:5]]
    g = [int(v) for v in goal5[:5]]
    if (c[1] > 1650 or c[2] < 2650) and (g[1] < c[1] - 120 or g[2] > c[2] + 120):
        wp_elbow_up = [c[0], max(1450, c[1] - 820), min(2980, c[2] + 720), c[3], c[4]]
        wp_high_fold = [c[0], min(1350, max(g[1], 1150)), max(2950, min(g[2], 3080)), c[3], g[4]]
        return [wp_elbow_up, wp_high_fold, g]
    return [g]


def solve_trash_ik_plan(xyz_cam_m, obs_pos, protrusion_mm=35.0, kind="black_block", bot="A"):
    """Adaptive floor-to-elevated IK planner for Right Arm A (`bot='A'`) or Left Arm B (`bot='B'`)."""
    arm = rkin.Arm(bot)
    p_top = trash_cam_to_jaw_top(arm, obs_pos, xyz_cam_m, kind=kind)
    drop_frac = 0.42 if kind == "white_paper" else (0.40 if float(protrusion_mm or 35.0) >= 55.0 else 0.50)
    grasp_drop = min(0.024, max(0.012, 0.001 * float(protrusion_mm or 35.0) * drop_frac))
    raw_z_grasp = float(p_top[2]) - grasp_drop
    z_min_floor = -0.240 if kind == "white_paper" else -0.247
    z_grasp = max(z_min_floor, raw_z_grasp)
    floor_clamped = raw_z_grasp < (z_min_floor - 0.006)

    gx = float(p_top[0])
    gy = float(p_top[1])
    if bot == "B":
        # Keep Left Arm B comfortably inside B.j1 lo=922 (gy <= 0.020 -> phys B.j1 >= 952) and clear of front bumper!
        gy = min(0.020, gy)
    r_xy = math.hypot(gx, gy)
    if z_grasp <= -0.242 and r_xy > 0.195:
        scale = 0.195 / r_xy
        gx *= scale
        gy *= scale

    p_grasp = np.array([gx, gy, z_grasp], dtype=float)
    hover_z = min(-0.080, z_grasp + 0.105)
    p_hover = np.array([gx, gy, hover_z], dtype=float)

    hover_seed = [int(obs_pos[0]), 2250, 2400, 2260, int(obs_pos[4])]
    q_pre5, err_pre = solve_arm_xyz_goal(bot, hover_seed, p_hover)
    q_grasp5, err_grasp = solve_arm_xyz_goal(bot, q_pre5, p_grasp)
    q_lift5 = build_elbow_first_retract_wps(q_grasp5, CARRY_B if bot == "B" else CARRY_A)[0]
    err_lift = 0.0

    return {
        "arm": bot,
        "top_jaw_m": [round(float(v), 4) for v in p_top],
        "raw_z_grasp_m": round(raw_z_grasp, 4),
        "xyz_base_m": [round(float(v), 4) for v in p_grasp],
        "hover_z_m": round(hover_z, 4),
        "floor_reach_clamped": bool(floor_clamped),
        "reachable": bool(err_grasp < 22.0 and err_pre < 22.0),
        "err_mm": {"pre": round(err_pre, 2), "grasp": round(err_grasp, 2), "lift": round(err_lift, 2)},
        "pre_grasp": q_pre5,
        "grasp": q_grasp5,
        "lift": q_lift5,
    }


def compute_wrist_track_poses(tx, ty, arm_side="A", hold_grip_a=False, hold_grip_b=False, mode="trash"):
    """Compute real-time raised forward-looking dual-wrist tracking poses `(pose_a, pose_b)` for a target at `(tx, ty)`:
      - When target is > 0.45 m away: raises BOTH non-carrying wrist 3D cameras up (`j4 = 2350..2490`) to look forward
        across `0.30..0.95 m` floor AND pans `j1` left/right to aim straight at `(tx, ty)`!
      - When target enters <= 0.45 m: smoothly lowers the active picking arm (`arm_side`) to calibrated vertical `OBS_A`/`OBS_B`
        for precision 3D stereo handoff while keeping the other free wrist raised forward!
    """
    tx_f, ty_f = float(tx), float(ty)
    pose_a = None
    if not hold_grip_a:
        if mode == "trash" and arm_side == "A" and tx_f <= 0.45:
            pose_a = list(OBS_A)
        elif mode == "bin" and arm_side == "A" and tx_f <= 0.44:
            pose_a = list(OBS_A)
        else:
            yaw_a = math.degrees(math.atan2(ty_f - (-0.230), max(0.18, tx_f - 0.072)))
            j1_a = max(1950, min(2165, int(round(2038 - yaw_a / mcl.STS_DEG_PER_TICK))))
            j4_a = 2350 if tx_f >= 0.62 else 2475
            pose_a = [j1_a, 965, 3118, j4_a, 2093]

    pose_b = None
    if not hold_grip_b:
        if mode == "trash" and arm_side == "B" and tx_f <= 0.45:
            pose_b = list(OBS_B)
        elif mode == "bin" and arm_side == "B" and tx_f <= 0.44:
            pose_b = list(OBS_B)
        else:
            yaw_b = math.degrees(math.atan2(ty_f - 0.230, max(0.18, tx_f - 0.072)))
            j1_b = max(942, min(1118, int(round(1042 - yaw_b / mcl.STS_DEG_PER_TICK))))
            j4_b = 2370 if tx_f >= 0.62 else 2490
            pose_b = [j1_b, 1015, 3046, j4_b, 2001]
    return pose_a, pose_b


def dock_to_target(sess, arm_pos5, arm_b_pos5, gim_pan, gim_tilt, mode="trash", arm_side="A", target_kind=None, max_iters=14, initial_target=None, initial_wall=None, world=None, hold_grip_a=False, hold_grip_b=False):
    """Continuous real-time 3-camera visual pursuit + precision final docking for Right Arm A or Left Arm B:
      - Streams continuous omni-wheel velocity `(vx, vy, wz)` at ~5 Hz WITHOUT stop-and-wait pauses while `dist_err > 0.065 m`.
      - Simultaneously lifts and pans BOTH free wrist 3D cameras (`TRACK_FWD`) + Head Gimbal (`g10/g11`) to track the target live.
      - Actively curves around any other floor trash items (`other_trash_avoid`) so approaching item 1 NEVER bumps item 2!
    """
    if mode == "trash":
        goal_x = LEFT_TRASH_DOCK_X if arm_side == "B" else TRASH_DOCK_X
        goal_y = LEFT_TRASH_DOCK_Y if arm_side == "B" else TRASH_DOCK_Y
    else:
        goal_x = LEFT_BIN_DOCK_X if arm_side == "B" else BIN_DOCK_X
        goal_y = LEFT_BIN_DOCK_Y if arm_side == "B" else BIN_DOCK_Y
    tol_m = TRASH_SWEET_TOL_M if mode == "trash" else BIN_SWEET_TOL_M
    want_wrist_srcs = ("lwrist_rgbd_3d", "lwrist_rgb_ray") if arm_side == "B" else ("rwrist_rgbd_3d", "rwrist_rgb_ray")
    want_wrist_src = want_wrist_srcs[0]
    wrist_key = "lwrist" if arm_side == "B" else "rwrist"

    log = []
    expected_xy = list(initial_target["xyz_chassis_m"][:2]) if (initial_target and initial_target.get("xyz_chassis_m")) else None
    ghost_xy = []
    prev_raw_head_xy = None
    last_trans_m = 0.0
    known_wall = dict(initial_wall or {})
    last_obs = None
    last_bundle = None
    wrist_missing_streak = 0
    bin_meas_n = 0
    handoff_nudge_idx = 0
    streaming_now = False
    stream_ticks = 0
    max_stream_ticks = 58
    stat_iters = 0
    just_stopped_stream = False
    HANDOFF_NUDGES = (
        [(0.055, 0.045), (0.040, -0.045), (-0.055, 0.035)]
        if arm_side == "B"
        else [(0.055, -0.055), (0.040, 0.045), (-0.055, -0.035)]
    )

    def _ensure_stream_stopped(release_servos=False):
        nonlocal streaming_now, gim_pan, gim_tilt, arm_pos5, arm_b_pos5, expected_xy
        if not streaming_now:
            return
        rs = sess.call({"op": "stop_stream_drive", "hold_grip_a": hold_grip_a, "hold_grip_b": hold_grip_b, "release_servos": release_servos})
        streaming_now = False
        gim_pan, gim_tilt = rs["gimbal"]
        arm_pos5 = rs["arm_pos5"]
        if rs.get("arm_b_pos5"):
            arm_b_pos5 = rs["arm_b_pos5"]
        if expected_xy is not None and rs.get("odom"):
            ox_s, oy_s, oyaw_s = float(rs["odom"][0]), float(rs["odom"][1]), float(rs["odom"][2]) * 0.83
            px_s, py_s = expected_xy[0] - ox_s, expected_xy[1] - oy_s
            if abs(oyaw_s) >= 0.5:
                th_s = math.radians(oyaw_s)
                expected_xy = [math.cos(th_s) * px_s + math.sin(th_s) * py_s, -math.sin(th_s) * px_s + math.cos(th_s) * py_s]
            else:
                expected_xy = [px_s, py_s]

    # Pre-raise Right Arm A only if not already in the target pose / gimbal sector (avoids redundant 0.6s settle pause!)
    if expected_xy is not None:
        pa0, pb0 = compute_wrist_track_poses(expected_xy[0], expected_xy[1], arm_side, hold_grip_a, hold_grip_b, mode)
        aim_p0, aim_t0 = aim_head_pan_tilt_for_xy(max(0.24, expected_xy[0]), expected_xy[1])
        want_pa = pa0 or OBS_A
        arm_diff = max((abs(int(a) - int(b)) for a, b in zip(arm_pos5, want_pa)), default=0) if not hold_grip_a else 0
        gim_diff = max(abs(int(gim_pan) - int(aim_p0)), abs(int(gim_tilt) - int(aim_t0)))
        if arm_diff > 18 or gim_diff > 35:
            rp0 = sess.call({
                "op": "set_dual_scan_pose", "pan": aim_p0, "tilt": aim_t0,
                "pose_a": want_pa, "pose_b": pb0 or OBS_B,
                "hold_grip_a": hold_grip_a, "hold_grip_b": hold_grip_b,
                "keep_torque_a": True,
            })
            gim_pan, gim_tilt = rp0["gimbal"]
            if not hold_grip_a:
                arm_pos5 = rp0["arm_pos5"]
            if not hold_grip_b and rp0.get("arm_b_pos5"):
                arm_b_pos5 = rp0["arm_b_pos5"]

    it = 0
    while stat_iters < max_iters and stream_ticks < max_stream_ticks:
        it += 1
        t_loop0 = time.monotonic()
        need_fresh = (it == 1) or just_stopped_stream
        just_stopped_stream = False
        obs, bundle = tp.observe_clean_scene(arm_pos5, gim_pan, gim_tilt, arm_b_pos5=arm_b_pos5, fresh=need_fresh)
        w_online = obs.get("lwrist_online", True) if arm_side == "B" else obs.get("rwrist_online", True)
        if not w_online:
            wrist_missing_streak += 1
            if wrist_missing_streak >= 4:
                _ensure_stream_stopped()
                return {"docked": False, "abort_reason": f"{wrist_key}_camera_offline", "steps": log, "obs": obs, "bundle": bundle, "gimbal": [gim_pan, gim_tilt], "arm_pos5": arm_pos5, "arm_b_pos5": arm_b_pos5}
        else:
            wrist_missing_streak = 0

        wclr = obs.get("wall_clearance") or {}
        left_y_m = float(wclr.get("left_y_m", known_wall.get("left_m", 1.5)))
        right_y_m = float(wclr.get("right_y_m", known_wall.get("right_m", 1.5)))
        if world is not None:
            if (obs.get("trash_bin") or {}).get("visible"):
                world.update_bin(obs["trash_bin"])
            world.ingest_items(obs.get("trash_items") or [])

        def _is_ghost(c):
            cx, cy = float(c["xyz_chassis_m"][0]), float(c["xyz_chassis_m"][1])
            if world is not None and world.is_near_bin_or_cleaned(cx, cy, c.get("kind")):
                return True
            if c.get("source") != "head_rgb_ray" or not ghost_xy:
                return False
            return any(math.hypot(cx - gx, cy - gy) <= 0.13 for gx, gy in ghost_xy)

        def _pick(o, enforce_continuity=True):
            if mode == "bin":
                # Prefer the active arm's own 3D wrist bin detection when visible!
                wb = (o.get(wrist_key) or {}).get("trash_bin") or {}
                b = wb if wb.get("visible") else (o.get("trash_bin") or {})
                if not b.get("visible"):
                    return None
                if enforce_continuity and expected_xy is not None:
                    if math.hypot(b["xyz_chassis_m"][0] - expected_xy[0], b["xyz_chassis_m"][1] - expected_xy[1]) > 0.90:
                        return None
                return b
            # Prefer active wrist 3D items first when in close range, then fused items
            w_items = [c for c in ((o.get(wrist_key) or {}).get("trash_items") or []) if not _is_ghost(c)]
            f_items = [c for c in (o.get("trash_items") or []) if not _is_ghost(c)]
            items = w_items + [c for c in f_items if all(math.hypot(c["xyz_chassis_m"][0] - w["xyz_chassis_m"][0], c["xyz_chassis_m"][1] - w["xyz_chassis_m"][1]) > 0.08 for w in w_items)]
            if target_kind:
                items = [c for c in items if c["kind"] == target_kind]
            if enforce_continuity and expected_xy is not None:
                cont = [
                    c for c in items
                    if math.hypot(c["xyz_chassis_m"][0] - expected_xy[0], c["xyz_chassis_m"][1] - expected_xy[1]) <= 0.36
                ]
                if cont:
                    cont.sort(
                        key=lambda c: (
                            0 if c.get("source") in want_wrist_srcs else 1,
                            math.hypot(c["xyz_chassis_m"][0] - expected_xy[0], c["xyz_chassis_m"][1] - expected_xy[1]),
                        )
                    )
                    return cont[0]
                return None
            return items[0] if items else None

        tgt = _pick(obs)

        # Body-locked self-ghost guard: a real floor object MUST shift in base_link when the chassis translates >=13 cm!
        if (
            mode == "trash"
            and tgt is not None
            and tgt.get("source") == "head_rgb_ray"
            and prev_raw_head_xy is not None
            and last_trans_m >= 0.13
        ):
            app_shift = math.hypot(
                float(tgt["xyz_chassis_m"][0]) - prev_raw_head_xy[0],
                float(tgt["xyz_chassis_m"][1]) - prev_raw_head_xy[1],
            )
            if app_shift < 0.28 * last_trans_m:
                ghost_pt = [round(float(tgt["xyz_chassis_m"][0]), 4), round(float(tgt["xyz_chassis_m"][1]), 4)]
                ghost_xy.append(ghost_pt)
                log.append({"iter": it, "action": "rejected_body_locked_ghost", "ghost_xy_m": ghost_pt, "last_trans_m": round(last_trans_m, 4)})
                prev_raw_head_xy = None
                expected_xy = None
                tgt = _pick(obs, enforce_continuity=False)

        # If target temporarily leaves view: stop continuous roll first, then check relaxed continuity & expected aim!
        if tgt is None:
            if streaming_now:
                _ensure_stream_stopped()
                obs, bundle = tp.observe_clean_scene(arm_pos5, gim_pan, gim_tilt, arm_b_pos5=arm_b_pos5, fresh=True)
                tgt = _pick(obs) or _pick(obs, enforce_continuity=False)
        if tgt is None and expected_xy is not None:
            aim_p_e, aim_t_e = aim_head_pan_tilt_for_xy(max(0.24, expected_xy[0]), expected_xy[1])
            pa_e, pb_e = compute_wrist_track_poses(expected_xy[0], expected_xy[1], arm_side, hold_grip_a, hold_grip_b, mode)
            rp_e = sess.call({
                "op": "set_dual_scan_pose", "pan": aim_p_e, "tilt": aim_t_e,
                "pose_a": pa_e or OBS_A, "pose_b": pb_e or OBS_B,
                "hold_grip_a": hold_grip_a, "hold_grip_b": hold_grip_b,
                "keep_torque_a": True,
            })
            gim_pan, gim_tilt = rp_e["gimbal"]
            if not hold_grip_a:
                arm_pos5 = rp_e["arm_pos5"]
            if not hold_grip_b and rp_e.get("arm_b_pos5"):
                arm_b_pos5 = rp_e["arm_b_pos5"]
            obs, bundle = tp.observe_clean_scene(arm_pos5, gim_pan, gim_tilt, arm_b_pos5=arm_b_pos5, fresh=True)
            tgt = _pick(obs) or _pick(obs, enforce_continuity=False)
        if tgt is None:
            stat_iters += 1
            def _set_g(p_v, t_v, rel_v):
                if mode == "trash":
                    # Keep Right Arm A steady at OBS_A (close) or TRACK_NEAR_A (far) without swinging left/right!
                    pa_s = OBS_A if (expected_xy is not None and expected_xy[0] <= 0.46) else TRACK_NEAR_A
                    rg = sess.call({
                        "op": "set_dual_scan_pose", "pan": int(p_v), "tilt": int(t_v),
                        "pose_a": pa_s, "pose_b": OBS_B, "hold_grip_a": hold_grip_a, "hold_grip_b": hold_grip_b,
                        "keep_torque_a": True,
                    })
                    return rg["gimbal"][0], rg["gimbal"][1], rg.get("aborted")
                rg = sess.call({"op": "set_gimbal_pose", "pan": int(p_v), "tilt": int(t_v), "release": bool(rel_v)})
                return rg["gimbal"][0], rg["gimbal"][1], rg.get("aborted")

            prefer_r = (mode == "bin" and arm_side == "A") or (expected_xy is not None and expected_xy[1] < -0.05) or (left_y_m < 0.62)
            scan = scan_gimbal_for_scene(
                _set_g, gim_pan, gim_tilt,
                want=("bin" if mode == "bin" else "trash"),
                prefer_right=prefer_r,
                target_kind=(target_kind if mode == "trash" else None),
                max_steps=2,
                arm_pos5=arm_pos5,
                arm_b_pos5=arm_b_pos5,
            )
            gim_pan, gim_tilt = scan["gimbal"]
            if mode == "trash":
                park_pose_a = OBS_A if (expected_xy is not None and expected_xy[0] <= 0.46) else TRACK_NEAR_A
                rp_park = sess.call({
                    "op": "set_dual_scan_pose", "pan": gim_pan, "tilt": gim_tilt,
                    "pose_a": park_pose_a, "pose_b": OBS_B, "hold_grip_a": hold_grip_a, "hold_grip_b": hold_grip_b,
                    "keep_torque_a": True,
                })
                arm_pos5 = rp_park["arm_pos5"]
                if rp_park.get("arm_b_pos5"):
                    arm_b_pos5 = rp_park["arm_b_pos5"]
            log.append({"iter": it, "action": "gimbal_2turn_rescan", "mode": mode, "arm": arm_side, "found": scan["found"], "steps": scan.get("steps_count", 0), "gimbal": [gim_pan, gim_tilt]})
            if scan.get("aborted"):
                return {"docked": False, "abort_reason": scan["aborted"], "steps": log, "obs": obs, "bundle": bundle, "gimbal": [gim_pan, gim_tilt], "arm_pos5": arm_pos5, "arm_b_pos5": arm_b_pos5}
            if not scan["found"]:
                # If one arm is ALREADY holding grasped trash and we cannot see a 2nd trash item after 2 gimbal checks,
                # DO NOT spin/wander around the room — abort 2nd pick cleanly so we immediately go drop at the bin!
                if mode == "trash" and (hold_grip_a or hold_grip_b):
                    tgt = None
                else:
                    if mode == "bin":
                        spin_deg = 52.0 if ((expected_xy and expected_xy[1] > 0.10) or arm_side == "B") and left_y_m >= 0.60 else -55.0
                    else:
                        if left_y_m < 0.65:
                            spin_deg = -55.0
                        elif right_y_m < 0.65:
                            spin_deg = 55.0
                        elif expected_xy is not None:
                            spin_deg = -52.0 if expected_xy[1] < -0.02 else 52.0
                        else:
                            spin_deg = -52.0
                    drv_s = sess.call({"op": "drive_step", "dx_m": 0.0, "dy_m": 0.0, "dyaw_rad": math.radians(spin_deg)})
                    prev_raw_head_xy = None
                    last_trans_m = 0.0
                    log.append({"iter": it, "action": "chassis_spin_rescan", "mode": mode, "spin_deg": spin_deg, "drive": drv_s})
                    if drv_s.get("aborted"):
                        return {"docked": False, "abort_reason": drv_s["aborted"], "steps": log, "obs": obs, "bundle": bundle, "gimbal": [gim_pan, gim_tilt], "arm_pos5": arm_pos5, "arm_b_pos5": arm_b_pos5}
                    if expected_xy is not None and drv_s.get("odom"):
                        ox_s, oy_s, oyaw_s = float(drv_s["odom"][0]), float(drv_s["odom"][1]), float(drv_s["odom"][2]) * 0.83
                        px_s, py_s = expected_xy[0] - ox_s, expected_xy[1] - oy_s
                        th_s = math.radians(oyaw_s)
                        expected_xy = [math.cos(th_s) * px_s + math.sin(th_s) * py_s, -math.sin(th_s) * px_s + math.cos(th_s) * py_s]
                    obs, bundle = tp.observe_clean_scene(arm_pos5, gim_pan, gim_tilt, arm_b_pos5=arm_b_pos5, fresh=True)
                    tgt = _pick(obs, enforce_continuity=(mode == "trash" and expected_xy is not None))
                    if tgt is None:
                        scan = scan_gimbal_for_scene(
                            _set_g, gim_pan, gim_tilt,
                            want=("bin" if mode == "bin" else "trash"),
                            prefer_right=(spin_deg < 0),
                            target_kind=(target_kind if mode == "trash" else None),
                            max_steps=2,
                            arm_pos5=arm_pos5,
                            arm_b_pos5=arm_b_pos5,
                        )
                        gim_pan, gim_tilt = scan["gimbal"]
                        if mode == "trash":
                            rp_park = sess.call({
                                "op": "set_dual_scan_pose", "pan": gim_pan, "tilt": gim_tilt,
                                "pose_a": OBS_A, "pose_b": OBS_B, "hold_grip_a": hold_grip_a, "hold_grip_b": hold_grip_b,
                            })
                            arm_pos5 = rp_park["arm_pos5"]
                            if rp_park.get("arm_b_pos5"):
                                arm_b_pos5 = rp_park["arm_b_pos5"]
            if tgt is None and scan["found"]:
                time.sleep(0.08)
                obs, bundle = tp.observe_clean_scene(arm_pos5, gim_pan, gim_tilt, arm_b_pos5=arm_b_pos5, fresh=True)
                tgt = _pick(obs, enforce_continuity=(mode == "trash" and expected_xy is not None)) or _pick(obs, enforce_continuity=False)
                if tgt is None:
                    if mode == "bin" and (scan.get("head_bin") or {}).get("visible"):
                        tgt = scan["head_bin"]
                    elif mode == "trash" and scan.get("head_items"):
                        cands_h = [c for c in scan["head_items"] if not _is_ghost(c)]
                        if cands_h:
                            tgt = cands_h[0]

        if tgt is None:
            _ensure_stream_stopped()
            return {
                "docked": False,
                "abort_reason": f"{mode}_target_lost",
                "steps": log,
                "obs": obs,
                "bundle": bundle,
                "gimbal": [gim_pan, gim_tilt],
                "arm_pos5": arm_pos5,
                "arm_b_pos5": arm_b_pos5,
            }

        last_obs, last_bundle = obs, bundle
        raw_tx, raw_ty = float(tgt["xyz_chassis_m"][0]), float(tgt["xyz_chassis_m"][1])
        tx, ty = raw_tx, raw_ty
        if mode == "bin":
            if expected_xy is not None and bin_meas_n > 0 and tgt.get("source") == "head_rgb_ray":
                tx = expected_xy[0] + BIN_EMA_ALPHA * (tx - expected_xy[0])
                ty = expected_xy[1] + BIN_EMA_ALPHA * (ty - expected_xy[1])
            bin_meas_n += 1
        expected_xy = [tx, ty]
        ex = tx - goal_x
        ey = ty - goal_y
        dist_err = math.hypot(ex, ey)

        # =====================================================================
        # LAG-FREE CLOSED-LOOP APPROACH & PRECISION LOCK:
        # Uses `drive_step` + `fresh=True` (zero frame-lag mismatch!) while
        # keeping Right Arm A steady at `TRACK_NEAR_A` (>0.48 m) -> `OBS_A` (<=0.48 m)
        # and curving smoothly around any other floor trash item!
        # =====================================================================
        if dist_err > 0.068 and False:
            stream_ticks += 1
            # 1) Avoid bumping the trash bin or OTHER floor trash items on the way to `(tx, ty)`!
            vy_avoid = 0.0
            bin_obs = obs.get("trash_bin") or {}
            if mode == "trash" and bin_obs.get("visible") and ex > 0.14:
                bx, by = float(bin_obs["xyz_chassis_m"][0]), float(bin_obs["xyz_chassis_m"][1])
                if 0.14 <= bx < tx - 0.05 and abs(by) < 0.25:
                    vy_avoid += -0.055 if (by >= 0.0 or left_y_m < 0.55) else 0.055

            if mode == "trash":
                other_pts = []
                for oc in (obs.get("trash_items") or []):
                    ox, oy = float(oc["xyz_chassis_m"][0]), float(oc["xyz_chassis_m"][1])
                    if math.hypot(ox - tx, oy - ty) >= 0.14:
                        other_pts.append((ox, oy))
                if world is not None:
                    for m_o in world.uncleaned_items():
                        ox, oy = m_o["pred_chassis_xy"]
                        if math.hypot(ox - tx, oy - ty) >= 0.16 and all(math.hypot(ox - p[0], oy - p[1]) > 0.14 for p in other_pts):
                            other_pts.append((ox, oy))
                for ox, oy in other_pts:
                    # Chassis + wheel radius is ~0.24 m: if another trash item sits in our forward corridor, curve around it!
                    if -0.05 <= ox <= tx + 0.03 and abs(oy) <= 0.30 and dist_err > 0.11:
                        lat_push = max(0.025, (0.31 - abs(oy)) * 0.26)
                        if arm_side == "B" and oy <= ty + 0.02 and left_y_m >= 0.48:
                            vy_avoid += lat_push   # steer LEFT (+Y) around center/right block while approaching left paper!
                        elif arm_side == "A" and oy >= ty - 0.02 and right_y_m >= 0.48:
                            vy_avoid -= lat_push   # steer RIGHT (-Y) around center/left paper while approaching right block!
                        else:
                            vy_avoid += lat_push if (oy < 0.0 and left_y_m >= 0.48) else -lat_push

            spd = min(0.110, max(0.038, dist_err * 0.42))
            vx_cmd = spd * (ex / max(dist_err, 1e-6))
            vy_cmd = spd * (ey / max(dist_err, 1e-6)) + vy_avoid
            # Wall clearance guards
            if vy_cmd > 0.005 and left_y_m < 0.44:
                vy_cmd = 0.0
            elif vy_cmd > 0.028 and left_y_m < 0.56:
                vy_cmd = 0.028
            if vy_cmd < -0.005 and right_y_m < 0.42:
                vy_cmd = 0.0
            elif vy_cmd < -0.028 and right_y_m < 0.54:
                vy_cmd = -0.028

            # Smooth simultaneous heading alignment while translating (eliminates stop-and-spin + sideways crabbing!)
            wz_cmd = 0.0
            if tx > 0.50 and abs(ey) > 0.13:
                yaw_err = math.atan2(ey, max(0.25, ex))
                wz_cmd = max(-0.20, min(0.20, yaw_err * 0.52))
            elif (left_y_m < 0.48 and ey > 0.08) or (right_y_m < 0.46 and ey < -0.08):
                yaw_err = math.atan2(ey, max(0.25, ex))
                wz_cmd = max(-0.24, min(0.24, yaw_err * 0.65))

            # Predict target XY 0.20 s ahead from 3D coordinates (immune to cached-frame h_uv runaway feedback!)
            pred_x = max(0.24, tx - vx_cmd * 0.20)
            pred_y = ty - vy_cmd * 0.20
            trk_pan, trk_tilt = aim_head_pan_tilt_for_xy(pred_x, pred_y)
            pa_trk, pb_trk = compute_wrist_track_poses(pred_x, pred_y, arm_side, hold_grip_a, hold_grip_b, mode)

            rt = sess.call({
                "op": "drive_track_tick",
                "vx": vx_cmd, "vy": vy_cmd, "wz": wz_cmd,
                "pan": trk_pan, "tilt": trk_tilt,
                "pose_a": pa_trk, "pose_b": pb_trk,
                "hold_grip_a": hold_grip_a, "hold_grip_b": hold_grip_b,
            })
            streaming_now = True
            gim_pan, gim_tilt = rt["gimbal"]
            if not hold_grip_a:
                arm_pos5 = rt["arm_pos5"]
            if not hold_grip_b and rt.get("arm_b_pos5"):
                arm_b_pos5 = rt["arm_b_pos5"]
            if rt.get("aborted"):
                _ensure_stream_stopped()
                return {"docked": False, "abort_reason": str(rt["aborted"]), "steps": log, "obs": last_obs, "bundle": last_bundle, "gimbal": [gim_pan, gim_tilt], "arm_pos5": arm_pos5, "arm_b_pos5": arm_b_pos5}
            if rt.get("odom"):
                ox_m, oy_m, oyaw_deg = float(rt["odom"][0]), float(rt["odom"][1]), float(rt["odom"][2]) * 0.83
                px = expected_xy[0] - ox_m
                py = expected_xy[1] - oy_m
                if abs(oyaw_deg) >= 0.4:
                    th = math.radians(oyaw_deg)
                    expected_xy = [math.cos(th) * px + math.sin(th) * py, -math.sin(th) * px + math.cos(th) * py]
                else:
                    expected_xy = [px, py]
            log.append({
                "iter": it, "mode": mode, "arm": arm_side, "action": "stream_pursuit_tick",
                "target_xy": [round(tx, 4), round(ty, 4)], "src": tgt.get("source"),
                "dock_err_m": [round(ex, 4), round(ey, 4)], "vy_avoid": round(vy_avoid, 4),
                "cmd_vel": rt.get("cmd_vel"), "odom": rt.get("odom"),
            })
            rem_sleep = 0.24 - (time.monotonic() - t_loop0)
            if rem_sleep > 0.005:
                time.sleep(rem_sleep)
            continue

        # =====================================================================
        # CLOSE-IN PRECISION LOCK (`dist_err <= 0.068 m`):
        # Smoothly stop continuous roll, park active arm at calibrated OBS_A/OBS_B,
        # and lock final 3D stereo position within `tol_m` (1.6 cm)!
        # =====================================================================
        if streaming_now:
            _ensure_stream_stopped()
            just_stopped_stream = True
            if mode == "trash":
                if arm_side == "A" and not hold_grip_a and max(abs(a - b) for a, b in zip(arm_pos5, OBS_A)) > 24:
                    arm_pos5 = sess.call({"op": "set_arm_pose", "arm": "A", "pose5": OBS_A, "keep_torque": False})["arm_pos5"]
                elif arm_side == "B" and not hold_grip_b and arm_b_pos5 and max(abs(a - b) for a, b in zip(arm_b_pos5, OBS_B)) > 24:
                    arm_b_pos5 = sess.call({"op": "set_arm_pose", "arm": "B", "pose5": OBS_B, "keep_torque": False})["arm_pos5"]
            continue

        stat_iters += 1
        # Keep head camera tracking target during close-in
        h_uv = tgt.get("head_uv") or (tgt.get("uv") if tgt.get("source") == "head_rgb_ray" else None)
        if h_uv and (h_uv[1] > 365 or h_uv[1] < 105 or abs(h_uv[0] - 320.0) > 170):
            trk_pan = max(1780, min(2340, int(round(gim_pan + (h_uv[0] - 320.0) * 0.68))))
            trk_tilt = max(2075, min(2400, int(round(gim_tilt - (h_uv[1] - 255.0) * 0.72))))
            if abs(trk_pan - gim_pan) >= 18 or abs(trk_tilt - gim_tilt) >= 18:
                rg = sess.call({"op": "set_gimbal_pose", "pan": trk_pan, "tilt": trk_tilt, "release": True})
                gim_pan, gim_tilt = rg["gimbal"]

        # Ensure active picking arm is parked at calibrated OBS_A / OBS_B when close (< 0.48 m) so 3D stereo locks straight down
        if mode == "trash" and tgt["xyz_chassis_m"][0] <= 0.48:
            if arm_side == "A" and not hold_grip_a and max(abs(a - b) for a, b in zip(arm_pos5, OBS_A)) > 28:
                arm_pos5 = sess.call({"op": "set_arm_pose", "arm": "A", "pose5": OBS_A, "keep_torque": False})["arm_pos5"]
                obs_n, bundle_n = tp.observe_clean_scene(arm_pos5, gim_pan, gim_tilt, arm_b_pos5=arm_b_pos5, fresh=True)
                tgt_n = _pick(obs_n)
                if tgt_n is not None:
                    obs, bundle, tgt = obs_n, bundle_n, tgt_n
                    last_obs, last_bundle = obs, bundle
                    raw_tx, raw_ty = float(tgt["xyz_chassis_m"][0]), float(tgt["xyz_chassis_m"][1])
                    tx, ty = raw_tx, raw_ty
                    expected_xy = [tx, ty]
                    ex, ey = tx - goal_x, ty - goal_y
                    dist_err = math.hypot(ex, ey)
            elif arm_side == "B" and not hold_grip_b and arm_b_pos5 and max(abs(a - b) for a, b in zip(arm_b_pos5, OBS_B)) > 28:
                arm_b_pos5 = sess.call({"op": "set_arm_pose", "arm": "B", "pose5": OBS_B, "keep_torque": False})["arm_pos5"]
                obs_n, bundle_n = tp.observe_clean_scene(arm_pos5, gim_pan, gim_tilt, arm_b_pos5=arm_b_pos5, fresh=True)
                tgt_n = _pick(obs_n)
                if tgt_n is not None:
                    obs, bundle, tgt = obs_n, bundle_n, tgt_n
                    last_obs, last_bundle = obs, bundle
                    raw_tx, raw_ty = float(tgt["xyz_chassis_m"][0]), float(tgt["xyz_chassis_m"][1])
                    tx, ty = raw_tx, raw_ty
                    expected_xy = [tx, ty]
                    ex, ey = tx - goal_x, ty - goal_y
                    dist_err = math.hypot(ex, ey)

        # Closer standoff requirement for bin drop (`raw_tx <= 0.418`) so items drop dead-center inside the box!
        bin_ok = (
            mode == "bin"
            and raw_tx <= 0.418
            and (
                (tgt.get("source") in want_wrist_srcs and dist_err <= BIN_LOCK_TOL_M)
                or (bin_meas_n >= 3 and dist_err <= 0.048)
            )
        )
        if bin_ok or (dist_err <= tol_m and (tgt.get("source") in want_wrist_srcs or (mode == "bin" and raw_tx <= 0.410 and dist_err <= 0.032))):
            _ensure_stream_stopped()
            log.append({"iter": it, "action": "dock_locked", "mode": mode, "arm": arm_side, "target": tgt, "dist_err_m": round(dist_err, 4)})
            return {
                "docked": True,
                "target": tgt,
                "steps": log,
                "obs": last_obs,
                "bundle": last_bundle,
                "gimbal": [gim_pan, gim_tilt],
                "arm_pos5": arm_pos5,
                "arm_b_pos5": arm_b_pos5,
            }

        # Prevent deadband stall: if head_rgb_ray reached tol_m in trash mode, micro-nudge into active wrist FOV!
        if mode == "trash" and tgt.get("source") not in want_wrist_srcs and dist_err <= max(tol_m, 0.035):
            nx, ny = HANDOFF_NUDGES[handoff_nudge_idx % len(HANDOFF_NUDGES)]
            if ny > 0 and left_y_m < 0.42:
                ny = 0.0
            handoff_nudge_idx += 1
            drv = sess.call({"op": "drive_step", "dx_m": nx, "dy_m": ny, "dyaw_rad": 0.0})
            prev_raw_head_xy = None
            last_trans_m = 0.0
            if drv.get("aborted"):
                return {"docked": False, "abort_reason": str(drv["aborted"]), "steps": log, "obs": last_obs, "bundle": last_bundle, "gimbal": [gim_pan, gim_tilt], "arm_pos5": arm_pos5, "arm_b_pos5": arm_b_pos5}
            log.append({"iter": it, "action": "wrist_handoff_nudge", "mode": mode, "arm": arm_side, "target": tgt, "nudge_m": [nx, ny], "drive": drv})
            if drv.get("odom"):
                expected_xy = [expected_xy[0] - float(drv["odom"][0]), expected_xy[1] - float(drv["odom"][1])]
            continue
        elif tgt.get("source") in want_wrist_srcs:
            handoff_nudge_idx = 0

        gain = 0.78 if dist_err > 0.14 else 0.85
        step_len = min(0.14 if dist_err > 0.25 else 0.08, dist_err * gain)
        dy_avoid = 0.0
        bin_obs = obs.get("trash_bin") or {}
        if mode == "trash" and bin_obs.get("visible") and ex > 0.14:
            bx, by = float(bin_obs["xyz_chassis_m"][0]), float(bin_obs["xyz_chassis_m"][1])
            if 0.14 <= bx < tx - 0.05 and abs(by) < 0.25:
                dy_avoid += -0.09 if (by >= 0.0 or left_y_m < 0.55) else 0.09
        if mode == "trash" and dist_err > 0.14:
            other_pts = []
            for oc in (obs.get("trash_items") or []):
                ox, oy = float(oc["xyz_chassis_m"][0]), float(oc["xyz_chassis_m"][1])
                if math.hypot(ox - tx, oy - ty) >= 0.14:
                    other_pts.append((ox, oy))
            if world is not None:
                for m_o in world.uncleaned_items():
                    ox, oy = m_o["pred_chassis_xy"]
                    if math.hypot(ox - tx, oy - ty) >= 0.16 and all(math.hypot(ox - p[0], oy - p[1]) > 0.14 for p in other_pts):
                        other_pts.append((ox, oy))
            for ox, oy in other_pts:
                if -0.05 <= ox <= tx + 0.03 and abs(oy) <= 0.30:
                    lat_push = max(0.05, (0.31 - abs(oy)) * 0.35)
                    dy_avoid += lat_push if (oy >= ty - 0.02 and left_y_m >= 0.48 and arm_side == "B") else (
                        -lat_push if (oy >= ty - 0.02 and right_y_m >= 0.48) else lat_push
                    )
        dx_cmd = step_len * (ex / max(dist_err, 1e-6))
        dy_cmd = step_len * (ey / max(dist_err, 1e-6)) + dy_avoid
        if dy_cmd > 0.01 and left_y_m < 0.44:
            dy_cmd = 0.0
        elif dy_cmd > 0.04 and left_y_m < 0.56:
            dy_cmd = min(dy_cmd, 0.04)
        if dy_cmd < -0.01 and right_y_m < 0.42:
            dy_cmd = 0.0
        elif dy_cmd < -0.04 and right_y_m < 0.54:
            dy_cmd = max(dy_cmd, -0.04)
        # Rotate in-place FIRST whenever target/dock offset is > 20 deg off-axis (prevents giant sideways crabbing & collisions!)
        yaw_to_goal = math.atan2(ey, max(0.16, tx))
        need_wall_pivot = (left_y_m < 0.46 and ey > 0.09 and tx > 0.36) or (right_y_m < 0.44 and ey < -0.09 and tx > 0.36)
        need_target_pivot = (dist_err > 0.15 and abs(yaw_to_goal) > math.radians(20.0))
        if need_wall_pivot or need_target_pivot:
            dyaw_cmd = max(-0.55, min(0.55, yaw_to_goal * 0.85))
            drv = sess.call({"op": "drive_step", "dx_m": 0.0, "dy_m": 0.0, "dyaw_rad": dyaw_cmd})
        else:
            drv = sess.call({"op": "drive_step", "dx_m": dx_cmd, "dy_m": dy_cmd, "dyaw_rad": 0.0})
        just_stopped_stream = True  # force fresh=True on next observation!
        if tgt.get("source") == "head_rgb_ray" and drv.get("odom"):
            prev_raw_head_xy = [raw_tx, raw_ty]
            last_trans_m = math.hypot(float(drv["odom"][0]), float(drv["odom"][1]))
        else:
            prev_raw_head_xy = None
            last_trans_m = 0.0

        if drv.get("aborted"):
            return {"docked": False, "abort_reason": str(drv["aborted"]), "steps": log, "obs": last_obs, "bundle": last_bundle, "gimbal": [gim_pan, gim_tilt], "arm_pos5": arm_pos5, "arm_b_pos5": arm_b_pos5}

        log.append({"iter": it, "mode": mode, "arm": arm_side, "target": tgt, "dock_err_m": [round(ex, 4), round(ey, 4)], "wall_y_m": [round(left_y_m, 3), round(right_y_m, 3)], "drive": drv})
        if drv.get("odom"):
            ox_m, oy_m, oyaw_deg = float(drv["odom"][0]), float(drv["odom"][1]), float(drv["odom"][2]) * 0.83
            px = expected_xy[0] - ox_m
            py = expected_xy[1] - oy_m
            if abs(oyaw_deg) >= 1.0:
                th = math.radians(oyaw_deg)
                ct_h, st_h = math.cos(th), math.sin(th)
                expected_xy = [ct_h * px + st_h * py, -st_h * px + ct_h * py]
            else:
                expected_xy = [px, py]

    _ensure_stream_stopped()
    return {
        "docked": False,
        "abort_reason": f"{mode}_max_dock_iters_exceeded",
        "steps": log,
        "obs": last_obs,
        "bundle": last_bundle,
        "gimbal": [gim_pan, gim_tilt],
        "arm_pos5": arm_pos5,
        "arm_b_pos5": arm_b_pos5,
    }


def grasp_trash_and_carry(sess, gim_pan, gim_tilt, arm_a_pos5, arm_b_pos5, preferred_kind=None, arm_side="A"):
    """Execute closed-loop 3D grasp of `black_block` or `white_paper` using either:
      - `arm_side='A'` (Right Arm A + `rwrist` RGB-D -> lifts into `CARRY_A`)
      - `arm_side='B'` (Left Arm B + `lwrist` RGB-D -> lifts into `CARRY_B` and releases B.j1..j5 while locking B.j6!)
    """
    is_left = (arm_side == "B")
    arm_kin = rkin.Arm(arm_side)
    obs_pose = OBS_B if is_left else OBS_A
    carry_pose = CARRY_B if is_left else CARRY_A
    g_open = GRIP_OPEN_B if is_left else GRIP_OPEN
    g_close_paper = GRIP_CLOSE_PAPER_B if is_left else GRIP_CLOSE_PAPER
    g_close_hard = GRIP_CLOSE_HARD_B if is_left else GRIP_CLOSE_HARD
    wrist_key = "lwrist" if is_left else "rwrist"

    prep = sess.call({"op": "arm_enable_and_open", "arm": arm_side, "grip_open": g_open})
    cur5 = prep["pos"][:5]
    if max(abs(a - b) for a, b in zip(cur5, obs_pose)) > 24:
        cur5 = sess.call({"op": "move_wait", "arm": arm_side, "wps": build_elbow_first_retract_wps(cur5, obs_pose), "tol": 24, "vel_tol": 3})["pos"][:5]
    if is_left:
        arm_b_pos5 = list(cur5)
    else:
        arm_a_pos5 = list(cur5)

    # Fast single-wrist RGB fetch + detection (cuts pre-grasp pause from ~3.2s down to ~0.4s!)
    w_im0, w_jpg0, w_dep0, w_intr0, _ = fetch_wrist_rgbd_for_arm(bot=arm_side, fresh=True)
    snaps_before, _ = save_clean_snapshots(f"grasp-{arm_side.lower()}-before", raw_bundle={wrist_key: (w_im0, w_jpg0)})[0:2]
    sc0 = tp.detect_wrist_scene_3d(w_im0, w_dep0, w_intr0, cur5, bot=arm_side)
    w_items = [x for x in (sc0.get("trash_items") or []) if (preferred_kind is None or x["kind"] == preferred_kind)]
    if not w_items:
        w_items = sc0.get("trash_items") or []
    if not w_items:
        obs0, _ = tp.observe_clean_scene(arm_a_pos5, gim_pan, gim_tilt, arm_b_pos5=arm_b_pos5, fresh=True)
        w_items = [x for x in (obs0[wrist_key].get("trash_items") or []) if (preferred_kind is None or x["kind"] == preferred_kind)]
        if not w_items:
            w_items = obs0[wrist_key].get("trash_items") or []
        if not w_items:
            if is_left:
                sess.call({"op": "set_arm_pose", "arm": "B", "pose5": OBS_B, "keep_torque": False})
            return {"success": False, "arm": arm_side, "result": f"trash_not_in_{wrist_key}_3d", "obs": obs0, "snapshots": {"before": snaps_before}}

    det = w_items[0]
    kind = det["kind"]
    is_soft = (kind == "white_paper")

    plan = solve_trash_ik_plan(det["xyz_cam_m"], cur5, protrusion_mm=det.get("protrusion_mm", 35.0), kind=kind, bot=arm_side)
    if not plan["reachable"]:
        if is_left:
            sess.call({"op": "set_arm_pose", "arm": "B", "pose5": OBS_B, "keep_torque": False})
        return {"success": False, "arm": arm_side, "result": "ik_unreachable", "target": det, "ik_plan": plan, "snapshots": {"before": snaps_before}}

    # Gate 1 + Gate 2: Smooth continuous hardware-interpolated glide (no mid-air dead-stops!)
    yaw_pose = [int(plan["grasp"][0]), obs_pose[1], obs_pose[2], obs_pose[3], obs_pose[4]]
    target_xy = np.array(plan["xyz_base_m"][:2], dtype=float)
    target_z = float(plan["xyz_base_m"][2])
    hover_z = float(plan["hover_z_m"])
    start_hover, _ = solve_arm_xyz_goal(arm_side, plan["pre_grasp"], [target_xy[0], target_xy[1], hover_z])

    # Gate 2b: Close-range wrist-camera visual servo
    hover_check = {"servo": []}
    z_pinch_ref = max(-0.246, target_z + 0.008)
    is_rgb_wrist = (det.get("source") in ("rwrist_rgb_ray", "lwrist_rgb_ray"))
    if is_rgb_wrist:
        # Smooth 2-waypoint arc (OBS_A -> yaw_pose -> wp_low) avoids mid-air speed-switching jerks!
        z_low = max(target_z + 0.025, -0.222)
        wp_low, _ = solve_arm_xyz_goal(arm_side, start_hover, [target_xy[0], target_xy[1], z_low])
        cur_pos = sess.call({
            "op": "move_wait", "arm": arm_side,
            "wps": [yaw_pose, wp_low],
            "cruise_speed": 215, "tol": 16, "vel_tol": 2,
        })["pos"][:5]
        u_ref = 376.0 if kind == "white_paper" else 366.0
        v_ref = 236.0
        start_xy_rgb = target_xy.copy()
        s_log = []
        prefer_uv = None
        for k_s in range(2):
            try:
                im_s, _, _, intr_s, _ = fetch_wrist_rgbd_for_arm(bot=arm_side, fresh=True)
            except Exception as exc:
                s_log.append({"iter": k_s, "error": str(exc)[:100]})
                break
            blob = tp.detect_close_blob(
                im_s, kind, prefer_uv=prefer_uv or (u_ref, v_ref), depth_m=None,
                gate_px=(130.0 if prefer_uv else 250.0), intr=intr_s, arm_pos5=cur_pos, bot=arm_side,
            )
            ent = {"iter": k_s, "mode": "rgb_low_hover", "target_uv": [u_ref, v_ref]}
            if blob is None:
                ent["blob"] = None
                s_log.append(ent)
                break
            prefer_uv = blob["uv"]
            du = float(blob["uv"][0]) - u_ref
            dv = float(blob["uv"][1]) - v_ref
            dy_step = max(-0.016, min(0.012, -0.68 * (du * 0.160 / intr_s["fx"]))) if abs(du) > 12.0 else 0.0
            dx_step = max(-0.014, min(0.014, -0.52 * (dv * 0.165 / intr_s["fy"]))) if abs(dv) > 20.0 else 0.0
            new_xy = target_xy + np.array([dx_step, dy_step], dtype=float)
            tot_xy = new_xy - start_xy_rgb
            if arm_side == "A":
                tot_xy[1] = min(float(tot_xy[1]), SERVO_MAX_BODY_SIDE_M)
            if float(np.linalg.norm(tot_xy)) > 0.024:
                tot_xy *= 0.024 / float(np.linalg.norm(tot_xy))
            new_xy = start_xy_rgb + tot_xy
            mv_xy = new_xy - target_xy
            ent.update({
                "blob_uv": [round(blob["uv"][0], 1), round(blob["uv"][1], 1)],
                "blob_area": blob["area"],
                "err_px": [round(du, 1), round(dv, 1)],
                "move_mm": [round(float(mv_xy[0]) * 1000.0, 1), round(float(mv_xy[1]) * 1000.0, 1)],
            })
            s_log.append(ent)
            if float(np.linalg.norm(mv_xy)) < 0.0025:
                break
            target_xy = new_xy
            wp_trim, _ = solve_arm_xyz_goal(arm_side, cur_pos, [target_xy[0], target_xy[1], z_low])
            cur_pos = sess.call({
                "op": "move_wait", "arm": arm_side, "wps": [wp_trim],
                "cruise_speed": 155, "tol": 14, "vel_tol": 2,
            })["pos"][:5]
        hover_check["servo"].append({"z": round(z_low, 4), "log": s_log})
        n_desc = 1
    else:
        cur_pos = sess.call({
            "op": "move_wait", "arm": arm_side,
            "wps": [yaw_pose, start_hover], "cruise_speed": 230, "tol": 20, "vel_tol": 3,
        })["pos"][:5]
        for z_lvl in (hover_z, max(target_z + 0.058, hover_z - 0.032)):
            wp_l, _ = solve_arm_xyz_goal(arm_side, cur_pos, [target_xy[0], target_xy[1], z_lvl])
            cur_pos = sess.call({"op": "move_wait", "arm": arm_side, "wps": [wp_l], "cruise_speed": 185, "tol": 16, "vel_tol": 2})["pos"][:5]
            cur_pos, target_xy, s_log = servo_align(
                sess, arm_kin, cur_pos, target_xy, z_lvl, kind, z_grasp_ref=z_pinch_ref, bot=arm_side,
            )
            hover_check["servo"].append({"z": round(z_lvl, 4), "log": s_log})
        z_low = max(target_z + 0.058, hover_z - 0.032)
        n_desc = 2

    # Gate 3: Smooth single-stroke gentle vertical touch-down from `z_low` to `target_z` (no stop-start vibration!)
    seed_d = list(cur_pos)
    desc_log = []
    for d_idx in range(1, n_desc + 1):
        z_goal = z_low + (target_z - z_low) * (d_idx / float(n_desc))
        wp_d, ik_err = solve_arm_xyz_goal(arm_side, seed_d, [target_xy[0], target_xy[1], z_goal])
        seed_d = list(wp_d)
        near_floor = (z_goal <= -0.234) or (d_idx == n_desc)
        d_res = sess.call({
            "op": "move_wait", "arm": arm_side, "wps": [wp_d],
            "cruise_speed": 150, "tol": 18, "vel_tol": 2,
            "contact_guard": near_floor, "thresh": (195 if is_left else 225),
        })
        cur_pos = d_res["pos"][:5]
        desc_log.append({"step": d_idx, "z_m": round(float(z_goal), 4), "ik_err_mm": ik_err, "contact_stopped": d_res["contact_stopped"]})
        if d_res["contact_stopped"]:
            break

    # Gate 4: Material-aware gripper closure
    try:
        snaps_contact, _ = save_clean_snapshots(f"grasp-{arm_side.lower()}-contact")[0:2]
    except Exception:
        snaps_contact = None
    grip_goal = g_close_paper if is_soft else g_close_hard
    grip_res = sess.call({"op": "close_trash_grip", "arm": arm_side, "goal": grip_goal, "soft": is_soft})

    # Gate 5: Lift shoulder (j2) & elbow (j3) UP FIRST with wrist (j4) FIXED so jaws never scrape the floor, then fold wrist into CARRY!
    lift_wps = build_elbow_first_retract_wps(cur_pos, carry_pose)
    sess.call({"op": "move_wait", "arm": arm_side, "wps": lift_wps, "step_div": 10, "dt": 0.038, "tol": 26, "vel_tol": 3})
    if is_left:
        # Folded rest stop supports Left Arm B passively: turn OFF B.j1..j5 torque so B.j3 stays cool while B.j6 holds item!
        sess.call({"op": "release_joints_keep_grip", "arm": "B"})
    snaps_carry, _ = save_clean_snapshots(f"grasp-{arm_side.lower()}-carry")[0:2]

    # Verify holding: encoder stall + floor spot cleared in active wrist 3D!
    w_after, _, dep_after, intr_after, _ = fetch_wrist_rgbd_for_arm(bot=arm_side, fresh=True)
    sc_after = tp.detect_wrist_scene_3d(w_after, dep_after, intr_after, carry_pose, bot=arm_side)
    still_on_floor = any(
        x["kind"] == kind and math.hypot(x["xyz_chassis_m"][0] - det["xyz_chassis_m"][0], x["xyz_chassis_m"][1] - det["xyz_chassis_m"][1]) < 0.075
        for x in sc_after["trash_items"]
    )
    jaw_pos = int(grip_res["grip"].get("pos", 0))
    min_obj_pos = (grip_goal + 10) if is_soft else (grip_goal + 28)
    jaw_has_object = jaw_pos >= min_obj_pos
    enc_ok = bool(grip_res["grip"].get("stalled")) and jaw_has_object
    holding = bool((enc_ok and not still_on_floor) or (is_soft and not still_on_floor and jaw_pos >= min_obj_pos))

    if not holding:
        sess.call({"op": "open_grip_wait", "arm": arm_side, "goal": g_open})
        sess.call({"op": "set_arm_pose", "arm": arm_side, "pose5": obs_pose, "keep_torque": False})

    return {
        "success": holding,
        "arm": arm_side,
        "result": "grasped_in_carry" if holding else ("floor_reach_short_missed" if plan["floor_reach_clamped"] else "grasp_missed"),
        "kind": kind,
        "label_cn": det.get("label_cn", kind),
        "target": det,
        "ik_plan": plan,
        "descent": desc_log,
        "hover_check": hover_check,
        "grip": grip_res["grip"],
        "still_on_floor": still_on_floor,
        "snapshots": {"before": snaps_before, "contact": snaps_contact, "carry": snaps_carry},
    }


def _detect_warm_cavity_uv(img):
    """Locate the dark inner cavity `(u_cav, v_cav)` of the warm cardboard trash box in wrist RGB
    (excluding bottom-center gripper/held-item pixels so cavity centering stays unbiased)."""
    if img is None:
        return None
    rgb = np.asarray(img.convert("RGB"))
    gray = rgb.mean(axis=2)
    H, W = gray.shape
    self_excl = np.zeros((H, W), dtype=bool)
    self_excl[int(H * 0.66):, int(W * 0.34):int(W * 0.68)] = True
    r_ch = rgb[:, :, 0].astype(np.int16)
    g_ch = rgb[:, :, 1].astype(np.int16)
    b_ch = rgb[:, :, 2].astype(np.int16)
    warm = (~self_excl) & (r_ch >= 55) & ((r_ch - b_ch) >= 20) & ((r_ch - g_ch) >= 6)
    if int(warm.sum()) < 900:
        return None
    w_vals = gray[warm]
    cav = warm & (gray <= np.percentile(w_vals, 44))
    if int(cav.sum()) < 320:
        cav = warm
    cy, cx = np.nonzero(cav)
    return float(cx.mean()), float(cy.mean()), int(len(cx))


def drop_trash_into_bin(sess, gim_pan, gim_tilt, arm_a_pos5, arm_b_pos5, docked_bin, arm_side="A"):
    """Extend Right Arm A (`arm_side='A'`) or Left Arm B (`arm_side='B'`) 11-13 cm clear above the open cardboard box rim,
    closed-loop center the wrist camera against the deeper in-box bullseye `(u=385, v=282)`, open gripper, and retract!
    """
    is_left = (arm_side == "B")
    arm_kin = rkin.Arm(arm_side)
    carry_pose = CARRY_B if is_left else CARRY_A
    obs_pose = OBS_B if is_left else OBS_A
    g_open = GRIP_OPEN_B if is_left else GRIP_OPEN
    base_in_ch = mcl.B_IN_CHASSIS if is_left else mcl.A_IN_CHASSIS
    wrist_key = "lwrist" if is_left else "rwrist"
    max_arm_y = 0.022 if is_left else 0.130  # keep B.j1 comfortably above lo=922; omni-chassis handles any extra +Y!

    obs_b, _ = tp.observe_clean_scene(
        arm_a_pos5 if not is_left else arm_a_pos5,
        gim_pan, gim_tilt,
        arm_b_pos5=(carry_pose if is_left else arm_b_pos5),
        fresh=True,
    )
    w_bin = obs_b[wrist_key].get("trash_bin") or {}

    if w_bin.get("visible") and w_bin.get("xyz_cam_m"):
        carry_rkin = [carry_pose[0] + ARM_B_J1_OFFSET] + carry_pose[1:] if is_left else carry_pose
        p_cav = rgg.cam_xyz_to_jaw_block_top(arm_kin, carry_rkin, w_bin["xyz_cam_m"])
        drop_x = max(0.175, min(0.276, float(p_cav[0]) - 0.002))
        # Compensate centered single-lens wrist RGB vs old Orbbec +0.039 left offset -> shifts +3.8 cm RIGHT into box center!
        y_off = 0.012 if is_left else -0.026
        drop_y = max(-0.145, min(max_arm_y, float(p_cav[1]) + y_off))
        rim_z = float(w_bin.get("rim_z_arm_m", -0.180))
        drop_z = max(-0.072, min(-0.032, rim_z + 0.115))
    else:
        bx, by = docked_bin["xyz_chassis_m"][0], docked_bin["xyz_chassis_m"][1]
        drop_x = max(0.180, min(0.274, float(bx - base_in_ch[0] - 0.070)))
        y_off = 0.015 if is_left else -0.018
        drop_y = max(-0.145, min(max_arm_y, float(by - base_in_ch[1]) + y_off))
        drop_z = -0.055

    high_arc = [carry_pose[0], 1780, 2920, 2060, carry_pose[4]]
    wp_drop, err_drop = solve_arm_xyz_goal(arm_side, high_arc, [drop_x, drop_y, drop_z])

    mv_out = sess.call({
        "op": "move_wait", "arm": arm_side, "ensure_enabled": True,
        "wps": [high_arc, wp_drop], "step_div": 10, "dt": 0.040, "tol": 24, "vel_tol": 3,
    })
    cur_drop5 = mv_out["pos"][:5]

    # 2-pass closed-loop wrist cavity centering around deeper in-box bullseye (u_ref=385, v_ref=282)
    align_log = {"arm": arm_side, "passes": []}
    try:
        for p_idx in range(2):
            w_im_top, _, _, w_intr_top, _ = fetch_wrist_rgbd_for_arm(bot=arm_side, fresh=True)
            cav_det = _detect_warm_cavity_uv(w_im_top)
            if cav_det is None:
                break
            u_cav, v_cav, _ = cav_det
            dx_err = max(-0.045, min(0.105, (BIN_DROP_BULLSEYE_V - v_cav) * 0.24 / w_intr_top["fy"]))
            dy_err = max(-0.065, min(0.065, (BIN_DROP_BULLSEYE_U - u_cav) * 0.24 / w_intr_top["fx"]))
            p_entry = {
                "pass": p_idx + 1,
                "cavity_uv": [round(u_cav, 1), round(v_cav, 1)],
                "err_xy_m": [round(float(dx_err), 4), round(float(dy_err), 4)],
            }
            if math.hypot(dx_err, dy_err) < 0.015:
                align_log["passes"].append(p_entry)
                break
            goal_x_arm = drop_x + dx_err * 0.90
            goal_y_arm = drop_y + dy_err * 0.90
            new_x = max(0.175, min(0.276, goal_x_arm))
            new_y = max(-0.145, min(max_arm_y, goal_y_arm))
            rem_dx = goal_x_arm - new_x
            rem_dy = goal_y_arm - new_y
            if math.hypot(new_x - drop_x, new_y - drop_y) >= 0.010:
                wp_trim, err_drop = solve_arm_xyz_goal(arm_side, cur_drop5, [new_x, new_y, drop_z])
                mv_out = sess.call({
                    "op": "move_wait", "arm": arm_side, "ensure_enabled": True,
                    "wps": [wp_trim], "step_div": 8, "dt": 0.038, "tol": 22, "vel_tol": 3,
                })
                cur_drop5 = mv_out["pos"][:5]
                drop_x, drop_y = new_x, new_y
                p_entry["arm_trimmed_to"] = [round(drop_x, 4), round(drop_y, 4)]
            if rem_dx > 0.012 or abs(rem_dy) > 0.015:
                n_dx = min(0.095, max(-0.025, rem_dx))
                n_dy = max(-0.055, min(0.055, rem_dy)) if abs(rem_dy) > 0.015 else 0.0
                if math.hypot(n_dx, n_dy) >= 0.011:
                    drv_n = sess.call({"op": "drive_step", "dx_m": n_dx, "dy_m": n_dy, "dyaw_rad": 0.0})
                    p_entry["chassis_nudge"] = drv_n
            align_log["passes"].append(p_entry)
    except Exception as exc:
        align_log["note"] = str(exc)

    snaps_above, _ = save_clean_snapshots(f"bin-drop-{arm_side.lower()}-above")[0:2]
    open_out = sess.call({"op": "open_grip_wait", "arm": arm_side, "goal": g_open})
    time.sleep(0.28)
    sess.call({
        "op": "move_wait", "arm": arm_side, "ensure_enabled": True,
        "wps": build_elbow_first_retract_wps(cur_drop5, obs_pose), "step_div": 10, "dt": 0.038, "tol": 26, "vel_tol": 3,
    })
    if is_left:
        sess.call({"op": "release_joints_keep_grip", "arm": "B"})
        sess.call({"op": "set_arm_pose", "arm": "B", "pose5": OBS_B, "keep_torque": False})
    snaps_after, _ = save_clean_snapshots(f"bin-drop-{arm_side.lower()}-after")[0:2]

    return {
        "dropped": True,
        "arm": arm_side,
        "drop_goal_arm_m": [round(drop_x, 4), round(drop_y, 4), round(drop_z, 4)],
        "ik_err_mm": err_drop,
        "arrived": mv_out.get("arrived"),
        "cavity_plumb_align": align_log,
        "grip_open": open_out.get("grip"),
        "snapshots": {"above_bin": snaps_above, "after_drop": snaps_after},
    }


def cmd_status(args):
    with mg.open_paramiko() as cl:
        if getattr(args, "clear_stop", False):
            mg.run_remote_py(cl, 'import os\nif os.path.exists("/tmp/dora_stop"): os.remove("/tmp/dora_stop")\nprint("ok")', timeout=8)
        hw = mg.read_hardware_status(cl)
        arm_pos5 = [hw["arm_a"][f"j{i}"]["pos"] for i in range(1, 6)]
        g_pan = hw["gimbal"]["g10"]["pos"]
        g_tilt = hw["gimbal"]["g11"]["pos"]
        obs, bundle = tp.observe_clean_scene(arm_pos5, g_pan, g_tilt, arm_b_pos5=hw.get("arm_b_pos5"))
        scan_info = {"scanned": False, "found": bool(obs["trash_items"] or obs["trash_bin"].get("visible")), "gimbal": [g_pan, g_tilt]}

        if not obs["trash_items"] and not getattr(args, "no_head_scan", False) and hw["all_pass"]:
            gsess = mg.GimbalOnlySession(cl)
            try:
                scan_info = scan_gimbal_for_scene(gsess.set_gimbal, g_pan, g_tilt, want="trash", prefer_right=False)
                scan_info["scanned"] = True
                g_pan, g_tilt = scan_info["gimbal"]
                hw["gimbal"]["g10"]["pos"] = g_pan
                hw["gimbal"]["g11"]["pos"] = g_tilt
            finally:
                gsess.close()
            obs, bundle = tp.observe_clean_scene(arm_pos5, g_pan, g_tilt, arm_b_pos5=hw.get("arm_b_pos5"))

    snaps, _, _ = save_clean_snapshots("clean-status", raw_bundle=bundle)
    obs["snapshots"] = snaps
    obs["head_scan"] = scan_info
    emit_and_exit(
        {
            "success": hw["all_pass"],
            "result": "ready" if hw["all_pass"] else "preflight_blocked",
            "skill": "清扫垃圾",
            "hardware": hw,
            "perception": obs,
        },
        0 if hw["all_pass"] else 1,
    )


def choose_arm_and_target(live_items, world, free_arms, only_kind=None):
    """Dynamic dual-arm assignment based on real-time 3D floor coordinates (trash positions are NOT hardcoded):
      - Left Arm B (`B_IN_CHASSIS = [+0.072, +0.230]`) is assigned to trash closer to the left hand (larger +Y).
      - Right Arm A (`A_IN_CHASSIS = [+0.072, -0.230]`) is assigned to trash closer to the right hand (smaller Y).
      - When >=2 trash items are known and both arms are free, assigns the left-most item to Left Arm B and the
        right-most item to Right Arm A, executing whichever (arm, item) pair requires shorter docking travel first!
    """
    cands = []
    for it in (live_items or []):
        if only_kind and it["kind"] != only_kind:
            continue
        cands.append(dict(it))
    if world is not None:
        for m in world.uncleaned_items(only_kind=only_kind):
            px, py = m["pred_chassis_xy"]
            if all(math.hypot(px - float(c["xyz_chassis_m"][0]), py - float(c["xyz_chassis_m"][1])) > 0.26 for c in cands):
                cands.append({
                    "visible": True,
                    "kind": m["kind"],
                    "label_cn": m.get("label_cn", m["kind"]),
                    "source": "world_memory",
                    "xyz_chassis_m": [px, py, 0.03],
                    "distance_m": round(math.hypot(px, py), 4),
                    "score": m.get("score", 50.0),
                    "world_xy": [m["wx"], m["wy"]],
                })
    if not cands or not free_arms:
        return None, None

    cands.sort(key=lambda c: math.hypot(float(c["xyz_chassis_m"][0]), float(c["xyz_chassis_m"][1])))
    if "B" in free_arms and "A" in free_arms:
        if len(cands) >= 2:
            pair = sorted(cands[:2], key=lambda c: float(c["xyz_chassis_m"][1]), reverse=True)
            cand_b, cand_a = pair[0], pair[1]
            yb = float(cand_b["xyz_chassis_m"][1])
            ya = float(cand_a["xyz_chassis_m"][1])
            # If BOTH items lie clearly on the right side (`y < -0.05`), let Right Arm A pick the nearer right item first!
            if yb < -0.05:
                return "A", cands[0]
            # If BOTH items lie clearly on the left side (`y > +0.08`), let Left Arm B pick the nearer left item first!
            if ya > 0.08:
                return "B", cands[0]
            cost_b = math.hypot(float(cand_b["xyz_chassis_m"][0]) - LEFT_TRASH_DOCK_X, 1.35 * (yb - LEFT_TRASH_DOCK_Y))
            cost_a = math.hypot(float(cand_a["xyz_chassis_m"][0]) - TRASH_DOCK_X, 1.35 * (ya - TRASH_DOCK_Y))
            # Prefer Left-to-Right sweep (Left Arm B -> Right Arm A -> Right-side Trash Box) whenever travel cost is comparable!
            if cost_b <= cost_a + 0.16:
                return "B", cand_b
            return "A", cand_a
        c0 = cands[0]
        # Strict centerline territory when only 1 item is visible and both arms are empty:
        # Left side (`y >= +0.03`) -> Left Arm B; Front-center / Right side (`y < +0.03`) -> Right Arm A!
        return ("B", c0) if float(c0["xyz_chassis_m"][1]) >= 0.03 else ("A", c0)

    return free_arms[0], cands[0]


def cmd_run(args):
    if not args.area_clear_confirmed and not args.dry_run:
        emit_and_exit({"success": False, "result": "refused", "output": "pass --area-clear-confirmed"}, 3)

    with mg.open_paramiko() as cl:
        if getattr(args, "clear_stop", False):
            mg.run_remote_py(cl, 'import os\nif os.path.exists("/tmp/dora_stop"): os.remove("/tmp/dora_stop")\nprint("ok")', timeout=8)
        hw = mg.read_hardware_status(cl)
        if not hw["all_pass"]:
            emit_and_exit({"success": False, "result": "preflight_blocked", "hardware": hw}, 1)

        if args.dry_run:
            arm_pos5 = [hw["arm_a"][f"j{i}"]["pos"] for i in range(1, 6)]
            obs, bundle = tp.observe_clean_scene(arm_pos5, hw["gimbal"]["g10"]["pos"], hw["gimbal"]["g11"]["pos"], arm_b_pos5=hw.get("arm_b_pos5"))
            snaps, _, _ = save_clean_snapshots("clean-dryrun", raw_bundle=bundle)
            obs["snapshots"] = snaps
            emit_and_exit({"success": True, "result": "dry_run", "skill": "清扫垃圾", "hardware": hw, "perception": obs})

        sess = CleanTrashSession(cl)
        world = RoomWorldMemory()
        sess.on_drive_odom = world.integrate_odom
        cycles = []
        cleaned_items = []
        abort_reason = None
        shut = None

        try:
            arm_pos5 = sess.init_info["arm_pos5"]
            arm_b_pos5 = sess.init_info.get("arm_b_pos5")
            gim_pan, gim_tilt = sess.init_info["gimbal"]
            has_left_arm = ENABLE_LEFT_ARM and (arm_b_pos5 is not None)

            if max(abs(a - b) for a, b in zip(arm_pos5, OBS_A)) > 24:
                r0 = sess.call({"op": "set_arm_pose", "arm": "A", "pose5": OBS_A, "keep_torque": False})
                arm_pos5, (gim_pan, gim_tilt) = r0["arm_pos5"], r0["gimbal"]
            if has_left_arm and max(abs(a - b) for a, b in zip(arm_b_pos5, OBS_B)) > 28:
                rb0 = sess.call({"op": "set_arm_pose", "arm": "B", "pose5": OBS_B, "keep_torque": False})
                arm_b_pos5, (gim_pan, gim_tilt) = rb0["arm_pos5"], rb0["gimbal"]

            def _set_g(p_v, t_v, rel_v):
                rg = sess.call({"op": "set_gimbal_pose", "pan": int(p_v), "tilt": int(t_v), "release": bool(rel_v)})
                return rg["gimbal"][0], rg["gimbal"][1], rg.get("aborted")

            only_kind = os.environ.get("NANO_CLEAN_ONLY_KIND")
            total_grasped = 0
            batch_idx = 0

            while len(cleaned_items) < args.max_items and abort_reason is None:
                batch_idx += 1
                if batch_idx > args.max_items + 1:
                    break
                batch_log = {"batch": batch_idx, "picks": [], "drops": []}
                held_by_arm = {}  # {"B": {...}, "A": {...}}
                remembered_bin = None
                room_wall = {"left_m": 1.5, "front_m": 2.5, "right_m": 1.5}

                # =========================================================================
                # PHASE 1: Dual-Arm Cooperative Pick Phase (fill Left Arm B & Right Arm A!)
                # =========================================================================
                arm_order_pool = ["B", "A"] if has_left_arm else ["A"]
                while total_grasped < args.max_items:
                    free_arms = [a for a in arm_order_pool if a not in held_by_arm]
                    if not free_arms:
                        break

                    hold_a = ("A" in held_by_arm)
                    hold_b = ("B" in held_by_arm)
                    pick_rec = {"pick_seq": total_grasped + 1, "free_arms": list(free_arms)}
                    search_steps = []
                    found_items = []
                    mem_hint = None

                    if total_grasped > 0 and held_by_arm:
                        # 1) LIVE 3-CAMERA OBSERVATION FIRST (BEFORE any blind odometry turn!):
                        # Sweep Head Gimbal + Raised Free Wrist across current view & free-arm side so an item right in front
                        # of the free arm (like black_block at [0.34, -0.23]!) is locked immediately in 1s!
                        check_angles = (
                            [(2048, 2155, TRACK_FWD_A, OBS_B), (2205, 2150, SCAN_RIGHT_A, OBS_B), (1905, 2155, SCAN_LEFT_A, OBS_B)]
                            if "B" in held_by_arm
                            else [(2048, 2155, OBS_A, TRACK_FWD_B), (1895, 2150, OBS_A, SCAN_LEFT_B), (2190, 2155, OBS_A, SCAN_IN_B)]
                        )
                        for p_chk, t_chk, pa_chk, pb_chk in check_angles:
                            rp_c = sess.call({
                                "op": "set_dual_scan_pose", "pan": p_chk, "tilt": t_chk,
                                "pose_a": pa_chk, "pose_b": pb_chk,
                                "hold_grip_a": hold_a, "hold_grip_b": hold_b,
                            })
                            gim_pan, gim_tilt = rp_c["gimbal"]
                            if not hold_a:
                                arm_pos5 = rp_c["arm_pos5"]
                            if not hold_b and rp_c.get("arm_b_pos5"):
                                arm_b_pos5 = rp_c["arm_b_pos5"]
                            obs_c, _ = tp.observe_clean_scene(arm_pos5, gim_pan, gim_tilt, arm_b_pos5=arm_b_pos5, fresh=True)
                            if (obs_c.get("trash_bin") or {}).get("visible"):
                                world.update_bin(obs_c["trash_bin"])
                                remembered_bin = obs_c["trash_bin"]
                            vis_c = world.filter_items(obs_c.get("trash_items") or [])
                            world.ingest_items(vis_c)
                            if only_kind:
                                vis_c = [x for x in vis_c if x["kind"] == only_kind]
                            if vis_c:
                                found_items = vis_c
                                break
                        search_steps.append({
                            "type": "live_free_arm_3cam_check",
                            "found": bool(found_items),
                            "count": len(found_items),
                        })

                        # 2) Only if not in frontal view, turn smoothly in <=32° steps toward remembered item while watching live!
                        if not found_items:
                            mem_hint = world.next_uncleaned(only_kind)
                            if mem_hint is not None:
                                rem_turn = float(mem_hint["turn_deg"])
                                n_st = max(1, min(4, int(math.ceil(abs(rem_turn) / 32.0))))
                                step_deg = rem_turn / n_st
                                for _ti in range(n_st):
                                    if abs(step_deg) < 12.0:
                                        break
                                    drv_t = sess.call({"op": "drive_step", "dx_m": 0.0, "dy_m": 0.0, "dyaw_rad": math.radians(step_deg)})
                                    search_steps.append({"type": "step_turn_to_remembered_trash", "step_deg": round(step_deg, 2), "drive": drv_t})
                                    if drv_t.get("aborted"):
                                        abort_reason = drv_t["aborted"]
                                        break
                                    pcx, pcy = world.world_to_chassis(mem_hint["wx"], mem_hint["wy"])
                                    aim_p, aim_t = aim_head_pan_tilt_for_xy(max(0.25, pcx), pcy)
                                    rp_t = sess.call({
                                        "op": "set_dual_scan_pose", "pan": aim_p, "tilt": aim_t,
                                        "pose_a": TRACK_FWD_A, "pose_b": TRACK_FWD_B,
                                        "hold_grip_a": hold_a, "hold_grip_b": hold_b,
                                    })
                                    gim_pan, gim_tilt = rp_t["gimbal"]
                                    if not hold_a:
                                        arm_pos5 = rp_t["arm_pos5"]
                                    if not hold_b and rp_t.get("arm_b_pos5"):
                                        arm_b_pos5 = rp_t["arm_b_pos5"]
                                    obs_t, _ = tp.observe_clean_scene(arm_pos5, gim_pan, gim_tilt, arm_b_pos5=arm_b_pos5, fresh=True)
                                    vis_t = world.filter_items(obs_t.get("trash_items") or [])
                                    world.ingest_items(vis_t)
                                    if only_kind:
                                        vis_t = [x for x in vis_t if x["kind"] == only_kind]
                                    if vis_t:
                                        found_items = vis_t
                                        break
                        # IMPORTANT: Do NOT mark `mem_hint` cleaned if deferred while holding item 1 — Batch 2 will turn back from bin and get it!

                    elif total_grasped > 0 and not held_by_arm:
                        # Fixed-scene Batch 2+ right after dropping `black_block` into the right-side cardboard box (-90°):
                        # Turn 180° around (`向后转身`, CCW +deg > 0 through open +X front room) directly to start-left `white_paper` (+90°)!
                        cleaned_kinds = {c["kind"] for c in cleaned_items}
                        cur_target_kind = only_kind
                        if not cur_target_kind:
                            if "black_block" in cleaned_kinds and "white_paper" not in cleaned_kinds:
                                cur_target_kind = "white_paper"
                            elif "white_paper" in cleaned_kinds and "black_block" not in cleaned_kinds:
                                cur_target_kind = "black_block"

                        # Always aim straight at FIXED_LEFT_PAPER_WORLD_XY when turning from the right-side bin so stale false memories near the bin never cause a 210° overshoot!
                        mem_hint = world.next_uncleaned(cur_target_kind)
                        if cur_target_kind == "white_paper" or mem_hint is None:
                            goal_wx, goal_wy = FIXED_LEFT_PAPER_WORLD_XY[0], FIXED_LEFT_PAPER_WORLD_XY[1]
                        else:
                            goal_wx, goal_wy = float(mem_hint["wx"]), float(mem_hint["wy"])

                        px_rel, py_rel = world.world_to_chassis(goal_wx, goal_wy)
                        turn_deg = round(math.degrees(math.atan2(py_rel, px_rel)), 2)
                        # Always rotate CCW (+deg > 0) through the wide-open +X front room when turning from right-side box (-90°) to start-left (+90°)!
                        if math.degrees(world.ryaw) < -20.0 and turn_deg < 0.0:
                            turn_deg = round(min(192.0, turn_deg + 360.0), 2)

                        if abs(turn_deg) >= 18.0:
                            rot_drvs, rot_ab = rotate_chassis_by_deg(sess, turn_deg)
                            search_steps.append({
                                "type": "post_drop_180_turn_to_left_paper",
                                "target_kind": cur_target_kind or "white_paper",
                                "target_world_xy": [round(goal_wx, 4), round(goal_wy, 4)],
                                "turn_deg": turn_deg,
                                "drives": rot_drvs,
                            })
                            if rot_ab:
                                abort_reason = rot_ab
                                pick_rec["search"] = search_steps
                                batch_log["picks"].append(pick_rec)
                                break

                        rp_aim = sess.call({
                            "op": "set_dual_scan_pose", "pan": 2048, "tilt": 2177,
                            "pose_a": OBS_A, "pose_b": OBS_B,
                            "hold_grip_a": False, "hold_grip_b": False, "keep_torque_a": True,
                        })
                        gim_pan, gim_tilt = rp_aim["gimbal"]
                        arm_pos5 = rp_aim["arm_pos5"]
                        if rp_aim.get("arm_b_pos5"):
                            arm_b_pos5 = rp_aim["arm_b_pos5"]

                        obs0, _ = tp.observe_clean_scene(arm_pos5, gim_pan, gim_tilt, arm_b_pos5=arm_b_pos5, fresh=True)
                        vis0 = world.filter_items(obs0.get("trash_items") or [])
                        world.ingest_items(vis0)
                        if cur_target_kind:
                            vis0 = [x for x in vis0 if x["kind"] == cur_target_kind]
                        found_items = vis0

                        if not found_items:
                            sc_p = scan_gimbal_for_scene(
                                _set_g, gim_pan, gim_tilt, want="trash", prefer_right=False,
                                target_kind=cur_target_kind, max_steps=2, arm_pos5=arm_pos5, arm_b_pos5=arm_b_pos5,
                            )
                            gim_pan, gim_tilt = sc_p["gimbal"]
                            search_steps.append({"type": "post_drop_gimbal_check", "found": sc_p["found"], "steps": sc_p.get("steps_count", 0)})
                            obs0, _ = tp.observe_clean_scene(arm_pos5, gim_pan, gim_tilt, arm_b_pos5=arm_b_pos5, fresh=True)
                            vis0 = world.filter_items(obs0.get("trash_items") or (sc_p.get("head_items") or []))
                            world.ingest_items(vis0)
                            if cur_target_kind:
                                vis0 = [x for x in vis0 if x["kind"] == cur_target_kind]
                            found_items = vis0

                        # Gentle local sector fine-check strictly around start-left (+90°) — NEVER turn back into the right-side box or drive blindly!
                        for s_idx, loc_deg in enumerate((36.0, -72.0, 36.0)):
                            if found_items or abort_reason:
                                break
                            drv_l = sess.call({"op": "drive_step", "dx_m": 0.0, "dy_m": 0.0, "dyaw_rad": math.radians(loc_deg)})
                            search_steps.append({"type": "left_sector_fine_turn", "step": s_idx + 1, "rot_deg": loc_deg, "drive": drv_l})
                            if drv_l.get("aborted"):
                                abort_reason = drv_l["aborted"]
                                break
                            obs_l, _ = tp.observe_clean_scene(arm_pos5, gim_pan, gim_tilt, arm_b_pos5=arm_b_pos5, fresh=True)
                            vis_l = world.filter_items(obs_l.get("trash_items") or [])
                            world.ingest_items(vis_l)
                            if cur_target_kind:
                                vis_l = [x for x in vis_l if x["kind"] == cur_target_kind]
                            if vis_l:
                                found_items = vis_l
                                break

                    if total_grasped == 0:
                        pano = startup_chassis_45_sweep(
                            sess, arm_pos5, arm_b_pos5, gim_pan, gim_tilt,
                            target_kind=only_kind, world=world,
                        )
                        gim_pan, gim_tilt = pano["gimbal"]
                        arm_pos5 = pano["arm_pos5"]
                        if pano.get("arm_b_pos5"):
                            arm_b_pos5 = pano["arm_b_pos5"]
                        room_wall = pano["wall"]
                        if (pano.get("bin") or {}).get("visible"):
                            remembered_bin = pano["bin"]
                        search_steps.append({
                            "type": "startup_chassis_45_sweep",
                            "found": pano["found"],
                            "count": len(pano["items"]),
                            "all_count": len(pano["all_items"]),
                            "wall": room_wall,
                            "bin_visible": bool((pano.get("bin") or {}).get("visible")),
                            "world_map": world.snapshot(),
                            "steps": pano["steps"],
                        })
                        if not pano.get("rwrist_online", True):
                            abort_reason = "rwrist_camera_offline"
                            pick_rec["search"] = search_steps
                            batch_log["picks"].append(pick_rec)
                            break
                        if pano.get("aborted"):
                            abort_reason = pano["aborted"]
                            pick_rec["search"] = search_steps
                            batch_log["picks"].append(pick_rec)
                            break
                        found_items = pano["items"]
                        if not found_items and not abort_reason:
                            sc0 = scan_gimbal_for_scene(
                                _set_g, gim_pan, gim_tilt, want="trash", prefer_right=False,
                                target_kind=only_kind, max_steps=2, arm_pos5=arm_pos5, arm_b_pos5=arm_b_pos5,
                            )
                            gim_pan, gim_tilt = sc0["gimbal"]
                            obs_s0, _ = tp.observe_clean_scene(arm_pos5, gim_pan, gim_tilt, arm_b_pos5=arm_b_pos5, fresh=True)
                            found_items = world.filter_items(obs_s0.get("trash_items") or (sc0.get("head_items") or []))
                            world.ingest_items(found_items)
                            if only_kind:
                                found_items = [x for x in found_items if x["kind"] == only_kind]

                    pick_rec["search"] = search_steps
                    if abort_reason:
                        batch_log["picks"].append(pick_rec)
                        break

                    eff_only_kind = only_kind
                    if not eff_only_kind and total_grasped > 0:
                        cleaned_kinds = {c["kind"] for c in cleaned_items}
                        if "black_block" in cleaned_kinds and "white_paper" not in cleaned_kinds:
                            eff_only_kind = "white_paper"
                        elif "white_paper" in cleaned_kinds and "black_block" not in cleaned_kinds:
                            eff_only_kind = "black_block"
                    arm_use, chosen = choose_arm_and_target(found_items, world, free_arms, only_kind=eff_only_kind)
                    if chosen is None or arm_use is None:
                        pick_rec["result"] = "no_more_floor_trash"
                        batch_log["picks"].append(pick_rec)
                        break

                    # Aim head camera directly at the chosen item if it differs from panoramic default focus
                    aim_p, aim_t = aim_head_pan_tilt_for_xy(max(0.22, float(chosen["xyz_chassis_m"][0])), float(chosen["xyz_chassis_m"][1]))
                    if abs(aim_p - gim_pan) >= 22 or abs(aim_t - gim_tilt) >= 22:
                        rg_c = sess.call({"op": "set_gimbal_pose", "pan": aim_p, "tilt": aim_t, "release": True})
                        gim_pan, gim_tilt = rg_c["gimbal"]

                    chosen_world_xy = world.chassis_to_world(chosen["xyz_chassis_m"][0], chosen["xyz_chassis_m"][1])
                    pick_rec["assigned_arm"] = arm_use
                    pick_rec["chosen_trash"] = chosen
                    pick_rec["chosen_world_xy"] = [round(chosen_world_xy[0], 4), round(chosen_world_xy[1], 4)]

                    dock_trash = dock_to_target(
                        sess, arm_pos5, arm_b_pos5, gim_pan, gim_tilt,
                        mode="trash", arm_side=arm_use, target_kind=chosen["kind"], max_iters=args.max_dock_iters,
                        initial_target=chosen, initial_wall=room_wall, world=world,
                        hold_grip_a=hold_a, hold_grip_b=hold_b,
                    )
                    gim_pan, gim_tilt = dock_trash["gimbal"]
                    arm_pos5 = dock_trash["arm_pos5"]
                    if dock_trash.get("arm_b_pos5"):
                        arm_b_pos5 = dock_trash["arm_b_pos5"]
                    pick_rec["dock_trash"] = {k: v for k, v in dock_trash.items() if k not in ("obs", "bundle")}
                    if not dock_trash["docked"]:
                        if held_by_arm:
                            # Already holding one item in the other arm -> go drop it at the bin first!
                            pick_rec["deferred_to_next_batch"] = dock_trash.get("abort_reason")
                            batch_log["picks"].append(pick_rec)
                            break
                        abort_reason = dock_trash.get("abort_reason", "trash_dock_failed")
                        batch_log["picks"].append(pick_rec)
                        break

                    docked_world_xy = world.chassis_to_world(
                        dock_trash["target"]["xyz_chassis_m"][0],
                        dock_trash["target"]["xyz_chassis_m"][1],
                    )
                    grasp_out = grasp_trash_and_carry(
                        sess, gim_pan, gim_tilt, arm_pos5, arm_b_pos5,
                        preferred_kind=chosen["kind"], arm_side=arm_use,
                    )
                    if not grasp_out["success"] and grasp_out.get("result") != "ik_unreachable":
                        grasp_out = grasp_trash_and_carry(
                            sess, gim_pan, gim_tilt, arm_pos5, arm_b_pos5,
                            preferred_kind=chosen["kind"], arm_side=arm_use,
                        )
                    pick_rec["grasp"] = grasp_out
                    batch_log["picks"].append(pick_rec)
                    if not grasp_out["success"]:
                        if held_by_arm:
                            break
                        abort_reason = grasp_out.get("result", "grasp_failed")
                        break

                    if arm_use == "B":
                        arm_b_pos5 = list(CARRY_B)
                    else:
                        arm_pos5 = list(CARRY_A)
                    world.mark_cleaned_world(grasp_out["kind"], [chosen_world_xy, docked_world_xy])
                    held_by_arm[arm_use] = {
                        "arm": arm_use,
                        "kind": grasp_out["kind"],
                        "label_cn": grasp_out["label_cn"],
                        "picked_from_m": chosen["xyz_chassis_m"],
                        "picked_world_xy": [round(docked_world_xy[0], 4), round(docked_world_xy[1], 4)],
                    }
                    total_grasped += 1

                if not held_by_arm:
                    cycles.append(batch_log)
                    break

                # =========================================================================
                # PHASE 2: Single Trip to Right-Side Cardboard Box -> Drop All Held Items!
                # =========================================================================
                bin_search_log = []
                bin_prefer_right = True
                if world.bin_world_xy is None:
                    world.bin_world_xy = list(FIXED_RIGHT_BIN_WORLD_XY)
                if world.bin_world_xy is not None:
                    bx_rel, by_rel = world.world_to_chassis(world.bin_world_xy[0], world.bin_world_xy[1])
                    bin_turn_deg = round(math.degrees(math.atan2(by_rel, bx_rel)), 2)
                    # When returning from start-left (+90°) back to right-side box (-90°), rotate CW (-deg < 0) through open +X front room!
                    if math.degrees(world.ryaw) > 20.0 and bin_turn_deg > 115.0:
                        bin_turn_deg = round(max(-210.0, bin_turn_deg - 360.0), 2)
                    bin_prefer_right = (bin_turn_deg <= 15.0)
                    if abs(bin_turn_deg) >= 20.0:
                        b_drvs, b_ab = rotate_chassis_by_deg(sess, bin_turn_deg)
                        bin_search_log.append({
                            "type": "turn_to_remembered_bin",
                            "bin_world_xy": [round(world.bin_world_xy[0], 4), round(world.bin_world_xy[1], 4)],
                            "turn_deg": bin_turn_deg,
                            "drives": b_drvs,
                        })
                        if b_ab:
                            abort_reason = b_ab
                    if not abort_reason:
                        rg_b0 = sess.call({"op": "set_gimbal_pose", "pan": 2048, "tilt": 2210, "release": True})
                        gim_pan, gim_tilt = rg_b0["gimbal"]
                elif remembered_bin and float(remembered_bin["xyz_chassis_m"][1]) > 0.25:
                    bin_prefer_right = False

                bin_rot_deg = -60.0 if bin_prefer_right else 60.0
                obs_bin, _ = tp.observe_clean_scene(arm_pos5, gim_pan, gim_tilt, arm_b_pos5=arm_b_pos5, fresh=True)
                if not abort_reason and not (obs_bin.get("trash_bin") or {}).get("visible"):
                    sc_b = scan_gimbal_for_scene(
                        _set_g, gim_pan, gim_tilt, want="bin", prefer_right=bin_prefer_right,
                        max_steps=2, arm_pos5=arm_pos5, arm_b_pos5=arm_b_pos5,
                    )
                    gim_pan, gim_tilt = sc_b["gimbal"]
                    bin_search_log.append({"type": "gimbal_2turn_bin_scan", "found": sc_b["found"], "steps": sc_b.get("steps_count", 0)})
                    obs_bin, _ = tp.observe_clean_scene(arm_pos5, gim_pan, gim_tilt, arm_b_pos5=arm_b_pos5, fresh=True)

                for rb_i in range(6):
                    if abort_reason or (obs_bin.get("trash_bin") or {}).get("visible"):
                        break
                    drv_b = sess.call({"op": "drive_step", "dx_m": 0.0, "dy_m": 0.0, "dyaw_rad": math.radians(bin_rot_deg)})
                    bin_search_log.append({"type": "chassis_rotate_to_bin", "step": rb_i + 1, "rot_deg": bin_rot_deg, "drive": drv_b})
                    if drv_b.get("aborted"):
                        abort_reason = drv_b["aborted"]
                        break
                    obs_bin, _ = tp.observe_clean_scene(arm_pos5, gim_pan, gim_tilt, arm_b_pos5=arm_b_pos5, fresh=True)
                    if (obs_bin.get("trash_bin") or {}).get("visible"):
                        break
                    sc_b = scan_gimbal_for_scene(
                        _set_g, gim_pan, gim_tilt, want="bin", prefer_right=bin_prefer_right,
                        max_steps=2, arm_pos5=arm_pos5, arm_b_pos5=arm_b_pos5,
                    )
                    gim_pan, gim_tilt = sc_b["gimbal"]
                    bin_search_log.append({"type": "gimbal_2turn_bin_scan", "found": sc_b["found"], "steps": sc_b.get("steps_count", 0)})
                    obs_bin, _ = tp.observe_clean_scene(arm_pos5, gim_pan, gim_tilt, arm_b_pos5=arm_b_pos5, fresh=True)

                batch_log["bin_search"] = bin_search_log
                if abort_reason or not (obs_bin.get("trash_bin") or {}).get("visible"):
                    abort_reason = abort_reason or "trash_bin_not_found"
                    for a_rel in list(held_by_arm.keys()):
                        sess.call({"op": "open_grip_wait", "arm": a_rel, "goal": (GRIP_OPEN_B if a_rel == "B" else GRIP_OPEN)})
                    cycles.append(batch_log)
                    break

                world.update_bin(obs_bin["trash_bin"])

                # Drop Right Arm A first (when held), then slide chassis -0.44 m right into open room to drop Left Arm B!
                drop_sequence = [a for a in ("A", "B") if a in held_by_arm]
                for d_idx, drop_arm in enumerate(drop_sequence):
                    if d_idx > 0 and drop_arm == "B":
                        # Shift chassis right (-Y, away from glass wall into wide-open room) so the box lands in front of Left Arm B!
                        drv_shift = sess.call({"op": "drive_step", "dx_m": -0.04, "dy_m": -0.44, "dyaw_rad": 0.0})
                        rg_sh = sess.call({"op": "set_gimbal_pose", "pan": 1915, "tilt": 2135, "release": True})
                        gim_pan, gim_tilt = rg_sh["gimbal"]
                        batch_log["dual_drop_lateral_shift"] = drv_shift
                        if drv_shift.get("aborted"):
                            abort_reason = drv_shift["aborted"]
                            break

                    pred_bin_init = None
                    if world.bin_world_xy is not None:
                        pbx, pby = world.world_to_chassis(world.bin_world_xy[0], world.bin_world_xy[1])
                        pred_bin_init = {"xyz_chassis_m": [pbx, pby, 0.05]}

                    dock_bin = dock_to_target(
                        sess, arm_pos5, arm_b_pos5, gim_pan, gim_tilt,
                        mode="bin", arm_side=drop_arm, max_iters=args.max_dock_iters,
                        initial_target=pred_bin_init, world=world,
                        hold_grip_a=("A" in held_by_arm), hold_grip_b=("B" in held_by_arm),
                    )
                    gim_pan, gim_tilt = dock_bin["gimbal"]
                    if not dock_bin["docked"]:
                        abort_reason = dock_bin.get("abort_reason", f"bin_dock_{drop_arm}_failed")
                        sess.call({"op": "open_grip_wait", "arm": drop_arm, "goal": (GRIP_OPEN_B if drop_arm == "B" else GRIP_OPEN)})
                        batch_log["drops"].append({"arm": drop_arm, "dock_bin": {k: v for k, v in dock_bin.items() if k not in ("obs", "bundle")}})
                        break

                    world.update_bin(dock_bin["target"])
                    drop_out = drop_trash_into_bin(
                        sess, gim_pan, gim_tilt, arm_pos5, arm_b_pos5, dock_bin["target"], arm_side=drop_arm,
                    )
                    if drop_arm == "B":
                        arm_b_pos5 = list(OBS_B)
                    else:
                        arm_pos5 = list(OBS_A)

                    h_info = held_by_arm.pop(drop_arm)
                    cleaned_items.append({
                        "batch": batch_idx,
                        "arm": drop_arm,
                        "arm_cn": "左臂" if drop_arm == "B" else "右臂",
                        "kind": h_info["kind"],
                        "label_cn": h_info["label_cn"],
                        "picked_from_m": h_info["picked_from_m"],
                        "picked_world_xy": h_info["picked_world_xy"],
                        "dropped_at_arm_m": drop_out["drop_goal_arm_m"],
                    })
                    batch_log["drops"].append({
                        "arm": drop_arm,
                        "dock_bin": {k: v for k, v in dock_bin.items() if k not in ("obs", "bundle")},
                        "drop": drop_out,
                    })

                batch_log["world_after_drop"] = world.snapshot()
                cycles.append(batch_log)
                if abort_reason:
                    break
                if len(cleaned_items) < args.max_items:
                    sess.call({"op": "drive_step", "dx_m": -0.10, "dy_m": 0.0, "dyaw_rad": 0.0})

            shut = sess.call({"op": "shutdown", "park_obs_a": True})
        finally:
            sess.close()

    ok = len(cleaned_items) > 0 and abort_reason is None
    partial_ok = len(cleaned_items) > 0 and abort_reason is not None
    result_code = (
        "cleaned_all_trash"
        if ok
        else ("partial_cleaned" if partial_ok else (abort_reason or "no_trash_found_in_room"))
    )
    fb_path = write_episode_feedback({
        "success": ok or partial_ok,
        "result": result_code,
        "cleaned_count": len(cleaned_items),
        "cleaned_items": cleaned_items,
        "abort_reason": abort_reason,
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
            "cycles": cycles,
            "episode_feedback_json": fb_path,
        },
        0 if (ok or partial_ok) else 1,
    )


def main():
    ap = argparse.ArgumentParser()
    sub = ap.add_subparsers(dest="cmd", required=True)
    sub.add_parser("stop")
    st = sub.add_parser("status")
    st.add_argument("--clear-stop", action="store_true")
    st.add_argument("--no-head-scan", action="store_true")
    st.add_argument("--legacy", action="store_true")
    rn = sub.add_parser("run")
    rn.add_argument("--area-clear-confirmed", action="store_true")
    rn.add_argument("--dry-run", action="store_true")
    rn.add_argument("--clear-stop", action="store_true")
    rn.add_argument("--max-items", type=int, default=4)
    rn.add_argument("--max-dock-iters", type=int, default=11)
    rn.add_argument("--legacy", action="store_true")
    a = ap.parse_args()
    if a.cmd == "stop":
        mg.cmd_stop(a)
    elif not getattr(a, "legacy", False):
        import tidy_sort as ts
        if a.cmd == "status":
            ts.cmd_status(a)
        elif a.cmd == "run":
            ts.cmd_run(a)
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
