#!/usr/bin/env python3
"""mobile_grasp.py (v0.3.0): Zero-Wait Mobile Manipulation Skill for Adora Nano in Octos.
Combines:
  - Global emergency stop (`stop`): `/tmp/dora_stop` + Dora nav cancel + instant wheel/gimbal zero-speed & torque-off.
  - Pre-start status with 2-axis step-by-step head gimbal search (`status`): battery voltage, wheel/gimbal/arm preflight, parallel 3-camera + dual-wrist RGB-D localization, and automatic smooth pan/tilt (`IDs 10/11`) serpentine search whenever the resting head camera does not see the target item.
  - Closed-loop 3-camera omni-base visual approach & docking (`dock`): Head RGB (+ 2D pan/tilt gimbal search & pitch tracking) -> Periscope Wrist RGB-D -> Overhead Wrist RGB-D -> Kiwi omni micro-steps into `[0.352, -0.212] m` sweet spot.
  - Zero-wait in-session grasp handoff (`run`): Immediately stops/unlocks base bus inside the live `paramiko` session and executes `nano-right-ground-grasp`'s exact 3D closed-loop grasp (< 0.5s handoff, zero cold `ssh.exe` / subprocess wait), writing Studio `episode_feedback.json`.
"""
import argparse
import base64
from concurrent.futures import ThreadPoolExecutor
import ctypes
from ctypes import wintypes
import json
import math
import os
import sys
import time
from pathlib import Path

import numpy as np
from PIL import Image

HERE = Path(__file__).resolve().parent
SKILL = HERE.parent
OUT = SKILL / "output"
EPISODES_DIR = OUT / "episodes"
RIGHT_GRASP_SKILL = SKILL.parent / "nano-right-ground-grasp"
RIGHT_GRASP_SCRIPT = RIGHT_GRASP_SKILL / "scripts" / "right_ground_grasp.py"
RIGHT_GRASP_ROBOT = RIGHT_GRASP_SKILL / "robot"
RIGHT_GRASP_OUT = RIGHT_GRASP_SKILL / "output"

sys.path.insert(0, str(HERE))
sys.path.insert(0, str(RIGHT_GRASP_SKILL / "scripts"))
sys.path.insert(0, str(RIGHT_GRASP_ROBOT))
import multi_cam_locator as mcl  # noqa: E402
import right_ground_grasp as rgg  # noqa: E402
import rkin  # noqa: E402
import vision_servo as vs  # noqa: E402

HOST = os.environ.get("NANO_ROBOT_HOST", "HwHiAiUser@192.168.1.109")
RPY = "/home/HwHiAiUser/.conda/envs/gosim/bin/python"
RDIR = "/tmp/nano-a-grasp"
PORT_BASE = "/dev/serial/by-id/usb-1a86_USB_Single_Serial_5B79015830-if00"
PORT_A = "/dev/serial/by-id/usb-1a86_USB_Single_Serial_5B8E112751-if00"
PORT_B = "/dev/serial/by-id/usb-1a86_USB_Single_Serial_5B79015346-if00"

OBS_A = [2038, 965, 3118, 2644, 2093]
PERISCOPE_NEAR_A = [2038, 975, 3112, 2450, 2093]  # tucked folded arm, wrist tilted ~17 deg fwd (0.29..0.57 m seamless bridge)
PERISCOPE_MID_A = [2038, 980, 3110, 2230, 2093]   # tucked folded arm, wrist tilted ~36 deg fwd (0.38..0.89 m floor stereo)
PERISCOPE_FAR_A = [2038, 980, 3110, 2000, 2093]   # tucked folded arm, wrist tilted ~52 deg fwd (0.50..1.30 m floor stereo)

# Bullseye docking sweet spot in Chassis base_link (+X fwd, +Y left, +Z up) for Right Arm A grasp:
DOCK_GOAL_X = 0.352
DOCK_GOAL_Y = -0.212
DOCK_TOL_X = 0.025
DOCK_TOL_Y = 0.025


def emit_and_exit(obj, code=0):
    print(json.dumps(obj, ensure_ascii=False))
    sys.exit(code)


class _WinCred(ctypes.Structure):
    _fields_ = [
        ("Flags", wintypes.DWORD), ("Type", wintypes.DWORD), ("TargetName", wintypes.LPWSTR),
        ("Comment", wintypes.LPWSTR), ("LastWritten", wintypes.FILETIME), ("BlobSize", wintypes.DWORD),
        ("Blob", ctypes.c_void_p), ("Persist", wintypes.DWORD), ("AttributeCount", wintypes.DWORD),
        ("Attributes", ctypes.c_void_p), ("TargetAlias", wintypes.LPWSTR), ("UserName", wintypes.LPWSTR),
    ]


def get_robot_password():
    pw = os.environ.get("NANO_ROBOT_PASSWORD")
    if pw:
        return pw
    if os.name == "nt":
        api = ctypes.WinDLL("advapi32", use_last_error=True)
        ptr = ctypes.POINTER(_WinCred)()
        if api.CredReadW("Octos/Nano/" + HOST, 1, 0, ctypes.byref(ptr)):
            try:
                return ctypes.string_at(ptr.contents.Blob, ptr.contents.BlobSize).decode("utf-16-le")
            finally:
                api.CredFree(ptr)
    raise RuntimeError("Robot password not found in NANO_ROBOT_PASSWORD or Windows Credential Manager")


def _find_paramiko_lib():
    env_lib = os.environ.get("NANO_PARAMIKO_LIB")
    cands = [Path(env_lib)] if env_lib else []
    cands.extend(p / "nano控制" / "NanoPad" / "lib" for p in SKILL.parents)
    cands.append(Path(r"D:\nano控制\NanoPad\lib"))
    return next((c for c in cands if c.exists()), None)


def _find_known_hosts():
    for p in SKILL.parents:
        kh = p / ".tools" / "valve-preflight-known-hosts.tmp"
        if kh.exists():
            return kh
    return None


def open_paramiko():
    lib = _find_paramiko_lib()
    if lib is not None and str(lib) not in sys.path:
        sys.path.insert(0, str(lib))
    import paramiko  # noqa: PLC0415

    pw = get_robot_password()
    user, host = HOST.split("@", 1)
    cl = paramiko.SSHClient()
    kh = _find_known_hosts()
    if kh is not None:
        cl.load_host_keys(str(kh))
    else:
        cl.set_missing_host_key_policy(paramiko.AutoAddPolicy())
    last_err = None
    for attempt in range(3):
        try:
            cl.connect(host, username=user, password=pw, look_for_keys=False, allow_agent=False,
                       timeout=6, auth_timeout=8, banner_timeout=8)
            cl.get_transport().set_keepalive(15)
            return cl
        except Exception as exc:
            last_err = exc
            if attempt < 2:
                time.sleep(0.8)
    raise last_err


def run_remote_py(cl, code_str, timeout=25):
    sts_src = (RIGHT_GRASP_ROBOT / "sts.py").read_text(encoding="utf-8")
    boot = (
        f"import os, pathlib, sys\n"
        f"d = pathlib.Path({RDIR!r}); d.mkdir(parents=True, exist_ok=True)\n"
        f"s = d / 'sts.py'\n"
        f"if not s.exists(): s.write_text({sts_src!r}, encoding='utf-8')\n"
        f"sys.path.insert(0, str(d))\n"
    ) + code_str
    sin, sout, serr = cl.exec_command(f'"{RPY}" -I -B -u -', timeout=timeout)
    sin.write(boot.encode("utf-8"))
    sin.channel.shutdown_write()
    out_s = sout.read().decode("utf-8", errors="replace").strip()
    err_s = serr.read().decode("utf-8", errors="replace").strip()
    rc = sout.channel.recv_exit_status()
    return rc, out_s, err_s


def fetch_3cams_parallel(fresh_rwrist=True):
    """Concurrent ~0.18s capture of Head RGB, fresh post-move Right-Wrist RGB-D, and Left-Wrist RGB-D."""
    with ThreadPoolExecutor(3) as pool:
        f_h = pool.submit(mcl.fetch_head_rgb)
        f_rw = pool.submit(mcl.fetch_rwrist_rgbd, 4, fresh_rwrist)
        f_lw = pool.submit(mcl.fetch_lwrist_rgbd)
        res = {}
        for k, fut in (("head", f_h), ("rwrist", f_rw), ("lwrist", f_lw)):
            try:
                res[k] = ("ok", fut.result())
            except Exception as exc:  # noqa: BLE001
                res[k] = ("err", exc)
        return res


def save_3cam_snapshots(tag, out_dir=OUT, raw_bundle=None):
    out_dir.mkdir(parents=True, exist_ok=True)
    stamp = time.strftime("%Y%m%d-%H%M%S")
    bundle = raw_bundle if raw_bundle is not None else fetch_3cams_parallel()
    paths = {}
    frames = {}

    st_h, val_h = bundle["head"]
    if st_h == "ok" and val_h[1]:
        h_im, h_jpg = val_h
        p = out_dir / f"{stamp}-{tag}-head.jpg"
        p.write_bytes(h_jpg)
        paths["head"] = str(p)
        frames["head_im"] = h_im
    else:
        paths["head"] = f"unavailable: {val_h}"

    st_rw, val_rw = bundle["rwrist"]
    if st_rw == "ok":
        rw_im, rw_jpg, rw_dep, rw_intr, rw_meta = val_rw
        p = out_dir / f"{stamp}-{tag}-rwrist.jpg"
        p.write_bytes(rw_jpg)
        paths["rwrist"] = str(p)
        frames["rwrist"] = (rw_im, rw_dep, rw_intr, rw_meta)
    else:
        paths["rwrist"] = f"unavailable: {val_rw}"

    st_lw, val_lw = bundle["lwrist"]
    if st_lw == "ok":
        lw_im, lw_jpg, lw_dep, lw_intr, lw_meta = val_lw
        p = out_dir / f"{stamp}-{tag}-lwrist.jpg"
        p.write_bytes(lw_jpg)
        paths["lwrist"] = str(p)
        frames["lwrist"] = (lw_im, lw_dep, lw_intr, lw_meta)
    else:
        paths["lwrist"] = f"unavailable: {val_lw}"

    return paths, frames, bundle


def read_hardware_status(cl):
    code = f"""
import json, os, statistics
import sts

def med_read1(bus, sid, addr):
    vals = []
    for _ in range(3):
        try:
            vals.append(bus.r1(sid, addr))
        except Exception:
            pass
    return int(statistics.median(vals)) if vals else -1

res = {{"dora_stop_latched": os.path.exists("/tmp/dora_stop"), "wheels": {{}}, "gimbal": {{}}, "arm_a": {{}}}}
with sts.Bus({PORT_BASE!r}) as b_base:
    volts = []
    for sid in (7, 8, 9):
        mode = b_base.r1(sid, 33)
        tq = b_base.r1(sid, 40)
        v = med_read1(b_base, sid, 62) / 10.0
        tmp = med_read1(b_base, sid, 63)
        volts.append(v)
        res["wheels"][f"w{{sid}}"] = {{"mode": mode, "torque": tq, "voltage_v": round(v, 1), "temp_c": tmp}}
    res["battery_v"] = round(min(volts), 1) if volts else 0.0
    for sid in (10, 11):
        lo, hi = b_base.r2(sid, 9), b_base.r2(sid, 11)
        pos = b_base.r2(sid, 56)
        tq = b_base.r1(sid, 40)
        tmp = med_read1(b_base, sid, 63)
        res["gimbal"][f"g{{sid}}"] = {{"pos": pos, "limits": [lo, hi], "torque": tq, "temp_c": tmp}}

with sts.Bus({PORT_A!r}) as b_arm:
    for sid in range(1, 7):
        pos = b_arm.r2(sid, 56)
        tq = b_arm.r1(sid, 40)
        tmp = med_read1(b_arm, sid, 63)
        res["arm_a"][f"j{{sid}}"] = {{"pos": pos, "torque": tq, "temp_c": tmp}}

res["arm_b_pos5"] = None
try:
    with sts.Bus({PORT_B!r}) as b_left:
        res["arm_b_pos5"] = [b_left.r2(sid, 56) for sid in range(1, 6)]
except Exception:
    res["arm_b_pos5"] = None

fails = []
if res["battery_v"] < 10.5:
    fails.append(f"low_battery_{{res['battery_v']}}V")
for grp in ("wheels", "gimbal", "arm_a"):
    for k, info in res[grp].items():
        if info["temp_c"] >= 50 or info["temp_c"] <= 0:
            fails.append(f"{{grp}}.{{k}}_temp_{{info['temp_c']}}C")
for k, info in res["wheels"].items():
    if info["mode"] != 1:
        fails.append(f"{{k}}_not_velocity_mode")
res["all_pass"] = (len(fails) == 0 and not res["dora_stop_latched"])
res["fails"] = fails
print(json.dumps(res))
"""
    rc, out_s, err_s = run_remote_py(cl, code, timeout=20)
    if rc != 0 or not out_s:
        raise RuntimeError(f"read_hardware_status failed: {err_s or out_s}")
    return json.loads(out_s.splitlines()[-1])


def observe_multicam(arm_a_pos5, gimbal_pan, gimbal_tilt, arm_b_pos5=None, tag=None, return_bundle=False):
    bundle = fetch_3cams_parallel()
    if tag:
        snaps, frames, _ = save_3cam_snapshots(tag, out_dir=OUT, raw_bundle=bundle)
        h_im = frames.get("head_im")
        rw_pack = frames.get("rwrist")
        lw_pack = frames.get("lwrist")
    else:
        snaps = {}
        h_im = bundle["head"][1][0] if bundle["head"][0] == "ok" else None
        rw_pack = (bundle["rwrist"][1][0], bundle["rwrist"][1][2], bundle["rwrist"][1][3], bundle["rwrist"][1][4]) if bundle["rwrist"][0] == "ok" else None
        lw_pack = (bundle["lwrist"][1][0], bundle["lwrist"][1][2], bundle["lwrist"][1][3], bundle["lwrist"][1][4]) if bundle["lwrist"][0] == "ok" else None

    det_rw = {"visible": False}
    clr_rw = {"clear": True, "nearest_obstacle_x_m": None}
    if rw_pack is not None:
        rw_im, rw_dep, rw_intr, _ = rw_pack
        det_rw = mcl.detect_rwrist_target_chassis(rw_im, rw_dep, rw_intr, arm_a_pos5)
        ex_xy = det_rw["xyz_chassis_m"][:2] if det_rw.get("visible") else None
        clr_rw = mcl.check_front_obstacle_clearance(rw_dep, rw_intr, arm_a_pos5, bot="A", exclude_xy_chassis=ex_xy)

    det_head = mcl.detect_head_target_wide(h_im, gimbal_pan=gimbal_pan, gimbal_tilt=gimbal_tilt)
    det_lw = {"visible": False}
    clr_lw = {"clear": True, "nearest_obstacle_x_m": None}
    lw_info = {"available": lw_pack is not None}
    if lw_pack is not None:
        lw_im, lw_dep, lw_intr, _ = lw_pack
        v_lw = (lw_dep > 0.14) & (lw_dep < 2.50)
        lw_info["valid_depth_pixels"] = int(v_lw.sum())
        lw_info["median_depth_m"] = round(float(np.median(lw_dep[v_lw])), 3) if v_lw.any() else None
        if arm_b_pos5 is not None:
            det_lw = mcl.detect_lwrist_target_chassis(lw_im, lw_dep, lw_intr, arm_b_pos5)
            ex_xy_l = det_lw["xyz_chassis_m"][:2] if det_lw.get("visible") else (det_rw["xyz_chassis_m"][:2] if det_rw.get("visible") else None)
            clr_lw = mcl.check_front_obstacle_clearance(lw_dep, lw_intr, arm_b_pos5, bot="B", exclude_xy_chassis=ex_xy_l)
            lw_info["target_3d"] = det_lw

    near_cands = [c["nearest_obstacle_x_m"] for c in (clr_rw, clr_lw) if c.get("nearest_obstacle_x_m") is not None]
    nearest_obs_x = min(near_cands) if near_cands else None
    clearance = {
        "clear": bool(clr_rw.get("clear", True) and clr_lw.get("clear", True)),
        "nearest_obstacle_x_m": nearest_obs_x,
        "rwrist": clr_rw,
        "lwrist": clr_lw,
    }

    fused = {"visible": False}
    if det_rw.get("visible"):
        xy = det_rw["xyz_chassis_m"]
        ex = float(xy[0]) - DOCK_GOAL_X
        ey = float(xy[1]) - DOCK_GOAL_Y
        fused = {
            "visible": True,
            "primary_source": "rwrist_rgbd_3d",
            "head_confirmed": bool(det_head.get("visible")),
            "lwrist_confirmed": bool(det_lw.get("visible")),
            "xyz_chassis_m": xy,
            "dock_error_m": [round(ex, 4), round(ey, 4)],
            "dock_dist_m": round(math.hypot(ex, ey), 4),
            "in_grasp_sweet_spot": bool(abs(ex) <= DOCK_TOL_X and abs(ey) <= DOCK_TOL_Y),
        }
    elif det_lw.get("visible"):
        xy = det_lw["xyz_chassis_m"]
        ex = float(xy[0]) - DOCK_GOAL_X
        ey = float(xy[1]) - DOCK_GOAL_Y
        fused = {
            "visible": True,
            "primary_source": "lwrist_rgbd_3d",
            "head_confirmed": bool(det_head.get("visible")),
            "lwrist_confirmed": True,
            "xyz_chassis_m": xy,
            "dock_error_m": [round(ex, 4), round(ey, 4)],
            "dock_dist_m": round(math.hypot(ex, ey), 4),
            "in_grasp_sweet_spot": False,
        }
    elif det_head.get("visible"):
        xy = det_head["xyz_chassis_m"]
        ex = float(xy[0]) - DOCK_GOAL_X
        ey = float(xy[1]) - DOCK_GOAL_Y
        fused = {
            "visible": True,
            "primary_source": "head_rgb_ray",
            "head_confirmed": True,
            "lwrist_confirmed": False,
            "xyz_chassis_m": xy,
            "dock_error_m": [round(ex, 4), round(ey, 4)],
            "dock_dist_m": round(math.hypot(ex, ey), 4),
            "in_grasp_sweet_spot": False,
        }

    out_obs = {
        "fused_target": fused,
        "rwrist_3d": det_rw,
        "lwrist_3d": det_lw,
        "head_wide": det_head,
        "lwrist_rgbd": lw_info,
        "front_clearance": clearance,
        "snapshots": snaps,
    }
    if return_bundle:
        return out_obs, bundle
    return out_obs


class PersistentMobileSession:
    """Unified persistent paramiko session on the robot handling BOTH omni-base visual docking
    (5B79015830) AND zero-wait handoff into Right Arm A closed-loop 3D grasping (5B8E112751).
    Eliminates 16+ seconds of cold Windows `ssh.exe` (`SSH_ASKPASS`) + duplicate preflight delays.
    """

    def __init__(self, cl):
        sts_src = (RIGHT_GRASP_ROBOT / "sts.py").read_text(encoding="utf-8")
        daemon_py = f"""
import fcntl, json, math, os, statistics, sys, time
import pathlib

d = pathlib.Path({RDIR!r}); d.mkdir(parents=True, exist_ok=True)
(d / "sts.py").write_text({sts_src!r}, encoding="utf-8")
sys.path.insert(0, str(d))
import sts

PORT_BASE = {PORT_BASE!r}
PORT_A = {PORT_A!r}
WHEEL_IDS = (7, 8, 9)
ANGLES = {{7: 300.0, 8: 180.0, 9: 60.0}}
LIN_SCALE = 13350.0
ANG_SCALE = 1660.0
ARM_CAPS = [700, 600, 450, 500, 500, 350]
IDS = [1, 2, 3, 4, 5]

def retry(fn, *a):
    for k in range(4):
        try:
            return fn(*a)
        except Exception:
            if k == 3:
                raise
            time.sleep(0.02)

def read_pos6(bus):
    return [retry(bus.r2, i, sts.PRESENT_POS) for i in range(1, 7)]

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

def enable_arm_for_grasp(b_arm):
    pos0 = read_pos6(b_arm)
    for idx, (i, c) in enumerate(zip(IDS, ARM_CAPS[:5])):
        retry(b_arm.w1, i, sts.ACC, 16)
        retry(b_arm.w2, i, sts.GOAL_SPEED, 360)
        retry(b_arm.w2, i, sts.TORQUE_LIMIT, c)
        if retry(b_arm.r1, i, sts.TORQUE_ENABLE) != 1:
            retry(b_arm.w2, i, sts.GOAL_POS, pos0[idx])
            retry(b_arm.w1, i, sts.TORQUE_ENABLE, 1)
    retry(b_arm.w1, 6, sts.ACC, 25)
    retry(b_arm.w2, 6, sts.GOAL_SPEED, 550)
    retry(b_arm.w2, 6, sts.TORQUE_LIMIT, 380)
    if retry(b_arm.r1, 6, sts.TORQUE_ENABLE) != 1:
        retry(b_arm.w2, 6, sts.GOAL_POS, pos0[5])
        retry(b_arm.w1, 6, sts.TORQUE_ENABLE, 1)
    return pos0

def move_arm5(b_arm, wp5):
    pos = [retry(b_arm.r2, i, sts.PRESENT_POS) for i in IDS]
    for idx, (i, cap) in enumerate(zip(IDS, ARM_CAPS[:5])):
        retry(b_arm.w1, i, sts.ACC, 16)
        retry(b_arm.w2, i, sts.GOAL_SPEED, 340)
        retry(b_arm.w2, i, sts.TORQUE_LIMIT, cap)
        if retry(b_arm.r1, i, sts.TORQUE_ENABLE) != 1:
            retry(b_arm.w2, i, sts.GOAL_POS, pos[idx])
            retry(b_arm.w1, i, sts.TORQUE_ENABLE, 1)
    steps = max(1, max(abs(a - b) for a, b in zip(pos, wp5)) // 12)
    for k in range(1, steps + 1):
        t = k / steps
        nxt = [int(round(a + (b - a) * t)) for a, b in zip(pos, wp5)]
        for i, v in zip(IDS, nxt):
            retry(b_arm.w2, i, sts.GOAL_POS, v)
        time.sleep(0.036)
    t0 = time.monotonic()
    prev = [retry(b_arm.r2, i, sts.PRESENT_POS) for i in IDS]
    while time.monotonic() - t0 < 2.5:
        time.sleep(0.035)
        cur = [retry(b_arm.r2, i, sts.PRESENT_POS) for i in IDS]
        if max(abs(a - b) for a, b in zip(cur, wp5)) <= 24 and max(abs(a - b) for a, b in zip(cur, prev)) <= 3:
            break
        prev = cur
    return [retry(b_arm.r2, i, sts.PRESENT_POS) for i in IDS]

def move_wait(bus, wps, step_div=11, dt=0.038, tol=24, vel_tol=3, max_wait=3.8, contact_guard=False, thresh=175):
    contact_stopped = False
    arrived = True
    err = 0
    vel = 0
    for wp in wps:
        pos = [retry(bus.r2, i, sts.PRESENT_POS) for i in IDS]
        base_ld = [sts.signed(retry(bus.r2, i, sts.PRESENT_LOAD), 10) for i in (2, 3, 4)] if contact_guard else None
        steps = max(1, max(abs(a - b) for a, b in zip(pos, wp)) // step_div)
        prev_cmd = list(pos)
        for k in range(1, steps + 1):
            t = k / steps
            nxt = [int(round(a + (b - a) * t)) for a, b in zip(pos, wp)]
            for i, v in zip(IDS, nxt):
                retry(bus.w2, i, sts.GOAL_POS, v)
            time.sleep(dt)
            if contact_guard and k > 3:
                cur_ld = [sts.signed(retry(bus.r2, i, sts.PRESENT_LOAD), 10) for i in (2, 3, 4)]
                if max(abs(c - b) for c, b in zip(cur_ld, base_ld)) > thresh:
                    for i, v in zip(IDS, prev_cmd):
                        retry(bus.w2, i, sts.GOAL_POS, v)
                    contact_stopped = True
                    break
            prev_cmd = nxt
        prev_p = [retry(bus.r2, i, sts.PRESENT_POS) for i in IDS]
        t0 = time.monotonic()
        settled = 0
        still_cnt = 0
        target_ref = prev_cmd if contact_stopped else wp
        while time.monotonic() - t0 < max_wait:
            time.sleep(0.035)
            cur = [retry(bus.r2, i, sts.PRESENT_POS) for i in IDS]
            err = max(abs(a - b) for a, b in zip(cur, target_ref))
            vel = max(abs(a - b) for a, b in zip(cur, prev_p))
            prev_p = cur
            if err <= tol and vel <= vel_tol:
                settled += 1
                if settled >= 2:
                    break
            else:
                settled = 0
            if err <= 38 and vel <= 2:
                still_cnt += 1
                if still_cnt >= 6:
                    break
            else:
                still_cnt = 0
        arrived = (err <= 40)
        if contact_stopped:
            break
    return {{"pos": read_pos6(bus), "arrived": arrived, "err_ticks": err, "vel_ticks": vel, "contact_stopped": contact_stopped}}

lock_b = open("/tmp/dora-control-base.lock", "w")
lock_a = open("/tmp/dora-control-arma.lock", "w")
fcntl.flock(lock_b, fcntl.LOCK_EX | fcntl.LOCK_NB)
fcntl.flock(lock_a, fcntl.LOCK_EX | fcntl.LOCK_NB)

b_base = sts.Bus(PORT_BASE).__enter__()
b_arm = sts.Bus(PORT_A).__enter__()
try:
    stop_wheels(b_base)
    arm0 = [retry(b_arm.r2, i, sts.PRESENT_POS) for i in range(1, 6)]
    gim0 = [retry(b_base.r2, 10, 56), retry(b_base.r2, 11, 56)]
    arm_b0 = None
    try:
        with sts.Bus({PORT_B!r}) as b_left:
            arm_b0 = [b_left.r2(i, 56) for i in range(1, 6)]
    except Exception:
        arm_b0 = None
    print("RPC:" + json.dumps({{"ready": True, "arm_pos5": arm0, "arm_b_pos5": arm_b0, "gimbal": gim0}}), flush=True)

    for raw_line in sys.stdin:
        line = raw_line.strip()
        if not line:
            continue
        cmd = json.loads(line)
        op = cmd["op"]

        if os.path.exists("/tmp/dora_stop") and op not in ("shutdown", "fold_and_release"):
            stop_wheels(b_base)
            print("RPC:" + json.dumps({{"aborted": "dora_stop_latched"}}), flush=True)
            continue

        if op == "set_arm_pose":
            cur5 = move_arm5(b_arm, cmd["pose5"])
            gim = [retry(b_base.r2, 10, 56), retry(b_base.r2, 11, 56)] if b_base is not None else [0, 0]
            print("RPC:" + json.dumps({{"arm_pos5": cur5, "gimbal": gim}}), flush=True)

        elif op in ("set_gimbal_pose", "set_gimbal_pan"):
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
                v10 = int(round(s10 + (goal10 - s10) * (k / steps)))
                v11 = int(round(s11 + (goal11 - s11) * (k / steps)))
                retry(b_base.w2, 10, sts.GOAL_POS, v10)
                retry(b_base.w2, 11, sts.GOAL_POS, v11)
                time.sleep(0.028)
            time.sleep(0.10)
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
                max_wz = 0.55 if abs(dyaw) > math.radians(45.0) else 0.16
                wz_cmd = math.copysign(min(max_wz, max(0.08, abs(dyaw) * 0.7)), dyaw)
                vx_cmd, vy_cmd = 0.0, 0.0
                target_rot = abs(dyaw) / 0.83
                tmax = min(22.0, target_rot / abs(wz_cmd) * 1.6 + 1.0)
                mode_kind = "rotate"
            else:
                spd = 0.030 if L < 0.085 else (0.045 if L < 0.32 else 0.095)
                vx_cmd = spd * (dx / max(L, 1e-6))
                vy_cmd = spd * (dy / max(L, 1e-6))
                wz_cmd = 0.0
                tmax = min(9.5, (L / spd) * 1.6 + 1.0)
                mode_kind = "translate"

            rates = wheel_rates(vx_cmd, vy_cmd, wz_cmd)
            ox = oy = oyaw = 0.0
            why = "goal_reached"
            try:
                for sid in WHEEL_IDS:
                    retry(b_base.w2, sid, 46, 0)
                for sid in WHEEL_IDS:
                    retry(b_base.w1, sid, 40, 1)
                for sid in WHEEL_IDS:
                    retry(b_base.w2, sid, 46, enc_speed(rates[sid]))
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
                    ox += fx * dt
                    oy += fy * dt
                    oyaw += fw * dt
                    if mode_kind == "rotate" and abs(oyaw) >= target_rot - 0.012:
                        break
                    if mode_kind == "translate" and math.hypot(ox, oy) >= L - 0.003:
                        break
                    if now - t0 >= tmax:
                        why = "step_timeout"
                        break
            finally:
                stop_ok = stop_wheels(b_base)
            time.sleep(0.18)
            print("RPC:" + json.dumps({{
                "moved": True, "mode": mode_kind, "why": why,
                "cmd": [round(dx, 4), round(dy, 4), round(math.degrees(dyaw), 2)],
                "odom": [round(ox, 4), round(oy, 4), round(math.degrees(oyaw), 2)],
                "stop_confirmed": stop_ok,
            }}), flush=True)

        elif op == "prepare_grasp_handoff":
            # Instant (<80ms) handoff: verify wheel stop, release base bus + lock, and arm J1..J6 for grasping!
            stop_ok = stop_wheels(b_base)
            gim_end = [0, 0]
            if b_base is not None:
                for sid in (10, 11):
                    try: retry(b_base.w1, sid, 40, 0)
                    except Exception: pass
                try:
                    gim_end = [retry(b_base.r2, 10, 56), retry(b_base.r2, 11, 56)]
                except Exception:
                    pass
                try: b_base.__exit__()
                except Exception: pass
                b_base = None
            if lock_b is not None:
                try:
                    fcntl.flock(lock_b, fcntl.LOCK_UN)
                    lock_b.close()
                except Exception:
                    pass
                lock_b = None
            pos6 = enable_arm_for_grasp(b_arm)
            g_open = int(cmd.get("grip_open", 1755))
            if pos6[5] < g_open - 35:
                retry(b_arm.w2, 6, sts.GOAL_POS, g_open)
                t0 = time.monotonic()
                prev6 = pos6[5]
                while time.monotonic() - t0 < 1.6:
                    time.sleep(0.032)
                    p6 = retry(b_arm.r2, 6, sts.PRESENT_POS)
                    if p6 >= g_open - 35 and abs(p6 - prev6) <= 3:
                        break
                    prev6 = p6
                pos6 = read_pos6(b_arm)
            print("RPC:" + json.dumps({{"wheels_stopped": stop_ok, "pos": pos6, "gimbal": gim_end}}), flush=True)

        elif op == "move_wait":
            res = move_wait(
                b_arm, cmd["wps"],
                step_div=cmd.get("step_div", 11),
                dt=cmd.get("dt", 0.038),
                tol=cmd.get("tol", 24),
                vel_tol=cmd.get("vel_tol", 3),
                max_wait=cmd.get("max_wait", 3.8),
                contact_guard=cmd.get("contact_guard", False),
                thresh=cmd.get("thresh", 175),
            )
            print("RPC:" + json.dumps(res), flush=True)

        elif op == "close_grip_wait":
            g_goal = int(cmd["goal"])
            g_cur = retry(b_arm.r2, 6, sts.PRESENT_POS)
            p6_prev = g_cur
            stall = 0
            p6 = g_cur
            ld6 = 0
            v6 = 0
            for _ in range(55):
                step = max(-32, min(32, g_goal - g_cur))
                g_cur += step
                retry(b_arm.w2, 6, sts.GOAL_POS, g_cur)
                time.sleep(0.040)
                p6 = retry(b_arm.r2, 6, sts.PRESENT_POS)
                ld6 = sts.signed(retry(b_arm.r2, 6, sts.PRESENT_LOAD), 10)
                v6 = abs(p6 - p6_prev)
                p6_prev = p6
                if v6 <= 2 and ((abs(p6 - g_cur) >= 22 and abs(ld6) >= 65) or abs(p6 - g_goal) <= 12):
                    stall += 1
                else:
                    stall = 0
                if stall >= 4:
                    break
            hold_target = max(g_goal, p6 - 38)
            retry(b_arm.w2, 6, sts.GOAL_POS, hold_target)
            time.sleep(0.08)
            p6 = retry(b_arm.r2, 6, sts.PRESENT_POS)
            ld6 = sts.signed(retry(b_arm.r2, 6, sts.PRESENT_LOAD), 10)
            stalled = bool(stall >= 4 or (p6 >= 1030 and abs(ld6) >= 55))
            print("RPC:" + json.dumps({{"pos": read_pos6(b_arm), "grip": {{"stalled": stalled, "pos": p6, "load": ld6, "vel": v6}}}}), flush=True)

        elif op == "verify_air_grip":
            g_goal = int(cmd["goal"])
            p6_0 = retry(b_arm.r2, 6, sts.PRESENT_POS)
            retry(b_arm.w2, 6, sts.GOAL_POS, max(g_goal, p6_0 - 42))
            prev6 = p6_0
            for _ in range(10):
                time.sleep(0.035)
                cur6 = retry(b_arm.r2, 6, sts.PRESENT_POS)
                if abs(cur6 - prev6) <= 2:
                    break
                prev6 = cur6
            p6_air = retry(b_arm.r2, 6, sts.PRESENT_POS)
            ld6_air = sts.signed(retry(b_arm.r2, 6, sts.PRESENT_LOAD), 10)
            holding = bool(p6_air >= 1030 and abs(ld6_air) >= 50)
            if holding:
                retry(b_arm.w2, 6, sts.GOAL_POS, max(g_goal, p6_air - 38))
            print("RPC:" + json.dumps({{"air_pos": p6_air, "air_load": ld6_air, "encoder_holding": holding}}), flush=True)

        elif op == "open_grip_wait":
            g_open = int(cmd["goal"])
            retry(b_arm.w2, 6, sts.GOAL_POS, g_open)
            prev6 = retry(b_arm.r2, 6, sts.PRESENT_POS)
            t0 = time.monotonic()
            p6 = prev6
            while time.monotonic() - t0 < 2.0:
                time.sleep(0.035)
                p6 = retry(b_arm.r2, 6, sts.PRESENT_POS)
                v6 = abs(p6 - prev6)
                prev6 = p6
                if p6 >= g_open - 35 and v6 <= 3:
                    break
            ld6 = sts.signed(retry(b_arm.r2, 6, sts.PRESENT_LOAD), 10)
            print("RPC:" + json.dumps({{"pos": read_pos6(b_arm), "grip": {{"opened": p6 >= g_open - 40, "pos": p6, "load": ld6}}}}), flush=True)

        elif op == "fold_and_release":
            stop_wheels(b_base)
            res = move_wait(b_arm, [cmd["rest"]], step_div=11, dt=0.040, tol=24, vel_tol=2, max_wait=4.2, contact_guard=False)
            time.sleep(0.12)
            for i in range(1, 7):
                retry(b_arm.w1, i, sts.TORQUE_ENABLE, 0)
            res["pos"] = read_pos6(b_arm)
            print("RPC:" + json.dumps(res), flush=True)
            break

        elif op == "shutdown":
            stop_ok = stop_wheels(b_base)
            gim_end = [0, 0]
            if b_base is not None:
                for sid in (10, 11):
                    try: retry(b_base.w1, sid, 40, 0)
                    except Exception: pass
                try: gim_end = [retry(b_base.r2, 10, 56), retry(b_base.r2, 11, 56)]
                except Exception: pass
            if cmd.get("park_obs_a", True):
                cur_a = [retry(b_arm.r2, i, sts.PRESENT_POS) for i in range(1, 6)]
                if max(abs(a - b) for a, b in zip(cur_a, {OBS_A!r})) > 24:
                    move_arm5(b_arm, {OBS_A!r})
            for sid in range(1, 7):
                try: retry(b_arm.w1, sid, 40, 0)
                except Exception: pass
            arm_end = [retry(b_arm.r2, i, sts.PRESENT_POS) for i in range(1, 6)]
            print("RPC:" + json.dumps({{"stopped": stop_ok, "arm_pos5": arm_end, "gimbal": gim_end}}), flush=True)
            break
finally:
    if b_base is not None:
        stop_wheels(b_base)
        for sid in (10, 11):
            try: b_base.w1(sid, 40, 0)
            except Exception: pass
        try: b_base.__exit__()
        except Exception: pass
    for sid in range(1, 7):
        try: b_arm.w1(sid, 40, 0)
        except Exception: pass
    try: b_arm.__exit__()
    except Exception: pass
"""
        b64 = base64.b64encode(daemon_py.encode("utf-8")).decode("ascii")
        self.cl = cl
        self.sin, self.sout, self.serr = cl.exec_command(
            f'"{RPY}" -I -B -u -c "import base64; exec(base64.b64decode(\'{b64}\').decode())"',
            timeout=240,
        )
        self.init_info = self._recv()

    def _recv(self):
        lines = []
        while True:
            line = self.sout.readline()
            if not line:
                err_tail = self.serr.read().decode("utf-8", errors="replace")[-400:]
                raise RuntimeError("PersistentMobileSession EOF: " + "\n".join(lines[-10:]) + "\n" + err_tail)
            s = line.strip()
            if s.startswith("RPC:"):
                return json.loads(s[4:])
            lines.append(s)

    def call(self, payload):
        self.sin.write(json.dumps(payload) + "\n")
        self.sin.flush()
        return self._recv()

    def close(self):
        try:
            self.sin.close()
        except Exception:
            pass


def execute_grasp_on_live_session(sess, dock_bundle=None):
    """Zero-wait (< 0.3s handoff!) execution of `nano-right-ground-grasp`'s exact closed-loop 3D grasp
    directly over the already-open `paramiko` session (keeping `right_ground_grasp.py` 100% untouched).
    """
    t_handoff0 = time.monotonic()
    arm_a = rkin.Arm("A")
    head_log, seg_log, descend_log = [], [], []
    snaps_before, snaps_lifted, snaps_after = {}, {}, {}
    grasp_res, lift_res, place_res, final_res = {}, {}, {}, {}
    det, plan = {}, {}
    folded_cleanly = False

    try:
        # 1) Release base bus & verify gripper open (<80 ms when gripper is already open!)
        prep = sess.call({"op": "prepare_grasp_handoff", "grip_open": rgg.GRIP_OPEN})
        cur5 = prep["pos"][:5]

        # Always capture a fresh post-stop OBS_A RGB-D frame (~0.18s) so `--ack-stream` never feeds a pre-move frame!
        if max(abs(a - b) for a, b in zip(cur5, OBS_A)) > 24:
            obs_res = sess.call({"op": "move_wait", "wps": [OBS_A], "tol": 24, "vel_tol": 2})
            cur5 = obs_res["pos"][:5]
        reused_dock_frame = False
        snaps_before, frames_b, _ = save_3cam_snapshots("before", out_dir=RIGHT_GRASP_OUT)

        rw_im, rw_dep, rw_intr, _ = frames_b["rwrist"]
        head_im0 = frames_b.get("head_im")
        det = rgg.detect_block_3d(rw_im, rw_dep, rw_intr)
        head_blk0 = vs.detect_head_block(head_im0) if head_im0 is not None else {"visible": False}
        handoff_to_motion_s = round(time.monotonic() - t_handoff0, 3)

        locked_3d = False
        if det.get("visible"):
            plan = rgg.solve_arm_a_plan(det["xyz_cam_m"], cur5, det.get("protrusion_mm", 30.0))
            plan["head_block_confirm"] = head_blk0
            if not plan["reachable"]:
                final_res = sess.call({"op": "fold_and_release", "rest": rgg.REST_A})
                folded_cleanly = True
                return {
                    "success": False, "result": "unreachable", "block": det,
                    "ik_plan": plan, "snapshots": {"before": snaps_before},
                    "handoff_to_motion_s": handoff_to_motion_s,
                }
            locked_3d = True

            # Gate 1A: High-altitude closed-loop J1 stereo alignment (~0.13s local RGB-D read!)
            yaw_pose = [int(plan["grasp"][0]), OBS_A[1], OBS_A[2], OBS_A[3], OBS_A[4]]
            yaw_res = sess.call({"op": "move_wait", "wps": [yaw_pose], "step_div": 10, "dt": 0.036, "tol": 18, "vel_tol": 2})
            cur5 = yaw_res["pos"][:5]
            img_yaw, _, depth_yaw, intr_yaw, _ = mcl.fetch_rwrist_rgbd(fresh=True)
            det_yaw = rgg.detect_block_3d(img_yaw, depth_yaw, intr_yaw)
            yaw_fb = {"stage": "yaw_stereo_align_gate", "initial_j1": int(plan["grasp"][0]), "arrived_pos": cur5, "wrist_block": det_yaw}
            if det_yaw.get("visible"):
                plan_yaw = rgg.solve_arm_a_plan(det_yaw["xyz_cam_m"], cur5, det_yaw.get("protrusion_mm", 30.0))
                if plan_yaw["reachable"]:
                    dj1 = int(plan_yaw["grasp"][0]) - int(cur5[0])
                    yaw_fb["refined_j1"] = int(plan_yaw["grasp"][0])
                    yaw_fb["dj1_ticks"] = dj1
                    det = det_yaw
                    plan = plan_yaw
                    plan["head_block_confirm"] = head_blk0
                    if abs(dj1) >= 4:
                        trim_pose = [int(plan["grasp"][0]), OBS_A[1], OBS_A[2], OBS_A[3], OBS_A[4]]
                        cur5 = sess.call({"op": "move_wait", "wps": [trim_pose], "step_div": 8, "dt": 0.035, "tol": 16, "vel_tol": 2})["pos"][:5]
            seg_log.append(yaw_fb)

            target_xy = np.array(plan["xyz_base_m"][:2], float)
            target_z = float(plan["xyz_base_m"][2])
            hover_z = target_z + 0.105
            start_hover, _ = rgg.solve_xyz_goal(plan["pre_grasp"], [target_xy[0], target_xy[1], hover_z])
            app_wps = [
                [int(round(cur5[j] + (start_hover[j] - cur5[j]) * frac)) for j in range(5)]
                for frac in (0.35, 0.70, 1.0)
            ]
            # Gate 1B: Overhead hover + stereo wrist fine check (~0.15s parallel read!)
            hov_res = sess.call({"op": "move_wait", "wps": app_wps, "tol": 24, "vel_tol": 3})
            cur_pos = hov_res["pos"][:5]
            with ThreadPoolExecutor(2) as pool:
                fh = pool.submit(mcl.fetch_head_rgb)
                frw = pool.submit(mcl.fetch_rwrist_rgbd, 4, True)
                h_hov = fh.result()[0]
                img_hov, _, depth_hov, intr_hov, _ = frw.result()
            det_hov = rgg.detect_block_3d(img_hov, depth_hov, intr_hov)
            hov_head_jaw = vs.detect_head_jaw(h_hov) if h_hov is not None else None
            hov_fb = {"wrist_block": det_hov, "head_jaw": hov_head_jaw, "ref_head_block": head_blk0, "arrived": hov_res["arrived"]}
            if det_hov.get("visible"):
                p_h = rgg.cam_xyz_to_jaw_block_top(arm_a, cur_pos, det_hov["xyz_cam_m"])
                diff_mm = float(np.linalg.norm(p_h[:2] - target_xy) * 1000.0)
                hov_fb["wrist_diff_mm"] = round(diff_mm, 1)
                if 2.5 <= diff_mm <= 28.0:
                    target_xy = 0.50 * target_xy + 0.50 * p_h[:2]
                    wp_ref, _ = rgg.solve_xyz_goal(cur_pos, [target_xy[0], target_xy[1], hover_z])
                    cur_pos = sess.call({"op": "move_wait", "wps": [wp_ref], "tol": 20, "vel_tol": 3})["pos"][:5]
            seg_log.append({"stage": "hover_camera_gate", **hov_fb})
        else:
            final_res = sess.call({"op": "fold_and_release", "rest": rgg.REST_A})
            folded_cleanly = True
            return {
                "success": False, "result": "block_not_visible", "block": det,
                "head_block": head_blk0, "snapshots": {"before": snaps_before},
            }

        # Gate 2: Feedback-gated 4-step vertical descent with contact load protection
        seed_d = list(cur_pos)
        n_desc = 4
        for d_idx in range(1, n_desc + 1):
            z_goal = hover_z + (target_z - hover_z) * (d_idx / n_desc)
            wp_d, ik_err = rgg.solve_xyz_goal(seed_d, [target_xy[0], target_xy[1], z_goal])
            seed_d = list(wp_d)
            d_res = sess.call({
                "op": "move_wait", "wps": [wp_d], "step_div": 8, "dt": 0.040,
                "tol": 24, "vel_tol": 3, "contact_guard": (d_idx >= 3), "thresh": 175,
            })
            cur_pos = d_res["pos"][:5]
            d_entry = {
                "step": d_idx, "z_m": round(float(z_goal), 4), "ik_err_mm": ik_err,
                "pos": cur_pos, "arrived": d_res["arrived"], "err_ticks": d_res["err_ticks"],
                "vel_ticks": d_res["vel_ticks"], "contact_stopped": d_res["contact_stopped"],
            }
            if d_idx == 2:
                h_mid, _ = mcl.fetch_head_rgb()
                if h_mid is not None:
                    d_entry["head_mid_check"] = {"jaw": vs.detect_head_jaw(h_mid), "block": vs.detect_head_block(h_mid)}
            descend_log.append(d_entry)
            if d_res["contact_stopped"]:
                break

        # Gate 3: Feedback-gated FULL gripper closure
        grasp_res = sess.call({"op": "close_grip_wait", "goal": rgg.GRIP_CLOSE_GOAL})

        # Gate 4: Lift +9.5 cm + Triple-sensor check
        wp_lift, _ = rgg.solve_xyz_goal(cur_pos, [target_xy[0], target_xy[1], target_z + 0.095])
        lift_res = sess.call({"op": "move_wait", "wps": [wp_lift], "step_div": 10, "dt": 0.038, "tol": 24, "vel_tol": 3})
        air_chk = sess.call({"op": "verify_air_grip", "goal": rgg.GRIP_CLOSE_GOAL})
        snaps_lifted, frames_l, _ = save_3cam_snapshots("lifted", out_dir=RIGHT_GRASP_OUT)

        wrist_lifted_im = frames_l["rwrist"][0] if "rwrist" in frames_l else None
        head_lifted_im = frames_l.get("head_im")
        wrist_in_jaw = vs.detect_wrist_in_jaw(wrist_lifted_im) if wrist_lifted_im is not None else {"in_jaw": False, "dark_pixels": 0}
        blk_lifted = vs.detect_head_block(head_lifted_im) if head_lifted_im is not None else {"visible": False}

        visual_lifted_off_box = True
        if head_blk0.get("visible") and blk_lifted.get("visible"):
            uv0 = np.asarray(head_blk0["uv"], float)
            uv1 = np.asarray(blk_lifted["uv"], float)
            if float(np.linalg.norm(uv1 - uv0)) < 16.0:
                visual_lifted_off_box = False

        enc_holding = bool(air_chk.get("encoder_holding"))
        # If BOTH servo clamping encoder/load AND wrist in-jaw camera (>1200 dark px) confirm the block is held in mid-air,
        # never let a stationary dark printed label on the cardboard box side falsely drop the block!
        dual_wrist_servo_confirmed = bool(enc_holding and wrist_in_jaw.get("in_jaw") and wrist_in_jaw.get("dark_pixels", 0) >= 1200)
        truly_holding = bool(dual_wrist_servo_confirmed or ((enc_holding or wrist_in_jaw["in_jaw"]) and visual_lifted_off_box))

        grasp_res["grip"].update(air_chk)
        grasp_res["grip"]["wrist_in_jaw"] = wrist_in_jaw
        grasp_res["grip"]["visual_lifted_off_box"] = visual_lifted_off_box
        grasp_res["grip"]["lifted_head_block"] = blk_lifted
        grasp_res["grip"]["holding_object"] = truly_holding
        grasp_res["handoff_to_first_arm_motion_s"] = handoff_to_motion_s
        grasp_res["reused_dock_rgbd_frame"] = reused_dock_frame

        # Gate 5: Strict arrival-gated gentle place-back onto box
        if truly_holding:
            wp_place_mid, _ = rgg.solve_xyz_goal(lift_res["pos"][:5], [target_xy[0], target_xy[1], target_z + 0.040])
            wp_place, _ = rgg.solve_xyz_goal(wp_place_mid, [target_xy[0], target_xy[1], target_z + 0.006])
            wp_retreat, _ = rgg.solve_xyz_goal(wp_place, [target_xy[0], target_xy[1], hover_z])

            place_move = sess.call({
                "op": "move_wait", "wps": [wp_place_mid, wp_place],
                "step_div": 9, "dt": 0.040, "tol": 24, "vel_tol": 3, "contact_guard": False,
            })
            h_place, _ = mcl.fetch_head_rgb()
            place_head_jaw = vs.detect_head_jaw(h_place) if h_place is not None else None
            open_res = sess.call({"op": "open_grip_wait", "goal": rgg.GRIP_OPEN})
            place_res = {"move": place_move, "open": open_res, "head_jaw_at_place": place_head_jaw}
            sess.call({"op": "move_wait", "wps": [wp_retreat], "step_div": 11, "dt": 0.038, "tol": 28, "vel_tol": 4})
        else:
            sess.call({"op": "open_grip_wait", "goal": rgg.GRIP_OPEN})

        # Gate 6: Smooth fold to REST_A and torque release
        final_res = sess.call({"op": "fold_and_release", "rest": rgg.REST_A})
        folded_cleanly = True
        grasp_res["cycle_elapsed_s"] = round(time.monotonic() - t_handoff0, 2)
    finally:
        if not folded_cleanly:
            try:
                final_res = sess.call({"op": "fold_and_release", "rest": rgg.REST_A})
            except Exception:
                pass
        time.sleep(0.12)
        snaps_after, frames_a, _ = save_3cam_snapshots("after", out_dir=RIGHT_GRASP_OUT)

    after_h_im = frames_a.get("head_im")
    grasp_res["after_head_block"] = vs.detect_head_block(after_h_im) if after_h_im is not None else None
    grip = grasp_res.get("grip") or {}
    holding = bool(grip.get("holding_object"))
    stalled = bool(grip.get("stalled"))
    return {
        "success": holding,
        "result": "grasped_and_lifted" if holding else ("closed_empty_jaws" if stalled else "grasp_not_stalled"),
        "block": det, "ik_plan": plan, "head_servo": head_log, "segments": seg_log, "descent": descend_log,
        "grasp": grasp_res, "lift": lift_res, "place": place_res, "final": final_res,
        "snapshots": {"before": snaps_before, "lifted": snaps_lifted, "after": snaps_after},
    }


def cmd_stop(_):
    with open_paramiko() as cl:
        code = f"""
import json, pathlib, subprocess
import sts

pathlib.Path("/tmp/dora_stop").touch()
nav_cancel = None
dora_nav = pathlib.Path("/home/HwHiAiUser/.conda/envs/adora/bin/dora-nav")
if dora_nav.exists():
    try:
        p = subprocess.run([str(dora_nav), "cancel"], capture_output=True, text=True, timeout=3)
        nav_cancel = p.returncode
    except Exception as e:
        nav_cancel = str(e)

wheel_stopped = {{}}
try:
    with sts.Bus({PORT_BASE!r}) as b:
        for sid in (7, 8, 9):
            try: b.w2(sid, 46, 0); b.w1(sid, 40, 0)
            except Exception: pass
        for sid in (10, 11):
            try: b.w1(sid, 40, 0)
            except Exception: pass
        for sid in (7, 8, 9):
            wheel_stopped[f"w{{sid}}_torque"] = b.r1(sid, 40)
except Exception as e:
    wheel_stopped["bus_note"] = str(e)

print(json.dumps({{"dora_stop_latched": True, "nav_cancel": nav_cancel, "wheels": wheel_stopped}}))
"""
        rc, out_s, err_s = run_remote_py(cl, code, timeout=12)
        if rc != 0 or not out_s:
            emit_and_exit({"success": False, "result": "stop_error", "output": err_s or out_s}, 1)
        info = json.loads(out_s.splitlines()[-1])
        emit_and_exit({"success": True, "result": "emergency_stopped", **info})


class GimbalOnlySession:
    """Lightweight neck-only session on `PORT_BASE` for pre-start 2D head-camera search.
    Holds `/tmp/dora-control-base.lock`, enforces zero speed & zero torque on omni wheels (7, 8, 9),
    never touches arm buses (`PORT_A` / `PORT_B`), and releases gimbal torque (`IDs 10, 11`) on exit.
    """

    def __init__(self, cl):
        sts_src = (RIGHT_GRASP_ROBOT / "sts.py").read_text(encoding="utf-8")
        daemon_py = f"""
import fcntl, json, os, pathlib, sys, time
d = pathlib.Path({RDIR!r}); d.mkdir(parents=True, exist_ok=True)
s = d / "sts.py"
if not s.exists():
    s.write_text({sts_src!r}, encoding="utf-8")
sys.path.insert(0, str(d))
import sts

def retry(fn, *a):
    for k in range(4):
        try:
            return fn(*a)
        except Exception:
            if k == 3:
                raise
            time.sleep(0.02)

lock_b = open("/tmp/dora-control-base.lock", "w")
fcntl.flock(lock_b, fcntl.LOCK_EX | fcntl.LOCK_NB)
b_base = sts.Bus({PORT_BASE!r}).__enter__()
try:
    for sid in (7, 8, 9):
        try:
            retry(b_base.w2, sid, 46, 0)
            retry(b_base.w1, sid, 40, 0)
        except Exception:
            pass
    g0 = [retry(b_base.r2, 10, 56), retry(b_base.r2, 11, 56)]
    print("RPC:" + json.dumps({{"ready": True, "gimbal": g0}}), flush=True)
    for raw_line in sys.stdin:
        line = raw_line.strip()
        if not line:
            continue
        cmd = json.loads(line)
        op = cmd.get("op")
        if op == "close":
            for sid in (10, 11):
                try: retry(b_base.w1, sid, 40, 0)
                except Exception: pass
            g_end = [retry(b_base.r2, 10, 56), retry(b_base.r2, 11, 56)]
            print("RPC:" + json.dumps({{"closed": True, "gimbal": g_end}}), flush=True)
            break
        if os.path.exists("/tmp/dora_stop"):
            for sid in (10, 11):
                try: retry(b_base.w1, sid, 40, 0)
                except Exception: pass
            print("RPC:" + json.dumps({{"aborted": "dora_stop_latched", "gimbal": [retry(b_base.r2, 10, 56), retry(b_base.r2, 11, 56)]}}), flush=True)
            continue
        if op == "set_gimbal_pose":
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
                v10 = int(round(s10 + (goal10 - s10) * (k / steps)))
                v11 = int(round(s11 + (goal11 - s11) * (k / steps)))
                retry(b_base.w2, 10, sts.GOAL_POS, v10)
                retry(b_base.w2, 11, sts.GOAL_POS, v11)
                time.sleep(0.028)
            time.sleep(0.10)
            p10 = retry(b_base.r2, 10, 56)
            p11 = retry(b_base.r2, 11, 56)
            if aborted_stop or cmd.get("release", False):
                retry(b_base.w1, 10, sts.TORQUE_ENABLE, 0)
                retry(b_base.w1, 11, sts.TORQUE_ENABLE, 0)
            print("RPC:" + json.dumps({{"gimbal": [p10, p11], "aborted": "dora_stop_latched" if aborted_stop else None}}), flush=True)
finally:
    for sid in (7, 8, 9, 10, 11):
        try: b_base.w1(sid, 40, 0)
        except Exception: pass
    try: b_base.__exit__()
    except Exception: pass
    try:
        fcntl.flock(lock_b, fcntl.LOCK_UN)
        lock_b.close()
    except Exception:
        pass
"""
        b64 = base64.b64encode(daemon_py.encode("utf-8")).decode("ascii")
        self.sin, self.sout, self.serr = cl.exec_command(
            f'"{RPY}" -I -B -u -c "import base64; exec(base64.b64decode(\'{b64}\').decode())"',
            timeout=60,
        )
        self.init_info = self._recv()

    def _recv(self):
        lines = []
        while True:
            line = self.sout.readline()
            if not line:
                err_tail = self.serr.read().decode("utf-8", errors="replace")[-300:]
                raise RuntimeError("GimbalOnlySession EOF: " + "\n".join(lines[-8:]) + "\n" + err_tail)
            s = line.strip()
            if s.startswith("RPC:"):
                return json.loads(s[4:])
            lines.append(s)

    def set_pose(self, pan, tilt, release=False):
        r = self.call({"op": "set_gimbal_pose", "pan": int(pan), "tilt": int(tilt), "release": bool(release)})
        return r["gimbal"][0], r["gimbal"][1], r.get("aborted")

    def call(self, payload):
        self.sin.write(json.dumps(payload) + "\n")
        self.sin.flush()
        return self._recv()

    def close(self):
        try:
            self.call({"op": "close"})
        except Exception:
            pass
        try:
            self.sin.close()
        except Exception:
            pass


def _aim_gimbal_ticks_for_xyz(xyz_chassis):
    dx = float(xyz_chassis[0]) - float(mcl.HEAD_CAM_POS_CHASSIS[0])
    dy = float(xyz_chassis[1]) - float(mcl.HEAD_CAM_POS_CHASSIS[1])
    dz = float(xyz_chassis[2]) - float(mcl.HEAD_CAM_POS_CHASSIS[2])
    yaw_deg = math.degrees(math.atan2(dy, max(0.10, dx)))
    pitch_down_deg = math.degrees(math.atan2(-dz, max(0.12, math.hypot(dx, dy))))
    pan = int(round(mcl.GIMBAL_REF_PAN - (yaw_deg - mcl.HEAD_REF_YAW_DEG) / mcl.STS_DEG_PER_TICK))
    tilt = int(round(mcl.GIMBAL_REF_TILT - (pitch_down_deg - mcl.HEAD_REF_PITCH_DEG) / mcl.STS_DEG_PER_TICK))
    return max(1780, min(2340, pan)), max(2075, min(2400, tilt))


def scan_head_gimbal_2d(set_pose_fn, cur_pan, cur_tilt, expected_xy=None, hint_xyz=None):
    """Smooth 2-axis serpentine pan/tilt search across the verified collision-free head workspace:
      - Pan (`ID 10`, left/right): `[1800, 1975, 2150, 2325]` (interpolated in ~1 deg micro-steps)
      - Tilt (`ID 11`, down/up):   `[2085, 2240, 2390]` (covers 0.24 m near bumper up to 2.2 m far room)
    Stops immediately as soon as the target is recognized, gently centers the head camera on it,
    and releases gimbal servo torque.
    """
    tilt_tiers = [2085, 2240, 2390]
    pan_base = [2325, 2150, 1975, 1800]

    i0 = min(range(len(tilt_tiers)), key=lambda idx: abs(tilt_tiers[idx] - cur_tilt))
    if cur_tilt <= 2200:
        ordered_tilts = tilt_tiers[i0:] + list(reversed(tilt_tiers[:i0]))
    else:
        ordered_tilts = list(reversed(tilt_tiers[:i0 + 1])) + tilt_tiers[i0 + 1:]

    waypoints = []
    if hint_xyz is not None:
        waypoints.append(_aim_gimbal_ticks_for_xyz(hint_xyz))

    sim_p = cur_pan
    for t_wp in ordered_tilts:
        cols = list(pan_base)
        if abs(cols[-1] - sim_p) < abs(cols[0] - sim_p):
            cols.reverse()
        for p_wp in cols:
            if not waypoints or (abs(waypoints[-1][0] - p_wp) > 25 or abs(waypoints[-1][1] - t_wp) > 25):
                waypoints.append((p_wp, t_wp))
            sim_p = p_wp

    cur_p, cur_t = int(cur_pan), int(cur_tilt)
    visited = []
    for step_idx, (p_wp, t_wp) in enumerate(waypoints, 1):
        cur_p, cur_t, aborted = set_pose_fn(p_wp, t_wp, False)
        visited.append({"step": step_idx, "pan": cur_p, "tilt": cur_t})
        if aborted:
            return {
                "scanned": True, "found": False, "aborted": aborted,
                "steps_count": len(visited), "gimbal": [cur_p, cur_t],
                "head_wide": {"visible": False},
            }
        h_im, _ = mcl.fetch_head_rgb(fresh=True)
        det_h = mcl.detect_head_target_wide(h_im, gimbal_pan=cur_p, gimbal_tilt=cur_t)
        if det_h.get("visible"):
            fake_ft = {"visible": True, "xyz_chassis_m": det_h["xyz_chassis_m"]}
            if not _is_consistent_with_expected(fake_ft, expected_xy):
                continue
            u, v = det_h["uv"]
            c_pan = max(1780, min(2340, int(round(cur_p + (u - 320.0) * 0.85))))
            c_tilt = max(2075, min(2400, int(round(cur_t - (v - 255.0) * 0.85))))
            if abs(c_pan - cur_p) >= 14 or abs(c_tilt - cur_t) >= 14:
                cur_p, cur_t, _ = set_pose_fn(c_pan, c_tilt, True)
                h_im2, _ = mcl.fetch_head_rgb(fresh=True)
                det_h2 = mcl.detect_head_target_wide(h_im2, gimbal_pan=cur_p, gimbal_tilt=cur_t)
                if det_h2.get("visible") and _is_consistent_with_expected({"visible": True, "xyz_chassis_m": det_h2["xyz_chassis_m"]}, expected_xy):
                    det_h = det_h2
            else:
                cur_p, cur_t, _ = set_pose_fn(cur_p, cur_t, True)
            return {
                "scanned": True, "found": True,
                "steps_count": len(visited), "visited": visited,
                "initial_gimbal": [int(cur_pan), int(cur_tilt)],
                "gimbal": [cur_p, cur_t],
                "head_wide": det_h,
            }

    # Not found anywhere in workspace: park smoothly at forward-down overview and release torque
    cur_p, cur_t, _ = set_pose_fn(2180, 2240, True)
    return {
        "scanned": True, "found": False,
        "steps_count": len(visited), "visited": visited,
        "initial_gimbal": [int(cur_pan), int(cur_tilt)],
        "gimbal": [cur_p, cur_t],
        "head_wide": {"visible": False},
    }


def cmd_status(args):
    with open_paramiko() as cl:
        if getattr(args, "clear_stop", False):
            run_remote_py(cl, 'import os\nif os.path.exists("/tmp/dora_stop"): os.remove("/tmp/dora_stop")\nprint("ok")', timeout=8)
        hw = read_hardware_status(cl)
        arm_pos5 = [hw["arm_a"][f"j{i}"]["pos"] for i in range(1, 6)]
        g10 = hw["gimbal"]["g10"]["pos"]
        g11 = hw["gimbal"]["g11"]["pos"]

        obs, bundle = observe_multicam(arm_pos5, g10, g11, arm_b_pos5=hw.get("arm_b_pos5"), tag=None, return_bundle=True)
        scan_info = {"scanned": False, "found": bool(obs["head_wide"].get("visible")), "gimbal": [g10, g11]}

        if hw["all_pass"] and not getattr(args, "no_head_scan", False) and not obs["head_wide"].get("visible"):
            hint_xyz = obs["fused_target"].get("xyz_chassis_m") if obs["fused_target"].get("visible") else None
            gsess = GimbalOnlySession(cl)
            try:
                g0_p, g0_t = gsess.init_info["gimbal"]
                scan_info = scan_head_gimbal_2d(gsess.set_pose, g0_p, g0_t, hint_xyz=hint_xyz)
            finally:
                gsess.close()
            g10, g11 = scan_info["gimbal"]
            hw["gimbal"]["g10"]["pos"] = g10
            hw["gimbal"]["g10"]["torque"] = 0
            hw["gimbal"]["g11"]["pos"] = g11
            hw["gimbal"]["g11"]["torque"] = 0
            obs = observe_multicam(arm_pos5, g10, g11, arm_b_pos5=hw.get("arm_b_pos5"), tag="mobile-status")
        else:
            snaps, _, _ = save_3cam_snapshots("mobile-status", out_dir=OUT, raw_bundle=bundle)
            obs["snapshots"] = snaps

    obs["head_scan"] = scan_info
    emit_and_exit({
        "success": hw["all_pass"],
        "result": "ready" if hw["all_pass"] else "preflight_blocked",
        "hardware": hw,
        "perception": obs,
        "dock_goal_chassis_m": [DOCK_GOAL_X, DOCK_GOAL_Y],
    })


def _pose_for_expected_x(exp_x):
    if exp_x is None or exp_x <= 0.45:
        return "obs_a", OBS_A
    if exp_x <= 0.60:
        return "periscope_near", PERISCOPE_NEAR_A
    if exp_x <= 0.90:
        return "periscope_mid", PERISCOPE_MID_A
    return "periscope_far", PERISCOPE_FAR_A


def _is_consistent_with_expected(ft, expected_xy):
    if not ft or not ft.get("visible") or expected_xy is None:
        return True
    xy = ft["xyz_chassis_m"]
    jump = math.hypot(float(xy[0]) - expected_xy[0], float(xy[1]) - expected_xy[1])
    return jump <= 0.32


def execute_visual_docking_and_optional_grasp(cl, max_iters=8, dock_only=False):
    """Closed-loop 3-camera omni-base docking into `[0.352, -0.212] m`, followed immediately
    (in `< 0.3 s`, zero cold SSH/subprocess overhead) by in-session closed-loop right-arm 3D grasp.
    """
    sess = PersistentMobileSession(cl)
    steps_log = []
    snaps_start, _, _ = save_3cam_snapshots("dock-start")
    docked = False
    abort_reason = None
    last_obs = None
    last_bundle = None
    expected_xy = None
    grasp_json = None
    shut = None

    try:
        arm_pos5 = sess.init_info["arm_pos5"]
        arm_b_pos5 = sess.init_info.get("arm_b_pos5")
        gim_pan, gim_tilt = sess.init_info["gimbal"]

        if max(abs(a - b) for a, b in zip(arm_pos5, OBS_A)) > 24:
            r_arm = sess.call({"op": "set_arm_pose", "pose5": OBS_A})
            arm_pos5 = r_arm["arm_pos5"]
            gim_pan, gim_tilt = r_arm["gimbal"]

        for it in range(1, max_iters + 1):
            if expected_xy is not None:
                _, pref_pose = _pose_for_expected_x(expected_xy[0])
                if abs(arm_pos5[3] - pref_pose[3]) > 45:
                    arm_pos5 = sess.call({"op": "set_arm_pose", "pose5": pref_pose})["arm_pos5"]

            obs, bundle = observe_multicam(arm_pos5, gim_pan, gim_tilt, arm_b_pos5=arm_b_pos5, return_bundle=True)
            ft = obs["fused_target"]
            if not _is_consistent_with_expected(ft, expected_xy):
                ft = {"visible": False, "rejected_jump": ft.get("xyz_chassis_m")}

            if not (ft.get("visible") and ft.get("primary_source") == "rwrist_rgbd_3d"):
                sweep = (
                    ("obs_a", OBS_A),
                    ("periscope_near", PERISCOPE_NEAR_A),
                    ("periscope_mid", PERISCOPE_MID_A),
                    ("periscope_far", PERISCOPE_FAR_A),
                )
                for p_name, p_pose in sweep:
                    if abs(arm_pos5[3] - p_pose[3]) <= 45:
                        continue
                    if expected_xy is not None and expected_xy[0] <= 0.55 and p_name == "periscope_far":
                        continue
                    r_p = sess.call({"op": "set_arm_pose", "pose5": p_pose})
                    arm_pos5 = r_p["arm_pos5"]
                    obs_p, bundle_p = observe_multicam(arm_pos5, gim_pan, gim_tilt, arm_b_pos5=arm_b_pos5, return_bundle=True)
                    ft_p = obs_p["fused_target"]
                    if obs_p["rwrist_3d"].get("visible") and _is_consistent_with_expected(ft_p, expected_xy):
                        obs = obs_p
                        bundle = bundle_p
                        ft = ft_p
                        obs["active_arm_pose"] = p_name
                        break
                    if not ft.get("visible") and ft_p.get("visible") and _is_consistent_with_expected(ft_p, expected_xy):
                        obs = obs_p
                        bundle = bundle_p
                        ft = ft_p
                        obs["active_arm_pose"] = p_name

            if not ft.get("visible") and (expected_xy is None or expected_xy[0] > 0.55):
                if abs(arm_pos5[3] - OBS_A[3]) > 40:
                    arm_pos5 = sess.call({"op": "set_arm_pose", "pose5": OBS_A})["arm_pos5"]
                    obs_o, bundle_o = observe_multicam(arm_pos5, gim_pan, gim_tilt, arm_b_pos5=arm_b_pos5, return_bundle=True)
                    if obs_o["fused_target"].get("visible") and _is_consistent_with_expected(obs_o["fused_target"], expected_xy):
                        obs = obs_o
                        bundle = bundle_o
                        ft = obs_o["fused_target"]
            if not ft.get("visible"):
                def _sess_set_gimbal(pan_v, tilt_v, rel_v):
                    r_g = sess.call({"op": "set_gimbal_pose", "pan": int(pan_v), "tilt": int(tilt_v), "release": bool(rel_v)})
                    return r_g["gimbal"][0], r_g["gimbal"][1], r_g.get("aborted")

                hint_xyz = [expected_xy[0], expected_xy[1], 0.08] if expected_xy is not None else None
                scan_res = scan_head_gimbal_2d(
                    _sess_set_gimbal, gim_pan, gim_tilt,
                    expected_xy=expected_xy, hint_xyz=hint_xyz,
                )
                gim_pan, gim_tilt = scan_res["gimbal"]
                steps_log.append({
                    "iter": it, "action": "head_gimbal_2d_scan",
                    "found": scan_res["found"], "steps_count": scan_res.get("steps_count", 0),
                    "gimbal": [gim_pan, gim_tilt],
                })
                if scan_res.get("aborted"):
                    abort_reason = str(scan_res["aborted"])
                    last_obs = obs
                    break
                if scan_res["found"]:
                    obs_g, bundle_g = observe_multicam(arm_pos5, gim_pan, gim_tilt, arm_b_pos5=arm_b_pos5, return_bundle=True)
                    obs_g["head_scan"] = scan_res
                    ft_g = obs_g["fused_target"]
                    if not ft_g.get("visible") and scan_res["head_wide"].get("visible"):
                        xy_s = scan_res["head_wide"]["xyz_chassis_m"]
                        ex_s = float(xy_s[0]) - DOCK_GOAL_X
                        ey_s = float(xy_s[1]) - DOCK_GOAL_Y
                        ft_g = {
                            "visible": True, "primary_source": "head_rgb_ray",
                            "head_confirmed": True, "lwrist_confirmed": False,
                            "xyz_chassis_m": xy_s,
                            "dock_error_m": [round(ex_s, 4), round(ey_s, 4)],
                            "dock_dist_m": round(math.hypot(ex_s, ey_s), 4),
                            "in_grasp_sweet_spot": False,
                        }
                        obs_g["fused_target"] = ft_g
                    if ft_g.get("visible") and _is_consistent_with_expected(ft_g, expected_xy):
                        obs = obs_g
                        bundle = bundle_g
                        ft = ft_g

            if not ft.get("visible"):
                abort_reason = "target_lost_near_goal" if expected_xy is not None else "target_not_visible_in_room"
                last_obs = obs
                break

            # Keep head camera tracking target downward/sideways as robot approaches so item never drops off bottom edge
            hw_det = obs.get("head_wide") or {}
            if hw_det.get("visible") and (hw_det["uv"][1] > 360 or hw_det["uv"][1] < 105 or abs(hw_det["uv"][0] - 320.0) > 175):
                trk_pan = max(1780, min(2340, int(round(gim_pan + (hw_det["uv"][0] - 320.0) * 0.70))))
                trk_tilt = max(2075, min(2400, int(round(gim_tilt - (hw_det["uv"][1] - 255.0) * 0.75))))
                if abs(trk_pan - gim_pan) >= 18 or abs(trk_tilt - gim_tilt) >= 18:
                    r_trk = sess.call({"op": "set_gimbal_pose", "pan": trk_pan, "tilt": trk_tilt, "release": True})
                    gim_pan, gim_tilt = r_trk["gimbal"]

            last_obs = obs
            last_bundle = bundle
            expected_xy = [float(ft["xyz_chassis_m"][0]), float(ft["xyz_chassis_m"][1])]
            ex, ey = ft["dock_error_m"]
            dist_err = ft["dock_dist_m"]

            if ft["xyz_chassis_m"][0] <= 0.46 and abs(arm_pos5[3] - OBS_A[3]) > 40:
                r_obs = sess.call({"op": "set_arm_pose", "pose5": OBS_A})
                arm_pos5 = r_obs["arm_pos5"]
                obs_near, bundle_near = observe_multicam(arm_pos5, gim_pan, gim_tilt, arm_b_pos5=arm_b_pos5, return_bundle=True)
                if obs_near["rwrist_3d"].get("visible"):
                    obs = obs_near
                    bundle = bundle_near
                    ft = obs["fused_target"]
                    last_obs = obs
                    last_bundle = bundle
                    ex, ey = ft["dock_error_m"]
                    dist_err = ft["dock_dist_m"]

            if ft.get("in_grasp_sweet_spot") and ft.get("primary_source") == "rwrist_rgbd_3d":
                docked = True
                steps_log.append({"iter": it, "action": "dock_locked", "target": ft})
                break

            clr = obs["front_clearance"]
            if ex > 0.035 and not clr.get("clear", True):
                abort_reason = f"front_obstacle_at_{clr.get('nearest_obstacle_x_m')}m"
                steps_log.append({"iter": it, "action": "obstacle_stop", "clearance": clr, "target": ft})
                break

            if abs(arm_pos5[3] - OBS_A[3]) > 40 and ft["xyz_chassis_m"][0] <= 0.50:
                arm_pos5 = sess.call({"op": "set_arm_pose", "pose5": OBS_A})["arm_pos5"]

            if ft["xyz_chassis_m"][0] > 0.78 and abs(math.atan2(ey, max(0.25, ex))) > math.radians(17.0):
                yaw_err = math.atan2(ey, max(0.25, ex))
                dyaw_cmd = max(-0.32, min(0.32, yaw_err * 0.85))
                drv = sess.call({"op": "drive_step", "dx_m": 0.0, "dy_m": 0.0, "dyaw_rad": dyaw_cmd})
            else:
                gain = 0.85 if dist_err > 0.12 else 0.92
                max_step = 0.55 if dist_err > 0.85 else 0.22
                step_len = min(max_step, dist_err * gain)
                dx_cmd = step_len * (ex / max(dist_err, 1e-6))
                dy_cmd = step_len * (ey / max(dist_err, 1e-6))
                drv = sess.call({"op": "drive_step", "dx_m": dx_cmd, "dy_m": dy_cmd, "dyaw_rad": 0.0})

            if drv.get("aborted"):
                abort_reason = str(drv["aborted"])
                steps_log.append({"iter": it, "action": "drive_aborted", "drive": drv, "target": ft})
                break

            steps_log.append({"iter": it, "target": ft, "drive": drv})
            if drv.get("odom"):
                expected_xy[0] -= float(drv["odom"][0])
                expected_xy[1] -= float(drv["odom"][1])

        if not docked and abort_reason is None:
            arm_pos5 = sess.call({"op": "set_arm_pose", "pose5": OBS_A})["arm_pos5"]
            obs_end, bundle_end = observe_multicam(arm_pos5, gim_pan, gim_tilt, arm_b_pos5=arm_b_pos5, return_bundle=True)
            last_obs = obs_end
            last_bundle = bundle_end
            ft_end = obs_end["fused_target"]
            if ft_end.get("in_grasp_sweet_spot") and ft_end.get("primary_source") == "rwrist_rgbd_3d":
                docked = True
            else:
                abort_reason = "max_dock_iters_exceeded"

        if docked and not dock_only:
            # Stage C: Instant (<0.25s) in-session grasp handoff — zero SSH/subprocess wait!
            grasp_json = execute_grasp_on_live_session(sess, dock_bundle=last_bundle)
            shut = {"stopped": True, "in_session_grasp_handoff": True}
        else:
            shut = sess.call({"op": "shutdown", "park_obs_a": True})
    finally:
        sess.close()

    snaps_docked = save_3cam_snapshots("dock-end", raw_bundle=last_bundle)[0] if (dock_only and last_bundle is not None) else {}
    dock_res = {
        "docked": docked,
        "abort_reason": abort_reason,
        "steps": steps_log,
        "final_observation": last_obs,
        "shutdown": shut,
        "snapshots": {"dock_start": snaps_start, "dock_end": snaps_docked},
    }
    return dock_res, grasp_json


def write_studio_episode_feedback(payload):
    EPISODES_DIR.mkdir(parents=True, exist_ok=True)
    stamp = time.strftime("%Y%m%d-%H%M%S")
    ep_id = f"ep-{stamp}"
    fb = {
        "contract_version": "1.0.0",
        "episode_id": ep_id,
        "timestamp": time.strftime("%Y-%m-%dT%H:%M:%S+08:00"),
        **payload,
    }
    p = EPISODES_DIR / f"{ep_id}-feedback.json"
    p.write_text(json.dumps(fb, ensure_ascii=False, indent=2), encoding="utf-8")
    return str(p)


def cmd_run(args, dock_only=False):
    if not args.area_clear_confirmed and not args.dry_run:
        emit_and_exit({"success": False, "result": "refused", "output": "pass --area-clear-confirmed"}, 3)

    with open_paramiko() as cl:
        if getattr(args, "clear_stop", False):
            run_remote_py(cl, 'import os\nif os.path.exists("/tmp/dora_stop"): os.remove("/tmp/dora_stop")\nprint("ok")', timeout=8)
        hw = read_hardware_status(cl)
        if not hw["all_pass"]:
            emit_and_exit({"success": False, "result": "preflight_blocked", "hardware": hw}, 1)

        if args.dry_run:
            arm_pos5 = [hw["arm_a"][f"j{i}"]["pos"] for i in range(1, 6)]
            obs = observe_multicam(arm_pos5, hw["gimbal"]["g10"]["pos"], hw["gimbal"]["g11"]["pos"], arm_b_pos5=hw.get("arm_b_pos5"), tag="dry-run")
            emit_and_exit({
                "success": True,
                "result": "dry_run",
                "hardware": hw,
                "perception": obs,
                "dock_goal_chassis_m": [DOCK_GOAL_X, DOCK_GOAL_Y],
            })

        dock_res, grasp_json = execute_visual_docking_and_optional_grasp(
            cl, max_iters=args.max_dock_iters, dock_only=dock_only
        )

    if not dock_res["docked"]:
        fb_path = write_studio_episode_feedback({
            "mode": "dock_only" if dock_only else "mobile_grasp",
            "success": False,
            "failure_reason": dock_res["abort_reason"] or "dock_failed",
            "docking": dock_res,
            "grasp_outcome": None,
        })
        emit_and_exit({
            "success": False,
            "result": dock_res["abort_reason"] or "dock_failed",
            "docking": dock_res,
            "episode_feedback_json": fb_path,
        }, 1)

    if dock_only:
        fb_path = write_studio_episode_feedback({
            "mode": "dock_only",
            "success": True,
            "failure_reason": None,
            "docking": dock_res,
            "grasp_outcome": None,
        })
        emit_and_exit({
            "success": True,
            "result": "docked_in_sweet_spot",
            "docking": dock_res,
            "episode_feedback_json": fb_path,
        }, 0)

    grasp_ok = bool(grasp_json and grasp_json.get("success"))
    fb_path = write_studio_episode_feedback({
        "mode": "mobile_grasp",
        "success": grasp_ok,
        "failure_reason": None if grasp_ok else (grasp_json or {}).get("result", "grasp_failed"),
        "docking": dock_res,
        "grasp_outcome": grasp_json,
    })
    emit_and_exit({
        "success": grasp_ok,
        "result": "docked_and_grasped" if grasp_ok else f"docked_but_{(grasp_json or {}).get('result', 'grasp_failed')}",
        "docking": dock_res,
        "grasp": grasp_json,
        "episode_feedback_json": fb_path,
    }, 0 if grasp_ok else 1)


def cmd_timed(args):
    d_code = str(args.dir).upper()
    ms = max(100, min(10000, int(args.ms)))
    spd = max(0.03, min(0.10, float(args.speed)))
    vx, vy = {"F": (spd, 0.0), "B": (-spd, 0.0), "L": (0.0, spd), "R": (0.0, -spd)}[d_code]
    dur_s = ms / 1000.0
    dx = vx * dur_s
    dy = vy * dur_s
    with open_paramiko() as cl:
        hw = read_hardware_status(cl)
        if not hw["all_pass"]:
            emit_and_exit({"success": False, "result": "preflight_blocked", "hardware": hw}, 1)
        sess = PersistentMobileSession(cl)
        try:
            drv = sess.call({"op": "drive_step", "dx_m": dx, "dy_m": dy, "dyaw_rad": 0.0})
            sess.call({"op": "shutdown", "park_obs_a": False})
        finally:
            sess.close()
    emit_and_exit({
        "success": not bool(drv.get("aborted")),
        "result": "timed_drive_done" if not drv.get("aborted") else str(drv.get("aborted")),
        "dir": d_code,
        "ms": ms,
        "drive": drv,
    })


def cmd_rotate(args):
    deg = float(args.deg)
    deg = max(-720.0, min(720.0, deg))
    dyaw = math.radians(deg)
    with open_paramiko() as cl:
        hw = read_hardware_status(cl)
        if not hw["all_pass"]:
            emit_and_exit({"success": False, "result": "preflight_blocked", "hardware": hw}, 1)
        sess = PersistentMobileSession(cl)
        try:
            drv = sess.call({"op": "drive_step", "dx_m": 0.0, "dy_m": 0.0, "dyaw_rad": dyaw})
            sess.call({"op": "shutdown", "park_obs_a": False})
        finally:
            sess.close()
    emit_and_exit({
        "success": not bool(drv.get("aborted")),
        "result": "rotate_done" if not drv.get("aborted") else str(drv.get("aborted")),
        "deg": deg,
        "drive": drv,
    })


def main():
    ap = argparse.ArgumentParser()
    sub = ap.add_subparsers(dest="cmd", required=True)
    sub.add_parser("stop")
    st = sub.add_parser("status")
    st.add_argument("--clear-stop", action="store_true")
    st.add_argument("--no-head-scan", action="store_true")
    tm = sub.add_parser("timed")
    tm.add_argument("--dir", required=True, choices=["F", "B", "L", "R"])
    tm.add_argument("--ms", type=int, required=True)
    tm.add_argument("--speed", type=float, default=0.065)
    rt = sub.add_parser("rotate")
    rt.add_argument("--deg", type=float, required=True)
    dk = sub.add_parser("dock")
    dk.add_argument("--area-clear-confirmed", action="store_true")
    dk.add_argument("--dry-run", action="store_true")
    dk.add_argument("--clear-stop", action="store_true")
    dk.add_argument("--max-dock-iters", type=int, default=14)
    rn = sub.add_parser("run")
    rn.add_argument("--area-clear-confirmed", action="store_true")
    rn.add_argument("--dry-run", action="store_true")
    rn.add_argument("--clear-stop", action="store_true")
    rn.add_argument("--max-dock-iters", type=int, default=14)
    a = ap.parse_args()
    if a.cmd == "stop":
        cmd_stop(a)
    elif a.cmd == "status":
        cmd_status(a)
    elif a.cmd == "timed":
        cmd_timed(a)
    elif a.cmd == "rotate":
        cmd_rotate(a)
    elif a.cmd == "dock":
        cmd_run(a, dock_only=True)
    elif a.cmd == "run":
        cmd_run(a, dock_only=False)


if __name__ == "__main__":
    try:
        main()
    except SystemExit:
        raise
    except Exception as exc:  # noqa: BLE001
        emit_and_exit({"success": False, "output": f"{type(exc).__name__}: {exc}"}, 1)
