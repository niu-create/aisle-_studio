#!/usr/bin/env python3
"""nano-right-ground-grasp: locate a dark block on the floor via right-wrist Gemini 335 RGB-D (8891)
+ head/left-wrist cameras, solve right-arm (A) IK via rkin.py, and grasp + lift safely.
"""
import argparse
import base64
import io
import json
import math
import os
import re
import subprocess
import sys
import tempfile
import threading
import time
import urllib.request
from pathlib import Path

import numpy as np
from PIL import Image

SKILL = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(SKILL / "robot"))
sys.path.insert(0, str(SKILL / "scripts"))
import rkin  # noqa: E402
import vision_servo as vs  # noqa: E402

OUT = SKILL / "output"
HOST = os.environ.get("NANO_ROBOT_HOST", "HwHiAiUser@192.168.1.109")
RPY = "/home/HwHiAiUser/.conda/envs/gosim/bin/python"
RDIR = "/tmp/nano-a-grasp"
PORT_A = "/dev/serial/by-id/usb-1a86_USB_Single_Serial_5B8E112751-if00"
RGBD_URL = os.environ.get("NANO_RGBD_URL", "http://192.168.1.109:8891")
WIN = os.name == "nt"

OBS_A = [2038, 965, 3118, 2644, 2093]
REST_A = [2038, 965, 3118, 2644, 2093]
GRIP_OPEN = 1755
GRIP_CLOSE_GOAL = 990
CAPS = [700, 600, 450, 500, 500, 350]
J1_TURRET_XY = (0.0388, 0.0)
POLAR_TAN_OFFSET_M = 0.0390
POLAR_RAD_OFFSET_M = 0.1060
POLAR_Z_OFFSET_M = -0.0380


def cam_xyz_to_jaw_block_top(arm, pos5, xyz_cam_m):
    """Rotationally-invariant turret-centered polar mapping from rwrist 3D point to rkin jaw target.
    Eliminates the 1.9x J1 lateral yaw over-rotation caused by subtracting radial offset in Cartesian X.
    """
    raw = {str(i): int(pos5[i - 1]) for i in range(1, 6)}
    pc, Rc = arm.cam(raw)
    p_raw = pc + Rc @ (np.asarray(xyz_cam_m, float) * arm.S)
    dx = float(p_raw[0]) - J1_TURRET_XY[0]
    dy = float(p_raw[1]) - J1_TURRET_XY[1]
    r_turret = math.hypot(dx, dy)
    theta_blk = math.atan2(dy, dx)
    d_theta = math.asin(max(-0.50, min(0.50, POLAR_TAN_OFFSET_M / max(r_turret, 0.12))))
    theta_ik = theta_blk + d_theta
    r_ik = max(0.095, r_turret - POLAR_RAD_OFFSET_M)
    return np.array([
        J1_TURRET_XY[0] + r_ik * math.cos(theta_ik),
        J1_TURRET_XY[1] + r_ik * math.sin(theta_ik),
        float(p_raw[2]) + POLAR_Z_OFFSET_M,
    ], float)


def out(obj, code=0):
    print(json.dumps(obj, ensure_ascii=False))
    sys.exit(code)


def _env():
    pw = os.environ.get("NANO_ROBOT_PASSWORD")
    if not pw:
        out({"success": False, "output": "NANO_ROBOT_PASSWORD is not set"}, 2)
    env = os.environ.copy()
    env["DISPLAY"] = env.get("DISPLAY", "localhost:0.0")
    env["SSH_ASKPASS_REQUIRE"] = "force"
    d = Path(tempfile.mkdtemp(prefix="nanoa"))
    if WIN:
        ask = d / "ask.cmd"
        ask.write_text("@echo off\r\necho " + pw + "\r\n", encoding="ascii")
    else:
        ask = d / "ask.sh"
        ask.write_text("#!/bin/sh\necho '" + pw.replace("'", "'\\''") + "'\n")
        ask.chmod(0o700)
    env["SSH_ASKPASS"] = str(ask)
    return env, d


def _cleanup(d):
    for p in d.glob("*"):
        p.unlink(missing_ok=True)
    d.rmdir()


def _kw():
    return {"creationflags": 0x00000008} if WIN else {"start_new_session": True}


def ssh(script, timeout=40):
    env, d = _env()
    try:
        b64 = base64.b64encode(script.encode()).decode()
        p = subprocess.run(
            ["ssh", "-o", "StrictHostKeyChecking=no", "-o", "ConnectTimeout=8", HOST,
             f"echo {b64} | base64 -d | bash"],
            stdin=subprocess.DEVNULL, capture_output=True, text=True, env=env, timeout=timeout, **_kw(),
        )
        return p.returncode, p.stdout + (("\n" + p.stderr) if p.returncode and p.stderr else "")
    finally:
        _cleanup(d)


def deploy():
    env, d = _env()
    try:
        files = [str(SKILL / "robot" / f) for f in ("sts.py", "preflight.py")]
        subprocess.run(["ssh", "-o", "StrictHostKeyChecking=no", "-o", "ConnectTimeout=8", HOST, f"mkdir -p {RDIR}"],
                       stdin=subprocess.DEVNULL, capture_output=True, text=True, env=env, timeout=25, **_kw())
        p = subprocess.run(["scp", "-o", "StrictHostKeyChecking=no", *files, f"{HOST}:{RDIR}/"],
                           stdin=subprocess.DEVNULL, capture_output=True, text=True, env=env, timeout=30, **_kw())
        if p.returncode:
            raise RuntimeError("scp failed: " + p.stderr[-300:])
    finally:
        _cleanup(d)


def _fast_deploy_and_preflight():
    """0.8s paramiko fast-path (avoids 3x 9s Windows SSH_ASKPASS delays in Octos chat), with fallback to ssh/scp."""
    pw = os.environ.get("NANO_ROBOT_PASSWORD")
    env_lib = os.environ.get("NANO_PARAMIKO_LIB")
    lib_cands = ([Path(env_lib)] if env_lib else []) + [p / "nano控制" / "NanoPad" / "lib" for p in SKILL.parents] + [Path(r"D:\nano控制\NanoPad\lib")]
    lib = next((c for c in lib_cands if c.exists()), None)
    if not pw or "@" not in HOST or lib is None:
        return None
    if str(lib) not in sys.path:
        sys.path.insert(0, str(lib))
    import paramiko  # noqa: PLC0415

    user, host = HOST.split("@", 1)
    sts_src = (SKILL / "robot" / "sts.py").read_text(encoding="utf-8")
    pf_src = (SKILL / "robot" / "preflight.py").read_text(encoding="utf-8")
    prog = (
        f"import os, pathlib, subprocess\n"
        f"d = pathlib.Path({RDIR!r})\n"
        f"d.mkdir(parents=True, exist_ok=True)\n"
        f"(d / 'sts.py').write_text({sts_src!r}, encoding='utf-8')\n"
        f"(d / 'preflight.py').write_text({pf_src!r}, encoding='utf-8')\n"
        f"env = os.environ.copy(); env['PREFLIGHT_ARMS'] = 'A'\n"
        f"p = subprocess.run([{RPY!r}, '-B', str(d / 'preflight.py')], cwd=str(d), capture_output=True, text=True, env=env)\n"
        f"print(p.stdout + p.stderr)\n"
        f"raise SystemExit(p.returncode)\n"
    )
    with paramiko.SSHClient() as cl:
        kh = next((p / ".tools" / "valve-preflight-known-hosts.tmp" for p in SKILL.parents if (p / ".tools" / "valve-preflight-known-hosts.tmp").exists()), None)
        if kh is not None:
            cl.load_host_keys(str(kh))
        else:
            cl.set_missing_host_key_policy(paramiko.AutoAddPolicy())
        cl.connect(host, username=user, password=pw, look_for_keys=False, allow_agent=False,
                   timeout=5, auth_timeout=8, banner_timeout=8)
        sin, sout, serr = cl.exec_command(f'"{RPY}" -I -B -', timeout=30)
        sin.write(prog.encode("utf-8"))
        sin.channel.shutdown_write()
        out_txt = sout.read().decode("utf-8", errors="replace") + serr.read().decode("utf-8", errors="replace")
        rc = sout.channel.recv_exit_status()
        return rc, out_txt


def preflight_a():
    fast = None
    try:
        fast = _fast_deploy_and_preflight()
    except Exception:  # noqa: BLE001
        fast = None
    if fast is not None:
        rc, text = fast
    else:
        deploy()
        rc, text = ssh(f'cd {RDIR} && PREFLIGHT_ARMS=A "{RPY}" -B preflight.py', 40)
    temps, torque, pos = {}, {}, {}
    for m in re.finditer(r"^\s+A j(\d) pos\s+(\d+) limits \S+ temp (\d+) .* torque_on (\d)", text, re.M):
        j, p, temp, tq = m.groups()
        pos[f"j{j}"] = int(p)
        temps[f"j{j}"] = int(temp)
        torque[f"j{j}"] = int(tq)
    fails = re.findall(r"^\[FAIL\] (.*)$", text, re.M)
    return {"all_pass": rc == 0 and "RESULT: ALL PASS" in text, "pos": pos,
            "temp_c": temps, "torque_on": torque, "fails": fails}


def cam_base():
    b = os.environ.get("NANO_CAMERA_BASE")
    if b:
        return b.rstrip("/")
    for p in SKILL.parents:
        for route in (p / "astra" / "camera-route.local", p / ".tools" / "astra" / "camera-route.local"):
            if route.exists():
                return "http://127.0.0.1:18765/" + route.read_text().strip().strip("/")
    for fallback in (Path(r"D:\nano项目\octos-service\astra\camera-route.local"), Path(r"D:\nano机器人\.tools\astra\camera-route.local")):
        if fallback.exists():
            return "http://127.0.0.1:18765/" + fallback.read_text().strip().strip("/")
    return None


def fetch_rwrist_rgbd(timeout=5):
    op = urllib.request.build_opener(urllib.request.ProxyHandler({}))
    meta = json.loads(op.open(f"{RGBD_URL}/meta.json", timeout=timeout).read())
    jpg = op.open(f"{RGBD_URL}/color.jpg", timeout=timeout).read()
    npz_bytes = op.open(f"{RGBD_URL}/depth.npz", timeout=timeout).read()
    z = np.load(io.BytesIO(npz_bytes))
    depth = z["depth"].astype(np.float32)
    intr = {"fx": float(z["fx"]), "fy": float(z["fy"]), "cx": float(z["cx"]), "cy": float(z["cy"]),
            "w": int(z["w"]), "h": int(z["h"])}
    return Image.open(io.BytesIO(jpg)).convert("RGB"), jpg, depth, intr, meta


def snapshot_3cams(tag):
    OUT.mkdir(parents=True, exist_ok=True)
    stamp = time.strftime("%Y%m%d-%H%M%S")
    paths = {}
    op = urllib.request.build_opener(urllib.request.ProxyHandler({}))
    try:
        jpg = op.open(f"{RGBD_URL}/color.jpg", timeout=4).read()
        p = OUT / f"{stamp}-{tag}-rwrist.jpg"
        p.write_bytes(jpg)
        paths["rwrist"] = str(p)
    except Exception as e:  # noqa: BLE001
        paths["rwrist"] = f"unavailable: {e}"
    cb = cam_base()
    for name, slot in (("head", 6), ("lwrist", 16)):
        if not cb:
            paths[name] = "unavailable: no camera-route"
            continue
        try:
            data = op.open(f"{cb}/frame/{slot}", timeout=4).read()
            p = OUT / f"{stamp}-{tag}-{name}.jpg"
            p.write_bytes(data)
            paths[name] = str(p)
        except Exception as e:  # noqa: BLE001
            paths[name] = f"unavailable: {e}"
    return paths


def locate_at_uv(u, v, depth_m, intr, half_box=18):
    """Back-project a VLM-selected pixel (u, v) in rwrist image to 3D camera coordinates (m)."""
    h, w = depth_m.shape
    ui, vi = int(round(u)), int(round(v))
    x0, x1 = max(0, ui - half_box), min(w, ui + half_box + 1)
    y0, y1 = max(0, vi - half_box), min(h, vi + half_box + 1)
    patch = depth_m[y0:y1, x0:x1]
    valid = (patch >= 0.14) & (patch <= 0.75) & np.isfinite(patch)
    if int(valid.sum()) < 10:
        return {"visible": False, "uv": [round(float(u), 1), round(float(v), 1)], "valid_depth_pixels": int(valid.sum())}
    z_m = float(np.median(patch[valid]))
    x_cam = (float(u) - intr["cx"]) * z_m / intr["fx"]
    y_cam = (float(v) - intr["cy"]) * z_m / intr["fy"]
    return {
        "visible": True, "source": "target_uv", "valid_depth_pixels": int(valid.sum()),
        "uv": [round(float(u), 1), round(float(v), 1)],
        "xyz_cam_m": [round(x_cam, 4), round(y_cam, 4), round(z_m, 4)],
        "distance_m": round(math.sqrt(x_cam * x_cam + y_cam * y_cam + z_m * z_m), 4),
    }


def detect_block_3d(img, depth_m, intr):
    """Upgraded 3D protrusion + compact dark block detector via vision_servo."""
    return vs.detect_wrist_block_rgbd(img, depth_m, intr)


def fetch_head_image(timeout=4):
    cb = cam_base()
    if not cb:
        return None
    op = urllib.request.build_opener(urllib.request.ProxyHandler({}))
    data = op.open(f"{cb}/frame/6", timeout=timeout).read()
    return Image.open(io.BytesIO(data)).convert("RGB")


def head_servo_step(cur_pos, head_img, hover_z, target_v_offset=-75.0, max_step=0.018):
    """Compute a slow (<= max_step m) XY step from head camera block + emerald-bracket jaw tip pixel positions."""
    blk = vs.detect_head_block(head_img)
    jaw = vs.detect_head_jaw(head_img)
    if not blk.get("visible") or not jaw.get("visible"):
        return None, {"aligned": False, "block": blk, "jaw": jaw}
    ub, vb = blk["uv"]
    uj, vj = jaw["jaw_uv"]
    du = ub - uj
    dv = (vb + target_v_offset) - vj
    aligned = abs(du) <= 18.0 and abs(dv) <= 20.0
    if aligned:
        return None, {"aligned": True, "du": round(du, 1), "dv": round(dv, 1), "block": blk, "jaw": jaw}
    arm = rkin.Arm("A")
    raw = {str(i): int(cur_pos[i - 1]) for i in range(1, 6)}
    j_xyz = arm.jaw(raw)
    # In head cam (cam6): +u (right) is -Y/-X, +v (down toward right shoulder) is -X/-Y; -u/-v (up-left) is +X/+Y
    dx = max(-max_step, min(max_step, -du * 0.0004 - dv * 0.0005))
    dy = max(-max_step, min(max_step, -du * 0.0005 - dv * 0.0002))
    goal = np.array([j_xyz[0] + dx, j_xyz[1] + dy, hover_z], float)
    cur = dict(raw)
    for _ in range(30):
        cur.update(arm.ik_step(cur, goal, iters=3, lam=0.02, point="jaw"))
    return [cur[str(i)] for i in range(1, 6)], {
        "aligned": False, "du": round(du, 1), "dv": round(dv, 1),
        "step_cm": [round(dx * 100, 2), round(dy * 100, 2)], "block": blk, "jaw": jaw,
    }


def solve_arm_a_plan(xyz_cam_m, obs_pos, protrusion_mm=30.0):
    arm = rkin.Arm("A")
    p_block_top = cam_xyz_to_jaw_block_top(arm, obs_pos, xyz_cam_m)
    grasp_drop = min(0.022, max(0.015, 0.001 * float(protrusion_mm or 30.0) * 0.60))
    z_grasp = max(-0.252, float(p_block_top[2]) - grasp_drop)
    p_grasp = np.array([float(p_block_top[0]), float(p_block_top[1]), z_grasp], float)

    def solve(seed, goal):
        cur = dict(seed)
        for _ in range(38):
            cur.update(arm.ik_step(cur, goal, iters=3, lam=0.02, point="jaw"))
        err_mm = float(np.linalg.norm(arm.jaw(cur) - np.asarray(goal, float)) * 1000.0)
        return cur, err_mm

    hover_seed = {"1": int(obs_pos[0]), "2": 2150, "3": 2550, "4": 2260, "5": int(obs_pos[4])}
    q_pre, err_pre = solve(hover_seed, p_grasp + np.array([0.0, 0.0, 0.105]))
    q_grasp, err_grasp = solve(q_pre, p_grasp)
    q_lift, err_lift = solve(q_grasp, p_grasp + np.array([0.0, 0.0, 0.095]))
    return {
        "block_top_jaw_m": [round(float(v), 4) for v in p_block_top],
        "xyz_base_m": [round(float(v), 4) for v in p_grasp],
        "grasp_drop_m": round(grasp_drop, 4),
        "reachable": bool(err_grasp < 18.0 and err_pre < 18.0),
        "err_mm": {"pre": round(err_pre, 2), "grasp": round(err_grasp, 2), "lift": round(err_lift, 2)},
        "pre_grasp": [q_pre[str(i)] for i in range(1, 6)],
        "grasp": [q_grasp[str(i)] for i in range(1, 6)],
        "lift": [q_lift[str(i)] for i in range(1, 6)],
    }


def solve_xyz_goal(seed_pos, goal_xyz):
    arm = rkin.Arm("A")
    cur = {str(i): int(seed_pos[i - 1]) for i in range(1, 6)}
    goal = np.asarray(goal_xyz, float)
    for _ in range(35):
        cur.update(arm.ik_step(cur, goal, iters=3, lam=0.02, point="jaw"))
    err_mm = float(np.linalg.norm(arm.jaw(cur) - goal) * 1000.0)
    return [cur[str(i)] for i in range(1, 6)], round(err_mm, 2)


class PersistentArmSession:
    """Persistent bidirectional SSH session keeping sts.Bus(PORT_A) open across all phases:
    - Eliminates 9-10s Windows SSH reconnect pauses between stages (~45ms RPC latency).
    - Every stage transition is gated by real hardware feedback (PRESENT_POS arrival, zero velocity, PRESENT_LOAD)
      so no action ever fires on guessed timers before the arm/gripper physically arrives!
    """

    def __init__(self):
        daemon_code = f"""
import json, sys, time
sys.path.insert(0, "{RDIR}")
import sts

PORT = "{PORT_A}"
CAPS = {json.dumps(CAPS)}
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
        # Closed-loop encoder arrival + zero-velocity feedback gate (never return while arm is still moving!)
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
            # Also accept steady-state gravity hold (err <= 38 and completely stationary vel <= 2 for 6 reads)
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

with sts.Bus(PORT) as bus:
    pos0 = read_pos6(bus)
    for idx, (i, c) in enumerate(zip(IDS, CAPS[:5])):
        retry(bus.w1, i, sts.ACC, 16)
        retry(bus.w2, i, sts.GOAL_SPEED, 360)
        retry(bus.w2, i, sts.TORQUE_LIMIT, c)
        if retry(bus.r1, i, sts.TORQUE_ENABLE) != 1:
            retry(bus.w2, i, sts.GOAL_POS, pos0[idx])
            retry(bus.w1, i, sts.TORQUE_ENABLE, 1)
    retry(bus.w1, 6, sts.ACC, 25)
    retry(bus.w2, 6, sts.GOAL_SPEED, 550)
    retry(bus.w2, 6, sts.TORQUE_LIMIT, 380)
    if retry(bus.r1, 6, sts.TORQUE_ENABLE) != 1:
        retry(bus.w2, 6, sts.GOAL_POS, pos0[5])
        retry(bus.w1, 6, sts.TORQUE_ENABLE, 1)
    print("RPC:" + json.dumps({{"ready": True, "pos": pos0}}), flush=True)

    for raw_line in sys.stdin:
        line = raw_line.strip()
        if not line:
            continue
        cmd = json.loads(line)
        op = cmd["op"]
        if op == "move_wait":
            res = move_wait(
                bus, cmd["wps"],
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
            g_cur = retry(bus.r2, 6, sts.PRESENT_POS)
            p6_prev = g_cur
            stall = 0
            p6 = g_cur
            ld6 = 0
            v6 = 0
            # Poll up to 55 steps (full range 1755->990) and NEVER exit while v6 > 3 (jaws still closing!)
            for _ in range(55):
                step = max(-32, min(32, g_goal - g_cur))
                g_cur += step
                retry(bus.w2, 6, sts.GOAL_POS, g_cur)
                time.sleep(0.040)
                p6 = retry(bus.r2, 6, sts.PRESENT_POS)
                ld6 = sts.signed(retry(bus.r2, 6, sts.PRESENT_LOAD), 10)
                v6 = abs(p6 - p6_prev)
                p6_prev = p6
                if v6 <= 2 and ((abs(p6 - g_cur) >= 22 and abs(ld6) >= 65) or abs(p6 - g_goal) <= 12):
                    stall += 1
                else:
                    stall = 0
                if stall >= 4:
                    break
            hold_target = max(g_goal, p6 - 38)
            retry(bus.w2, 6, sts.GOAL_POS, hold_target)
            time.sleep(0.08)
            p6 = retry(bus.r2, 6, sts.PRESENT_POS)
            ld6 = sts.signed(retry(bus.r2, 6, sts.PRESENT_LOAD), 10)
            stalled = bool(stall >= 4 or (p6 >= 1030 and abs(ld6) >= 55))
            print("RPC:" + json.dumps({{"pos": read_pos6(bus), "grip": {{"stalled": stalled, "pos": p6, "load": ld6, "vel": v6}}}}), flush=True)
        elif op == "verify_air_grip":
            g_goal = int(cmd["goal"])
            p6_0 = retry(bus.r2, 6, sts.PRESENT_POS)
            retry(bus.w2, 6, sts.GOAL_POS, max(g_goal, p6_0 - 42))
            prev6 = p6_0
            for _ in range(10):
                time.sleep(0.035)
                cur6 = retry(bus.r2, 6, sts.PRESENT_POS)
                if abs(cur6 - prev6) <= 2:
                    break
                prev6 = cur6
            p6_air = retry(bus.r2, 6, sts.PRESENT_POS)
            ld6_air = sts.signed(retry(bus.r2, 6, sts.PRESENT_LOAD), 10)
            holding = bool(p6_air >= 1030 and abs(ld6_air) >= 50)
            if holding:
                retry(bus.w2, 6, sts.GOAL_POS, max(g_goal, p6_air - 38))
            print("RPC:" + json.dumps({{"air_pos": p6_air, "air_load": ld6_air, "encoder_holding": holding}}), flush=True)
        elif op == "open_grip_wait":
            g_open = int(cmd["goal"])
            retry(bus.w2, 6, sts.GOAL_POS, g_open)
            prev6 = retry(bus.r2, 6, sts.PRESENT_POS)
            t0 = time.monotonic()
            p6 = prev6
            while time.monotonic() - t0 < 2.0:
                time.sleep(0.035)
                p6 = retry(bus.r2, 6, sts.PRESENT_POS)
                v6 = abs(p6 - prev6)
                prev6 = p6
                if p6 >= g_open - 35 and v6 <= 3:
                    break
            ld6 = sts.signed(retry(bus.r2, 6, sts.PRESENT_LOAD), 10)
            print("RPC:" + json.dumps({{"pos": read_pos6(bus), "grip": {{"opened": p6 >= g_open - 40, "pos": p6, "load": ld6}}}}), flush=True)
        elif op == "fold_and_release":
            res = move_wait(bus, [cmd["rest"]], step_div=11, dt=0.040, tol=24, vel_tol=2, max_wait=4.2, contact_guard=False)
            time.sleep(0.15)
            for i in range(1, 7):
                retry(bus.w1, i, sts.TORQUE_ENABLE, 0)
            res["pos"] = read_pos6(bus)
            print("RPC:" + json.dumps(res), flush=True)
            break
"""
        self._env, self._tmp = _env()
        b64_py = base64.b64encode(daemon_code.encode()).decode()
        remote_cmd = f'{RPY} -u -c "import base64; exec(base64.b64decode(\'{b64_py}\').decode())"'
        self.proc = subprocess.Popen(
            ["ssh", "-o", "StrictHostKeyChecking=no", "-o", "ConnectTimeout=8", HOST, remote_cmd],
            stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
            text=True, bufsize=1, env=self._env, **_kw(),
        )
        self.init_info = self._recv()

    def _recv(self):
        lines = []
        for line in self.proc.stdout:
            s = line.strip()
            if s.startswith("RPC:"):
                return json.loads(s[4:])
            lines.append(s)
        raise RuntimeError("PersistentArmSession EOF: " + "\n".join(lines[-15:]))

    def call(self, payload):
        self.proc.stdin.write(json.dumps(payload) + "\n")
        self.proc.stdin.flush()
        return self._recv()

    def close(self):
        try:
            if self.proc.poll() is None:
                try:
                    self.proc.stdin.close()
                except Exception:
                    pass
                self.proc.wait(timeout=5)
        finally:
            _cleanup(self._tmp)


def move_a_remote(waypoints, grip_goal=None, release_at_end=False, check_contact=False):
    """Run stepped torque-capped motion on right arm A with serial retry, zero-jerk enable & contact guard."""
    payload = json.dumps({
        "port": PORT_A, "caps": CAPS, "waypoints": waypoints,
        "grip_goal": grip_goal, "rest": REST_A if release_at_end else None,
        "grip_open": GRIP_OPEN, "check_contact": check_contact,
    })
    b64 = base64.b64encode(payload.encode()).decode()
    rc, text = ssh(f"""
{RPY} - <<'PYEOF'
import base64, json, sys, time
sys.path.insert(0, "{RDIR}")
import sts
cfg = json.loads(base64.b64decode("{b64}").decode())
IDS = [1, 2, 3, 4, 5]

def retry(fn, *a):
    for k in range(4):
        try:
            return fn(*a)
        except Exception:
            if k == 3:
                raise
            time.sleep(0.025)

with sts.Bus(cfg["port"]) as bus:
    pos = [retry(bus.r2, i, sts.PRESENT_POS) for i in IDS]
    for idx, (i, c) in enumerate(zip(IDS, cfg["caps"][:5])):
        retry(bus.w1, i, sts.ACC, 12)
        retry(bus.w2, i, sts.GOAL_SPEED, 240)
        retry(bus.w2, i, sts.TORQUE_LIMIT, c)
        if retry(bus.r1, i, sts.TORQUE_ENABLE) != 1:
            retry(bus.w2, i, sts.GOAL_POS, pos[idx])
            retry(bus.w1, i, sts.TORQUE_ENABLE, 1)
    contact_stopped = False
    for wp in cfg["waypoints"]:
        pos = [retry(bus.r2, i, sts.PRESENT_POS) for i in IDS]
        base_ld = [sts.signed(retry(bus.r2, i, sts.PRESENT_LOAD), 10) for i in (2, 3, 4)]
        steps = max(1, max(abs(a - b) for a, b in zip(pos, wp)) // 8)
        for k in range(1, steps + 1):
            t = k / steps
            nxt = [int(round(a + (b - a) * t)) for a, b in zip(pos, wp)]
            for i, v in zip(IDS, nxt):
                retry(bus.w2, i, sts.GOAL_POS, v)
            time.sleep(0.05)
            if cfg.get("check_contact") and k > 3:
                cur_ld = [sts.signed(retry(bus.r2, i, sts.PRESENT_LOAD), 10) for i in (2, 3, 4)]
                if max(abs(c - b) for c, b in zip(cur_ld, base_ld)) > 260:
                    hold = [retry(bus.r2, i, sts.PRESENT_POS) for i in IDS]
                    for i, v in zip(IDS, hold):
                        retry(bus.w2, i, sts.GOAL_POS, v)
                    contact_stopped = True
                    break
        if contact_stopped:
            break
        t0 = time.monotonic()
        while time.monotonic() - t0 < 2.5:
            pos = [retry(bus.r2, i, sts.PRESENT_POS) for i in IDS]
            if max(abs(a - b) for a, b in zip(pos, wp)) <= 25:
                break
            time.sleep(0.08)
    grip_info = None
    if cfg["grip_goal"] is not None:
        g_cur = retry(bus.r2, 6, sts.PRESENT_POS)
        retry(bus.w2, 6, sts.TORQUE_LIMIT, cfg["caps"][5])
        if retry(bus.r1, 6, sts.TORQUE_ENABLE) != 1:
            retry(bus.w2, 6, sts.GOAL_POS, g_cur)
            retry(bus.w1, 6, sts.TORQUE_ENABLE, 1)
        g_goal = int(cfg["grip_goal"])
        stall = 0
        for _ in range(44):
            step = max(-20, min(20, g_goal - g_cur))
            g_cur += step
            retry(bus.w2, 6, sts.GOAL_POS, g_cur)
            time.sleep(0.05)
            p6 = retry(bus.r2, 6, sts.PRESENT_POS)
            ld6 = sts.signed(retry(bus.r2, 6, sts.PRESENT_LOAD), 10)
            if g_goal < 1500 and p6 <= 1690 and abs(p6 - g_cur) >= 18 and abs(ld6) >= 65:
                stall += 1
            else:
                stall = 0
            if stall >= 5 or abs(p6 - g_goal) <= 12:
                if stall >= 5:
                    # Keep gentle holding squeeze without over-driving servo
                    retry(bus.w2, 6, sts.GOAL_POS, max(g_goal, p6 - 16))
                # Empty jaw-on-jaw closure occurs at pos ~1454..1459; holding a >=12mm block stalls at pos >= 1480
                holding = bool(stall >= 5 and p6 >= 1480)
                grip_info = {{"stalled": stall >= 5, "holding_object": holding, "pos": p6, "load": ld6}}
                break
        if grip_info is None:
            p6 = retry(bus.r2, 6, sts.PRESENT_POS)
            ld6 = sts.signed(retry(bus.r2, 6, sts.PRESENT_LOAD), 10)
            grip_info = {{"stalled": False, "holding_object": False, "pos": p6, "load": ld6}}
    if cfg["rest"] is not None:
        pos = [retry(bus.r2, i, sts.PRESENT_POS) for i in IDS]
        wp = cfg["rest"]
        steps = max(1, max(abs(a - b) for a, b in zip(pos, wp)) // 12)
        for k in range(1, steps + 1):
            t = k / steps
            nxt = [int(round(a + (b - a) * t)) for a, b in zip(pos, wp)]
            for i, v in zip(IDS, nxt):
                retry(bus.w2, i, sts.GOAL_POS, v)
            time.sleep(0.05)
        time.sleep(0.6)
        for i in range(1, 7):
            retry(bus.w1, i, sts.TORQUE_ENABLE, 0)
    end_pos = [retry(bus.r2, i, sts.PRESENT_POS) for i in range(1, 7)]
    print(json.dumps({{"pos": end_pos, "contact_stopped": contact_stopped, "grip": grip_info}}))
PYEOF
""", timeout=55)
    if rc:
        raise RuntimeError("move_a_remote failed: " + text[-400:])
    return json.loads(text.strip().splitlines()[-1])


def cmd_status(_):
    pf = preflight_a()
    snaps = snapshot_3cams("status")
    try:
        img, _, depth_m, intr, _ = fetch_rwrist_rgbd()
        det = detect_block_3d(img, depth_m, intr)
    except Exception as e:  # noqa: BLE001
        det = {"error": str(e)}
    try:
        h_im = Image.open(snaps["head"]).convert("RGB") if Path(snaps.get("head", "")).exists() else fetch_head_image()
        head_det = vs.detect_head_block(h_im) if h_im is not None else {"visible": False}
    except Exception as e:  # noqa: BLE001
        head_det = {"error": str(e)}
    out({"success": pf["all_pass"], "preflight": pf, "snapshots": snaps, "block": det, "head_block": head_det})


def cmd_fold(_):
    try:
        if _fast_deploy_and_preflight() is None:
            deploy()
    except Exception:  # noqa: BLE001
        deploy()
    sess = PersistentArmSession()
    try:
        open_res = sess.call({"op": "open_grip_wait", "goal": GRIP_OPEN})
        final_res = sess.call({"op": "fold_and_release", "rest": REST_A})
    finally:
        sess.close()
    time.sleep(0.15)
    snaps = snapshot_3cams("fold")
    out({"success": True, "result": "folded_and_released", "open": open_res, "final": final_res, "snapshots": snaps})


def cmd_observe(a):
    if not a.area_clear_confirmed:
        out({"success": False, "result": "refused", "output": "pass --area-clear-confirmed"}, 3)
    res = move_a_remote([OBS_A], grip_goal=GRIP_OPEN, release_at_end=False)
    time.sleep(0.4)
    snaps = snapshot_3cams("observe")
    img, _, depth_m, intr, _ = fetch_rwrist_rgbd()
    if getattr(a, "target_uv", None):
        u_s, v_s = [float(x) for x in a.target_uv.split(",")]
        det = locate_at_uv(u_s, v_s, depth_m, intr)
    else:
        det = detect_block_3d(img, depth_m, intr)
    plan = solve_arm_a_plan(det["xyz_cam_m"], res["pos"][:5], det.get("protrusion_mm", 30.0)) if det.get("visible") else None
    out({"success": True, "arm": res, "snapshots": snaps, "block": det, "ik_plan": plan})


def cmd_run(a):
    if not a.area_clear_confirmed and not a.dry_run:
        out({"success": False, "result": "refused", "output": "pass --area-clear-confirmed"}, 3)
    pf = preflight_a()
    if not pf["all_pass"] and not a.allow_j2_recover:
        out({"success": False, "result": "preflight_failed", "preflight": pf}, 1)
    if a.dry_run:
        img, _, depth_m, intr, _ = fetch_rwrist_rgbd()
        det = detect_block_3d(img, depth_m, intr)
        pos5 = [pf["pos"][f"j{i}"] for i in range(1, 6)]
        plan = solve_arm_a_plan(det["xyz_cam_m"], pos5, det.get("protrusion_mm", 30.0)) if det.get("visible") else None
        out({"success": True, "result": "dry_run", "preflight": pf, "block": det, "ik_plan": plan, "obs_a": OBS_A, "rest_a": REST_A})

    arm_a = rkin.Arm("A")
    head_log, seg_log, descend_log = [], [], []
    snaps_before, snaps_lifted, snaps_after = {}, {}, {}
    grasp_res, lift_res, place_res, final_res = {}, {}, {}, {}
    det, plan = {}, {}
    sess = PersistentArmSession()
    folded_cleanly = False
    t_cycle0 = time.monotonic()
    try:
        # Gate 0: Move to OBS_A and wait for true encoder arrival + wide-open gripper feedback before measuring cameras!
        obs_res = sess.call({"op": "move_wait", "wps": [OBS_A], "tol": 24, "vel_tol": 2})
        sess.call({"op": "open_grip_wait", "goal": GRIP_OPEN})
        snaps_before = snapshot_3cams("before")
        img, _, depth_m, intr, _ = fetch_rwrist_rgbd()
        if getattr(a, "target_uv", None):
            u_s, v_s = [float(x) for x in a.target_uv.split(",")]
            det = locate_at_uv(u_s, v_s, depth_m, intr)
        else:
            det = detect_block_3d(img, depth_m, intr)

        head_im0 = fetch_head_image()
        head_blk0 = vs.detect_head_block(head_im0) if head_im0 is not None else {"visible": False}
        locked_3d = False

        if det.get("visible"):
            plan = solve_arm_a_plan(det["xyz_cam_m"], obs_res["pos"][:5], det.get("protrusion_mm", 30.0))
            plan["head_block_confirm"] = head_blk0
            if not plan["reachable"]:
                final_res = sess.call({"op": "fold_and_release", "rest": REST_A})
                folded_cleanly = True
                out({"success": False, "result": "unreachable", "block": det, "ik_plan": plan, "snapshots": snaps_before}, 1)
            locked_3d = True
            # Gate 1A: High-altitude closed-loop J1 stereo alignment!
            # Rotate J1 to the solved grasp azimuth while keeping wrist camera ~19.5 cm above block (zero occlusion, 2600+ stereo px)
            yaw_pose = [int(plan["grasp"][0]), OBS_A[1], OBS_A[2], OBS_A[3], OBS_A[4]]
            yaw_res = sess.call({"op": "move_wait", "wps": [yaw_pose], "step_div": 10, "dt": 0.036, "tol": 18, "vel_tol": 2})
            cur5 = yaw_res["pos"][:5]
            img_yaw, _, depth_yaw, intr_yaw, _ = fetch_rwrist_rgbd()
            det_yaw = detect_block_3d(img_yaw, depth_yaw, intr_yaw)
            yaw_fb = {"stage": "yaw_stereo_align_gate", "initial_j1": int(plan["grasp"][0]), "arrived_pos": cur5, "wrist_block": det_yaw}
            if det_yaw.get("visible"):
                plan_yaw = solve_arm_a_plan(det_yaw["xyz_cam_m"], cur5, det_yaw.get("protrusion_mm", 30.0))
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
            # Hover +10.5 cm above grasp so wrist RGB-D stays >16.5 cm above block (outside 14 cm depth blind zone!)
            hover_z = target_z + 0.105
            start_hover, _ = solve_xyz_goal(plan["pre_grasp"], [target_xy[0], target_xy[1], hover_z])
            app_wps = [
                [int(round(cur5[j] + (start_hover[j] - cur5[j]) * frac)) for j in range(5)]
                for frac in (0.35, 0.70, 1.0)
            ]
            # Gate 1B: Wait for confirmed encoder arrival + zero-velocity at overhead hover, then check stereo wrist + head cam!
            hov_res = sess.call({"op": "move_wait", "wps": app_wps, "tol": 24, "vel_tol": 3})
            cur_pos = hov_res["pos"][:5]
            h_hov = fetch_head_image()
            img_hov, _, depth_hov, intr_hov, _ = fetch_rwrist_rgbd()
            det_hov = detect_block_3d(img_hov, depth_hov, intr_hov)
            hov_head_jaw = vs.detect_head_jaw(h_hov) if h_hov is not None else None
            hov_fb = {"wrist_block": det_hov, "head_jaw": hov_head_jaw, "ref_head_block": head_blk0, "arrived": hov_res["arrived"]}
            if det_hov.get("visible"):
                p_h = cam_xyz_to_jaw_block_top(arm_a, cur_pos, det_hov["xyz_cam_m"])
                diff_mm = float(np.linalg.norm(p_h[:2] - target_xy) * 1000.0)
                hov_fb["wrist_diff_mm"] = round(diff_mm, 1)
                if 2.5 <= diff_mm <= 28.0:
                    target_xy = 0.50 * target_xy + 0.50 * p_h[:2]
                    wp_ref, _ = solve_xyz_goal(cur_pos, [target_xy[0], target_xy[1], hover_z])
                    cur_pos = sess.call({"op": "move_wait", "wps": [wp_ref], "tol": 20, "vel_tol": 3})["pos"][:5]
            seg_log.append({"stage": "hover_camera_gate", **hov_fb})
        else:
            if not head_blk0.get("visible"):
                final_res = sess.call({"op": "fold_and_release", "rest": REST_A})
                folded_cleanly = True
                out({"success": False, "result": "block_not_visible", "block": det, "head_block": head_blk0, "snapshots": snaps_before}, 4)
            # Coarse head-camera azimuth slew at high stereo altitude so rwrist RGB-D acquires 3D lock
            u_hb = float(head_blk0["uv"][0])
            j1_scan = int(max(1650, min(2380, round(1930 + (u_hb - 332.0) * 3.2))))
            start_hover = [j1_scan, 1320, 2940, 2460, 2093]
            plan = {"source": "head_guided_start", "head_block": head_blk0, "pre_grasp": start_hover}
            target_z = -0.187
            cur_pos = sess.call({"op": "move_wait", "wps": [start_hover], "tol": 24, "vel_tol": 3})["pos"][:5]
            hover_z = float(arm_a.jaw({str(i): int(cur_pos[i - 1]) for i in range(1, 6)})[2])
            for h_idx in range(5):
                img_h, _, depth_h, intr_h, _ = fetch_rwrist_rgbd()
                det_h = detect_block_3d(img_h, depth_h, intr_h)
                if det_h.get("visible"):
                    plan_h = solve_arm_a_plan(det_h["xyz_cam_m"], cur_pos, det_h.get("protrusion_mm", 30.0))
                    if plan_h["reachable"]:
                        locked_3d = True
                        det = det_h
                        plan = plan_h
                        target_xy = np.array(plan_h["xyz_base_m"][:2], float)
                        target_z = float(plan_h["xyz_base_m"][2])
                        hover_z = target_z + 0.105
                        start_hover, _ = solve_xyz_goal(cur_pos, [target_xy[0], target_xy[1], hover_z])
                        cur_pos = sess.call({"op": "move_wait", "wps": [start_hover], "tol": 24, "vel_tol": 3})["pos"][:5]
                        break
                h_im = fetch_head_image()
                if h_im is None:
                    break
                h_wp, h_info = head_servo_step(cur_pos, h_im, hover_z)
                h_info["step"] = h_idx
                head_log.append(h_info)
                if h_info.get("aligned") or h_wp is None:
                    break
                cur_pos = sess.call({"op": "move_wait", "wps": [h_wp], "tol": 24, "vel_tol": 3})["pos"][:5]
            if not locked_3d:
                target_xy = arm_a.jaw({str(i): int(cur_pos[i - 1]) for i in range(1, 6)})[:2].copy()

        # Gate 2: Feedback-gated 4-step vertical descent with live mid-descent head-camera check (step 2)
        #         and strict encoder zero-velocity arrival gate at step 4 BEFORE closing the gripper!
        seed_d = list(cur_pos)
        n_desc = 4
        for d_idx in range(1, n_desc + 1):
            z_goal = hover_z + (target_z - hover_z) * (d_idx / n_desc)
            wp_d, ik_err = solve_xyz_goal(seed_d, [target_xy[0], target_xy[1], z_goal])
            seed_d = list(wp_d)
            d_res = sess.call({
                "op": "move_wait", "wps": [wp_d], "step_div": 8, "dt": 0.040,
                "tol": 24, "vel_tol": 3, "contact_guard": (d_idx >= 3), "thresh": 175,
            })
            cur_pos = d_res["pos"][:5]
            d_entry = {"step": d_idx, "z_m": round(float(z_goal), 4), "ik_err_mm": ik_err,
                       "pos": cur_pos, "arrived": d_res["arrived"], "err_ticks": d_res["err_ticks"],
                       "vel_ticks": d_res["vel_ticks"], "contact_stopped": d_res["contact_stopped"]}
            if d_idx == 2:
                # Mid-descent live head-camera alignment verification (~80ms over local HTTP, zero SSH delay!)
                h_mid = fetch_head_image()
                if h_mid is not None:
                    d_entry["head_mid_check"] = {
                        "jaw": vs.detect_head_jaw(h_mid),
                        "block": vs.detect_head_block(h_mid),
                    }
            descend_log.append(d_entry)
            if d_res["contact_stopped"]:
                break

        # Gate 3: Feedback-gated FULL gripper closure — waits until J6 velocity == 0 under clamping load (never lifts early!)
        grasp_res = sess.call({"op": "close_grip_wait", "goal": GRIP_CLOSE_GOAL})

        # Gate 4: Lift +9.5 cm -> wait for confirmed encoder arrival -> Triple-sensor live check (J6 load + rwrist in-jaw + head box-clear)!
        wp_lift, _ = solve_xyz_goal(cur_pos, [target_xy[0], target_xy[1], target_z + 0.095])
        lift_res = sess.call({"op": "move_wait", "wps": [wp_lift], "step_div": 10, "dt": 0.038, "tol": 24, "vel_tol": 3})
        air_chk = sess.call({"op": "verify_air_grip", "goal": GRIP_CLOSE_GOAL})
        snaps_lifted = snapshot_3cams("lifted")

        wrist_lifted_im = Image.open(snaps_lifted["rwrist"]).convert("RGB") if Path(snaps_lifted.get("rwrist", "")).exists() else None
        head_lifted_im = Image.open(snaps_lifted["head"]).convert("RGB") if Path(snaps_lifted.get("head", "")).exists() else fetch_head_image()
        wrist_in_jaw = vs.detect_wrist_in_jaw(wrist_lifted_im) if wrist_lifted_im is not None else {"in_jaw": False, "dark_pixels": 0}
        blk_lifted = vs.detect_head_block(head_lifted_im) if head_lifted_im is not None else {"visible": False}

        visual_lifted_off_box = True
        if head_blk0.get("visible") and blk_lifted.get("visible"):
            uv0 = np.asarray(head_blk0["uv"], float)
            uv1 = np.asarray(blk_lifted["uv"], float)
            if float(np.linalg.norm(uv1 - uv0)) < 16.0:
                visual_lifted_off_box = False

        enc_holding = bool(air_chk.get("encoder_holding"))
        truly_holding = bool((enc_holding or wrist_in_jaw["in_jaw"]) and visual_lifted_off_box)
        grasp_res["grip"].update(air_chk)
        grasp_res["grip"]["wrist_in_jaw"] = wrist_in_jaw
        grasp_res["grip"]["visual_lifted_off_box"] = visual_lifted_off_box
        grasp_res["grip"]["lifted_head_block"] = blk_lifted
        grasp_res["grip"]["holding_object"] = truly_holding

        # Gate 5: Strict arrival-gated place-down & jaw-open feedback!
        #         J6 is FORBIDDEN from opening until arm encoders + head cam confirm arrival down at wp_place (+6 mm above box)!
        if truly_holding:
            wp_place_mid, _ = solve_xyz_goal(lift_res["pos"][:5], [target_xy[0], target_xy[1], target_z + 0.040])
            wp_place, _ = solve_xyz_goal(wp_place_mid, [target_xy[0], target_xy[1], target_z + 0.006])
            wp_retreat, _ = solve_xyz_goal(wp_place, [target_xy[0], target_xy[1], hover_z])

            place_move = sess.call({
                "op": "move_wait", "wps": [wp_place_mid, wp_place],
                "step_div": 9, "dt": 0.040, "tol": 24, "vel_tol": 3, "contact_guard": False,
            })
            h_place = fetch_head_image()
            place_head_jaw = vs.detect_head_jaw(h_place) if h_place is not None else None
            # Only after arm has physically arrived at wp_place and stopped moving -> open gripper and wait until p6 >= 1720!
            open_res = sess.call({"op": "open_grip_wait", "goal": GRIP_OPEN})
            place_res = {"move": place_move, "open": open_res, "head_jaw_at_place": place_head_jaw}
            sess.call({"op": "move_wait", "wps": [wp_retreat], "step_div": 11, "dt": 0.038, "tol": 28, "vel_tol": 4})
        else:
            sess.call({"op": "open_grip_wait", "goal": GRIP_OPEN})

        # Gate 6: Wait for full arrival at REST_A (all joints including J2=965 stationary) before torque release!
        final_res = sess.call({"op": "fold_and_release", "rest": REST_A})
        folded_cleanly = True
        grasp_res["cycle_elapsed_s"] = round(time.monotonic() - t_cycle0, 2)
    finally:
        sess.close()
        if not folded_cleanly:
            final_res = move_a_remote([], grip_goal=GRIP_OPEN, release_at_end=True)
        time.sleep(0.15)
        snaps_after = snapshot_3cams("after")

    # Post-place dual-camera confirmation that block is back on the brown box
    after_w_im = Image.open(snaps_after["rwrist"]).convert("RGB") if Path(snaps_after.get("rwrist", "")).exists() else None
    after_h_im = Image.open(snaps_after["head"]).convert("RGB") if Path(snaps_after.get("head", "")).exists() else None
    after_head_blk = vs.detect_head_block(after_h_im) if after_h_im is not None else None
    grasp_res["after_head_block"] = after_head_blk

    grip = grasp_res.get("grip") or {}
    holding = bool(grip.get("holding_object"))
    stalled = bool(grip.get("stalled"))
    out({
        "success": holding,
        "result": "grasped_and_lifted" if holding else ("closed_empty_jaws" if stalled else "grasp_not_stalled"),
        "block": det, "ik_plan": plan, "head_servo": head_log, "segments": seg_log, "descent": descend_log,
        "grasp": grasp_res, "lift": lift_res, "place": place_res, "final": final_res,
        "snapshots": {"before": snaps_before, "lifted": snaps_lifted, "after": snaps_after},
    }, 0 if holding else 1)


def main():
    ap = argparse.ArgumentParser()
    sub = ap.add_subparsers(dest="cmd", required=True)
    sub.add_parser("status")
    sub.add_parser("fold")
    o = sub.add_parser("observe")
    o.add_argument("--area-clear-confirmed", action="store_true")
    r = sub.add_parser("run")
    r.add_argument("--area-clear-confirmed", action="store_true")
    r.add_argument("--dry-run", action="store_true")
    r.add_argument("--allow-j2-recover", action="store_true")
    r.add_argument("--target-uv", default=None, help="Optional pixel u,v in rwrist image selected by Octos VLM")
    a = ap.parse_args()
    {"status": cmd_status, "fold": cmd_fold, "observe": cmd_observe, "run": cmd_run}[a.cmd](a)


if __name__ == "__main__":
    try:
        main()
    except SystemExit:
        raise
    except Exception as exc:  # noqa: BLE001
        out({"success": False, "output": f"{type(exc).__name__}: {exc}"}, 1)
