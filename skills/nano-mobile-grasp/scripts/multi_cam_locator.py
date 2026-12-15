#!/usr/bin/env python3
"""multi_cam_locator.py: 3-camera far-to-near target localization & front-obstacle clearance
for Adora Nano mobile manipulation:
  1) Head RGB camera (`cam6` + 2-axis gimbal IDs 10/11): wide-room detection (0.30..2.50 m) via
     calibrated pinhole ray-floor/box intersection in chassis `base_link` (+X fwd, +Y left, +Z up, Z=0 floor).
  2) Right-Wrist Orbbec Gemini 335 RGB-D (`:8891`, `CP1Z842000EX`): stereo 3D detection in both
     folded downward pose (`OBS_A`, 0.15..0.43 m) and folded forward-periscope poses (`PERISCOPE`, 0.30..1.30 m).
  3) Left-Wrist Orbbec Gemini 335 RGB-D (`127.0.0.1:18765/<route>/rgbd/16`, `CP1Z842000W0`):
     live 16-bit PNG stereo depth + RGB decoder for dual-wrist 3D localization and left-front clearance.
"""
import io
import json
import math
import os
import struct
import sys
import urllib.request
from pathlib import Path

import numpy as np
from PIL import Image

HERE = Path(__file__).resolve().parent
SKILL = HERE.parent
RIGHT_GRASP_SKILL = SKILL.parent / "nano-right-ground-grasp"
sys.path.insert(0, str(RIGHT_GRASP_SKILL / "robot"))
import rkin  # noqa: E402

RGBD_RIGHT_URL = os.environ.get("NANO_RGBD_URL", "http://192.168.1.109:8891")

# Exact URDF transform from chassis base_link (Z=0 on floor) to rkin.Arm("A") / Arm("B") base origins:
# URDF right/left_shoulder is [0.1111, -/+0.2300, 0.26615], rkin joint 0 origin is [0.0388, 0.0, 0.0624]
A_IN_CHASSIS = np.array([0.0723, -0.2300, 0.2038], dtype=float)
B_IN_CHASSIS = np.array([0.0723, +0.2300, 0.2038], dtype=float)

# Head camera optical center in chassis base_link (from URDF head_mount [0.075, 0, 0.3724] + tilt [0.0125, 0, 0.0287])
HEAD_CAM_POS_CHASSIS = np.array([0.088, 0.000, 0.401], dtype=float)
HEAD_FX = 480.0
HEAD_CX = 320.0
HEAD_CY = 240.0
# Calibrated at resting gimbal ticks (ID10=2413, ID11=2266): yaw=-34.5 deg, pitch_down=24.0 deg (<1.8 cm error)
GIMBAL_REF_PAN = 2413
GIMBAL_REF_TILT = 2266
HEAD_REF_YAW_DEG = -34.5
HEAD_REF_PITCH_DEG = 24.0
STS_DEG_PER_TICK = 360.0 / 4096.0


def cam_preview_base():
    b = os.environ.get("NANO_CAMERA_BASE")
    if b:
        return b.rstrip("/")
    # Windows layout keeps the route next to bridge.py (octos-service/astra); the Linux layout used .tools/astra.
    for p in SKILL.parents:
        for route in (p / "astra" / "camera-route.local", p / ".tools" / "astra" / "camera-route.local"):
            if route.exists():
                return "http://127.0.0.1:18765/" + route.read_text().strip().strip("/")
    for fallback in (Path(r"D:\nano项目\octos-service\astra\camera-route.local"), Path(r"D:\nano机器人\.tools\astra\camera-route.local")):
        if fallback.exists():
            return "http://127.0.0.1:18765/" + fallback.read_text().strip().strip("/")
    return None


def fetch_head_rgb(timeout=4, fresh=False):
    """Fetch Head RGB camera (`cam6`).
    When `fresh=True` (used right after a head gimbal pan/tilt step), records the pre-settle
    `X-Frame` sequence and polls up to ~0.75s until `ffmpeg` delivers a newly exposed post-move frame.
    """
    cb = cam_preview_base()
    if not cb:
        return None, None
    op = urllib.request.build_opener(urllib.request.ProxyHandler({}))
    prev_seq = None
    if fresh:
        r0 = op.open(f"{cb}/frame/6", timeout=timeout)
        prev_seq = r0.headers.get("X-Frame")
        r0.read()
    jpg = b""
    for attempt in range(11):
        resp = op.open(f"{cb}/frame/6", timeout=timeout)
        seq = resp.headers.get("X-Frame")
        jpg = resp.read()
        if not fresh or prev_seq is None or seq != prev_seq or attempt == 10:
            break
        import time as _t
        _t.sleep(0.07)
    return Image.open(io.BytesIO(jpg)).convert("RGB"), jpg


def fetch_rwrist_rgbd(timeout=4, fresh=False):
    """Fetch Right-Wrist Orbbec Gemini 335 (CP1Z842000EX) RGB + aligned 16-bit depth.
    Prioritizes local 127.0.0.1:18765/<route>/rgbd/14 (~120 ms, zero Wi-Fi port timeout).
    When `fresh=True` (used right after an arm joint move), flushes the 1-frame `--ack-stream`
    holdover packet so kinematics never pair a pre-move camera frame with post-move joint encoders!
    """
    op = urllib.request.build_opener(urllib.request.ProxyHandler({}))
    cb = cam_preview_base()
    if cb:
        try:
            prev_cid = None
            if fresh:
                r0 = op.open(f"{cb}/rgbd/14", timeout=timeout)
                c0 = json.loads(r0.headers.get("X-Wrist-Calibration") or "{}")
                prev_cid = c0.get("color_id")
                r0.read()
            for attempt in range(4):
                resp = op.open(f"{cb}/rgbd/14", timeout=timeout)
                cal = json.loads(resp.headers.get("X-Wrist-Calibration") or "{}")
                raw = resp.read()
                if not fresh or prev_cid is None or cal.get("color_id") != prev_cid or attempt == 3:
                    break
                import time as _t
                _t.sleep(0.08)
            nj = struct.unpack("!I", raw[:4])[0]
            jpg = raw[4:4 + nj]
            png = raw[4 + nj:]
            img = Image.open(io.BytesIO(jpg)).convert("RGB")
            dep_u16 = np.asarray(Image.open(io.BytesIO(png)), dtype=np.float32)
            scale_m = float(cal.get("scale_mm", 1.0)) * 0.001
            depth_m = dep_u16 * scale_m
            k = cal.get("k") or [461.7, 461.6, 323.5, 243.2]
            h, w = depth_m.shape
            intr = {"fx": float(k[0]), "fy": float(k[1]), "cx": float(k[2]), "cy": float(k[3]), "w": int(w), "h": int(h)}
            return img, jpg, depth_m, intr, cal
        except Exception:
            pass
        # Fallback for RGB-only wrist camera (e.g. JoyandAI JYU2C-2083 on /frame/14), with 1 transient retry
        import time as _t
        for _rgb_try in range(2):
            try:
                prev_seq = None
                if fresh:
                    r0 = op.open(f"{cb}/frame/14", timeout=timeout)
                    prev_seq = r0.headers.get("X-Frame")
                    r0.read()
                jpg = b""
                for attempt in range(8):
                    resp = op.open(f"{cb}/frame/14", timeout=timeout)
                    seq = resp.headers.get("X-Frame")
                    jpg = resp.read()
                    if not fresh or prev_seq is None or seq != prev_seq or attempt == 7:
                        break
                    _t.sleep(0.06)
                img_raw = Image.open(io.BytesIO(jpg)).convert("RGB")
                img = img_raw.resize((640, 480), Image.Resampling.BILINEAR) if img_raw.size != (640, 480) else img_raw
                depth_m = np.zeros((480, 640), dtype=np.float32)
                intr = {"fx": 480.0, "fy": 480.0, "cx": 320.0, "cy": 240.0, "w": 640, "h": 480}
                cal = {"rgb_only": True, "serial": "JYU2C-2083-2609080", "k": [480.0, 480.0, 320.0, 240.0]}
                return img, jpg, depth_m, intr, cal
            except Exception:
                if _rgb_try == 0:
                    _t.sleep(0.18)

    import socket
    from urllib.parse import urlparse
    u = urlparse(RGBD_RIGHT_URL)
    with socket.create_connection((u.hostname or "192.168.1.109", u.port or 8891), timeout=0.35):
        pass
    meta = json.loads(op.open(f"{RGBD_RIGHT_URL}/meta.json", timeout=min(timeout, 2.0)).read())
    jpg = op.open(f"{RGBD_RIGHT_URL}/color.jpg", timeout=timeout).read()
    npz_bytes = op.open(f"{RGBD_RIGHT_URL}/depth.npz", timeout=timeout).read()
    z = np.load(io.BytesIO(npz_bytes))
    depth_m = z["depth"].astype(np.float32)
    intr = {
        "fx": float(z["fx"]), "fy": float(z["fy"]),
        "cx": float(z["cx"]), "cy": float(z["cy"]),
        "w": int(z["w"]), "h": int(z["h"]),
    }
    return Image.open(io.BytesIO(jpg)).convert("RGB"), jpg, depth_m, intr, meta


def fetch_lwrist_rgbd(timeout=4):
    """Fetch Left-Wrist Orbbec Gemini 335 (CP1Z842000W0) RGB + 16-bit PNG depth from local preview /rgbd/16."""
    cb = cam_preview_base()
    if not cb:
        raise RuntimeError("no camera-route.local")
    op = urllib.request.build_opener(urllib.request.ProxyHandler({}))
    resp = op.open(f"{cb}/rgbd/16", timeout=timeout)
    cal = json.loads(resp.headers.get("X-Wrist-Calibration") or "{}")
    raw = resp.read()
    nj = struct.unpack("!I", raw[:4])[0]
    jpg = raw[4:4 + nj]
    png = raw[4 + nj:]
    img = Image.open(io.BytesIO(jpg)).convert("RGB")
    dep_u16 = np.asarray(Image.open(io.BytesIO(png)), dtype=np.float32)
    scale_m = float(cal.get("scale_mm", 1.0)) * 0.001
    depth_m = dep_u16 * scale_m
    k = cal.get("k") or [463.7, 463.7, 323.0, 241.9]
    h, w = depth_m.shape
    intr = {"fx": float(k[0]), "fy": float(k[1]), "cx": float(k[2]), "cy": float(k[3]), "w": int(w), "h": int(h)}
    return img, jpg, depth_m, intr, cal


def _cc_candidates(mask, min_area=18):
    H, W = mask.shape
    visited = np.zeros_like(mask, dtype=bool)
    ys_all, xs_all = np.nonzero(mask)
    if len(ys_all) == 0:
        return []
    comps = []
    for sy, sx in zip(ys_all.tolist(), xs_all.tolist()):
        if visited[sy, sx]:
            continue
        stack = [(sy, sx)]
        visited[sy, sx] = True
        c_ys, c_xs = [], []
        while stack:
            y, x = stack.pop()
            c_ys.append(y)
            c_xs.append(x)
            for ny, nx in ((y - 1, x), (y + 1, x), (y, x - 1), (y, x + 1)):
                if 0 <= ny < H and 0 <= nx < W and mask[ny, nx] and not visited[ny, nx]:
                    visited[ny, nx] = True
                    stack.append((ny, nx))
        area = len(c_ys)
        if area < min_area:
            continue
        ya, xa = np.asarray(c_ys), np.asarray(c_xs)
        bw = int(xa.max() - xa.min() + 1)
        bh = int(ya.max() - ya.min() + 1)
        comps.append((area, float(xa.mean()), float(ya.mean()), bw, bh, ya, xa))
    return comps


def _head_rot_matrix(gimbal_pan=GIMBAL_REF_PAN, gimbal_tilt=GIMBAL_REF_TILT):
    yaw_deg = HEAD_REF_YAW_DEG - (float(gimbal_pan) - GIMBAL_REF_PAN) * STS_DEG_PER_TICK
    pitch_deg = HEAD_REF_PITCH_DEG - (float(gimbal_tilt) - GIMBAL_REF_TILT) * STS_DEG_PER_TICK
    yaw = math.radians(yaw_deg)
    pitch = math.radians(pitch_deg)
    cy, sy = math.cos(yaw), math.sin(yaw)
    cp, sp = math.cos(pitch), math.sin(pitch)
    Rz = np.array([[cy, -sy, 0.0], [sy, cy, 0.0], [0.0, 0.0, 1.0]])
    Ry = np.array([[cp, 0.0, sp], [0.0, 1.0, 0.0], [-sp, 0.0, cp]])
    R_b2c0 = np.array([[0.0, -1.0, 0.0], [0.0, 0.0, -1.0], [1.0, 0.0, 0.0]])
    return R_b2c0 @ (Rz @ Ry).T


def head_uv_to_chassis_xyz(u, v, target_z_m=0.045, gimbal_pan=GIMBAL_REF_PAN, gimbal_tilt=GIMBAL_REF_TILT):
    R = _head_rot_matrix(gimbal_pan, gimbal_tilt)
    ray_c = np.array([(float(u) - HEAD_CX) / HEAD_FX, (float(v) - HEAD_CY) / HEAD_FX, 1.0], dtype=float)
    ray_b = R.T @ ray_c
    if ray_b[2] >= -0.015:
        return None
    t = (float(target_z_m) - HEAD_CAM_POS_CHASSIS[2]) / ray_b[2]
    if not (0.18 <= t <= 5.20):
        return None
    return HEAD_CAM_POS_CHASSIS + t * ray_b


def _ray_hits_robot_self(u, v, gimbal_pan=GIMBAL_REF_PAN, gimbal_tilt=GIMBAL_REF_TILT):
    """3D kinematic self-occlusion mask in chassis `base_link` across arbitrary pan/tilt angles.
    Rejects pixels whose 3D ray intersects the folded Right Arm A (+ green wrist bracket + cable),
    folded Left Arm B (+ cable), or the robot's own chassis top deck, without blinding floor/box targets.
    """
    R = _head_rot_matrix(gimbal_pan, gimbal_tilt)
    ray_c = np.array([(float(u) - HEAD_CX) / HEAD_FX, (float(v) - HEAD_CY) / HEAD_FX, 1.0], dtype=float)
    ray_b = R.T @ ray_c
    if ray_b[2] >= -0.01:
        return False
    # Folded arm & wrist camera bracket / hanging cable volume around Z = 0.27 m
    t27 = (0.27 - HEAD_CAM_POS_CHASSIS[2]) / ray_b[2]
    if t27 > 0.0:
        p27 = HEAD_CAM_POS_CHASSIS + t27 * ray_b
        if (-0.08 <= p27[0] <= 0.36) and (-0.42 <= p27[1] <= -0.13):
            return True
        if (-0.08 <= p27[0] <= 0.42) and (0.13 <= p27[1] <= 0.42):
            return True
    # Chassis upper deck / chest volume around Z = 0.20 m
    t20 = (0.20 - HEAD_CAM_POS_CHASSIS[2]) / ray_b[2]
    if t20 > 0.0:
        p20 = HEAD_CAM_POS_CHASSIS + t20 * ray_b
        if (-0.26 <= p20[0] <= 0.205) and (-0.26 <= p20[1] <= 0.26):
            return True
    return False


def detect_head_target_wide(img, gimbal_pan=GIMBAL_REF_PAN, gimbal_tilt=GIMBAL_REF_TILT, target_z_m=0.045):
    """Wide-room head camera target detector (0.24..4.20 m) with 3D kinematic arm/chassis self-masking
    and far-range small-block + warm-box carrier locking.
    """
    if img is None:
        return {"visible": False}
    rgb = np.asarray(img.convert("RGB"))
    hsv = np.asarray(img.convert("HSV"))
    gray = rgb.mean(axis=2)
    H, W = gray.shape

    roi = np.zeros((H, W), dtype=bool)
    roi[int(H * 0.14):int(H * 0.96), int(W * 0.04):int(W * 0.96)] = True
    roi[int(H * 0.85):, :int(W * 0.15)] = False
    roi[int(H * 0.85):, int(W * 0.85):] = False

    dark = roi & (gray < 64) & ((gray < 38) | (hsv[:, :, 1] < 105))
    comps = _cc_candidates(dark, min_area=8)
    best = None
    best_score = -1.0
    for area, u, v, bw, bh, ys, xs in comps:
        if _ray_hits_robot_self(u, v, gimbal_pan=gimbal_pan, gimbal_tilt=gimbal_tilt):
            continue
        xyz = head_uv_to_chassis_xyz(u, v, target_z_m=target_z_m, gimbal_pan=gimbal_pan, gimbal_tilt=gimbal_tilt)
        if xyz is None:
            continue
        if (-0.26 <= xyz[0] <= 0.205) and (-0.26 <= xyz[1] <= 0.26):
            continue
        dist = float(math.hypot(xyz[0], xyz[1]))
        if not (0.24 <= dist <= 4.20):
            continue
        # Reject tiny far noise unless it's genuinely small at >1.8m distance
        if dist <= 1.80 and area < 20:
            continue
        exp_lin = 480.0 * 0.038 / max(0.28, dist)
        exp_px = max(8.0, exp_lin ** 2)
        if max(bw, bh) > max(18.0, 2.35 * exp_lin):
            continue
        if not (0.12 * exp_px <= area <= max(130.0, 3.8 * exp_px)):
            continue
        aspect = max(bw, bh) / max(1, min(bw, bh))
        fill = area / float(bw * bh)
        if aspect > 3.6 or fill < 0.35:
            continue
        y0, y1 = max(0, int(ys.min()) - 12), min(H, int(ys.max()) + 12)
        x0, x1 = max(0, int(xs.min()) - 12), min(W, int(xs.max()) + 12)
        ring_gray = float(np.median(gray[y0:y1, x0:x1]))
        mean_gray = float(np.mean(gray[ys, xs]))
        contrast = ring_gray - mean_gray
        if contrast < (34.0 if dist > 1.80 else 38.0):
            continue
        ring_rgb = rgb[y0:y1, x0:x1].astype(float)
        warm_box = (float(np.median(ring_rgb[:, :, 0])) - float(np.median(ring_rgb[:, :, 2]))) >= 22.0
        if (not warm_box) and dist > 1.45 and (v < 0.25 * H or area < 35):
            continue
        eff_z = 0.132 if warm_box else target_z_m
        xyz_eff = head_uv_to_chassis_xyz(u, v, target_z_m=eff_z, gimbal_pan=gimbal_pan, gimbal_tilt=gimbal_tilt)
        if xyz_eff is not None:
            xyz = xyz_eff
            dist = float(math.hypot(xyz[0], xyz[1]))
        if dist > 4.20 or ((-0.26 <= xyz[0] <= 0.205) and (-0.26 <= xyz[1] <= 0.26)):
            continue
        if dist <= 1.80 and (area < 20 or contrast < 38.0):
            continue
        box_bonus = 2.4 if warm_box else 1.0
        darkness_bonus = max(12.0, 72.0 - mean_gray)
        score = fill * min(contrast, 120.0) * darkness_bonus * (min(area, 600) ** 0.65) * box_bonus / ((aspect ** 0.6) * (0.40 + dist))
        if score > best_score:
            best_score = score
            best = {
                "visible": True,
                "source": "head_rgb_ray",
                "on_elevated_box": bool(warm_box),
                "uv": [round(u, 1), round(v, 1)],
                "area": int(area),
                "xyz_chassis_m": [round(float(xyz[0]), 4), round(float(xyz[1]), 4), round(float(xyz[2]), 4)],
                "distance_m": round(dist, 4),
            }

    # Far-range fallback (1.8..4.3 m): if the tiny 3.5 cm black block blurred below 8 px in 640x480 MJPEG,
    # lock onto its warm-brown cardboard box / foam carrier so the robot can drive closer!
    if best is None:
        r_ch = rgb[:, :, 0].astype(np.int16)
        g_ch = rgb[:, :, 1].astype(np.int16)
        b_ch = rgb[:, :, 2].astype(np.int16)
        warm_mask = roi & (r_ch > 90) & ((r_ch - b_ch) >= 24) & ((r_ch - g_ch) >= 8)
        for area, u, v, bw, bh, ys, xs in _cc_candidates(warm_mask, min_area=90):
            if _ray_hits_robot_self(u, v, gimbal_pan=gimbal_pan, gimbal_tilt=gimbal_tilt):
                continue
            aspect = max(bw, bh) / max(1, min(bw, bh))
            fill = area / float(bw * bh)
            if aspect > 2.8 or fill < 0.42 or area > 1400:
                continue
            xyz = head_uv_to_chassis_xyz(u, v, target_z_m=0.095, gimbal_pan=gimbal_pan, gimbal_tilt=gimbal_tilt)
            if xyz is None:
                continue
            dist = float(math.hypot(xyz[0], xyz[1]))
            if not (1.60 <= dist <= 4.30):
                continue
            # Check if there is either a white foam pad below or a small dark block speck near the top of the box
            y0, y1 = max(0, int(ys.min()) - 10), min(H, int(ys.max()) + 14)
            x0, x1 = max(0, int(xs.min()) - 10), min(W, int(xs.max()) + 10)
            patch_g = gray[y0:y1, x0:x1]
            has_dark_speck = int((patch_g < 78).sum()) >= 5
            has_foam_base = int((patch_g > 170).sum()) >= 35
            if not (has_dark_speck or has_foam_base):
                continue
            score = fill * min(area, 1200) * (1.5 if has_dark_speck else 1.0) / (0.5 + dist)
            if score > best_score:
                best_score = score
                best = {
                    "visible": True,
                    "source": "head_rgb_ray",
                    "on_elevated_box": True,
                    "far_carrier_lock": True,
                    "uv": [round(u, 1), round(v, 1)],
                    "area": int(area),
                    "xyz_chassis_m": [round(float(xyz[0]), 4), round(float(xyz[1]), 4), round(float(xyz[2]), 4)],
                    "distance_m": round(dist, 4),
                }

    return best or {"visible": False, "candidates": len(comps)}


def detect_wrist_target_chassis(img, depth_m, intr, arm_pos5, bot="A", max_depth_m=1.30):
    """Multi-range 3D stereo RGB-D detector (0.14..1.30 m) for Right Wrist (bot='A') or Left Wrist (bot='B'),
    returning target coordinates in BOTH camera frame and Chassis `base_link` frame.
    """
    base_ch = A_IN_CHASSIS if bot == "A" else B_IN_CHASSIS
    src_name = "rwrist_rgbd_3d" if bot == "A" else "lwrist_rgbd_3d"
    hsv = np.asarray(img.convert("HSV"))
    gray = np.asarray(img.convert("L"))
    H, W = gray.shape

    valid_d = (depth_m >= 0.14) & (depth_m <= max_depth_m) & np.isfinite(depth_m)
    mask = valid_d & (gray < 62) & ((gray < 38) | (hsv[:, :, 1] < 110))
    mask[:14, :] = False
    if bot == "A":
        mask[int(H * 0.85):, :int(W * 0.48)] = False
    else:
        mask[int(H * 0.85):, int(W * 0.52):] = False

    m_ds = mask[::2, ::2]
    comps = _cc_candidates(m_ds, min_area=10)
    arm = rkin.Arm(bot)
    raw_q = {str(i): int(arm_pos5[i - 1]) for i in range(1, 6)}
    pc, Rc = arm.cam(raw_q)

    best = None
    best_score = -1.0
    for area_ds, u_ds, v_ds, bw_ds, bh_ds, ys_ds, xs_ds in comps:
        area = area_ds * 4
        ys = ys_ds * 2
        xs = xs_ds * 2
        z_obj = float(np.median(depth_m[ys, xs]))
        exp_area = (intr["fx"] * 0.032 / max(0.15, z_obj)) ** 2
        min_a = max(40, int(0.10 * exp_area))
        max_a = max(1200, int(6.5 * exp_area))
        if not (min_a <= area <= min(18000, max_a)):
            continue
        aspect = max(bw_ds, bh_ds) / max(1, min(bw_ds, bh_ds))
        fill = area_ds / float(bw_ds * bh_ds)
        if aspect > 3.6 or fill < 0.34:
            continue
        pad = max(12, int(round(24 * 0.22 / max(0.18, z_obj))))
        y0, y1 = max(0, int(ys.min()) - pad), min(H, int(ys.max()) + pad)
        x0, x1 = max(0, int(xs.min()) - pad), min(W, int(xs.max()) + pad)
        ring = valid_d[y0:y1, x0:x1].copy()
        ring[max(0, int(ys.min()) - y0):int(ys.max()) - y0, max(0, int(xs.min()) - x0):int(xs.max()) - x0] = False
        if int(ring.sum()) < 25:
            continue
        u_c, v_c = u_ds * 2.0, v_ds * 2.0
        x_cam = (u_c - intr["cx"]) * z_obj / intr["fx"]
        y_cam = (v_c - intr["cy"]) * z_obj / intr["fy"]
        p_arm = pc + Rc @ (np.array([x_cam, y_cam, z_obj], dtype=float) * arm.S)
        p_ch = base_ch + p_arm

        # Exclude robot's own chassis footprint and distant background clutter (> 1.45 m)
        if (-0.24 <= p_ch[0] <= 0.185) and (-0.25 <= p_ch[1] <= 0.25):
            continue
        if p_ch[0] > 1.45 or abs(p_ch[1]) > 0.85:
            continue

        ry, rx = np.nonzero(ring)
        ry_full, rx_full = ry + y0, rx + x0
        rz = depth_m[ry_full, rx_full]
        rx_c = (rx_full - intr["cx"]) * rz / intr["fx"]
        ry_c = (ry_full - intr["cy"]) * rz / intr["fy"]
        pts_ring_arm = pc[None, :] + (np.stack([rx_c, ry_c, rz], axis=1) * arm.S) @ Rc.T
        z_support = float(np.median(base_ch[2] + pts_ring_arm[:, 2]))
        protrusion_m = float(p_ch[2] - z_support)
        if not (0.005 <= protrusion_m <= 0.080):
            continue
        if not (0.012 <= p_ch[2] <= 0.22):
            continue
        raise_bonus = 1.6 if 0.010 <= protrusion_m <= 0.055 else 0.9
        score = fill * min(area, 4000) * raise_bonus / (aspect ** 0.8)
        if score > best_score:
            best_score = score
            best = {
                "visible": True,
                "source": src_name,
                "pixels": int(area),
                "uv": [round(u_c, 1), round(v_c, 1)],
                "xyz_cam_m": [round(x_cam, 4), round(y_cam, 4), round(z_obj, 4)],
                "xyz_arm_m": [round(float(p_arm[0]), 4), round(float(p_arm[1]), 4), round(float(p_arm[2]), 4)],
                "xyz_chassis_m": [round(float(p_ch[0]), 4), round(float(p_ch[1]), 4), round(float(p_ch[2]), 4)],
                "support_z_m": round(z_support, 4),
                "protrusion_mm": round(protrusion_m * 1000.0, 1),
                "distance_m": round(float(math.hypot(p_ch[0], p_ch[1])), 4),
            }
    return best or {"visible": False, "candidates": len(comps)}


def detect_rwrist_target_chassis(img, depth_m, intr, arm_a_pos5, max_depth_m=1.30):
    return detect_wrist_target_chassis(img, depth_m, intr, arm_a_pos5, bot="A", max_depth_m=max_depth_m)


def detect_lwrist_target_chassis(img, depth_m, intr, arm_b_pos5, max_depth_m=1.30):
    return detect_wrist_target_chassis(img, depth_m, intr, arm_b_pos5, bot="B", max_depth_m=max_depth_m)


def check_front_obstacle_clearance(depth_m, intr, arm_pos5, bot="A", exclude_xy_chassis=None, tall_thresh_z=0.18):
    """Use stereo 3D point cloud in chassis frame to detect tall obstacles (Z > 18 cm, e.g. large boxes/legs/walls)
    directly in front of the chassis footprint (Y in [-0.25, +0.25] m, X >= 0.20 m).
    """
    if depth_m is None or arm_pos5 is None or float(np.max(depth_m)) <= 0.0:
        return {"clear": True, "nearest_obstacle_x_m": None}
    base_ch = A_IN_CHASSIS if bot == "A" else B_IN_CHASSIS
    arm = rkin.Arm(bot)
    raw_q = {str(i): int(arm_pos5[i - 1]) for i in range(1, 6)}
    pc, Rc = arm.cam(raw_q)
    ds = 8
    d_sub = depth_m[::ds, ::ds]
    H, W = depth_m.shape
    ys, xs = np.mgrid[0:H:ds, 0:W:ds]
    ok = (d_sub >= 0.15) & (d_sub <= 1.50) & np.isfinite(d_sub)
    if bot == "A":
        self_mask = (ys >= int(H * 0.84)) & (xs <= int(W * 0.48))
    else:
        self_mask = (ys >= int(H * 0.84)) & (xs >= int(W * 0.52))
    ok = ok & (~self_mask)
    if int(ok.sum()) < 20:
        return {"clear": True, "nearest_obstacle_x_m": None}
    z = d_sub[ok]
    xc = (xs[ok] - intr["cx"]) * z / intr["fx"]
    yc = (ys[ok] - intr["cy"]) * z / intr["fy"]
    pts_ch = base_ch[None, :] + pc[None, :] + (np.stack([xc, yc, z], axis=1) * arm.S) @ Rc.T
    tall = (pts_ch[:, 2] >= tall_thresh_z) & (pts_ch[:, 2] <= 0.65) & (pts_ch[:, 0] >= 0.20) & (np.abs(pts_ch[:, 1]) <= 0.25)
    if exclude_xy_chassis is not None:
        d_tgt = np.hypot(pts_ch[:, 0] - exclude_xy_chassis[0], pts_ch[:, 1] - exclude_xy_chassis[1])
        tall = tall & (d_tgt > 0.12)
    if int(tall.sum()) < 8:
        return {"clear": True, "nearest_obstacle_x_m": None}
    nearest_x = float(np.percentile(pts_ch[tall, 0], 10))
    return {"clear": nearest_x >= 0.25, "nearest_obstacle_x_m": round(nearest_x, 3), "obstacle_points": int(tall.sum())}
