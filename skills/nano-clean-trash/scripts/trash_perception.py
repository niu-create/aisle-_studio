#!/usr/bin/env python3
"""trash_perception.py: Multi-object 3-camera + dual-wrist 3D RGB-D perception
for the `清扫垃圾` (`nano-clean-trash`) skill on Adora Nano.

Detects and localizes in Chassis `base_link` (+X forward, +Y left, +Z up) and Arm-A `rkin` frame:
  1) `black_block` (黑色方块): compact dark object directly on the floor or on a low pad.
  2) `white_paper` (白色纸团): crumpled white paper ball on the medium-grey floor (combining
     bright cool-white facet + crinkle/contact-shadow signature in Head RGB with 3D floor-plane
     protrusion in Right/Left Wrist Orbbec Gemini 335 RGB-D).
  3) `trash_bin` (敞口小盒垃圾桶): warm-brown open-top cardboard box on the floor, extracting BOTH
     its outer footprint (to exclude already-binned trash) and its 3D inner-cavity drop center + rim height.
"""
import io
import json
import math
import struct
import sys
import time
import urllib.request
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import numpy as np
from PIL import Image

HERE = Path(__file__).resolve().parent
SKILL = HERE.parent
SKILLS_ROOT = SKILL.parent
MOBILE_GRASP_SCRIPTS = SKILLS_ROOT / "nano-mobile-grasp" / "scripts"
RIGHT_GRASP_SKILL = SKILLS_ROOT / "nano-right-ground-grasp"

sys.path.insert(0, str(RIGHT_GRASP_SKILL / "robot"))
sys.path.insert(0, str(MOBILE_GRASP_SCRIPTS))
import multi_cam_locator as mcl  # noqa: E402
import rkin  # noqa: E402

# Empirical Arm-A base height above the real floor measured from Orbbec Gemini 335 stereo depth (~0.308 m)
ARM_A_FLOOR_Z = -0.3080
ARM_B_FLOOR_Z = -0.3080


def fetch_lwrist_rgbd_fresh(timeout=4, fresh=False):
    """Fetch Left-Wrist Orbbec Gemini 335 (`W0`, `/rgbd/16`) RGB + 16-bit PNG depth, flushing 1 cached frame when `fresh=True`."""
    cb = mcl.cam_preview_base()
    if not cb:
        raise RuntimeError("no camera-route.local")
    op = urllib.request.build_opener(urllib.request.ProxyHandler({}))
    prev_cid = None
    if fresh:
        try:
            r0 = op.open(f"{cb}/rgbd/16", timeout=timeout)
            c0 = json.loads(r0.headers.get("X-Wrist-Calibration") or "{}")
            prev_cid = c0.get("color_id")
            r0.read()
        except Exception:
            prev_cid = None
    raw = b""
    cal = {}
    for attempt in range(4):
        resp = op.open(f"{cb}/rgbd/16", timeout=timeout)
        cal = json.loads(resp.headers.get("X-Wrist-Calibration") or "{}")
        raw = resp.read()
        if not fresh or prev_cid is None or cal.get("color_id") != prev_cid or attempt == 3:
            break
        time.sleep(0.08)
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


def _cc_candidates(mask, min_area=10):
    """Fast row-run-length 4-connected components (10-30x faster than Python pixel BFS)."""
    H, W = mask.shape
    if not mask.any():
        return []
    parent = []
    runs_y = []
    runs_x0 = []
    runs_x1 = []
    prev_runs = []  # list of (x0, x1, run_id)

    def _find(x):
        while parent[x] != x:
            parent[x] = parent[parent[x]]
            x = parent[x]
        return x

    def _union(a, b):
        ra, rb = _find(a), _find(b)
        if ra != rb:
            if ra < rb:
                parent[rb] = ra
            else:
                parent[ra] = rb

    for y in range(H):
        row = mask[y]
        if not row.any():
            prev_runs = []
            continue
        padded = np.empty(W + 2, dtype=np.uint8)
        padded[0] = 0
        padded[1:W + 1] = row
        padded[W + 1] = 0
        diff = np.diff(padded.astype(np.int8))
        starts = np.nonzero(diff == 1)[0]
        ends = np.nonzero(diff == -1)[0]
        cur_runs = []
        pi = 0
        np_len = len(prev_runs)
        for s_raw, e_raw in zip(starts.tolist(), ends.tolist()):
            x0 = int(s_raw)
            x1 = int(e_raw) - 1
            rid = len(parent)
            parent.append(rid)
            runs_y.append(y)
            runs_x0.append(x0)
            runs_x1.append(x1)
            while pi < np_len and prev_runs[pi][1] < x0:
                pi += 1
            pj = pi
            while pj < np_len and prev_runs[pj][0] <= x1:
                _union(rid, prev_runs[pj][2])
                pj += 1
            cur_runs.append((x0, x1, rid))
        prev_runs = cur_runs

    if not parent:
        return []

    groups = {}
    for rid in range(len(parent)):
        root = _find(rid)
        groups.setdefault(root, []).append(rid)

    comps = []
    for rids in groups.values():
        area = sum(runs_x1[r] - runs_x0[r] + 1 for r in rids)
        if area < min_area:
            continue
        ys = np.empty(area, dtype=np.int32)
        xs = np.empty(area, dtype=np.int32)
        idx = 0
        for r in rids:
            x0, x1, y = runs_x0[r], runs_x1[r], runs_y[r]
            ln = x1 - x0 + 1
            ys[idx:idx + ln] = y
            xs[idx:idx + ln] = np.arange(x0, x1 + 1, dtype=np.int32)
            idx += ln
        bw = int(xs.max() - xs.min() + 1)
        bh = int(ys.max() - ys.min() + 1)
        comps.append((area, float(xs.mean()), float(ys.mean()), bw, bh, ys, xs))
    return comps


# ---------------------------------------------------------------------------
# Multi-camera cooperation helpers (head + left/right wrist)
# ---------------------------------------------------------------------------
MAX_PER_KIND = 3          # keep up to N distinct targets per kind from each camera
NMS_RADIUS_M = 0.08       # same-kind detections closer than this are one object (single camera)
FUSE_RADIUS_M = 0.10      # same-kind detections from different cameras closer than this are one object
SOURCE_RANK = {"rwrist_rgbd_3d": 0, "rwrist_rgb_ray": 0, "lwrist_rgbd_3d": 1, "head_rgb_ray": 2}


def _xy_dist(a, b):
    return math.hypot(float(a[0]) - float(b[0]), float(a[1]) - float(b[1]))


def _top_n_nms(cands, n=MAX_PER_KIND, radius=NMS_RADIUS_M):
    """Keep the best-scoring `n` candidates that are at least `radius` metres apart (chassis XY)."""
    kept = []
    for c in sorted(cands, key=lambda d: -float(d.get("score", 0.0))):
        if all(_xy_dist(c["xyz_chassis_m"], k["xyz_chassis_m"]) >= radius for k in kept):
            kept.append(c)
            if len(kept) >= n:
                break
    kept.sort(key=lambda d: d["distance_m"])
    return kept


def _lighting_scale(gray, roi):
    """Adaptive threshold scale from the median floor brightness of the current head frame.
    1.0 == the lighting the fixed thresholds were tuned for (floor median ~145); clipped to [0.78, 1.25]."""
    try:
        vals = gray[roi]
        vals = vals[(vals > 55.0) & (vals < 235.0)]
        if vals.size < 500:
            return 1.0
        return float(min(1.25, max(0.78, float(np.median(vals)) / 145.0)))
    except Exception:
        return 1.0


def _side_of(y):
    return "left" if y > 0.06 else ("right" if y < -0.06 else "center")


def fuse_trash_items(item_lists, bin_det=None, radius=FUSE_RADIUS_M):
    """Position-based fusion of per-camera detections (replaces the old one-item-per-kind merge).

    Detections of the same kind within `radius` metres (chassis XY) are one physical object. The fused item keeps the
    best-ranked camera's record (right wrist > left wrist > head, so downstream 3D grasp fields stay valid) and adds
    `sources`, `confirmations`, `confidence`, `side`, and `head_confirmed/head_uv` when the head also saw it.
    """
    flat = []
    for lst in item_lists:
        for it in (lst or []):
            if _point_inside_bin_xy(it["xyz_chassis_m"], bin_det, margin_m=0.082):
                continue
            flat.append(it)
    flat.sort(key=lambda d: (SOURCE_RANK.get(d.get("source"), 9), -float(d.get("score", 0.0))))

    clusters = []
    for it in flat:
        for c in clusters:
            if c[0]["kind"] == it["kind"] and _xy_dist(c[0]["xyz_chassis_m"], it["xyz_chassis_m"]) <= radius:
                c.append(it)
                break
        else:
            clusters.append([it])

    fused = []
    for c in clusters:
        primary = dict(c[0])
        srcs = []
        for m in c:
            if m["source"] not in srcs:
                srcs.append(m["source"])
        wrist = [m for m in c if m["source"] != "head_rgb_ray"]
        if len(wrist) > 1:
            # two wrists agree: average their chassis XY (keeps primary's cam/arm-frame grasp fields untouched)
            xs = [m["xyz_chassis_m"][0] for m in wrist]
            ys = [m["xyz_chassis_m"][1] for m in wrist]
            primary["xyz_chassis_m"] = [round(sum(xs) / len(xs), 4), round(sum(ys) / len(ys), 4), primary["xyz_chassis_m"][2]]
            primary["distance_m"] = round(math.hypot(primary["xyz_chassis_m"][0], primary["xyz_chassis_m"][1]), 4)
        head_m = next((m for m in c if m["source"] == "head_rgb_ray"), None)
        if head_m is not None and primary["source"] != "head_rgb_ray":
            primary["head_confirmed"] = True
            primary["head_uv"] = head_m["uv"]
        primary["sources"] = srcs
        primary["confirmations"] = len(srcs)
        primary["confidence"] = round(min(1.0, 0.35 + 0.25 * len(srcs) + (0.15 if wrist else 0.0)), 2)
        primary["side"] = _side_of(primary["xyz_chassis_m"][1])
        primary["suggested_observer"] = {"left": "left_wrist", "right": "right_wrist"}.get(primary["side"], "head")
        fused.append(primary)

    # right-wrist 3D first (grasp handoff needs it), then nearest-first with a bonus for multi-camera agreement
    fused.sort(key=lambda d: (0 if d["source"] == "rwrist_rgbd_3d" else 1, d["distance_m"] - 0.12 * (d["confirmations"] - 1)))
    return fused


def _ray_hits_self_or_wire(u, v, gimbal_pan=mcl.GIMBAL_REF_PAN, gimbal_tilt=mcl.GIMBAL_REF_TILT):
    """3D kinematic self-occlusion mask in chassis `base_link` (cam-to-base uses `R.T`, matching `head_uv_to_chassis_xyz`).
    Masks folded/scanning left & right arms, wrist brackets, JST wire plugs, and chassis upper deck across pan/tilt angles.
    """
    R = mcl._head_rot_matrix(gimbal_pan, gimbal_tilt)
    ray_c = np.array([(float(u) - mcl.HEAD_CX) / mcl.HEAD_FX, (float(v) - mcl.HEAD_CY) / mcl.HEAD_FX, 1.0], dtype=float)
    ray_b = R.T @ ray_c
    if ray_b[2] >= -0.01:
        return False
    # Upper wrist bracket + protruding 4-pin white JST cable plug around Z = 0.27..0.28 m
    t28 = (0.28 - mcl.HEAD_CAM_POS_CHASSIS[2]) / ray_b[2]
    if t28 > 0.0:
        p28 = mcl.HEAD_CAM_POS_CHASSIS + t28 * ray_b
        if (-0.08 <= p28[0] <= 0.46) and (-0.46 <= p28[1] <= -0.110):
            return True
        if (-0.08 <= p28[0] <= 0.42) and (0.145 <= p28[1] <= 0.46):
            return True
    # Lower forearm / white gripper shell around Z = 0.16 m (prevents Left Arm B white wrist from ever mimicking white_paper!)
    t16 = (0.16 - mcl.HEAD_CAM_POS_CHASSIS[2]) / ray_b[2]
    if t16 > 0.0:
        p16 = mcl.HEAD_CAM_POS_CHASSIS + t16 * ray_b
        if (-0.08 <= p16[0] <= 0.37) and (0.130 <= p16[1] <= 0.45):
            return True
        if (-0.08 <= p16[0] <= 0.37) and (-0.45 <= p16[1] <= -0.165):
            return True
    # Chassis upper deck / chest volume around Z = 0.20 m
    t20 = (0.20 - mcl.HEAD_CAM_POS_CHASSIS[2]) / ray_b[2]
    if t20 > 0.0:
        p20 = mcl.HEAD_CAM_POS_CHASSIS + t20 * ray_b
        if (-0.28 <= p20[0] <= 0.215) and (-0.27 <= p20[1] <= 0.27):
            return True
    return False


def _dilate_3x3(mask):
    """Fast pure-numpy 3x3 binary dilation so dark crinkle creases across a distant crumpled white paper ball
    do not fracture its bright facets into sub-threshold fragments at 1.2-2.8 m range."""
    H, W = mask.shape
    p = np.pad(mask, 1, mode="constant", constant_values=False)
    out = np.zeros_like(mask, dtype=bool)
    for dy in range(3):
        for dx in range(3):
            out |= p[dy:dy + H, dx:dx + W]
    return out


def estimate_head_wall_clearance(img, gimbal_pan=mcl.GIMBAL_REF_PAN, gimbal_tilt=mcl.GIMBAL_REF_TILT):
    """Detect dark continuous wall baseboards / glass-partition frames in Head RGB (`640x480`),
    returning estimated wall clearance (metres) in `front_x_m`, `left_y_m`, and `right_y_m` so the robot
    never drifts into a side wall and always chooses the open-room rotation direction."""
    if img is None:
        return {"front_x_m": 2.5, "left_dist_m": 1.5, "right_dist_m": 1.5}
    gray = np.asarray(img.convert("RGB")).mean(axis=2)
    H, W = gray.shape
    dark_wall = gray < 62.0

    def _sector_nearest(x_lo, x_hi, y_max_frac=0.72):
        u_mid = 0.5 * (x_lo + x_hi)
        y_start = int(H * 0.10)
        y_end = int(H * y_max_frac)
        band_w = max(1, x_hi - x_lo)
        # Scan from bottom (closest to robot) upward for a horizontal band >= 4 px thick with >42% dark baseboard pixels
        row_frac = dark_wall[y_start:y_end, x_lo:x_hi].mean(axis=1)
        best_v = None
        for idx in range(len(row_frac) - 4, -1, -1):
            if float(row_frac[idx:idx + 4].mean()) >= 0.42:
                v_cand = float(y_start + idx + 2)
                if not _ray_hits_self_or_wire(u_mid, v_cand, gimbal_pan=gimbal_pan, gimbal_tilt=gimbal_tilt):
                    best_v = v_cand
                    break
        if best_v is None:
            return None
        return mcl.head_uv_to_chassis_xyz(u_mid, best_v, target_z_m=0.03, gimbal_pan=gimbal_pan, gimbal_tilt=gimbal_tilt)

    p_L = _sector_nearest(int(W * 0.08), int(W * 0.30), y_max_frac=0.66)
    p_C = _sector_nearest(int(W * 0.34), int(W * 0.66), y_max_frac=0.76)
    p_R = _sector_nearest(int(W * 0.70), int(W * 0.92), y_max_frac=0.66)

    front_x = 2.60
    left_d = 1.80
    right_d = 1.80
    left_y = 1.50
    right_y = 1.50
    for pt in (p_L, p_C, p_R):
        if pt is None:
            continue
        px, py = float(pt[0]), float(pt[1])
        dist_pt = math.hypot(px, py)
        if px > 0.15 and abs(py) <= 0.36:
            front_x = min(front_x, px)
        if py > 0.12 and -0.15 <= px <= 0.62:
            left_d = min(left_d, dist_pt)
            left_y = min(left_y, py)
        if py < -0.12 and -0.15 <= px <= 0.62:
            right_d = min(right_d, dist_pt)
            right_y = min(right_y, abs(py))

    return {
        "front_x_m": round(front_x, 3),
        "left_dist_m": round(left_d, 3),
        "right_dist_m": round(right_d, 3),
        "left_y_m": round(left_y, 3),
        "right_y_m": round(right_y, 3),
    }


def _point_inside_bin_xy(xy, bin_det, margin_m=0.082):
    if not bin_det or not bin_det.get("visible"):
        return False
    bx, by = bin_det["xyz_chassis_m"][0], bin_det["xyz_chassis_m"][1]
    return math.hypot(float(xy[0]) - float(bx), float(xy[1]) - float(by)) <= margin_m


def _uv_inside_bbox(u, v, bbox_xyxy, pad=-12):
    """Only suppress trash whose centroid lies strictly inside the inner cavity of the trash box
    (negative `pad` shrinks outer flap bbox inward so floor trash sitting right next to the box wall is still picked up!).
    """
    if not bbox_xyxy:
        return False
    x0, y0, x1, y1 = bbox_xyxy
    inset_x = min(-pad, max(0, (x1 - x0) // 4)) if pad < 0 else -pad
    inset_y = min(-pad, max(0, (y1 - y0) // 4)) if pad < 0 else -pad
    return (x0 + inset_x) <= u <= (x1 - inset_x) and (y0 + inset_y) <= v <= (y1 - inset_y)


def detect_head_trash_bin(img, gimbal_pan=mcl.GIMBAL_REF_PAN, gimbal_tilt=mcl.GIMBAL_REF_TILT):
    """Detect the open-top warm-brown cardboard trash box on the floor in Head RGB (`640x480`),
    returning its inner-cavity center `(u, v)`, chassis `[x, y, z]`, and pixel `bbox_xyxy`.
    Rejects giant back-wall storage cartons and wooden desk legs.
    """
    if img is None:
        return {"visible": False}
    rgb = np.asarray(img.convert("RGB"))
    gray = rgb.mean(axis=2)
    H, W = gray.shape

    roi = np.zeros((H, W), dtype=bool)
    roi[int(H * 0.15):int(H * 0.97), int(W * 0.03):int(W * 0.97)] = True
    roi[int(H * 0.86):, :int(W * 0.14)] = False
    roi[int(H * 0.86):, int(W * 0.86):] = False

    r_ch = rgb[:, :, 0].astype(np.int16)
    g_ch = rgb[:, :, 1].astype(np.int16)
    b_ch = rgb[:, :, 2].astype(np.int16)

    warm = roi & (r_ch >= 68) & ((r_ch - b_ch) >= 24) & ((r_ch - g_ch) >= 7)
    comps = _cc_candidates(warm, min_area=95)

    best = None
    best_score = -1.0
    for area, u, v, bw, bh, ys, xs in comps:
        aspect = max(bw, bh) / max(1, min(bw, bh))
        fill = area / float(bw * bh)
        if aspect > 2.35 or fill < 0.36:
            continue

        xyz = mcl.head_uv_to_chassis_xyz(u, v, target_z_m=0.055, gimbal_pan=gimbal_pan, gimbal_tilt=gimbal_tilt)
        if xyz is None:
            continue
        dist = float(math.hypot(xyz[0], xyz[1]))
        if not (0.24 <= dist <= 3.80):
            continue

        # Physical size check: small trash box (~18..26 cm across, up to ~48 cm apparent flap span at <0.75 m close range)
        est_span_m = max(bw, bh) * dist / mcl.HEAD_FX
        max_span_m = 0.50 if dist <= 0.78 else 0.38
        if not (0.09 <= est_span_m <= max_span_m):
            continue

        x0, x1 = int(xs.min()), int(xs.max()) + 1
        y0, y1 = int(ys.min()), int(ys.max()) + 1
        # Reject far clutter clipped at frame borders, but allow close-range (<0.78 m) box right in front of the robot!
        if dist > 0.78 and (x0 <= int(W * 0.015) or x1 >= int(W * 0.985)):
            continue

        # Reject objects sitting outside the glass partition (a dark horizontal wall frame appears BELOW y1 in the image!)
        if y0 < int(H * 0.22) and dist > 0.95:
            continue
        below_wall = gray[y1:min(H, y1 + 95), max(0, x0 - 6):min(W, x1 + 6)]
        if below_wall.shape[0] >= 8 and below_wall.shape[1] >= 8:
            if float((below_wall < 62.0).mean(axis=1).max()) >= 0.48:
                continue

        # Locate darker inner cavity inside the warm cardboard footprint (open-top box signature!)
        sub_warm = warm[y0:y1, x0:x1]
        sub_gray = gray[y0:y1, x0:x1]
        warm_vals = sub_gray[sub_warm]
        if len(warm_vals) < (45 if dist > 1.15 else 80):
            continue
        p75_w = float(np.percentile(warm_vals, 75))
        p25_w = float(np.percentile(warm_vals, 25))
        cavity_contrast = p75_w - p25_w
        if cavity_contrast < (11.0 if dist > 1.15 else 14.0):
            continue

        # Inner cavity centroid: darker warm pixels well inside the outer flaps
        iy0 = y0 + max(2, int((y1 - y0) * 0.12))
        iy1 = y1 - max(2, int((y1 - y0) * 0.12))
        ix0 = x0 + max(2, int((x1 - x0) * 0.12))
        ix1 = x1 - max(2, int((x1 - x0) * 0.12))
        inner_mask = warm[iy0:iy1, ix0:ix1] & (gray[iy0:iy1, ix0:ix1] <= np.percentile(warm_vals, 45))
        if int(inner_mask.sum()) >= 25:
            cy_i, cx_i = np.nonzero(inner_mask)
            u_cav = float(cx_i.mean()) + ix0
            v_cav = float(cy_i.mean()) + iy0
        else:
            u_cav, v_cav = float(u), float(v)

        xyz_cav = mcl.head_uv_to_chassis_xyz(
            u_cav, v_cav, target_z_m=0.060, gimbal_pan=gimbal_pan, gimbal_tilt=gimbal_tilt
        )
        if xyz_cav is None:
            xyz_cav = xyz
        dist_cav = float(math.hypot(xyz_cav[0], xyz_cav[1]))

        # Check surrounding floor neutrality so wooden furniture clusters get penalized
        fy0, fy1 = max(0, y0 - 16), min(H, y1 + 16)
        fx0, fx1 = max(0, x0 - 16), min(W, x1 + 16)
        ring_mask = np.ones((fy1 - fy0, fx1 - fx0), dtype=bool)
        ring_mask[y0 - fy0:y1 - fy0, x0 - fx0:x1 - fx0] = False
        ring_rb = np.abs(
            r_ch[fy0:fy1, fx0:fx1][ring_mask].astype(float) - b_ch[fy0:fy1, fx0:fx1][ring_mask].astype(float)
        )
        floor_neutral = float(np.median(ring_rb)) < 18.0 if len(ring_rb) > 20 else True
        if not floor_neutral:
            continue

        # Right-side room preference bonus (Y < 0 in chassis is right side)
        right_bonus = 1.20 if xyz_cav[1] <= 0.15 else 0.95
        score = fill * min(cavity_contrast, 55.0) * (min(area, 9000) ** 0.5) * right_bonus / (0.35 + dist_cav)
        if score > best_score:
            best_score = score
            best = {
                "visible": True,
                "kind": "trash_bin",
                "source": "head_rgb_ray",
                "uv": [round(u_cav, 1), round(v_cav, 1)],
                "outer_uv": [round(u, 1), round(v, 1)],
                "bbox_xyxy": [x0, y0, x1, y1],
                "area": int(area),
                "cavity_contrast": round(cavity_contrast, 1),
                "xyz_chassis_m": [round(float(xyz_cav[0]), 4), round(float(xyz_cav[1]), 4), 0.060],
                "rim_height_m": 0.115,
                "distance_m": round(dist_cav, 4),
            }
    return best or {"visible": False}


def detect_head_trash_items(img, gimbal_pan=mcl.GIMBAL_REF_PAN, gimbal_tilt=mcl.GIMBAL_REF_TILT, bin_det=None):
    """Detect all floor trash items (`black_block` and `white_paper`) in Head RGB (`640x480`),
    excluding robot self/cables, wall baseboards, floor glare, and items already inside `bin_det`.
    """
    if img is None:
        return []
    rgb = np.asarray(img.convert("RGB"))
    hsv = np.asarray(img.convert("HSV"))
    gray = rgb.mean(axis=2)
    H, W = gray.shape

    roi = np.zeros((H, W), dtype=bool)
    roi[int(H * 0.14):int(H * 0.96), int(W * 0.04):int(W * 0.91)] = True
    # Mask bottom-left (Left Arm B white shell at u<=25, v>=365) and bottom-right (Right Arm A bracket & cable)!
    roi[int(H * 0.68):, :int(W * 0.11)] = False
    roi[int(H * 0.54):, int(W * 0.83):] = False

    # Allow black_block detection on clean lower-right floor (guarded by 3D self-ray + green bracket distance)
    roi_black = roi.copy()
    roi_black[int(H * 0.68):int(H * 0.96), int(W * 0.83):int(W * 0.965)] = True

    # Detect emerald-green wrist camera brackets in image space so protruding white 4-pin JST cable plugs near them
    # can NEVER be misclassified as floor white_paper at any pan/tilt angle!
    h_ch, s_ch, v_ch = hsv[:, :, 0], hsv[:, :, 1], hsv[:, :, 2]
    green_bracket = (h_ch >= 78) & (h_ch <= 116) & (s_ch >= 145) & (v_ch >= 45)
    gy_b, gx_b = np.nonzero(green_bracket)
    green_pts = np.stack([gx_b[::2], gy_b[::2]], axis=1).astype(np.float32) if len(gx_b) >= 6 else None

    bin_bbox = (bin_det or {}).get("bbox_xyxy") if (bin_det and bin_det.get("visible")) else None
    r_i16 = rgb[:, :, 0].astype(np.int16)
    g_i16 = rgb[:, :, 1].astype(np.int16)
    b_i16 = rgb[:, :, 2].astype(np.int16)
    warm_cardboard = (r_i16 >= 60) & ((r_i16 - b_i16) >= 20) & ((r_i16 - g_i16) >= 6)

    def _enclosed_by_warm_box(x0, y0, x1, y1, pad=26, is_dark=False):
        """Return True if candidate lies inside the warm-brown cardboard box (warm pixels on >=2 sides)
        or is the dark cast shadow immediately underneath the warm cardboard box front wall."""
        strips = [
            warm_cardboard[max(0, y0 - pad):y0, x0:x1],
            warm_cardboard[y1:min(H, y1 + pad), x0:x1],
            warm_cardboard[y0:y1, max(0, x0 - pad):x0],
            warm_cardboard[y0:y1, x1:min(W, x1 + pad)],
        ]
        warm_sides = sum(1 for st in strips if st.size >= 16 and float(st.mean()) >= 0.16)
        if warm_sides >= 2:
            return True
        # Dark cast shadow directly under the cardboard box has strong warm cardboard right above it!
        if is_dark and strips[0].size >= 20 and float(strips[0].mean()) >= 0.26:
            return True
        return False

    items = []
    lscale = _lighting_scale(gray, roi)

    # --- 1) Floor Black Block (`black_block`, 3.5 cm dark cube on floor ~1.5..7 cm apparent span across 0.25..3.5 m) ---
    dark = roi_black & (gray < 68 * lscale) & ((gray < 42 * lscale) | (hsv[:, :, 1] < 110))
    black_cands = []
    for area, u, v, bw, bh, ys, xs in _cc_candidates(dark, min_area=6):
        if int(xs.min()) <= int(W * 0.11) and int(ys.max()) >= int(H * 0.67):
            continue
        if green_pts is not None:
            if float(((green_pts[:, 0] - u) ** 2 + (green_pts[:, 1] - v) ** 2).min()) <= 92.0 ** 2:
                continue
        if _uv_inside_bbox(u, v, bin_bbox, pad=8):
            continue
        if _ray_hits_self_or_wire(u, v, gimbal_pan=gimbal_pan, gimbal_tilt=gimbal_tilt):
            continue
        xyz = mcl.head_uv_to_chassis_xyz(u, v, target_z_m=0.035, gimbal_pan=gimbal_pan, gimbal_tilt=gimbal_tilt)
        if xyz is None:
            continue
        if (-0.28 <= xyz[0] <= 0.215) and (-0.27 <= xyz[1] <= 0.27):
            continue
        if _point_inside_bin_xy(xyz, bin_det, margin_m=0.145):
            continue
        dist = float(math.hypot(xyz[0], xyz[1]))
        if not (0.24 <= dist <= 3.60):
            continue
        if dist <= 0.90 and area < 12:
            continue
        if dist > 1.45 and v < 0.18 * H:
            continue

        exp_lin = mcl.HEAD_FX * 0.045 / max(0.28, dist)
        exp_px = max(6.0, exp_lin ** 2)
        if max(bw, bh) > max(16.0, 1.85 * exp_lin):
            continue
        # Edge-on 1.5x3.5 cm foam block at 1.2-2.5 m has ~0.045 * exp_px; real 3.5 cm block never exceeds ~1.95 * exp_px
        # (rejects 12 cm laptop charger bricks area=960..1500 and 20 cm box shadows area=1900!)
        if not (0.040 * exp_px <= area <= max(85.0, 2.00 * exp_px)):
            continue
        aspect = max(bw, bh) / max(1, min(bw, bh))
        fill = area / float(bw * bh)
        if aspect > 4.3 or fill < 0.32:
            continue

        x0, x1 = int(xs.min()), int(xs.max()) + 1
        y0, y1 = int(ys.min()), int(ys.max()) + 1
        if x0 <= int(W * 0.015) or x1 >= int(W * 0.985):
            continue
        # Reject chair wheels / clutter in the neighboring room seen THROUGH the glass partition (dark horizontal wall frame sits BELOW y1!)
        below_wall = gray[y1:min(H, y1 + 125), max(0, x0 - 10):min(W, x1 + 10)]
        if below_wall.shape[0] >= 8 and below_wall.shape[1] >= 8:
            if float((below_wall < 60.0 * min(1.05, lscale + 0.12)).mean(axis=1).max()) >= 0.46:
                continue
        if _enclosed_by_warm_box(x0, y0, x1, y1, pad=28, is_dark=True):
            continue
        # Real black foam block has a genuinely dark core (p20_gray <= 45), rejecting soft grey floor cast shadows!
        p20_gray = float(np.percentile(gray[ys, xs], 20))
        if p20_gray > (50.0 if dist > 1.50 else 44.0) * lscale:
            continue
        # Reject power bricks / cable bundles sitting flush below the dark wall baseboard
        above_strip = gray[max(0, y0 - 24):max(0, y0 - 4), max(0, x0 - 8):min(W, x1 + 8)]
        if dist > 0.44 and above_strip.size >= 24 and float((above_strip < 68.0 * lscale).mean()) > 0.28:
            continue
        ry0, ry1 = max(0, y0 - 16), min(H, y1 + 16)
        rx0, rx1 = max(0, x0 - 16), min(W, x1 + 16)
        ring_mask = np.ones((ry1 - ry0, rx1 - rx0), dtype=bool)
        ring_mask[y0 - ry0:y1 - ry0, x0 - rx0:x1 - rx0] = False
        ring_pixels = gray[ry0:ry1, rx0:rx1][ring_mask]
        if len(ring_pixels) < 30:
            continue
        # Reject wall baseboards / chair clusters that have lots of neighboring dark pixels in the outer ring
        if float((ring_pixels < 78).mean()) > 0.18:
            continue
        ring_gray = float(np.median(ring_pixels))
        mean_gray = float(np.mean(gray[ys, xs]))
        contrast = ring_gray - mean_gray
        if contrast < (34.0 if dist > 1.70 else 38.0):
            continue

        score = fill * min(contrast, 120.0) * max(12.0, 72.0 - mean_gray) * (min(area, 650) ** 0.6) / (
            (aspect ** 0.6) * (0.40 + dist)
        )
        if score > 0.0:
            best_black = {
                "visible": True,
                "kind": "black_block",
                "label_cn": "黑色方块",
                "source": "head_rgb_ray",
                "uv": [round(u, 1), round(v, 1)],
                "area": int(area),
                "xyz_chassis_m": [round(float(xyz[0]), 4), round(float(xyz[1]), 4), 0.022],
                "distance_m": round(dist, 4),
                "score": round(score, 2),
                "lighting_scale": round(lscale, 2),
            }
            black_cands.append(best_black)

    # --- 2) Floor White Paper Ball (`white_paper`) ---
    # Local background suppression: subtract 31x31 box-filtered floor level via strided/downsampled median estimate
    r_f = rgb[:, :, 0].astype(np.float32)
    b_f = rgb[:, :, 2].astype(np.float32)
    sat = hsv[:, :, 1]
    # Downsample 8x to build a smooth local floor brightness field
    ds = 8
    g_small = gray[::ds, ::ds]
    sh, sw = g_small.shape
    bg_small = np.empty_like(g_small)
    for iy in range(sh):
        y_a, y_b = max(0, iy - 2), min(sh, iy + 3)
        for ix in range(sw):
            x_a, x_b = max(0, ix - 2), min(sw, ix + 3)
            bg_small[iy, ix] = np.median(g_small[y_a:y_b, x_a:x_b])
    bg_full = np.repeat(np.repeat(bg_small, ds, axis=0), ds, axis=1)[:H, :W]

    # Keep strict arm/corner self-masking for white_paper too (NEVER unmask bottom-left where Left Arm B's white shell sits!)
    bright_white_raw = (
        roi
        & (gray >= min(232.0, 158.0 * lscale))
        & ((gray - bg_full) >= 13.0)
        & (sat <= 62)
        & ((r_f - b_f) <= 9.0)
    )
    # Merge adjacent bright facets separated by thin crinkle shadow creases on small far-range paper balls (1.1-2.8 m)
    bright_white_merged = _dilate_3x3(bright_white_raw) & roi
    paper_cands = []
    for area_m, u, v, bw, bh, ys_m, xs_m in _cc_candidates(bright_white_merged, min_area=12):
        # True bright-facet pixel count inside this merged paper-ball cluster
        raw_sel = bright_white_raw[ys_m, xs_m]
        area = int(raw_sel.sum())
        if area < 6:
            continue
        ys = ys_m[raw_sel]
        xs = xs_m[raw_sel]
        u = float(xs.mean())
        v = float(ys.mean())
        x0, x1 = int(xs.min()), int(xs.max()) + 1
        y0, y1 = int(ys.min()), int(ys.max()) + 1
        bw = max(1, x1 - x0)
        bh = max(1, y1 - y0)

        if _uv_inside_bbox(u, v, bin_bbox, pad=8):
            continue
        if _ray_hits_self_or_wire(u, v, gimbal_pan=gimbal_pan, gimbal_tilt=gimbal_tilt):
            continue
        # Reject white 4-pin JST wire connector plug attached to either green wrist camera bracket!
        if green_pts is not None:
            d2_min = float(((green_pts[:, 0] - u) ** 2 + (green_pts[:, 1] - v) ** 2).min())
            if d2_min <= 118.0 ** 2:
                continue
        xyz = mcl.head_uv_to_chassis_xyz(u, v, target_z_m=0.030, gimbal_pan=gimbal_pan, gimbal_tilt=gimbal_tilt)
        if xyz is None:
            continue
        if (-0.28 <= xyz[0] <= 0.215) and (-0.27 <= xyz[1] <= 0.27):
            continue
        if _point_inside_bin_xy(xyz, bin_det, margin_m=0.145):
            continue
        dist = float(math.hypot(xyz[0], xyz[1]))
        if not (0.24 <= dist <= 3.50):
            continue
        if dist > 1.45 and v < 0.18 * H:
            continue

        # Expected crumpled paper ball diameter ~4.5..7.5 cm (at far range, bright facets span >= 18% of ball width)
        exp_lin = mcl.HEAD_FX * 0.056 / max(0.28, dist)
        if not (max(3.0, 0.18 * exp_lin) <= max(bw, bh) <= max(22.0, 2.05 * exp_lin)):
            continue
        aspect = max(bw, bh) / max(1, min(bw, bh))
        fill = area / float(max(1, bw * bh))
        if aspect > 2.55 or fill < 0.18:
            continue

        # Reject robot's own folded white arm / finger tip clipped by the left/right frame borders
        if x0 <= int(W * 0.035) or x1 >= int(W * 0.94):
            continue
        # Reject bright clutter in the neighboring room seen THROUGH the glass partition (dark horizontal wall frame sits BELOW y1!)
        below_wall_p = gray[y1:min(H, y1 + 125), max(0, x0 - 10):min(W, x1 + 10)]
        if below_wall_p.shape[0] >= 8 and below_wall_p.shape[1] >= 8:
            if float((below_wall_p < 60.0 * min(1.05, lscale + 0.12)).mean(axis=1).max()) >= 0.46:
                continue
        if _enclosed_by_warm_box(x0, y0, x1, y1, pad=28, is_dark=False):
            continue
        # Neighborhood patch (includes crinkle folds & floor contact shadow) vs outer floor ring
        py0, py1 = max(0, y0 - 5), min(H, y1 + 13)
        px0, px1 = max(0, x0 - 7), min(W, x1 + 7)
        patch_g = gray[py0:py1, px0:px1]

        ry0, ry1 = max(0, y0 - 22), min(H, y1 + 22)
        rx0, rx1 = max(0, x0 - 22), min(W, x1 + 22)
        outer_mask = np.ones((ry1 - ry0, rx1 - rx0), dtype=bool)
        outer_mask[py0 - ry0:py1 - ry0, px0 - rx0:px1 - rx0] = False
        outer_g = gray[ry0:ry1, rx0:rx1][outer_mask]
        if len(outer_g) < 40:
            continue
        floor_med = float(np.median(outer_g))
        floor_iqr = float(np.percentile(outer_g, 80) - np.percentile(outer_g, 20))
        # Surrounding floor must be medium-grey and relatively uniform (scales down cleanly in dimmer afternoon light!)
        if not (min(102.0, 92.0 * lscale) <= floor_med <= 190.0) or floor_iqr > 28.0:
            continue
        if float((outer_g < 72.0).mean()) > 0.10:
            continue

        peak_bright = float(np.percentile(gray[ys, xs], 85)) - floor_med
        shadow_dip = floor_med - float(np.percentile(patch_g, 12))
        patch_std = float(patch_g.std())
        # Real 3D crumpled paper ball has both bright facets AND crinkle/cast shadow dip (rejects flat floor glare!)
        if peak_bright < 22.0 or (shadow_dip < 8.5 and patch_std < 15.0):
            continue
        # A raised white gripper finger / arm shell has strong texture (patch_std) but no floor contact shadow; real
        # crumpled paper on the floor always showed shadow_dip >= ~20 in field tests (false positive had 2.0).
        if shadow_dip < 6.0:
            continue

        cool_bonus = 1.25 if float(np.median(r_f[ys, xs] - b_f[ys, xs])) <= -4.0 else 1.0
        score = (
            fill
            * min(peak_bright, 75.0)
            * (1.0 + 0.04 * min(shadow_dip, 35.0))
            * cool_bonus
            * (min(area, 1200) ** 0.5)
            / ((aspect ** 0.5) * (0.35 + dist))
        )
        if score > 0.0:
            # Centroid of entire ball (bright facets + crinkle core inside py0:py1, px0:px1)
            u_ball = float(0.65 * u + 0.35 * (x0 + x1) * 0.5)
            v_ball = float(0.65 * v + 0.35 * (y0 + y1) * 0.5)
            xyz_b = mcl.head_uv_to_chassis_xyz(
                u_ball, v_ball, target_z_m=0.030, gimbal_pan=gimbal_pan, gimbal_tilt=gimbal_tilt
            )
            if xyz_b is None:
                xyz_b = xyz
            best_paper = {
                "visible": True,
                "kind": "white_paper",
                "label_cn": "白色纸团",
                "source": "head_rgb_ray",
                "uv": [round(u_ball, 1), round(v_ball, 1)],
                "area": int(area),
                "peak_bright": round(peak_bright, 1),
                "shadow_dip": round(shadow_dip, 1),
                "xyz_chassis_m": [round(float(xyz_b[0]), 4), round(float(xyz_b[1]), 4), 0.030],
                "distance_m": round(float(math.hypot(xyz_b[0], xyz_b[1])), 4),
                "score": round(score, 2),
                "lighting_scale": round(lscale, 2),
            }
            paper_cands.append(best_paper)

    # Mutual disambiguation between overlapping black_block & white_paper at the same floor spot:
    # - A black foam block with a thin white 3M side sticker has `bc.area >= 1.65 * pc.area` -> keep `black_block`, drop 3M sticker!
    # - A white crumpled paper ball casting a dark floor shadow underneath (`v_black >= v_paper` or `pc.area > bc.area / 1.65`)
    #   -> keep `white_paper`, drop its dark bottom contact shadow from `black_cands`!
    kept_paper = []
    drop_black_idx = set()
    for pc in paper_cands:
        suppressed_by_block = False
        for b_idx, bc in enumerate(black_cands):
            same_spot = (
                math.hypot(pc["uv"][0] - bc["uv"][0], pc["uv"][1] - bc["uv"][1]) <= 28.0
                or math.hypot(pc["xyz_chassis_m"][0] - bc["xyz_chassis_m"][0], pc["xyz_chassis_m"][1] - bc["xyz_chassis_m"][1]) <= 0.085
            )
            if not same_spot:
                continue
            if bc["area"] >= 1.65 * pc["area"] and not (bc["uv"][1] >= pc["uv"][1] + 4.0 and pc["area"] >= 20):
                suppressed_by_block = True
                break
            else:
                drop_black_idx.add(b_idx)
        if not suppressed_by_block:
            kept_paper.append(pc)

    kept_black = [bc for i, bc in enumerate(black_cands) if i not in drop_black_idx]
    items.extend(_top_n_nms(kept_black))
    items.extend(_top_n_nms(kept_paper))

    items.sort(key=lambda d: d["distance_m"])
    return items


def detect_close_blob(img, kind, prefer_uv=None, depth_m=None, gate_px=None, intr=None, arm_pos5=None, bot="A"):
    """2D close-range blob for the final wrist-camera visual servo (object 8-22 cm from lens).
    Returns {"uv", "area", "bbox_xyxy", "depth_m"} or None.
    Excludes gripper fingers, warm cardboard box interior shadows, and the white/black chassis bumper rim.
    """
    if img is None:
        return None
    rgb = np.asarray(img.convert("RGB")).astype(np.int16)
    hsv = np.asarray(img.convert("HSV"))
    gray = rgb.mean(axis=2)
    H, W = gray.shape
    excl = np.zeros((H, W), dtype=bool)
    excl[:10, :] = True
    if bot == "B":
        excl[int(H * 0.78):, int(W * 0.52):] = True           # bottom-right chassis bumper curve in Left Wrist
    else:
        excl[int(H * 0.78):, :int(W * 0.45)] = True           # bottom-left chassis bumper curve in Right Wrist
    if kind != "black_block":
        excl[int(H * 0.73):, int(W * 0.33):int(W * 0.525)] = True  # centered white fixed finger tip (u=211..336, v>=350)
        excl[int(H * 0.85):, int(W * 0.76):] = True                # bottom-right tip of open white moving finger

    r_ch, g_ch, b_ch = rgb[:, :, 0], rgb[:, :, 1], rgb[:, :, 2]
    warm = (r_ch >= 60) & ((r_ch - b_ch) >= 20) & ((r_ch - g_ch) >= 6)

    floor_pool = (~excl) & (~warm)
    med = float(np.median(gray[floor_pool])) if int(floor_pool.sum()) >= 400 else float(np.median(gray[~excl]))
    if kind == "black_block":
        m = (gray < min(70.0, 0.56 * med)) & (~warm)
    else:
        # Local 80x80 background illumination field so a paper ball inside the wrist's cast shadow (gray ~106 vs local
        # shadowed floor ~78, R-B <= -7) is detected just as cleanly as an unshadowed paper ball (gray ~175 vs 125)!
        ds = 16
        g_sm = gray[::ds, ::ds]
        sh, sw = g_sm.shape
        bg_sm = np.empty_like(g_sm)
        for iy in range(sh):
            ya, yb = max(0, iy - 2), min(sh, iy + 3)
            for ix in range(sw):
                xa, xb = max(0, ix - 2), min(sw, ix + 3)
                bg_sm[iy, ix] = np.median(g_sm[ya:yb, xa:xb])
        bg_loc = np.repeat(np.repeat(bg_sm, ds, axis=0), ds, axis=1)[:H, :W]
        rb_diff = r_ch - b_ch
        m = (
            (
                ((gray > med + 18.0) & (rb_diff <= 8))
                | (((gray - bg_loc) >= 13.5) & (gray >= 88.0) & (rb_diff <= -7))
            )
            & (hsv[:, :, 1] < 75)
            & (~warm)
        )
    m &= ~excl

    best, best_s = None, -1.0
    for area, u, v, bw, bh, ys, xs in _cc_candidates(m, min_area=160):
        x0, y0, x1, y1 = int(xs.min()), int(ys.min()), int(xs.max()) + 1, int(ys.max()) + 1
        # Reject left-border or extreme top-border background artifacts
        if x0 <= 3 or y0 <= 2:
            continue
        if area > 42000:
            continue
        aspect = max(bw, bh) / max(1.0, float(min(bw, bh)))
        fill = area / float(max(1, bw * bh))
        if aspect > 2.8 or fill < (0.40 if kind == "black_block" else 0.26):
            continue
        if prefer_uv is not None and math.hypot(u - prefer_uv[0], v - prefer_uv[1]) > (gate_px or 1e9):
            continue
        # Reject black bumper rubber strip: it always borders the bright white chassis top deck below/beside it!
        if kind == "black_block":
            by0, by1 = min(H, y1), min(H, y1 + 26)
            bx0, bx1 = max(0, x0 - 18), min(W, x1 + 18)
            below_patch = gray[by0:by1, bx0:bx1]
            if below_patch.size >= 40 and float((below_patch > 175.0).mean()) > 0.30:
                continue
            # Also reject dark inner shadow inside the cardboard trash box (surrounded by warm cardboard walls)
            ry0, ry1 = max(0, y0 - 16), min(H, y1 + 16)
            rx0, rx1 = max(0, x0 - 16), min(W, x1 + 16)
            if float(warm[ry0:ry1, rx0:rx1].mean()) > 0.25:
                continue
        s = float(area)
        if prefer_uv is not None:
            s /= 1.0 + math.hypot(u - prefer_uv[0], v - prefer_uv[1]) / 140.0
        if s > best_s:
            d = None
            if depth_m is not None:
                dv = depth_m[ys, xs]
                dv = dv[np.isfinite(dv) & (dv > 0.08) & (dv < 0.6)]
                if dv.size > 30:
                    d = float(np.median(dv))
            best_s = s
            best = {"uv": [float(u), float(v)], "area": int(area), "depth_m": d,
                    "bbox_xyxy": [x0, y0, x1, y1]}
    return best


def detect_wrist_rgb_scene(img, intr, arm_pos5, bot="A"):
    """Monocular calibrated RGB ray-to-floor detector when the wrist camera is an ordinary RGB module
    (no depth sensor, e.g. JoyandAI JYU2C-2083). Intersects optical rays with known floor/object Z-planes!
    """
    if img is None or intr is None or arm_pos5 is None:
        return {"trash_bin": {"visible": False}, "trash_items": []}
    base_ch = mcl.A_IN_CHASSIS if bot == "A" else mcl.B_IN_CHASSIS
    floor_ref_arm = ARM_A_FLOOR_Z if bot == "A" else ARM_B_FLOOR_Z
    src_name = "rwrist_rgb_ray" if bot == "A" else "lwrist_rgb_ray"

    rgb = np.asarray(img.convert("RGB"))
    hsv = np.asarray(img.convert("HSV"))
    gray = rgb.mean(axis=2)
    H, W = gray.shape

    arm = rkin.Arm(bot)
    raw_q = {str(i): int(arm_pos5[i - 1]) for i in range(1, 6)}
    if bot == "B" and int(arm_pos5[0]) < 1550:
        raw_q["1"] = int(arm_pos5[0]) + 960
    pc, Rc = arm.cam(raw_q)

    # Mask robot's own white gripper finger at bottom-center and bottom white chassis deck
    self_mask = np.zeros((H, W), dtype=bool)
    self_mask[:10, :] = True
    self_mask[int(H * 0.72):, int(W * 0.28):int(W * 0.62)] = True
    self_mask[int(H * 0.80):, :] = True
    roi = ~self_mask

    def _ray_to_z(u_px, v_px, z_arm_m):
        ray_c = np.array([(float(u_px) - intr["cx"]) / intr["fx"], (float(v_px) - intr["cy"]) / intr["fy"], 1.0], dtype=float)
        ray_a = Rc @ ray_c
        if ray_a[2] >= -0.04:
            return None
        t = (z_arm_m - float(pc[2])) / float(ray_a[2])
        if not (0.08 <= t <= 1.25):
            return None
        p_arm = pc + t * ray_a
        p_ch = base_ch + p_arm
        if p_ch[0] < 0.17 or p_ch[0] > 1.25 or abs(p_ch[1]) > 0.80:
            return None
        xyz_cam = (Rc.T @ (p_arm - pc)) / arm.S
        return xyz_cam, p_arm, p_ch

    # --- A) Warm cardboard trash bin (`trash_bin`) ---
    r_ch = rgb[:, :, 0].astype(np.int16)
    g_ch = rgb[:, :, 1].astype(np.int16)
    b_ch = rgb[:, :, 2].astype(np.int16)
    warm = roi & (r_ch >= 62) & ((r_ch - b_ch) >= 22) & ((r_ch - g_ch) >= 6)
    bin_det = {"visible": False}
    best_bin_score = -1.0
    for area, u_m, v_m, bw, bh, ys, xs in _cc_candidates(warm, min_area=550):
        x0, x1 = int(xs.min()), int(xs.max()) + 1
        y0, y1 = int(ys.min()), int(ys.max()) + 1
        if max(bw, bh) < 55:
            continue
        comp_g = gray[ys, xs]
        cav = comp_g <= np.percentile(comp_g, 42)
        u_c = float(xs[cav].mean()) if int(cav.sum()) >= 60 else u_m
        v_c = float(ys[cav].mean()) if int(cav.sum()) >= 60 else v_m
        hit = _ray_to_z(u_c, v_c, floor_ref_arm + 0.055)
        if hit is None:
            continue
        xyz_cam, p_arm, p_ch = hit
        score = float(area)
        if score > best_bin_score:
            best_bin_score = score
            bin_det = {
                "visible": True,
                "kind": "trash_bin",
                "source": src_name,
                "uv": [round(u_c, 1), round(v_c, 1)],
                "bbox_xyxy": [x0, y0, x1, y1],
                "pixels": int(area),
                "xyz_cam_m": [round(float(xyz_cam[0]), 4), round(float(xyz_cam[1]), 4), round(float(xyz_cam[2]), 4)],
                "xyz_arm_m": [round(float(p_arm[0]), 4), round(float(p_arm[1]), 4), round(float(p_arm[2]), 4)],
                "xyz_chassis_m": [round(float(p_ch[0]), 4), round(float(p_ch[1]), 4), 0.060],
                "rim_z_arm_m": round(float(floor_ref_arm + 0.110), 4),
                "rim_height_m": 0.110,
                "floor_z_arm_m": round(floor_ref_arm, 4),
                "distance_m": round(float(math.hypot(p_ch[0], p_ch[1])), 4),
            }

    bin_bbox = bin_det.get("bbox_xyxy") if bin_det.get("visible") else None
    lscale = _lighting_scale(gray, roi)
    items = []

    # --- B) Black Block (`black_block`, floor Z + 2.2 cm) ---
    dark = roi & (gray < 68.0 * lscale) & ((gray < 42.0 * lscale) | (hsv[:, :, 1] < 110))
    black_cands = []
    for area, u_c, v_c, bw, bh, ys, xs in _cc_candidates(dark, min_area=90):
        if _uv_inside_bbox(u_c, v_c, bin_bbox, pad=8):
            continue
        if max(bw, bh) > 180 or max(bw, bh) / max(1, min(bw, bh)) > 3.8 or (area / float(bw * bh)) < 0.30:
            continue
        hit = _ray_to_z(u_c, v_c, floor_ref_arm + 0.022)
        if hit is None:
            continue
        xyz_cam, p_arm, p_ch = hit
        if _point_inside_bin_xy(p_ch, bin_det, margin_m=0.14):
            continue
        x0, x1 = max(0, int(xs.min()) - 14), min(W, int(xs.max()) + 15)
        y0, y1 = max(0, int(ys.min()) - 14), min(H, int(ys.max()) + 15)
        ring = gray[y0:y1, x0:x1]
        if float(np.median(ring)) - float(np.mean(gray[ys, xs])) < 35.0:
            continue
        black_cands.append({
            "visible": True, "kind": "black_block", "label_cn": "黑色方块", "source": src_name,
            "pixels": int(area), "uv": [round(u_c, 1), round(v_c, 1)],
            "xyz_cam_m": [round(float(xyz_cam[0]), 4), round(float(xyz_cam[1]), 4), round(float(xyz_cam[2]), 4)],
            "xyz_arm_m": [round(float(p_arm[0]), 4), round(float(p_arm[1]), 4), round(float(p_arm[2]), 4)],
            "xyz_chassis_m": [round(float(p_ch[0]), 4), round(float(p_ch[1]), 4), 0.022],
            "protrusion_mm": 35.0, "height_above_floor_mm": 35.0,
            "distance_m": round(float(math.hypot(p_ch[0], p_ch[1])), 4),
            "score": round(float(area), 2),
        })
    raw_blacks = _top_n_nms(black_cands)

    # --- C) White Paper Ball (`white_paper`, floor Z + 3.0 cm) ---
    sat = hsv[:, :, 1]
    r_f = rgb[:, :, 0].astype(np.float32)
    b_f = rgb[:, :, 2].astype(np.float32)
    ds = 16
    g_sm = gray[::ds, ::ds]
    sh, sw = g_sm.shape
    bg_sm = np.empty_like(g_sm)
    for iy in range(sh):
        ya, yb = max(0, iy - 2), min(sh, iy + 3)
        for ix in range(sw):
            xa, xb = max(0, ix - 2), min(sw, ix + 3)
            bg_sm[iy, ix] = np.median(g_sm[ya:yb, xa:xb])
    bg_loc = np.repeat(np.repeat(bg_sm, ds, axis=0), ds, axis=1)[:H, :W]
    white = (
        roi
        & (~warm)
        & (gray >= min(228.0, 156.0 * lscale))
        & ((gray - bg_loc) >= 15.0)
        & (sat <= 64)
        & ((r_f - b_f) <= 9.0)
    )
    paper_cands = []
    for area, u_c, v_c, bw, bh, ys, xs in _cc_candidates(white, min_area=130):
        if _uv_inside_bbox(u_c, v_c, bin_bbox, pad=8):
            continue
        if max(bw, bh) > 220 or max(bw, bh) / max(1, min(bw, bh)) > 2.8:
            continue
        hit = _ray_to_z(u_c, v_c, floor_ref_arm + 0.030)
        if hit is None:
            continue
        xyz_cam, p_arm, p_ch = hit
        if _point_inside_bin_xy(p_ch, bin_det, margin_m=0.14):
            continue
        x0, x1 = max(0, int(xs.min()) - 18), min(W, int(xs.max()) + 19)
        y0, y1 = max(0, int(ys.min()) - 18), min(H, int(ys.max()) + 19)
        fl_med = float(np.median(gray[y0:y1, x0:x1]))
        if float(np.percentile(gray[ys, xs], 85)) - fl_med < 18.0:
            continue
        paper_cands.append({
            "visible": True, "kind": "white_paper", "label_cn": "白色纸团", "source": src_name,
            "pixels": int(area), "uv": [round(u_c, 1), round(v_c, 1)],
            "xyz_cam_m": [round(float(xyz_cam[0]), 4), round(float(xyz_cam[1]), 4), round(float(xyz_cam[2]), 4)],
            "xyz_arm_m": [round(float(p_arm[0]), 4), round(float(p_arm[1]), 4), round(float(p_arm[2]), 4)],
            "xyz_chassis_m": [round(float(p_ch[0]), 4), round(float(p_ch[1]), 4), 0.030],
            "protrusion_mm": 42.0, "height_above_floor_mm": 42.0,
            "distance_m": round(float(math.hypot(p_ch[0], p_ch[1])), 4),
            "score": round(float(area), 2),
        })
    raw_papers = _top_n_nms(paper_cands)

    drop_b = set()
    kept_p = []
    for p in raw_papers:
        sup = False
        for bi, b in enumerate(raw_blacks):
            if _xy_dist(p["xyz_chassis_m"], b["xyz_chassis_m"]) <= 0.065:
                if b["pixels"] >= 1.65 * p["pixels"]:
                    sup = True
                    break
                drop_b.add(bi)
        if not sup:
            kept_p.append(p)
    items.extend([b for bi, b in enumerate(raw_blacks) if bi not in drop_b])
    items.extend(kept_p)
    items.sort(key=lambda d: d["distance_m"])
    return {"trash_bin": bin_det, "trash_items": items, "floor_z_arm_m": round(floor_ref_arm, 4)}


def detect_wrist_scene_3d(img, depth_m, intr, arm_pos5, bot="A", max_depth_m=1.25):
    """3D stereo RGB-D multi-object detector for Right Wrist (`bot='A'`) or Left Wrist (`bot='B'`).
    Automatically falls back to calibrated monocular RGB ray-floor detection (`detect_wrist_rgb_scene`)
    when the wrist camera is an ordinary RGB camera (`depth_m` missing or all-zero).
    """
    if img is None or intr is None or arm_pos5 is None:
        return {"trash_bin": {"visible": False}, "trash_items": []}
    if depth_m is None or float(np.max(depth_m)) <= 0.0:
        return detect_wrist_rgb_scene(img, intr, arm_pos5, bot=bot)

    base_ch = mcl.A_IN_CHASSIS if bot == "A" else mcl.B_IN_CHASSIS
    floor_ref_arm = ARM_A_FLOOR_Z if bot == "A" else ARM_B_FLOOR_Z
    src_name = "rwrist_rgbd_3d" if bot == "A" else "lwrist_rgbd_3d"

    rgb = np.asarray(img.convert("RGB"))
    hsv = np.asarray(img.convert("HSV"))
    gray = rgb.mean(axis=2)
    H, W = gray.shape

    valid_d = (depth_m >= 0.14) & (depth_m <= max_depth_m) & np.isfinite(depth_m)
    self_mask = np.zeros((H, W), dtype=bool)
    self_mask[:12, :] = True
    # Camera & gripper are rigidly mounted on link 5: open/closed jaws sit at y >= 0.79*H, bumper at y >= 0.81*H
    self_mask[int(H * 0.75):, :] = True
    valid_d = valid_d & (~self_mask)

    arm = rkin.Arm(bot)
    raw_q = {str(i): int(arm_pos5[i - 1]) for i in range(1, 6)}
    if bot == "B" and int(arm_pos5[0]) < 1550:
        # Physical Left Arm B has J1 forward zero at ~1038 (offset by +960 ticks from rkin's mid['1']=1999.5)
        raw_q["1"] = int(arm_pos5[0]) + 960
    pc, Rc = arm.cam(raw_q)

    # Full 2x-downsampled 3D point cloud in arm frame + robust 3D tilted floor-plane fit z = a*X + b*Y + c
    d2 = depth_m[::2, ::2]
    v2 = valid_d[::2, ::2]
    h2, w2 = d2.shape
    ys2, xs2 = np.mgrid[0:H:2, 0:W:2]
    xc2 = (xs2 - intr["cx"]) * d2 / intr["fx"]
    yc2 = (ys2 - intr["cy"]) * d2 / intr["fy"]
    pts_arm2 = np.zeros((h2, w2, 3), dtype=float)
    r2 = rgb[::2, ::2, 0].astype(np.int16)
    g2 = rgb[::2, ::2, 1].astype(np.int16)
    b2 = rgb[::2, ::2, 2].astype(np.int16)
    gray2 = gray[::2, ::2]
    sat2 = hsv[::2, ::2, 1]
    warm2 = v2 & (r2 >= 62) & ((r2 - b2) >= 22) & ((r2 - g2) >= 6)

    plane_coef = None
    if int(v2.sum()) >= 40:
        pts_arm2[v2] = pc[None, :] + (np.stack([xc2[v2], yc2[v2], d2[v2]], axis=1) * arm.S) @ Rc.T
        low_candidates = pts_arm2[v2][:, 2]
        low_floor = low_candidates[(low_candidates >= floor_ref_arm - 0.06) & (low_candidates <= floor_ref_arm + 0.06)]
        est_floor_z = float(np.percentile(low_floor, 25)) if len(low_floor) >= 80 else floor_ref_arm

        # Fit 3D support plane z_floor(X, Y) = a*X + b*Y + c so wrist roll/pitch slope (~9-10 deg) never merges floor with objects!
        seed_mask = (
            v2
            & (~warm2)
            & (pts_arm2[:, :, 2] >= floor_ref_arm - 0.065)
            & (pts_arm2[:, :, 2] <= floor_ref_arm + 0.115)
        )
        if int(seed_mask.sum()) >= 120:
            Ps = pts_arm2[seed_mask]
            A_mat = np.c_[Ps[:, 0], Ps[:, 1], np.ones(len(Ps))]
            try:
                coef, _, _, _ = np.linalg.lstsq(A_mat, Ps[:, 2], rcond=None)
                inl_count = len(Ps)
                for _ in range(5):
                    res = Ps[:, 2] - (A_mat @ coef)
                    med_r = float(np.percentile(res, 30))
                    inl = (res >= med_r - 0.015) & (res <= med_r + 0.012)
                    inl_count = int(inl.sum())
                    if inl_count < 100:
                        break
                    coef, _, _, _ = np.linalg.lstsq(A_mat[inl], Ps[inl, 2], rcond=None)
                if inl_count >= 100 and float(math.hypot(coef[0], coef[1])) <= 0.42:
                    z_at_ref = float(coef[0] * 0.25 + coef[1] * (-0.05 if bot == "A" else 0.05) + coef[2])
                    if abs(z_at_ref - floor_ref_arm) <= 0.095:
                        plane_coef = coef
                        est_floor_z = z_at_ref
            except Exception:
                plane_coef = None
    else:
        est_floor_z = floor_ref_arm

    if plane_coef is not None:
        z_floor2 = plane_coef[0] * pts_arm2[:, :, 0] + plane_coef[1] * pts_arm2[:, :, 1] + plane_coef[2]
    else:
        z_floor2 = np.full((h2, w2), est_floor_z, dtype=float)
    h_plane2 = np.where(v2, pts_arm2[:, :, 2] - z_floor2, 0.0)

    # --- A) 3D Open Cardboard Trash Bin (`trash_bin`) ---
    bin_det = {"visible": False}
    best_bin_score = -1.0
    for area_ds, u_ds, v_ds, bw_ds, bh_ds, ys_ds, xs_ds in _cc_candidates(warm2, min_area=180):
        pts_b = pts_arm2[ys_ds, xs_ds]
        z_heights = h_plane2[ys_ds, xs_ds]
        rim_h = float(np.percentile(z_heights, 90))
        low_h = float(np.percentile(z_heights, 20))
        # Open cardboard trash box has 7..16.5 cm tall walls/flaps and a deeper inner cavity (or top rim view)
        if not (0.065 <= rim_h <= 0.175):
            continue
        p_med_arm = np.median(pts_b, axis=0)
        p_med_ch = base_ch + p_med_arm
        if p_med_ch[0] > 1.35 or abs(p_med_ch[1]) > 0.85:
            continue

        # Inner cavity center: warm pixels inside the box whose 3D height is near the cavity bottom (< rim_h - 3.5 cm)
        # OR darker interior pixels
        comp_gray = gray2[ys_ds, xs_ds]
        cav_sel = (z_heights <= rim_h - 0.032) | (comp_gray <= np.percentile(comp_gray, 42))
        if int(cav_sel.sum()) >= 35:
            pts_cav = pts_b[cav_sel]
            u_c = float(xs_ds[cav_sel].mean() * 2.0)
            v_c = float(ys_ds[cav_sel].mean() * 2.0)
        else:
            pts_cav = pts_b
            u_c, v_c = u_ds * 2.0, v_ds * 2.0

        p_cav_arm = np.median(pts_cav, axis=0)
        p_cav_ch = base_ch + p_cav_arm
        z_cam_cav = float(np.median(d2[ys_ds, xs_ds]))
        xc_cav = (u_c - intr["cx"]) * z_cam_cav / intr["fx"]
        yc_cav = (v_c - intr["cy"]) * z_cam_cav / intr["fy"]

        score = float(area_ds) * (1.4 if (rim_h - low_h) >= 0.035 else 1.0)
        if score > best_bin_score:
            best_bin_score = score
            bin_det = {
                "visible": True,
                "kind": "trash_bin",
                "source": src_name,
                "uv": [round(u_c, 1), round(v_c, 1)],
                "bbox_xyxy": [int(xs_ds.min() * 2), int(ys_ds.min() * 2), int(xs_ds.max() * 2 + 2), int(ys_ds.max() * 2 + 2)],
                "pixels": int(area_ds * 4),
                "xyz_cam_m": [round(xc_cav, 4), round(yc_cav, 4), round(z_cam_cav, 4)],
                "xyz_arm_m": [round(float(p_cav_arm[0]), 4), round(float(p_cav_arm[1]), 4), round(float(p_cav_arm[2]), 4)],
                "xyz_chassis_m": [round(float(p_cav_ch[0]), 4), round(float(p_cav_ch[1]), 4), round(rim_h * 0.5, 4)],
                "rim_z_arm_m": round(float(est_floor_z + rim_h), 4),
                "rim_height_m": round(rim_h, 4),
                "floor_z_arm_m": round(est_floor_z, 4),
                "distance_m": round(float(math.hypot(p_cav_ch[0], p_cav_ch[1])), 4),
            }

    bin_bbox = bin_det.get("bbox_xyxy") if bin_det.get("visible") else None
    items = []

    def _eval_3d_candidates(mask2, kind, label_cn, min_protrusion_m, max_protrusion_m, check_fn=None):
        cands = []
        for area_ds, u_ds, v_ds, bw_ds, bh_ds, ys_ds, xs_ds in _cc_candidates(mask2, min_area=12):
            u_c, v_c = u_ds * 2.0, v_ds * 2.0
            if _uv_inside_bbox(u_c, v_c, bin_bbox, pad=10):
                continue
            bx0, bx1 = int(xs_ds.min()), int(xs_ds.max()) + 1
            by0, by1 = int(ys_ds.min()), int(ys_ds.max()) + 1
            w_strips = [
                warm2[max(0, by0 - 16):by0, bx0:bx1],
                warm2[by1:min(h2, by1 + 16), bx0:bx1],
                warm2[by0:by1, max(0, bx0 - 16):bx0],
                warm2[by0:by1, bx1:min(w2, bx1 + 16)],
            ]
            if sum(1 for ws in w_strips if ws.size >= 8 and float(ws.mean()) >= 0.16) >= 2:
                continue
            area = area_ds * 4
            z_obj = float(np.median(d2[ys_ds, xs_ds]))
            obj_diam = 0.034 if kind == "black_block" else 0.052
            exp_area = (intr["fx"] * obj_diam / max(0.15, z_obj)) ** 2
            max_px_cap = 11500 if kind == "white_paper" else 22000
            if not (max(40, int(0.10 * exp_area)) <= area <= min(max_px_cap, max(1600, int(4.2 * exp_area)))):
                continue
            aspect = max(bw_ds, bh_ds) / max(1, min(bw_ds, bh_ds))
            fill = area_ds / float(bw_ds * bh_ds)
            if aspect > 3.2 or fill < 0.28:
                continue

            pts_obj = pts_arm2[ys_ds, xs_ds]
            p_arm = np.array([
                float(np.median(pts_obj[:, 0])),
                float(np.median(pts_obj[:, 1])),
                float(np.percentile(pts_obj[:, 2], 82)),
            ])
            p_ch = base_ch + np.array([p_arm[0], p_arm[1], 0.0])
            if (-0.24 <= p_ch[0] <= 0.175) and (-0.25 <= p_ch[1] <= 0.25):
                continue
            if p_ch[0] > 1.35 or abs(p_ch[1]) > 0.85:
                continue
            if _point_inside_bin_xy(p_ch, bin_det, margin_m=0.145):
                continue

            # Local support ring in 2x grid
            pad2 = max(7, int(round(14 * 0.24 / max(0.18, z_obj))))
            y0, y1 = max(0, int(ys_ds.min()) - pad2), min(h2, int(ys_ds.max()) + pad2 + 1)
            x0, x1 = max(0, int(xs_ds.min()) - pad2), min(w2, int(xs_ds.max()) + pad2 + 1)
            ring = v2[y0:y1, x0:x1].copy()
            ring[int(ys_ds.min()) - y0:int(ys_ds.max()) - y0 + 1, int(xs_ds.min()) - x0:int(xs_ds.max()) - x0 + 1] = False
            # Exclude warm box walls from floor support ring so an item sitting RIGHT NEXT to the box still measures true floor!
            ring = ring & (~warm2[y0:y1, x0:x1])
            if int(ring.sum()) < 16:
                continue
            ry, rx = np.nonzero(ring)
            obj_h_vals = h_plane2[ys_ds, xs_ds]
            ring_h_vals = h_plane2[ry + y0, rx + x0]
            height_above_floor_m = float(np.percentile(obj_h_vals, 85))
            ring_h_ref = float(np.percentile(ring_h_vals, 35))
            protrusion_m = float(height_above_floor_m - ring_h_ref)
            z_support = float(np.median(z_floor2[ys_ds, xs_ds]) + ring_h_ref)
            if not (min_protrusion_m <= protrusion_m <= max_protrusion_m):
                continue
            if not (0.008 <= height_above_floor_m <= 0.20):
                continue

            if check_fn is not None and not check_fn(ys_ds, xs_ds, ry + y0, rx + x0):
                continue

            x_cam = (u_c - intr["cx"]) * z_obj / intr["fx"]
            y_cam = (v_c - intr["cy"]) * z_obj / intr["fy"]
            score = fill * min(area, 5500) * (1.0 + 10.0 * min(protrusion_m, 0.06)) / (aspect ** 0.7)
            if score > 0.0:
                cands.append({
                    "visible": True,
                    "kind": kind,
                    "label_cn": label_cn,
                    "source": src_name,
                    "pixels": int(area),
                    "uv": [round(u_c, 1), round(v_c, 1)],
                    "xyz_cam_m": [round(x_cam, 4), round(y_cam, 4), round(z_obj, 4)],
                    "xyz_arm_m": [round(float(p_arm[0]), 4), round(float(p_arm[1]), 4), round(float(p_arm[2]), 4)],
                    "xyz_chassis_m": [
                        round(float(p_ch[0]), 4),
                        round(float(p_ch[1]), 4),
                        round(max(0.015, height_above_floor_m), 4),
                    ],
                    "support_z_arm_m": round(z_support, 4),
                    "protrusion_mm": round(protrusion_m * 1000.0, 1),
                    "height_above_floor_mm": round(height_above_floor_m * 1000.0, 1),
                    "distance_m": round(float(math.hypot(p_ch[0], p_ch[1])), 4),
                    "score": round(score, 2),
                })
        return _top_n_nms(cands)

    # --- B) 3D Black Block (`black_block`, horizontal or standing upright up to 12.5 cm) ---
    dark2 = v2 & (gray2 < 64) & ((gray2 < 40) | (sat2 < 110))
    raw_blacks = _eval_3d_candidates(dark2, "black_block", "黑色方块", 0.008, 0.125)

    # --- C) 3D White Paper Ball (`white_paper`, up to 12.5 cm) ---
    protruding2 = v2 & (h_plane2 >= 0.013) & (~warm2)
    white2 = protruding2 & (gray2 >= 105) & (sat2 <= 64) & ((r2 - b2) <= 8)

    def _check_paper_vs_floor(ys_ds, xs_ds, ry_f, rx_f):
        obj_p85 = float(np.percentile(gray2[ys_ds, xs_ds], 85))
        fl_med = float(np.median(gray2[ry_f, rx_f]))
        rb_med = float(np.median(r2[ys_ds, xs_ds] - b2[ys_ds, xs_ds]))
        return (obj_p85 >= fl_med + 7.0) and (rb_med <= 6.0)

    raw_papers = _eval_3d_candidates(white2, "white_paper", "白色纸团", 0.013, 0.125, check_fn=_check_paper_vs_floor)
    # Disambiguate 3D paper ball shadow vs 3M sticker on black block
    drop_b3 = set()
    kept_p3 = []
    for p3 in raw_papers:
        sup = False
        for bi, b3 in enumerate(raw_blacks):
            if _xy_dist(p3["xyz_chassis_m"], b3["xyz_chassis_m"]) <= 0.065:
                if b3["pixels"] >= 1.65 * p3["pixels"]:
                    sup = True
                    break
                drop_b3.add(bi)
        if not sup:
            kept_p3.append(p3)
    items.extend([b3 for bi, b3 in enumerate(raw_blacks) if bi not in drop_b3])
    items.extend(kept_p3)

    items.sort(key=lambda d: d["distance_m"])
    return {"trash_bin": bin_det, "trash_items": items, "floor_z_arm_m": round(est_floor_z, 4)}


def observe_clean_scene(arm_a_pos5, gim_pan, gim_tilt, arm_b_pos5=None, fresh=False):
    """Parallel 3-camera fetch + multi-object fusion returning:
      - `trash_items`: deduplicated list of floor trash items (`black_block`, `white_paper`) outside the bin
      - `trash_bin`: fused open cardboard trash bin (`rwrist_rgbd_3d` > `lwrist_rgbd_3d` > `head_rgb_ray`)
      - `front_clearance`: dual-wrist 3D obstacle check
      - `raw_bundle`: raw frames & depth maps for snapshots or instant grasp handoff
    """
    def _call_retry(fn, *a):
        try:
            return fn(*a)
        except Exception:
            time.sleep(0.35)
            return fn(*a)

    with ThreadPoolExecutor(max_workers=3) as pool:
        f_head = pool.submit(_call_retry, mcl.fetch_head_rgb, 4, bool(fresh))
        f_rw = pool.submit(_call_retry, mcl.fetch_rwrist_rgbd, 4, bool(fresh))
        f_lw = pool.submit(_call_retry, fetch_lwrist_rgbd_fresh, 4, bool(fresh)) if arm_b_pos5 is not None else None

        bundle = {}
        try:
            bundle["head_im"], bundle["head_jpg"] = f_head.result()
        except Exception as exc:
            bundle["head_im"], bundle["head_jpg"], bundle["head_err"] = None, None, str(exc)

        try:
            bundle["rwrist"] = f_rw.result()
        except Exception as exc:
            bundle["rwrist"], bundle["rwrist_err"] = None, str(exc)

        if f_lw is not None:
            try:
                bundle["lwrist"] = f_lw.result()
            except Exception as exc:
                bundle["lwrist"], bundle["lwrist_err"] = None, str(exc)
        else:
            bundle["lwrist"], bundle["lwrist_err"] = None, "left_arm_disabled"

    head_bin = detect_head_trash_bin(bundle.get("head_im"), gimbal_pan=gim_pan, gimbal_tilt=gim_tilt)
    rw_scene = (
        detect_wrist_scene_3d(bundle["rwrist"][0], bundle["rwrist"][2], bundle["rwrist"][3], arm_a_pos5, bot="A")
        if bundle.get("rwrist") is not None
        else {"trash_bin": {"visible": False}, "trash_items": []}
    )
    lw_scene = (
        detect_wrist_scene_3d(bundle["lwrist"][0], bundle["lwrist"][2], bundle["lwrist"][3], arm_b_pos5, bot="B")
        if (bundle.get("lwrist") is not None and arm_b_pos5 is not None)
        else {"trash_bin": {"visible": False}, "trash_items": []}
    )

    # Fuse trash bin (prefer 3D stereo wrist cavity center when in range, else head camera)
    fused_bin = {"visible": False}
    for cand in (rw_scene["trash_bin"], lw_scene["trash_bin"], head_bin):
        if cand and cand.get("visible"):
            fused_bin = dict(cand)
            if head_bin.get("visible") and cand is not head_bin:
                fused_bin["head_confirmed"] = True
                fused_bin["head_uv"] = head_bin["uv"]
            break

    head_items = detect_head_trash_items(
        bundle.get("head_im"),
        gimbal_pan=gim_pan,
        gimbal_tilt=gim_tilt,
        bin_det=head_bin if head_bin.get("visible") else fused_bin,
    )

    # Position-based fusion of head + right wrist + left wrist (multiple objects per kind, cross-camera confirmation)
    fused_items = fuse_trash_items([rw_scene["trash_items"], lw_scene["trash_items"], head_items], fused_bin)

    excl_xy = fused_items[0]["xyz_chassis_m"][:2] if fused_items else (
        fused_bin["xyz_chassis_m"][:2] if fused_bin.get("visible") else None
    )
    rw_clr = (
        mcl.check_front_obstacle_clearance(bundle["rwrist"][2], bundle["rwrist"][3], arm_a_pos5, bot="A", exclude_xy_chassis=excl_xy)
        if bundle.get("rwrist") is not None
        else {"clear": True, "nearest_obstacle_x_m": None}
    )
    arm_b_fk = (
        ([int(arm_b_pos5[0]) + 960] + [int(x) for x in arm_b_pos5[1:5]])
        if (arm_b_pos5 is not None and int(arm_b_pos5[0]) < 1550)
        else arm_b_pos5
    )
    lw_clr = (
        mcl.check_front_obstacle_clearance(bundle["lwrist"][2], bundle["lwrist"][3], arm_b_fk, bot="B", exclude_xy_chassis=excl_xy)
        if (bundle.get("lwrist") is not None and arm_b_fk is not None)
        else {"clear": True, "nearest_obstacle_x_m": None}
    )
    wall_clr = estimate_head_wall_clearance(bundle.get("head_im"), gimbal_pan=gim_pan, gimbal_tilt=gim_tilt)
    nearests = [c["nearest_obstacle_x_m"] for c in (rw_clr, lw_clr) if not c.get("clear", True) and c.get("nearest_obstacle_x_m") is not None]

    return {
        "trash_items": fused_items,
        "trash_bin": fused_bin,
        "head": {"trash_bin": head_bin, "trash_items": head_items},
        "rwrist": rw_scene,
        "lwrist": lw_scene,
        "rwrist_online": bundle.get("rwrist") is not None,
        "lwrist_online": bundle.get("lwrist") is not None,
        "wall_clearance": wall_clr,
        "front_clearance": {
            "clear": bool(rw_clr.get("clear", True) and lw_clr.get("clear", True)),
            "nearest_obstacle_x_m": min(nearests) if nearests else None,
            "rwrist": rw_clr,
            "lwrist": lw_clr,
        },
    }, bundle
