#!/usr/bin/env python3
"""tidy_perception.py: Route-A Hybrid Perception & Async Dual-Bus Camera Hub
for the 4-Item -> 2-Receptacle TidyBot Sorting Task on Adora Nano.

Target Items & Routing:
  1) `white_paper`  (白色纸团)   -> `black_trash_bin` (黑色垃圾桶)
  2) `water_bottle` (矿泉水瓶)   -> `black_trash_bin` (黑色垃圾桶)  [extracts cylinder principal axis yaw!]
  3) `black_block`  (黑色方块)   -> `blue_basket`     (浅蓝色篮筐)
  4) `paper_cup`    (印花纸杯)   -> `blue_basket`     (浅蓝色篮筐)  [bottom-contact Z=0 ray localization!]

Fixed Right-Side Receptacles & Visual Landmarks:
  A) `black_trash_bin` (高约 27.5 cm): Peach-orange top rim ring + pitch-black inner cavity + front white/red sticker.
  B) `blue_basket`     (高约  8.8 cm): Sky-blue perforated rectangular tray + front warm-grey clip-on handle bar.
"""
import io
import math
import sys
import threading
import time
import urllib.request
from pathlib import Path

# The Windows project keeps its optional vision wheels out of the shared interpreter.
# Use the adjacent project only, without searching arbitrary parent directories.
for _anc in Path(__file__).resolve().parents:
    _vision_lib = _anc / 'nano_sky' / 'session' / 'vision_lib'
    if _vision_lib.is_dir() and str(_vision_lib) not in sys.path:
        sys.path.append(str(_vision_lib))
        break

import cv2
import numpy as np
from PIL import Image

HERE = Path(__file__).resolve().parent
SKILL = HERE.parent
SKILLS_ROOT = SKILL.parent
for _cand in reversed([
    HERE,
    SKILL / "robot",
    SKILLS_ROOT / "nano-right-ground-grasp" / "robot",
    SKILLS_ROOT / "nano-mobile-grasp" / "scripts",
]):
    if _cand.is_dir() and str(_cand) not in sys.path:
        sys.path.insert(0, str(_cand))

import analytical_ik as aik  # noqa: E402
import multi_cam_locator as mcl  # noqa: E402

ITEM_TO_RECEPTACLE = {
    "blue_cloth": "blue_basket",
    "white_paper": "black_trash_bin",
    "water_bottle": "black_trash_bin",
    "black_block": "blue_basket",
    "paper_cup": "black_trash_bin",
}

ITEM_LABEL_CN = {
    "blue_cloth": "蓝色抹布",
    "white_paper": "白色纸团",
    "water_bottle": "矿泉水瓶",
    "black_block": "黑色方块",
    "paper_cup": "纸杯",
    "black_trash_bin": "黑色垃圾桶",
    "blue_basket": "浅蓝篮筐",
}

BLACK_BIN_RIM_Z_M = 0.270
BLUE_BASKET_RIM_Z_M = 0.088


# ---------------------------------------------------------------------------
# 1. Async 15 Hz Non-Blocking Dual-Bus Camera Hub (/frame/6 + /frame/14)
# ---------------------------------------------------------------------------
class CameraStreamHub:
    """Background frame puller for Head (/frame/6, USB Bus 2) and Right Wrist (/frame/14, USB Bus 1).
    Eliminates 0.5-1.2s per-step HTTP/RGB-D fallback stalls so visual servoing runs at 12-15 Hz.
    """

    def __init__(self):
        self.base_url = mcl.cam_preview_base()
        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._state = {
            "head": {"rgb": None, "jpg": None, "seq": -1, "ts": 0.0, "ok": False},
            "rwrist": {"rgb": None, "jpg": None, "seq": -1, "ts": 0.0, "ok": False, "raw_wh": (640, 480)},
        }
        self._threads = []

    def start(self):
        if self._threads:
            return self
        self._stop.clear()
        for name, slot in (("head", 6), ("rwrist", 14)):
            t = threading.Thread(target=self._worker, args=(name, slot), daemon=True)
            t.start()
            self._threads.append(t)
        # Wait up to 0.9s for initial frames
        t0 = time.monotonic()
        while time.monotonic() - t0 < 0.9:
            with self._lock:
                if self._state["head"]["rgb"] is not None and self._state["rwrist"]["rgb"] is not None:
                    break
            time.sleep(0.03)
        return self

    def stop(self):
        self._stop.set()

    def _worker(self, name, slot):
        op = urllib.request.build_opener(urllib.request.ProxyHandler({}))
        while not self._stop.is_set():
            if not self.base_url:
                self.base_url = mcl.cam_preview_base()
                if not self.base_url:
                    time.sleep(0.25)
                    continue
            try:
                resp = op.open(f"{self.base_url}/frame/{slot}", timeout=1.8)
                seq_hdr = resp.headers.get("X-Frame")
                seq = int(seq_hdr) if (seq_hdr and seq_hdr.isdigit()) else -1
                jpg = resp.read()
                with self._lock:
                    prev_seq = self._state[name]["seq"]
                if seq != -1 and seq == prev_seq and self._state[name]["rgb"] is not None:
                    time.sleep(0.095)
                    continue
                pil_im = Image.open(io.BytesIO(jpg)).convert("RGB")
                raw_wh = pil_im.size
                if raw_wh != (640, 480):
                    pil_im = pil_im.resize((640, 480), Image.Resampling.BILINEAR)
                rgb = np.asarray(pil_im, dtype=np.uint8)
                now = time.monotonic()
                with self._lock:
                    st = self._state[name]
                    st["rgb"] = rgb
                    st["jpg"] = jpg
                    st["seq"] = seq if seq != -1 else (st["seq"] + 1)
                    st["ts"] = now
                    st["ok"] = True
                    st.pop("last_error", None)
                    if name == "rwrist":
                        st["raw_wh"] = raw_wh
                time.sleep(0.105)
            except Exception as exc:
                with self._lock:
                    self._state[name]["last_error"] = type(exc).__name__
                    if time.monotonic() - self._state[name]["ts"] > 2.5:
                        self._state[name]["ok"] = False
                time.sleep(0.08)

    def snapshot(self, fresh=False, max_wait=1.35, min_advance=3):
        """Return `{"head_rgb", "head_jpg", "head_seq", "rwrist_rgb", "rwrist_jpg", "rwrist_seq", ...}`.
        If `fresh=True`, waits until `X-Frame` advances by `min_advance` frames (flushing ffmpeg's 32KB 2-frame pipe buffer
        on `127.0.0.1:18765`) so post-move encoders are NEVER paired with a pre-move buffered camera frame!
        """
        if not self._threads:
            self.start()
        if fresh:
            with self._lock:
                s_h0 = self._state["head"]["seq"]
                s_w0 = self._state["rwrist"]["seq"]
            t0 = time.monotonic()
            while time.monotonic() - t0 < max_wait:
                with self._lock:
                    h_new = (not self._state["head"]["ok"]) or (self._state["head"]["seq"] >= s_h0 + min_advance)
                    w_new = (not self._state["rwrist"]["ok"]) or (self._state["rwrist"]["seq"] >= s_w0 + min_advance)
                    if h_new and w_new:
                        break
                time.sleep(0.030)
        with self._lock:
            h = dict(self._state["head"])
            w = dict(self._state["rwrist"])
        now = time.monotonic()
        for stream in (h,w):
            if not stream["ok"] or now - stream["ts"] > 2.5:
                stream["rgb"] = stream["jpg"] = None
        return {
            "head_rgb": h["rgb"].copy() if h["rgb"] is not None else None,
            "head_jpg": h["jpg"],
            "head_seq": h["seq"],
            "head_ok": bool(h["rgb"] is not None),
            "rwrist_rgb": w["rgb"].copy() if w["rgb"] is not None else None,
            "rwrist_jpg": w["jpg"],
            "rwrist_seq": w["seq"],
            "rwrist_ok": bool(w["rgb"] is not None),
        }


_GLOBAL_HUB = None


def get_hub():
    global _GLOBAL_HUB
    if _GLOBAL_HUB is None:
        _GLOBAL_HUB = CameraStreamHub().start()
    return _GLOBAL_HUB


# ---------------------------------------------------------------------------
# 2. Route-A ONNXRuntime YOLOv8n Semantic Verifier
# ---------------------------------------------------------------------------
class RouteAYoloVerifier:
    """Lightweight ONNXRuntime YOLOv8n verifier for COCO classes:
      32: sports ball (-> white_paper), 39: bottle (-> water_bottle),
      41: cup (-> paper_cup / bin), 45: bowl, 75: vase.
    """

    def __init__(self):
        self.sess = None
        self.cv_net = None
        self._cv_lock = threading.Lock()
        self._loaded = False

    def _ensure(self):
        if self._loaded:
            return (self.sess is not None) or (self.cv_net is not None)
        self._loaded = True
        onnx_path = SKILL / "references" / "yolov8n.onnx"
        if not onnx_path.is_file():
            return False
        onnx_bytes = onnx_path.read_bytes()
        try:
            import onnxruntime as ort
            so = ort.SessionOptions()
            so.intra_op_num_threads = 4
            so.graph_optimization_level = ort.GraphOptimizationLevel.ORT_ENABLE_ALL
            self.sess = ort.InferenceSession(onnx_bytes, so, providers=["CPUExecutionProvider"])
            return True
        except Exception:
            self.sess = None
        try:
            self.cv_net = cv2.dnn.readNetFromONNX(str(onnx_path))
            return True
        except Exception:
            try:
                self.cv_net = cv2.dnn.readNetFromONNX(onnx_bytes)
                return True
            except Exception:
                self.cv_net = None
                return False

    def detect(self, rgb640, conf_th=0.13):
        if rgb640 is None or not self._ensure():
            return []
        H, W = rgb640.shape[:2]
        scale = min(640.0 / W, 640.0 / H)
        nw, nh = int(round(W * scale)), int(round(H * scale))
        pad = np.full((640, 640, 3), 114, dtype=np.uint8)
        pad[:nh, :nw] = cv2.resize(rgb640, (nw, nh)) if (nw, nh) != (W, H) else rgb640
        inp = (pad.transpose(2, 0, 1)[None].astype(np.float32)) / 255.0
        try:
            if self.sess is not None:
                out = self.sess.run(None, {"images": inp})[0][0]
            elif self.cv_net is not None:
                with self._cv_lock:
                    self.cv_net.setInput(inp)
                    out = self.cv_net.forward()[0]
            else:
                return []
        except Exception:
            return []
        boxes = out[:4, :].T.copy()
        if boxes.size == 0:
            return []
        if float(boxes.max()) <= 2.0:
            boxes *= 640.0
        scores = out[4:, :].T
        cls_ids = np.argmax(scores, axis=1)
        confs = scores[np.arange(len(scores)), cls_ids]
        keep = (confs >= conf_th) & np.isin(cls_ids, [32, 39, 41, 45, 75])
        boxes, cls_ids, confs = boxes[keep], cls_ids[keep], confs[keep]
        if not len(boxes):
            return []
        xywh = boxes.copy()
        xywh[:, 0] = (boxes[:, 0] - boxes[:, 2] * 0.5) / scale
        xywh[:, 1] = (boxes[:, 1] - boxes[:, 3] * 0.5) / scale
        xywh[:, 2] = boxes[:, 2] / scale
        xywh[:, 3] = boxes[:, 3] / scale
        idxs = cv2.dnn.NMSBoxes(xywh.tolist(), confs.tolist(), conf_th, 0.45)
        dets = []
        for i in (idxs.flatten() if len(idxs) else []):
            x, y, w, h = xywh[i]
            dets.append({
                "cls": int(cls_ids[i]),
                "conf": round(float(confs[i]), 3),
                "bbox": [float(x), float(y), float(x + w), float(y + h)],
                "uv": [float(x + 0.5 * w), float(y + 0.5 * h)],
            })
        return dets


_YOLO = RouteAYoloVerifier()


# ---------------------------------------------------------------------------
# 3. Kinematic Self-Mask & Glass-Partition Wall Filter
# ---------------------------------------------------------------------------
def _ray_hits_robot_self_head(u, v, gimbal_pan, gimbal_tilt):
    """Mask robot chassis deck and true physical folded/obs arm envelopes (`|y| in [0.162, 0.298], x in [-0.12, 0.292]`)
    in Head RGB across any pan/tilt angle, without occluding front-right floor items (`paper_cup`).
    """
    _, ray_b = aik.head_uv_to_chassis_ray(u, v, gimbal_pan, gimbal_tilt)
    if ray_b[2] >= -0.01:
        return False
    orig = mcl.HEAD_CAM_POS_CHASSIS
    for z_chk in (0.35, 0.30, 0.24, 0.18):
        t = (z_chk - orig[2]) / ray_b[2]
        if t > 0:
            p = orig + t * ray_b
            if -0.16 <= p[0] <= 0.298 and (0.165 <= abs(p[1]) <= 0.355):
                return True
    t20 = (0.20 - orig[2]) / ray_b[2]
    if t20 > 0:
        p20 = orig + t20 * ray_b
        if -0.28 <= p20[0] <= 0.205 and -0.26 <= p20[1] <= 0.26:
            return True
    return False


def _build_head_valid_floor_mask(rgb640):
    """Exclude pixels ABOVE the dark horizontal glass-partition frame (neighboring room clutter like green bags/chairs!)
    and exclude robot's own bright white arm housings projecting in from the left/right edges.
    """
    H, W = rgb640.shape[:2]
    gray = cv2.cvtColor(rgb640, cv2.COLOR_RGB2GRAY)
    valid = np.ones((H, W), dtype=bool)
    valid[:int(H * 0.14), :] = False
    valid[int(H * 0.97):, :] = False

    # Per-column glass-partition baseboard trace: find lowest continuous dark horizontal frame band in upper 58% of image
    dark_frame = gray < 58
    col_step = 16
    n_cols = (W + col_step - 1) // col_step
    wall_vs = [None] * n_cols
    for ci, x0 in enumerate(range(0, W, col_step)):
        x1 = min(W, x0 + col_step)
        band = dark_frame[int(H * 0.10):int(H * 0.58), x0:x1].mean(axis=1)
        for r_idx in range(len(band) - 6, 4, -1):
            if float(band[r_idx - 4:r_idx + 3].mean()) >= 0.60:
                wall_vs[ci] = int(H * 0.10) + r_idx + 3
                break

    # Fill missing columns (e.g. where robot's white wrist housing partially occludes the glass mullion near image edge)
    known = [(ci, v) for ci, v in enumerate(wall_vs) if v is not None]
    if known:
        for ci in range(n_cols):
            if wall_vs[ci] is None:
                nearest = min(known, key=lambda kv: abs(kv[0] - ci))
                wall_vs[ci] = nearest[1]
        for ci, x0 in enumerate(range(0, W, col_step)):
            x1 = min(W, x0 + col_step)
            valid[:wall_vs[ci], x0:x1] = False

    # Mask large bright white/black arm structures touching the left (x <= 6) or right (x >= W-6) border in lower 78%
    arm_bright = (gray > 142)
    arm_bright[:int(H * 0.20), :] = False
    num_l, labels, stats, _ = cv2.connectedComponentsWithStats(arm_bright.astype(np.uint8), connectivity=8)
    for lbl_i in range(1, num_l):
        x, y, w, h, area = stats[lbl_i]
        # A bright floor often joins both edges. Only mask localized arm housings.
        if area >= 650 and w < W * .45 and (x <= 6 or (x + w) >= W - 6) and (y + h) >= int(H * 0.36):
            pad_mask = cv2.dilate((labels == lbl_i).astype(np.uint8), np.ones((21, 21), np.uint8)) > 0
            valid[pad_mask] = False

    return valid, gray


# ---------------------------------------------------------------------------
# 4. Receptacle Detectors (Black Bin + Sticker/Orange Rim, Blue Basket + Grey Handle)
# ---------------------------------------------------------------------------
def detect_receptacles_head(rgb640, gimbal_pan, gimbal_tilt):
    """Detect `black_trash_bin` (orange rim + dark cavity + front white/red sticker) and
    `blue_basket` (sky-blue tray + front grey handle bar) in 640x480 Head RGB.
    """
    out = {
        "black_trash_bin": {"visible": False},
        "blue_basket": {"visible": False},
    }
    if rgb640 is None:
        return out
    H, W = rgb640.shape[:2]
    hsv = cv2.cvtColor(rgb640, cv2.COLOR_RGB2HSV)
    gray = cv2.cvtColor(rgb640, cv2.COLOR_RGB2GRAY)
    r_i = rgb640[:, :, 0].astype(np.int16)
    g_i = rgb640[:, :, 1].astype(np.int16)
    b_i = rgb640[:, :, 2].astype(np.int16)

    # --- A) Black Trash Bin: Peach-Orange Rim + Dark Body/Cavity + Front White/Red Sticker ---
    orange_rim = (
        (hsv[:, :, 0] >= 5) & (hsv[:, :, 0] <= 26)
        & (hsv[:, :, 1] >= 80) & (hsv[:, :, 2] >= 95)
        & ((r_i - b_i) >= 58) & ((r_i - g_i) >= 22)
    )
    orange_rim[:int(H * 0.12), :] = False
    orange_rim = cv2.morphologyEx(orange_rim.astype(np.uint8), cv2.MORPH_CLOSE, np.ones((7, 7), np.uint8)) > 0

    dark_bin = (gray < 52)
    dark_bin[:int(H * 0.12), :] = False

    num_o, lbl_o, st_o, _ = cv2.connectedComponentsWithStats(orange_rim.astype(np.uint8), connectivity=8)
    best_bin = None
    best_bin_s = -1.0
    for i in range(1, num_o):
        rx, ry, rw, rh, r_area = st_o[i]
        if r_area < 220 or rw < 42:
            continue
        # Check dark cavity inside/below this orange rim
        cy0, cy1 = max(0, ry), min(H, ry + max(rh * 3, 140))
        cx0, cx1 = max(0, rx - 10), min(W, rx + rw + 10)
        dark_sub = dark_bin[cy0:cy1, cx0:cx1]
        dark_px = int(dark_sub.sum())
        if dark_px < 850:
            continue

        # Inner dark cavity strictly enclosed within orange rim horizontal bounds [rx..rx+rw, ry..ry+rh+25]
        cav_y1 = min(H, ry + rh + 18)
        cav_patch = (gray[ry:cav_y1, rx:rx + rw] < 48)
        if int(cav_patch.sum()) >= 120:
            ys_c, xs_c = np.nonzero(cav_patch)
            u_cav = float(xs_c.mean()) + rx
            v_cav = float(ys_c.mean()) + ry
        else:
            u_cav = float(rx + 0.5 * rw)
            v_cav = float(ry + 0.45 * rh)

        # Find full vertical dark body extent below rim to detect front sticker & bottom floor contact
        body_sub = dark_bin[ry:min(H, ry + int(rw * 1.65)), rx:rx + rw]
        by_s, bx_s = np.nonzero(body_sub)
        v_bottom = float(ry + by_s.max()) if len(by_s) > 50 else float(ry + rh * 2.2)
        if (v_bottom - float(ry + rh)) < 32.0:
            continue

        # Detect Front White+Red Sticker inside the dark bin wall [ry+rh*0.5 .. v_bottom, rx+rw*0.12 .. rx+rw*0.88]
        has_sticker = False
        sticker_uv = None
        sy0 = min(H - 4, int(ry + rh * 0.55))
        sy1 = min(H, int(v_bottom))
        sx0 = int(rx + rw * 0.10)
        sx1 = int(rx + rw * 0.90)
        if sy1 - sy0 >= 16 and sx1 - sx0 >= 16:
            wall_g = gray[sy0:sy1, sx0:sx1]
            wall_r = r_i[sy0:sy1, sx0:sx1]
            wall_grn = g_i[sy0:sy1, sx0:sx1]
            st_mask = (wall_g >= 78)
            n_st, _, st_stats, st_cent = cv2.connectedComponentsWithStats(st_mask.astype(np.uint8), connectivity=8)
            for si in range(1, n_st):
                sx, sy, sw, sh, s_area = st_stats[si]
                if 24 <= s_area <= int(0.40 * rw * max(1, sy1 - sy0)) and sh >= sw * 0.6:
                    # Sticker sits on dark bin wall: check left/right/top neighbors so oblique 45-deg side views also match!
                    l_pad = wall_g[sy:sy + sh, max(0, sx - 12):sx]
                    r_pad = wall_g[sy:sy + sh, min(wall_g.shape[1], sx + sw):min(wall_g.shape[1], sx + sw + 12)]
                    t_pad = wall_g[max(0, sy - 10):sy, sx:sx + sw]
                    dark_sides = sum(
                        1 for pad in (l_pad, r_pad, t_pad)
                        if pad.size >= 10 and float(np.median(pad)) < 52.0
                    )
                    if dark_sides >= 2:
                        has_sticker = True
                        sticker_uv = [round(float(st_cent[si][0] + sx0), 1), round(float(st_cent[si][1] + sy0), 1)]
                        break

        # 3D Localization: Intersect orange rim cavity center `(u_cav, v_cav)` directly with `Z = BLACK_BIN_RIM_Z_M (0.270 m)`!
        o_h, d_h = aik.head_uv_to_chassis_ray(u_cav, v_cav, gimbal_pan, gimbal_tilt)
        xyz_rim = aik.intersect_ray_z_plane(o_h, d_h, target_z_m=BLACK_BIN_RIM_Z_M)
        if xyz_rim is None:
            # Fallback to bottom edge on Z=0 + 0.11m inward radius
            o_b, d_b = aik.head_uv_to_chassis_ray(u_cav, min(H - 2, v_bottom), gimbal_pan, gimbal_tilt)
            xyz_bot = aik.intersect_ray_z_plane(o_b, d_b, target_z_m=0.0)
            if xyz_bot is None:
                continue
            ang = math.atan2(float(xyz_bot[1]), float(xyz_bot[0]))
            xyz_rim = np.array([xyz_bot[0] + 0.11 * math.cos(ang), xyz_bot[1] + 0.11 * math.sin(ang), BLACK_BIN_RIM_Z_M])

        dist = float(math.hypot(xyz_rim[0], xyz_rim[1]))
        if not (0.20 <= dist <= 2.60):
            continue
        if dist < 0.50 and dark_px < 2000:
            continue
        if (not has_sticker) and (dark_px < 1200 or r_area < 280):
            continue

        score = float(r_area + 0.35 * min(dark_px, 12000)) * (1.35 if has_sticker else 1.0)
        if score > best_bin_s:
            best_bin_s = score
            best_bin = {
                "visible": True,
                "kind": "black_trash_bin",
                "label_cn": "黑色垃圾桶",
                "source": "head_rgb_ray",
                "uv": [round(u_cav, 1), round(v_cav, 1)],
                "bbox_xyxy": [int(rx), int(ry), int(rx + rw), int(max(ry + rh, v_bottom))],
                "area": int(r_area + dark_px),
                "has_front_sticker": has_sticker,
                "sticker_uv": sticker_uv,
                "xyz_chassis_m": [round(float(xyz_rim[0]), 4), round(float(xyz_rim[1]), 4), BLACK_BIN_RIM_Z_M],
                "rim_height_m": 0.275,
                "distance_m": round(dist, 4),
                "score": round(score, 1),
            }
    if best_bin is not None:
        out["black_trash_bin"] = best_bin

    # --- B) Blue Basket: Sky-Blue Tray + Front Warm-Grey Clip-On Handle Bar ---
    sky_blue = (
        (hsv[:, :, 0] >= 88) & (hsv[:, :, 0] <= 114)
        & (hsv[:, :, 1] >= 42) & (hsv[:, :, 1] <= 185)
        & (hsv[:, :, 2] >= 125)
        & ((b_i - r_i) >= 28) & ((g_i - r_i) >= 12)
    )
    sky_blue[:int(H * 0.14), :] = False
    sky_blue = cv2.morphologyEx(sky_blue.astype(np.uint8), cv2.MORPH_CLOSE, np.ones((9, 9), np.uint8)) > 0
    num_b, lbl_b, st_b, _ = cv2.connectedComponentsWithStats(sky_blue.astype(np.uint8), connectivity=8)

    best_bsk = None
    best_bsk_s = -1.0
    for i in range(1, num_b):
        bx, by, bw, bh, b_area = st_b[i]
        if b_area < 550 or max(bw, bh) < 42:
            continue
        u_mid = float(bx + 0.5 * bw)
        v_mid = float(by + 0.52 * bh)
        o_h, d_h = aik.head_uv_to_chassis_ray(u_mid, v_mid, gimbal_pan, gimbal_tilt)
        xyz_b = aik.intersect_ray_z_plane(o_h, d_h, target_z_m=0.035)
        if xyz_b is None:
            continue
        dist = float(math.hypot(xyz_b[0], xyz_b[1]))
        if not (0.20 <= dist <= 2.60):
            continue
        est_span_m = max(bw, bh) * dist / mcl.HEAD_FX
        if est_span_m < 0.135:
            continue
        # Reject rich-saturated rolled blue microfiber cloth (`med_s >= 116`) or blue cloth sitting on a brown cardboard box!
        med_s_blue = float(np.median(hsv[lbl_b == i, 1]))
        pad_y0, pad_y1 = max(0, by - 26), min(H, by + bh + 26)
        pad_x0, pad_x1 = max(0, bx - 32), min(W, bx + bw + 32)
        sub_h_box = hsv[pad_y0:pad_y1, pad_x0:pad_x1]
        sub_rb_box = (r_i - b_i)[pad_y0:pad_y1, pad_x0:pad_x1]
        cardboard_px = int((
            (sub_h_box[:, :, 0] >= 10) & (sub_h_box[:, :, 0] <= 27)
            & (sub_h_box[:, :, 1] >= 55) & (sub_h_box[:, :, 2] >= 50) & (sub_h_box[:, :, 2] <= 190)
            & (sub_rb_box >= 28)
        ).sum())
        if med_s_blue >= 116.0 or cardboard_px >= 220:
            continue

        # Detect Front Warm-Grey Rubberized Handle Bar on the near/perimeter border of the blue basket
        has_handle = False
        handle_uv = None
        hy0, hy1 = max(0, by - 6), min(H, by + bh + 6)
        hx0, hx1 = max(0, bx - 6), min(W, bx + bw + 6)
        sub_hsv = hsv[hy0:hy1, hx0:hx1]
        sub_br = (b_i - r_i)[hy0:hy1, hx0:hx1]
        med_br = float(np.median(sub_br[sky_blue[hy0:hy1, hx0:hx1]]))
        # Grey handle bar sits adjacent to sky-blue plastic with noticeably lower (B-R) & lower saturation
        dil_blue = cv2.dilate(sky_blue[hy0:hy1, hx0:hx1].astype(np.uint8), np.ones((11, 11), np.uint8)) > 0
        grey_bar = (
            dil_blue & (~sky_blue[hy0:hy1, hx0:hx1])
            & (sub_hsv[:, :, 1] <= 72)
            & (sub_hsv[:, :, 2] >= 115) & (sub_hsv[:, :, 2] <= 225)
            & (sub_br <= med_br - 10.0)
        )
        nh, _, h_st, h_cent = cv2.connectedComponentsWithStats(grey_bar.astype(np.uint8), connectivity=8)
        best_ha = 0
        for hi in range(1, nh):
            _, _, hw_i, hh_i, h_area = h_st[hi]
            if h_area >= 35 and max(hw_i, hh_i) >= 14 and h_area > best_ha:
                best_ha = h_area
                has_handle = True
                handle_uv = [round(float(h_cent[hi][0] + hx0), 1), round(float(h_cent[hi][1] + hy0), 1)]

        # Inner flat floor center: erode sky-blue mask or bias slightly away from front grey handle rim
        eroded = cv2.erode((lbl_b == i).astype(np.uint8), np.ones((11, 11), np.uint8))
        if int(eroded.sum()) >= 120:
            ey_s, ex_s = np.nonzero(eroded)
            u_in, v_in = float(ex_s.mean()), float(ey_s.mean())
        else:
            u_in, v_in = u_mid, v_mid
        if handle_uv is not None:
            # Shift 18% away from front handle edge toward inner basket center so cup lands flat on basket floor!
            u_in = u_in + 0.18 * (u_in - handle_uv[0])
            v_in = v_in + 0.18 * (v_in - handle_uv[1])

        o_in, d_in = aik.head_uv_to_chassis_ray(u_in, v_in, gimbal_pan, gimbal_tilt)
        xyz_in = aik.intersect_ray_z_plane(o_in, d_in, target_z_m=0.025)
        if xyz_in is None:
            xyz_in = xyz_b

        score = float(b_area) * (1.25 if has_handle else 1.0)
        if score > best_bsk_s:
            best_bsk_s = score
            best_bsk = {
                "visible": True,
                "kind": "blue_basket",
                "label_cn": "浅蓝篮筐",
                "source": "head_rgb_ray",
                "uv": [round(u_in, 1), round(v_in, 1)],
                "bbox_xyxy": [int(bx), int(by), int(bx + bw), int(by + bh)],
                "area": int(b_area),
                "has_grey_handle": has_handle,
                "handle_uv": handle_uv,
                "xyz_chassis_m": [round(float(xyz_in[0]), 4), round(float(xyz_in[1]), 4), 0.025],
                "rim_height_m": BLUE_BASKET_RIM_Z_M,
                "distance_m": round(float(math.hypot(xyz_in[0], xyz_in[1])), 4),
                "score": round(score, 1),
            }
    if best_bsk is not None:
        out["blue_basket"] = best_bsk

    return out


def detect_receptacles_wrist(rgb640, arm_pos5):
    """Detect `black_trash_bin` (orange rim + pitch-black cavity) and `blue_basket` (sky-blue tray + grey handle)
    in normalized 640x480 Right-Wrist RGB (`cam14`).
    """
    out = {
        "black_trash_bin": {"visible": False},
        "blue_basket": {"visible": False},
    }
    if rgb640 is None or arm_pos5 is None:
        return out
    H, W = rgb640.shape[:2]
    hsv = cv2.cvtColor(rgb640, cv2.COLOR_RGB2HSV)
    gray = cv2.cvtColor(rgb640, cv2.COLOR_RGB2GRAY)
    r_i = rgb640[:, :, 0].astype(np.int16)
    g_i = rgb640[:, :, 1].astype(np.int16)
    b_i = rgb640[:, :, 2].astype(np.int16)

    # Exclude bottom gripper jaws
    roi = np.ones((H, W), dtype=bool)
    roi[int(H * 0.78):, int(W * 0.22):int(W * 0.82)] = False

    # 1) Black Trash Bin in Wrist RGB
    orange = (
        roi & (hsv[:, :, 0] >= 5) & (hsv[:, :, 0] <= 27)
        & (hsv[:, :, 1] >= 75) & (hsv[:, :, 2] >= 90)
        & ((r_i - b_i) >= 52)
    )
    if int(orange.sum()) >= 450:
        ys_o, xs_o = np.nonzero(orange)
        x0, x1 = int(xs_o.min()), int(xs_o.max()) + 1
        y0, y1 = int(ys_o.min()), int(ys_o.max()) + 1
        cav = roi[y0:y1, x0:x1] & (gray[y0:y1, x0:x1] < 48)
        if int(cav.sum()) >= 500:
            yc, xc = np.nonzero(cav)
            u_c, v_c = float(xc.mean() + x0), float(yc.mean() + y0)
            o_w, d_w = aik.rwrist_uv_to_chassis_ray(u_c, v_c, arm_pos5)
            xyz_c = aik.intersect_ray_z_plane(o_w, d_w, target_z_m=BLACK_BIN_RIM_Z_M)
            if xyz_c is not None and 0.16 <= math.hypot(xyz_c[0], xyz_c[1]) <= 1.15:
                out["black_trash_bin"] = {
                    "visible": True,
                    "kind": "black_trash_bin",
                    "label_cn": "黑色垃圾桶",
                    "source": "rwrist_rgb_ray",
                    "uv": [round(u_c, 1), round(v_c, 1)],
                    "bbox_xyxy": [x0, y0, x1, y1],
                    "area": int(orange.sum() + cav.sum()),
                    "xyz_chassis_m": [round(float(xyz_c[0]), 4), round(float(xyz_c[1]), 4), BLACK_BIN_RIM_Z_M],
                    "rim_height_m": 0.275,
                    "distance_m": round(float(math.hypot(xyz_c[0], xyz_c[1])), 4),
                    "score": float(orange.sum() + cav.sum()),
                }

    # 2) Blue Basket in Wrist RGB
    sky = (
        roi & (hsv[:, :, 0] >= 88) & (hsv[:, :, 0] <= 115)
        & (hsv[:, :, 1] >= 38) & (hsv[:, :, 2] >= 120)
        & ((b_i - r_i) >= 25)
    )
    sky = cv2.morphologyEx(sky.astype(np.uint8), cv2.MORPH_CLOSE, np.ones((9, 9), np.uint8)) > 0
    nb, lbl_b, st_b, _ = cv2.connectedComponentsWithStats(sky.astype(np.uint8), connectivity=8)
    for i in range(1, nb):
        bx, by, bw, bh, b_area = st_b[i]
        if b_area < 2200:
            continue
        med_s_w = float(np.median(hsv[lbl_b == i, 1]))
        py0, py1 = max(0, by - 24), min(H, by + bh + 24)
        px0, px1 = max(0, bx - 24), min(W, bx + bw + 24)
        sh_box = hsv[py0:py1, px0:px1]
        srb_box = (r_i - b_i)[py0:py1, px0:px1]
        cbox_px = int(((sh_box[:, :, 0] >= 10) & (sh_box[:, :, 0] <= 27) & (sh_box[:, :, 1] >= 50) & (srb_box >= 25)).sum())
        if med_s_w >= 115.0 or cbox_px >= 260:
            continue
        er = cv2.erode((lbl_b == i).astype(np.uint8), np.ones((15, 15), np.uint8))
        if int(er.sum()) >= 200:
            ey, ex = np.nonzero(er)
            u_b, v_b = float(ex.mean()), float(ey.mean())
        else:
            u_b, v_b = float(bx + 0.5 * bw), float(by + 0.5 * bh)
        o_w, d_w = aik.rwrist_uv_to_chassis_ray(u_b, v_b, arm_pos5)
        xyz_b = aik.intersect_ray_z_plane(o_w, d_w, target_z_m=0.025)
        if xyz_b is not None and 0.15 <= math.hypot(xyz_b[0], xyz_b[1]) <= 1.10:
            out["blue_basket"] = {
                "visible": True,
                "kind": "blue_basket",
                "label_cn": "浅蓝篮筐",
                "source": "rwrist_rgb_ray",
                "uv": [round(u_b, 1), round(v_b, 1)],
                "bbox_xyxy": [int(bx), int(by), int(bx + bw), int(by + bh)],
                "area": int(b_area),
                "xyz_chassis_m": [round(float(xyz_b[0]), 4), round(float(xyz_b[1]), 4), 0.025],
                "rim_height_m": BLUE_BASKET_RIM_Z_M,
                "distance_m": round(float(math.hypot(xyz_b[0], xyz_b[1])), 4),
                "score": float(b_area),
            }
            break

    return out


# ---------------------------------------------------------------------------
# 5. Four-Item Detector (Head & Right-Wrist) + Stereo Triangulation
# ---------------------------------------------------------------------------
def _point_in_receptacles(xy, recepts, margin=0.17):
    for r_key in ("black_trash_bin", "blue_basket"):
        r = (recepts or {}).get(r_key) or {}
        if r.get("visible") and r.get("xyz_chassis_m"):
            rx, ry = r["xyz_chassis_m"][:2]
            if math.hypot(float(xy[0]) - rx, float(xy[1]) - ry) <= margin:
                return True
    return False


def _uv_in_receptacle_bboxes(u, v, recepts, pad=10):
    for r_key in ("black_trash_bin", "blue_basket"):
        r = (recepts or {}).get(r_key) or {}
        bb = r.get("bbox_xyxy") if r.get("visible") else None
        if bb and (bb[0] - pad) <= u <= (bb[2] + pad) and (bb[1] - pad) <= v <= (bb[3] + pad):
            return True
    return False


def detect_items_in_frame(rgb640, mode="head", gimbal_pan=2048, gimbal_tilt=2240, arm_pos5=None, recepts=None, yolo_dets=None):
    """Detect all 4 target items (`white_paper`, `water_bottle`, `black_block`, `paper_cup`) in a 640x480 RGB frame
    (`mode='head'` or `mode='rwrist'`), returning 2D pixel features (`uv`, `bottom_uv`, `bbox_xyxy`) AND monocular
    ground-contact 3D estimates + `water_bottle` principal axis yaw!
    """
    if rgb640 is None:
        return []
    H, W = rgb640.shape[:2]
    hsv = cv2.cvtColor(rgb640, cv2.COLOR_RGB2HSV)
    r_f = rgb640[:, :, 0].astype(np.float32)
    g_f = rgb640[:, :, 1].astype(np.float32)
    b_f = rgb640[:, :, 2].astype(np.float32)

    if mode == "head":
        valid, gray = _build_head_valid_floor_mask(rgb640)
        src_name = "head_rgb_ray"
    else:
        gray = cv2.cvtColor(rgb640, cv2.COLOR_RGB2GRAY)
        valid = np.ones((H, W), dtype=bool)
        valid[:10, :] = False
        # Mask white gripper jaws & robot front bumper edge at bottom of centered wrist view
        valid[int(H * 0.68):, int(W * 0.24):int(W * 0.80)] = False
        valid[int(H * 0.77):, :] = False
        src_name = "rwrist_rgb_ray"

    # Mask detected receptacles from item search
    for r_key in ("black_trash_bin", "blue_basket"):
        r = (recepts or {}).get(r_key) or {}
        bb = r.get("bbox_xyxy") if r.get("visible") else None
        if bb:
            valid[max(0, bb[1] - 8):min(H, bb[3] + 8), max(0, bb[0] - 8):min(W, bb[2] + 8)] = False

    def _project_uv(u_px, v_px, z_m):
        if mode == "head":
            if _ray_hits_robot_self_head(u_px, v_px, gimbal_pan, gimbal_tilt):
                return None
            o, d = aik.head_uv_to_chassis_ray(u_px, v_px, gimbal_pan, gimbal_tilt)
        else:
            o, d = aik.rwrist_uv_to_chassis_ray(u_px, v_px, arm_pos5)
        p = aik.intersect_ray_z_plane(o, d, target_z_m=z_m)
        if p is None:
            return None
        if (-0.28 <= p[0] <= 0.238) and (-0.27 <= p[1] <= 0.27):
            return None
        dist = float(math.hypot(p[0], p[1]))
        # Short-focus wrist camera is sharp inside 0.17..0.52 m (defocused beyond 0.55 m); Head camera covers 0.25..2.30 m!
        max_d = 2.30 if mode == "head" else 0.52
        if not (0.17 <= dist <= max_d):
            return None
        if _point_in_receptacles(p, recepts, margin=0.165):
            return None
        return p

    # Smooth local floor background brightness (32x32 median)
    g_blur = cv2.medianBlur(cv2.resize(gray, (W // 8, H // 8)), 5)
    bg_gray = cv2.resize(g_blur, (W, H), interpolation=cv2.INTER_LINEAR).astype(np.float32)
    gray_f = gray.astype(np.float32)
    fx_cam = mcl.HEAD_FX if mode == "head" else aik.RWRIST_INTR_640["fx"]

    results = []

    # -----------------------------------------------------------------------
    # ITEM 0: `blue_cloth` (Rolled blue microfiber cloth elevated on brown cardboard box!)
    # -----------------------------------------------------------------------
    cloth_blue = (
        valid
        & (hsv[:, :, 0] >= 92) & (hsv[:, :, 0] <= 118)
        & (hsv[:, :, 1] >= (72 if mode == "rwrist" else 88))
        & (hsv[:, :, 2] >= 75)
        & ((b_f - r_f) >= (34.0 if mode == "rwrist" else 42.0))
    )
    cloth_blue = (cv2.morphologyEx(cloth_blue.astype(np.uint8), cv2.MORPH_CLOSE, np.ones((7, 7), np.uint8)) > 0) & valid
    cardboard_mask = (
        (hsv[:, :, 0] >= 8) & (hsv[:, :, 0] <= 30)
        & (hsv[:, :, 1] >= 42) & (hsv[:, :, 2] >= 35) & (hsv[:, :, 2] <= 198)
        & ((r_f - b_f) >= 16.0)
    )
    n_cl, lbl_cl, st_cl, cent_cl = cv2.connectedComponentsWithStats(cloth_blue.astype(np.uint8), connectivity=8)
    cloth_excl = np.zeros((H, W), dtype=bool)
    for i in range(1, n_cl):
        bx, by, bw, bh, area = st_cl[i]
        if area < (240 if mode == "head" else 420):
            continue
        u_c, v_c = float(cent_cl[i][0]), float(cent_cl[i][1])
        if _uv_in_receptacle_bboxes(u_c, v_c, recepts, pad=12):
            continue
        py0, py1 = max(0, by - 36), min(H, by + bh + 36)
        px0, px1 = max(0, bx - 42), min(W, bx + bw + 42)
        box_px = int(cardboard_mask[py0:py1, px0:px1].sum())
        med_s = float(np.median(hsv[lbl_cl == i, 1]))
        on_box = box_px >= (45 if mode == "head" else 130)
        if not on_box and (area < 850 or med_s < 78.0):
            continue
        z_est = 0.108 if on_box else 0.038
        # Note: even up to 0.70 m in wrist view, blue cloth on box is huge & sharp enough to triangulate!
        if mode == "head":
            if _ray_hits_robot_self_head(u_c, v_c, gimbal_pan, gimbal_tilt):
                continue
            o_r, d_r = aik.head_uv_to_chassis_ray(u_c, v_c, gimbal_pan, gimbal_tilt)
        else:
            o_r, d_r = aik.rwrist_uv_to_chassis_ray(u_c, v_c, arm_pos5)
        p3 = aik.intersect_ray_z_plane(o_r, d_r, target_z_m=z_est)
        if p3 is None:
            continue
        dist = float(math.hypot(p3[0], p3[1]))
        if not (0.16 <= dist <= (2.20 if mode == "head" else 0.72)):
            continue
        span_m = max(bw, bh) * dist / fx_cam
        if span_m < 0.068 and not (on_box and area >= 450):
            continue

        # Extract principal cylinder axis ALONG the rolled towel so J5 aligns jaws perpendicular across its ~5.5 cm width!
        axis_yaw = None
        ys_m, xs_m = np.nonzero(lbl_cl == i)
        if len(xs_m) >= 50:
            pts_2d = np.column_stack([xs_m.astype(float), ys_m.astype(float)])
            eigvals, eigvecs = np.linalg.eigh(np.cov(pts_2d.T))
            if eigvals[1] > 1.35 * max(eigvals[0], 1e-3):
                v_maj = eigvecs[:, 1]
                p_tip = aik.intersect_ray_z_plane(
                    *(aik.head_uv_to_chassis_ray(u_c + v_maj[0] * 24.0, v_c + v_maj[1] * 24.0, gimbal_pan, gimbal_tilt)
                      if mode == "head" else aik.rwrist_uv_to_chassis_ray(u_c + v_maj[0] * 24.0, v_c + v_maj[1] * 24.0, arm_pos5)),
                    target_z_m=z_est,
                )
                if p_tip is not None:
                    axis_yaw = round(math.atan2(float(p_tip[1] - p3[1]), float(p_tip[0] - p3[0])), 4)

        cloth_excl[max(0, by - 22):min(H, by + bh + 22), max(0, bx - 22):min(W, bx + bw + 22)] = True
        # Also mask the entire supporting cardboard box (including front flap & white shipping label) so it never triggers white_paper or paper_cup!
        if on_box:
            ey0, ey1 = max(0, by - 30), min(H, by + bh + 95)
            ex0, ex1 = max(0, bx - 75), min(W, bx + bw + 75)
            box_sub = cardboard_mask[ey0:ey1, ex0:ex1]
            cloth_excl[ey0:ey1, ex0:ex1] |= (cv2.dilate(box_sub.astype(np.uint8), np.ones((21, 21), np.uint8)) > 0)
            by_b, bx_b = np.nonzero(box_sub)
            if len(by_b) >= 40:
                cloth_excl[ey0 + int(by_b.min()):min(H, ey0 + int(by_b.max()) + 18),
                           ex0 + int(bx_b.min()):min(W, ex0 + int(bx_b.max()) + 12)] = True

        results.append({
            "visible": True,
            "kind": "blue_cloth",
            "label_cn": "蓝色抹布",
            "target_receptacle": ITEM_TO_RECEPTACLE["blue_cloth"],
            "source": src_name,
            "on_cardboard_box": on_box,
            "uv": [round(u_c, 1), round(v_c, 1)],
            "bottom_uv": [round(u_c, 1), float(by + bh)],
            "bbox_xyxy": [int(bx), int(by), int(bx + bw), int(by + bh)],
            "area": int(area),
            "axis_yaw_rad": axis_yaw,
            "xyz_chassis_m": [round(float(p3[0]), 4), round(float(p3[1]), 4), round(z_est, 4)],
            "distance_m": round(dist, 4),
            "score": round(float(area) * (1.5 if on_box else 1.1), 1),
        })

    valid = valid & (~cloth_excl)

    # -----------------------------------------------------------------------
    # ITEM 1: `water_bottle` (Royal-blue label + blue screw cap -> principal axis!)
    # -----------------------------------------------------------------------
    blue_bottle = (
        valid
        & (hsv[:, :, 0] >= 95) & (hsv[:, :, 0] <= 134)
        & (hsv[:, :, 1] >= (60 if mode == "rwrist" else 65))
        & (hsv[:, :, 2] >= 48)
        & ((b_f - r_f) >= (26.0 if mode == "rwrist" else 31.0))
    )
    blue_bottle = cv2.morphologyEx(blue_bottle.astype(np.uint8), cv2.MORPH_CLOSE, np.ones((5, 5), np.uint8)) > 0
    nb, lbl_bl, st_bl, cent_bl = cv2.connectedComponentsWithStats(blue_bottle.astype(np.uint8), connectivity=8)
    blue_parts = []
    for i in range(1, nb):
        bx, by, bw, bh, area = st_bl[i]
        if area < (14 if mode == "head" else 22):
            continue
        u_c, v_c = float(cent_bl[i][0]), float(cent_bl[i][1])
        if _uv_in_receptacle_bboxes(u_c, v_c, recepts, pad=12):
            continue
        p3 = _project_uv(u_c, v_c, 0.026)
        if p3 is None:
            continue
        dist = float(math.hypot(p3[0], p3[1]))
        span_m = max(bw, bh) * dist / fx_cam
        # Bottle cap is ~3 cm, label is ~6.5 cm; blue_basket is >15 cm!
        if span_m > 0.125:
            continue
        blue_parts.append({
            "area": int(area),
            "uv": [u_c, v_c],
            "bbox": [int(bx), int(by), int(bx + bw), int(by + bh)],
            "xyz": p3,
            "mask_idx": i,
        })

    blue_parts.sort(key=lambda x: -x["area"])
    used_bp = set()
    for idx_a, bp_a in enumerate(blue_parts):
        if idx_a in used_bp:
            continue
        used_bp.add(idx_a)
        partner = None
        for idx_b, bp_b in enumerate(blue_parts):
            if idx_b in used_bp:
                continue
            d_3d = math.hypot(float(bp_a["xyz"][0] - bp_b["xyz"][0]), float(bp_a["xyz"][1] - bp_b["xyz"][1]))
            if d_3d <= 0.20:
                partner = bp_b
                used_bp.add(idx_b)
                break

        # Larger blue cluster is the label band (grasp sweet spot!); smaller is the blue cap
        label_p = bp_a
        axis_yaw = None
        x0, y0, x1, y1 = bp_a["bbox"]
        tot_area = bp_a["area"]
        if partner is not None:
            cap_p = partner
            dx_ax = float(cap_p["xyz"][0] - label_p["xyz"][0])
            dy_ax = float(cap_p["xyz"][1] - label_p["xyz"][1])
            if math.hypot(dx_ax, dy_ax) >= 0.025:
                axis_yaw = round(math.atan2(dy_ax, dx_ax), 4)
            x0 = min(x0, cap_p["bbox"][0])
            y0 = min(y0, cap_p["bbox"][1])
            x1 = max(x1, cap_p["bbox"][2])
            y1 = max(y1, cap_p["bbox"][3])
            tot_area += cap_p["area"]
            # Grasp slightly (1.2 cm) from label center toward cap (true center of mass of empty/light water bottle!)
            grasp_xyz = 0.85 * label_p["xyz"] + 0.15 * cap_p["xyz"]
            grasp_uv = [0.85 * label_p["uv"][0] + 0.15 * cap_p["uv"][0], 0.85 * label_p["uv"][1] + 0.15 * cap_p["uv"][1]]
        else:
            # Single blue cluster: estimate cylinder axis perpendicular to label band's elongated PCA direction
            ys_m, xs_m = np.nonzero(lbl_bl == label_p["mask_idx"])
            if len(xs_m) >= 20:
                pts_2d = np.column_stack([xs_m.astype(float), ys_m.astype(float)])
                cov = np.cov(pts_2d.T)
                eigvals, eigvecs = np.linalg.eigh(cov)
                if eigvals[1] > 1.5 * max(eigvals[0], 1e-3):
                    # Label band wraps AROUND cylinder circumference -> bottle axis is perpendicular to band major axis!
                    v_major = eigvecs[:, 1]
                    p_plus = _project_uv(label_p["uv"][0] - v_major[1] * 18.0, label_p["uv"][1] + v_major[0] * 18.0, 0.026)
                    if p_plus is not None:
                        axis_yaw = round(math.atan2(float(p_plus[1] - label_p["xyz"][1]), float(p_plus[0] - label_p["xyz"][0])), 4)
            grasp_xyz = label_p["xyz"]
            grasp_uv = label_p["uv"]

        results.append({
            "visible": True,
            "kind": "water_bottle",
            "label_cn": "矿泉水瓶",
            "target_receptacle": "black_trash_bin",
            "source": src_name,
            "uv": [round(float(grasp_uv[0]), 1), round(float(grasp_uv[1]), 1)],
            "bottom_uv": [round(float(grasp_uv[0]), 1), float(y1)],
            "bbox_xyxy": [x0, y0, x1, y1],
            "area": int(tot_area),
            "axis_yaw_rad": axis_yaw,
            "xyz_chassis_m": [round(float(grasp_xyz[0]), 4), round(float(grasp_xyz[1]), 4), 0.030],
            "distance_m": round(float(math.hypot(grasp_xyz[0], grasp_xyz[1])), 4),
            "score": round(float(tot_area) * (2.0 if partner is not None else 1.2), 1),
        })

    # Mask bottle regions so bottle highlights never trigger paper/cup
    bottle_excl = np.zeros((H, W), dtype=bool)
    for r_it in results:
        bx0, by0, bx1, by1 = r_it["bbox_xyxy"]
        bottle_excl[max(0, by0 - 18):min(H, by1 + 18), max(0, bx0 - 18):min(W, bx1 + 18)] = True

    # -----------------------------------------------------------------------
    # ITEM 2: `black_block` (3.5 cm compact dark block -> `blue_basket`)
    # -----------------------------------------------------------------------
    dark_blk = valid & (~bottle_excl) & (gray < 58) & ((gray < 40) | (hsv[:, :, 1] < 105))
    nd, lbl_d, st_d, cent_d = cv2.connectedComponentsWithStats(dark_blk.astype(np.uint8), connectivity=8)
    for i in range(1, nd):
        bx, by, bw, bh, area = st_d[i]
        if area < (10 if mode == "head" else 55):
            continue
        if bx <= 4 or (bx + bw) >= W - 4:
            continue
        u_c, v_c = float(cent_d[i][0]), float(cent_d[i][1])
        v_bot = float(by + bh)
        p3 = _project_uv(u_c, v_bot - 2.0, 0.018)
        if p3 is None:
            continue
        dist = float(math.hypot(p3[0], p3[1]))
        exp_lin = fx_cam * 0.042 / max(0.22, dist)
        if max(bw, bh) > max(20.0, 2.15 * exp_lin) or area < max(9, int(0.05 * exp_lin * exp_lin)):
            continue
        aspect = max(bw, bh) / max(1.0, float(min(bw, bh)))
        fill = area / float(max(1, bw * bh))
        if aspect > 4.2 or fill < 0.30:
            continue
        # Surrounding floor ring must be uniform medium grey (rejects dark wall baseboard shadows)
        ry0, ry1 = max(0, by - 14), min(H, by + bh + 14)
        rx0, rx1 = max(0, bx - 14), min(W, bx + bw + 14)
        ring_m = np.ones((ry1 - ry0, rx1 - rx0), dtype=bool)
        ring_m[by - ry0:by + bh - ry0, bx - rx0:bx + bw - rx0] = False
        ring_vals = gray[ry0:ry1, rx0:rx1][ring_m]
        if ring_vals.size < 25 or float((ring_vals < 72).mean()) > 0.18:
            continue
        # Reject contact shadow directly underneath a bright white paper ball (`by - 18 .. by` shouldn't be bright cool white!)
        above_patch = gray[max(0, by - 22):max(1, by), max(0, bx - 6):min(W, bx + bw + 6)]
        if above_patch.size >= 16 and float(np.percentile(above_patch, 90)) >= float(np.median(ring_vals)) + 22.0:
            continue
        contrast = float(np.median(ring_vals)) - float(gray[lbl_d == i].mean())
        if contrast < 36.0:
            continue
        results.append({
            "visible": True,
            "kind": "black_block",
            "label_cn": "黑色方块",
            "target_receptacle": "blue_basket",
            "source": src_name,
            "uv": [round(u_c, 1), round(v_c, 1)],
            "bottom_uv": [round(u_c, 1), round(v_bot, 1)],
            "bbox_xyxy": [int(bx), int(by), int(bx + bw), int(by + bh)],
            "area": int(area),
            "xyz_chassis_m": [round(float(p3[0]), 4), round(float(p3[1]), 4), 0.020],
            "distance_m": round(dist, 4),
            "score": round(contrast * (area ** 0.6) * fill, 1),
        })

    blk_excl = np.zeros((H, W), dtype=bool)
    for r_it in results:
        if r_it["kind"] == "black_block":
            bx0, by0, bx1, by1 = r_it["bbox_xyxy"]
            # Also exclude any tiny 3M white tape strip attached directly to the black block!
            blk_excl[max(0, by0 - 6):min(H, by1 + 6), max(0, bx0 - 6):min(W, bx1 + 6)] = True

    # -----------------------------------------------------------------------
    # ITEM 3 & 4: Disambiguate `white_paper` (cool-white crumpled ball) vs
    #             `paper_cup` (warm cream-white standing cup with printed dots)
    # -----------------------------------------------------------------------
    # A) Cool-white crumpled paper ball (`R - B <= 3.0`, bright facets > bg + 13, internal crinkle shadow)
    cool_white = (
        valid & (~bottle_excl) & (~blk_excl)
        & ((gray_f - bg_gray) >= 13.0)
        & (gray >= 116)
        & (hsv[:, :, 1] <= 52)
        & ((r_f - b_f) <= 3.0)
    )
    cool_merged = (cv2.dilate(cool_white.astype(np.uint8), np.ones((5, 5), np.uint8)) > 0) & valid
    np_c, lbl_p, st_p, _ = cv2.connectedComponentsWithStats(cool_merged.astype(np.uint8), connectivity=8)
    for i in range(1, np_c):
        bx, by, bw, bh, _ = st_p[i]
        raw_m = (lbl_p == i) & cool_white
        area = int(raw_m.sum())
        if area < (65 if mode == "head" else 36):
            continue
        if max(bw, bh) > 2.0 * max(1, min(bw, bh)):
            continue
        if mode == "head" and (by + bh) >= H - 12:
            continue
        if bx <= 6 or (bx + bw) >= W - 6:
            continue
        ys_p, xs_p = np.nonzero(raw_m)
        u_c, v_c = float(xs_p.mean()), float(ys_p.mean())
        v_bot = float(ys_p.max() + 2)
        p3 = _project_uv(u_c, v_bot, 0.008)
        if p3 is None:
            continue
        dist = float(math.hypot(p3[0], p3[1]))
        exp_lin = fx_cam * 0.058 / max(0.22, dist)
        if max(bw, bh) > max(26.0, 2.25 * exp_lin):
            continue
        # Check crinkle/contact shadow in patch (real 3D crumpled ball on floor always has dark crease/contact shadow!)
        patch_g = gray[max(0, by - 4):min(H, by + bh + 10), max(0, bx - 5):min(W, bx + bw + 5)]
        fl_loc = float(np.median(bg_gray[by:by + bh, bx:bx + bw]))
        shadow_dip = fl_loc - float(np.percentile(patch_g, 10))
        peak_br = float(np.percentile(gray[raw_m], 88)) - fl_loc
        if peak_br < 19.0 or (mode == "head" and shadow_dip < 7.0):
            continue
        ang = math.atan2(float(p3[1]), float(p3[0]))
        xyz_p = [round(float(p3[0] + 0.020 * math.cos(ang)), 4), round(float(p3[1] + 0.020 * math.sin(ang)), 4), 0.028]
        results.append({
            "visible": True,
            "kind": "white_paper",
            "label_cn": "白色纸团",
            "target_receptacle": "black_trash_bin",
            "source": src_name,
            "uv": [round(u_c, 1), round(v_c, 1)],
            "bottom_uv": [round(u_c, 1), round(v_bot, 1)],
            "bbox_xyxy": [int(bx), int(by), int(bx + bw), int(by + bh)],
            "area": int(area),
            "xyz_chassis_m": xyz_p,
            "distance_m": round(math.hypot(xyz_p[0], xyz_p[1]), 4),
            "score": round(peak_br * (area ** 0.55) * (1.0 + 0.03 * max(0.0, shadow_dip)), 1),
        })

    paper_excl = np.zeros((H, W), dtype=bool)
    for r_it in results:
        if r_it["kind"] == "white_paper":
            bx0, by0, bx1, by1 = r_it["bbox_xyxy"]
            paper_excl[max(0, by0 - 10):min(H, by1 + 10), max(0, bx0 - 10):min(W, bx1 + 10)] = True

    # B) Warm cream-white standing `paper_cup` (`R - B >= 8.5`, bright elliptical rim + taller printed body below!)
    warm_cream_rim = (
        valid & (~bottle_excl) & (~blk_excl) & (~paper_excl)
        & ((gray_f - bg_gray) >= 10.5)
        & (gray >= 128)
        & ((r_f - b_f) >= 8.5)
        & ((g_f - b_f) >= 7.5)
        & (hsv[:, :, 1] >= 12) & (hsv[:, :, 1] <= 80)
    )
    warm_cream_rim = (cv2.morphologyEx(warm_cream_rim.astype(np.uint8), cv2.MORPH_CLOSE, np.ones((5, 5), np.uint8)) > 0) & valid
    nc, lbl_c, st_c, cent_c = cv2.connectedComponentsWithStats(warm_cream_rim.astype(np.uint8), connectivity=8)
    for i in range(1, nc):
        rx, ry, rw, rh, r_area = st_c[i]
        if r_area < (16 if mode == "head" else 35) or rw < 10:
            continue
        if rx <= 4 or (rx + rw) >= W - 4:
            continue
        # Standing cup extends downward below its bright top rim by ~0.9x..1.6x of rim width `rw`!
        # Trace the cup's lower body (cream wall + green/orange print dots) down to where it meets the neutral grey floor!
        body_y1 = min(H, int(ry + rh + rw * 1.45))
        sub_rb = (r_f - b_f)[ry:body_y1, rx:rx + rw]
        sub_gb = (g_f - b_f)[ry:body_y1, rx:rx + rw]
        sub_s = hsv[ry:body_y1, rx:rx + rw, 1]
        sub_g = gray_f[ry:body_y1, rx:rx + rw]
        fl_rb = float(np.median((r_f - b_f)[max(0, ry - 10):min(H, body_y1 + 10), max(0, rx - 18):max(1, rx - 3)])) if rx > 18 else 10.0
        # Cup body pixels are either brighter cream than floor, OR warmer/more saturated printed dots (green/orange patterns)!
        cup_body = (
            ((sub_g - bg_gray[ry:body_y1, rx:rx + rw]) >= 7.5)
            | ((sub_s >= 26) & ((sub_rb >= fl_rb + 5.0) | (sub_gb >= fl_rb + 4.0)))
        )
        by_s, bx_s = np.nonzero(cup_body)
        if len(by_s) < r_area:
            v_bottom = float(ry + rh)
        else:
            v_bottom = float(ry + np.percentile(by_s, 96))
        cup_h = max(float(rh), v_bottom - float(ry))
        u_cup = float(cent_c[i][0])
        v_cup = float(0.5 * (ry + v_bottom))

        # Project strictly from `v_bottom` onto `Z = 0.0` floor, then add +0.032 m cup base radius!
        p_bot = _project_uv(u_cup, min(H - 2, v_bottom), 0.0)
        if p_bot is None:
            continue
        dist = float(math.hypot(p_bot[0], p_bot[1]))
        exp_w = fx_cam * 0.072 / max(0.22, dist)
        if not (0.42 * exp_w <= rw <= 2.15 * exp_w):
            continue
        ang = math.atan2(float(p_bot[1]), float(p_bot[0]))
        xyz_cup = [
            round(float(p_bot[0] + 0.032 * math.cos(ang)), 4),
            round(float(p_bot[1] + 0.032 * math.sin(ang)), 4),
            0.048,
        ]
        results.append({
            "visible": True,
            "kind": "paper_cup",
            "label_cn": "纸杯",
            "target_receptacle": ITEM_TO_RECEPTACLE["paper_cup"],
            "source": src_name,
            "uv": [round(u_cup, 1), round(v_cup, 1)],
            "rim_uv": [round(float(cent_c[i][0]), 1), round(float(cent_c[i][1]), 1)],
            "bottom_uv": [round(u_cup, 1), round(v_bottom, 1)],
            "bbox_xyxy": [int(rx), int(ry), int(rx + rw), int(round(ry + cup_h))],
            "area": int(len(by_s)),
            "xyz_chassis_m": xyz_cup,
            "distance_m": round(math.hypot(xyz_cup[0], xyz_cup[1]), 4),
            "score": round(float(r_area + 0.5 * len(by_s)) * 1.4, 1),
        })

    # Optional Route-A YOLO semantic boost / fallback rescue
    if yolo_dets:
        cls_map = {32: "white_paper", 39: "water_bottle", 41: "paper_cup"}
        for yd in yolo_dets:
            k_y = cls_map.get(yd["cls"])
            if not k_y:
                continue
            yu, yv = yd["uv"]
            x0, y0, x1, y1 = yd["bbox"]
            if mode == "head":
                # YOLO must obey the same glass-partition boundary as RGB segmentation.
                u = int(np.clip(round(yu), 0, W-1))
                v = int(np.clip(round(y1)-1, 0, H-1))
                if not valid[v, u]:
                    continue
            if _uv_in_receptacle_bboxes(yu, yv, recepts, pad=15):
                continue
            matched = False
            for r_it in results:
                if math.hypot(r_it["uv"][0] - yu, r_it["uv"][1] - yv) <= 42.0:
                    if r_it["kind"] == k_y:
                        r_it["score"] = round(r_it["score"] * (1.0 + yd["conf"]), 1)
                        r_it["yolo_confirmed"] = True
                    matched = True
            if not matched and yd["conf"] >= 0.28:
                p_bot = _project_uv(yu, min(H - 2, y1), 0.0 if k_y == "paper_cup" else 0.022)
                if p_bot is not None:
                    rad_off = 0.032 if k_y == "paper_cup" else 0.015
                    ang = math.atan2(float(p_bot[1]), float(p_bot[0]))
                    xyz_y = [round(float(p_bot[0] + rad_off * math.cos(ang)), 4), round(float(p_bot[1] + rad_off * math.sin(ang)), 4), 0.035]
                    results.append({
                        "visible": True,
                        "kind": k_y,
                        "label_cn": ITEM_LABEL_CN[k_y],
                        "target_receptacle": ITEM_TO_RECEPTACLE[k_y],
                        "source": src_name,
                        "uv": [round(yu, 1), round(yv, 1)],
                        "bottom_uv": [round(yu, 1), round(y1, 1)],
                        "bbox_xyxy": [int(x0), int(y0), int(x1), int(y1)],
                        "area": int((x1 - x0) * (y1 - y0) * 0.5),
                        "yolo_confirmed": True,
                        "xyz_chassis_m": xyz_y,
                        "distance_m": round(math.hypot(xyz_y[0], xyz_y[1]), 4),
                        "score": round(yd["conf"] * 450.0, 1),
                    })

    # Per-kind spatial NMS (11 cm radius) + cross-kind overlap NMS (6.0 cm radius, highest score wins!)
    kept = []
    for cand in sorted(results, key=lambda d: -d["score"]):
        dup = False
        for k in kept:
            d_xy = math.hypot(cand["xyz_chassis_m"][0] - k["xyz_chassis_m"][0], cand["xyz_chassis_m"][1] - k["xyz_chassis_m"][1])
            if (cand["kind"] == k["kind"] and d_xy < 0.12) or d_xy < 0.060:
                dup = True
                break
        if not dup:
            kept.append(cand)
    kept.sort(key=lambda d: d["distance_m"])
    return kept


def fuse_and_triangulate_scene(head_rgb, rwrist_rgb, gimbal_pan, gimbal_tilt, arm_pos5, use_yolo=False):
    """Full dual-camera Route-A perception + Head-Wrist 3D Stereo Ray Triangulation!
    Returns `{"items": [...], "receptacles": {"black_trash_bin": ..., "blue_basket": ...}, "head_items": [...], "rwrist_items": [...]}`.
    """
    rec_h = detect_receptacles_head(head_rgb, gimbal_pan, gimbal_tilt)
    rec_w = detect_receptacles_wrist(rwrist_rgb, arm_pos5) if (rwrist_rgb is not None and arm_pos5 is not None) else {
        "black_trash_bin": {"visible": False},
        "blue_basket": {"visible": False},
    }

    recepts = {}
    for r_key in ("black_trash_bin", "blue_basket"):
        rh, rw = rec_h[r_key], rec_w[r_key]
        if rw.get("visible") and rh.get("visible"):
            # Stereo triangulate or blend close wrist + wide head!
            d = dict(rw)
            d["xyz_chassis_m"] = [
                round(0.55 * rw["xyz_chassis_m"][0] + 0.45 * rh["xyz_chassis_m"][0], 4),
                round(0.55 * rw["xyz_chassis_m"][1] + 0.45 * rh["xyz_chassis_m"][1], 4),
                rw["xyz_chassis_m"][2],
            ]
            d["distance_m"] = round(math.hypot(d["xyz_chassis_m"][0], d["xyz_chassis_m"][1]), 4)
            d["head_uv"] = rh["uv"]
            for k_lm in ("has_front_sticker", "sticker_uv", "has_grey_handle", "handle_uv"):
                if k_lm in rh:
                    d[k_lm] = rh[k_lm]
            recepts[r_key] = d
        elif rw.get("visible"):
            recepts[r_key] = dict(rw)
        else:
            recepts[r_key] = dict(rh)

    yolo_h = _YOLO.detect(head_rgb) if (use_yolo and head_rgb is not None) else None
    yolo_w = _YOLO.detect(rwrist_rgb) if (use_yolo and rwrist_rgb is not None) else None

    h_items = detect_items_in_frame(head_rgb, mode="head", gimbal_pan=gimbal_pan, gimbal_tilt=gimbal_tilt, recepts=rec_h, yolo_dets=yolo_h)
    w_items = (
        detect_items_in_frame(rwrist_rgb, mode="rwrist", arm_pos5=arm_pos5, recepts=rec_w, yolo_dets=yolo_w)
        if (rwrist_rgb is not None and arm_pos5 is not None)
        else []
    )

    # Fuse & Stereo-Triangulate matching items seen by BOTH Head (cam6) and Right-Wrist (cam14)!
    fused = []
    used_w = set()
    for hi in h_items:
        best_wi = None
        best_d = 0.16
        for w_idx, wi in enumerate(w_items):
            if w_idx in used_w or wi["kind"] != hi["kind"]:
                continue
            d_xy = math.hypot(hi["xyz_chassis_m"][0] - wi["xyz_chassis_m"][0], hi["xyz_chassis_m"][1] - wi["xyz_chassis_m"][1])
            if d_xy <= best_d:
                best_d = d_xy
                best_wi = (w_idx, wi)
        if best_wi is not None:
            w_idx, wi = best_wi
            used_w.add(w_idx)
            # True 3D wide-baseline stereo ray-ray triangulation!
            oh, dh = aik.head_uv_to_chassis_ray(hi["uv"][0], hi["uv"][1], gimbal_pan, gimbal_tilt)
            ow, dw = aik.rwrist_uv_to_chassis_ray(wi["uv"][0], wi["uv"][1], arm_pos5)
            p_tri, skew_m = aik.triangulate_two_rays(oh, dh, ow, dw, max_skew_m=0.085)
            merged = dict(wi)
            merged["head_uv"] = hi["uv"]
            merged["rwrist_uv"] = wi["uv"]
            merged["confirmations"] = 2
            if hi.get("axis_yaw_rad") is not None and merged.get("axis_yaw_rad") is None:
                merged["axis_yaw_rad"] = hi["axis_yaw_rad"]
            if p_tri is not None and -0.04 <= float(p_tri[2]) <= 0.22:
                # Blend triangulated 3D XY (70%) with ray XY (30%) and preserve true elevated stereo Z (e.g. cloth on 11cm box)!
                bx = 0.70 * float(p_tri[0]) + 0.15 * hi["xyz_chassis_m"][0] + 0.15 * wi["xyz_chassis_m"][0]
                by = 0.70 * float(p_tri[1]) + 0.15 * hi["xyz_chassis_m"][1] + 0.15 * wi["xyz_chassis_m"][1]
                bz = max(0.015, min(0.18, float(p_tri[2])))
                if hi["kind"] == "blue_cloth" and hi.get("on_cardboard_box"):
                    bz = max(0.085, bz)
                merged["xyz_chassis_m"] = [round(bx, 4), round(by, 4), round(bz, 4)]
                merged["stereo_skew_mm"] = round(skew_m * 1000.0, 1)
                merged["source"] = "stereo_head_rwrist_3d"
            else:
                bx = 0.50 * hi["xyz_chassis_m"][0] + 0.50 * wi["xyz_chassis_m"][0]
                by = 0.50 * hi["xyz_chassis_m"][1] + 0.50 * wi["xyz_chassis_m"][1]
                merged["xyz_chassis_m"] = [round(bx, 4), round(by, 4), hi["xyz_chassis_m"][2]]
                merged["source"] = "dual_ray_fused"
            merged["distance_m"] = round(math.hypot(merged["xyz_chassis_m"][0], merged["xyz_chassis_m"][1]), 4)
            fused.append(merged)
        else:
            d_h = dict(hi)
            d_h["head_uv"] = hi["uv"]
            d_h["confirmations"] = 1
            fused.append(d_h)

    for w_idx, wi in enumerate(w_items):
        if w_idx not in used_w:
            d_w = dict(wi)
            d_w["rwrist_uv"] = wi["uv"]
            d_w["confirmations"] = 1
            fused.append(d_w)

    fused.sort(key=lambda d: d["distance_m"])
    return {
        "items": fused,
        "receptacles": recepts,
        "black_trash_bin": recepts["black_trash_bin"],
        "blue_basket": recepts["blue_basket"],
        "head_items": h_items,
        "rwrist_items": w_items,
    }


# ---------------------------------------------------------------------------
# 6. Close-Range 12 Hz Wrist Visual Servo Tracker (All 4 Item Kinds!)
# ---------------------------------------------------------------------------
def detect_close_wrist_blob(rgb640, kind, prefer_uv=(336.0, 360.0), gate_px=210.0):
    """Fast (< 3 ms) close-range 2D target tracker in 640x480 Right-Wrist RGB during continuous slow arm descent.
    Handles all 4 kinds (`white_paper`, `water_bottle`, `black_block`, `paper_cup`) even under close-up defocus blur!
    """
    if rgb640 is None:
        return None
    H, W = rgb640.shape[:2]
    hsv = cv2.cvtColor(rgb640, cv2.COLOR_RGB2HSV)
    gray = cv2.cvtColor(rgb640, cv2.COLOR_RGB2GRAY)
    r_f = rgb640[:, :, 0].astype(np.float32)
    b_f = rgb640[:, :, 2].astype(np.float32)

    # Mask bottom-left black/white robot chassis bumper (`u < 250, v >= 300`) and bottom-center white serrated jaws
    excl = np.zeros((H, W), dtype=bool)
    excl[:8, :] = True
    excl[int(H * 0.62):, :int(W * 0.39)] = True
    if kind != "black_block":
        excl[int(H * 0.72):, int(W * 0.28):int(W * 0.76)] = True
    else:
        excl[int(H * 0.83):, int(W * 0.28):int(W * 0.76)] = True

    med = float(np.median(gray[~excl]))
    if kind == "black_block":
        mask = (~excl) & (gray < min(72.0, 0.58 * med))
    elif kind == "blue_cloth":
        # Track the rolled sky/royal-blue microfiber cloth on top of the brown cardboard box!
        mask = (~excl) & (hsv[:, :, 0] >= 90) & (hsv[:, :, 0] <= 122) & (hsv[:, :, 1] >= 62) & (hsv[:, :, 2] >= 65) & ((b_f - r_f) >= 28.0)
    elif kind == "water_bottle":
        # Track the opaque royal-blue bottle label band (immune to transparent body & defocus!)
        mask = (~excl) & (hsv[:, :, 0] >= 92) & (hsv[:, :, 0] <= 136) & (hsv[:, :, 1] >= 42) & ((b_f - r_f) >= 15.0)
    elif kind == "paper_cup":
        # Track the warm cream-white cup rim/wall (survives close-up blur cleanly, see 145528-cup-contact-rwrist.jpg!)
        g_blur = cv2.resize(cv2.medianBlur(cv2.resize(gray, (W // 16, H // 16)), 3), (W, H)).astype(np.float32)
        mask = (~excl) & ((gray.astype(np.float32) - g_blur) >= 11.0) & (gray >= 115) & ((r_f - b_f) >= 5.0)
    else:
        # white_paper: cool-white blob (survives arm cast shadow via local background subtraction!)
        g_blur = cv2.resize(cv2.medianBlur(cv2.resize(gray, (W // 16, H // 16)), 3), (W, H)).astype(np.float32)
        mask = (~excl) & (((gray > med + 15.0) & ((r_f - b_f) <= 9.0)) | (((gray.astype(np.float32) - g_blur) >= 12.0) & (gray >= 95) & ((r_f - b_f) <= 4.0)))

    mask = cv2.morphologyEx(mask.astype(np.uint8), cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, np.ones((7, 7), np.uint8)) > 0

    n_c, _, stats, cents = cv2.connectedComponentsWithStats(mask.astype(np.uint8), connectivity=8)
    best = None
    best_s = -1.0
    min_a = 95 if kind == "water_bottle" else 150
    for i in range(1, n_c):
        bx, by, bw, bh, area = stats[i]
        if area < min_a or area > 95000:
            continue
        u, v = float(cents[i][0]), float(cents[i][1])
        d_pref = math.hypot(u - prefer_uv[0], v - prefer_uv[1]) if prefer_uv is not None else 0.0
        if prefer_uv is not None and d_pref > gate_px:
            continue
        s = float(area) / (1.0 + d_pref / 110.0)
        if s > best_s:
            best_s = s
            best = {"uv": [round(u, 1), round(v, 1)], "area": int(area), "bbox_xyxy": [int(bx), int(by), int(bx + bw), int(by + bh)]}
    return best
