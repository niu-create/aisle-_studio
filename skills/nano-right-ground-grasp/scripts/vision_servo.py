#!/usr/bin/env python3
"""vision_servo.py: upgraded target & gripper-tip detection for head (cam6) and right-wrist (8891 RGB-D).

1) Head camera (640x480):
   - detect_head_block(img): finds compact dark block on cardboard/foam/floor using connected-component
     geometry (area, aspect ratio, fill ratio) + workspace ROI, ignoring robot chassis and long box edges.
   - detect_head_jaw(img): locates the green wrist camera bracket (HSV green) and the white gripper tip
     just below/forward of it, returning (u_jaw, v_jaw).
2) Right-wrist RGB-D (1280x720):
   - detect_wrist_block_rgbd(img, depth_m, intr): combines local depth-protrusion filtering (points
     standing above local support plane) with compact dark-region scoring so flat tape/box labels and
     distant floor shadows are rejected.
"""
import numpy as np
from PIL import Image


def _cc_candidates(mask):
    """Pure-numpy 4-connected component extractor returning list of (area, u, v, w, h, ys, xs)."""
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
        if area < 40:
            continue
        ya, xa = np.asarray(c_ys), np.asarray(c_xs)
        bw = int(xa.max() - xa.min() + 1)
        bh = int(ya.max() - ya.min() + 1)
        comps.append((area, float(xa.mean()), float(ya.mean()), bw, bh, ya, xa))
    return comps


def detect_head_block(img):
    """Detect the compact dark block in head camera (640x480) workspace ROI."""
    rgb = np.asarray(img.convert("RGB"))
    hsv = np.asarray(img.convert("HSV"))
    gray = rgb.mean(axis=2)
    H, W = gray.shape

    # Head camera workspace ROI: lower-right / center floor & small box, excluding left valve box & top background
    roi = np.zeros((H, W), dtype=bool)
    roi[int(H * 0.45):int(H * 0.96), int(W * 0.35):int(W * 0.88)] = True

    # Near-black pixels (gray < 38) have noisy HSV saturation up to 255; only filter saturation on brighter pixels
    mask = roi & (gray < 68) & ((gray < 38) | (hsv[:, :, 1] < 110))
    comps = _cc_candidates(mask)
    best = None
    best_score = -1.0
    for area, u, v, bw, bh, _, _ in comps:
        if not (100 <= area <= 3200):
            continue
        aspect = max(bw, bh) / max(1, min(bw, bh))
        fill = area / float(bw * bh)
        if aspect > 2.8 or fill < 0.36:
            continue
        # Prefer compact square-ish dark blocks in the middle of the floor workspace
        score = fill * min(area, 1200) / (aspect ** 0.7)
        if score > best_score:
            best_score = score
            best = {"visible": True, "uv": [round(u, 1), round(v, 1)], "area": area,
                    "bbox": [bw, bh], "fill": round(fill, 2)}
    return best or {"visible": False, "candidates": len(comps)}


def detect_head_jaw(img):
    """Detect the 3D-printed emerald-green wrist camera bracket and estimate the white gripper jaw tip in head camera (640x480)."""
    hsv = np.asarray(img.convert("HSV"))
    rgb = np.asarray(img.convert("RGB"))
    H, W, _ = hsv.shape
    h, s, v = hsv[:, :, 0], hsv[:, :, 1], hsv[:, :, 2]

    # 3D-printed matte emerald-green bracket has high saturation (S >= 185) and pure green hue (H in 83..112),
    # cleanly separating it from translucent yellow-green round joint covers (H ~ 70..78, S ~ 130..165)
    # and left valve-box dark tape (u < 0.18*W, S < 90).
    roi = np.zeros((H, W), dtype=bool)
    roi[int(H * 0.08):int(H * 0.88), int(W * 0.18):int(W * 0.85)] = True
    green = roi & (h >= 83) & (h <= 112) & (s >= 185) & (v >= 50)
    comps = _cc_candidates(green)
    bracket = None
    for area, u, v_c, bw, bh, ys, xs in sorted(comps, key=lambda c: -c[0]):
        if area >= 150:
            bracket = (area, u, v_c, bw, bh, ys, xs)
            break
    if bracket is None:
        return {"visible": False}

    _, ug, vg, bw, bh, g_ys, g_xs = bracket
    # In head-cam view (cam6), the green camera bracket cantilevers to the left (-u),
    # so the white gripper fingers extend DOWN and RIGHT (+u, +v) from (ug, vg).
    x0, x1 = max(0, int(ug + 10)), min(W, int(ug + 125))
    y0, y1 = max(0, int(vg + 25)), min(H, int(vg + 135))
    sub_rgb = rgb[y0:y1, x0:x1]
    sub_hsv = hsv[y0:y1, x0:x1]
    white = (sub_rgb.min(axis=2) > 155) & (sub_hsv[:, :, 1] < 55)
    wy, wx = np.nonzero(white)
    if len(wy) >= 60:
        v_cut = np.percentile(wy, 75)
        low_mask = wy >= v_cut
        lx, ly = wx[low_mask], wy[low_mask]
        u_jaw = float(np.median(lx)) + x0
        v_jaw = float(np.median(ly)) + y0
    else:
        u_jaw, v_jaw = ug + 68.0, vg + 86.0
    return {
        "visible": True,
        "bracket_uv": [round(ug, 1), round(vg, 1)],
        "jaw_uv": [round(u_jaw, 1), round(v_jaw, 1)],
    }


def detect_wrist_block_rgbd(img, depth_m, intr):
    """Detect compact dark 3D block in right-wrist RGB-D (640x480 / 1280x720), rejecting flat labels, giant side boxes & floor shadows."""
    hsv = np.asarray(img.convert("HSV"))
    gray = np.asarray(img.convert("L"))
    H, W = gray.shape

    # Exclude bottom-left robot chassis corner & top-left giant valve-box corner
    valid_d = (depth_m >= 0.14) & (depth_m <= 0.55) & np.isfinite(depth_m)
    mask = valid_d & (gray < 60) & ((gray < 38) | (hsv[:, :, 1] < 110))
    mask[:16, :] = False
    mask[:int(H * 0.28), :int(W * 0.14)] = False
    mask[int(H * 0.70):, :int(W * 0.62)] = False

    # Downsample 2x for fast connected components
    m_ds = mask[::2, ::2]
    comps = _cc_candidates(m_ds)
    best = None
    best_score = -1.0
    for area_ds, u_ds, v_ds, bw_ds, bh_ds, ys_ds, xs_ds in comps:
        area = area_ds * 4
        if not (220 <= area <= 16000):
            continue
        aspect = max(bw_ds, bh_ds) / max(1, min(bw_ds, bh_ds))
        fill = area_ds / float(bw_ds * bh_ds)
        if aspect > 2.8 or fill < 0.38:
            continue
        ys = ys_ds * 2
        xs = xs_ds * 2
        z_obj = float(np.median(depth_m[ys, xs]))
        # Check local ring around object to prefer 8..65 mm raised 3D blocks over flat tape (<4 mm) or tall boxes (>80 mm)
        y0, y1 = max(0, int(ys.min()) - 30), min(H, int(ys.max()) + 30)
        x0, x1 = max(0, int(xs.min()) - 30), min(W, int(xs.max()) + 30)
        ring = valid_d[y0:y1, x0:x1].copy()
        ring[max(0, int(ys.min()) - y0):int(ys.max()) - y0, max(0, int(xs.min()) - x0):int(xs.max()) - x0] = False
        protrusion = float(np.median(depth_m[y0:y1, x0:x1][ring]) - z_obj) if int(ring.sum()) >= 40 else 0.0
        if not (0.005 <= protrusion <= 0.075):
            continue
        raise_bonus = 1.6 if 0.012 <= protrusion <= 0.050 else 0.9
        score = fill * min(area, 4000) * raise_bonus / (aspect ** 0.8)
        if score > best_score:
            best_score = score
            u_c, v_c = u_ds * 2.0, v_ds * 2.0
            x_cam = (u_c - intr["cx"]) * z_obj / intr["fx"]
            y_cam = (v_c - intr["cy"]) * z_obj / intr["fy"]
            best = {
                "visible": True,
                "pixels": int(area),
                "uv": [round(u_c, 1), round(v_c, 1)],
                "xyz_cam_m": [round(x_cam, 4), round(y_cam, 4), round(z_obj, 4)],
                "distance_m": round(float(np.linalg.norm([x_cam, y_cam, z_obj])), 4),
                "protrusion_mm": round(protrusion * 1000.0, 1),
            }
    return best or {"visible": False, "candidates": len(comps)}


def detect_wrist_in_jaw(img):
    """Detect whether the dark block is physically held between the two white gripper fingers
    at the bottom-right aperture of the right-wrist camera (empty ~0..40 px, holding ~3000..15000 px).
    """
    gray = np.asarray(img.convert("L"))
    hsv = np.asarray(img.convert("HSV"))
    H, W = gray.shape
    patch_g = gray[int(H * 0.68):int(H * 0.99), int(W * 0.55):int(W * 0.90)]
    patch_s = hsv[int(H * 0.68):int(H * 0.99), int(W * 0.55):int(W * 0.90), 1]
    dark = (patch_g < 50) & ((patch_g < 36) | (patch_s < 115))
    dark_px = int(dark.sum())
    return {"in_jaw": dark_px >= 600, "dark_pixels": dark_px}
