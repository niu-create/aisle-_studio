#!/usr/bin/env python3
"""lidar_nav.py: 2D LiDAR (YDLIDAR Tmini on /dev/ttyUSB0) + Wheel Odometry 2D ICP Scan-Matcher
for Adora Nano small-room precision navigation (±1-2 cm, ±0.5 deg).
"""
import math
import struct
import time
import numpy as np


def parse_ydlidar_tmini_packets(buf, mask_deg=(133.0, 297.0), min_range=0.25, max_range=8.0):
    """Parse raw YDLIDAR Tmini 0xAA 0x55 3-byte-per-sample packets into (angles_rad, ranges_m)."""
    angs = []
    rngs = []
    i = 0
    n = len(buf)
    while i + 10 <= n:
        if buf[i] == 0xAA and buf[i + 1] == 0x55:
            ct, lsn, fsa, lsa, _cs = struct.unpack_from("<BBHHH", buf, i + 2)
            if lsn > 0 and i + 10 + 3 * lsn <= n:
                a0 = (fsa >> 1) / 64.0
                a1 = (lsa >> 1) / 64.0
                da = (a1 - a0) % 360.0
                for k in range(lsn):
                    raw_d = buf[i + 10 + 3 * k + 1] | (buf[i + 10 + 3 * k + 2] << 8)
                    dist_m = (raw_d >> 2) / 1000.0
                    ang_deg = (a0 + (da * k / max(1, lsn - 1))) % 360.0
                    if min_range <= dist_m <= max_range and not (mask_deg[0] <= ang_deg <= mask_deg[1]):
                        # YDLIDAR Tmini CCW angle in chassis frame: +X forward (0 deg), +Y left (90 deg)
                        angs.append(math.radians(ang_deg))
                        rngs.append(dist_m)
                i += 10 + 3 * lsn
                continue
        i += 1
    if not angs:
        return np.zeros((0,), dtype=float), np.zeros((0,), dtype=float)
    return np.asarray(angs, dtype=float), np.asarray(rngs, dtype=float)


def scan_to_xy(angs_rad, rngs_m):
    if len(angs_rad) == 0:
        return np.zeros((0, 2), dtype=float)
    return np.column_stack([rngs_m * np.cos(angs_rad), rngs_m * np.sin(angs_rad)])


def icp_2d_match(src_pts, ref_pts, init_pose=(0.0, 0.0, 0.0), max_corr_dist=0.30, n_iters=22):
    """Fast 2D point-to-point ICP (coarse yaw search ±18 deg + SVD refinement) aligning `src_pts`
    (in current chassis frame) onto `ref_pts` (in startup world frame).
    Returns `(x, y, yaw_rad, rmse_m, inlier_ratio)`.
    """
    if len(src_pts) < 25 or len(ref_pts) < 25:
        return float(init_pose[0]), float(init_pose[1]), float(init_pose[2]), 9.9, 0.0

    # Downsample for fast <15ms matching
    s_pts = src_pts[::2] if len(src_pts) > 180 else src_pts
    r_pts = ref_pts[::2] if len(ref_pts) > 220 else ref_pts

    x, y, yaw = float(init_pose[0]), float(init_pose[1]), float(init_pose[2])

    # 1) Coarse yaw grid search (±16 deg in 2 deg steps) around odom-predicted pose
    best_yaw = yaw
    best_cost = 1e9
    for dy_deg in range(-16, 17, 2):
        th = yaw + math.radians(dy_deg)
        c, s = math.cos(th), math.sin(th)
        tx = s_pts[:, 0] * c - s_pts[:, 1] * s + x
        ty = s_pts[:, 0] * s + s_pts[:, 1] * c + y
        d2 = (tx[:, None] - r_pts[None, :, 0]) ** 2 + (ty[:, None] - r_pts[None, :, 1]) ** 2
        min_d2 = np.min(d2, axis=1)
        cost = float(np.mean(np.minimum(min_d2, max_corr_dist ** 2)))
        if cost < best_cost:
            best_cost = cost
            best_yaw = th
    yaw = best_yaw

    # 2) Iterative SVD point-to-point ICP
    rmse = 9.9
    inlier_ratio = 0.0
    for it in range(n_iters):
        c, s = math.cos(yaw), math.sin(yaw)
        tx = s_pts[:, 0] * c - s_pts[:, 1] * s + x
        ty = s_pts[:, 0] * s + s_pts[:, 1] * c + y
        cur = np.column_stack([tx, ty])

        d2 = (cur[:, 0:1] - r_pts[None, :, 0]) ** 2 + (cur[:, 1:2] - r_pts[None, :, 1]) ** 2
        idx = np.argmin(d2, axis=1)
        min_d = np.sqrt(d2[np.arange(len(cur)), idx])

        thr = max_corr_dist if it < 6 else 0.14
        mask = min_d <= thr
        if int(mask.sum()) < 18:
            break
        inlier_ratio = float(mask.mean())
        rmse = float(np.sqrt(np.mean(min_d[mask] ** 2)))

        A = cur[mask]
        B = r_pts[idx[mask]]
        mu_A = A.mean(axis=0)
        mu_B = B.mean(axis=0)
        H = (A - mu_A).T @ (B - mu_B)
        U, _, Vt = np.linalg.svd(H)
        R_d = Vt.T @ U.T
        if np.linalg.det(R_d) < 0:
            Vt[-1, :] *= -1.0
            R_d = Vt.T @ U.T
        dyaw = math.atan2(R_d[1, 0], R_d[0, 0])
        dx, dy = (mu_B - R_d @ mu_A)

        # Apply incremental SE(2) update to (x, y, yaw)
        x_new = float(R_d[0, 0] * x + R_d[0, 1] * y + dx)
        y_new = float(R_d[1, 0] * x + R_d[1, 1] * y + dy)
        yaw = math.atan2(math.sin(yaw + dyaw), math.cos(yaw + dyaw))
        step_m = math.hypot(x_new - x, y_new - y)
        x, y = x_new, y_new
        if step_m < 0.0008 and abs(dyaw) < 0.0015:
            break

    return round(x, 4), round(y, 4), yaw, round(rmse, 4), round(inlier_ratio, 3)
