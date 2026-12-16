#!/usr/bin/env python3
"""Dora 0.4.1 Inner-Loop Skill: S-Chicane Narrow-Gate A* Slalom & Cyan Inspection (Scenario 5).

Uses skill.nav_plan (caller-supplied A*) + waypoint sparsification across three S-chicane
sub-goals so Nano glides smoothly with zero wall contacts, then discriminates the Cyan Target
Beacon from the Purple Distractor Pillar via onboard RGB and servos to inspection standoff.
Uses ONLY DoraNanoSkill over Dora 0.4.1 IPC (zero privileged state).
"""

from __future__ import annotations

import math
import os
import sys

sys.path.insert(0, os.environ["DORA_NODES_DIR"])
from skill_sdk import DoraNanoSkill

OBSTACLES = [
    {"name": "West South Wall", "center": [0.75, -0.32], "half": [0.07, 0.38], "yaw_deg": 0.0},
    {"name": "East North Wall", "center": [1.80, 0.34], "half": [0.07, 0.38], "yaw_deg": 0.0},
    {"name": "Purple Distractor Pillar", "center": [2.42, 0.32], "half": [0.06, 0.06], "yaw_deg": 0.0},
]


def log(msg: str) -> None:
    print(f"[skill] {msg}", flush=True)


def pose(state: dict) -> tuple[float, float, float]:
    guard = state["wheel_guard"]
    if not guard["ok"]:
        raise RuntimeError(f"wheel guard tripped: {guard}")
    od = state["odometry"]
    vals = (float(od["x_m"]), float(od["y_m"]), float(od["yaw_rad"]))
    if not all(math.isfinite(v) for v in vals):
        raise RuntimeError("invalid odometry")
    return vals


def sparsify_waypoints(pts: list[list[float]], min_sep: float = 0.28) -> list[list[float]]:
    if len(pts) <= 2:
        return pts
    kept = [pts[0]]
    for p in pts[1:-1]:
        if math.dist(p, kept[-1]) >= min_sep:
            kept.append(p)
    if math.dist(pts[-1], kept[-1]) > 0.04:
        kept.append(pts[-1])
    else:
        kept[-1] = pts[-1]
    return kept


def navigate_leg(skill: DoraNanoSkill, label: str, goal: tuple[float, float]) -> None:
    log(f"{label}: A* planning to ({goal[0]:.2f}, {goal[1]:.2f})")
    x, y, _ = pose(skill.sense())
    for attempt in range(6):
        if math.hypot(goal[0] - x, goal[1] - y) <= 0.08:
            return
        plan = skill.nav_plan(
            start=[x, y],
            goal=[goal[0], goal[1]],
            obstacles=OBSTACLES,
            clearance_m=0.30,
            bounds=[-0.5, 3.0, -1.2, 1.2],
        )
        if not plan.get("ok") or not plan.get("waypoints"):
            raise RuntimeError(f"{label}: A* failed from ({x:.3f}, {y:.3f}) -> {plan}")
        pts = list(plan["waypoints"])
        while len(pts) > 1 and math.dist(pts[0], (x, y)) <= 0.05:
            pts.pop(0)
        pts = sparsify_waypoints(pts, min_sep=0.30)
        skill.follow_waypoints(pts, speed_m_s=0.18, tol_m=0.07)
        x, y, _ = pose(skill.sense())
        log(f"{label} pass {attempt + 1}: odom=({x:.3f}, {y:.3f})")
        if math.hypot(goal[0] - x, goal[1] - y) <= 0.08:
            return
    raise RuntimeError(f"{label}: did not reach ({goal[0]:.2f}, {goal[1]:.2f}); at ({x:.3f}, {y:.3f})")


def perceive_cyan(skill: DoraNanoSkill) -> tuple[tuple[float, float, float], tuple[float, float] | None]:
    det = skill.perceive(
        colors=["cyan", "purple"],
        object_heights_m={"cyan": 0.20, "purple": 0.20},
        detect_table=False,
        scan_obstacles=False,
    )
    pos = pose(det)
    purple = (det.get("cubes") or {}).get("purple", {}).get("fused")
    if purple:
        log(f"Ignoring purple distractor at dist={purple['distance_m']:.3f}m")
    fused = (det.get("cubes") or {}).get("cyan", {}).get("fused")
    if fused:
        d = float(fused["distance_m"])
        b_deg = math.degrees(float(fused["bearing_rad"]))
        if math.isfinite(d) and math.isfinite(b_deg) and d > 0:
            return pos, (d, b_deg)
    return pos, None


def inspect_cyan_beacon(skill: DoraNanoSkill) -> None:
    log("Acquiring Cyan Target Beacon from east vantage")
    skill.turn_to_yaw(0.0, turn_rate=0.60)
    skill.head_look(pan_rad=0.0, tilt_rad=0.35)
    scan_yaws = iter((15.0, -15.0, 35.0, -35.0, 55.0, -55.0))
    settled = False

    for _ in range(18):
        _, target = perceive_cyan(skill)
        if target is None:
            settled = False
            cand = next(scan_yaws, None)
            if cand is None:
                raise RuntimeError("Cyan Target Beacon not detected after scan")
            log(f"Scanning at yaw {cand:+.1f} deg for cyan beacon")
            skill.turn_to_yaw(cand, turn_rate=0.55)
            continue

        dist, bearing_deg = target
        log(f"Cyan RGB observation: dist={dist:.3f}m bearing={bearing_deg:+.1f}deg")
        if 0.32 <= dist <= 0.54 and abs(bearing_deg) <= 15.0:
            if settled:
                log("Cyan Target Beacon inspection confirmed at rest")
                return
            skill.stop()
            settled = True
            continue

        settled = False
        if abs(bearing_deg) > 10.0:
            skill.turn_by(bearing_deg * 0.9, turn_rate=0.50)
            continue

        step_m = max(-0.12, min(0.18, dist - 0.42))
        log(f"Servoing range by {step_m:+.3f}m toward Cyan Target Beacon")
        skill.drive_distance(step_m, speed_m_s=0.14)

    raise RuntimeError("Cyan inspection loop did not converge")


def main() -> None:
    skill = DoraNanoSkill()
    try:
        log("Tucking arms for S-chicane transit")
        skill.nav_posture()
        navigate_leg(skill, "north entry", (0.12, 0.56))
        navigate_leg(skill, "center chicane north", (1.30, 0.56))
        navigate_leg(skill, "center chicane south", (1.30, -0.44))
        navigate_leg(skill, "east vantage", (1.96, -0.34))
        inspect_cyan_beacon(skill)
    finally:
        skill.stop()


if __name__ == "__main__":
    main()
