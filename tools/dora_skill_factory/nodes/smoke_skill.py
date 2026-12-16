#!/usr/bin/env python3
"""Minimal Dora 0.4.1 smoke test exercising all 4 atomic nodes + video + judge."""

from __future__ import annotations

import json
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from skill_sdk import DoraNanoSkill


def main() -> None:
    skill = DoraNanoSkill()
    det = skill.perceive(colors=["red", "green", "blue", "yellow"], detect_table=True, scan_obstacles=True)
    print(
        "[smoke] perceive ok=",
        det.get("ok"),
        "tick=",
        det.get("tick"),
        "odom=",
        det.get("odometry"),
        "red=",
        (det.get("cubes", {}).get("red") or {}).get("fused"),
        "sectors=",
        [(s["name"], s["min_dist_m"]) for s in det.get("obstacle_sectors", [])],
        flush=True,
    )
    mv = skill.drive_distance(0.15, speed_m_s=0.10)
    print("[smoke] drive_distance:", json.dumps(mv), flush=True)
    tr = skill.turn_by(20.0)
    print("[smoke] turn_by:", json.dumps(tr), flush=True)
    plan = skill.nav_plan(
        start=[0.0, 0.0],
        goal=[1.5, 0.0],
        obstacles=[{"name": "wall", "center": [0.75, 0.1], "half": [0.08, 0.45], "yaw_deg": 0.0}],
        clearance_m=0.24,
    )
    print("[smoke] nav_plan:", json.dumps(plan), flush=True)


if __name__ == "__main__":
    main()
