#!/usr/bin/env python3
from __future__ import annotations
import math, os, sys
sys.path.insert(0, os.environ["DORA_NODES_DIR"])
from skill_sdk import DoraNanoSkill


WALLS = [
    {"name": "Center Barrier Wall", "center": [0.78, 0.20],
     "half": [0.07, 0.43], "yaw_deg": 0.0},
    {"name": "North Wing Wall", "center": [0.78, 0.96],
     "half": [0.07, 0.28], "yaw_deg": 0.0},
]


def log(message):
    print(f"[skill] {message}", flush=True)


def pose(state):
    guard = state["wheel_guard"]
    if not guard["ok"]:
        raise RuntimeError(f"wheel guard tripped: {guard}")
    odom = state["odometry"]
    values = odom["x_m"], odom["y_m"], odom["yaw_rad"]
    if not all(math.isfinite(v) for v in values):
        raise RuntimeError("invalid odometry")
    return values


def transit_leg(skill, name, goal):
    log(f"{name}: navigating to ({goal[0]:.2f}, {goal[1]:.2f})")
    x, y, _ = pose(skill.sense())
    for attempt in range(8):
        remaining = math.hypot(goal[0] - x, goal[1] - y)
        if remaining <= 0.055:
            return

        plan = skill.nav_plan(start=[x, y], goal=list(goal),
                              obstacles=WALLS, clearance_m=0.28)
        if not plan.get("ok") or not plan.get("waypoints"):
            raise RuntimeError(f"{name}: no route from ({x:.3f}, {y:.3f})")

        # The planner can include the current pose as its first waypoint.
        points = list(plan["waypoints"])
        while len(points) > 1 and math.dist(points[0], (x, y)) <= 0.035:
            points.pop(0)
        skill.follow_waypoints(points, speed_m_s=0.16, tol_m=0.035)

        # A bounded motion primitive can return partway through a leg.
        # Keep targeting this same gate until measured odometry reaches it.
        x, y, _ = pose(skill.sense())
        log(f"{name} pass {attempt + 1}: measured ({x:.3f}, {y:.3f})")
        if math.hypot(goal[0] - x, goal[1] - y) <= 0.055:
            return
    raise RuntimeError(f"{name}: gate still out of reach at ({x:.3f}, {y:.3f})")


def read_beacon(skill):
    det = skill.perceive(colors=["yellow"], object_heights_m={"yellow": 0.18},
                         detect_table=False)
    position = pose(det)
    fused = det["cubes"].get("yellow", {}).get("fused")
    if fused:
        bx, by = fused["base_xy_m"]
        distance = fused["distance_m"]
        bearing = fused["bearing_rad"]
        if (all(math.isfinite(v) for v in (bx, by, distance, bearing))
                and distance > 0 and math.hypot(bx, by) > 0):
            return position, (distance, math.degrees(bearing))
    return position, None


def inspect(skill):
    log("acquiring yellow beacon from the east vantage")
    skill.turn_to_yaw(55.0, turn_rate=0.65)
    skill.head_look(pan_rad=0.0, tilt_rad=0.35)
    scan = iter((35, 75, 15, 95, -10, 120, -45, 160, -90, -135))
    stopped = False

    for _ in range(24):
        (x, _, yaw), target = read_beacon(skill)
        if target is None:
            stopped = False
            heading = next(scan, None)
            if heading is None:
                raise RuntimeError("yellow beacon unavailable after scan")
            log(f"scanning at yaw {heading} deg")
            skill.turn_to_yaw(heading, turn_rate=0.65)
            continue

        distance, angle = target
        log(f"yellow RGB range {distance:.3f} m, bearing {angle:+.1f} deg")
        if 0.36 <= distance <= 0.48 and abs(angle) <= 12:
            if stopped:
                log("yellow inspection confirmed at rest")
                return
            skill.stop()
            stopped = True
            continue

        stopped = False
        if abs(angle) > 12:
            skill.turn_by(angle, turn_rate=0.55)
            continue

        travel = max(-0.10, min(0.15, distance - 0.42))
        # Keep range corrections east of the inflated wall face (x=1.13).
        dx = travel * math.cos(yaw)
        if dx < 0 and x + dx < 1.19:
            travel *= max(0.0, x - 1.19) / -dx
        if abs(travel) < 0.01:
            raise RuntimeError("insufficient wall clearance for range correction")
        log(f"adjusting inspection range by {travel:+.3f} m")
        skill.drive_distance(travel, speed_m_s=0.13)

    raise RuntimeError("yellow inspection did not converge")


def main():
    skill = DoraNanoSkill()
    try:
        log("folding arms for slalom transit")
        skill.nav_posture()
        transit_leg(skill, "south entry", (0.10, -0.70))
        transit_leg(skill, "south crossing", (1.33, -0.70))
        transit_leg(skill, "east vantage", (1.33, -0.19))
        inspect(skill)
    finally:
        skill.stop()


if __name__ == "__main__":
    main()
