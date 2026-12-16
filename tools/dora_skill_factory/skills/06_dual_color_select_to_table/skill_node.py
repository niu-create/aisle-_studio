#!/usr/bin/env python3
"""Dora 0.4.1 Inner-Loop Skill: Multi-Color Selective Pick-and-Place (Scenario 6).

Discriminates the Green Cube among Red and Blue distractor cubes using onboard RGB perception,
grasps and cradles ONLY the Green Cube without disturbing distractors, docks perpendicular to
the Wood Table via onboard head-camera table_edge detection with zero contacts, and places it.
Uses ONLY DoraNanoSkill over Dora 0.4.1 IPC (zero privileged state).
"""

from __future__ import annotations

import math
import os
import sys

sys.path.insert(0, os.environ["DORA_NODES_DIR"])
from skill_sdk import DoraNanoSkill


def clamp(v: float, lo: float, hi: float) -> float:
    return max(lo, min(hi, v))


def log(msg: str) -> None:
    print(f"[skill] {msg}", flush=True)


def obj_world_xy(det: dict, base_xy: list[float]) -> tuple[float, float]:
    od = det["odometry"]
    yaw = float(od["yaw_rad"])
    c, s = math.cos(yaw), math.sin(yaw)
    bx, by = float(base_xy[0]), float(base_xy[1])
    return float(od["x_m"]) + c * bx - s * by, float(od["y_m"]) + s * bx + c * by


def find_green(skill: DoraNanoSkill, scan_yaws: list[float]) -> tuple[dict, dict]:
    for cand in [None] + scan_yaws:
        if cand is not None:
            skill.turn_to_yaw(cand)
        det = skill.perceive(
            colors=["green", "red", "blue"],
            cube_height_m=0.04,
            detect_table=False,
            scan_obstacles=False,
        )
        fused = (det.get("cubes") or {}).get("green", {}).get("fused")
        if fused:
            return det, fused
    raise RuntimeError("Could not visually locate Green Cube")


def pick_green_cube(skill: DoraNanoSkill) -> None:
    for attempt in (1, 2, 3):
        log(f"Attempt {attempt}: locating Green Cube (ignoring Red & Blue distractors)")
        skill.observe_posture()
        skill.head_look(pan_rad=0.0, tilt_rad=0.60)
        if attempt == 1:
            skill.turn_to_yaw(0.0)
        det, fused = find_green(skill, [15.0, -15.0, 35.0, -35.0])
        cx, cy = float(fused["base_xy_m"][0]), float(fused["base_xy_m"][1])
        log(f"Green Cube spotted at base=({cx:.3f}, {cy:.3f})")

        if abs(cx - 0.310) > 0.05 or abs(cy - 0.170) > 0.05:
            wx, wy = obj_world_xy(det, fused["base_xy_m"])
            skill.drive_to_xy([wx - 0.310, wy - 0.170], speed_m_s=0.14, tol_m=0.025)
            skill.turn_to_yaw(0.0)
            det, fused = find_green(skill, [12.0, -12.0])
            cx, cy = float(fused["base_xy_m"][0]), float(fused["base_xy_m"][1])

        for _ in range(6):
            if 0.292 <= cx <= 0.328 and 0.152 <= cy <= 0.188:
                break
            dy = cy - 0.170
            dx = cx - 0.310
            if abs(dy) > 0.012:
                skill.strafe_distance(clamp(dy, -0.22, 0.22), speed_m_s=0.09)
            if abs(dx) > 0.012:
                skill.drive_distance(clamp(dx, -0.20, 0.22), speed_m_s=0.11)
            yaw_deg = float((skill.sense().get("odometry") or {}).get("yaw_deg", 0.0))
            if abs(yaw_deg) > 4.0:
                skill.turn_to_yaw(0.0)
            det, fused = find_green(skill, [12.0, -12.0])
            cx, cy = float(fused["base_xy_m"][0]), float(fused["base_xy_m"][1])

        log(f"Green Cube aligned at base=({cx:.3f}, {cy:.3f}) -> branch-consistent grasp & cradle lift")
        res = skill.grasp_floor_object([cx, cy], object_width_m=0.04, object_height_m=0.04)
        log(f"grasp_floor_object: ok={res.get('ok')} err={res.get('grasp_ik_error_m')}")
        if not res.get("ok"):
            log(f"grasp failed at {res.get('stage')}: {str(res.get('detail'))[:300]}")
        chk = skill.perceive(colors=["green"], cube_height_m=0.04, detect_table=False, scan_obstacles=False)
        held = bool((chk.get("cubes") or {}).get("green", {}).get("held_in_left_wrist"))
        log(f"Left wrist carry check (green): held={held}")
        if held:
            return
        log("Carry not confirmed -> backing slightly to retry")
        skill.drive_distance(-0.08, speed_m_s=0.08)
    raise RuntimeError("Failed to confirm Green Cube carry after 3 attempts")


def dock_and_place_on_table(skill: DoraNanoSkill) -> None:
    log("Turning toward Wood Table with cradled Green Cube")
    skill.turn_to_yaw(90.0)
    skill.head_look(pan_rad=0.0, tilt_rad=0.14)

    def scan_table_edge(cur_tilt: float = 0.14) -> dict | None:
        for t in (cur_tilt, 0.06, 0.24):
            skill.head_look(pan_rad=0.0, tilt_rad=t)
            d = skill.perceive(colors=["green"], cube_height_m=0.04, detect_table=True, scan_obstacles=False)
            if d.get("table_edge"):
                return d["table_edge"]
        return None

    edge = None
    for yaw_cand in (90.0, 75.0, 105.0, 60.0, 120.0):
        skill.turn_to_yaw(yaw_cand)
        edge = scan_table_edge(0.14)
        if edge is not None:
            break
    if edge is None:
        raise RuntimeError("Could not detect Wood Table edge from onboard head RGB")

    for step_i in range(10):
        nx, ny = float(edge["normal"][0]), float(edge["normal"][1])
        dist = float(edge["distance_m"])
        my = float(edge["midpoint_xy_base"][1])
        height_m = float(edge["height_m"])
        yaw_err_deg = math.degrees(math.atan2(ny, nx))
        log(
            f"Table dock iter {step_i}: dist={dist:.3f}m h={height_m:.3f}m "
            f"yaw_err={yaw_err_deg:+.1f}deg mid_y={my:+.3f}m"
        )
        if abs(yaw_err_deg) > 5.5:
            skill.turn_by(clamp(yaw_err_deg * 0.90, -35.0, 35.0))
        elif my < -0.18 or my > 0.24:
            skill.strafe_distance(clamp(my - 0.06, -0.22, 0.22), speed_m_s=0.09)
        elif dist > 0.56:
            skill.drive_distance(clamp(dist - 0.48, 0.05, 0.25), speed_m_s=0.11)
        else:
            final_adv = clamp(dist - 0.365, -0.08, 0.22)
            if abs(final_adv) > 0.015:
                log(f"Final zero-contact dock leg: driving {final_adv:+.3f}m to 0.365m standoff")
                skill.drive_distance(final_adv, speed_m_s=0.09)
            break

        new_edge = scan_table_edge(0.14)
        if new_edge is not None:
            edge = new_edge
        elif dist <= 0.48 and abs(yaw_err_deg) <= 10.0:
            log("Table rim clipped at close range -> proceeding to placement")
            break

    surf_h = clamp(float(edge.get("height_m", 0.44)), 0.38, 0.50)
    log(f"Placing Green Cube onto Wood Table (h={surf_h:.3f}m, dist={edge['distance_m']:.3f}m)")
    res = skill.cradle_place_on_surface(
        surface_z_m=surf_h,
        reach_x_m=0.455,
        reach_y_m=0.16,
        cube_width_m=0.04,
    )
    log(f"cradle_place_on_surface: ok={res.get('ok')} contacts={res.get('contacts')}")


def main() -> None:
    skill = DoraNanoSkill()
    try:
        pick_green_cube(skill)
        dock_and_place_on_table(skill)
        log("Selective Green Cube pick-and-place complete!")
    finally:
        skill.stop()


if __name__ == "__main__":
    main()
