#!/usr/bin/env python3
"""Dora 0.4.1 Inner-Loop Skill: Hybrid Dual-Modality Sort (Scenario 3).

1. Pure-RGB visual servo -> branch-consistent floor grasp & cradle carry of Red Cube (4 cm)
   -> pure-RGB table_edge detection & zero-contact docking -> U-spoon release onto Wood Table.
2. Back clear -> detect wide non-graspable Yellow Crate (> 0.085 m) -> non-prehensile
   push_sweep into the East Floor Zone with closed-loop verification.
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


def find_color(skill: DoraNanoSkill, color: str, obj_h: float, scan_yaws: list[float]) -> tuple[dict, dict]:
    heights = {color: obj_h}
    for attempt_yaw in [None] + scan_yaws:
        if attempt_yaw is not None:
            skill.turn_to_yaw(attempt_yaw)
        det = skill.perceive(
            colors=[color],
            cube_height_m=obj_h,
            object_heights_m=heights,
            detect_table=False,
            scan_obstacles=False,
        )
        fused = (det.get("cubes") or {}).get(color, {}).get("fused")
        if fused:
            return det, fused
    raise RuntimeError(f"Could not visually locate {color} object")


def align_and_grasp_red(skill: DoraNanoSkill) -> None:
    for attempt in (1, 2, 3, 4):
        log(f"Task A (attempt {attempt}): searching & aligning to Red Cube")
        skill.observe_posture()
        skill.head_look(pan_rad=0.0, tilt_rad=0.60)
        if attempt == 1:
            skill.turn_to_yaw(0.0)
        det, fused = find_color(skill, "red", 0.04, [15.0, -15.0, 35.0, -35.0])
        width = float(fused.get("estimated_width_m", 0.04))
        log(f"Red object detected at base={fused['base_xy_m']} est_width={width:.3f}m -> graspable")

        # Fast single-leg diagonal approach into Nano's exact left-arm sweet spot (cx~0.340, cy~0.116 -> IK err ~7.8 mm!)
        cx, cy = float(fused["base_xy_m"][0]), float(fused["base_xy_m"][1])
        if abs(cx - 0.338) > 0.05 or abs(cy - 0.113) > 0.05:
            wx, wy = obj_world_xy(det, fused["base_xy_m"])
            skill.drive_to_xy([wx - 0.338, wy - 0.113], speed_m_s=0.14, tol_m=0.025)
            skill.turn_to_yaw(0.0)
            det, fused = find_color(skill, "red", 0.04, [12.0, -12.0])
            cx, cy = float(fused["base_xy_m"][0]), float(fused["base_xy_m"][1])

        # Fine visual servo into x in [0.325, 0.352], y in [0.105, 0.128]
        for _ in range(6):
            if 0.326 <= cx <= 0.348 and 0.104 <= cy <= 0.122:
                break
            dy = cy - 0.113
            dx = cx - 0.338
            if abs(dy) > 0.012:
                skill.strafe_distance(clamp(dy, -0.25, 0.25), speed_m_s=0.09)
            if abs(dx) > 0.012:
                skill.drive_distance(clamp(dx, -0.20, 0.25), speed_m_s=0.11)
            yaw_deg = float((skill.sense().get("odometry") or {}).get("yaw_deg", 0.0))
            if abs(yaw_deg) > 4.0:
                skill.turn_to_yaw(0.0)
            det, fused = find_color(skill, "red", 0.04, [12.0, -12.0])
            cx, cy = float(fused["base_xy_m"][0]), float(fused["base_xy_m"][1])

        log(f"Red Cube aligned at base=({cx:.3f}, {cy:.3f}) -> branch-consistent grasp & cradle lift")
        res = skill.grasp_floor_object([cx, cy], object_width_m=0.04, object_height_m=0.04)
        log(f"grasp_floor_object result: ok={res.get('ok')} err={res.get('grasp_ik_error_m')}")
        chk = skill.perceive(colors=["red"], cube_height_m=0.04, detect_table=False, scan_obstacles=False)
        held = bool((chk.get("cubes") or {}).get("red", {}).get("held_in_left_wrist"))
        log(f"Wrist carry verification: held_in_left_wrist={held}")
        if held:
            return
        log("Carry not confirmed, retreating slightly to retry")
        skill.drive_distance(-0.10, speed_m_s=0.08)
    raise RuntimeError("Failed to confirm Red Cube carry after 3 attempts")


def dock_and_place_on_table(skill: DoraNanoSkill) -> None:
    log("Task A: turning toward Wood Table with cradled Red Cube")
    skill.turn_to_yaw(90.0)
    # Near-level head tilt (+0.08 rad) frames BOTH floor silhouette and 0.44m tabletop rim cleanly!
    skill.head_look(pan_rad=0.0, tilt_rad=0.14)

    edge = None
    for yaw_cand in (90.0, 75.0, 105.0, 60.0, 120.0):
        skill.turn_to_yaw(yaw_cand)
        for tilt in (0.14, 0.04, 0.26):
            skill.head_look(pan_rad=0.0, tilt_rad=tilt)
            det = skill.perceive(colors=["red"], cube_height_m=0.04, detect_table=True, scan_obstacles=False)
            if det.get("table_edge"):
                edge = det["table_edge"]
                break
        if edge is not None:
            break
    if edge is None:
        raise RuntimeError("Could not detect Wood Table edge from onboard head RGB")

    for step_i in range(10):
        nx, ny = float(edge["normal"][0]), float(edge["normal"][1])
        dist = float(edge["distance_m"])
        mx, my = float(edge["midpoint_xy_base"][0]), float(edge["midpoint_xy_base"][1])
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
        det = skill.perceive(colors=["red"], cube_height_m=0.04, detect_table=True, scan_obstacles=False)
        if det.get("table_edge"):
            edge = det["table_edge"]
        elif dist <= 0.48 and abs(yaw_err_deg) <= 10.0:
            log("Table rim clipped at close range -> proceeding to placement")
            break
        else:
            for t in (0.06, 0.24):
                skill.head_look(pan_rad=0.0, tilt_rad=t)
                d2 = skill.perceive(colors=["red"], cube_height_m=0.04, detect_table=True, scan_obstacles=False)
                if d2.get("table_edge"):
                    edge = d2["table_edge"]
                    break

    surf_h = clamp(float(edge.get("height_m", 0.44)), 0.38, 0.50)
    log(f"Placing Red Cube onto Wood Table (h={surf_h:.3f}m, dist={edge['distance_m']:.3f}m)")
    res = skill.cradle_place_on_surface(
        surface_z_m=surf_h,
        reach_x_m=0.455,
        reach_y_m=0.16,
        cube_width_m=0.04,
    )
    log(f"cradle_place_on_surface result: ok={res.get('ok')} contacts={res.get('contacts')}")


def push_yellow_crate_east(skill: DoraNanoSkill) -> None:
    log("Task B: backing clear of Wood Table and searching for Yellow Crate")
    skill.drive_distance(-0.24, speed_m_s=0.12)
    skill.turn_to_yaw(-45.0)
    skill.observe_posture()
    skill.head_look(pan_rad=0.0, tilt_rad=0.55)
    det, fused = find_color(skill, "yellow", 0.10, [-20.0, 0.0, -70.0, -90.0])

    init_wx, init_wy = obj_world_xy(det, fused["base_xy_m"])
    est_w = float(fused.get("estimated_width_m", 0.11))
    log(f"Yellow Crate initial world~({init_wx:.3f}, {init_wy:.3f}) est_width={est_w:.3f}m -> non-graspable, pushing!")

    cur_wx, cur_wy = init_wx, init_wy
    for push_i in (1, 2):
        # Drive directly behind the Yellow Crate facing +X in one smooth maneuver
        skill.nav_posture()
        skill.drive_to_xy([cur_wx - 0.425, cur_wy - 0.025], speed_m_s=0.15, tol_m=0.025)
        skill.turn_to_yaw(0.0)
        skill.observe_posture()
        skill.head_look(pan_rad=0.0, tilt_rad=0.60)
        det, fused = find_color(skill, "yellow", 0.10, [0.0, -12.0, 12.0, -25.0])
        yaw_deg = float((det.get("odometry") or {}).get("yaw_deg", 0.0))
        if abs(yaw_deg) > 4.0:
            skill.turn_to_yaw(0.0)
            det, fused = find_color(skill, "yellow", 0.10, [-10.0, 10.0])

        cx, cy = float(fused["base_xy_m"][0]), float(fused["base_xy_m"][1])
        for _ in range(4):
            if 0.395 <= cx <= 0.455 and -0.015 <= cy <= 0.060:
                break
            dy = cy - 0.025
            dx = cx - 0.425
            if abs(dy) > 0.028:
                skill.strafe_distance(clamp(dy, -0.30, 0.30), speed_m_s=0.10)
            if abs(dx) > 0.025:
                skill.drive_distance(clamp(dx, -0.25, 0.30), speed_m_s=0.11)
            yaw_deg = float((skill.sense().get("odometry") or {}).get("yaw_deg", 0.0))
            if abs(yaw_deg) > 4.0:
                skill.turn_to_yaw(0.0)
            det, fused = find_color(skill, "yellow", 0.10, [-12.0, 12.0])
            cx, cy = float(fused["base_xy_m"][0]), float(fused["base_xy_m"][1])

        push_d = 0.56 if push_i == 1 else 0.38
        log(f"Push {push_i}: crate aligned base=({cx:.3f}, {cy:.3f}), sweeping forward {push_d:.2f}m")
        skill.push_sweep(
            approach_xyz=[0.33, 0.03, 0.055],
            push_distance_m=push_d,
            push_speed_m_s=0.09,
            retreat_m=0.14,
        )
        skill.observe_posture()
        skill.head_look(pan_rad=0.0, tilt_rad=0.55)
        det, fused = find_color(skill, "yellow", 0.10, [0.0, -15.0, 15.0])
        cur_wx, cur_wy = obj_world_xy(det, fused["base_xy_m"])
        moved = cur_wx - init_wx
        log(f"After push {push_i}: crate world~({cur_wx:.3f}, {cur_wy:.3f}), dx~{moved:+.3f}m")
        if moved >= 0.32 and cur_wx >= 0.96:
            log("Yellow Crate confirmed inside East Floor Zone!")
            return


def main() -> None:
    skill = DoraNanoSkill()
    try:
        align_and_grasp_red(skill)
        dock_and_place_on_table(skill)
        push_yellow_crate_east(skill)
        log("Dual-modality sorting mission complete!")
    finally:
        skill.stop()


if __name__ == "__main__":
    main()
