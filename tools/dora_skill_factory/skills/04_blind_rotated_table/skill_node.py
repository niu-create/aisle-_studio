#!/usr/bin/env python3
"""Dora 0.4.1 Inner-Loop Skill: Pure-RGB Blind Rotated-Table Pick-and-Place (Scenario 4).

Zero world coordinates of the cube or rotated wooden table are provided or assumed.
1. Scans via onboard RGB to locate the Red Cube (ignoring the Blue distractor).
2. Visually servos into Nano's left-arm grasp zone and executes branch-consistent
   `grasp_floor_object` + wrist-camera carry verification.
3. Scans 360 deg in place via onboard head camera `table_edge` to discover the unknown
   rotated wooden table, aligns perpendicular to its detected normal, centers laterally,
   docks at 0.360 m standoff with zero contact, and releases via `cradle_place_on_surface`.
Uses ONLY DoraNanoSkill over Dora 0.4.1 IPC.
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


def find_red_blind(skill: DoraNanoSkill) -> tuple[dict, dict]:
    for step_i in range(10):
        det = skill.perceive(colors=["red"], cube_height_m=0.04, detect_table=False, scan_obstacles=False)
        fused = (det.get("cubes") or {}).get("red", {}).get("fused")
        if fused:
            return det, fused
        log(f"Blind scan step {step_i}: turning +36 deg to search for Red Cube")
        skill.turn_by(36.0)
    raise RuntimeError("Red Cube not found during 360 deg blind RGB scan")


def pick_red_blind(skill: DoraNanoSkill) -> None:
    for attempt in (1, 2):
        log(f"Attempt {attempt}: pure-RGB blind search for Red Cube")
        skill.observe_posture()
        skill.head_look(pan_rad=0.0, tilt_rad=0.60)
        det, fused = find_red_blind(skill)
        cx, cy = float(fused["base_xy_m"][0]), float(fused["base_xy_m"][1])
        log(f"Red Cube spotted at base=({cx:.3f}, {cy:.3f})")

        for _ in range(8):
            if 0.290 <= cx <= 0.330 and 0.150 <= cy <= 0.190:
                break
            bearing_deg = math.degrees(math.atan2(cy - 0.170, max(cx, 0.10)))
            if cx > 0.55 and abs(bearing_deg) > 14.0:
                skill.turn_by(clamp(bearing_deg * 0.8, -40.0, 40.0))
            else:
                dy = cy - 0.170
                dx = cx - 0.310
                if abs(dy) > 0.012:
                    skill.strafe_distance(clamp(dy, -0.25, 0.25), speed_m_s=0.09)
                if abs(dx) > 0.012:
                    skill.drive_distance(clamp(dx, -0.20, 0.25), speed_m_s=0.11)
            det, fused = find_red_blind(skill)
            cx, cy = float(fused["base_xy_m"][0]), float(fused["base_xy_m"][1])

        log(f"Red Cube visually aligned at base=({cx:.3f}, {cy:.3f}) -> grasping & cradling")
        res = skill.grasp_floor_object([cx, cy], object_width_m=0.04, object_height_m=0.04)
        log(f"grasp_floor_object: ok={res.get('ok')} err={res.get('grasp_ik_error_m')}")
        chk = skill.perceive(colors=["red"], cube_height_m=0.04, detect_table=False, scan_obstacles=False)
        held = bool((chk.get("cubes") or {}).get("red", {}).get("held_in_left_wrist"))
        log(f"Left wrist carry check: held={held}")
        if held:
            return
        log("Carry not confirmed -> backing slightly to retry")
        skill.drive_distance(-0.10, speed_m_s=0.08)
    raise RuntimeError("Failed to confirm Red Cube carry after 2 attempts")


def blind_search_and_place_on_rotated_table(skill: DoraNanoSkill) -> None:
    log("Blind 360 deg RGB search for rotated wooden table rim")
    # Near-level head tilt (+0.08 rad) keeps BOTH the floor silhouette and the 0.44m top rim unclipped!
    def scan_table_edge(cur_tilt: float = 0.14) -> dict | None:
        for t in (cur_tilt, 0.06, 0.24):
            skill.head_look(pan_rad=0.0, tilt_rad=t)
            d = skill.perceive(colors=["red"], cube_height_m=0.04, detect_table=True, scan_obstacles=False)
            if d.get("table_edge"):
                return d["table_edge"]
        return None

    edge = None
    for scan_i in range(15):
        cand = scan_table_edge(0.14)
        if cand is not None:
            nx, ny = float(cand["normal"][0]), float(cand["normal"][1])
            yerr = math.degrees(math.atan2(ny, nx))
            log(
                f"Detected wooden table rim on scan step {scan_i}: "
                f"dist={cand['distance_m']:.3f}m h={cand['height_m']:.3f}m yaw_err={yerr:+.1f}deg"
            )
            edge = cand
            break
        skill.turn_by(26.0)
    if edge is None:
        raise RuntimeError("Could not detect wooden table rim during 360 deg blind RGB scan")

    # Closed-loop perpendicular alignment to rotated table face + exact zero-contact standoff docking
    for dock_i in range(12):
        nx, ny = float(edge["normal"][0]), float(edge["normal"][1])
        dist = float(edge["distance_m"])
        mx, my = float(edge["midpoint_xy_base"][0]), float(edge["midpoint_xy_base"][1])
        height_m = float(edge["height_m"])
        yaw_err_deg = math.degrees(math.atan2(ny, nx))
        log(
            f"Rotated-table dock iter {dock_i}: dist={dist:.3f}m h={height_m:.3f}m "
            f"yaw_err={yaw_err_deg:+.1f}deg mid_y={my:+.3f}m"
        )
        if abs(yaw_err_deg) > 5.5:
            skill.turn_by(clamp(yaw_err_deg * 0.90, -40.0, 40.0))
        elif my < -0.18 or my > 0.24:
            skill.strafe_distance(clamp(my - 0.06, -0.22, 0.22), speed_m_s=0.09)
        elif dist > 0.56:
            # Close halfway while keeping table rim well inside camera FOV
            skill.drive_distance(clamp(dist - 0.48, 0.05, 0.25), speed_m_s=0.11)
        else:
            # Final blind-odometry docking leg from ~0.48 m -> exact 0.365 m standoff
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
        else:
            # Re-acquire table if turn overshot slightly
            nudge = math.copysign(18.0, yaw_err_deg)
            log(f"Re-acquiring table rim with nudge {nudge:+.1f} deg")
            skill.turn_by(nudge)
            re_edge = scan_table_edge(0.14)
            if re_edge is not None:
                edge = re_edge

    surf_h = clamp(float(edge.get("height_m", 0.44)), 0.38, 0.50)
    log(f"Releasing Red Cube onto rotated table (h={surf_h:.3f}m, standoff={edge['distance_m']:.3f}m)")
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
        pick_red_blind(skill)
        blind_search_and_place_on_rotated_table(skill)
        log("Blind rotated-table pick-and-place complete!")
    finally:
        skill.stop()


if __name__ == "__main__":
    main()
