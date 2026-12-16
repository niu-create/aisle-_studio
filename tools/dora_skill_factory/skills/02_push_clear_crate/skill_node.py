#!/usr/bin/env python3
from __future__ import annotations
import math, os, sys
sys.path.insert(0, os.environ["DORA_NODES_DIR"])
from skill_sdk import DoraNanoSkill


SWEEP_M = 0.56
# A 4 degree residual produces less than 4 cm of cross-track travel per sweep.
EAST_TOL_RAD = math.radians(4.0)
NORTH_PLAN_LIMIT_M = 0.23


def log(message):
    print(f"[skill] {message}", flush=True)


def base_pose(sample):
    if not sample["wheel_guard"]["ok"]:
        raise RuntimeError("Wheel support lost")
    odom = sample["odometry"]
    x, y, yaw = odom["x_m"], odom["y_m"], odom["yaw_rad"]
    if not all(math.isfinite(v) for v in (x, y, yaw)):
        raise RuntimeError("Invalid wheel odometry")
    if y > 0.25:
        raise RuntimeError(f"North travel limit exceeded at y={y:.3f}")
    return x, y, math.atan2(math.sin(yaw), math.cos(yaw))


def observe(skill):
    for tilt in (None, 0.60, 0.35):
        if tilt is not None:
            log(f"Reacquiring yellow crate at head tilt {tilt:.2f}")
            skill.head_look(pan_rad=0.0, tilt_rad=tilt)
        sample = skill.perceive(
            colors=["yellow"],
            object_heights_m={"yellow": 0.10},
            detect_table=False,
        )
        pose = base_pose(sample)
        fused = sample["cubes"].get("yellow", {}).get("fused")
        if not fused:
            continue
        x, y = fused["base_xy_m"]
        width = fused["estimated_width_m"]
        if all(math.isfinite(v) for v in (x, y, width)) and x > 0 and width > 0:
            log(f"Crate base=({x:.3f}, {y:.3f}) m, width={width:.3f} m, "
                f"robot y={pose[1]:.3f} m, yaw={math.degrees(pose[2]):+.1f} deg")
            return pose, x, y, width
    raise RuntimeError("Yellow crate could not be localized")


def world_xy(obs):
    (rx, ry, yaw), x, y, _ = obs
    return (rx + x * math.cos(yaw) - y * math.sin(yaw),
            ry + x * math.sin(yaw) + y * math.cos(yaw))


def face_east(skill):
    log("Folding arms and turning east")
    skill.nav_posture()
    base_pose(skill.sense())
    skill.turn_to_yaw(0.0)
    skill.observe_posture()


def check_travel(pose, forward=0.0, left=0.0):
    _, y, yaw = pose
    end_y = y + forward * math.sin(yaw) + left * math.cos(yaw)
    if max(y, end_y) > NORTH_PLAN_LIMIT_M:
        raise RuntimeError(f"Insufficient guide-wall clearance for move to y={end_y:.3f}")


def align(skill, obs):
    heading_corrected = False
    for _ in range(8):
        pose, x, y, _ = obs
        yaw = pose[2]
        if abs(yaw) > EAST_TOL_RAD:
            if heading_corrected:
                raise RuntimeError(f"East heading unavailable, yaw={math.degrees(yaw):+.1f} deg")
            # Correct the measured residual once. Replaying the posture sequence
            # here can reintroduce the same yaw error before every observation.
            log(f"Trimming yaw by {-math.degrees(yaw):+.1f} deg")
            skill.turn_by(-math.degrees(yaw), turn_rate=0.30)
            heading_corrected = True
        elif not -0.01 <= y <= 0.06:
            left = max(-0.20, min(0.20, y - 0.025))
            check_travel(pose, left=left)
            log(f"Strafing {left:+.3f} m to align the paddle")
            skill.strafe_distance(left, speed_m_s=0.08)
        elif not 0.40 <= x <= 0.45:
            forward = max(-0.20, min(0.35, x - 0.425))
            check_travel(pose, forward=forward)
            log(f"Adjusting rear-face clearance by {forward:+.3f} m")
            skill.drive_distance(forward, speed_m_s=0.11)
        else:
            check_travel(pose, forward=SWEEP_M)
            log(f"Paddle aligned behind crate at ({x:.3f}, {y:.3f}) m")
            return
        obs = observe(skill)
    raise RuntimeError("Crate remained outside the paddle alignment window")


def main():
    skill = DoraNanoSkill()
    try:
        face_east(skill)
        log("Measuring yellow crate before contact")
        obs = observe(skill)
        initial_x, _ = world_xy(obs)
        if obs[3] <= 0.085:
            raise RuntimeError(f"Measured width {obs[3]:.3f} m does not confirm the push target")
        log(f"Width exceeds jaw opening, initial world x={initial_x:.3f} m")

        for attempt in range(1, 4):
            align(skill, obs)
            log(f"Starting eastward sweep {attempt}")
            skill.push_sweep(
                approach_xyz=[0.33, 0.03, 0.055],
                push_distance_m=SWEEP_M,
                push_speed_m_s=0.09,
                retreat_m=0.14,
            )
            log("Measuring crate after retreat")
            obs = observe(skill)
            wx, wy = world_xy(obs)
            dx = wx - initial_x
            log(f"Crate world=({wx:.3f}, {wy:.3f}) m, eastward travel={dx:.3f} m")
            if dx >= 0.36 and 1.00 <= wx <= 1.65 and -0.35 <= wy <= 0.35:
                log("Yellow crate verified inside east target zone")
                return
            if wx > 1.65 or abs(wy) > 0.35:
                raise RuntimeError("Crate outside the recoverable eastward push corridor")
            if attempt < 3:
                face_east(skill)
                obs = observe(skill)
        raise RuntimeError("Target position unverified after three sweeps")
    finally:
        log("Stopping base")
        skill.stop()


if __name__ == "__main__":
    main()
