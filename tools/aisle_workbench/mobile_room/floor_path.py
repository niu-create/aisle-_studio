"""Sequential Nano floor placement using the pinned scene and contact solver."""

import math
import numpy as np
from scipy.optimize import least_squares

from nano_grasp_scene import FLOOR_Z
from navigation import rot


TOLERANCE = 0.030
MAX_ATTEMPTS = 3
LABELS = ("白色方块", "黑块")


def half_extent(box):
    return abs(rot(box.yaw)) @ (box.size[:2] / 2)


def _vertical(arm, local, z):
    # At heading pi/2 the world-aligned parallel pads require roll == yaw joint.
    xyz = np.r_[local, z]

    def residual(joints):
        return np.r_[
            arm.tcp(np.r_[joints, -0.28]) - xyz,
            0.1 * (joints[1:4].sum() - np.pi / 2),
            0.1 * (joints[4] - joints[0]),
        ]

    fit = least_squares(
        residual, [-1.48, -0.45, 2.28, -0.26, -1.48], bounds=(arm.lo[:5], arm.hi[:5]), gtol=1e-11
    )
    if np.linalg.norm(fit.fun) > 0.0003:
        raise ValueError("该停靠位置无法垂直进给")
    return fit.x


def _blocked(a, b, center, half):
    """Swept point vs expanded axis-aligned box. The base has a fixed yaw."""
    lo, hi = 0.0, 1.0
    for x, d, radius in zip(a - center, b - a, half):
        if abs(d) < 1e-10:
            if abs(x) > radius:
                return False
        else:
            left, right = (-radius - x) / d, (radius - x) / d
            lo = max(lo, min(left, right))
            hi = min(hi, max(left, right))
            if lo > hi:
                return False
    return True


def _plans(arm, boxes, positions, base, k, goal, rotation):
    target = positions[k]
    # Only existing room bodies and measured object positions participate.
    bounds = [
        (pos[:2], half_extent(box) + 0.192)
        for pos, box in zip(positions, boxes)
        if pos[2] - box.size[2] / 2 <= FLOOR_Z + 0.212
    ]
    entry = np.array([base[0] + 0.61, base[1]]) if base[0] < -1.45 else base
    candidates = [
        (0.11, -0.36),
        (0.10, -0.33),
        (0.11, -0.257),
        (0.10, -0.259),
        (0.115, -0.261),
        (0.09, -0.37),
        (0.12, -0.39),
    ]
    offsets = [(np.array(xy), np.array(xy)) for xy in candidates]
    if k and not np.array_equal(boxes[k].center[:2], boxes[2].center[:2]):
        # Keep the base in the aisle between the stand and the platform. Reach
        # across the sampled offset with the arm, then return to the nominal
        # reach while carrying, without moving the requested drop point.
        shift = rotation.T @ np.array([target[0] - boxes[2].center[0], 0.0])
        offsets += [(xy + shift, xy) for _, xy in offsets[2:5]]
    for local, release in offsets:
        dock = target[:2] - rotation @ local
        drop = goal - rotation @ release
        route = (base, entry, dock, drop)
        if any(_blocked(a, b, c, half) for a, b in zip(route, route[1:]) for c, half in bounds):
            continue
        height = 0.125
        land = FLOOR_Z + boxes[k].size[2] / 2 + 0.001
        try:
            high = _vertical(arm, local, height)

            def line(reach, z):
                return [_vertical(arm, reach, h) for h in np.linspace(height, z, 13)[1:]]

            down, lower = line(local, target[2]), line(release, land)
            above_goal = high if np.array_equal(local, release) else _vertical(arm, release, height)
        except ValueError:
            continue
        yield local, route, high, down, lower, above_goal


def _move_pair_stage(move, k, plan, close, attempt):
    _, (base, entry, dock, drop), high, down, lower, above_goal = plan
    opened = -0.28
    grip, width = close[k]
    if not np.array_equal(base, entry):
        move(k, "entry", end=entry, q=np.r_[high, opened])
    move(k, "transit" if k or attempt else "dock", end=dock, q=np.r_[high, opened])
    move(k, "stop", 0.55)

    def line(phase, knots, jaw):
        for pose in knots:
            move(k, phase, 0.12 + attempt * 0.03, q=np.r_[pose, jaw])

    line("descend", down, opened)
    move(k, "close", 0.83, q=np.r_[down[-1], grip], gap=width)
    line("lift", down[-2::-1] + [high], grip)
    move(k, "hold", 0.85)
    move(k, "carry", end=drop, q=np.r_[above_goal, grip])
    move(k, "stop", 0.42)
    line("lower", lower, grip)
    move(k, "open", 0.83, q=np.r_[lower[-1], opened], gap=0.074)
    line("retreat", lower[-2::-1] + [above_goal], opened)
    move(k, "settle", 1.6)


def _verify(k, attempt, frames, commands, bodies, step_s, goals):
    start = attempt["start_step"]
    finger_ids = {i for i, b in enumerate(bodies) if b["name"] in ("right0", "right1")}
    chassis = next(i for i, b in enumerate(bodies) if b["name"] == "measured_chassis")

    def hits(frame, h):
        return {a if b == h + 1 else b for a, b in frame["contacts"] if h + 1 in (a, b)}

    def steady(frame, h):
        speed, spin = frame["speed"][h]
        return (
            hits(frame, h) == {0}
            and math.dist(frame["objects"][h][:2], goals[h]) <= TOLERANCE
            and speed < 0.02
            and spin < 0.8
        )

    base = attempt["dock_xy_m"]
    stable = 0
    lift = 0.0
    held_free = white_remains = stationary = clear = True
    carrying = False
    for i in range(start, len(frames)):
        frame = frames[i]
        phase, xy = commands[i // 10][3:5]
        if phase in ("descend", "close", "lift"):
            stationary &= math.dist(base, xy) < 1e-6
        if phase == "hold":
            carrying = True
        elif phase == "lower":
            carrying = False
        if carrying:
            held_free &= hits(frame, k) == finger_ids
            lift = max(lift, frame["objects"][k][2] - attempt["from_m"][2])
        if k:
            white_remains &= steady(frame, 0)
        if any(chassis in contact for contact in frame["contacts"]):
            clear = False
        stable = stable + 1 if phase == "settle" and steady(frame, k) else 0
    at_goal = math.dist(frames[-1]["objects"][k][:2], goals[k]) <= TOLERANCE
    return dict(
        stable_1s=stable * step_s >= 1.0,
        closed_stationary=stationary,
        held_free=held_free,
        white_remains=white_remains,
        lift=lift > 0.025,
        target=at_goal,
        chassis_clear=clear,
    )


def run_floor_pair(
    arm, boxes, goals, rotation, close, move, commands, evaluate, current_base, bodies, step_s
):
    if any(box.yaw for box in boxes[2:]):
        raise ValueError("双块定点抓放仅支持旋转白块和黑块")
    records = []
    results = dict(attempts=records, verification={})
    frames = []
    positions = [np.array(box.center, float) for box in boxes]
    for k, name in enumerate(LABELS):
        tried = []
        for attempt in range(MAX_ATTEMPTS):
            plans = _plans(arm, boxes, positions, current_base(), k, goals[k], rotation)
            plan = next((p for p in plans if p[0].tolist() not in tried), None)
            if plan is None:
                reason = f"{name} 未找到可达且不与现有物体重叠的垂直抓放停靠位。"
                if not frames:
                    raise ValueError(reason)
                results["error"] = reason
                return frames, results
            local, (_, _, dock, drop), *_ = plan
            tried.append(local.tolist())
            record = dict(
                target=name,
                attempt=attempt + 1,
                start_step=len(frames),
                from_m=positions[k].tolist(),
                dock_xy_m=dock.tolist(),
                drop_xy_m=drop.tolist(),
                offset_m=local.tolist(),
            )
            records.append(record)
            _move_pair_stage(move, k, plan, close, attempt)
            # The worker accepts complete paths. Extend the immutable prefix and
            # replay it, never editing body transforms or respawning a lost block.
            updated = evaluate()
            if frames and frames != updated[: len(frames)]:
                raise ValueError("接触仿真的已执行轨迹不一致，无法继续重试")
            frames = updated
            positions[:2] = [np.array(obj[:3]) for obj in frames[-1]["objects"]]
            checks = _verify(k, record, frames, commands, bodies, step_s, goals)
            results["verification"][str(k)] = checks
            record.update(
                end_step=len(frames),
                final_m=positions[k].tolist(),
                passed=all(checks.values()),
                checks=checks,
            )
            if record["passed"]:
                break
            if not checks["white_remains"] or not checks["chassis_clear"]:
                results["error"] = f"{name} 阶段已放置白块被扰动或底盘发生接触，停止执行。"
                return frames, results
        else:
            results["error"] = f"{name} 已尝试 {MAX_ATTEMPTS} 次，接触、抬升或落点稳定检查未通过。"
            return frames, results
    return frames, results
