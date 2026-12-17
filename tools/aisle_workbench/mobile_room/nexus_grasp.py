"""Nano on Studio Nexus3D: joint-space servos, free targets, contact-only grips.
The CPU worker advances the Rapier world owned by NexusState, not the GPU pipeline.
"""

import hashlib
import json
import math
import os
import subprocess
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
from scipy.optimize import least_squares
import xml.etree.ElementTree as ET


def transform(node):
    m = np.eye(4)
    if node is not None:
        m[:3, :3] = Rotation.from_euler("xyz", np.fromstring(node.get("rpy", "0 0 0"), sep=" ")).as_matrix()
        m[:3, 3] = np.fromstring(node.get("xyz", "0 0 0"), sep=" ")
    return m


class Arm:
    def __init__(self, folder, arm):
        self.side = arm
        self.sign = 1 if arm == "left" else -1
        robot = ET.parse(Path(folder) / "adora_nano.urdf")
        self.links = []
        limits = []
        for j in robot.findall("joint"):
            if not j.get("name").startswith(arm + "_"):
                continue
            child = j.find("child").get("link")
            axis = None
            if j.get("type") != "fixed":
                axis = np.fromstring(j.find("axis").get("xyz"), sep=" ")
                limits.append([float(j.find("limit").get(k)) for k in ("lower", "upper", "velocity")])
            self.links.append((j.find("parent").get("link"), child, transform(j.find("origin")), axis))
        self.lo, self.hi, self.speed = np.array(limits).T

    def fk(self, q):
        links = {"base_link": np.eye(4)}
        i = 0
        for par, child, t, axis in self.links:
            a = links[par] @ t
            if axis is not None:
                a[:3, :3] = a[:3, :3] @ Rotation.from_rotvec(axis * q[i]).as_matrix()
                i += 1
            links[child] = a
        return links

    def tcp(self, q):
        return (
            self.fk(q)[self.side + "_wrist_housing"]
            @ np.array([0.00971944, 0.00235211 * self.sign, -0.108, 1])
        )[:3]


from nano_grasp_scene import Box, FLOOR_Z
from navigation import rot

STEP = 0.002
HERE = Path(__file__).resolve().parent
ENGINE = "Nexus3D · CPU (Rapier)"
NAMES = [
    "right_j1_yaw",
    "right_j2_pitch",
    "right_j3_pitch",
    "right_j4_pitch",
    "right_j5_roll",
    "right_j6_gripper",
]


def worker():
    name = "nexus-grasp" + (".exe" if os.name == "nt" else "")
    for folder in (
        HERE,
        HERE.parents[2] / "app",
        Path(os.environ.get("CARGO_TARGET_DIR", HERE.parents[2] / "target")) / "debug",
        HERE.parents[2] / "target/debug",
        HERE.parents[2] / "target/release",
    ):
        path = folder / name
        if path.is_file():
            return path
    raise ValueError("请编译并安装 Studio 内置 nexus-grasp 后端。")


def shape(name, kind, pos, size, mu=0.7, mass=1.0, yaw=0.0, geometry="box", color=None):
    return dict(
        name=name,
        kind=kind,
        pos=list(pos),
        size=list(size),
        friction=float(mu),
        mass=float(mass),
        yaw=float(yaw),
        shape=geometry,
        color=list(color) if color is not None else [0.5, 0.55, 0.60],
    )


def make_arm(folder, side):
    arm = Arm(folder, side)
    arm.left = side == "left"
    arm.bend = 1.627184 if arm.left else 1.724
    return arm


def posture(arm, b, j, roll):
    c = arm.bend
    return np.array(
        [-1.53 if arm.left else -1.28, b, c, np.pi / 2 - b - c, 0.038359 if arm.left else roll, j]
    )


def grip_point(arm, q, depth):
    return (
        arm.fk(q)[arm.side + "_wrist_housing"] @ np.array([0.00971944, 0.00235211 * arm.sign, -depth, 1])
    )[:3]


def pose_z(arm, z, j, depth, roll):
    from scipy.optimize import brentq

    def error(b):
        return grip_point(arm, posture(arm, b, j, roll), depth)[2] - z

    if error(-0.84) > 0 or error(1.42) < 0:
        raise ValueError("目标高度超出当前机械臂范围")
    return posture(arm, brentq(error, -0.84, 1.42), j, roll)


def parked(arm):
    if arm.left:
        return np.array([1.28, 1.84, arm.lo[2] + 0.002, 1.38, arm.lo[4] + 0.002, -0.25])
    ticks = np.array([2040, 968, 3120, 2652, 2092, 1751])
    midpoint = np.array([2009.5, 2012, 2012, 1985.5, 2047, 1562])
    return (ticks - midpoint) * (2 * np.pi / 4095)


def at(arm, xyz, seed, depth):
    def objective(q):
        return np.r_[
            grip_point(arm, np.r_[q, seed[5]], depth) - xyz,
            0.003 * (q[1:4].sum() - np.pi / 2),
            0.001 * (q[4] - seed[4]),
        ]

    lo, hi = arm.lo[:5].copy(), arm.hi[:5].copy()
    if arm.left:
        for index in (2, 4):
            lo[index], hi[index] = seed[index] - 1.0e-10, seed[index] + 1.0e-10
    best = least_squares(objective, seed[:5], bounds=(lo, hi), max_nfev=180)
    q = np.r_[best.x, seed[5]]
    if np.linalg.norm(grip_point(arm, q, depth) - xyz) > 0.0015:
        raise ValueError("当前底座位置无法到达抓取或放置点，请调整位置。")
    return q


def run_world(bodies, path):
    data = json.dumps(dict(bodies=bodies, path=path), allow_nan=False).encode()
    answer = subprocess.run(
        [str(worker())],
        input=data,
        capture_output=True,
        timeout=100,
        creationflags=getattr(subprocess, "CREATE_NO_WINDOW", 0),
    )
    if answer.returncode:
        raise ValueError("Nexus3D: " + answer.stderr.decode(errors="replace")[-240:])
    frames = json.loads(answer.stdout)
    if len(frames) != 10 * (len(path) - 1):
        raise ValueError("Nexus3D 返回了不完整的轨迹")
    return frames


def simulate(
    folder,
    boxes,
    start,
    goals,
    verbose=False,
    *,
    dual=False,
    bin_steps=None,
    rod=False,
    single=False,
    side="right",
    mobile=True,
    goal_z=None,
    heading=0.0,
    pressure=0.00052,
    planned=None,
    fixed_floor=False,
    trace=None,
):
    n = 1 if single or rod else 2
    is_bin = bin_steps is not None or rod
    if fixed_floor:
        if n != 2 or is_bin or dual or side != "right" or not mobile or planned is not None:
            raise ValueError("双块定点抓放需要 Nano 移动底盘与右臂")
        heading = np.pi / 2
        goals = np.asarray(goals, float)
        if goals.shape != (2, 2) or not np.isfinite(goals).all():
            raise ValueError("需要白块和黑块各自的有限地面坐标")
    stack = n == 2 and not is_bin and not fixed_floor and len(boxes) == 9
    lift = not len(goals)
    arms = [make_arm(folder, s) for s in (["left", "right"] if dual else [side])]
    yaw = -np.pi / 2 if dual else heading
    R = rot(yaw)
    base = np.array(start, dtype=float)
    bodies = [shape("floor", "fixed", [0.0, 0.0, FLOOR_Z - 0.05], [12.0, 12.0, 0.1])]
    for i, b in enumerate(boxes):
        geo = "cylinder" if rod and not i else "ball" if bin_steps and not i else "box"
        bodies.append(
            shape(
                b.name,
                "free" if i < n else "fixed",
                b.center,
                b.size,
                b.friction,
                b.mass if i < n else 1.0,
                b.yaw,
                geo,
                b.color,
            )
        )
    widths = []
    dirs = []
    depths = []
    rolls = []
    pads = []
    poses = []
    gaps = []
    for j, arm in enumerate(arms):
        obj = boxes[j]
        depth = 0.124 if rod else 0.108
        depths.append(depth)
        roll = 1.86 if rod else 0.29
        rolls.append(roll)
        poses.append(posture(arm, 0.5, -0.28, roll) if mobile else parked(arm))
        along_y = rod or (not dual and obj.size[1] < obj.size[0])
        # The floor planner keeps the pads world-aligned as both free blocks rotate.
        axis = rot(0.0 if fixed_floor else obj.yaw)[:, int(along_y)]
        dirs.append(np.r_[axis, 0.0])
        widths.append(int(along_y))
        gaps.append(0.074)
        tip_h = 0.007 if rod else min(0.022, obj.size[2] * 0.76)
        pads.append([0.008, 0.025, tip_h])

    def tcp(j, q):
        x = grip_point(arms[j], q, depths[j])
        return np.r_[base + R @ x[:2], x[2]]

    def positions():
        coords = [[*base, FLOOR_Z + 0.1065]]
        for j, q in enumerate(poses):
            for sign in (-1, 1):
                coords.append((tcp(j, q) + dirs[j] * sign * (gaps[j] + 0.008) / 2).tolist())
        return coords

    initial = positions()
    path = [initial]
    bodies.append(shape("measured_chassis", "servo", path[0][0], [0.38, 0.38, 0.211], yaw=yaw))
    for j, arm in enumerate(arms):
        for k in range(2):
            bodies.append(
                shape(
                    arm.side + str(k),
                    "servo",
                    path[0][1 + j * 2 + k],
                    pads[j],
                    1.55,
                    yaw=math.atan2(*dirs[j][:2][::-1]),
                )
            )
    commands = []
    distance = 0.0
    segment = 0

    def move(k, phase, sec=0.32, end=None, q=None, gap=None, lock=None):
        nonlocal base, distance, segment
        j = k if dual else 0
        b0 = base.copy()
        q0 = poses[j].copy()
        g0 = gaps[j]
        end = b0 if end is None else np.asarray(end)
        q = q0 if q is None else np.array(q)
        gap = g0 if gap is None else gap
        arm = arms[j]
        if planned is not None:
            key = {"dock": "approach", "carry": "transfer", "open": "release"}.get(phase, phase)
            if key in planned:
                q, sec = planned[key]
                q = np.asarray(q)
                gap = float(np.interp(q[5], [-0.28, close[k][0]], [0.074, close[k][1]]))
        if not (np.isfinite(q).all() and np.all(q >= arm.lo) and np.all(q <= arm.hi)):
            raise ValueError("关节角超限")
        sec = max(sec, 1.51 * np.linalg.norm(end - b0) / 0.34, 1.51 * np.max(abs(q - q0) / arm.speed))
        count = math.ceil(sec * 50)
        for i in range(1, count + 1):
            u = i / count
            s = u * u * (3 - 2 * u)
            poses[j] = q0 + (q - q0) * s
            gaps[j] = g0 + (gap - g0) * s
            prev = base.copy()
            base = b0 + (end - b0) * s
            if lock is not None:
                base = np.asarray(lock) - R @ grip_point(arm, poses[j], depths[j])[:2]
            distance += float(np.linalg.norm(base - prev))
            path.append(positions())
            commands.append(
                (
                    k,
                    j,
                    segment,
                    phase,
                    base.tolist(),
                    np.concatenate(poses).tolist(),
                    [tcp(h, qq).tolist() for h, qq in enumerate(poses)],
                    list(gaps),
                )
            )
        segment += 1

    initial_cmd = (
        None,
        None,
        None,
        None,
        base.tolist(),
        np.concatenate(poses).tolist(),
        [tcp(h, qq).tolist() for h, qq in enumerate(poses)],
        list(gaps),
    )
    close = []
    high = []
    for k in range(n):
        width = boxes[k].size[widths[k if dual else 0]]
        if width >= 0.073 or width < 0.008:
            raise ValueError("物品宽度超出模拟夹爪开度")
        close.append((min(0.876, 0.90 - 9.0 * width), width - pressure))

    def pick(k):
        j = k if dual else 0
        arm = arms[j]
        obj = boxes[k]
        xy = obj.center[:2]
        z = obj.center[2]
        clearance = min(0.285, max(0.15, z + 0.065))
        j6, g = close[k]
        if mobile:
            top = pose_z(arm, clearance, -0.28, depths[j], rolls[j])
            low = pose_z(arm, z, -0.28, depths[j], rolls[j])
            point = xy - R @ grip_point(arm, top, depths[j])[:2]
            if dual:
                lane = point[1] if not k else max(0.33, boxes[0].center[1] + 0.13)
                move(k, "dock", end=[base[0], lane])
                move(k, "dock", end=[point[0], lane])
            elif not k and point[1] - base[1] > 0.2:
                move(k, "dock", end=[min(point[0] - 0.46, base[0] + 0.45), point[1]])
            move(k, "dock", end=point, q=top)
        else:
            seed = (
                np.array([1.4, 1.25, 1.627184, -1.23, 0.038359, -0.28])
                if arm.left
                else np.array([0.48, 1.5, -1.1, 1.1, 0.29, -0.28])
            )
            low = at(arm, obj.center, seed, depths[j])
            top = at(arm, np.r_[xy, z + 0.045], low, depths[j])
            move(k, "dock", q=top)
        move(k, "stop")
        move(k, "descend", 1.0, q=low, lock=xy if mobile else None)
        move(k, "close", 0.72, q=np.r_[low[:5], j6], gap=g)
        up = np.r_[top[:5], j6]
        high.append(up)
        move(k, "lift", 1.0, q=up, lock=xy if mobile else None)
        move(k, "hold", 1.0 if lift else 0.64)

    def drop(k):
        j = k if dual else 0
        arm = arms[j]
        xy = goals[k]
        j6, g = close[k]
        z = (
            goal_z
            if single
            else FLOOR_Z
            + boxes[k].size[2] / 2
            + ((boxes[8].size[2] + (boxes[0].size[2] if k else 0)) if stack else 0.0)
        )
        if is_bin:
            rim = next(b for b in boxes if b.name == "bin_x1")
            z = rim.center[2] + rim.size[2] / 2 + boxes[k].size[2] / 2 + 0.005
        if mobile:
            up = high[k]
            end = xy - R @ grip_point(arm, up, depths[j])[:2]
            land = pose_z(arm, z + 0.001, j6, depths[j], rolls[j])
            if stack or dual or is_bin:
                move(k, "raise_clear", 0.35)
            if dual:
                move(k, "carry", end=[base[0], -0.98])
                move(k, "carry", end=[end[0], -0.98])
            elif n == 2:
                move(k, "carry", end=[-0.32, 0.42] if k == 0 else [-0.32, 0.14])
            move(k, "carry", end=end)
        else:
            land = at(arm, np.r_[xy, z + 0.001], high[k], depths[j])
            up = at(arm, np.r_[xy, z + 0.045], land, depths[j])
            move(k, "raise_clear", 0.32)
            move(k, "carry", 0.8, q=up)
        move(k, "lower", 1.0, q=land, lock=xy if mobile else None)
        move(k, "open", 0.66, q=np.r_[land[:5], -0.28], gap=0.074)
        move(k, "retreat", 1.0, q=np.r_[up[:5], -0.28], lock=xy if mobile else None)
        move(k, "settle", 1.05)

    if mobile and not fixed_floor and base[0] < -1.45:
        move(0, "entry", end=[-1.25, base[1]])
    if fixed_floor:
        from floor_path import run_floor_pair

        frames, floor_result = run_floor_pair(
            arms[0], boxes, goals, R, close, move, commands, lambda: run_world(bodies, path),
            lambda: base, bodies, STEP,
        )
    elif dual:
        pick(0)
        pick(1)
        drop(0)
        drop(1)
    else:
        for k in range(n):
            if k:
                move(k, "transit", end=[-0.32, 0.11])
                if stack:
                    move(k, "reset", q=posture(arms[0], 0.5, -0.28, rolls[0]))
            pick(k)
            if not lift:
                drop(k)
    if not mobile:
        # The stationary fixture is defined relative to the arm mount. The full
        # wheeled base footprint is used only for mobile tasks.
        bodies.pop(len(boxes) + 1)
        path = [p[1:] for p in path]
    if not fixed_floor:
        frames = run_world(bodies, path)
    rows = []
    errors = set()
    held = set()
    placed = set()
    stats = [
        dict(
            name=(
                "黑色圆柱"
                if rod
                else "白色纸团"
                if bin_steps and not i
                else boxes[i].name
                if single
                else ["白色方块", "黑块"][i]
            ),
            arm=arms[i if dual else 0].side,
            lift_m=0.0,
            lost_steps=0,
            stable_steps=0,
            goal_xy_m=None if lift else goals[i].tolist(),
        )
        for i in range(n)
    ]
    overlap = best_overlap = 0
    release = "bin_floor" if is_bin else "platform" if stack else "floor"
    last = None
    # Check prescribed chassis against fixed obstacles too. Kinematic vs fixed
    # contacts are not solved by the impulse solver.
    for idx, (k, j, seg, phase, xy, q, tips, aperture) in enumerate(commands):
        for b in boxes[n:]:
            if not mobile or b.center[2] - b.size[2] / 2 > FLOOR_Z + 0.212:
                continue
            axes = np.vstack([R.T, rot(b.yaw).T])
            if np.all(
                abs(axes @ (b.center[:2] - xy))
                < abs(axes @ R) @ np.array([0.19, 0.19]) + abs(axes @ rot(b.yaw)) @ (b.size[:2] / 2) - 1e-6
            ):
                errors.add(b.name + "/measured_chassis")
    start_heights = [box.center[2] for box in boxes[:n]]
    if fixed_floor:
        attempt_starts = {record["start_step"]: record for record in floor_result["attempts"]}
    for i, frame in enumerate(frames):
        k, j, seg, phase, xy, q, tips, aperture = commands[i // 10]
        if fixed_floor and i in attempt_starts:
            # Keep all attempts in evidence, but score a recovery from its observed pose.
            held.discard(k)
            placed.discard(k)
            stats[k].update(lost_steps=0, lift_m=0.0, stable_steps=0)
            start_heights[k] = attempt_starts[i]["from_m"][2]
        pair = {tuple(sorted(c)) for c in frame["contacts"]}
        pts = frame["objects"]
        placed_now = []
        fingers = []
        sup = []
        supported_at_goal = []
        if phase == "hold":
            held.add(k)
        if phase == "lower":
            held.discard(k)
        if phase == "settle":
            placed.add(k)
        for h, pt in enumerate(pts):
            hand = arms[h if dual else 0].side
            hit = {bodies[b if a == h + 1 else a]["name"] for a, b in pair if h + 1 in (a, b)}
            fingers.append(len(hit & {hand + "0", hand + "1"}))
            if "measured_chassis" in hit:
                errors.add(boxes[h].name + "/measured_chassis")
            if any(x.startswith("wall") for x in hit):
                errors.add("wall/" + boxes[h].name)
            support = hit - {hand + "0", hand + "1"}
            if stack and not h:
                support.discard(boxes[1].name)
            sup.append(bool(support))
            raised = fingers[h] == 2 and not sup[h]
            if raised:
                stats[h]["lift_m"] = max(stats[h]["lift_m"], float(pt[2] - start_heights[h]))
            if h in placed and phase != "settle" and stack and h == 0 and "platform" not in hit:
                errors.add("white_lost_support")
            if h in held and not raised:
                stats[h]["lost_steps"] += 1
            supported_at_goal.append(
                bool(stack and (boxes[0].name if h else "platform") in hit and not fingers[h])
            )
            if lift:
                steady = raised and pt[2] - boxes[h].center[2] > 0.025
            else:
                surface = boxes[0].name if stack and h else release
                error_xy = math.dist(pt[:2], goals[h])
                steady = bool(
                    not fingers[h]
                    and (surface in hit if not single else "table" in hit)
                    and (error_xy <= 0.030 if fixed_floor else error_xy < 0.020)
                    and frame["speed"][h][0] < 0.02
                    and frame["speed"][h][1] * (boxes[0].size[1] / 2 if rod else 0.02) < 0.016
                )
                if rod and i >= 249:
                    steady = steady and math.dist(pt[:3], frames[i - 249]["objects"][0][:3]) < 0.001
                if stack and h:
                    steady = steady and math.dist(pt[:2], pts[0][:2]) < 0.010
                if single:
                    steady = steady and abs(pt[2] - goal_z) < 0.003 and math.dist(pt[:2], goals[h]) < 0.011
            placed_now.append(bool(steady))
            if (h in placed and h == k and phase == "settle") or lift and phase == "hold":
                stats[h]["stable_steps"] = stats[h]["stable_steps"] + 1 if steady else 0
        overlap = overlap + 1 if dual and fingers == [2, 2] and not any(sup) else 0
        best_overlap = max(overlap, best_overlap)
        if verbose and (last != phase or i == len(frames) - 1):
            print(
                phase,
                xy,
                np.round(np.array(pts)[:, :3], 4).tolist(),
                fingers,
                [s["lost_steps"] for s in stats],
                flush=True,
            )
        last = phase
        if trace is not None:
            # The servo path interpolates each 50 Hz command over ten 2 ms ticks.
            previous = commands[i // 10 - 1] if i >= 10 else initial_cmd
            u = (i % 10 + 1) / 10
            interpolated = (1 - u) * np.asarray(previous[5]) + u * np.asarray(q)
            trace.write(json.dumps(dict(physics_step=i + 1, target_joint=NAMES[1], joints=NAMES,
                                        positions_rad=interpolated.tolist(), commanded=q),
                                   allow_nan=False) + "\n")
        if i % 10 == 0:
            # Record the kinematic interpolation at this physics tick (2 ms).
            prev_cmd = commands[i // 10 - 1] if i else initial_cmd

            def lerp(old, new):
                return (0.9 * np.asarray(old) + 0.1 * np.asarray(new)).tolist()

            xy, q, tips, aperture = [lerp(a, b) for a, b in zip(prev_cmd[4:], (xy, q, tips, aperture))]
            rows.append(
                dict(
                    t=round((i + 1) * STEP, 4),
                    segment=seg,
                    phase=phase,
                    target=k,
                    arm=arms[j].side,
                    base_xy_m=xy,
                    yaw_rad=yaw,
                    q=q,
                    action=q,
                    tcp_m=tips if dual else tips[0],
                    objects=pts,
                    finger_contacts=fingers if dual else fingers[k],
                    supported=sup if dual else sup[k],
                    placed=placed_now,
                    white_on_platform=supported_at_goal[0],
                    black_on_white=supported_at_goal[-1],
                    gap_m=aperture,
                    cube_m=pts[k][:3],
                    cube_quat_wxyz=pts[k][3:],
                    table_contact=placed_now[k],
                )
            )
    for k, st in enumerate(stats):
        pt = pts[k]
        extent = abs(Rotation.from_quat(np.roll(pt[3:], -1)).as_matrix()) @ (boxes[k].size / 2)
        if rod:
            axis = Rotation.from_quat(np.roll(pt[3:], -1)).as_matrix()[:, 0]
            extent = (
                abs(axis) * boxes[0].size[0] / 2
                + np.sqrt(np.maximum(0.0, 1 - axis**2)) * boxes[0].size[1] / 2
            )
        if bin_steps and k == 0:
            extent = boxes[0].size / 2
        st.update(
            final_xy_m=pt[:2],
            error_m=0.0 if lift else math.dist(pt[:2], goals[k]),
            bottom_m=float(pt[2] - extent[2] - FLOOR_Z),
        )
        if is_bin:
            panel = next(b for b in boxes if b.name == "bin_floor")
            rim = next(b for b in boxes if b.name == "bin_x1")
            tol = rim.size[0]
            st["inside"] = bool(
                np.all(abs(np.array(pt[:2]) - panel.center[:2]) + extent[:2] < panel.size[:2] / 2 - tol)
                and pt[2] + extent[2] < rim.center[2] + rim.size[2] / 2
                and st["bottom_m"] >= tol - 0.002
            )
        st["passed"] = bool(
            st.get("inside", True)
            and st["lift_m"] > 0.025
            and not st["lost_steps"]
            and st["stable_steps"] >= (500 if lift or fixed_floor else 250)
        )
    ok = not errors and all(s["passed"] for s in stats) and (not dual or best_overlap >= 250)
    result = dict(
        engine=ENGINE,
        solver="nexus3d::NexusState / Rapier PhysicsWorld",
        step_s=STEP,
        kinematics="URDF joint targets, prescribed XY base and parallel contact pads; free dynamic objects",
        simulation_only=True,
        execution_authorized=False,
        placements=stats,
        unexpected_contacts=sorted(errors),
        task_success=ok,
        route_length_m=distance,
        steps=len(frames),
        dual_hold_s=best_overlap * STEP,
        placement="stack"
        if stack
        else "bin"
        if is_bin
        else "hold"
        if lift
        else "side_by_side"
        if n == 2
        else "table",
    )
    if n == 2:
        result.update(center_distance_m=math.dist(pts[0][:2], pts[1][:2]))
    if fixed_floor:
        result.update(floor_result, placement="two_fixed_floor_targets")
        result["task_success"] = ok and "error" not in floor_result
        if not result["task_success"] and "error" not in result:
            result["error"] = "实际接触或放稳检查未通过，请查看物块状态及接触记录。"
    if stack:
        result.update(
            stack_offset_m=result["center_distance_m"],
            stack_stable_s=stats[1]["stable_steps"] * STEP,
            support_chain=["放置台", "白色方块", "黑块"],
        )
    if verbose:
        print(result)
    return result, rows


def cylinder_scene(doc):
    scene = doc["scene"]
    refs = {(a["id"], a["revision"]): a for a in doc["assets"]}
    fixed = []
    parts = {}
    for obj in scene["instances"]:
        asset = refs[obj["asset"]["id"], obj["asset"]["revision"]]
        (col,) = asset["geometry"]["colliders"]
        pos = np.array(obj["position_m"], float) + col["center_m"] + [0, 0, FLOOR_Z]
        dims = np.array(col["size_m"])
        if obj["yaw_deg"] or not np.isfinite(pos).all():
            raise ValueError("请保持圆柱和盒子沿 X 轴水平放置")
        if obj["id"] in ("object-nano-rod120", "object-nano-case160"):
            if obj["position_m"][2] != 0:
                raise ValueError("请将圆柱和开口盒放在地面")
            parts[obj["id"]] = (asset, pos, dims)
        elif "墙" in obj["name"]:
            fixed.append(Box("wall" + str(len(fixed)), pos, dims, 0.0, [0.54, 0.61, 0.65], 0.65))
        else:
            raise ValueError("圆柱入盒房间有额外物品，请先移除")
    rod, pick, size = parts["object-nano-rod120"]
    case, center, dims = parts["object-nano-case160"]
    if not (
        np.allclose(dims, [0.16, 0.09, 0.05])
        and np.allclose(size, [0.12, 0.01, 0.01])
        and rod["physics"]["graspable"]["value"]
        and rod["physics"]["movable"]["value"]
        and not case["physics"]["movable"]["value"]
        and len(fixed) == 5
        and case.get("mesh")
        and rod.get("mesh")
    ):
        raise ValueError("圆柱或盒子模型与入盒任务不匹配")
    t = 0.003
    w, d, h = dims
    tube = Box("rod", pick, size, 0.0, [0.075, 0.095, 0.14], rod["physics"]["friction"]["value"])
    tube.mass = rod["physics"]["mass_kg"]["value"]

    def panel(name, dx, dy, z, sz):
        fixed.append(
            Box(name, np.r_[center[:2] + [dx, dy], FLOOR_Z + z], np.array(sz), 0.0, [0.19, 0.24, 0.33], 0.7)
        )

    panel("bin_floor", 0, 0, t / 2, [w, d, t])
    for sign in (-1, 1):
        panel("bin_x" + str(sign), sign * (w - t) / 2, 0, (h + t) / 2, [t, d, h - t])
        panel("bin_y" + str(sign), 0, sign * (d - t) / 2, (h + t) / 2, [w - 2 * t, t, h - t])
    start = scene["registration"]["robot_xy_yaw"]
    if start[2] != 0:
        raise ValueError("圆柱任务起点需要朝向房间正 X")
    return [tube] + fixed, np.array(start[:2]), [center[:2]]


def run_one(args, doc, save, *, fixed=False):
    from nano_grasp_scene import GraspScene

    out = args.out
    arm = getattr(args, "arm", None) or "right"
    mobile = not fixed and not args.stationary
    scene = doc.get("scene", {})
    rod = scene.get("id") == "scene-nano-rod120-case160"
    binding = {}
    if rod:
        name = next(x["name"] for x in scene["instances"] if x["id"] == "object-nano-rod120")
        if (
            not mobile
            or arm != "right"
            or doc.get("target_objects", [name]) != [name]
            or doc.get("pickup", "object-nano-rod120") != "object-nano-rod120"
        ):
            raise ValueError("请用右臂移动模式选择黑色圆柱，目标为开口盒。")
        boxes, start, goals = cylinder_scene(doc)
        mode = "cylinder_into_box"
        result, rows = simulate(args.model_dir, boxes, start, goals, rod=True)
    else:
        start = np.zeros(2)
        goal_z = None
        heading = 0.0
        if args.scene:
            original = GraspScene(args.scene)
            binding = original.binding()
            cube = Box(
                "cube",
                original.pick.copy(),
                original.size,
                original.cube_yaw,
                original.color,
                original.friction,
            )
            cube.mass = original.mass
            boxes = [cube, *original.fixed]
            goals = [] if original.lift_only else [original.place[:2].copy()]
            if goals:
                goal_z = original.place[2]
            if mobile and goals:
                raise ValueError("移动夹起保持任务请只选择物品，清空放置面。")
            if mobile:
                reg = (scene.get("registration") or {}).get("robot_xy_yaw", [0, 0, 0])
                start = np.array(reg[:2])
                heading = math.radians(reg[2])
                for b in boxes:
                    b.center[:2] = start + rot(heading) @ b.center[:2]
                    b.yaw += heading
                goals = [start + rot(heading) @ g for g in goals]
                bounds = np.array(scene["room_m"]) / 2
                if any(np.any(abs(p) > bounds + 1e-6) for p in [start, cube.center[:2], *goals]):
                    raise ValueError("请将起点和物品放在房间内")
        else:
            cube = Box("cube", np.array([0.30, -0.34, 0.25]), np.full(3, 0.04), 0, [0.1, 0.3, 0.9], 0.8)
            cube.mass = 0.035
            boxes = [
                cube,
                Box(
                    "table",
                    np.array([0.275, -0.35, 0.222]),
                    np.array([0.162, 0.17, 0.016]),
                    0,
                    [0.66, 0.5, 0.35],
                    0.6,
                ),
            ]
            goals = [np.array([0.25, -0.35])]
            goal_z = 0.25
        mode = "transfer" if goals else "lift_hold"
        result, rows = simulate(
            args.model_dir,
            boxes,
            start,
            goals,
            single=True,
            side=arm,
            mobile=mobile,
            heading=heading,
            goal_z=goal_z,
            planned=getattr(args, "planned", None),
        )
    digest = hashlib.sha256(args.scene.read_bytes()).hexdigest() if args.scene else None
    names = [s.replace("right", arm) for s in NAMES]
    mission = dict(
        input_sha256=digest,
        start_xy_m=start.tolist(),
        joint_names=names,
        kinematics=result["kinematics"],
        step_s=STEP,
        targets=[boxes[0].name],
        goals_xy_m=[g.tolist() for g in goals],
    )
    if rod:
        result["task_name"] = "圆柱入盒 · Nexus3D"
        result.update(
            final_lift_m=result["placements"][0]["lift_m"],
            final_hold_s=sum(0.02 for r in rows if r["phase"] == "hold" and r["finger_contacts"] == 2),
        )
    else:
        if not args.scene:
            binding = dict(
                frame="base_link",
                cube_center_m=cube.center.tolist(),
                cube_edge_m=0.04,
                goal_center_m=[0.25, -0.35, 0.25],
            )
        stat = result["placements"][0]
        checks = dict(
            within_joint_limits=True,
            collision_free=not result["unexpected_contacts"],
            lifted_with_both_fingers=stat["lift_m"] > 0.025,
            no_slip=stat["lost_steps"] == 0,
        )
        if goals:
            checks.update(
                detached_on_table=bool(rows[-1]["table_contact"]),
                in_goal=stat["error_m"] < 0.012,
                settled=stat["stable_steps"] >= 250,
            )
        else:
            checks.update(held_until_end=stat["stable_steps"] >= 500)
        result.update(
            frame="base_link",
            checks=checks,
            contact_pairs=result["unexpected_contacts"],
            unexpected_contacts=len(result["unexpected_contacts"]),
            placement_error_m=stat["error_m"],
            max_continuous_hold_s=sum(
                0.02 for r in rows if r["phase"] == "hold" and r["finger_contacts"] == 2
            ),
            final_hold_s=stat["stable_steps"] * STEP if not goals else 0.0,
            final_lift_m=rows[-1]["cube_m"][2] - cube.center[2],
            final_cube_m=rows[-1]["cube_m"],
        )
        if not fixed:
            yaw = rows[0]["yaw_rad"]
            reg = (scene.get("registration") or {}).get("robot_xy_yaw", [0, 0, 0])
            mission.update(
                room_m=scene["room_m"],
                start_studio_xy_yaw_deg=reg,
                dock_studio_xy_yaw_deg=reg,
                target_studio_xy_m=cube.center[:2].tolist()
                if mobile
                else (rot(math.radians(reg[2])) @ cube.center[:2] + reg[:2]).tolist(),
                route_length_m=result["route_length_m"],
            )
        if not fixed and mobile:
            start = np.array(next(r["base_xy_m"] for r in rows if r["phase"] == "stop"))
            mission["dock_studio_xy_yaw_deg"] = [*start, reg[2]]
            binding["box_center_m"] = np.r_[rot(-yaw) @ (cube.center[:2] - start), cube.center[2]].tolist()
            # Base pose varies during the grasp. Keep the full trajectory in
            # room coordinates; the packaged reference is in the approach frame.
            for row in rows:
                row["tcp_room_m"] = row["tcp_m"]
                for key in ("cube_m", "tcp_m"):
                    row[key] = np.r_[rot(-yaw) @ (np.array(row[key][:2]) - start), row[key][2]].tolist()
            result["final_cube_m"] = rows[-1]["cube_m"]
        from itertools import groupby

        stages = []
        for phase, group in groupby(rows, key=lambda r: r["phase"]):
            part = list(group)
            if phase in ("entry", "stop", "raise_clear") or (phase == "hold" and goals):
                continue
            key = {"dock": "approach", "carry": "transfer", "open": "release"}.get(phase, phase)
            stages.append(
                dict(phase=key, simulation_reference_q_rad=part[-1]["action"], duration_s=0.02 * len(part))
            )
        save(
            out / "task.json",
            dict(
                arm=arm,
                stages=stages,
                joint_order=names,
                frame="base_link",
                simulation_fixture=binding,
                schema="nano.scene-box-lift-hold.v1" if not goals else "nano.scene-transfer.v1",
                simulation_only=True,
            ),
        )
    save(out / "mission.json", mission)
    if not fixed:
        save(out / "observations.json", rows)
    save(out / "navigation.json", [dict(t=r["t"], pose=[*r["base_xy_m"], r["yaw_rad"]]) for r in rows])
    if args.no_video:
        save(out / "trajectory.json", [dict(t=r["t"], measured_rad=r["q"][1]) for r in rows])
    frames = 0
    if not args.no_video:
        from nexus_replay import render

        frames = render(out, args.model_dir, boxes, rows)
    stat = result["placements"][0]
    kind = (
        f"nano-{arm}-scene-transfer"
        if fixed
        else "nano-room-mobile-pick"
        if mobile
        else "nano-room-stationary-pick"
    )
    result.update(
        kind=kind,
        robot="Nano",
        arm=arm,
        task_mode=mode,
        binding=binding,
        source_scene=scene.get("id"),
        revision=scene.get("revision"),
        source_sha256=digest,
        graph_joint=names[1],
        video_trace=bool(frames),
        video_frames=frames,
        video_fps=20,
        frames=len(rows),
        replay_model="nano-urdf-visual",
        lift_m=stat["lift_m"],
        hold_s=sum(0.02 for r in rows if r["phase"] == "hold" and r["finger_contacts"] == 2),
        final_error_m=stat["error_m"],
        inside=stat.get("inside"),
    )
    if fixed and not args.scene:
        result["kind"] = "nano-right-fixed-transfer"
    save(out / "result.json", result)
    if not rod:
        phases = dict(
            dock="approach",
            stop="approach",
            entry="approach",
            hold="hold" if not goals else "lift",
            raise_clear="lift",
            carry="transfer",
            open="release",
        )
        samples = [dict(r, phase=phases.get(r["phase"], r["phase"])) for r in rows]
        trace = out if fixed else out / "grasp"
        trace.mkdir(exist_ok=True)
        save(trace / "observations.json", samples)
        if fixed and result["task_success"]:
            import zipfile

            with zipfile.ZipFile(out / "handoff.zip", "x", compression=zipfile.ZIP_DEFLATED) as z:
                for name in ["result.json", "mission.json", "task.json", "observations.json"]:
                    z.write(out / name, name)
                if args.scene:
                    z.write(args.scene, "scene-task.json")
    return result["task_success"]
