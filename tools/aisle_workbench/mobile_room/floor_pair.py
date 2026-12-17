"""Studio worker for sequential, world-frame Nano floor placement (simulation only)."""
import argparse
from copy import deepcopy
import hashlib
import json
import math
from pathlib import Path
import sys
import traceback

sys.path.insert(1, str(Path(__file__).resolve().parents[1]))


def write(path, value):
    # A polling Studio must never read a half-written verdict or trajectory.
    tmp = path.with_suffix(".tmp")
    tmp.write_text(json.dumps(value, ensure_ascii=False, allow_nan=False,
                              default=lambda obj: obj.tolist()), encoding="utf8")
    tmp.replace(path)


def load_input(path, digest):
    data = path.read_bytes()
    if hashlib.sha256(data).hexdigest() != digest:
        raise ValueError(f"{path.name} 已更改，请重新生成控制器。")
    return data, json.loads(data)


def _same_json(left, right):
    # A serde_json round trip can change the last bit of a measured float.
    if type(left) in (int, float) and type(right) in (int, float):
        return math.isclose(left, right, rel_tol=0, abs_tol=1e-12)
    if type(left) is not type(right):
        return False
    if isinstance(left, dict):
        return left.keys() == right.keys() and all(_same_json(left[k], right[k]) for k in left)
    if isinstance(left, list):
        return len(left) == len(right) and all(_same_json(a, b) for a, b in zip(left, right))
    return left == right


def _sampled_layout(doc, boxes, path):
    """Validate a batch overlay against the pinned task before simulating it."""
    import numpy as np
    from floor_path import LABELS, half_extent
    from navigation import rot

    raw = path.read_bytes()
    sample = json.loads(raw)
    scene = deepcopy(doc["scene"])
    seed = sample["seed"]
    if type(seed) is not int or not 0 <= seed < 2**64:
        raise ValueError("无效的批次随机种子。")
    if sample["materials"] != {} or not _same_json(sample["assets"], doc["assets"]):
        raise ValueError("双块实验不允许更改材质或资产。")
    poses = {}
    for item, trial in zip(scene["instances"], sample["scene"]["instances"]):
        name = item["name"]
        if name not in LABELS:
            continue
        pos, yaw = trial["position_m"], trial["yaw_deg"]
        if (not isinstance(pos, list) or len(pos) != 3 or
                not all(type(n) in (int, float) and math.isfinite(n) for n in [*pos, yaw]) or
                math.dist(pos[:2], item["position_m"][:2]) > .05 + 1e-9 or abs(yaw) > 15 + 1e-9):
            raise ValueError(f"{name} 的水平偏移不得超过 5 cm，朝向变化不得超过 15°。")
        box = boxes[LABELS.index(name)]
        offset = box.center[:2] - item["position_m"][:2]
        box.yaw = math.radians(yaw)
        box.center[:2] = pos[:2] + rot(box.yaw) @ offset
        item["position_m"][:2] = pos[:2]
        item["yaw_deg"] = yaw
        poses[name] = dict(position_m=pos, yaw_deg=yaw)
    if not _same_json(scene, sample["scene"]):
        raise ValueError("双块实验只能改变白块、黑块的水平位置与朝向。")
    white, black, stand = boxes[:3]
    if np.any(abs(black.center[:2] - stand.center[:2]) + half_extent(black) > stand.size[:2] / 2 + 1e-9):
        raise ValueError("黑块旋转后的底面必须完全落在箱顶。")
    for other in boxes[2:]:
        if np.all(abs(white.center[:2] - other.center[:2]) < half_extent(white) + half_extent(other)):
            raise ValueError("白块的初始位置与场景物体重叠。")
    return dict(seed=seed, sampled_layout_sha256=hashlib.sha256(raw).hexdigest(), initial_poses=poses)


def run(args):
    import numpy as np
    from floor_path import LABELS, MAX_ATTEMPTS, TOLERANCE, half_extent
    from nexus_grasp import NAMES, STEP, simulate
    from room_transfer import layout

    out = args.out
    raw, plan = load_input(args.controller, args.digest)
    digest = plan["bound_task_sha256"]
    scene_bytes, doc = load_input(args.scene, digest)
    if (doc["robot"] != "Nano" or plan["robot"] != "Nano" or
            plan["kind"] not in ("table-transfer", "floor-pair-transfer")):
        raise ValueError("控制器与 Nano 双块地面任务不匹配。")
    model_hash = hashlib.sha256((args.model_dir / "adora_nano.urdf").read_bytes()).hexdigest()
    if model_hash != plan["model_hash"]:
        raise ValueError("当前 Nano 模型与控制器不符，请重新生成控制器。")
    goals = np.asarray(json.loads(args.goals), dtype=float)
    if goals.shape != (2, 2) or not np.isfinite(goals).all():
        raise ValueError("两个目标都需要有效的地面坐标。")
    if plan["kind"] == "floor-pair-transfer":
        if tuple(plan["target_objects"]) != LABELS or plan["goals_xy_m"] != goals.tolist():
            raise ValueError("执行目标与准备的控制器不一致。")
    # Use the exact bound geometry. Discard layout's legacy table/stack destinations.
    boxes, start, _ = layout(doc)
    overlay = _sampled_layout(doc, boxes, args.layout) if getattr(args, "layout", None) else {}
    trace = getattr(args, "robot_trace", False)
    for i, goal in enumerate(goals):
        extent = half_extent(boxes[i])
        for wall in boxes[3:8]:
            axis = int(wall.size[0] > wall.size[1])
            side = np.sign(wall.center[axis])
            if side * (goal[axis] - wall.center[axis]) + extent[axis] + wall.size[axis] / 2 > 0:
                raise ValueError(f"{LABELS[i]} 的目标超出房间可放置范围。")
        for item in boxes[2:]:
            if np.all(abs(goal - item.center[:2]) < extent + item.size[:2] / 2):
                raise ValueError(f"{LABELS[i]} 指定的地面落点已被场景物体占用。")
    if np.all(abs(goals[0] - goals[1]) < half_extent(boxes[0]) + half_extent(boxes[1])):
        raise ValueError("两个物块的目标范围重叠，请修改落点。")

    (out / "scene-task.json").write_bytes(scene_bytes)
    (out / "controller.json").write_bytes(raw)
    mission = dict(input_sha256=digest, start_xy_m=start, start_yaw_rad=np.pi / 2,
                   origin="Studio room centre, +X inward, +Y left",
                   targets=LABELS, goals_xy_m=goals, joint_names=NAMES, step_s=STEP,
                   position_tolerance_m=TOLERANCE, minimum_settle_s=1.0,
                   max_attempts_per_object=MAX_ATTEMPTS, simulation_only=True, **overlay)
    write(out / "mission.json", mission)
    write(out / "source.json", dict(adapter="mobile_room.floor_pair", controller_sha256=args.digest,
                                    bound_task_sha256=digest, robot="Nano", simulation_only=True,
                                    solver="Nexus3D contact simulation", prescribed_base=True))

    def progress(phase, target=0, tick=0, limit=0, picked=0, placed=0, frames=0, contacts=0):
        state = dict(kind="table-transfer", task_mode="pair_transfer", backend="nexus-contact",
                     state=phase, phase=phase, color=LABELS[target], step=tick, total_steps=limit,
                     elapsed_sim_s=round(tick * STEP, 5), cubes_total=2, cubes_picked=picked,
                     cubes_placed=placed, video_frames=frames, video_trace=bool(frames),
                     env_objects=len(boxes), env_contacts=contacts)
        try:
            write(out / "progress.json", state)
        except PermissionError:
            pass  # A locked preview on Windows must not interrupt contact evaluation.

    progress("规划停靠点并计算接触")
    if trace:
        tmp = out / "robot-trace.jsonl.tmp"
        with tmp.open("w", encoding="utf8") as stream:
            result, rows = simulate(args.model_dir, boxes, start, goals, fixed_floor=True, trace=stream)
        tmp.replace(out / "robot-trace.jsonl")
    else:
        result, rows = simulate(args.model_dir, boxes, start, goals, fixed_floor=True)
    if not rows:
        raise ValueError("接触求解器未返回轨迹。")
    steps = result["steps"]
    mission["kinematics"] = result["kinematics"]
    write(out / "mission.json", mission)
    write(out / "observations.json", rows)
    write(out / "trajectory.json", [dict(t=r["t"], measured_rad=r["q"][1]) for r in rows])
    placed = sum(int(p["passed"] and all(result["verification"].get(str(i), {"missing": False}).values()))
                 for i, p in enumerate(result["placements"]))
    picked = sum(int(p["lift_m"] > .025) for p in result["placements"])
    count = 0
    if args.fps:
        from nexus_replay import render
        def on_frame(row, n):
            tick = round(row["t"] / STEP)
            completed = sum(int(a["passed"] and a["end_step"] <= tick) for a in result["attempts"])
            holding = row["phase"] in ("hold", "carry", "lower") and row["finger_contacts"] == 2
            progress("回放生成 · " + row["phase"], row["target"], tick, steps,
                     min(2, completed + int(holding)), completed, n)
        count = render(out, args.model_dir, boxes, rows, fps=args.fps, on_frame=on_frame,
                       target_labels=LABELS)
    if overlay or trace:
        video_steps = [round(rows[i * 50 // args.fps]["t"] / STEP) for i in range(count)]
        write(out / "recording.json", dict(
            robot="Nano", robot_type="adora_nano", dt_s=STEP, joints=NAMES,
            robot_trace=trace, positions_source="interpolated right-arm simulation commands",
            video_trace=bool(count), video_frames=count, fps=args.fps, video_steps=video_steps,
            samples=[dict(step=round(row["t"] / STEP)) for row in rows] if trace else [],
        ))
    ok = result["task_success"] and placed == picked == 2 and not result["unexpected_contacts"]
    result.update(kind="nano-room-mobile-pick", task_mode="pair_transfer",
                  task_name="白块和黑块顺序定点抓放 · 接触仿真", task_success=ok, robot="Nano", arm="right",
                  source_scene=doc["scene"]["id"], revision=doc["scene"]["revision"], source_sha256=digest,
                  controller_hash=args.digest, model_hash=model_hash, joint=NAMES[1], graph_joint=NAMES[1],
                  frames=len(rows), video_frames=count, video_trace=bool(count), video_fps=args.fps,
                  requested=LABELS, cubes_total=2, cubes_picked=picked, cubes_placed=placed,
                  elapsed_sim_s=steps * STEP, simulation_only=True, execution_authorized=False, **overlay)
    if not ok:
        result.setdefault("error", "双块抓放未通过抬升、双指接触、落点或稳定性检查。")
    progress("两块已放稳" if ok else result["error"], rows[-1]["target"], steps, steps, picked,
             placed, count, len(result["unexpected_contacts"]))
    write(out / "result.json", result)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    for flag in ("out", "controller", "scene", "model-dir"):
        parser.add_argument("--" + flag, type=Path, required=True)
    parser.add_argument("--digest", required=True)
    parser.add_argument("--goals", required=True)
    parser.add_argument("--fps", type=int, required=True)
    parser.add_argument("--layout", type=Path)
    parser.add_argument("--robot-trace", action="store_true")
    args = parser.parse_args()
    try:
        run(args)
    except Exception as exc:
        traceback.print_exc()
        write(args.out / "error.json", {"message": f"双块地面接触仿真未完成 · {exc}"})
        sys.exit(1)
