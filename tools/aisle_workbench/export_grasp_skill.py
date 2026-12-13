"""Turn verified Nano trials into a portable, read-only Octos reference skill."""
import argparse
import hashlib
from itertools import groupby
import json
import math
import os
from pathlib import Path
import tempfile
import zipfile

from grasp_reference import lookup, number, vector

ROOM = {"nano-room-mobile-pick", "nano-room-stationary-pick"}
TRANSFER = {"nano-right-fixed-transfer", "nano-left-scene-transfer", "nano-right-scene-transfer"}
LIMITS = dict(position_m=0.01, height_m=0.002, size_m=0.001, yaw_rad=math.radians(5))


def read(path):
    return json.loads(path.read_bytes())


def write(path, value):
    path.write_text(json.dumps(value, ensure_ascii=False, allow_nan=False, indent=2), encoding="utf-8")


def require(condition, reason):
    if not condition:
        raise ValueError(reason)


def angles(q):
    require(isinstance(q, list) and len(q) == 6, "Expected six joint values")
    return [number(x) for x in q]


def target_info(trial, result):
    kind = result["kind"]
    require(kind in ROOM | TRANSFER and result["robot"] == "Nano" and result["frame"] == "base_link",
            "Select a Nano grasp trial")
    arm = result.get("arm", "left" if kind.startswith("nano-left") else "right")
    require(arm == ("left" if kind.startswith("nano-left") else "right"), "Arm mismatch")
    hold = result.get("task_mode") == "lift_hold"
    require(kind not in ROOM or hold, "Unsupported room task")
    binding = result.get("binding")
    if kind == "nano-right-fixed-transfer":
        task = read(trial / "task.json")
        require(task["frame"] == "base_link" and task["arm"] == arm, "Fixture mismatch")
        binding = task["simulation_fixture"]
        scene = None
        yaw = 0.0
    else:
        require(binding["frame"] == "base_link", "Invalid binding frame")
        raw = (trial / "scene-task.json").read_bytes()
        digest = hashlib.sha256(raw).hexdigest()
        source_hash = result["source_sha256"] if kind in ROOM else binding["input_sha256"]
        require(digest == source_hash, "Scene hash mismatch")
        scene = json.loads(raw)["scene"]
        obj = next((i for i in scene["instances"] if i["id"] == binding["pickup_instance"]), None)
        require(obj is not None, "Missing pickup object")
        yaw = math.radians(number(obj.get("yaw_deg", 0)))
    if hold:
        size = vector(binding["box_size_m"])
        pick = vector(binding["box_center_m"])
        yaw = number(binding["box_yaw_rad"])
    else:
        size = [number(binding["cube_edge_m"])] * 3
        pick = vector(binding["cube_center_m"])
    require(min(size) > 0, "Invalid object size")
    spec = dict(kind=kind, arm=arm, task="lift_hold" if hold else "pick_place",
                size_m=size, frame="base_link", grasp_frame="base_link")
    target = dict(pick_m=pick, yaw_rad=yaw)
    if not hold:
        target["goal_m"] = vector(binding["goal_center_m"])
    info = dict(run=trial.name, target=target, base_pick_m=pick)
    if scene:
        info.update(scene_id=scene["id"], scene_revision=scene["revision"], scene_sha256=digest)
    if kind in ROOM:
        mission = read(trial / "mission.json")
        require(mission["input_sha256"] == digest, "Navigation scene mismatch")
        dock = vector(mission["dock_studio_xy_yaw_deg"])
        start = vector(mission["start_studio_xy_yaw_deg"])
        heading = math.radians(dock[2])
        xy = mission["target_studio_xy_m"]
        require(len(xy) == 2, "Missing target XY")
        center = [number(xy[0]), number(xy[1]), pick[2] - number(binding["floor_z_m"])]
        projected = [dock[0]+math.cos(heading)*pick[0]-math.sin(heading)*pick[1],
                     dock[1]+math.sin(heading)*pick[0]+math.cos(heading)*pick[1]]
        require(math.dist(center[:2], projected) < 0.001, "Dock and target disagree")
        target.update(pick_m=center, yaw_rad=heading+yaw)
        spec.update(frame="room_center", room_m=mission["room_m"])
        info["navigation"] = dict(start_xy_yaw_deg=start, dock_xy_yaw_deg=dock,
                                  route_length_m=number(mission["route_length_m"]))
    return spec, info


def verified_record(trial, result, info, spec):
    checks = result["checks"]
    hold = spec["task"] == "lift_hold"
    required = {"lifted_with_both_fingers", "within_joint_limits", "collision_free"}
    required.update({"held_until_end"} if hold else {"detached_on_table", "in_goal", "settled"})
    require(result["task_success"] is True and result["unexpected_contacts"] == 0
            and required.issubset(checks) and all(v is True for v in checks.values()),
            "Grasp checks incomplete or failed")
    source = trial / "grasp" if spec["kind"] in ROOM else trial
    samples = read(source / "observations.json")
    require(samples and len(samples) == result["frames"], "Incomplete grasp trajectory")
    require(math.dist(vector(samples[0]["cube_m"]), info["base_pick_m"]) < 0.001 and
            math.dist(vector(samples[-1]["cube_m"]), vector(result["final_cube_m"])) < 0.001,
            "Target and trajectory disagree")
    phases = ["approach", "descend", "close", "lift"]
    phases += ["hold"] if hold else ["transfer", "lower", "release", "retreat", "settle"]
    stages = []
    last_time = -1
    lifted = False
    for phase, group in groupby(samples, key=lambda sample: sample["phase"]):
        for sample in group:
            t = number(sample["t"])
            require(t >= 0 and t > last_time, "Invalid time sequence")
            last_time = t
            q = angles(sample["q"])
            action = angles(sample["action"])
            cube = vector(sample["cube_m"])
            if sample["finger_contacts"] == 2 and cube[2] > info["base_pick_m"][2] + 0.01:
                lifted = True
        stage = dict(phase=phase, t_s=t, q_rad=q, command_rad=action, object_m=cube)
        if "tcp_m" in sample:
            stage["tcp_m"] = vector(sample["tcp_m"])
        stages.append(stage)
    names = [s["phase"] for s in stages]
    require(lifted and names in (phases, ["folded"]+phases, ["start", "align"]+phases),
            "Missing grasp phases or two-finger lift")
    info.update(initial_q_rad=samples[0]["q"], stages=stages, checks=checks)
    if hold:
        require(number(result["final_hold_s"]) > 0 and number(result["final_lift_m"]) > 0,
                "Missing hold result")
        info.update(hold_s=result["final_hold_s"], lift_m=result["final_lift_m"])
    else:
        info.update(placement_error_m=number(result["placement_error_m"]))
    return info


def collect(trial, batch):
    result = read(trial / "result.json")
    spec, info = target_info(trial, result)
    records = [verified_record(trial, result, info, spec)]
    skipped = []
    if batch:
        for other in sorted(trial.parent.glob("*-run")):
            if other == trial or not other.is_dir():
                continue
            try:
                candidate = read(other / "result.json")
                if candidate.get("kind") != spec["kind"] or not candidate.get("task_success"):
                    continue
                other_spec, other_info = target_info(other, candidate)
                if other_spec == spec:
                    records.append(verified_record(other, candidate, other_info, spec))
            except (ValueError, TypeError, OSError, KeyError, IndexError, AttributeError, OverflowError) as error:
                skipped.append(dict(run=other.name, reason=str(error)))
    example = {"arm": spec["arm"], "size_m": spec["size_m"], "frame": spec["frame"], **info["target"]}
    joints = ["j1_yaw", "j2_pitch", "j3_pitch", "j4_pitch", "j5_roll", "j6_gripper"]
    spec["joint_order"] = [spec["arm"]+"_"+j for j in joints]
    digest = hashlib.sha256(json.dumps([spec, records], sort_keys=True, allow_nan=False).encode()).hexdigest()
    name = "nano-{}-{}".format(spec["arm"], digest[:12])
    return dict(id=name, spec=spec, example=example, search_limits=LIMITS, references=records), skipped


def package(folder, library):
    folder.mkdir()
    example = library["example"]
    spec = library["spec"]
    fields = {}
    for key in example:
        if key in ("frame", "arm"):
            fields[key] = {"type": "string", "enum": [example[key]]}
        elif key == "yaw_rad":
            fields[key] = {"type": "number", "description": "Object yaw in radians"}
        else:
            fields[key] = {"type": "array", "items": {"type": "number"}, "minItems": 3, "maxItems": 3}
    tool_name = "grasp_reference_" + library["id"].replace("-", "_")
    tool = dict(name=tool_name, description=f"Look up a {spec['arm']} {spec['task']} simulation in {spec['frame']}. Read only.",
                input_schema=dict(type="object", properties=fields, required=list(fields), additionalProperties=False))
    description = f"Nano {spec['arm']} {spec['task']} · {len(library['references'])} simulation examples in {spec['frame']}."
    runtime = folder / "runtime"
    runtime.mkdir()
    (runtime/"skill.py").write_bytes(Path(__file__).with_name("grasp_reference.py").read_bytes())
    if os.name == "nt":
        launcher = folder / "main.cmd"
        launcher.write_bytes(b'@echo off\r\npython -I "%~dp0runtime\\skill.py" --octos\r\n')
    else:
        launcher = folder / "main"
        launcher.write_text('#!/bin/sh\nexec python3 -I "$(dirname "$0")/runtime/skill.py" --octos\n')
        launcher.chmod(0o755)
    write(folder/"manifest.json", dict(name=library["id"], version="1.0.0", description=description,
          sha256=hashlib.sha256(launcher.read_bytes()).hexdigest(),
          timeout_secs=30, requires_network=False, tools=[tool]))
    write(folder/"references.json", library)
    write(folder/"example-request.json", example)
    response = lookup(example, library)
    require(response["status"] == "simulation_reference", "Skill self-test failed")
    write(folder/"example-response.json", response)
    (folder/"SKILL.md").write_text(f"""---
name: {library['id']}
description: {description}
---

# Nano 抓取参考

解压后在技能目录中运行 `python runtime/skill.py example-request.json`。需要 Python 3.9+。
在技能目录内执行 `octos skills --profile nano install .`，请根据接收端配置选择实际的 profile。\nOctos 本地技能工具为 `{tool_name}`，用标准输入传入请求 JSON，返回 success 和 output。
将示例替换成现场测得的物体中心 pick_m、尺寸 size_m 和绕 Z 轴的朝向 yaw_rad。抓放任务还需提供落点中心 goal_m。
请求坐标系为 {spec['frame']}，长度用米，yaw_rad 用弧度。room_center 指房间地面中心，base_link 指机器人底座坐标系。
导航起点与停靠位在房间坐标系，航向用度。抓取阶段始终在 base_link 中，t_s 是抓取段时钟，每阶段取末帧。
q_rad 为关节反馈，command_rad 为仿真指令，顺序见 spec.joint_order。

检索窗口为中心位置 10 mm、高度 2 mm、尺寸各 1 mm、朝向 5°。这些值只控制检索范围。
simulation_reference 返回相近的示范和偏差。no_reference 表示缺少匹配，应重新测量或补充仿真。
该工具只读。现场控制器需根据实时定位、标定、当前关节角、碰撞和限位重新规划，并验证实际夹取结果。
""", encoding="utf-8")


def export(trial, batch, out):
    library, skipped = collect(trial, batch)
    out.mkdir(parents=True, exist_ok=False)
    name = library["id"]
    with tempfile.TemporaryDirectory(dir=out) as temp:
        folder = Path(temp)/name
        package(folder, library)
        archive = Path(temp)/(name+".zip")
        with zipfile.ZipFile(archive, "w", zipfile.ZIP_DEFLATED) as bundle:
            for file in sorted(folder.rglob("*")):
                if file.is_file():
                    bundle.write(file, file.relative_to(temp))
        with zipfile.ZipFile(archive) as bundle:
            require(bundle.testzip() is None, "ZIP verification failed")
        archive.replace(out/archive.name)
    return dict(archive=str((out/archive.name).resolve()), count=len(library["references"]),
                skipped=len(skipped), invalid=skipped)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--trial", type=Path, required=True)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--job", type=Path, required=True)
    parser.add_argument("--batch", action="store_true")
    args = parser.parse_args()
    args.job.mkdir(parents=True, exist_ok=True)
    try:
        write(args.job/"skill.json", export(args.trial, args.batch, args.out))
    except Exception as exc:
        write(args.job/"error.json", {"message": f"Skill 导出失败 · {exc}"})
        raise
