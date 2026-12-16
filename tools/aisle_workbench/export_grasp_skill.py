"""Export Studio runs as portable, read-only Octos reference skills."""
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


def content(path):
    limit = 32 * 1024 * 1024
    with path.open("rb") as stream:
        raw = stream.read(limit + 1)
    require(len(raw) <= limit, "JSON exceeds 32 MiB limit")
    return raw


def read(path):
    return json.loads(content(path))


def write(path, value):
    path.write_text(json.dumps(value, ensure_ascii=False, allow_nan=False, indent=2), encoding="utf-8")


def require(condition, reason):
    if not condition:
        raise ValueError(reason)


def angles(q):
    require(isinstance(q, list) and len(q) == 6, "Expected six joint values")
    return [number(x) for x in q]


def target_info(trial, result, mission=None):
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
        raw = content(trial / "scene-task.json")
        digest = hashlib.sha256(raw).hexdigest()
        source_hash = result["source_sha256"] if kind in ROOM else binding["input_sha256"]
        require(digest == source_hash, "Scene hash mismatch")
        document = json.loads(raw)
        scene = document["scene"]
        obj = next((i for i in scene["instances"] if i["id"] == binding["pickup_instance"]), None)
        require(obj is not None and isinstance(obj.get("name"), str) and obj["name"].strip(),
                "Missing pickup object")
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
        asset = next((a for a in document.get("assets", []) if a["id"] == obj["asset"]["id"]), {})
        spec["object"] = dict(name=obj["name"], category=asset.get("category"),
                              appearance=asset.get("physics", {}).get("appearance", {}).get("value"),
                              color=obj.get("color", asset.get("color")))
        info.update(scene_id=scene["id"], scene_revision=scene["revision"], scene_sha256=digest)
    if kind in ROOM:
        mission = mission or read(trial / "mission.json")
        require(len(mission["room_m"]) == 2 and all(number(x)>0 for x in mission["room_m"])
                and mission["room_m"] == scene["room_m"], "Room dimensions mismatch")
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
    trajectory = content(source / "observations.json")
    samples = json.loads(trajectory)
    info["trajectory_sha256"] = hashlib.sha256(trajectory).hexdigest()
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


def fingerprint(value):
    return hashlib.sha256(json.dumps(value, sort_keys=True, allow_nan=False,
                                     separators=(",", ":")).encode()).hexdigest()


def legacy_mission(trial, result):
    """Old mobile episodes put result.json in grasp/ and use the left wall as origin."""
    mission = read(trial / "mission.json")
    room = read(trial.parent.parent / "room.json")
    require(room["frame"] == "room_map" and room["origin"].startswith("midpoint of left short wall")
            and "rad" in room["axes"], "Unknown legacy map origin or units")
    require(result["kind"] == "nano-right-scene-transfer" and result["task_mode"] == "lift_hold"
            and mission["passed"] is True and not mission["obstacles_map_m"]
            and mission["unexpected_grasp_contacts"] == 0, "Unsupported or failed mobile mission")
    width, depth = map(number, room["room_length_width_m"])
    shift = width / 2
    def pose(raw):
        x, y, angle = vector(raw)
        return [x - shift, y, math.degrees(angle)]
    x, y, z = vector(mission["target_center_map_m"])
    binding = result["binding"]
    require(abs(binding["box_center_m"][2] - binding["floor_z_m"] - z) < 0.001 and
            math.dist(vector(mission["target_in_final_base_m"]), vector(binding["box_center_m"])) < 0.001,
            "Legacy target mismatch")
    require(abs(math.remainder(mission["dock_map"][2] + binding["box_yaw_rad"]
                               - mission["target_yaw_map_rad"], 2*math.pi)) < 0.001, "Legacy yaw mismatch")
    return dict(input_sha256=binding["input_sha256"], room_m=[width, depth],
                start_studio_xy_yaw_deg=pose(mission["start_map"]),
                dock_studio_xy_yaw_deg=pose(mission["dock_map"]),
                target_studio_xy_m=[x - shift, y], route_length_m=mission["route_length_m"])


def inspect_trial(trial, label, legacy=False):
    result = read((trial/"grasp" if legacy else trial) / "result.json")
    require(result.get("kind") in ROOM | TRANSFER, "Not a supported grasp result")
    mission = None
    if legacy:
        mission = legacy_mission(trial, result)
        result = dict(result, kind="nano-room-mobile-pick", source_sha256=mission["input_sha256"])
    spec, info = target_info(trial, result, mission)
    info["run"] = label
    require(isinstance(info.get("scene_id", ""), str) and isinstance(info.get("scene_revision", 0), int),
            "Invalid scene identity")
    row = dict(run=label, spec=spec, info=info, group=fingerprint(spec),
               scene=(info.get("scene_id"), info.get("scene_revision")))
    if result["task_success"] is False:
        row["failure"] = "task_success=false"
    else:
        verified_record(trial, result, info, spec)
        row["key"] = fingerprint([info["target"], info.get("navigation"), info["trajectory_sha256"]])
    return row


def dataset_runs(root, archive):
    if archive is None:
        paths = (p.relative_to(root).as_posix() for p in root.rglob("result.json") if p.is_file())
    else:
        paths = (n for n in archive.namelist() if n == "result.json" or n.endswith("/result.json"))
    names = set()
    for name in paths:
        require(name not in names and "\\" not in name and not name.startswith("/")
                and all(s not in ("", ".", "..") for s in name.split("/")), "Ambiguous dataset entry")
        names.add(name)
    for name in sorted(names):
        prefix = name[:-len("result.json")]
        legacy = prefix == "grasp/" or prefix.endswith("/grasp/")
        if legacy:
            prefix = prefix[:-len("grasp/")]
            if prefix+"result.json" in names:
                continue  # The parent contains the complete mission.
        yield (root/prefix.rstrip("/") if prefix else root), prefix.rstrip("/") or root.name, legacy


def scan(trial, mode, source=None, progress=None):
    """Return an in-memory snapshot. Export never reopens or rescans the selected dataset."""
    rows, rejected = [], []
    archive = None
    try:
        if mode == "import":
            require(source is not None, "Choose a dataset")
            if source.is_file():
                archive = zipfile.ZipFile(source)
                members = archive.infolist()
                require(len(members) == len({i.filename for i in members}), "Duplicate ZIP entries")
                root = zipfile.Path(archive)
            else:
                require(source.is_dir(), "Dataset not found")
                root = source.resolve()
            candidates = list(dataset_runs(root, archive))
        else:
            candidates = [(trial, trial.name, False)]
            if mode != "current":
                candidates.extend((p, p.name, False) for p in sorted(trial.parent.glob("*-run"), reverse=True)
                                  if p != trial and p.is_dir())
        for i, (path, label, legacy) in enumerate(candidates):
            if progress and (i % 10 == 0 or i == len(candidates)-1):
                progress(i+1, len(candidates))
            try:
                if legacy:
                    require(len(label.split("/")) >= 2 and label.split("/")[-2] == "episodes",
                            "Missing legacy room or parent result")
                row = inspect_trial(path, label, legacy)
                if mode not in ("import", "manual"):
                    if i == 0:
                        anchor = row
                    elif row["group"] != anchor["group"]:
                        raise ValueError("Different task, arm, target or frame")
                    elif mode == "scene" and (row["scene"] != anchor["scene"] or row["scene"][0] is None):
                        raise ValueError("Different scene or revision")
                rows.append(row)
            except (ValueError, TypeError, OSError, KeyError, IndexError, AttributeError,
                    OverflowError, RuntimeError, RecursionError, zipfile.BadZipFile) as exc:
                if i == 0 and mode not in ("import", "manual"):
                    raise ValueError(f"{label} · {exc}") from exc
                rejected.append(dict(run=label, reason=str(exc)))
    finally:
        if archive:
            archive.close()
    return rows, rejected


def select_rows(rows, group, selected=None, success_only=True, dedup=True):
    records, failures, duplicates = [], [], []
    seen = set()
    for row in rows:
        if row["group"] != group or (selected is not None and row["run"] not in selected):
            continue
        if "failure" in row:
            if not success_only:
                failures.append(dict(run=row["run"], reason=row["failure"]))
        elif dedup and row["key"] in seen:
            duplicates.append(row["run"])
        else:
            records.append(row["info"])
            seen.add(row["key"])
    return records, failures, duplicates


def collect(trial, batch):
    rows, skipped = scan(trial, "auto" if batch else "current")
    records, _, duplicates = select_rows(rows, rows[0]["group"])
    skipped.extend(dict(run=r, reason="Duplicate") for r in duplicates)
    return make_library(rows[0]["spec"], records), skipped


def make_library(spec, records, title=None):
    require(records, "No verified examples")
    spec = dict(spec)
    info = records[0]
    example = {"arm": spec["arm"], "size_m": spec["size_m"], "frame": spec["frame"], **info["target"]}
    joints = ["j1_yaw", "j2_pitch", "j3_pitch", "j4_pitch", "j5_roll", "j6_gripper"]
    spec["joint_order"] = [spec["arm"]+"_"+j for j in joints]
    digest = hashlib.sha256(json.dumps([spec, records], sort_keys=True, allow_nan=False).encode()).hexdigest()
    name = "nano-{}-{}".format(spec["arm"], digest[:12])
    library = dict(id=name, spec=spec, example=example, search_limits=LIMITS, references=records)
    if title:
        library["title"] = title
    return library


def write_entry(folder, name, description, tool, module):
    runtime = folder / "runtime"
    runtime.mkdir()
    (runtime/"skill.py").write_bytes(Path(__file__).with_name(module).read_bytes())
    if os.name == "nt":
        launcher = folder / "main.cmd"
        launcher.write_bytes(b'@echo off\r\npython -I "%~dp0runtime\\skill.py" --octos\r\n')
    else:
        launcher = folder / "main"
        launcher.write_text('#!/bin/sh\nexec python3 -I "$(dirname "$0")/runtime/skill.py" --octos\n')
        launcher.chmod(0o755)
    write(folder/"manifest.json", dict(name=name, version="1.0.0", description=description,
          sha256=hashlib.sha256(launcher.read_bytes()).hexdigest(),
          timeout_secs=30, requires_network=False, tools=[tool]))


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
    if "title" in library:
        description = library["title"] + " · " + description
    if "selection" in library:
        write(folder/"selection.json", library["selection"])
    write_entry(folder, library["id"], description, tool, "grasp_reference.py")
    write(folder/"references.json", library)
    write(folder/"example-request.json", example)
    response = lookup(example, library)
    require(response["status"] == "simulation_reference", "Skill self-test failed")
    write(folder/"example-response.json", response)
    (folder/"SKILL.md").write_text(f"""---
name: {library['id']}
description: {json.dumps(description, ensure_ascii=False)}
---

# {library.get('title', 'Nano 抓取参考')}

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
    return archive_library(library, out, skipped)


def export_selection(out, title, mode, rows, rejected, group, selected, success_only, dedup):
    title = title.strip()
    require(0 < len(title) <= 64 and not any(c in '<>:"/\\|?*' or not c.isprintable() for c in title)
            and not title.endswith(".") and title.split(".")[0].upper() not in
            {"CON", "PRN", "AUX", "NUL", *(f"{stem}{i}" for stem in ("COM", "LPT") for i in range(10))},
            "请使用 1–64 个合法文件名字符 / Invalid file name")
    records, failures, duplicates = select_rows(rows, group, selected, success_only, dedup)
    require(records, "No verified examples")
    spec = next(row["spec"] for row in rows if row["group"] == group)
    library = make_library(spec, records, title)
    skipped = list(rejected)
    for row in rows:
        if row["group"] != group:
            reason = "Other group"
        elif selected is not None and row["run"] not in selected:
            reason = "Not selected"
        elif "failure" in row:
            reason = "Failed trial"
        else:
            continue
        skipped.append(dict(run=row["run"], reason=reason))
    skipped.extend(dict(run=r, reason="Duplicate") for r in duplicates)
    library["selection"] = dict(mode=mode, success_only=success_only, dedup=dedup,
                                scanned=len(rows)+len(rejected), examples=len(records),
                                excluded=len(skipped), duplicates=duplicates, diagnostics=failures)
    return archive_library(library, out, skipped)


def archive_library(library, out, skipped):
    name = library["id"]
    archive = archive_skill(out, name, library.get("title", name), lambda folder: package(folder, library))
    return dict(archive=archive, count=len(library["references"]), skipped=len(skipped), invalid=skipped)


def archive_skill(out, name, title, build):
    out.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(dir=out) as temp:
        folder = Path(temp)/name
        build(folder)
        archive = Path(temp)/(title+".zip")
        with zipfile.ZipFile(archive, "w", zipfile.ZIP_DEFLATED) as bundle:
            for file in sorted(folder.rglob("*")):
                if file.is_file():
                    bundle.write(file, file.relative_to(temp))
        with zipfile.ZipFile(archive) as bundle:
            require(bundle.testzip() is None, "ZIP verification failed")
        require(not (out/archive.name).exists(), "Archive already exists")
        archive.replace(out/archive.name)
    return str((out/archive.name).resolve())


def export_current(trial, out):
    """A single run can supply a reference even without a matching task template."""
    result = read(trial / "result.json")
    require(result.get("task_success") is True, "Select a successful simulation trial")
    mode = result.get("task_mode")
    kind = result.get("kind")
    # Custom runs can reuse a task_mode while having different goals, stages or
    # measurements. Never claim the fixed template validated those runs. A
    # read-only record preserves their actual data without replaying that template.
    paired = mode in ("dual_transfer", "stack_transfer", "pair_transfer")
    fixed_grasp = kind in TRANSFER or (kind in ROOM and mode == "lift_hold")
    if paired and result.get("placement") != "two_fixed_floor_targets":
        from export_pair import extract, archive_pair
        try:
            first, signature = extract(trial)
        except (KeyError, IndexError, TypeError, ValueError, FileNotFoundError) as exc:
            print("No matching pair template:", repr(exc))
        else:
            return archive_pair(trial.resolve(), out, first, signature, include_refs=False)
    elif fixed_grasp and result.get("frame") == "base_link" and result.get("robot") == "Nano":
        try:
            library, skipped = collect(trial, False)
        except ValueError as exc:
            print("No matching grasp template:", repr(exc))
        else:
            return archive_library(library, out, skipped)

    from export_run_reference import build_reference, package_reference
    ref, samples = build_reference(trial, result)
    name = ref["id"]

    def build(folder):
        package_reference(folder, ref, samples, write_entry)

    archive = archive_skill(out, name, name, build)
    return dict(archive=archive, count=1, skipped=0, sample_count=len(samples), simulation_only=True)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--trial", type=Path, required=True)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--job", type=Path, required=True)
    scope = parser.add_mutually_exclusive_group()
    scope.add_argument("--batch", action="store_true")
    scope.add_argument("--current", action="store_true")
    parser.add_argument("--dialog", action="store_true")
    parser.add_argument("--zh", action="store_true")
    args = parser.parse_args()
    args.job.mkdir(parents=True, exist_ok=True)
    try:
        if not args.dialog and not args.batch:
            receipt = export_current(args.trial, args.out)
        elif read(args.trial/"result.json").get("task_mode") in ("pair_transfer", "stack_transfer", "dual_transfer"):
            from export_pair import export_pair
            receipt = export_pair(args.trial, args.out, include_refs=True)
        elif args.dialog:
            from skill_dialog import choose_skill
            receipt = choose_skill(args.trial, args.out, args.zh)
        else:
            receipt = export(args.trial, args.batch, args.out)
        write(args.job/"skill.json", receipt)
    except Exception as exc:
        write(args.job/"error.json", {"message": f"Skill 导出失败 · {exc}"})
        raise
