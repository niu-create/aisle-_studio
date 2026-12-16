"""Build a portable Octos lookup for a successful Studio run without a task template."""
import hashlib
from itertools import groupby
import json
import re

from run_reference import lookup


def fields(doc, keys):
    return {k: doc[k] for k in keys.split() if k in doc}


def encode(value):
    return json.dumps(value, ensure_ascii=False, allow_nan=False, separators=(",", ":")).encode()


def read_artifact(trial, filename, default, digest=None):
    path = trial / filename
    if path.is_symlink():
        raise ValueError("Linked run artifact: " + filename)
    if not path.is_file():
        return default
    data = path.read_bytes()
    if digest and hashlib.sha256(data).hexdigest() != digest:
        raise ValueError("Checksum mismatch: " + filename)
    return json.loads(data)


def scene_summary(doc):
    # Keep geometry and object IDs, never the source photos, project history or local paths.
    scene = doc.get("scene") or {}
    summary = fields(scene, "id name revision room_m")
    assets = {a["id"]: a for a in doc.get("assets", []) if isinstance(a, dict) and "id" in a}
    objects = []
    for obj in scene.get("instances", []):
        row = fields(obj, "id name position_m yaw_deg dimensions_m")
        asset = assets.get((obj.get("asset") or {}).get("id"), {})
        dims = asset.get("dimensions") or []
        if dims and all(isinstance(d, dict) and d.get("unit") == "m" for d in dims):
            row.setdefault("dimensions_m", [d["value"] for d in dims])
        objects.append(row)
    summary["objects"] = objects
    return summary


def trace(trial):
    # Observations include object poses, contacts and phases. A trajectory may only be
    # the plotted joint curve, and video_frames is unrelated to the sample count.
    for name in ("observations.json", "recording.json", "trajectory.json"):
        data = read_artifact(trial, name, None)
        meta = data if isinstance(data, dict) else {}
        rows = meta.get("samples") if meta else data
        if isinstance(rows, list) and rows:
            return name, rows, fields(meta, "joints dt_s fps")
    return None, [], {}


def phase_index(rows):
    def key(row):
        if isinstance(row, dict):
            return row.get("target"), row.get("phase"), row.get("arm")
        return None, None, None

    # Retain repeated stages and retries in chronological order.
    offset = 0
    for (_, phase, _), group in groupby(rows, key):
        count = sum(1 for _ in group)
        if phase is not None:
            yield dict(start=offset, count=count, **fields(rows[offset], "phase target arm t"))
        offset += count


def build_reference(trial, result):
    if result.get("task_success") is not True:
        raise ValueError("Expected a successful run")
    mission = read_artifact(trial, "mission.json", {})
    digest = result.get("source_sha256")
    if digest and mission.get("input_sha256", digest) != digest:
        raise ValueError("Mission and result use different scenes")
    scene = read_artifact(trial, "scene-task.json", {}, digest)
    source, rows, meta = trace(trial)
    mode = result.get("task_mode") or result.get("kind") or (
        "joint-inspection" if result.get("joint") else "simulation")
    slug = re.sub("[^a-z0-9]+", "-", str(mode).lower()).strip("-")[:32] or "simulation"
    key = hashlib.sha256(encode([trial.name, result])).hexdigest()[:10]
    ref = dict(id=f"aisle-{slug}-{key}", run=trial.name, task_mode=mode,
               task_success=True, simulation_only=True, execution_authorized=False,
               sample_source=source, sample_count=len(rows), phases=list(phase_index(rows)),
               recording=meta, scene=scene_summary(scene),
               result=fields(result, "robot arm kind task_name engine fixture joint requested_delta "
                             "measured_delta tolerance_rad binding source_scene revision source_sha256 "
                             "step_s frames steps route_length_m placement placements inside lift_m hold_s "
                             "final_error_m unexpected_contacts checks model_hash controller_hash"),
               mission=fields(mission, "origin start_xy_m start_yaw_rad joint_names targets goals_xy_m "
                              "step_s position_tolerance_m minimum_settle_s"))
    if source == "observations.json" and mode in ("cylinder_into_box", "pair_transfer"):
        if result.get("frames", len(rows)) != len(rows):
            raise ValueError("Incomplete observations")
        names = mission.get("joint_names", [])
        if names and any(len(r[k]) != len(names) for r in rows if isinstance(r, dict)
                         for k in ("q", "action") if k in r):
            raise ValueError("Joint samples do not match the mission")
    return ref, rows


def package_reference(folder, ref, rows, write_entry):
    folder.mkdir()
    name = ref["id"]
    tool_name = name.replace("-", "_")
    description = ("Read the recorded outcome and indexed trajectory of a successful Studio simulation. "
                   "Use {} for the overview or start and count for samples. No robot commands.")
    props = {}
    if rows:
        raw = encode(rows)
        (folder / "samples.json").write_bytes(raw)
        ref["samples_sha256"] = hashlib.sha256(raw).hexdigest()
        props = dict(start=dict(type="integer", minimum=0, maximum=len(rows)-1),
                     count=dict(type="integer", minimum=1, maximum=25))
        (folder / "sample-request.json").write_bytes(encode(dict(start=0, count=min(3, len(rows)))))
    tool = dict(name=tool_name, description=description,
                input_schema=dict(type="object", properties=props, additionalProperties=False))
    write_entry(folder, name, description, tool, "run_reference.py")
    (folder / "references.json").write_bytes(encode(ref))
    (folder / "example-request.json").write_bytes(b"{}")
    (folder / "example-response.json").write_bytes(encode(lookup(folder, {})))
    if rows:
        lookup(folder, dict(start=len(rows)-1))
    usage = (
        f"共 {len(rows)} 条采样。先在 phases 中找到需要的阶段，再用 start 指定首条采样索引，"
        "索引从 0 开始，count 每次可取 1 到 25 条。相同阶段可能重复出现，按原顺序读取。\n"
        "用 `python runtime/skill.py sample-request.json` 查看开头的采样。\n"
        "采样沿用源记录字段。t 的单位为秒，step 为仿真步，位置字段后缀 _m 表示米。"
        "关节顺序见 mission.joint_names 或 recording.joints。q 或 state 为反馈，action 为仿真指令。"
        if rows else "这份记录只含结果，没有可查询的轨迹采样。"
    )
    (folder / "SKILL.md").write_text(f"""---
name: {name}
description: {json.dumps(description)}
---

# Studio 仿真参考

需要复查这次成功任务的场景、目标和实测结果时，向 Octos 工具 `{tool_name}` 传入 `{{}}`。
也可以在解压目录中运行 `python runtime/skill.py example-request.json`，仅需 Python 3.9 或更高版本。

先核对 reference 中的 task_mode、scene、mission 和 result。以原任务的坐标系和目标为准。
{usage}

此工具只读，返回单次仿真的记录。它不连接硬件，也不授权执行动作。
""", encoding="utf-8")
