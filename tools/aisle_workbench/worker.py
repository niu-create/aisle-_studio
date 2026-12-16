"""Reference inspection backed by the AISLE Nexus physics adapter."""

import argparse
import hashlib
import itertools
import json
import math
import os
import re
import signal
import subprocess
import sys
import tempfile
import time
import xml.etree.ElementTree as ET
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
MODELS = {
    "Nano": ("adora_nano/adora_nano.urdf", "left_j2_pitch", "right_j2_pitch"),
    "G1": ("g1/g1.urdf", "left_shoulder_pitch_joint", "right_shoulder_pitch_joint"),
}
CUBE_ORDERS = [
    ",".join(order)
    for count in (1, 2, 3)
    for order in itertools.permutations(("red", "green", "blue"), count)
]
REFERENCE = "Inspect the left shoulder with a small positive joint movement."


def save(path, value):
    tmp = path.with_suffix(".tmp")
    tmp.write_text(json.dumps(value, indent=2, allow_nan=False))
    tmp.replace(path)


def failure_message(operation, error):
    """The text Studio shows when a job fails. Python reports a missing entry as nothing but its
    quoted name ('kind'), which names no problem, so say what lacks which entry."""
    if isinstance(error, KeyError) and error.args:
        subject = {
            "calibrate": "The camera survey",
            "device-preflight": "The selected simulation trial",
            "room": "The room survey",
            "room-draft": "The room survey",
        }.get(operation, f"The input of this {operation} job")
        return f"{subject} has no {error.args[0]!r} entry"
    return str(error)


def camera_survey_file(source, folder):
    """The camera survey JSON the operator chose. A ZIP is accepted when it holds exactly one
    survey JSON, with the landmark images that survey names beside it; it is unpacked into
    `folder`. Returns the path of the JSON to read."""
    import zipfile

    if not source.is_file():
        raise ValueError(f"Camera survey file not found: {source}")
    if not zipfile.is_zipfile(source):
        return source
    with zipfile.ZipFile(source) as archive:
        members = [m for m in archive.infolist() if not m.is_dir()]
        # Finder adds resource forks (__MACOSX/._name) to the archives it makes.
        members = [
            m
            for m in members
            if not m.filename.startswith("__MACOSX/")
            and not Path(m.filename).name.startswith("._")
        ]
        if any(
            Path(m.filename).is_absolute() or ".." in Path(m.filename).parts
            for m in members
        ):
            raise ValueError("The camera survey ZIP holds a path outside the archive")
        if sum(m.file_size for m in members) > 256 * 2**20:
            raise ValueError("The camera survey ZIP unpacks to more than 256 MB")
        surveys = [m.filename for m in members if m.filename.lower().endswith(".json")]
        if len(surveys) != 1:
            raise ValueError(
                f"A camera survey ZIP must hold exactly one survey JSON file; this one holds {len(surveys)}"
            )
        archive.extractall(folder, [m.filename for m in members])
    return folder / surveys[0]


def observation_seconds(raw):
    """Preserve integer wire values for existing workers; wall time also accepts 0.5."""
    seconds = float(raw)
    return int(seconds) if seconds in (1, 2, 5) else seconds


class BackgroundCadence:
    """Request at most one fresh physics exposure per deadline on the selected clock."""

    def __init__(self, clock, period_s, ticks_per_second):
        self.wall = clock == "wall"
        if period_s == 0.5 and not self.wall:
            raise ValueError("Half-second RGB observations require wall time")
        self.period_ticks = int(period_s * ticks_per_second)
        self.period_ns = int(period_s * 1_000_000_000)
        self.next_ns = None

    def due(self, tick, first=False):
        if not self.wall:
            return first or tick % self.period_ticks == 0
        now = time.monotonic_ns()
        if self.next_ns is None:
            self.next_ns = now
        if now < self.next_ns:
            return False
        # Skip missed deadlines when physics or rendering stalls.
        self.next_ns += (1 + (now - self.next_ns) // self.period_ns) * self.period_ns
        return True


def publish_background_rgb(out, tick, rgb):
    """Keep the last operator-requestable exposure and its capture tick."""
    data = rgb.tobytes()
    height, width = rgb.shape[:2] if hasattr(rgb, "shape") else (rgb.height, rgb.width)
    tmp = out / "preview.tmp"
    tmp.write_bytes(tick.to_bytes(4, "big") + data)
    tmp.replace(out / "preview.rgb")
    with (out / "background-observations.jsonl").open("a") as log:
        print(
            json.dumps(
                dict(
                    tick=tick,
                    published_monotonic_ns=time.monotonic_ns(),
                    width=width,
                    height=height,
                    sha256=hashlib.sha256(data).hexdigest(),
                )
            ),
            file=log,
        )


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def describe(robot):
    relative, left, right = MODELS[robot]
    model = ROOT / "data" / relative
    tree = ET.parse(model)
    meshes = sorted({m.attrib["filename"] for m in tree.iter("mesh")})
    missing = [m for m in meshes if not (model.parent / m).is_file()]
    if missing:
        raise ValueError(
            f"Missing {len(missing)} meshes for {robot}, including {missing[0]}. Run tools/fetch_robot_meshes.py g1 for G1."
        )
    limits = {}
    joints = []
    for joint in tree.findall("joint"):
        kind = joint.get("type")
        if kind == "fixed":
            continue
        element = joint.find("limit")
        lim = element.attrib if element is not None else {}
        if kind == "revolute":
            limits[joint.get("name")] = [float(lim["lower"]), float(lim["upper"])]
        joints.append(
            dict(
                name=joint.attrib["name"],
                type=kind,
                parent=joint.find("parent").attrib["link"],
                child=joint.find("child").attrib["link"],
                limits={
                    key: float(lim[key])
                    for key in ("lower", "upper", "velocity", "effort")
                    if key in lim
                },
            )
        )
    return dict(
        robot=robot,
        model=str(model),
        model_hash=digest(model),
        mesh_count=len(meshes),
        joint_count=len(joints),
        joints=joints,
        limits=limits,
        allowed_joints=[left, right],
    )


WRIST_CLEARANCE_OPT_IN = re.compile(
    r"(?:^|(?<=[.!?]))\s*use experimental wrist clearance[.!]?\s*$", re.IGNORECASE
)


def named_cube_transfer(task, *, moving=False):
    """Recognize an unambiguous single-cube request, leaving spatial and compound instructions to the author."""
    normalized = " ".join(WRIST_CLEARANCE_OPT_IN.sub("", task).lower().split())
    motion = r"(?:moving|sliding) " if moving else ""
    match = re.fullmatch(
        r"(?:please )?(?:move|place|put|carry|transfer) (?:only )?(?:the |a )?"
        rf"{motion}(red|green|blue) (?:floor )?cube (?:from the (?:ground|floor) )?"
        r"(?:on|onto|to) (?:the |a )?coffee table[.!]?",
        normalized,
    )
    return match.group(1) if match else None


GRASP_ASSOCIATIONS = ("all-views-unique-v1", "wrist-agreement-v1")
OAK_TABLE_PERCEPTION = "oak-rgb-exposure-v2"


def validate(plan, meta):
    if "table_perception" in plan and (
        meta["robot"] != "Nano"
        or plan.get("kind") != "table-transfer"
        or plan["table_perception"] != OAK_TABLE_PERCEPTION
    ):
        raise ValueError("Unknown Nano table perception method or incompatible task")
    if meta["robot"] == "Nano" and isinstance(plan.get("task"), str):
        named = named_cube_transfer(plan["task"])
        if named and (
            plan.get("kind") != "table-transfer" or plan.get("color_order") != named
        ):
            raise ValueError(
                f"The operator requested only the {named} cube. Revise the controller before running it."
            )
    if "max_forward_speed_m_s" in plan:
        cap = plan["max_forward_speed_m_s"]
        if (
            meta["robot"] != "Nano"
            or plan.get("kind") != "table-transfer"
            or type(cap) not in (float, int)
            or not 0.025 <= cap <= 0.13
        ):
            raise ValueError(
                "Nano forward speed limit must be 0.025–0.13 m/s for a floor-to-table task"
            )
    if "wrist_clearance" in plan and (
        type(plan["wrist_clearance"]) is not bool
        or meta["robot"] != "Nano"
        or plan.get("kind") != "table-transfer"
    ):
        raise ValueError("Experimental wrist clearance requires a Nano table transfer")
    tracking = plan.get("track_grasp", False)
    if type(tracking) is not bool or (
        tracking and plan.get("kind") != "table-transfer"
    ):
        raise ValueError(
            "Visual grasp tracking requires a Nano floor-to-table transfer"
        )
    if "grasp_association" in plan and (
        not tracking or plan["grasp_association"] not in GRASP_ASSOCIATIONS
    ):
        raise ValueError(
            "Choose a supported RGB association method for the tracked Nano grasp"
        )
    if plan.get("kind") == "table-transfer":
        if meta["robot"] != "Nano" or plan.get("color_order") not in CUBE_ORDERS:
            raise ValueError(
                "Table transfer requires an ordered selection of distinct Nano floor cubes"
            )
        if "grasp_checkpoint" in plan or "grasp_estimator" in plan:
            sys.path.insert(0, str(ROOT / "tools/aisle-validation"))
            from nano_grasp_estimator import parameters

            parameters(plan)
        return dict(
            kind="table-transfer",
            color_order=plan["color_order"],
            **(
                {"table_perception": plan["table_perception"]}
                if "table_perception" in plan
                else {}
            ),
            **({"wrist_clearance": True} if plan.get("wrist_clearance") else {}),
            **(
                {"max_forward_speed_m_s": plan["max_forward_speed_m_s"]}
                if "max_forward_speed_m_s" in plan
                else {}
            ),
            **({"track_grasp": True} if tracking else {}),
            **(
                {"grasp_association": plan["grasp_association"]}
                if "grasp_association" in plan
                else {}
            ),
        )
    if plan.get("kind") == "visual-approach":
        if (
            meta["robot"] != "Nano"
            or plan.get("color") not in ("red", "green", "blue")
            or type(plan.get("standoff_m")) not in (int, float)
            or not 0.4 <= plan["standoff_m"] <= 0.55
        ):
            raise ValueError(
                "Visual approach requires Nano, one cube color and 0.40–0.55 m standoff"
            )
        return {k: plan[k] for k in ("kind", "color", "standoff_m")}
    standing = plan.get("kind") == "standing-inspection" and meta["robot"] == "G1"
    if not standing and plan.get("kind", "joint-inspection") != "joint-inspection":
        raise ValueError("Unknown controller capability")
    joint = plan["joint"]
    if joint not in meta["allowed_joints"]:
        raise ValueError("Select a shoulder belonging to this robot")
    delta = plan["delta_rad"]
    if (
        type(delta) not in (float, int)
        or not math.isfinite(delta)
        or not 0.03 <= abs(delta) <= 0.15
    ):
        raise ValueError(
            "Inspection displacement must be between 0.03 and 0.15 rad in magnitude"
        )
    if not meta["limits"][joint][0] <= delta <= meta["limits"][joint][1]:
        raise ValueError("Target outside the robot joint limits")
    posture = plan.get("trunk_pitch_rad", 0.0)
    if (
        type(posture) not in (float, int)
        or posture not in (0.0, -0.10)
        or (posture and not standing)
    ):
        raise ValueError(
            "Choose neutral or upright trunk posture for a G1 standing reach"
        )
    heading = plan.get("trunk_yaw_rad", 0.0)
    if (
        type(heading) not in (float, int)
        or heading not in (0.0, 0.34906585, 0.52359878)
        or (heading and (not standing or posture))
    ):
        raise ValueError(
            "Choose the neutral stance or a standing 20- or 30-degree left waist turn"
        )
    validated = dict(joint=joint, delta_rad=delta)
    if heading:
        validated["trunk_yaw_rad"] = heading
    if standing:
        validated["kind"] = "standing-inspection"
        if posture:
            validated["trunk_pitch_rad"] = posture
    return validated


def onboard_transfer_feedback(log, requested):
    """Summarize the controller's own sensor-derived readings for its outer author."""
    observations = {}
    color = None
    if not log.is_file():
        return observations
    with log.open() as stream:
        for line in stream:
            row = json.loads(line)
            if row.get("op") == "phase" and row.get("color") in requested:
                color = row["color"]
            if color is None or type(row.get("tick")) is not int:
                continue
            if (
                row["op"] == "jaw observation"
                and row.get("color") == color
                and type(row.get("visible")) is bool
            ):
                observations.setdefault(color, {})["last_wrist_jaw"] = {
                    "tick": row["tick"],
                    "cube_visible": row["visible"],
                }
            elif row["op"] == "table observation" and all(
                type(row.get(key)) in (int, float) and math.isfinite(row[key])
                for key in ("distance_m", "height_m", "angle_rad")
            ):
                observations.setdefault(color, {})["last_rgb_table_rim"] = {
                    key: row[key]
                    for key in ("tick", "distance_m", "height_m", "angle_rad")
                }
    return observations


def measured_feedback(path, meta, output=None):
    previous = json.loads((path / "result.json").read_text())
    parent = path / "controller.json"
    if (
        previous.get("robot") != meta["robot"]
        or previous.get("model_hash") != meta["model_hash"]
        or previous.get("controller_hash") != digest(parent)
    ):
        raise ValueError(
            "The selected run and controller must match the current robot model"
        )
    if previous.get("kind") == "table-transfer":
        # A revision may use the public verdict. World poses and contact geometry stay private.
        verdicts = {
            color: previous["cubes"].get(color, {}).get("passed", False)
            for color in previous["requested"]
        }
        from wheel_support import feedback as wheel_feedback

        parent_plan = json.loads(parent.read_bytes())
        pickup = wheel_feedback(path, previous, parent_plan)
        if parent_plan.get("track_grasp") is True:
            pickup["previous_track_grasp"] = True
        failure = previous.get("last_pickup_observation")
        if failure and failure.get("color") in previous["requested"]:
            if failure.get("stopped_tick") != previous["physics_ticks"]:
                raise ValueError("Stopped pickup packet is from another trial tick")
            sys.path.insert(0, str(ROOT / "tools/aisle-validation"))
            from decision_observations import pickup_feedback

            pickup["stopped_pickup"] = pickup_feedback(path, meta, failure, output)
        return {
            k: previous[k]
            for k in (
                "robot",
                "kind",
                "requested",
                "phase",
                "task_success",
                "controller_hash",
            )
        } | {
            **pickup,
            "settled": verdicts,
            "onboard_observations": onboard_transfer_feedback(
                path / "actions.jsonl", previous["requested"]
            ),
        }
    if previous.get("kind") == "standing-inspection":
        disturbance = previous.get("disturbance") or {}
        return {k: previous[k] for k in (
            "robot", "joint", "requested_delta", "measured_delta", "within_limits",
            "task_success", "controller_hash"
        )} | {
            "bound_task_sha256": previous.get("bound_task_sha256"),
            "standing_measurements": {
                "both_feet_loaded_steps": previous["both_feet_loaded_steps"],
                "scored_steps": previous["steps"],
                "wrist_error_m": previous["wrist_reach"]["max_final_100_error_m"],
                "stable_recovery_s": disturbance.get("recovery_s"),
                "contact_links": disturbance.get("links", []),
                "prior_trunk_pitch_rad": previous.get("trunk_pitch_target_rad", 0.0),
                "prior_trunk_yaw_rad": previous.get("trunk_yaw_target_rad", 0.0),
                "guard_excursion_rad": previous["max_joint_excursion_rad"],
            },
        }
    if previous.get("kind") == "visual-approach":
        return {
            k: previous[k]
            for k in (
                "robot",
                "kind",
                "color",
                "standoff_m",
                "rgb_distance_m",
                "last_state",
                "controller_hash",
            )
        }
    return {
        k: previous[k]
        for k in (
            "robot",
            "joint",
            "requested_delta",
            "measured_delta",
            "within_limits",
            "task_success",
            "fixture",
            "controller_hash",
        )
    }


def octos_controller(prompt, schema, directory, output):
    model = os.environ.get("DOROBOT_OCTOS_MODEL", "deepseek-v4-flash")
    if not model.startswith("deepseek-"):
        raise ValueError("Choose a DeepSeek model for the Octos provider")
    profile = os.environ.get("DOROBOT_OCTOS_PROFILE")
    command = ["octos", "chat"]
    if profile:
        command.extend(["--profile", profile])
    command.extend(
        [
            "--provider",
            "deepseek",
            "--model",
            model,
            "--base-url",
            "https://api.deepseek.com/v1",
            "--api-type",
            "openai",
            "--sandbox",
            "read-only",
            "--ask-for-approval",
            "never",
            "--no-session-persistence",
            "--max-iterations",
            "1",
            "--no-retry",
            "--json",
            "-m",
            prompt
            + "\nReturn exactly one JSON object matching this schema. No markdown or tool calls.\n"
            + json.dumps(schema),
        ]
    )
    with (output / "provider.log").open("w") as log:
        reply = subprocess.run(
            command,
            cwd=directory,
            stdin=subprocess.DEVNULL,
            stdout=subprocess.PIPE,
            stderr=log,
            text=True,
            timeout=150,
        )
    if reply.returncode:
        raise RuntimeError(
            "Octos could not complete DeepSeek inference. Check the selected Octos profile and provider.log"
        )
    envelope = json.loads(reply.stdout)
    actual = envelope.get("model")
    if actual != model:
        raise ValueError("Octos did not report the requested DeepSeek model")
    raw = envelope.get("text")
    if not isinstance(raw, str):
        raise ValueError("Octos returned no text for the requested DeepSeek controller")
    save(output / "provider-response.json", {"model": actual, "text": raw})
    lines = raw.strip().splitlines()
    if (
        len(lines) >= 3
        and lines[0].strip().lower() in ("```", "```json")
        and lines[-1].strip() == "```"
    ):
        raw = "\n".join(lines[1:-1])
    try:
        plan = json.loads(raw)
    except json.JSONDecodeError as exc:
        raise ValueError(
            "DeepSeek returned an unreadable controller. The response is saved in provider-response.json."
        ) from exc
    if (
        not isinstance(plan, dict)
        or set(plan) != set(schema["required"])
        or type(plan["supported"]) is not bool
    ):
        raise ValueError("DeepSeek returned invalid controller fields")
    save(output / "reply.json", plan)
    usage = {
        key: envelope[key]
        for key in ("input_tokens", "output_tokens")
        if type(envelope.get(key)) is int
    }
    return actual, usage


def request_controller(provider, prompt, schema, output, *, camera_input=None, survey_input=None, reasoning_effort=None, skill_model=None, photo_map=False):
    output = output.resolve()
    save(output / "schema.json", schema)
    request = {"provider": provider, "instruction": prompt, "output_schema": schema}
    image_args = []
    if camera_input is not None and survey_input is not None:
        raise ValueError("Choose one image source for this request")
    for role, attachment in (("onboard_input", camera_input), ("survey_photo", survey_input)):
        if attachment is None:
            continue
        request[role] = attachment
        for image in attachment["images"]:
            path = output / image["file"]
            if provider != "codex" or path.parent != output or digest(path) != image["sha256"]:
                label = "Onboard image" if role == "onboard_input" else "Survey photo"
                raise ValueError(f"{label} differs from the requested attachment")
            image_args.extend(["--image", str(path)])
    save(output / "controller-request.json", request)
    model_name = None
    started = time.monotonic()
    usage = {}
    if provider == "octos-deepseek":
        with tempfile.TemporaryDirectory() as empty:
            model_name, usage = octos_controller(prompt, schema, empty, output)
    elif provider == "codex":
        with (
            tempfile.TemporaryDirectory() as empty,
            (output / "provider.log").open("w+", encoding="utf-8", errors="replace") as log,
        ):
            subprocess.run(
                [
                    "codex",
                    "exec",
                    "--ephemeral",
                    "--skip-git-repo-check",
                    "--sandbox",
                    "read-only",
                    *(["--ignore-user-config", "--disable", "shell_tool", "--disable", "apps",
                       "--disable", "plugins",
                       # Use Codex's authenticated HTTPS transport for Skill chat and photo mapping.
                       # The default websocket retries timed out before falling back on this host.
                       "-c", 'model_provider="studio_chat"',
                       "-c", 'model_providers.studio_chat={name="OpenAI",wire_api="responses",requires_openai_auth=true,supports_websockets=false}']
                      if skill_model is not None or photo_map else []),
                    *(["--model", skill_model] if skill_model else []),
                    *(["--model", os.environ["AISLE_SURVEY_CODEX_MODEL"]]
                      if survey_input and os.environ.get("AISLE_SURVEY_CODEX_MODEL") else []),
                    *(["-c", f'model_reasoning_effort="{reasoning_effort}"']
                      if reasoning_effort in ("low", "medium", "high", "xhigh") else []),
                    *image_args,
                    "--output-schema",
                    str(output / "schema.json"),
                    "-o",
                    str(output / "reply.json"),
                    "-",
                ],
                cwd=empty,
                stdout=log,
                stderr=subprocess.STDOUT,
                input=prompt,
                encoding="utf-8",
                check=True,
                creationflags=getattr(subprocess, "CREATE_NO_WINDOW", 0),
                timeout=300 if survey_input else 150,
            )
            log.seek(0)
            for line in log:
                if line.startswith("model: "):
                    model_name = line.removeprefix("model: ").strip()
                    break
    else:
        raise ValueError(f"Unknown controller provider: {provider}")
    save(
        output / "provider-metrics.json",
        dict(
            provider=provider,
            model=model_name,
            wall_seconds=time.monotonic() - started,
            **usage,
        ),
    )
    plan = json.loads((output / "reply.json").read_text(encoding="utf-8"))
    return plan, model_name


def room_for_mobile(args, meta, camera_profile=None):
    room_path = getattr(args, "room_revision", None)
    obstacles, settings = [], {}
    if room_path is not None:
        from room_revision import load_revision
        from run_rgb_approach import scene_recipe

        revision = load_revision(room_path, args.room_hash, scene_recipe(args.seed), meta["model_hash"])
        obstacles = revision["obstacles"]
        settings = dict(revision.get("settings") or {})
    if camera_profile:
        if camera_profile["model_hash"] != meta["model_hash"]:
            raise ValueError("Camera profile belongs to a different robot model")
        for key in ("cameras", "calibration_source", "camera_mount_checks"):
            settings.pop(key, None)
            if key in camera_profile:
                settings[key] = camera_profile[key]
    return obstacles, settings or None


def matches_bound(bound, plan):
    if bound.document["robot"]=="G1":
        reach=bound.document["standing"]
        return plan.get("kind")=="standing-inspection" and plan.get("joint")==reach["joint"] and abs(plan.get("delta_rad",0)-reach["delta_rad"])<1e-7
    return plan.get("kind")=="table-transfer" and plan.get("color_order")==bound.color


def prepare(args, meta):
    path = getattr(args, "camera_profile", None)
    camera_profile = json.loads(path.read_bytes()) if path else None
    if camera_profile and (args.robot != "Nano" or camera_profile["model_hash"] != meta["model_hash"]):
        raise ValueError("Camera calibration belongs to a different model")
    bound = None
    controller_instruction = None
    path = getattr(args, "bound_task", None)
    if path is not None:
        from authored_scene import load

        if getattr(args, "room_revision", None):
            raise ValueError("Choose one scene for this task")
        bound = load(path, getattr(args, "bound_task_sha256", None))
        if bound.document["robot"]!=args.robot:
            raise ValueError("Select the robot pinned by this scene task")
        if (args.robot == "G1" and args.provider != "reference"
                and args.task.strip() not in ("", REFERENCE, bound.document["instruction"])):
            controller_instruction = args.task.strip()
        args.task = bound.document["instruction"]
        raw = path.read_bytes()
        if hashlib.sha256(raw).hexdigest() != bound.sha256:
            raise ValueError("Task changed during preparation")
        (args.out / "bound-task.json").write_bytes(raw)
    observation = None
    feedback = (
        measured_feedback(args.feedback, meta, args.out) if args.feedback else None
    )
    if bound and args.robot == "G1" and feedback and feedback.get("bound_task_sha256") != bound.sha256:
        raise ValueError("Choose a standing trial from this saved G1 task for revision")
    model_name = None
    required_tracking = None
    moving_color = None
    if args.provider == "reference":
        if bound and args.robot=="G1":
            target=bound.document["standing"]
            plan=dict(kind="standing-inspection",joint=target["joint"],delta_rad=target["delta_rad"])
        elif bound:
            plan = dict(kind="table-transfer", color_order=bound.color)
        elif args.task.strip() != REFERENCE:
            raise ValueError(
                "Choose an agent for custom instructions or restore the reference task"
            )
        else:
            plan = dict(joint=meta["allowed_joints"][0], delta_rad=0.10)
    else:
        schema = dict(
            type="object",
            additionalProperties=False,
            required=["joint", "delta_rad", "supported"],
            properties=dict(
                joint=dict(type="string", enum=meta["allowed_joints"]),
                delta_rad=dict(type="number"),
                supported=dict(type="boolean"),
            ),
        )
        prompt = (
            "Translate the instruction into one supported fixed-base simulated shoulder inspection. "
            "Use radians, displacement magnitude 0.03–0.15. Set supported=false for unrelated or ambiguous "
            "tasks. No other motion or tools. Robot: "
            + args.robot
            + ". Joint limits: "
            + json.dumps({j: meta["limits"][j] for j in meta["allowed_joints"]})
            + ". Instruction: "
            + args.task
        )
        if args.robot == "Nano":
            named = bound.color if bound else named_cube_transfer(args.task)
            moving_color = named_cube_transfer(args.task, moving=True)
            if moving_color:
                named = moving_color
                required_tracking = True
            elif named and not (
                feedback
                and (
                    feedback.get("previous_track_grasp") or "stopped_pickup" in feedback
                )
            ):
                required_tracking = False
            schema["properties"].update(
                kind=dict(
                    type="string",
                    enum=(
                        ["table-transfer"]
                        if named
                        else ["joint-inspection", "visual-approach", "table-transfer"]
                    ),
                ),
                color=dict(type="string", enum=["red", "green", "blue"]),
                color_order=dict(type="string", enum=[named] if named else CUBE_ORDERS),
                track_grasp=(
                    dict(type="boolean", enum=[required_tracking])
                    if required_tracking is not None
                    else dict(type="boolean")
                ),
                standoff_m=dict(type="number"),
            )
            schema["required"] += [
                "kind",
                "color",
                "standoff_m",
                "color_order",
                "track_grasp",
            ]
            prompt = (
                "For a table transfer, set track_grasp=true when asked to grasp a moving or sliding cube "
                "or to update the pickup from RGB while the arm descends. For other tasks set track_grasp=false. "
                "Select one Nano capability. For joint-inspection use a fixed-base shoulder "
                "displacement of 0.03–0.15 rad in magnitude, within limits "
                + json.dumps({j: meta["limits"][j] for j in meta["allowed_joints"]})
                + ". For visual-approach use the floating base to approach one named red, green or blue "
                "floor cube and stop 0.40–0.55 metres from it (default 0.45 m). Use only onboard "
                "RGB and encoders. For table-transfer use the left arm to pick floor cubes and place "
                "them on the coffee table. Select named colors in their requested order, or red,green,blue "
                "for all three. This is a development simulation. Other destinations, unspecified "
                "objects, excessive displacements "
                "and other motions are unsupported. Set supported=false for these. Fill unused "
                "fields with legal defaults. Operator instruction: " + args.task
            )
        else:
            schema["properties"]["kind"] = dict(
                type="string", enum=["joint-inspection", "standing-inspection"]
            )
            schema["properties"]["trunk_pitch_rad"] = dict(
                type="number", enum=[0.0, -0.10]
            )
            schema["properties"]["trunk_yaw_rad"] = dict(
                type="number", enum=[0.0, 0.34906585, 0.52359878]
            )
            schema["required"].extend(["kind", "trunk_pitch_rad", "trunk_yaw_rad"])
            prompt = (
                "Set trunk_yaw_rad=0.34906585 for a requested 20-degree left waist turn or 0.52359878 for a 30-degree left waist turn in standing, with neutral pitch. Otherwise select 0.0. "
                "Select trunk_pitch_rad=-0.10 only when the operator explicitly requests an upright trunk "
                "during a standing reach. Otherwise select 0.0. "
                "Select a G1 simulation capability. Use joint-inspection for shoulder inspections by default. "
                "If the operator explicitly asks to stand while holding or tracking a signed shoulder "
                "displacement, select standing-inspection. It uses a free pelvis and a 10 second foot-supported "
                "development trial. For either use one of "
                + json.dumps(meta["allowed_joints"])
                + " with signed displacement 0.03–0.15 rad. Reject walking, external pushes, hardware and "
                "unsupported tasks by setting supported=false. Instruction: "
                + args.task
            )
        if getattr(args, "onboard_context", False):
            if args.robot != "Nano":
                raise ValueError("Onboard scene observation requires the Nano profile")
            sys.path.insert(0, str(ROOT / "tools/aisle-validation"))
            from onboard_scene import CALIBRATION, author_input, capture

            obstacles, settings = room_for_mobile(args, meta, camera_profile)
            public, observation = capture(
                args.out,
                meta,
                args.seed,
                bound.sha256 if bound else getattr(args, "room_hash", None),
                obstacles,
                settings,
                **({"authored": bound} if bound else {}),
            )
            observation["author_input"] = author_input(args.out, observation, args.provider)
            calibration = json.loads((args.out / CALIBRATION).read_bytes())
            prompt += (
                "\nOnboard calibration (pixels and metres, OpenGL camera frame, transform from camera to mount link): "
                + json.dumps(calibration["cameras"])
            )
            if observation["author_input"]["images"]:
                prompt += (
                    "\nThe three attached RGB images are simultaneous head, left-wrist and "
                    "right-wrist exposures, in that order. Use these views with their measured positions."
                )
            prompt += (
                "\nUse the following onboard measurements for metric spatial references. y_left_m increases to the robot's left. distance_m is horizontal range. Select only observed targets and reject unresolvable requests. Sensor observation: "
                + json.dumps(public)
            )
        elif args.robot == "Nano":
            prompt += "\nIf selecting the target requires comparing its current position with others and no onboard measurements are provided, reject the request."
        if args.robot == "Nano" and WRIST_CLEARANCE_OPT_IN.search(args.task):
            schema["properties"]["wrist_clearance"] = dict(type="boolean", enum=[True])
            schema["required"].append("wrist_clearance")
            prompt += " The operator selected experimental wrist clearance. Set wrist_clearance=true for the transfer."
        if feedback and "wheel_support" in feedback:
            schema["properties"]["max_forward_speed_m_s"] = dict(
                anyOf=[
                    dict(type="number", minimum=0.025, maximum=0.13),
                    dict(type="null"),
                ]
            )
            schema["required"].append("max_forward_speed_m_s")
            prompt += (
                "\nFor a Nano table transfer you may revise its positive forward speed limit in metres/second, from 0.025 to 0.13. "
                "Use the recorded support verdict, active commands and operator instruction. Return null to keep the previous forward limit, "
                "or for a different capability. The limit preserves braking, reverse motion, steering and the existing wheel-support test."
            )
        if feedback and "stopped_pickup" in feedback:
            schema["properties"].update(
                association_choice=dict(
                    type="string", enum=["inherit", *GRASP_ASSOCIATIONS]
                ),
                observation_rationale=dict(
                    type="string",
                    description="One short sentence explaining the choice using the captured observations.",
                ),
            )
            schema["required"] += ["association_choice", "observation_rationale"]
            prompt += (
                "\nFor a revised tracked pickup, choose the runtime association rule using the stopped exposure. "
                "all-views-unique-v1 stops if any camera has multiple projected candidates. "
                "wrist-agreement-v1 permits multiple candidates in another camera only when exactly one "
                "is within 0.035 m of the unique left-wrist candidate. Both modes keep the other geometry "
                "and actuator checks. Choose inherit to retain the measured rule, or for a different capability. "
                "Explain your choice from the listed base-frame positions."
            )
        if bound and args.robot=="G1":
            target=bound.document["standing"]
            prompt=(f"The Studio operator selected the G1 standing-reach capability in an authored room. "
                f"The controller must hold its stance and track {target['joint']} by {target['delta_rad']} radians. "
                "The evaluator applies a separate bounded disturbance. The controller does not generate it. "
                "Choose supported=true and kind=standing-inspection when the operator instruction describes this capability. "
                "Choose supported=false if the instruction demands walking, hardware actuation or incompatible motion. "
                "Use zero trunk yaw and neutral trunk pitch for the baseline. "
                "For a revision, consider the measured prior posture, foot support, wrist error and recovery. "
                "An alternate upright pitch is -0.10 rad with zero yaw. A left waist turn of 20 or 30 degrees uses neutral pitch "
                "(trunk_yaw_rad=0.34906585 or 0.52359878). The 30-degree preset previously passed a separate standing fixture. "
                "If the previous posture missed recovery, choose a different supported posture for evaluation. "
                "Keep the requested shoulder target unchanged. The runtime observes encoders and an IMU. "
                f"Saved reach task: {args.task}")
            if controller_instruction:
                prompt += (
                    "\nOperator's controller request: " + controller_instruction
                    + "\nUse the requested supported posture and preserve the saved joint and displacement. "
                    "Reject a request that conflicts with the saved reach."
                )
        elif bound:
            prompt += (
                "\nThe operator selected one "
                + bound.color
                + " cube and a tabletop in Studio. Use this visual cue in the controller. Use only onboard RGB and encoders during execution."
            )
        if feedback:
            prompt += "\nPrevious measured trial to revise: " + json.dumps(feedback)
            save(args.out / "feedback.json", feedback)
        plan, model_name = request_controller(
            args.provider, prompt, schema, args.out,
            **({"camera_input": observation["author_input"]} if observation else {}),
        )
        if plan.get("supported") is not True:
            raise ValueError("Requested task exceeds this controller's capabilities")
        if moving_color and (
            plan.get("kind") != "table-transfer"
            or plan.get("color_order") != moving_color
        ):
            raise ValueError(
                f"The operator requested only the moving {moving_color} cube"
            )
        if (
            required_tracking is not None
            and plan.get("track_grasp", False) is not required_tracking
        ):
            mode = "tracked" if required_tracking else "stationary"
            raise ValueError(f"The named floor-cube transfer requires a {mode} pickup")
        if (plan.get("wrist_clearance") is True) != bool(
            args.robot == "Nano" and WRIST_CLEARANCE_OPT_IN.search(args.task)
        ):
            raise ValueError(
                "The controller must match the operator’s experimental wrist clearance selection"
            )
    if feedback and "wheel_support" in feedback and args.provider != "reference":
        if plan.get("max_forward_speed_m_s") is None:
            plan.pop("max_forward_speed_m_s", None)
            previous_limit = feedback["wheel_support"]["max_forward_speed_m_s"]
            if plan.get("kind") == "table-transfer" and previous_limit != 0.13:
                plan["max_forward_speed_m_s"] = previous_limit
    revision = None
    if feedback and "stopped_pickup" in feedback and args.provider != "reference":
        choice = plan.get("association_choice")
        rationale = plan.get("observation_rationale")
        if (
            choice not in ("inherit", *GRASP_ASSOCIATIONS)
            or not isinstance(rationale, str)
            or not rationale.strip()
        ):
            raise ValueError(
                "A pickup revision requires an association choice and its observation-based rationale"
            )
        before = feedback["stopped_pickup"]["association"]
        if plan.get("kind") == "table-transfer" and plan.get("track_grasp") is True:
            after = before if choice == "inherit" else choice
            plan["grasp_association"] = after
            revision = dict(
                previous_association=before,
                grasp_association=after,
                rationale=rationale.strip(),
                packet_sha256=feedback["stopped_pickup"]["packet_sha256"],
                parent_controller_sha256=feedback["controller_hash"],
            )
        elif choice != "inherit":
            raise ValueError(
                "Only a tracked Nano pickup can change its RGB association method"
            )
    if (
        bound
        and plan.get("kind") == "table-transfer"
        and bound.surface
        and bound.surface["appearance"] == "oak"
    ):
        plan["table_perception"] = OAK_TABLE_PERCEPTION
    validated = validate(plan | {"task": args.task}, meta)
    if bound and not matches_bound(bound,validated):
        raise ValueError("Controller does not match the selected scene task")
    if observation and validated.get("kind") in ("visual-approach", "table-transfer"):
        selected = (
            [validated["color"]]
            if validated["kind"] == "visual-approach"
            else validated["color_order"].split(",")
        )
        if any(public["objects"][color]["status"] != "localized" for color in selected):
            raise ValueError("Onboard cameras could not localize each selected target")
    return dict(
        **validated,
        **(
            {
                "bound_task_sha256": bound.sha256,
                "bound_scene": {
                    k: bound.document["scene"][k] for k in ("id", "revision", "name")
                },
            }
            if bound
            else {}
        ),
        **({"scene_observation": observation} if observation else {}),
        **({"robot_camera_profile": camera_profile} if camera_profile else {}),
        **({"previous_trial": feedback} if feedback else {}),
        **({"revision_instruction" if feedback else "preparation_instruction": controller_instruction}
           if controller_instruction else {}),
        **({"pickup_revision": revision} if revision else {}),
        robot=args.robot,
        task=args.task,
        provider=args.provider,
        **(
            {"policy_model": model_name or "Codex (model unreported)"}
            if args.provider != "reference"
            else {}
        ),
        model_hash=meta["model_hash"],
    )


def simulate(args, meta):
    import numpy as np
    from PIL import Image
    from aisle.sim import nexus_backend as nx
    from importlib.metadata import version

    original = args.controller.read_bytes()
    expected = getattr(args, "controller_sha256", None)
    if expected is not None and hashlib.sha256(original).hexdigest() != expected:
        raise ValueError("Selected controller contents changed before simulation")
    plan = json.loads(original)
    if plan["model_hash"] != meta["model_hash"] or plan["robot"] != args.robot:
        raise ValueError("Controller and robot model differ")
    control = validate(plan, meta)
    experiment_run=getattr(args,"experiment_run",None)
    request=json.loads(experiment_run.read_bytes()) if experiment_run else None
    realized=None
    trace_manifest=None
    if request and not plan.get("bound_task_sha256"):
        raise ValueError("This experiment requires a controller bound to a saved scene")
    bound = None
    bound_sha = plan.get("bound_task_sha256")
    if getattr(args, "bound_task_sha256", None) and args.bound_task_sha256 != bound_sha:
        raise ValueError("Prepare a controller for the selected scene task")
    if bound_sha:
        from authored_scene import load

        if getattr(args, "room_revision", None):
            raise ValueError("The controller is pinned to an authored scene")
        path = args.controller.with_name("bound-task.json")
        if request:
            from experiment import sample,sha,encode
            from experiment_recording import history
            manifest=request["manifest"]
            if manifest["task_sha256"]!=bound_sha or manifest["controller_sha256"]!=hashlib.sha256(original).hexdigest() or manifest["robot_model_sha256"]!=meta["model_hash"] or args.seed!=manifest["seed"]:
                raise ValueError("Experiment inputs differ from the frozen manifest")
            realized=sample(json.loads(path.read_bytes()),request["configuration"],args.seed)
            if sha(encode(realized))!=manifest["sample_sha256"]: raise ValueError("Realized parameters differ from the scheduled inputs")
            save(args.out/"sampled-layout.json",realized)
            if manifest["recording"]["agent_history"]:
                history(args.controller.parent, args.out/"agent-history.jsonl", manifest, plan, request.get("retained_agent_history"))
            if manifest["recording"]["robot_trace"]:trace_manifest=manifest
        bound = load(path, bound_sha,realized)
        if args.robot!=bound.document["robot"] or not matches_bound(bound,control):
            raise ValueError("Saved controller and task bindings differ")
        raw = path.read_bytes()
        if hashlib.sha256(raw).hexdigest() != bound_sha:
            raise ValueError("Task changed during simulation setup")
        (args.out / "bound-task.json").write_bytes(raw)
    if "pickup_revision" in plan:
        revision = plan["pickup_revision"]
        parent = plan.get("previous_trial") or {}
        packet = args.controller.with_name("revision-observation.npz").read_bytes()
        if (
            revision["packet_sha256"] != hashlib.sha256(packet).hexdigest()
            or revision["packet_sha256"]
            != parent.get("stopped_pickup", {}).get("packet_sha256")
            or revision["parent_controller_sha256"] != parent.get("controller_hash")
            or revision["grasp_association"] != control.get("grasp_association")
        ):
            raise ValueError("Pickup revision and retained observation differ")
        (args.out / "revision-observation.npz").write_bytes(packet)
    if "scene_observation" in plan:
        from onboard_scene import bind

        bind(
            args.controller.parent,
            args.out,
            plan["scene_observation"],
            plan["scene_observation"]["layout"] if request else getattr(args, "seed", 0),
            bound_sha or getattr(args, "room_hash", None),
        )
    (args.out / "controller.json").write_bytes(original)
    from visual_profile import validate_profile

    visual_profile = getattr(args, "visual_profile", "original")
    if realized:
        visual_profile=realized["controller"].get("visual_profile",visual_profile)
    validate_profile(visual_profile, plan)
    mobile = control.get("kind") in ("visual-approach", "table-transfer")
    fixture = (
        "floating base, wheel contact under gravity"
        if mobile
        else "fixed-base, zero-gravity inspection"
    )
    standing = control.get("kind") == "standing-inspection"
    impact = args.fixture == "impact" or (standing and bound is not None)
    impact_recipe = getattr(args, "impact_recipe", None)
    if impact_recipe is not None and not (standing and impact):
        raise ValueError("A bounded impact recipe requires a standing G1 impact trial")
    if impact and not standing:
        raise ValueError("Impact fixture requires a G1 standing controller")
    if standing:
        fixture = "floating G1, gravity and loaded feet"
    repo = Path(nx.__file__).resolve().parents[3]
    bundled_revision = repo / "REVISION"
    revision = (
        subprocess.check_output(
            ["git", "-C", str(repo), "rev-parse", "HEAD"], text=True
        ).strip()
        if (repo / ".git").exists()
        else bundled_revision.read_text().strip() if bundled_revision.is_file() else None
    )
    engine = nx._ensure_nexus()
    save(
        args.out / "source.json",
        dict(
            **(
                {
                    "observation_clock": getattr(
                        args, "observation_clock", "simulation"
                    ),
                    "observation_period_s": getattr(args, "observation_period_s", 1),
                }
                if getattr(args, "observations_only", False)
                else {}
            ),
            adapter=nx.__name__,
            controller_sha256=hashlib.sha256(original).hexdigest(),
            aisle_revision=revision,
            backend=engine.backend_name,
            fixture_profile=(
                "standing-impact-development"
                if impact
                else (
                    "standing-development"
                    if standing
                    else "living-room" if mobile else args.fixture
                )
            ),
            adapter_hash=digest(Path(nx.__file__)),
            nexus=version("dimforge-nexus3d"),
            fixture=fixture,
        ),
    )
    if standing:
        from g1_stand import DEFAULT_IMPACT_AIM, simulate as standing_trial

        weights = None
        if "reach_checkpoint" in plan:
            from g1_reach_checkpoint import load

            weights = load(args.controller.parent, plan)
            for name in ("reach-checkpoint.json", "training.json"):
                (args.out / name).write_bytes(
                    (args.controller.parent / name).read_bytes()
                )
        return standing_trial(
            args.out,
            Path(meta["model"]),
            control,
            impact=impact,
            reach_weights=weights,
            impact_aim=getattr(args, "impact_aim", DEFAULT_IMPACT_AIM),
            observations_only=getattr(args, "observations_only", False),
            observation_period_s=getattr(args, "observation_period_s", 1),
            observation_clock=getattr(args, "observation_clock", "simulation"),
            parameters=json.loads(impact_recipe.read_text()) if impact_recipe else None,
            authored=bound, trace_manifest=trace_manifest, sampled=realized,
        ) | dict(
            **(
                {
                    "reach_checkpoint": plan["reach_checkpoint"],
                    "training_dataset": plan["training_dataset"],
                }
                if weights is not None
                else {}
            ),
            robot=args.robot,
            **({"bound_task_sha256":bound.sha256} if bound else {}),
            controller_hash=hashlib.sha256(original).hexdigest(),
            model_hash=meta["model_hash"],
        )
    if mobile:
        sys.path.insert(0, str(ROOT / "tools/aisle-validation"))
        room_objects, room_settings = room_for_mobile(args, meta, plan.get("robot_camera_profile"))
        if realized:
            room_settings=(room_settings or {}) | realized["environment"]

        room_path = getattr(args, "room_revision", None)
        if room_path is not None:
            import shutil

            for artifact in (
                "room.json",
                "reference-image",
                "survey.json",
                "room-preview.rgb",
            ):
                shutil.copyfile(room_path.with_name(artifact), args.out / artifact)
            source = json.loads((args.out / "source.json").read_text())
            save(
                args.out / "source.json",
                source | {"room_revision_sha256": args.room_hash},
            )
        if control["kind"] == "table-transfer":
            from run_rgb_transfer import execute

            result = execute(
                args.out,
                getattr(args, "seed", 0),
                control["color_order"].split(","),
                record=not getattr(args, "observations_only", False),
                live_preview=getattr(args, "live_preview", False),
                observation_progress=getattr(args, "observations_only", False),
                visual_profile=visual_profile,
                rgb_timing=getattr(args, "rgb_timing", "normal"),
                target_motion=getattr(args, "target_motion", "stationary"),
                observation_period_s=getattr(args, "observation_period_s", 1),
                observation_clock=getattr(args, "observation_clock", "simulation"),
                **({"trace_manifest":trace_manifest,"runtime_options":realized["controller"]} if realized else {}),
                room_objects=room_objects,
                **({"authored": bound} if bound else {}),
                room_settings=room_settings,
            )
            return result | dict(
                robot=args.robot,
                fixture="authored-scene" if bound else "living-room",
                **({"bound_task_sha256": bound.sha256} if bound else {}),
                controller_hash=hashlib.sha256(original).hexdigest(),
                model_hash=meta["model_hash"],
                kind=control["kind"],
                room_revision_sha256=getattr(args, "room_hash", None),
                room_obstacles=[b["name"] for b in room_objects],
                **(
                    {"visual_profile": visual_profile}
                    if visual_profile != "original"
                    else {}
                ),
                task_success=result["passed"],
            )
        from run_rgb_approach import trial

        result = trial(
            args.out,
            getattr(args, "seed", 0),
            plan,
            rgb_timing=getattr(args, "rgb_timing", "normal"),
            target_motion=getattr(args, "target_motion", "stationary"),
            observation_clock=getattr(args, "observation_clock", "simulation"),
            observation_period_s=(
                getattr(args, "observation_period_s", 1)
                if getattr(args, "observations_only", False)
                else None
            ),
            room_objects=room_objects,
            room_settings=room_settings,
        )
        return dict(
            **result,
            robot=args.robot,
            fixture="living-room",
            controller_hash=hashlib.sha256(original).hexdigest(),
            model_hash=meta["model_hash"],
            kind=control["kind"],
            task_success=result["passed"],
            room_revision_sha256=getattr(args, "room_hash", None),
            room_obstacles=[b["name"] for b in room_objects],
            color=plan["color"],
            standoff_m=plan["standoff_m"],
        )
    scene = nx._new_scene(
        engine, {"sim": {"dt": 0.01, "gravity": [0, 0, 0]}}, 1, [0.82] * 3
    )
    robot = scene.add_urdf_robot(Path(meta["model"]), args.robot, True)
    if args.robot == "Nano":
        pos, target_z = (0.89, -0.74, 0.69), 0.25
    else:
        pos, target_z = (1.8, -1.4, 1.05), 0.03
    cam = scene.add_camera((480, 320), 44, pos=pos, lookat=(0, 0, target_z))
    scene.build()
    (dof,) = robot.get_joint(control["joint"]).dofs_idx_local
    initial = robot.get_qpos().copy()
    target = initial.copy()
    lo, hi = meta["limits"][control["joint"]]
    if not lo <= initial[dof] + control["delta_rad"] <= hi:
        raise ValueError(
            "Command from measured starting position exceeds the joint limits"
        )
    robot.set_dofs_kp([18 if args.fixture == "compliant" else 28] * robot.n_dofs)
    robot.set_dofs_kv([3] * robot.n_dofs)
    rows = []
    names = [
        name
        for _, name in sorted(
            (i, j.name) for j in robot.joints for i in j.dofs_idx_local
        )
    ]
    if len(names) != len(initial) or len(set(names)) != len(names):
        raise ValueError("Inspection requires one named joint per measured coordinate")
    recording = []
    camera = args.out / "camera"
    record = not getattr(args, "observations_only", False)
    if record:
        camera.mkdir()
    cadence = BackgroundCadence(
        getattr(args, "observation_clock", "simulation"),
        getattr(args, "observation_period_s", 1),
        100,
    )
    in_bounds = True
    for index in range(121):
        target[dof] = initial[dof] + control["delta_rad"] * min(index / 60, 1)
        robot.control_dofs_position(target)
        scene.step()
        measured = robot.get_qpos()
        if not np.isfinite(measured).all():
            raise ValueError("Nonfinite measured robot state")
        in_bounds = in_bounds and bool(lo <= measured[dof] <= hi)
        emit_rgb = not record and cadence.due(index)
        if index % 5:
            if emit_rgb:
                publish_background_rgb(
                    args.out, index, np.asarray(cam.render()[0], dtype=np.uint8)
                )
            continue
        row = dict(
            step=index + 1,
            target_rad=float(target[dof]),
            measured_rad=float(measured[dof]),
        )
        rows.append(row)
        if record:
            recording.append(
                dict(step=index + 1, state=measured.tolist(), action=target.tolist())
            )
        elif not emit_rgb:
            save(args.out / "progress.json", row)
            continue
        rgb = np.asarray(cam.render()[0], dtype=np.uint8)
        image = Image.fromarray(rgb).convert("RGB")
        path = args.out / "frame.tmp"
        image.save(path, "PNG")
        if record:
            (camera / f"{len(rows) - 1:04d}.png").write_bytes(path.read_bytes())
        path.replace(args.out / "frame.png")
        if record:
            tmp = args.out / "preview.tmp"
            tmp.write_bytes(index.to_bytes(4, "big") + image.tobytes())
            tmp.replace(args.out / "preview.rgb")
        else:
            publish_background_rgb(args.out, index, image)
        save(args.out / "progress.json", row)
    save(args.out / "trajectory.json", rows)
    if record:
        save(args.out / "recording.json", dict(joints=names, samples=recording))
    actual = rows[-1]["measured_rad"] - float(initial[dof])
    tolerance = min(0.025, 0.15 * abs(control["delta_rad"]))
    passed = abs(actual - control["delta_rad"]) < tolerance and in_bounds
    return dict(
        robot=args.robot,
        recording=record,
        task_success=passed,
        tolerance_rad=tolerance,
        frames=len(rows),
        steps=121,
        joint=control["joint"],
        measured_delta=actual,
        requested_delta=control["delta_rad"],
        within_limits=in_bounds,
        fixture=args.fixture,
        model_hash=meta["model_hash"],
        controller_hash=hashlib.sha256(original).hexdigest(),
    )


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument(
        "operation",
        choices=[
            "scene",
            "calibrate",
            "prepare",
            "run",
            "export",
            "room",
            "room-draft",
            "room-apply",
            "evaluate",
            "device-preflight",
            "compare-observations",
            "compare-controller",
            "train-reach",
            "train-grasp",
            "fleet",
        ],
    )
    p.add_argument("--robot", choices=MODELS, required=True)
    p.add_argument("--out", type=Path, required=True)
    p.add_argument(
        "--provider",
        choices=["reference", "codex", "octos-deepseek"],
        default="reference",
    )
    p.add_argument("--task", default=REFERENCE)
    p.add_argument("--feedback", type=Path)
    p.add_argument("--controller", type=Path)
    p.add_argument("--controller-sha256", help="Digest of the revision selected in Studio")
    p.add_argument("--previous-packet", nargs=2, metavar=("TRIAL", "TICK"))
    p.add_argument("--current-packet", nargs=2, metavar=("TRIAL", "TICK"))
    p.add_argument("--trial", type=Path)
    p.add_argument("--archive", type=Path)
    p.add_argument("--baseline", type=Path)
    p.add_argument(
        "--device-mode", choices=["loopback", "subscribe"], default="loopback"
    )
    p.add_argument("--device-interface")
    p.add_argument("--dds-domain", type=int, default=0)
    p.add_argument("--dataset", type=Path)
    p.add_argument(
        "--impact-aim",
        choices=["pelvis-v1", "torso-v2", "frontal-torso-v3"],
        default="frontal-torso-v3",
        help="Calibration of the simulated G1 impact",
    )
    p.add_argument(
        "--visual-profile", choices=("original", "compact-v1"), default="original"
    )
    p.add_argument("--onboard-context", action="store_true")
    p.add_argument(
        "--rgb-timing",
        choices=["normal", "intermittent", "disconnected"],
        default="normal",
    )
    p.add_argument(
        "--target-motion",
        choices=["stationary", "slide-positive", "slide-negative"],
        default="stationary",
    )
    p.add_argument("--experiment-run", type=Path)
    p.add_argument("--bound-task", type=Path)
    p.add_argument("--bound-task-sha256")
    p.add_argument("--camera-survey", type=Path)
    p.add_argument("--camera-profile", type=Path)
    p.add_argument("--room-source", type=Path)
    p.add_argument("--room-revision", type=Path)
    p.add_argument("--room-hash")
    p.add_argument("--room-edit")
    p.add_argument("--room-ambient", help="Three space-separated Nexus ambient RGB intensities")
    p.add_argument("--floor-friction", help="Nexus floor friction coefficient")
    p.add_argument(
        "--impact-recipe", type=Path, help="Bounded G1 simulation impact JSON"
    )
    p.add_argument("--seed", type=int, default=0, help="Living-room layout seed")
    p.add_argument(
        "--fixture", choices=["standard", "compliant", "impact"], default="standard"
    )
    p.add_argument(
        "--observations-only",
        action="store_true",
        help="Run live control without recording a camera dataset",
    )
    p.add_argument(
        "--fleet-action",
        choices=[
            "connect",
            "refresh",
            "stream",
            "observations",
            "previous",
            "next",
            "cancel",
            "fetch",
            "watch",
            "sample",
        ],
    )
    p.add_argument("--node", default="local")
    p.add_argument("--job-id")
    p.add_argument(
        "--observation-clock", choices=("simulation", "wall"), default="simulation"
    )
    p.add_argument(
        "--observation-period-s",
        type=observation_seconds,
        choices=(0.5, 1, 2, 5),
        default=1,
    )
    p.add_argument(
        "--live-preview",
        action="store_true",
        help="Stream fresh Nano transfer RGB at up to 30 wall-clock FPS",
    )
    p.add_argument("--reserved", action="store_true", help=argparse.SUPPRESS)
    args = p.parse_args()
    if args.operation == "run":
        if args.observation_clock == "wall" and not args.observations_only:
            p.error("--observation-clock wall requires --observations-only")
        if args.observation_period_s == 0.5 and args.observation_clock != "wall":
            p.error("The 0.5 second observation period requires wall time")
    if args.seed < 0:
        p.error("Scene seed must be nonnegative")
    args.out = args.out.resolve()
    if args.reserved and args.experiment_run is not None:
        expected={"worker.log","manifest.json","sampled-layout.json","request.json"}
        if args.experiment_run.resolve()!=args.out/"request.json" or {p.name for p in args.out.iterdir()}!=expected:
            raise ValueError("Experiment worker needs a newly reserved repetition directory")
        save(args.out/"worker-pid.json",{"pid":os.getpid()})
    elif args.reserved:
        # Studio alone holds the write end. A separate observer can terminate the
        # owned group even while the physics engine blocks inside native code.
        if os.name == "posix":
            if os.getpgrp() != os.getpid():
                raise RuntimeError("Studio workers require their own process group")
            if os.fork() == 0:
                try:
                    os.read(0, 1)
                    os.killpg(os.getpgrp(), signal.SIGKILL)
                finally:
                    os._exit(0)
        if {p.name for p in args.out.iterdir()} != {"worker.log"}:
            raise ValueError("Studio job directory already in use")
    else:
        args.out.mkdir(parents=True, exist_ok=False)
    try:
        if args.operation == "device-preflight":
            if args.trial is None:
                raise ValueError("Select the originating simulation trial")
            from device_preflight import run as device_preflight

            save(args.out / "preflight.json", device_preflight(args))
            return
        if args.operation == "compare-controller":
            from controller_diff import compare, display

            if args.controller is None or not args.controller_sha256:
                raise ValueError("Select a controller in Task first")
            report = compare(args.out.parent, args.robot, args.controller, args.controller_sha256, args.baseline)
            save(args.out / "comparison.json", report | {"display": display(report)})
            return
        if args.operation == "compare-observations":
            from decision_observations import compare

            save(args.out / "observations.json", compare(args))
            return
        if args.operation == "fleet":
            from fleet_bridge import operate

            result = operate(args)
            if result is not None:
                save(args.out / "fleet.json", result)
            return
        if args.operation == "evaluate":
            if args.archive is None:
                raise ValueError(
                    "Choose an evaluation archive beside its preregistered suite.json"
                )
            sys.path.insert(0, str(ROOT / "tools/aisle-validation"))
            if args.baseline is not None:
                from cohort_comparison import compare

                save(args.out / "evaluation.json", compare(args.baseline, args.archive))
                return
            public = args.archive.with_name("suite.json")
            if json.loads(public.read_text()).get("profile") == "g1-standing-reach-v1":
                from g1_reach_suite import verify as verify_g1

                save(
                    args.out / "evaluation.json",
                    verify_g1(args.archive, digest(public)),
                )
                return
            from nano_suite_evidence import verify

            expected = digest(public)
            save(
                args.out / "evaluation.json",
                verify(args.archive, expected, include_trials=True),
            )
            return
        if args.operation == "room-apply":
            if args.robot != "Nano" or args.room_revision is None:
                raise ValueError("Choose a Nano room draft")
            sys.path.insert(0, str(ROOT / "tools/aisle-validation"))
            room_for_mobile(args, describe("Nano"))
            ref = json.loads(args.room_revision.with_name("room-ref.json").read_bytes())
            if ref != {
                "sha256": args.room_hash,
                "revision": args.room_revision.parent.name,
            }:
                raise ValueError("The reviewed draft identity has changed")
            save(args.out / "room-ref.json", ref)
            return
        if args.operation == "room-draft":
            if args.robot != "Nano" or args.room_source is None:
                raise ValueError("Select a Nano reference photo input")
            sys.path.insert(0, str(ROOT / "tools/aisle-validation"))
            from photo_room import draft_room
            from run_rgb_approach import scene_recipe

            draft_room(
                args.room_source.resolve(),
                args.out,
                scene_recipe(args.seed),
                describe("Nano")["model_hash"],
                args.provider,
            )
            return
        if args.operation == "room":
            if args.robot != "Nano":
                raise ValueError("A floor survey requires the Nano living-room profile")
            sys.path.insert(0, str(ROOT / "tools/aisle-validation"))
            from run_rgb_approach import scene_recipe
            from room_revision import import_room

            source = args.room_source
            if source is None and args.room_revision is not None:
                source = args.room_revision.with_name("survey.json")
            if source is None:
                raise ValueError("Choose a room survey JSON file")
            environment = {}
            if args.room_ambient is not None:
                try:
                    tokens = args.room_ambient.split()
                    environment["ambient_rgb"] = [float(v) for v in tokens] if tokens else None
                except ValueError as exc:
                    raise ValueError("Use three ambient intensities from zero to one") from exc
            if args.floor_friction is not None:
                try:
                    value = args.floor_friction.strip()
                    environment["floor_friction"] = float(value) if value else None
                except ValueError as exc:
                    raise ValueError("Choose a floor friction coefficient from zero to two") from exc
            import_room(
                source.resolve(),
                args.out,
                scene_recipe(args.seed),
                args.room_edit,
                parent=args.room_hash if args.room_source is None else None,
                model_sha=describe("Nano")["model_hash"],
                environment=environment or None,
            )
            return
        if args.operation == "train-grasp":
            if args.robot != "Nano" or args.dataset is None or args.trial is None:
                raise ValueError(
                    "Choose an exported Nano table-transfer episode to train"
                )
            from nano_grasp_checkpoint import train

            train(args.dataset, args.trial, args.out)
            return
        if args.operation == "train-reach":
            if args.robot != "G1" or args.dataset is None or args.trial is None:
                raise ValueError("Choose a G1 standing reach episode to train")
            from g1_reach_checkpoint import train

            train(args.dataset, args.trial, args.out)
            return
        if args.operation == "export":
            from replay import export

            save(args.out / "export.json", export(args.trial.resolve(), args.out))
            return
        meta = describe(args.robot)
        save(args.out / "scene.json", meta)
        if args.operation == "calibrate":
            if args.robot != "Nano" or not args.camera_survey:
                raise ValueError("Choose a Nano camera survey JSON file")
            sys.path.insert(0, str(ROOT / "tools/aisle-validation"))
            from room_revision import sensor_settings

            with tempfile.TemporaryDirectory() as unpacked:
                source = camera_survey_file(args.camera_survey, Path(unpacked))
                try:
                    data = json.loads(source.read_bytes())
                except ValueError as exc:
                    raise ValueError(f"The camera survey is not valid JSON ({exc})") from exc
                sheet = {
                    "camera_calibration": data.get("camera_calibration", data)
                    if isinstance(data, dict)
                    else data
                }
                settings = sensor_settings(sheet, source, meta["model_hash"])
            save(args.out / "camera-survey.json", sheet["camera_calibration"])
            save(args.out / "camera-profile.json", settings | {"model_hash": meta["model_hash"]})
            return
        if args.operation == "prepare":
            plan = prepare(args, meta)
            from spec_catalog import selected
            pin = selected(args.out.parent / "spec-skills", args.robot)
            if pin:
                from spec_runtime import lock_selection
                plan["spec_skill"] = lock_selection(pin, args.robot)
            save(args.out / "controller.json", plan)
        elif args.operation == "run":
            plan = json.loads(args.controller.read_bytes())
            if "spec_skill" in plan:
                from spec_runtime import run_skill
                result = run_skill(args, plan)
            else:
                result = simulate(args, meta)
            save(args.out / "result.json", result)
    except Exception as error:
        save(args.out / "error.json", {"message": failure_message(args.operation, error)})
        raise


if __name__ == "__main__":
    main()
