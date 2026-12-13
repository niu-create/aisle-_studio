"""Check constraints at the boundary between agent output and the simulator."""

import os
import subprocess
import sys
import time
import json
from pathlib import Path
import tempfile
import unittest
from types import SimpleNamespace
from unittest.mock import patch

import worker


class InspectionTests(unittest.TestCase):
    def setUp(self):
        self.profile = {
            "robot": "Nano",
            "model_hash": "model",
            "allowed_joints": ["shoulder"],
            "limits": {"shoulder": [-0.08, 0.14]},
        }

    def test_wall_clock_skips_missed_exposures_and_keeps_original_deadlines(self):
        schedule = worker.BackgroundCadence("wall", 1, 100)
        seconds = [0, 0.2, 1.05, 3.7, 3.71, 4.01]
        with patch(
            "worker.time.monotonic_ns", side_effect=[int(s * 1e9) for s in seconds]
        ):
            self.assertEqual(
                [schedule.due(tick) for tick in (1, 100, 101, 103, 200, 501)],
                [True, False, True, True, False, True],
            )
        schedule = worker.BackgroundCadence("simulation", 2, 100)
        self.assertEqual(
            [schedule.due(tick) for tick in (1, 99, 100, 199, 200, 201, 400)],
            [False, False, False, False, True, False, True],
        )

    def test_a_failed_job_names_the_missing_entry_instead_of_a_bare_key(self):
        self.assertEqual(
            worker.failure_message("calibrate", KeyError("resolution")),
            "The camera survey has no 'resolution' entry",
        )
        self.assertEqual(
            worker.failure_message("device-preflight", KeyError("controller_hash")),
            "The selected simulation trial has no 'controller_hash' entry",
        )
        self.assertEqual(
            worker.failure_message("run", ValueError("Target outside the robot joint limits")),
            "Target outside the robot joint limits",
        )

    def test_camera_survey_may_be_a_json_file_or_a_zip_holding_one(self):
        import zipfile

        with tempfile.TemporaryDirectory() as root:
            root = Path(root)
            plain = root / "survey.json"
            plain.write_text('{"model_sha256":"m","source":"bench","cameras":{}}')
            self.assertEqual(worker.camera_survey_file(plain, root / "x"), plain)
            with self.assertRaisesRegex(ValueError, "not found: .*missing.json"):
                worker.camera_survey_file(root / "missing.json", root / "x")

            bundle = root / "survey.zip"
            with zipfile.ZipFile(bundle, "w") as z:
                z.write(plain, "bench/survey.json")
                z.writestr("bench/head.png", b"image")
                z.writestr("__MACOSX/bench/._survey.json", b"fork")
            unpacked = worker.camera_survey_file(bundle, root / "unpacked")
            self.assertEqual(unpacked, root / "unpacked/bench/survey.json")
            self.assertEqual(unpacked.read_bytes(), plain.read_bytes())
            # Landmark images are named relative to the survey, so they travel with it.
            self.assertTrue((unpacked.parent / "head.png").is_file())
            self.assertFalse((root / "unpacked/__MACOSX").exists())

            for name, entries, reason in [
                ("none.zip", {"notes.txt": b"x"}, "holds 0"),
                ("two.zip", {"a.json": b"{}", "b.json": b"{}"}, "holds 2"),
                ("escape.zip", {"../survey.json": b"{}"}, "outside the archive"),
            ]:
                archive = root / name
                with zipfile.ZipFile(archive, "w") as z:
                    for member, body in entries.items():
                        z.writestr(member, body)
                with self.subTest(name), self.assertRaisesRegex(ValueError, reason):
                    worker.camera_survey_file(archive, root / ("out-" + name))
            # A refused archive is not unpacked.
            self.assertEqual(sorted(p.name for p in root.glob("out-*")), [])

    def test_nano_joint_catalog_includes_grippers_and_unbounded_wheels(self):
        model = worker.describe("Nano")
        joints = {joint["name"]: joint for joint in model["joints"]}
        self.assertEqual(len(joints), 17)
        gripper = joints["right_j6_gripper"]
        self.assertEqual(
            gripper["limits"], dict(lower=-0.3, upper=0.8771, velocity=2, effort=1)
        )
        wheels = [joint for joint in joints.values() if joint["type"] == "continuous"]
        self.assertEqual(len(wheels), 3)
        for wheel in wheels:
            self.assertEqual(wheel["limits"], dict(velocity=5.45, effort=1.86))
        with self.assertRaises(ValueError):
            worker.validate(dict(joint=gripper["name"], delta_rad=0.06), model)

    def test_joint_and_displacement_guard(self):
        for joint, delta in [
            ("other", 0.05),
            ("shoulder", 0.0),
            ("shoulder", True),
            ("shoulder", float("nan")),
            ("shoulder", -0.09),
            ("shoulder", 0.16),
        ]:
            with self.subTest(joint=joint, delta=delta), self.assertRaises(ValueError):
                worker.validate(dict(joint=joint, delta_rad=delta), self.profile)
        self.assertEqual(
            worker.validate(dict(joint="shoulder", delta_rad=-0.06), self.profile)[
                "delta_rad"
            ],
            -0.06,
        )

    def test_approach_envelope_and_robot_binding(self):
        plan = dict(kind="visual-approach", color="red", standoff_m=0.45)
        self.assertEqual(worker.validate(plan, self.profile), plan)
        for edit in [
            dict(color="yellow"),
            dict(standoff_m=True),
            dict(standoff_m=0.39),
            dict(standoff_m=float("nan")),
            dict(kind="pick"),
        ]:
            with self.subTest(edit=edit), self.assertRaises(ValueError):
                worker.validate(plan | edit, self.profile)
        with self.assertRaises(ValueError):
            worker.validate(plan, self.profile | {"robot": "G1"})

    def test_standing_shoulder_requires_g1_and_bounded_displacement(self):
        plan = dict(kind="standing-inspection", joint="shoulder", delta_rad=-0.06)
        g1 = self.profile | {"robot": "G1"}
        self.assertEqual(worker.validate(plan, g1), plan)
        with self.assertRaises(ValueError):
            worker.validate(plan, self.profile)
        with self.assertRaises(ValueError):
            worker.validate(plan | {"delta_rad": -0.5}, g1)

    def test_standing_turn_requires_a_supported_angle_and_neutral_pitch(self):
        meta = dict(
            robot="G1", allowed_joints=["shoulder"], limits={"shoulder": [-1, 1]}
        )
        task = dict(kind="standing-inspection", joint="shoulder", delta_rad=-0.08)
        for angle in (0.34906585, 0.52359878):
            self.assertEqual(
                worker.validate(task | {"trunk_yaw_rad": angle}, meta)["trunk_yaw_rad"],
                angle,
            )
        for fields in (
            {"trunk_yaw_rad": 0.6},
            {"trunk_yaw_rad": 0.52359878, "trunk_pitch_rad": -0.10},
            {"trunk_yaw_rad": 0.52359878, "kind": "joint-inspection"},
        ):
            with self.assertRaises(ValueError):
                worker.validate(task | fields, meta)

    def test_upright_trunk_requires_standing_and_the_bounded_target(self):
        meta = self.profile | {"robot": "G1"}
        task = dict(kind="standing-inspection", joint="shoulder", delta_rad=-0.08)
        self.assertNotIn("trunk_pitch_rad", worker.validate(task, meta))
        self.assertEqual(
            worker.validate(task | {"trunk_pitch_rad": -0.1}, meta)["trunk_pitch_rad"],
            -0.1,
        )
        for override in (
            {"trunk_pitch_rad": 0.2},
            {"trunk_pitch_rad": False},
            {"kind": "joint-inspection", "trunk_pitch_rad": -0.1},
        ):
            with self.assertRaises(ValueError):
                worker.validate(task | override, meta)

    def test_tracking_is_opt_in_and_bound_to_a_transfer(self):
        plan = dict(kind="table-transfer", color_order="red", track_grasp=True)
        self.assertEqual(worker.validate(plan, self.profile), plan)
        with self.assertRaisesRegex(ValueError, "tracking"):
            worker.validate(plan | {"kind": "visual-approach"}, self.profile)
        with self.assertRaisesRegex(ValueError, "tracking"):
            worker.validate(plan | {"track_grasp": "true"}, self.profile)

    def test_transfer_forward_speed_bound_includes_existing_controllers(self):
        original = dict(kind="table-transfer", color_order="red")
        self.assertEqual(worker.validate(original, self.profile), original)
        for cap in (0.025, 0.04, 0.13):
            plan = original | dict(max_forward_speed_m_s=cap)
            self.assertEqual(worker.validate(plan, self.profile), plan)
        for cap in (True, None, 0, 0.14, float("nan"), float("inf")):
            with self.assertRaisesRegex(ValueError, "forward speed"):
                worker.validate(
                    original | dict(max_forward_speed_m_s=cap), self.profile
                )
        with self.assertRaisesRegex(ValueError, "forward speed"):
            worker.validate(
                dict(kind="visual-approach", color="red", max_forward_speed_m_s=0.06),
                self.profile,
            )

    def test_dim_table_perception_is_versioned_and_limited_to_nano_transfer(self):
        transfer = dict(kind="table-transfer", color_order="red")
        self.assertNotIn("table_perception", worker.validate(transfer, self.profile))
        revised = transfer | {"table_perception": worker.OAK_TABLE_PERCEPTION}
        self.assertEqual(worker.validate(revised, self.profile), revised)
        for plan in (
            revised | {"table_perception": "unknown"},
            revised | {"kind": "visual-approach"},
        ):
            with self.assertRaisesRegex(ValueError, "perception"):
                worker.validate(plan, self.profile)

    def test_association_requires_tracking_and_a_known_rule(self):
        plan = dict(kind="table-transfer", color_order="red", track_grasp=True)
        for rule in worker.GRASP_ASSOCIATIONS:
            selected = plan | dict(grasp_association=rule)
            self.assertEqual(worker.validate(selected, self.profile), selected)
            with self.assertRaises(ValueError):
                worker.validate(selected | {"track_grasp": False}, self.profile)
        with self.assertRaises(ValueError):
            worker.validate(plan | {"grasp_association": "unchecked"}, self.profile)

    def test_single_named_transfer_binds_saved_and_new_controllers(self):
        for color in ("red", "blue", "green"):
            plan = dict(
                kind="table-transfer",
                task=f"Move the {color} floor cube onto the coffee table.",
            )
            self.assertEqual(
                worker.validate(plan | {"color_order": color}, self.profile)[
                    "color_order"
                ],
                color,
            )
            for wrong in [
                dict(color_order="red,green,blue"),
                dict(kind="visual-approach", color=color),
            ]:
                with self.assertRaisesRegex(ValueError, "operator requested only"):
                    worker.validate(plan | wrong, self.profile)
        for instruction in (
            "Move all three floor cubes onto the coffee table in red, green, blue order.",
            "Move the cube left of the red cube onto the coffee table.",
            "Move the red cube onto the coffee table. Then move the nearest cube.",
        ):
            self.assertIsNone(worker.named_cube_transfer(instruction))

    def test_author_receives_the_named_target_and_an_overbroad_reply_is_rejected(self):
        task = "Please put the green cube on the coffee table."
        args = SimpleNamespace(
            robot="Nano",
            task=task,
            feedback=None,
            provider="octos-deepseek",
            out=Path("."),
        )
        reply = dict(
            supported=True, kind="table-transfer", color_order="red,green,blue"
        )
        with patch.object(
            worker, "request_controller", return_value=(reply, "test-model")
        ) as author:
            with self.assertRaisesRegex(ValueError, "only the green cube"):
                worker.prepare(args, self.profile)
        schema = author.call_args.args[2]
        self.assertEqual(schema["properties"]["color_order"]["enum"], ["green"])
        self.assertEqual(schema["properties"]["kind"]["enum"], ["table-transfer"])
        # An older plan with no instruction still uses the existing action-envelope check.
        self.assertEqual(
            worker.validate(reply, self.profile),
            dict(kind="table-transfer", color_order="red,green,blue"),
        )

    def test_stationary_pickup_is_bound_during_authoring_only(self):
        task = "Move the red floor cube onto the coffee table."
        args = SimpleNamespace(
            robot="Nano",
            task=task,
            feedback=None,
            provider="octos-deepseek",
            out=Path("."),
        )
        reply = dict(
            supported=True, kind="table-transfer", color_order="red", track_grasp=True
        )
        with patch.object(
            worker, "request_controller", return_value=(reply, "test-model")
        ) as ask:
            with self.assertRaisesRegex(ValueError, "stationary pickup"):
                worker.prepare(args, self.profile)
            self.assertEqual(
                ask.call_args.args[2]["properties"]["track_grasp"]["enum"], [False]
            )
            args.task = "Move the sliding red floor cube onto the coffee table."
            self.assertTrue(worker.prepare(args, self.profile)["track_grasp"])
            props = ask.call_args.args[2]["properties"]
            self.assertEqual(props["track_grasp"]["enum"], [True])
            self.assertEqual(props["color_order"]["enum"], ["red"])
            reply["color_order"] = "red,green,blue"
            with self.assertRaisesRegex(ValueError, "only the moving red cube"):
                worker.prepare(args, self.profile)
            reply["color_order"] = "red"
            args.task = task
            with tempfile.TemporaryDirectory() as workspace:
                args.feedback = args.out = Path(workspace)
                prior = {"previous_track_grasp": True}
                with patch.object(worker, "measured_feedback", return_value=prior):
                    self.assertTrue(worker.prepare(args, self.profile)["track_grasp"])
                    self.assertNotIn(
                        "enum", ask.call_args.args[2]["properties"]["track_grasp"]
                    )
        self.assertTrue(
            worker.validate(reply | {"task": task}, self.profile)["track_grasp"]
        )

    def test_experimental_wrist_clearance_requires_an_explicit_positive_selection(self):
        base = "Move the red floor cube onto the coffee table."
        args = SimpleNamespace(
            robot="Nano",
            task=base + " Use experimental wrist clearance.",
            feedback=None,
            provider="codex",
            out=Path("."),
        )
        reply = dict(
            supported=True,
            kind="table-transfer",
            color_order="red",
            wrist_clearance=True,
        )
        with patch.object(
            worker, "request_controller", return_value=(reply, "test-model")
        ) as ask:
            self.assertTrue(worker.prepare(args, self.profile)["wrist_clearance"])
        self.assertEqual(
            ask.call_args.args[2]["properties"]["color_order"]["enum"], ["red"]
        )
        args.task = base + " Do not use experimental wrist clearance."
        with patch.object(
            worker, "request_controller", return_value=(reply, "test-model")
        ):
            with self.assertRaisesRegex(ValueError, "operator"):
                worker.prepare(args, self.profile)
        with self.assertRaisesRegex(ValueError, "requires a Nano"):
            worker.validate(reply | {"wrist_clearance": "yes"}, self.profile)

    def test_transfer_requires_nano_and_a_distinct_color_order(self):
        for order in ["blue", "green,blue,red"]:
            p = dict(kind="table-transfer", color_order=order)
            self.assertEqual(worker.validate(p, self.profile), p)
            with self.assertRaises(ValueError):
                worker.validate(p, self.profile | {"robot": "G1"})
        for invalid in ("red,red", "any", None):
            with self.assertRaises(ValueError):
                worker.validate(
                    dict(kind="table-transfer", color_order=invalid), self.profile
                )

    def test_feedback_is_bound_to_retained_controller_and_robot(self):
        with tempfile.TemporaryDirectory() as root:
            run = Path(root)
            controller = run / "controller.json"
            worker.save(controller, {"joint": "shoulder", "delta_rad": 0.05})
            result = dict(
                robot="Nano",
                model_hash="model",
                controller_hash=worker.digest(controller),
                joint="shoulder",
                requested_delta=0.05,
                measured_delta=0.049,
                within_limits=True,
                task_success=True,
                fixture="standard",
                extra_field="private",
            )
            worker.save(run / "result.json", result)
            public = worker.measured_feedback(run, self.profile)
            self.assertNotIn("extra_field", public)
            self.assertEqual(public["measured_delta"], 0.049)
            with self.assertRaises(ValueError):
                worker.measured_feedback(run, self.profile | {"robot": "G1"})
            controller.write_text(json.dumps({"joint": "other"}))
            with self.assertRaises(ValueError):
                worker.measured_feedback(run, self.profile)

    def test_transfer_revision_gets_per_cube_verdict_without_simulator_pose(self):
        with tempfile.TemporaryDirectory() as directory:
            run = Path(directory)
            worker.save(run / "controller.json", {"kind": "table-transfer"})
            worker.save(
                run / "result.json",
                dict(
                    robot="Nano",
                    model_hash="model",
                    controller_hash=worker.digest(run / "controller.json"),
                    requested=["red", "blue"],
                    phase="carry",
                    task_success=False,
                    kind="table-transfer",
                    cubes={"red": {"passed": True, "final_position_m": [0, 1, 0.56]}},
                ),
            )
            feedback = worker.measured_feedback(run, self.profile)
            self.assertEqual(feedback["settled"], {"red": True, "blue": False})
            self.assertNotIn("final_position_m", json.dumps(feedback))
            (run / "actions.jsonl").write_text(
                "\n".join(
                    json.dumps(row)
                    for row in [
                        dict(op="phase", tick=10, color="blue", name="carry"),
                        dict(
                            op="jaw observation",
                            tick=20,
                            color="blue",
                            visible=False,
                            private_pose=[1, 2, 3],
                        ),
                        dict(
                            op="table observation",
                            tick=30,
                            distance_m=0.34,
                            height_m=0.54,
                            angle_rad=0.02,
                        ),
                    ]
                )
            )
            feedback = worker.measured_feedback(run, self.profile)
            self.assertEqual(
                feedback["onboard_observations"]["blue"]["last_wrist_jaw"],
                {"tick": 20, "cube_visible": False},
            )
            self.assertNotIn("private_pose", json.dumps(feedback))

    def test_octos_accepts_single_fenced_object_and_retains_malformed_reply(self):
        template = {"supported": True, "delta_rad": 0.1, "joint": "shoulder"}
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory)
            for valid, reply in [
                (True, "```json\n" + json.dumps(template) + "\n```"),
                (False, "No plan issued."),
            ]:
                response = json.dumps({"model": "deepseek-v4-flash", "text": reply})
                with patch(
                    "worker.subprocess.run",
                    return_value=subprocess.CompletedProcess([], 0, stdout=response),
                ):
                    if valid:
                        worker.octos_controller(
                            "task", {"required": list(template)}, path, path
                        )
                        self.assertEqual(
                            json.loads((path / "reply.json").read_text()), template
                        )
                    else:
                        with self.assertRaisesRegex(
                            ValueError, "unreadable controller"
                        ):
                            worker.octos_controller(
                                "task", {"required": list(template)}, path, path
                            )
                    self.assertEqual(
                        json.loads((path / "provider-response.json").read_text())[
                            "text"
                        ],
                        reply,
                    )

    def test_octos_rejects_provider_fallback_or_invalid_schema(self):
        template = {"joint": "shoulder", "delta_rad": -0.06, "supported": True}
        schema = {"required": list(template)}
        with tempfile.TemporaryDirectory() as directory:
            for model, plan in [
                ("different-model", template),
                ("deepseek-v4-flash", template | {"extra": 1}),
                ("deepseek-v4-flash", template | {"supported": "yes"}),
            ]:
                result = subprocess.CompletedProcess(
                    [], 0, stdout=json.dumps({"model": model, "text": json.dumps(plan)})
                )
                with (
                    patch("worker.subprocess.run", return_value=result),
                    self.assertRaises(ValueError),
                ):
                    worker.octos_controller(
                        "inspect", schema, directory, Path(directory)
                    )
            self.assertFalse((Path(directory) / "reply.json").exists())

    @unittest.skipUnless(os.name == "posix", "Studio process groups require POSIX")
    def test_lost_studio_pipe_stops_the_worker_and_its_codex_child(self):
        with tempfile.TemporaryDirectory() as root:
            root = Path(root)
            out = root / "job"
            out.mkdir()
            (out / "worker.log").touch()
            child = root / "codex"
            child.write_text('#!/bin/sh\necho $$ > "$AISLE_TEST_PID"\nexec sleep 30\n')
            child.chmod(0o700)
            marker = root / "child.pid"
            process = subprocess.Popen(
                [
                    sys.executable,
                    worker.__file__,
                    "prepare",
                    "--robot",
                    "Nano",
                    "--out",
                    str(out),
                    "--provider",
                    "codex",
                    "--reserved",
                ],
                stdin=subprocess.PIPE,
                stdout=subprocess.DEVNULL,
                stderr=subprocess.DEVNULL,
                start_new_session=True,
                env=os.environ
                | {
                    "PATH": str(root) + os.pathsep + os.environ["PATH"],
                    "AISLE_TEST_PID": str(marker),
                },
            )
            try:
                deadline = time.monotonic() + 8
                while not marker.is_file() and time.monotonic() < deadline:
                    time.sleep(0.05)
                self.assertTrue(marker.exists())
                process.stdin.close()
                self.assertLess(process.wait(timeout=5), 0)
                pid = marker.read_text().strip()
                deadline = time.monotonic() + 3
                while time.monotonic() < deadline:
                    state = subprocess.run(
                        ["ps", "-o", "stat=", "-p", pid], capture_output=True, text=True
                    ).stdout.strip()
                    if not state or state.startswith("Z"):
                        break
                    time.sleep(0.05)
                self.assertTrue(not state or state.startswith("Z"))
                self.assertFalse((out / "controller.json").exists())
            finally:
                if process.poll() is None:
                    os.killpg(process.pid, 9)
                    process.wait()
