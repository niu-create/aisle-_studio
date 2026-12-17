import copy
import json
import math
from pathlib import Path
import tempfile
import unittest

from experiment import draw, recordings, sample, schedule, seeds
from experiment_recording import history
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from check_experiment import experiment_fixture


class ExperimentTests(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)
        self.task, self.config = experiment_fixture(self.root)

    def test_object_variation_switches_and_manual_precedence(self):
        before = copy.deepcopy(self.task)
        cfg = self.config | {"parameters": []}
        original = sample(self.task, cfg, 42)

        def vary(**flags):
            return sample(self.task, cfg | {"object_variation": flags}, 42)

        self.assertEqual(original, vary(position=False, yaw=False))
        with self.assertRaises(ValueError):
            vary(position="false")
        position = vary(position=True)["scene"]["instances"][1]
        yaw = vary(yaw=True)["scene"]["instances"][1]
        red = self.task["scene"]["instances"][1]
        self.assertNotEqual(position["position_m"], red["position_m"])
        self.assertEqual(position["yaw_deg"], red["yaw_deg"])
        self.assertNotEqual(yaw["yaw_deg"], red["yaw_deg"])
        self.assertEqual(yaw["position_m"], red["position_m"])
        self.assertEqual(self.task, before)
        cfg.update(
            pose_edits={"object-red": {"x": 0.81}},
            parameters=[
                dict(
                    name="Yaw",
                    type="number",
                    unit="deg",
                    default=90,
                    binding=dict(kind="yaw", instance="object-red"),
                )
            ],
            active_start_areas=["object-blue"],
        )
        self.task["scene"]["instances"][2]["start_area"] = dict(
            support=None, bounds_m=[[1, 1], [2, 2]]
        )
        self.assertEqual(vary(position=True, yaw=True), sample(self.task, cfg, 42))

    def test_object_variation_keeps_box_top_floor_and_fixed_layout(self):
        from authored_scene import load

        # An object at the edge of a rotated table without an explicit support link.
        scene = self.task["scene"]
        table, red, blue = scene["instances"][:3]
        table["yaw_deg"] = 90
        red.update(position_m=[0.321, 0.2, 0.0], yaw_deg=71)
        blue.update(position_m=[0.37, 1.0, 0.5743], yaw_deg=40)
        path = self.root / "task.json"
        path.write_text(json.dumps(self.task))
        cfg = self.config | {
            "parameters": [],
            "object_variation": dict(position=True, yaw=True),
        }
        job = schedule(cfg, self.task, "t", "c", "r")
        results = set()
        for seed in range(32):
            layout = sample(self.task, job["configuration"], seed)
            self.assertEqual(layout, sample(self.task, cfg, seed))
            load(path, sampled=layout)
            self.assertFalse(layout["materials"])
            items = layout["scene"]["instances"]
            self.assertEqual(items[0], table)
            self.assertEqual(items[3:], scene["instances"][3:])
            for item, base in zip(items[1:3], [red, blue]):
                self.assertLessEqual(
                    math.dist(item["position_m"], base["position_m"]), 0.05
                )
                self.assertEqual(item["position_m"][2], base["position_m"][2])
                self.assertLessEqual(abs(item["yaw_deg"] - base["yaw_deg"]), 15)
            angle = math.radians(items[2]["yaw_deg"])
            extent = 0.02 * (abs(math.cos(angle)) + abs(math.sin(angle)))
            self.assertLessEqual(items[2]["position_m"][0] + extent, 0.4000001)
            results.add(tuple(items[2]["position_m"]))
        self.assertGreater(len(results), 1)

    def test_tight_named_support_keeps_pose_instead_of_overhanging(self):
        table, red = self.task["scene"]["instances"][:2]
        self.task["assets"][0]["geometry"]["surfaces"][0]["size_m"] = [0.04, 0.04]
        red.update(position_m=[0, 1.0, 0.5743], support=self.task["placement"])
        cfg = self.config | {"object_variation": dict(position=True, yaw=True)}
        result = sample(self.task, cfg, 42)
        self.assertEqual(result["scene"]["instances"][:2], [table, red])
        self.assertFalse(result["values"]["Red cube X"]["applied"])

    def test_scene_ranges_are_opt_in_pinned_and_share_binding_conflict_checks(self):
        scene = self.task["scene"]
        scene["rules"] = [
            dict(
                name="Window light", property="ambient", instance=None, range=[0.2, 0.8]
            ),
            dict(
                name="Table grip",
                property="friction",
                instance="object-oak",
                range=[0.3, 0.6],
            ),
            dict(
                name="Chair yaw", property="yaw", instance="chair-left", range=[-10, 10]
            ),
        ]

        def layout(selected):
            return sample(
                self.task,
                self.config | {"parameters": [], "active_scene_rules": selected},
                14,
            )

        self.assertFalse(layout([])["values"])
        first = layout(["Window light"])
        full = layout([r["name"] for r in scene["rules"]])
        self.assertEqual(first["environment"], full["environment"])
        self.assertEqual(
            full["materials"]["object-oak"]["friction"],
            full["values"]["Table grip"]["value"],
        )
        self.assertEqual(full["values"]["Chair yaw"]["source"], "scene_rule")
        self.assertEqual(scene["instances"][-2]["yaw_deg"], 0)
        for active, message in [
            (["unknown"], "absent"),
            (["Window light"] * 2, "once"),
        ]:
            with self.assertRaisesRegex(ValueError, message):
                layout(active)
        scene["rules"].append(
            dict(
                name="Other light", property="ambient", instance=None, range=[0.1, 0.5]
            )
        )
        with self.assertRaisesRegex(ValueError, "Two parameters"):
            layout(["Window light", "Other light"])
        scene["rules"][0]["range"] = [-1, 0.5]
        with self.assertRaisesRegex(ValueError, "room light"):
            layout(["Window light"])
        scene["rules"].append(
            dict(
                name="Chair X", property="x", instance="chair-left", range=[-1.5, -1.0]
            )
        )
        cfg = self.config | {
            "parameters": [],
            "active_scene_rules": ["Chair X"],
            "pose_edits": {"chair-left": {"x": -1.2}},
        }
        with self.assertRaisesRegex(ValueError, "Disable scene range Chair X"):
            sample(self.task, cfg, 14)

    def test_named_start_regions_order_conflicts_and_legacy_layouts(self):
        items = {i["id"]: i for i in self.task["scene"]["instances"]}
        floor = dict(support=None, bounds_m=[[1.8, 1.0], [4.0, 3.0]])
        surface = dict(instance="object-oak", surface="Landing area")
        region = dict(support=surface, bounds_m=[[-0.3, -0.1], [0.05, 0.2]])
        items["object-oak"]["start_area"] = floor
        items["object-oak"]["yaw_deg"] = 37
        items["object-blue"]["start_area"] = region
        baseline = copy.deepcopy(self.task)
        keys = ["object-blue", "object-oak"]

        def realize(enabled, **changes):
            return sample(
                self.task, self.config | changes | {"active_start_areas": enabled}, 42
            )

        self.assertNotIn("placements", realize([]))
        a = realize(keys)
        self.assertEqual(a, realize(keys[::-1]))
        self.assertEqual(
            a["placements"]["object-blue"]["local_xy_m"],
            realize(keys[:1])["placements"]["object-blue"]["local_xy_m"],
        )
        self.assertNotEqual(
            a["placements"]["object-blue"]["position_m"],
            realize(keys[:1])["placements"]["object-blue"]["position_m"],
        )
        self.assertEqual(self.task, baseline)
        with self.assertRaisesRegex(ValueError, "position"):
            realize(keys, pose_edits={"object-blue": {"x": 2}})
        for enabled, error in [(["missing"], "Missing"), (keys * 2, "once")]:
            with self.assertRaisesRegex(ValueError, error):
                realize(enabled)
        region["bounds_m"] = [[0, 0], [0.01, 0.02]]
        with self.assertRaisesRegex(ValueError, "footprint"):
            realize(keys)
        region["bounds_m"] = None
        region["support"] = {"instance": "object-blue", "surface": "top"}
        with self.assertRaisesRegex(ValueError, "cycle"):
            realize(keys)
        region["support"] = surface
        surface["surface"] = "missing"
        with self.assertRaisesRegex(ValueError, "named support"):
            realize(keys)

    def test_repeat_modes_and_effective_switches(self):
        self.assertEqual(seeds(self.config), [42, 43, 44, 45])
        for mode, expected in [
            ("identical", [42] * 4),
            ("explicit", [0, 9, 9, 2**32 - 1]),
        ]:
            cfg = self.config | {"seed_mode": mode, "seeds": [0, 9, 9, 2**32 - 1]}
            self.assertEqual(seeds(cfg), expected)
        self.assertEqual(
            [
                [
                    recordings(self.config, i)[key]
                    for key in ["robot_trace", "agent_history"]
                ]
                for i in range(1, 5)
            ],
            [[False, False], [True, False], [False, True], [True, True]],
        )
        with self.assertRaises(ValueError):
            seeds(self.config | {"seed_mode": "explicit", "seeds": [42]})
        first = schedule(self.config, self.task, "a", "b", "c")
        second = schedule(self.config, self.task, "a", "b", "c")
        self.assertNotEqual(first["batch_id"], second["batch_id"])
        self.assertEqual(len({r["run_id"] for r in first["repetitions"]}), 4)

    def test_realized_parameter_bindings_leave_frozen_scene_unchanged(self):
        base = copy.deepcopy(self.task)
        p = self.config["parameters"][0]
        a = sample(base, self.config, 42)
        params = [
            dict(
                name="lighting",
                type="number",
                unit="1",
                default=0.6,
                range=[0.4, 0.8],
                binding=dict(kind="ambient"),
            ),
            p,
            dict(
                name="surface friction",
                type="number",
                unit="",
                default=0.45,
                binding=dict(kind="friction", instance="object-oak"),
            ),
        ]
        b = sample(base, self.config | {"parameters": params}, 42)
        self.assertEqual(a["scene"], b["scene"])
        self.assertEqual(a["values"]["Chair spacing"], b["values"]["Chair spacing"])
        items = {i["id"]: i for i in a["scene"]["instances"]}
        self.assertAlmostEqual(
            items["chair-right"]["position_m"][0]
            - items["chair-left"]["position_m"][0],
            a["values"]["Chair spacing"]["value"],
        )
        self.assertEqual(base, self.task)
        self.assertEqual(b["materials"], {"object-oak": {"friction": 0.45}})
        self.assertEqual(
            b["environment"]["ambient_rgb"], [b["values"]["lighting"]["value"]] * 3
        )
        for bad in [
            p | {"binding": {}},
            p | {"binding": dict(kind="position", axis="x", instance="missing")},
            p | {"range": [4, 5]},
        ]:
            with self.assertRaises(ValueError):
                sample(base, self.config | {"parameters": [bad]}, 42)

    def test_history_retains_available_exchange_and_scopes_missing_stages(self):
        source = self.root / "source"
        source.mkdir()
        (source / "controller-request.json").write_text(
            json.dumps(
                dict(
                    instruction="use RGB",
                    onboard_input=dict(images=[], measurements_sha256="a" * 64),
                )
            )
        )
        (source / "reply.json").write_text(
            json.dumps(
                {"kind": "table-transfer", "authorization": "should never be included"}
            )
        )
        target = self.root / "agent-history.jsonl"
        history(
            source,
            target,
            dict(run_id="trial", controller_sha256="b" * 64),
            dict(provider="codex", policy_model="model"),
        )
        data = [json.loads(s) for s in target.read_text().splitlines()]
        self.assertEqual(
            [e["event"] for e in data],
            ["tool_result", "prompt", "response", "controller_reused"],
        )
        self.assertNotIn("should never", target.read_text())
        self.assertEqual(data[-1]["data"]["new_model_calls"], 0)
