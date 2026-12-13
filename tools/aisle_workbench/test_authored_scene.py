import base64
from copy import deepcopy
import hashlib
import json
from pathlib import Path
import sys
import tempfile
import unittest

from authored_scene import FLOOR_Z, load
from fleet_client import submission
from worker import describe

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from check_bound_pickup import INSTRUCTION, fixture


class AuthoredSceneTests(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.root = Path(temp.name)
        scene, assets = fixture(self.root / "survey")
        self.doc = dict(
            schema="aisle-studio-nano-pickup-v1",
            robot="Nano",
            instruction=INSTRUCTION,
            scene=scene,
            assets=assets,
            pickup="object-red",
            placement=dict(instance="object-oak", surface="Landing area"),
        )
        self.path = self.root / "bound-task.json"

    def compile(self):
        self.path.write_text(json.dumps(self.doc))
        return load(self.path)

    def test_room_registration_projects_bodies_into_robot_start_frame(self):
        original = self.compile()
        self.doc["scene"]["registration"] = dict(robot_xy_yaw=[-0.6, -0.5, 90], fixed_cameras={"wall": [0,0,2,0,90,0]})
        registered = self.compile()
        for before, after in zip(original.specs, registered.specs, strict=True):
            self.assertAlmostEqual(after["position"][0], before["position"][1] + 0.5)
            self.assertAlmostEqual(after["position"][1], -(before["position"][0] + 0.6))
        self.doc["scene"]["registration"]["robot_xy_yaw"][0] = 500
        with self.assertRaisesRegex(ValueError, "outside"):
            self.compile()

    def test_template_room_uses_its_authored_wall_instead_of_default_walls(self):
        self.assertIn("south_wall", {body["name"] for body in self.compile().specs})
        wall = deepcopy(self.doc["assets"][1])
        wall.update(id="asset-template-wall", category="room-template-back")
        wall["physics"]["movable"]["value"] = False
        wall["physics"]["appearance"]["value"] = "neutral"
        wall["geometry"]["surfaces"] = []
        wall["geometry"]["colliders"] = [
            dict(name="body", center_m=[0, 0, 1.3], size_m=[4, 0.05, 2.6])
        ]
        self.doc["assets"].append(wall)
        self.doc["scene"]["instances"].append(
            dict(
                id="object-template-wall",
                name="Back wall",
                asset=dict(id=wall["id"], revision=wall["revision"]),
                position_m=[0, 2.5, 0],
                yaw_deg=0,
                collection="Template room walls",
            )
        )
        self.doc["scene"]["room_m"] = [6, 6]
        compiled = self.compile()
        self.assertEqual(
            {body["name"] for body in compiled.specs if not body.get("instance")},
            {"floor"},
        )
        wall = next(body for body in compiled.specs if body.get("instance") == "object-template-wall")
        self.assertEqual(wall["size"], [4, 0.05, 2.6])

    def test_rotated_table_and_renamed_target_use_pinned_body_ids(self):
        self.doc["scene"]["instances"][0].update(yaw_deg=90.0, position_m=[0, 2, 0])
        self.doc["scene"]["instances"][1]["name"] = "Package seven"
        bound = self.compile()
        leg = next(b for b in bound.specs if b.get("collider") == "leg-0")
        self.assertAlmostEqual(leg["position"][0], 0.36)
        self.assertAlmostEqual(leg["position"][1], 1.34)
        top = next(b for b in bound.specs if b["name"] == bound.tabletop)
        self.assertAlmostEqual(
            top["position"][2] + top["size"][2] / 2, 0.5743 + FLOOR_Z
        )
        self.assertEqual(bound.surface["size_m"], [1.4, 0.8])
        self.assertEqual(bound.surface["appearance"], "oak")
        self.assertEqual(
            next(b for b in bound.specs if b["name"] == bound.cube)["mass_kg"], 0.032
        )

    def test_photo_box_material_reaches_the_simulation(self):
        asset = next(a for a in self.doc["assets"] if a["physics"]["appearance"]["value"] == "red")
        asset["photo_fit"] = dict(kind="box", appearance="red", srgb=[173, 18, 36])
        compiled = self.compile()
        cube = next(body for body in compiled.specs if body["name"] == compiled.cube)
        self.assertEqual(cube["color"], [(v / 255.) ** 2.2 for v in (173, 18, 36)] + [1.0])

    def test_reject_unresolvable_and_obstructed_inputs(self):
        self.doc["assets"][2]["physics"]["appearance"]["value"] = "red"
        with self.assertRaisesRegex(ValueError, "target RGB appearance"):
            self.compile()
        self.doc["assets"][2]["physics"]["appearance"]["value"] = "blue"
        self.doc["scene"]["instances"][2]["position_m"] = [0, 0, 0]
        with self.assertRaisesRegex(ValueError, "start pose"):
            self.compile()
        self.doc["scene"]["instances"].pop()
        self.doc["placement"]["surface"] = "Removed"
        with self.assertRaisesRegex(ValueError, "surface is missing"):
            self.compile()

    def test_fleet_verifies_the_exact_frozen_scene_before_acceptance(self):
        from fleet_worker import payload

        bound = self.compile()
        plan = dict(
            kind="table-transfer",
            color_order="red",
            robot="Nano",
            provider="reference",
            model_hash=describe("Nano")["model_hash"],
            bound_task_sha256=bound.sha256,
        )
        controller = self.root / "controller.json"
        controller.write_text(json.dumps(plan))
        request = submission(controller)
        self.assertIn("bound-task.json", request["files"])
        payload(request)
        request["files"]["bound-task.json"] = base64.b64encode(b"{}").decode()
        with self.assertRaisesRegex(ValueError, "bound scene task changed"):
            payload(request)
