import json
from pathlib import Path
import tempfile
import unittest

import numpy as np

from nano_grasp_scene import GraspScene


def scene_task():
    def asset(name, movable, size):
        center = [0, 0, size[2] / 2]
        return {
            "id": name,
            "revision": 1,
            "physics": {
                "shape": "box",
                "movable": {"value": movable},
                "graspable": {"value": movable},
                "friction": {"value": 0.7},
                "appearance": {"value": "blue"},
                "mass_kg": {"value": 0.045},
            },
            "geometry": {
                "colliders": [{"name": "body", "size_m": size, "center_m": center}],
                "surfaces": []
                if movable
                else [{"name": "top", "size_m": size[:2], "center_m": [0, 0, size[2]]}],
            },
        }

    def instance(name, position):
        return {
            "id": name,
            "name": name,
            "asset": {"id": name, "revision": 1},
            "position_m": position,
            "yaw_deg": 90,
        }

    return {
        "schema": "aisle-studio-task-v2",
        "robot": "Nano",
        "target_objects": ["cube"],
        "target_surfaces": ["bench / top"],
        "placement_offset_m": [0.05, 0],
        "assets": [
            asset("cube", True, [0.04] * 3),
            asset("bench", False, [0.4, 0.3, 0.2]),
        ],
        "scene": {
            "id": "room",
            "revision": 3,
            "name": "Room",
            "registration": {"robot_xy_yaw": [1, 2, 90]},
            "instances": [
                instance("cube", [0.8, 2.3, 0.2]),
                instance("bench", [0.8, 2.3, 0]),
            ],
        },
    }


class SceneInputTest(unittest.TestCase):
    def load(self, doc):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "scene.json"
            path.write_text(json.dumps(doc), encoding="utf8")
            return GraspScene(path)

    def test_rotated_robot_and_surface(self):
        scene = self.load(scene_task())
        np.testing.assert_allclose(scene.pick, [0.3, 0.2, 0.1857])
        np.testing.assert_allclose(scene.place, [0.35, 0.2, 0.1857])

    def test_lift_without_a_destination_preserves_three_dimensions(self):
        task = scene_task()
        task["target_surfaces"] = []
        task["placement_offset_m"] = [0, 0]
        block = task["assets"][0]["geometry"]["colliders"][0]
        block.update(size_m=[0.031, 0.014, 0.030], center_m=[0, 0, 0.015])
        scene = self.load(task)
        self.assertTrue(scene.lift_only)
        np.testing.assert_allclose(scene.size, block["size_m"])
        self.assertIsNone(scene.place)

    def test_goal_off_edge_is_rejected(self):
        task = scene_task()
        task["placement_offset_m"] = [0.195, 0]
        with self.assertRaisesRegex(ValueError, "超出桌面"):
            self.load(task)

    def test_duplicate_target_name_needs_identity(self):
        task = scene_task()
        task["scene"]["instances"][1]["name"] = "cube"
        task["target_surfaces"] = ["cube / top"]
        with self.assertRaisesRegex(ValueError, "唯一"):
            self.load(task)
        task["parameters"] = {"pickup_instance": "cube", "placement_instance": "bench"}
        self.assertEqual(self.load(task).table_id, "bench")


if __name__ == "__main__":
    unittest.main()
