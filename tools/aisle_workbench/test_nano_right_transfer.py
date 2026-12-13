"""Physical acceptance checks for the fixed Nano workcell."""

import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

import nano_right_transfer as transfer
from nano_grasp_scene import GraspScene
from test_nano_grasp_scene import scene_task

MODEL = Path(__file__).resolve().parents[2] / "data/adora_nano"


class TransferTest(unittest.TestCase):
    def exercise_hold(self, out, drop=False):
        task = scene_task()
        task.update(target_surfaces=[], placement_offset_m=[0, 0])
        task["scene"].pop("registration")
        cube, support = task["scene"]["instances"]
        cube.update(position_m=[0.3, -0.34, 0.27], yaw_deg=0)
        support.update(position_m=[0.3, -0.34, 0.07], yaw_deg=0)
        target, bench = task["assets"]
        target["physics"]["mass_kg"]["value"] = 0.02
        target["geometry"]["colliders"][0].update(size_m=[0.031, 0.014, 0.030],
                                                  center_m=[0, 0, 0.015])
        bench["geometry"]["colliders"][0]["size_m"][:2] = [0.162, 0.17]
        path = out / "scene.json"
        path.write_text(json.dumps(task), encoding="utf8")
        scene = GraspScene(path)
        step = transfer.mj.mj_step

        def disturb(model, data):
            # Disturb the final hold after an unsupported lift has already succeeded.
            if drop and data.time >= 6.38:
                data.xfrc_applied[model.body("cube").id, 0] = 12.
            step(model, data)

        with patch.object(transfer.mj, "mj_step", disturb):
            return transfer.run(MODEL, out, video=False, scene=scene)

    def test_start_pose_matches_each_arm(self):
        for arm in ("left", "right"):
            with self.subTest(arm=arm):
                model, _ = transfer.recipe(MODEL, arm=arm)
                data = transfer.mj.MjData(model)
                data.qpos[:6] = transfer.folded_start(model, arm)
                transfer.mj.mj_forward(model, data)
                wrist = data.body(f"{arm}_wrist_housing").xpos
                height = data.site("tcp").xpos[2] - wrist[2]
                if arm == "left":
                    self.assertGreater(height, 0.095)
                else:
                    self.assertAlmostEqual(height, -0.096951, places=5)
                    self.assertTrue((data.qpos[:6] >= model.jnt_range[:6, 0]).all())
                    self.assertTrue((data.qpos[:6] <= model.jnt_range[:6, 1]).all())

    def test_rectangular_box_held_until_end(self):
        with tempfile.TemporaryDirectory() as tmp:
            out = Path(tmp)
            result = self.exercise_hold(out)
            self.assertTrue(result["task_success"], result)
            self.assertEqual(result["final_hold_s"], 1.0)
            self.assertEqual(json.loads((out / "task.json").read_bytes())["schema"],
                             "nano.scene-box-lift-hold.v1")

    def test_drop_at_end_fails_even_after_successful_lift(self):
        with tempfile.TemporaryDirectory() as tmp:
            out = Path(tmp)
            result = self.exercise_hold(out, drop=True)
            self.assertTrue(result["checks"]["lifted_with_both_fingers"])
            self.assertFalse(result["checks"]["held_until_end"])
            self.assertFalse((out / "handoff.zip").exists())

    def test_reachable_cube_is_picked_and_delivered(self):
        with tempfile.TemporaryDirectory() as tmp:
            out = Path(tmp)
            result = transfer.run(MODEL, out, video=False)
            self.assertTrue(all(result["checks"].values()))
            self.assertTrue((out / "handoff.zip").is_file())
            self.assertEqual(
                json.loads((out / "task.json").read_bytes())["joint_order"],
                transfer.NAMES,
            )

    def test_left_arm_lift_uses_its_own_model_and_limits(self):
        fixture = Path(__file__).with_name("fixtures") / "nano_left_lift.json"
        scene = GraspScene(fixture)
        with tempfile.TemporaryDirectory() as tmp:
            out = Path(tmp)
            result = transfer.run(MODEL, out, video=False, scene=scene, arm="left")
            self.assertTrue(result["task_success"], result)
            task = json.loads((out / "task.json").read_bytes())
            self.assertEqual(task["arm"], "left")
            self.assertTrue(all(n.startswith("left_") for n in task["joint_order"]))
            self.assertEqual(len(json.loads((out / "observations.json").read_bytes())), result["frames"])
            for j in (2, 4):
                positions = [stage["simulation_reference_q_rad"][j] for stage in task["stages"]]
                self.assertLess(max(positions) - min(positions), 1e-8)

    def test_empty_grasp_cannot_be_delivered(self):
        recipe = transfer.recipe

        def misplaced(folder):
            model, limits = recipe(folder)
            model.qpos0[model.joint("cube_free").qposadr[0]] += 0.060
            return model, limits

        with (
            tempfile.TemporaryDirectory() as tmp,
            patch.object(transfer, "recipe", misplaced),
        ):
            out = Path(tmp)
            result = transfer.run(MODEL, out, video=False)
            self.assertFalse(result["task_success"])
            self.assertFalse(result["checks"]["lifted_with_both_fingers"])
            self.assertFalse((out / "handoff.zip").exists())


if __name__ == "__main__":
    unittest.main()
