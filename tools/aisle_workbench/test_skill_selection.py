"""Synthetic tests for Studio's Skill picker; never open an existing workspace."""
import hashlib
import json
from pathlib import Path
import tempfile
from unittest.mock import patch
import unittest
import zipfile

import export_grasp_skill as skill


def example(root, name, scene="desk", revision=1, success=True, x=.1, obj="block"):
    trial = root/(name+"-run")
    trial.mkdir()
    doc = {"scene": {"id": scene, "revision": revision, "instances": [
        {"id": "pick", "name": obj, "asset": {"id": "cube"}}]}}
    skill.write(trial/"scene-task.json", doc)
    digest = hashlib.sha256((trial/"scene-task.json").read_bytes()).hexdigest()
    samples = [dict(t=i, phase=p, q=[0]*6, action=[0]*6, finger_contacts=2 if i>=3 else 0,
                    cube_m=[x, 0, .2 if i<3 else .24])
               for i, p in enumerate(("approach", "descend", "close", "lift", "hold"))]
    skill.write(trial/"observations.json", samples)
    skill.write(trial/"result.json", dict(
        kind="nano-right-scene-transfer", robot="Nano", frame="base_link", arm="right",
        task_mode="lift_hold", task_success=success, unexpected_contacts=0,
        binding=dict(frame="base_link", input_sha256=digest, pickup_instance="pick",
                     box_center_m=[x, 0, .2], box_size_m=[.03, .02, .03], box_yaw_rad=0),
        frames=len(samples), final_cube_m=[x, 0, .24], final_hold_s=1, final_lift_m=.04,
        checks=dict(lifted_with_both_fingers=True, within_joint_limits=True,
                    collision_free=True, held_until_end=success)))
    return trial


class SelectionTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.root = Path(self.temp.name)
        self.trial = example(self.root, "current")
        example(self.root, "copy")
        example(self.root, "new", x=.12)
        example(self.root, "other", scene="floor", x=.3)
        example(self.root, "revised", revision=2, x=.32)
        example(self.root, "different", obj="other object")
        example(self.root, "failed", success=False)
        broken = example(self.root, "broken")
        skill.write(broken/"observations.json", [])

    def test_scope(self):
        for mode, n in [("current", 1), ("scene", 2), ("auto", 4)]:
            rows, rejected = skill.scan(self.trial, mode)
            self.assertEqual(rows[0]["run"], self.trial.name)
            records, failures, dup = skill.select_rows(rows, rows[0]["group"])
            self.assertEqual((len(records), len(failures)), (n, 0))
            self.assertEqual(len(dup), int(mode!="current"))
            self.assertNotIn("different-run", [r["run"] for r in records])

    def test_manual(self):
        rows, rejected = skill.scan(self.trial, "manual")
        self.assertEqual([r["run"] for r in rejected], ["broken-run"])
        group = rows[0]["group"]
        self.assertFalse(skill.select_rows(rows, group, set())[0])
        records, failures, dup = skill.select_rows(rows, group, {"other-run", "failed-run", "different-run"}, False)
        self.assertEqual([r["run"] for r in records], ["other-run"])
        self.assertEqual([r["run"] for r in failures], ["failed-run"])
        self.assertEqual(len(skill.select_rows(rows, group, dedup=False)[0]), 5)

    def test_import(self):
        path = self.root/"examples.zip"
        with zipfile.ZipFile(path, "w") as z:
            for f in self.root.glob("*-run/*.json"):
                z.write(f, f.relative_to(self.root))
            z.writestr("current-run/grasp/result.json", "{}")
        for src in (path, self.root):
            rows, rejected = skill.scan(self.trial, "import", src)
            self.assertEqual((len(rows), len(rejected)), (7, 1))
            self.assertEqual(len({r["group"] for r in rows}), 2)
        with zipfile.ZipFile(path, "w") as z:
            z.writestr("../result.json", "{}")
        with self.assertRaises(ValueError):
            skill.scan(self.trial, "import", path)

    def test_preview_is_the_export_input(self):
        rows, rejected = skill.scan(self.trial, "auto")
        group = rows[0]["group"]
        picked = {r["run"] for r in rows}
        expected, failures, dup = skill.select_rows(rows, group, picked, False, True)
        with patch.object(skill, "archive_library") as writer:
            skill.export_selection(self.root/"out", "测试", "auto", rows, rejected, group, picked, False, True)
            library, _, skipped = writer.call_args.args
            self.assertEqual(library["references"], expected)
            self.assertEqual(library["title"], "测试")
            self.assertEqual(library["selection"]["diagnostics"], failures)
            self.assertEqual(library["selection"]["duplicates"], dup)
            self.assertEqual(len(skipped) + len(expected), len(rows) + len(rejected))
            self.assertFalse((self.root/"out").exists())

    def test_name(self):
        with self.assertRaises(ValueError):
            skill.export_selection(self.root/"out", "../bad", "current", [], [], "", set(), True, True)
        self.assertFalse((self.root/"out").exists())


if __name__ == "__main__":
    unittest.main()
