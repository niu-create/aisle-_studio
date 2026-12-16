"""Current-record exports use only synthetic run data in a temporary directory."""
import hashlib
import json
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest
import zipfile

from export_grasp_skill import export_current, write
from run_reference import lookup


class RunReferenceTests(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.base = Path(tmp.name)
        self.trial = self.base / "1-Nano-run"
        self.trial.mkdir()

    def export(self, **data):
        write(self.trial / "result.json", dict(task_success=True, video_frames=0, **data))
        receipt = export_current(self.trial, self.base / "out")
        self.assertEqual((receipt["count"], receipt["skipped"]), (1, 0))
        with zipfile.ZipFile(receipt["archive"]) as z:
            self.assertIsNone(z.testzip())
            self.assertFalse(any(p.endswith((".png", ".mp4")) for p in z.namelist()))
            z.extractall(self.base)
        return self.base / Path(receipt["archive"]).stem

    def test_cylinder_without_video_or_frame_field(self):
        rows = [dict(phase=phase, q=[i], action=[i + 1]) for i, phase in
                enumerate(("stop", "carry", "stop", "settle"))]
        write(self.trial / "observations.json", rows)
        write(self.trial / "mission.json", dict(joint_names=["joint"], goals_xy_m=[[0, -.3]]))
        folder = self.export(task_mode="cylinder_into_box", frames=4, inside=True)
        overview = lookup(folder, {})
        self.assertIs(overview["execution_authorized"], False)
        ref = overview["reference"]
        self.assertEqual([x["phase"] for x in ref["phases"]], [r["phase"] for r in rows])
        self.assertEqual(ref["mission"]["goals_xy_m"], [[0, -.3]])
        self.assertEqual(lookup(folder, {"start": 3})["samples"], rows[-1:])
        p = subprocess.run([sys.executable, "-I", str(folder / "runtime/skill.py"), "--octos"],
                           input=b'{"start":1,"count":2}', capture_output=True, check=True)
        reply = json.loads(p.stdout)
        self.assertIs(reply["success"], True)
        self.assertEqual(json.loads(reply["output"])["samples"], rows[1:3])
        for bad in ({"start": -1}, {"start": True}, {"start": 4}, {"start": 0, "count": 26}, {"move": 1}):
            with self.assertRaises(ValueError):
                lookup(folder, bad)
        write(folder / "samples.json", [])
        with self.assertRaisesRegex(ValueError, "checksum"):
            lookup(folder, {"start": 0})

    def test_pair_keeps_actual_goals_and_observations(self):
        goals = [[.52, .55], [.42, -.46]]
        write(self.trial / "mission.json", dict(goals_xy_m=goals))
        write(self.trial / "observations.json", [dict(phase="transit", target=1)])
        write(self.trial / "trajectory.json", [dict(measured_rad=0)])
        folder = self.export(task_mode="pair_transfer", placement="two_fixed_floor_targets")
        ref = lookup(folder, {})["reference"]
        self.assertEqual(ref["mission"]["goals_xy_m"], goals)
        self.assertEqual(ref["sample_source"], "observations.json")

    def test_other_success_and_recording(self):
        write(self.trial / "recording.json", dict(joints=["j"], samples=[dict(state=[1])]))
        folder = self.export(robot="other", task_mode="../../unseen", joint="j")
        self.assertEqual(folder.parent, self.base)
        self.assertEqual(lookup(folder, {"start": 0})["samples"], [dict(state=[1])])

    def test_result_only_success_makes_no_trajectory_claim(self):
        folder = self.export()
        self.assertEqual(lookup(folder, {})["reference"]["sample_count"], 0)
        self.assertFalse((folder / "samples.json").exists())

    def test_failures_never_export(self):
        for status in (False, "true", 1, None):
            write(self.trial / "result.json", dict(task_success=status))
            with self.assertRaisesRegex(ValueError, "successful"):
                export_current(self.trial, self.base / "out")
        self.assertFalse((self.base / "out").exists())

    def test_scene_mismatch_is_rejected(self):
        write(self.trial / "scene-task.json", {"scene": {"revision": 3}})
        with self.assertRaisesRegex(ValueError, "Checksum"):
            self.export(source_sha256=hashlib.sha256(b"original").hexdigest())

    def test_existing_verified_grasp_keeps_original_tool(self):
        from test_skill_selection import example
        trial = example(self.base, "grasp")
        receipt = export_current(trial, self.base / "out")
        with zipfile.ZipFile(receipt["archive"]) as z:
            manifest = json.loads(z.read(next(f for f in z.namelist() if f.endswith("/manifest.json"))))
            self.assertTrue(manifest["tools"][0]["name"].startswith("grasp_reference_"))


if __name__ == "__main__":
    unittest.main()
