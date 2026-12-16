"""Offline tests for both Python experiment paths. No worker or simulator required."""
import json
from pathlib import Path
import tempfile
import unittest

from experiment import recorded_frames, recordings, video_requested


class VideoPolicyTests(unittest.TestCase):
    def test_legacy_off_first_and_retry(self):
        config = {"recording": {"robot_trace": True, "agent_history": False}}
        job = {"configuration": config, "repetitions": []}
        self.assertTrue(video_requested(job, {"repetition": 10}))
        config["video_policy"] = dict(mode="first", limit=2)
        self.assertEqual(recordings(config, 1), config["recording"])
        self.assertTrue(video_requested(job, dict(repetition=2, parent_run_id="old")))
        self.assertFalse(video_requested(job, dict(repetition=3)))
        config["record_cameras"] = False
        self.assertFalse(video_requested(job, dict(repetition=1)))

    def test_limit_needs_positive_integer(self):
        for value in (True, 0, -1, 2.5, "1"):
            with self.assertRaises(ValueError):
                recordings({"video_policy": dict(mode="success", limit=value)}, 1)

    def test_success_counts_distinct_recorded_attempts_only(self):
        good = dict(repetition=1, status="completed", outcome={"passed": True},
                    run_id="a", record_video=True, video_frames=2)
        rows = [good, good.copy(), dict(good, run_id="b", status="failed"),
                dict(good, run_id="c", video_frames=0), dict(good, run_id="d", record_video=False)]
        job = dict(configuration={"video_policy": dict(mode="success", limit=2)}, repetitions=rows)
        self.assertTrue(video_requested(job, {}))
        rows.append(dict(good, run_id="new", parent_run_id="a"))
        self.assertFalse(video_requested(job, {}))

    def test_actual_camera_frames(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp)
            result = dict(recording=True, frames=1, kind="table-transfer")
            (path / "recording.json").write_text(json.dumps({"samples": [{}]}))
            for name in ("head", "left_wrist", "right_wrist"):
                self.assertEqual(recorded_frames(path, result), 0)
                camera = path / "camera" / name
                camera.mkdir(parents=True)
                (camera / "0000.png").write_bytes(b"frame")
            self.assertEqual(recorded_frames(path, result), 1)
            (path / "camera" / "0000.png").write_bytes(b"frame")
            self.assertEqual(recorded_frames(path, dict(frames=30, recorded_frames=1)), 1)
            self.assertEqual(recorded_frames(path, dict(frames=1, recording=False)), 0)


if __name__ == "__main__":
    unittest.main()
