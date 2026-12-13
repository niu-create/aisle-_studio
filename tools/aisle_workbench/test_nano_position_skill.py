import json
from pathlib import Path
import tempfile
import unittest
from types import SimpleNamespace

import numpy as np
import nano_position_skill as skill


class FeedbackTests(unittest.TestCase):
    def test_training_rejects_wrong_arm_and_excludes_held_out_failures(self):
        root = Path(__file__).resolve().parents[2]
        urdf = root / "data/adora_nano/adora_nano.urdf"
        with tempfile.TemporaryDirectory() as tmp:
            folder = Path(tmp)
            feedback = folder / "real"
            feedback.mkdir()
            trials = []
            for idx in range(8):
                point = [0.08+0.001*(idx%4), 0.10+0.001*(idx//4), 0.229]
                demo = dict(scene_hash=str(idx), pick_m=point, goal_m=point, stages=[
                    dict(phase=k,q_rad=[1.,1.,1.627184,0.,0.038359,0.],duration_s=1)
                    for k in skill.PHASES])
                target=folder/f"{idx:04d}"
                target.mkdir()
                (target/"demo.json").write_text(json.dumps(demo))
                trials.append(dict(id=idx,success=True,scene_hash=str(idx)))
            (folder/"manifest.json").write_text(json.dumps(dict(split="train",successes=8,
                requested=8,seed=23,trials=trials)))
            args=SimpleNamespace(train=folder,feedback=feedback,urdf=urdf,out=folder/"model1.json")
            skill.fit(args)
            old=json.loads(args.out.read_bytes())
            request=skill.predict(old,point,point)
            self.assertEqual(len(request["stages"]),10)
            with self.assertRaises(ValueError):
                skill.predict(old,[1,1,1],point)
            row=dict(demo,**skill.CONTEXT,schema="nano.left.real-trial.v1",trial_id="mock1",
                     outcome="success",split="train",model_version=old["version"],operator_verified=True,
                     angle_unit="rad",joint_names=skill.JOINTS,calibration_id="synthetic-test-fixture")
            row["stages"][0]["q_rad"][0]=1.1
            def write(name,data):
                (feedback/name).write_text(json.dumps(data))
            write("one.json",row)
            write("two.json",dict(row,split="test",trial_id="mock2"))
            write("three.json",dict(row,outcome="failed",trial_id="mock3"))
            args.out=folder/"model2.json"
            skill.fit(args)
            new=json.loads(args.out.read_bytes())
            self.assertEqual(new["real_training_episodes"],1)
            self.assertEqual(new["excluded_real_records"],2)
            self.assertNotEqual(new["version"],old["version"])
            self.assertGreater(skill.predict(new,point,point)["stages"][1]["q_rad"][0],1.)
            write("one.json",dict(row,arm="right"))
            with self.assertRaises(ValueError):
                skill.fit(args)
