"""Synthetic stack checks. No user trials, camera frames or hardware are needed."""
from copy import deepcopy
import unittest

from export_pair import stack_spec, verify_stack
from nano_grasp_scene import FLOOR_Z


class StackEvidenceTests(unittest.TestCase):
    def setUp(self):
        chain = ["放置台", "白色方块", "黑块"]
        self.xy = [.12, -.3]
        self.mission = dict(targets=chain[1:], surfaces=chain[:2],
                            max_stack_offset_m=.01, step_s=.002)
        self.doc = dict(target_objects=chain[1:], target_surfaces=chain[:2],
                        parameters=dict(task_mode="stack_transfer", max_stack_offset_m=.01),
                        assets=[], scene=dict(instances=[]))
        for i, size in enumerate([[.13, .10, .085], [.06]*3, [.03, .02, .03]]):
            asset = dict(id=str(i), revision=1)
            shape = dict(size_m=size, center_m=[0, 0, size[2]/2])
            self.doc["assets"].append(dict(**asset, geometry=dict(colliders=[shape])))
            obj = dict(name=chain[i], asset=asset, yaw_deg=0,
                       position_m=[*self.xy, .05 if i == 2 else 0])
            self.doc["scene"]["instances"].append(obj)
        self.spec = stack_spec(self.doc, self.mission)
        self.result = dict(support_chain=chain, stack_offset_m=0., stack_stable_s=.5,
                           placements=[dict(stable_steps=250, bottom_m=z, final_xy_m=self.xy)
                                       for z in (.085, .145)])
        self.rows = [dict(target=k, phase="settle", finger_contacts=0, supported=True,
                          white_on_platform=True, black_on_white=bool(k),
                          objects=[[*self.xy, FLOOR_Z+z] for z in (.115, .160)])
                     for k in (0, 1) for _ in range(25)]

    def test_moved_platform(self):
        self.assertEqual(self.spec["platform_xy_m"], self.xy)
        self.assertAlmostEqual(self.spec["goal_center_z_m"][1], .160)
        verify_stack(self.rows, self.result, self.mission, self.spec)

    def test_wrong_order(self):
        self.doc["target_objects"].reverse()
        with self.assertRaises(ValueError):
            stack_spec(self.doc, self.mission)

    def test_do_not_trust_summary_alone(self):
        for change in [dict(black_on_white=False), dict(white_on_platform=False),
                       dict(finger_contacts=1), dict(phase="open")]:
            rows = deepcopy(self.rows)
            rows[-4].update(change)
            with self.subTest(change=change), self.assertRaises(ValueError):
                verify_stack(rows, self.result, self.mission, self.spec)

    def test_wrong_height_or_lateral_drift(self):
        for axis in (0, 2):
            rows = deepcopy(self.rows)
            rows[-3]["objects"][1][axis] += .012
            with self.assertRaises(ValueError):
                verify_stack(rows, self.result, self.mission, self.spec)

    def test_short_settle(self):
        with self.assertRaises(ValueError):
            verify_stack(self.rows[:-1], self.result, self.mission, self.spec)


if __name__ == "__main__":
    unittest.main()
