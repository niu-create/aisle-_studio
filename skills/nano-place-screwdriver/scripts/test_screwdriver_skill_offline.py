#!/usr/bin/env python3
"""Self-contained offline verification suite for `nano-place-screwdriver` (portable across any machine)."""
from pathlib import Path
import sys
import unittest

import numpy as np

HERE = Path(__file__).resolve().parent
if str(HERE) not in sys.path:
    sys.path.insert(0, str(HERE))

import octos_tool  # noqa: E402

octos_tool._ensure_runtime_deps()

import drawer_cup_task as dct  # noqa: E402
import probe  # noqa: E402
import screwdriver_rack_task as srt  # noqa: E402


class TestPortableScrewdriverSkill(unittest.TestCase):
    def test_1_self_contained_paths_and_pinned_host_key(self):
        self.assertEqual(octos_tool.CONTROLLER_PY.resolve(), (HERE / "screwdriver_rack_task.py").resolve())
        self.assertTrue((probe.SKILLS / "nano-mobile-grasp" / "scripts" / "mobile_grasp.py").is_file())
        self.assertTrue((dct.SKILLS_ROOT / "nano-clean-trash" / "scripts" / "analytical_ik.py").is_file())
        key = probe._load_verified_host_key()
        self.assertEqual(key.get_name(), "ecdsa-sha2-nistp256")

    def test_2_kinematics_and_coaxial_rack_insertion_within_eeprom(self):
        for dx in (-0.05, 0.0, 0.05):
            for dy in (-0.08, 0.0, 0.08):
                qh, qg, meta = srt.solve_grasp_and_hover_ik_a((dx, dy))
                self.assertEqual(qh[0], qg[0])
                self.assertLessEqual(meta["grasp_ik_err_mm"], 4.0)

        all_kfs = (
            [srt.SCREW_OBS_STANDBY_A, srt.ANCHOR_A_PRE_OPEN_A, srt.ANCHOR_A_GRASP]
            + srt.SCREW_FLUID_APPROACH_TO_HOVER_KFS
            + srt.SCREW_LIFT_AND_SWING_TO_HOVER_KFS
            + srt.SCREW_VERTICAL_INSERT_KFS
            + srt.SCREW_LIFT_STRAIGHT_UP_CLEAR_KFS
            + srt.SCREW_NATURAL_TURN_AND_FOLD_HOME_KFS
        )
        dct.validate_arm_waypoints(all_kfs, arm_side="A", margin=8, max_step_ticks=9999)

        box_lift, trans_hole, ins_kfs, _, _ = srt.build_pitch_compensated_rack_kfs([2086, 2376, 1904, 2798, 2093])
        dct.validate_arm_waypoints(box_lift + trans_hole + ins_kfs, arm_side="A", margin=8, max_step_ticks=9999)


if __name__ == "__main__":
    unittest.main(verbosity=2)
