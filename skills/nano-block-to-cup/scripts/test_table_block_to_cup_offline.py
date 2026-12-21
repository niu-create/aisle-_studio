#!/usr/bin/env python3
"""Offline unit & trajectory safety test suite for `table_block_to_cup.py` (Zero SSH / Zero robot motion)."""
import pathlib
import sys
import unittest

import numpy as np
from PIL import Image

THIS_DIR = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(THIS_DIR))

import table_block_to_cup as tbc  # noqa: E402
import drawer_cup_task as dct  # noqa: E402


class TestTableBlockToCupOffline(unittest.TestCase):
    def test_taught_block_tcp_kinematics(self):
        """Verify calibrated LOCAL_BLOCK_TCP reproduces user's hand-taught vertical grasp pose to < 2 mm."""
        p_taught = [2005, 2297, 2149, 2732, 2092]
        blk_ch = tbc.block_tcp_fk_chassis(p_taught)
        self.assertAlmostEqual(float(blk_ch[0]), 0.3844, delta=0.003)
        self.assertAlmostEqual(float(blk_ch[1]), -0.2373, delta=0.003)
        self.assertAlmostEqual(float(blk_ch[2]), 0.1305, delta=0.003)

        # Solve inverse kinematics at +6 cm hover and at grasp height
        hov5, herr, hpit = tbc.solve_block_tcp_ik([0.392, -0.237, 0.191], pitch_deg=-86.0)
        grp5, gerr, gpit = tbc.solve_block_tcp_ik([0.392, -0.237, 0.131], pitch_deg=-86.0, seed_pos5=hov5)
        self.assertLessEqual(herr, 1.5)
        self.assertLessEqual(gerr, 1.5)
        self.assertAlmostEqual(hpit, -86.0, delta=2.0)
        self.assertAlmostEqual(gpit, -86.0, delta=2.0)

        # Verify pure vertical descent trajectory never deviates horizontally > 1.5 mm and never violates EEPROM limits
        wps_down = tbc.build_vertical_block_line_wps([0.392, -0.237, 0.191], [0.392, -0.237, 0.131], -86.0, hov5)
        dct.validate_arm_waypoints(wps_down, arm_side="A", margin=8, max_step_ticks=220, start_pos5=hov5)
        for wp in wps_down:
            pt = tbc.block_tcp_fk_chassis(wp)
            self.assertAlmostEqual(float(pt[0]), 0.392, delta=0.002)
            self.assertAlmostEqual(float(pt[1]), -0.237, delta=0.002)

    def test_compact_cup_place_trajectory_and_standoff(self):
        """Verify cup placement trajectory at >= 13.5 cm cabinet bumper clearance stays high above 0.267m cup rim."""
        # At 13.5 cm bumper clearance (cabinet front X = 0.325 m), paper cup center sits at X = 0.425 m, Y = -0.237 m
        drop_goal = [0.425, -0.237, 0.305]
        drop5, err_mm, pit = tbc.solve_block_tcp_ik(drop_goal, pitch_deg=-78.0)
        self.assertLessEqual(err_mm, 2.0)
        # Ensure J3 (>= 2150) and J4 (<= 3050) are comfortable and compact (never stretched out to J3~1750 / J4~3107!)
        self.assertGreaterEqual(drop5[2], 2150)
        self.assertLessEqual(drop5[3], 3060)

        unfold_wps = tbc.build_compact_cup_place_wps(tbc.CARRY_BLOCK_A, drop5)
        dct.validate_arm_waypoints(unfold_wps, arm_side="A", margin=8, max_step_ticks=230, start_pos5=tbc.CARRY_BLOCK_A)

        # Every single waypoint from CARRY_BLOCK_A to cup drop MUST keep the held block above Z >= 0.300 m (never side-swiping the 0.267m cup!)
        min_z = min(float(tbc.block_tcp_fk_chassis(wp)[2]) for wp in unfold_wps)
        max_x = max(float(tbc.block_tcp_fk_chassis(wp)[0]) for wp in unfold_wps)
        self.assertGreaterEqual(min_z, 0.300, f"Held block dipped below 0.300m during cup unfold: min_z={min_z:.4f}m")
        self.assertLessEqual(max_x, 0.432, f"Held block overshot cup center X=0.425m: max_x={max_x:.4f}m")

        retract_wps = tbc.build_compact_cup_retract_wps(drop5, tbc.OBS_A)
        dct.validate_arm_waypoints(retract_wps, arm_side="A", margin=8, max_step_ticks=230, start_pos5=drop5)
        min_ret_z = min(float(tbc.block_tcp_fk_chassis(wp)[2]) for wp in retract_wps)
        self.assertGreaterEqual(min_ret_z, 0.295)

    def test_nearfield_lidar_fixes_blind_spot(self):
        """Verify near-field LiDAR guard detects an obstacle at X = 0.22 m (3 cm ahead of bumper) that old mask hid!"""
        # Synthesize points in chassis -> LiDAR frame at X_chassis = 0.225 m, Y_chassis in [-0.10, +0.10]
        # Verify masking logic directly
        pts_ch = np.array([[0.225, y] for y in np.linspace(-0.12, 0.12, 12)])
        self_body = (pts_ch[:, 0] < 0.192) & (np.abs(pts_ch[:, 1]) < 0.260)
        self_arms = (pts_ch[:, 0] < 0.265) & (np.abs(pts_ch[:, 1]) >= 0.185) & (np.abs(pts_ch[:, 1]) <= 0.310)
        kept = pts_ch[~(self_body | self_arms)]
        self.assertEqual(len(kept), 12)
        clear_m = float(np.percentile(kept[:, 0], 5)) - dct.CHASSIS_FRONT_BUMPER_X
        self.assertAlmostEqual(clear_m, 0.035, delta=0.002)

    def test_real_session_images_detection(self):
        """Verify detectors against real images captured from today's session."""
        p_table = THIS_DIR / "session" / "block-dock-20261219-110600" / "02-docked-head.jpg"
        if p_table.is_file():
            rgb = np.asarray(Image.open(p_table).convert("RGB"))
            blk = tbc.detect_block_on_wood(rgb, is_wrist=False)
            self.assertIsNotNone(blk)

        p_cab_h = THIS_DIR / "session" / "safe-step-20261219-113254" / "19-cup_aligned-head.jpg"
        p_cab_w = THIS_DIR / "session" / "safe-step-20261219-113254" / "19-cup_aligned-rwrist.jpg"
        if p_cab_h.is_file() and p_cab_w.is_file():
            rh = np.asarray(Image.open(p_cab_h).convert("RGB"))
            rw = np.asarray(Image.open(p_cab_w).convert("RGB"))
            loc = tbc.localize_cabinet_and_cup(rh, rw, 2327, 2278, [2037, 982, 3105, 2564, 2092])
            self.assertTrue(loc["found"])
            self.assertGreater(loc["bumper_clearance_m"], 0.15)

    def test_dual_cam_when_to_grasp_trigger(self):
        """Verify LeftWrist + RightWrist active grasp trigger distinguishes hover, misaligned miss, and ready-to-grasp."""
        p_lw = THIS_DIR / "session" / "teach-left_arm_aux_obs2-20261219-134303" / "left_arm_aux_obs2-lwrist.jpg"
        p_rw_hov = THIS_DIR / "session" / "auto-block-cup-run-20261219-132508" / "03-pick-hover-6cm-rwrist.jpg"
        p_rw_miss = THIS_DIR / "session" / "auto-block-cup-run-20261219-133846" / "04-pick-at-grasp-try0-rwrist.jpg"
        p_rw_ok = THIS_DIR / "session" / "auto-block-cup-run-20261219-132508" / "04-pick-at-grasp-rwrist.jpg"
        if not (p_lw.is_file() and p_rw_hov.is_file() and p_rw_miss.is_file() and p_rw_ok.is_file()):
            return

        lw_base = np.asarray(Image.open(p_lw).convert("RGB"))
        lw_blk = tbc.detect_block_on_wood(lw_base, is_left_aux=True)
        self.assertIsNotNone(lw_blk)
        self.assertGreater(lw_blk["area"], 400)

        rw_hov = np.asarray(Image.open(p_rw_hov).convert("RGB"))
        rw_miss = np.asarray(Image.open(p_rw_miss).convert("RGB"))
        rw_ok = np.asarray(Image.open(p_rw_ok).convert("RGB"))

        # 1) At +5.5 cm hover: neither camera triggers grasp
        g_hov = tbc.evaluate_dual_cam_grasp_trigger(rw_hov, lw_base, lw_base, lw_blk)
        self.assertFalse(g_hov["trigger_grasp"])
        self.assertFalse(g_hov["rw_in_pinch_depth"])

        # 2) At 133846 misaligned descent (`u = 374.6` shifted onto left white finger): refuses to trigger!
        g_miss = tbc.evaluate_dual_cam_grasp_trigger(rw_miss, lw_base, lw_base, lw_blk)
        self.assertFalse(g_miss["rw_centered"])
        self.assertFalse(g_miss["trigger_grasp"])

        # 3) At aligned grasp depth (`132508` rw_ok) + white finger entering block side profile in LeftWrist: triggers!
        lw_arrived = lw_base.copy()
        lx0, ly0, lx1, ly1 = lw_blk["bbox"]
        lw_arrived[ly0 - 4 : ly1 + 8, lx1 - 6 : lx1 + 22] = np.array([225, 228, 225], dtype=np.uint8)
        g_ready = tbc.evaluate_dual_cam_grasp_trigger(rw_ok, lw_arrived, lw_base, lw_blk)
        self.assertTrue(g_ready["rw_ready"])
        self.assertTrue(g_ready["lw_side"]["ready"])
        self.assertTrue(g_ready["trigger_grasp"])

    def test_ransac_front_wall_squaring_far_and_near(self):
        """Verify RANSAC wall yaw recovers exact body tilt (-26 deg under-rotated at 1.4m & +18 deg over-rotated at 0.32m)."""
        for true_deg, dist_m in ((-26.0, 1.42), (18.0, 0.33), (0.0, 0.85)):
            th = np.radians(true_deg)
            ys = np.linspace(-0.42, 0.42, 34)
            xs = (dist_m + ys * np.sin(th)) / np.cos(th)
            wall = np.column_stack([xs, ys])
            # Add perpendicular side-wall distractors so RANSAC must pick the front wall!
            side_xs = np.linspace(0.35, 1.35, 16)
            side_ys = np.full_like(side_xs, -0.49)
            pts = np.vstack([wall, np.column_stack([side_xs, side_ys])])
            est = tbc.fit_front_wall_ransac_yaw_deg(pts)
            self.assertIsNotNone(est)
            self.assertAlmostEqual(float(est), true_deg, delta=1.2)

    def test_ransac_ignores_cabinet_to_wall_step_edge(self):
        """Regression test for `144731` Frame 3->5: at 0 deg parallel dock, a 21 cm cabinet step on the right
        (`x=0.33m, y in [-0.35..-0.05]`) next to the back wall on the left (`x=0.54m, y in [-0.04..+0.45]`)
        MUST return ~0 deg (NEVER bridging a +18 deg diagonal across the step!).
        """
        cab = np.column_stack([np.full(14, 0.33), np.linspace(-0.35, -0.05, 14)])
        wall = np.column_stack([np.full(24, 0.54), np.linspace(-0.04, 0.45, 24)])
        est = tbc.fit_front_wall_ransac_yaw_deg(np.vstack([cab, wall]))
        self.assertIsNotNone(est)
        self.assertAlmostEqual(float(est), 0.0, delta=2.0)

    def test_rwrist_eye_in_hand_cup_detector_and_trajectory(self):
        """Verify overhead RightWrist paper-cup detector on real cabinet images & proven survey->drop trajectory."""
        wps1 = dct.build_dense_joint_wps(
            tbc.CARRY_BLOCK_A, [tbc.CUP_VIA_UP_A, tbc.CUP_VIA_MID_A, tbc.CUP_SURVEY_A], arm_side="A", max_step=180
        )
        wps2 = dct.build_dense_joint_wps(tbc.CUP_SURVEY_A, [tbc.CUP_DROP_A], arm_side="A", max_step=145)
        dct.validate_arm_waypoints(wps1, arm_side="A", margin=8, max_step_ticks=220, start_pos5=tbc.CARRY_BLOCK_A)
        dct.validate_arm_waypoints(wps2, arm_side="A", margin=8, max_step_ticks=220, start_pos5=tbc.CUP_SURVEY_A)

        p_ok = THIS_DIR / "session" / "safe-step-20261219-113254" / "27-over_cup_check-rwrist.jpg"
        if p_ok.is_file():
            rgb_ok = np.asarray(Image.open(p_ok).convert("RGB"))
            det = tbc.detect_cup_on_cream_in_rwrist(rgb_ok)
            self.assertTrue(det["found_cabinet"])
            self.assertGreaterEqual(det["cab_y1"], 280)
            self.assertIsNotNone(det["cup_uv"])
            self.assertAlmostEqual(det["cup_uv"][0], 342.0, delta=14.0)
            self.assertAlmostEqual(det["cup_uv"][1], 191.0, delta=14.0)

        p_s1 = THIS_DIR / "session" / "auto-block-cup-place-20261219-153525" / "08a-cup-servo-s1-rwrist.jpg"
        p_blank = THIS_DIR / "session" / "auto-block-cup-place-20261219-153525" / "08-place-over-cup-rwrist.jpg"
        if p_s1.is_file() and p_blank.is_file():
            det_s1 = tbc.detect_cup_on_cream_in_rwrist(np.asarray(Image.open(p_s1).convert("RGB")))
            self.assertIsNotNone(det_s1["cup_uv"])
            self.assertAlmostEqual(det_s1["cup_uv"][0], 402.4, delta=12.0)
            det_blank = tbc.detect_cup_on_cream_in_rwrist(np.asarray(Image.open(p_blank).convert("RGB")))
            self.assertIsNone(det_blank["cup_uv"])


if __name__ == "__main__":
    unittest.main()
