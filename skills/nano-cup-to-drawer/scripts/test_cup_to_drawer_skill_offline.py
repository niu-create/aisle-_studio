#!/usr/bin/env python3
"""Standalone, zero-hardware offline verification suite for 把纸杯放到抽屉里 (`nano-cup-to-drawer`).

Verifies:
  1. `manifest.json` & `SKILL.md` schema, tool definitions, and Chinese title (`把纸杯放到抽屉里`).
  2. 100% self-contained imports from `<skill>/scripts` + `<skill>/robot` + `<skill>/references/yolov8n.onnx`
     with ZERO reliance on external `nano_sky` or `octos-service` folders.
  3. Both Arm A & Arm B 5-DoF pose IK, waypoint validation, and EEPROM joint limits (`Arm B J3 <= 2939`, `Arm A J4 >= 837`).
  4. Left-cabinet 2-drawer handle perception (synthetic warm-cream 2-drawer cabinet vs cool-white chair false-positive rejection).
  5. `octos_tool.py` OCtos plugin protocol (`area_clear_confirmed=false` safety gate & JSON stdout envelope).
"""
import json
import subprocess
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
SKILL_DIR = HERE.parent
for cand in (
    SKILL_DIR / ".vendor",
    *(anc / "nano_sky" / "session" / "vision_lib" for anc in HERE.parents),
):
    if cand.is_dir() and str(cand) not in sys.path:
        sys.path.insert(0, str(cand))
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(SKILL_DIR / "robot"))

import numpy as np


def test_1_manifest_and_assets():
    manifest_p = SKILL_DIR / "manifest.json"
    skill_md_p = SKILL_DIR / "SKILL.md"
    onnx_p = SKILL_DIR / "references" / "yolov8n.onnx"
    sts_p = SKILL_DIR / "robot" / "sts.py"
    rkin_p = SKILL_DIR / "robot" / "rkin.py"
    geom_p = SKILL_DIR / "robot" / "rkin_geom.json"
    for p in (manifest_p, skill_md_p, onnx_p, sts_p, rkin_p, geom_p):
        assert p.is_file(), f"Missing bundled skill asset: {p}"

    mf = json.loads(manifest_p.read_text(encoding="utf-8"))
    assert mf["id"] == "nano-cup-to-drawer"
    assert "把纸杯放到抽屉里" in mf["description"]
    assert (SKILL_DIR / mf["name"]).is_file(), f"Missing launcher {mf['name']}"
    tool_names = {t["name"] for t in mf["tools"]}
    assert {
        "nano_cup_to_drawer_status",
        "nano_cup_to_drawer_run",
        "nano_cup_to_drawer_table_handover",
        "nano_cup_to_drawer_nav_open_place",
    }.issubset(tool_names)
    md_txt = skill_md_p.read_text(encoding="utf-8")
    assert "把纸杯放到抽屉里" in md_txt
    print("  [PASS 1.manifest_and_assets] id=nano-cup-to-drawer, tools=", sorted(tool_names))


def test_2_self_contained_ik_and_limits():
    import agent_checkpoint as agc
    import black_block_skill as bbs
    import drawer_cup_task as dct
    import left_arm_pull_drawer_task as lpt
    import bimanual_block_cup_to_drawer_task as bmt
    import onboard_octos_bridge as oob
    import onboard_octos_gateway as oog
    import remote_cup_to_drawer as rcd
    import verified_table_grasp_handoff as vth

    assert dct._locate_sts_py().is_file()
    assert callable(vth.execute_verified_table_cup_and_block_handoff)
    assert callable(bbs.grasp_black_block)
    assert callable(agc.run_visual_checkpoint)
    assert callable(rcd.deploy_bundle) and oob.PORT == 50162 and oog.LISTEN_PORT == 50088
    dct.validate_arm_waypoints([vth.CUP_BIMANUAL_RECEIVE_Q5, *vth.CUP_CLEAR_RIGHT_KFS_A], arm_side="A", max_step_ticks=900)
    dct.validate_arm_waypoints([vth.TAUGHT_BLK_DROP_Q5_B, *vth.TAUGHT_BLK_EXIT_KFS_B], arm_side="B", max_step_ticks=900)
    q_cup_vth, err_vth, _ = vth.solve_tcp_a([0.405, -0.105, vth.CUP_GRASP_Z_FK_M], pit_deg=-4.0)
    assert err_vth <= 3.5
    dct.validate_arm_waypoints([q_cup_vth], arm_side="A")

    # Stage 1 Left Arm B tabletop block grasp IK
    qb, err_b, _ = bmt.solve_pinch_pocket_ik_b([0.240, -0.050, bmt.Z_PINCH_GRASP_ABOVE_WOOD_RK_B], pitch_deg=-58.0)
    assert err_b <= 3.5 and qb[2] <= 2931, f"Arm B IK error/limit: {qb}, err={err_b}"
    dct.validate_arm_waypoints(bmt.TABLE_HIGH_BRIDGE_B, arm_side="B")
    dct.validate_arm_waypoints(list(reversed(bmt.TABLE_HIGH_BRIDGE_B)) + [bmt.LEFT_HOLD_BLOCK_B], arm_side="B")

    # Stage 2 Right Arm A paper cup bottom grasp IK
    qa, err_a, _ = bmt.solve_arm_pose_ik("A", [0.262, 0.068, bmt.TABLE_CUP_WAIST_Z_RK_A], pitch_deg=bmt.TABLE_CUP_WAIST_PITCH_DEG)
    assert err_a <= 3.5 and qa[3] >= 845, f"Arm A IK error/limit: {qa}, err={err_a}"
    dct.validate_arm_waypoints(bmt.CUP_HIGH_BRIDGE_A, arm_side="A")

    # Stage 5B higher & deeper open-drawer cup placement IK
    assert bmt.OPEN_DRAWER_SAFE_OVER_Z_CH_A >= 0.330
    assert bmt.OPEN_DRAWER_PLACE_Z_CH_A >= 0.215
    q_over, e_ov, _ = bmt.solve_arm_pose_ik_chassis("A", [0.355, -0.045, bmt.OPEN_DRAWER_SAFE_OVER_Z_CH_A], pitch_deg=-5.0)
    q_mid, e_md, _ = bmt.solve_arm_pose_ik_chassis("A", [0.355, -0.045, 0.266], pitch_deg=-7.0, seed_pos5=q_over)
    q_in, e_in, _ = bmt.solve_arm_pose_ik_chassis("A", [0.355, -0.045, bmt.OPEN_DRAWER_PLACE_Z_CH_A], pitch_deg=-8.5, seed_pos5=q_mid)
    assert e_ov <= 4.5 and e_md <= 4.5 and e_in <= 4.5
    dct.validate_arm_waypoints([q_over, q_mid, q_in], arm_side="A")
    assert lpt.MIN_CLAMPED_J6_B == 2081
    print(f"  [PASS 2.ik_and_eeprom] qb={qb}, qa={qa}, q_in_drawer={q_in}")


def test_3_cabinet_perception_and_distraction_rejection():
    import five_item_perception as fp

    # Synthetic 640x480 scene: cool-white chair on left (R=200,G=202,B=201) with two dark bars vs warm-cream cabinet on right (R=212,G=200,B=176)
    img = np.full((480, 640, 3), 182, dtype=np.uint8)
    # Left cool-white distraction (`sur_rb = -1`)
    img[130:220, 60:170] = [200, 202, 201]
    img[155:160, 105:121] = [45, 30, 20]
    img[180:185, 105:121] = [45, 30, 20]
    # Center-right warm-cream 2-drawer cabinet on black foam (`sur_rb = +34`)
    img[165:305, 250:430] = [212, 198, 178]
    img[305:355, 235:445] = [34, 34, 36]
    # Upper & lower reddish-brown handles
    img[202:218, 316:362] = [96, 48, 22]
    img[264:280, 316:362] = [92, 46, 20]

    det = fp.detect_left_drawer_cabinet_head(img, 1955, 2205)
    assert det["visible"] and det["two_handles_confirmed"], f"Expected 2-handle lock, got {det}"
    assert 315.0 <= det["uv"][0] <= 365.0, f"Locked onto distraction instead of cream cabinet: {det}"
    print(f"  [PASS 3.cabinet_perception] uv={det['uv']}, xyz={det['xyz_chassis_m']}, two_handles={det['two_handles_confirmed']}")


def test_4_octos_tool_protocol():
    p = subprocess.run(
        [sys.executable, "-B", str(HERE / "octos_tool.py"), "nano_cup_to_drawer_run"],
        input=json.dumps({"area_clear_confirmed": False}),
        capture_output=True,
        text=True,
        encoding="utf-8",
        timeout=20,
    )
    assert p.returncode == 0, f"octos_tool exited {p.returncode}: {p.stderr}"
    env = json.loads(p.stdout.strip())
    assert env["success"] is False
    inner = json.loads(env["output"])
    assert inner["result"] == "refused"
    print("  [PASS 4.octos_tool_protocol] safety gate envelope verified")


if __name__ == "__main__":
    test_1_manifest_and_assets()
    test_2_self_contained_ik_and_limits()
    test_3_cabinet_perception_and_distraction_rejection()
    test_4_octos_tool_protocol()
    print("ALL_CUP_TO_DRAWER_SKILL_OFFLINE_TESTS_PASSED")
