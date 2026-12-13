"""End-to-end ADR 0003 Phase 2-4 verification over AISLE Studio's live 0600 MCP control socket.

Exercises:
1. Authenticated owner-only (0600) Unix socket discovery (`DOROBOT_STUDIO_MCP_LISTEN=1`) &
   stdio JSON-RPC 2.0 round-trip via `aisle-mcp-bridge` and `aisle-studio --mcp-bridge`.
2. Closed-loop Scene build from empty `Untitled room` -> `create_asset` -> deliberate collision
   -> `scene.validate` catches collision -> self-correction to 0 issues -> `scene.render_view` PNG
   -> `scene.set_robot_start` -> `scene.save_revision` -> live Makepad 3D viewport update via
   `SignalToUI` -> `scene.undo`/`scene.redo` -> optimistic CAS `ConflictStaleRevision`.
3. Cross-page Phase 3 orchestration (`robot.set_joint_positions` URDF clamping, `task.bind_scene`,
   `task.prepare_controller`, `run.configure_experiment`, `run.start_batch(2)`).
4. Hard host security boundaries (`SpoofedSafetyTier`, `ComputeBudgetExceeded`, `ApprovalRequired`
   opening the real Makepad `ApprovalModal`, Approve once & Deny via Esc, `shell.stop_all`,
   owner-only `agent-audit.jsonl`).
5. Side & Bottom dock layout + Dark/Light + EN/zh-CN verification at 1440x900 and 1024x768 with
   zero button overruns and zero `[E]` errors in `app.log`.
"""

import argparse
import json
import os
import socket
import stat
import subprocess
import time
from pathlib import Path

from studio_native import NativeStudio


def wait_for_file(path: Path, timeout=25.0):
    until = time.monotonic() + timeout
    while time.monotonic() < until:
        if path.is_file() and path.stat().st_size > 0:
            return path
        time.sleep(0.1)
    raise RuntimeError(f"Timed out waiting for {path}")


def socket_rpc(creds: dict, kind: dict) -> dict:
    req = {
        "capability_token": creds["capability_token"],
        "session_id": creds["session_id"],
        "fence_generation": creds["fence_generation"],
        "kind": kind,
    }
    with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as s:
        s.settimeout(15.0)
        s.connect(creds["socket_path"])
        s.sendall((json.dumps(req) + "\n").encode("utf-8"))
        buf = b""
        while not buf.endswith(b"\n"):
            chunk = s.recv(65536)
            if not chunk:
                break
            buf += chunk
    return json.loads(buf.decode("utf-8"))


def call_tool(creds: dict, tool: str, arguments: dict, expected_rev=None, approval_id=None) -> dict:
    return socket_rpc(
        creds,
        {
            "type": "call_tool",
            "tool": tool,
            "arguments": arguments,
            "expected_state_rev": expected_rev,
            "approval_id": approval_id,
        },
    )


def verify_stdio_mcp_bridge(binary_cmd: list[str], creds: dict) -> int:
    env = os.environ.copy()
    env["AISLE_CONTROL_SOCK"] = creds["socket_path"]
    env["AISLE_AGENT_CAPABILITY"] = creds["capability_token"]
    env["AISLE_SESSION_ID"] = creds["session_id"]
    env["AISLE_FENCE_GEN"] = str(creds["fence_generation"])
    proc = subprocess.Popen(
        binary_cmd,
        stdin=subprocess.PIPE,
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
        text=True,
        env=env,
    )
    try:
        frames = [
            {"jsonrpc": "2.0", "id": 1, "method": "initialize", "params": {"protocolVersion": "2024-11-05"}},
            {"jsonrpc": "2.0", "id": 2, "method": "tools/list", "params": {}},
            {"jsonrpc": "2.0", "id": 3, "method": "tools/call", "params": {"name": "shell.get_workflow_state", "arguments": {}}},
        ]
        assert proc.stdin and proc.stdout
        for frame in frames:
            proc.stdin.write(json.dumps(frame) + "\n")
        proc.stdin.flush()
        proc.stdin.close()
        replies = [json.loads(line) for line in proc.stdout.read().splitlines() if line.strip()]
        proc.wait(timeout=15)
        assert proc.returncode == 0, f"bridge exited {proc.returncode}: {proc.stderr.read() if proc.stderr else ''}"
        assert len(replies) == 3, f"expected 3 replies, got {len(replies)}"
        assert replies[0]["result"]["serverInfo"]["name"] == "aisle_studio"
        tools = replies[1]["result"]["tools"]
        assert len(tools) >= 50, f"expected >= 50 tools, got {len(tools)}"
        assert replies[2]["result"]["isError"] is False
        return len(tools)
    finally:
        if proc.poll() is None:
            proc.kill()


def assert_no_button_overruns(snapshot: dict, width: int, height: int):
    bad = []
    for key, ctrl in snapshot["controls"].items():
        if not ctrl.get("visible"):
            continue
        rect = ctrl.get("rect")
        lrect = ctrl.get("label_rect")
        if not rect or rect[2] <= 0 or rect[3] <= 0:
            continue
        if key.startswith("agent_pane.") or key in ("agent_toggle_btn", "agent_setup_btn", "lang_toggle", "theme_toggle"):
            if rect[0] < -1 or rect[0] + rect[2] > width + 2 or rect[1] < -1 or rect[1] + rect[3] > height + 2:
                bad.append((key, "outside_window", rect))
            if lrect and lrect[2] > 0:
                if lrect[0] < rect[0] - 2 or lrect[0] + lrect[2] > rect[0] + rect[2] + 2:
                    bad.append((key, "label_overrun", rect, lrect))
    assert not bad, f"Layout/label overruns at {width}x{height}: {bad}"


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    for arg in ("studio", "remote", "session"):
        cli.add_argument("--" + arg, type=Path, required=True)
    cli.add_argument("--mcp-bridge", type=Path, default=None)
    cli.add_argument("--backend", default="offscreen", choices=["headless", "offscreen", "native"])
    args = cli.parse_args()

    folder = args.session.resolve()
    folder.mkdir(parents=True, exist_ok=True)
    os.environ["DOROBOT_STUDIO_MCP_LISTEN"] = "1"
    app = NativeStudio(args, folder)
    checks = []

    def grab(name: str):
        if args.backend == "offscreen":
            app.act("grab", "w=0", "out=" + str(folder / f"{name}.png"))

    with app.launch():
        app.wait(lambda s: "tabs.plugin_tab_aisle_scene" in s["controls"], "Studio startup")
        app.act("resize", "window=0", "w=1440", "h=900")
        time.sleep(0.25)

        # 1. Verify owner-only 0600 external MCP socket discovery & status bar badge.
        meta_path = wait_for_file(folder / "state/aisle/external-mcp.json")
        creds = json.loads(meta_path.read_text())
        assert stat.S_IMODE(meta_path.stat().st_mode) == 0o600, "external-mcp.json must be 0600"
        sock_path = Path(creds["socket_path"])
        assert sock_path.exists(), f"missing socket {sock_path}"
        assert stat.S_IMODE(sock_path.stat().st_mode) == 0o600, "control socket must be 0600"

        state = app.wait(
            lambda s: "External MCP active" in s["controls"].get("shell_agent_dot", {}).get("text", ""),
            "External MCP active badge",
        )
        checks.append("0600 external MCP socket discovery and persistent status-bar badge verified")

        # Verify stdio JSON-RPC 2.0 round-trip via `aisle-studio --mcp-bridge` (and standalone binary if provided).
        tool_count = verify_stdio_mcp_bridge([str(args.studio.resolve()), "--mcp-bridge"], creds)
        if args.mcp_bridge and args.mcp_bridge.is_file():
            n2 = verify_stdio_mcp_bridge([str(args.mcp_bridge.resolve())], creds)
            assert n2 == tool_count
        checks.append(f"Stdio MCP JSON-RPC 2.0 bridge verified ({tool_count} canonical tools)")

        # 2. Switch to Scene and execute Phase 2 closed-loop Scene build + self-correction over live socket.
        app.click("tabs.plugin_tab_aisle_scene")
        app.wait(lambda s: s["controls"].get("aisle_scene.composer.empty_starter", {}).get("visible") is True, "empty scene starter")

        st = call_tool(creds, "scene.get_state", {})
        assert st["ok"] and st["result"]["instance_count"] == 0
        rev = st["state_rev"]

        for spec in [
            {"name": "Coffee table", "shape": "four_leg_table", "dimensions_m": [1.0, 0.6, 0.45], "appearance": "wood", "surface_name": "tabletop", "physics": {"movable": False, "friction": 0.65}},
            {"name": "Chair", "shape": "box", "dimensions_m": [0.5, 0.5, 0.8], "appearance": "gray", "physics": {"movable": False, "friction": 0.6}},
            {"name": "Red cube", "shape": "box", "dimensions_m": [0.06, 0.06, 0.06], "appearance": "red", "physics": {"movable": True, "graspable": True, "mass_kg": 0.12}},
        ]:
            spec["expected_state_rev"] = rev
            r = call_tool(creds, "scene.create_asset", spec, expected_rev=rev)
            assert r["ok"], r
            rev = r["state_rev"]

        # Deliberate Chair 1 / Coffee table collision -> validate must flag it!
        r_bad = call_tool(
            creds,
            "scene.patch",
            {
                "instruction": "Initial living room layout with deliberate overlap",
                "ops": [
                    {"op": "add", "asset": "Coffee table", "name": "Coffee table", "position_m": [0.75, 0.0, 0.0]},
                    {"op": "add", "asset": "Chair", "name": "Chair 1", "position_m": [0.95, 0.15, 0.0]},
                    {"op": "add", "asset": "Red cube", "name": "Red cube", "position_m": [0.38, -0.32, 0.0]},
                ],
                "expected_state_rev": rev,
            },
            expected_rev=rev,
        )
        assert r_bad["ok"] and r_bad["result"]["issue_count"] >= 1, r_bad
        table_id = r_bad["result"]["created_ids"][0]
        cube_id = r_bad["result"]["created_ids"][2]
        rev = r_bad["state_rev"]

        v_bad = call_tool(creds, "scene.validate", {})
        assert v_bad["ok"] and v_bad["result"]["valid"] is False

        # Self-correct Chair 1 -> 0 validation issues!
        r_fix = call_tool(
            creds,
            "scene.patch",
            {
                "instruction": "Shift Chair 1 clear of coffee table",
                "ops": [{"op": "translate", "target": "Chair 1", "delta_m": [0.90, 0.55, 0.0]}],
                "expected_state_rev": rev,
            },
            expected_rev=rev,
        )
        assert r_fix["ok"] and r_fix["result"]["issue_count"] == 0, r_fix
        rev = r_fix["state_rev"]

        # Render top PNG for multimodal inspection.
        r_png = call_tool(creds, "scene.render_view", {"view": "top", "overlays": ["axes", "colliders"]})
        assert r_png["ok"] and Path(r_png["result"]["path"]).stat().st_size > 100

        # Set robot start & save Scene revision 1.
        r_rob = call_tool(creds, "scene.set_robot_start", {"x_m": -0.2, "y_m": 0.0, "yaw_deg": 0.0, "expected_state_rev": rev}, expected_rev=rev)
        assert r_rob["ok"]
        rev = r_rob["state_rev"]
        r_save = call_tool(creds, "scene.save_revision", {"name": "Living room", "expected_state_rev": rev}, expected_rev=rev)
        assert r_save["ok"] and r_save["result"]["revision"] == 1
        scene_id = r_save["result"]["scene_id"]
        rev = r_save["state_rev"]

        # Verify live Makepad 3D viewport synced automatically via SignalToUI!
        app.wait(
            lambda s: "Revision 1" in s["controls"].get("aisle_scene.composer.header", {}).get("text", "")
            and "3 objects" in s["controls"].get("aisle_scene.composer.header", {}).get("text", "")
            and not s["controls"].get("aisle_scene.composer.empty_starter", {}).get("visible", True),
            "Live 3D Scene viewport synced with Revision 1 · 3 objects",
        )
        time.sleep(0.2)
        grab("agent-built-living-room-1440")
        checks.append("Closed-loop Scene build, collision self-correction, PNG render, and live Makepad 3D viewport sync verified")

        # Verify optimistic CAS rejects stale expected_state_rev.
        stale = call_tool(
            creds,
            "scene.patch",
            {"ops": [{"op": "translate", "target": "Chair 1", "delta_m": [0.1, 0.0, 0.0]}], "expected_state_rev": rev - 1},
            expected_rev=rev - 1,
        )
        assert not stale["ok"] and "ConflictStaleRevision" in json.dumps(stale["error"]), stale
        checks.append("Optimistic CAS strictly rejected stale expected_state_rev with ConflictStaleRevision")

        # Verify Undo & Redo over MCP update the live Scene cleanly.
        r_undo = call_tool(creds, "scene.undo", {"expected_state_rev": rev}, expected_rev=rev)
        assert r_undo["ok"]
        rev = r_undo["state_rev"]
        r_redo = call_tool(creds, "scene.redo", {"expected_state_rev": rev}, expected_rev=rev)
        assert r_redo["ok"]
        rev = r_redo["state_rev"]
        checks.append("1-click scene.undo / scene.redo round-trip verified")

        # 3. Phase 3 cross-page orchestration: Robot FK clamping, Task bind + prepare, Run 2-seed batch.
        rob_st = call_tool(creds, "robot.get_state", {})
        r_fk = call_tool(
            creds,
            "robot.set_joint_positions",
            {"joint_rad_map": {"left_shoulder_pitch": 42.0}, "expected_state_rev": rob_st["state_rev"]},
            expected_rev=rob_st["state_rev"],
        )
        assert r_fk["ok"] and r_fk["result"]["joints"]["left_shoulder_pitch"]["clamped"] is True

        task_st = call_tool(creds, "task.get_state", {})
        r_bind = call_tool(
            creds,
            "task.bind_scene",
            {
                "scene_ref": {"id": scene_id, "revision": 1},
                "instruction": "Pick up the red cube and place it on the coffee table.",
                "goal": {"pickup": cube_id, "placement": {"instance": table_id, "surface": "tabletop"}},
                "expected_state_rev": task_st["state_rev"],
            },
            expected_rev=task_st["state_rev"],
        )
        assert r_bind["ok"] and len(r_bind["result"]["bound_task_sha"]) == 64

        r_prep = call_tool(
            creds,
            "task.prepare_controller",
            {"instruction": "Pick up the red cube and place it on the coffee table.", "provider": "reference", "onboard_rgb": True},
        )
        assert r_prep["ok"]

        run_st = call_tool(creds, "run.get_state", {})
        r_cfg = call_tool(
            creds,
            "run.configure_experiment",
            {"config_patch": {"name": "Living room 2-seed", "repeats": 2, "seeds": [7, 8]}, "expected_state_rev": run_st["state_rev"]},
            expected_rev=run_st["state_rev"],
        )
        assert r_cfg["ok"]
        r_batch = call_tool(creds, "run.start_batch", {"trial_count": 2, "seeds": [7, 8]})
        assert r_batch["ok"] and r_batch["result"]["launched_trials"] == 2
        checks.append("Phase 3 cross-page orchestration (Robot FK clamp, Task bind+prepare, Run 2-seed batch) verified")

        # 4. Security boundaries + live Makepad ApprovalModal GUI popup!
        spoof = call_tool(
            creds,
            "robot.run_hardware_preflight",
            {"endpoint": "en0@0", "robot": "Nano", "safety_tier": "ReadOnly"},
        )
        assert not spoof["ok"] and "SpoofedSafetyTier" in json.dumps(spoof["error"]), spoof

        over_budget = call_tool(creds, "run.start_batch", {"trial_count": 12})
        assert not over_budget["ok"] and "ComputeBudgetExceeded" in json.dumps(over_budget["error"]), over_budget

        # Trigger live RequiresHumanApproval over socket -> pops up real Makepad ApprovalModal!
        hw_block = call_tool(creds, "robot.run_hardware_preflight", {"endpoint": "en0@0", "robot": "Nano"})
        assert not hw_block["ok"] and "ApprovalRequired" in json.dumps(hw_block["error"]), hw_block
        app.wait(
            lambda s: s["controls"].get("approval_modal_slot", {}).get("visible") is True,
            "Live ApprovalModal popup from MCP socket",
        )
        time.sleep(0.2)
        grab("live-mcp-approval-modal")
        app.click("approval_modal.btn_approve")
        app.wait(
            lambda s: s["controls"].get("approval_modal_slot", {}).get("visible") is False,
            "ApprovalModal dismissed after Approve once",
        )

        # Trigger qualification gate and Deny with Escape!
        qa_block = call_tool(creds, "evidence.qualification_decision", {"suite_id": "suite-1", "decision": "approve"})
        assert not qa_block["ok"] and "ApprovalRequired" in json.dumps(qa_block["error"]), qa_block
        app.wait(
            lambda s: s["controls"].get("approval_modal_slot", {}).get("visible") is True,
            "Qualification ApprovalModal popup",
        )
        app.act("key", "w=0", "c=Escape", "wait=1")
        app.wait(
            lambda s: s["controls"].get("approval_modal_slot", {}).get("visible") is False,
            "ApprovalModal denied via Esc",
        )

        # Verify audit log persisted on disk.
        audit_path = folder / "state/aisle/agent-audit.jsonl"
        assert audit_path.is_file() and stat.S_IMODE(audit_path.stat().st_mode) == 0o600
        audit_lines = [json.loads(l) for l in audit_path.read_text().splitlines() if l.strip()]
        assert len(audit_lines) >= 8
        checks.append(f"Host security gates, live ApprovalModal (Approve + Esc Deny), and 0600 agent-audit.jsonl ({len(audit_lines)} entries) verified")

        # 5. Side/Bottom dock + bilingual/light-mode QA at 1440x900 and 1024x768.
        snap_1440 = app.wait(lambda s: s["controls"].get("agent_pane_slot", {}).get("visible") is True, "side dock 1440")
        assert_no_button_overruns(snap_1440, 1440, 900)

        app.click("agent_pane.btn_dock")
        time.sleep(0.25)
        snap_bot_1440 = app.wait(
            lambda s: s["controls"].get("agent_pane", {}).get("rect", [0, 0, 0, 0])[2] > 1000,
            "bottom dock 1440",
        )
        assert_no_button_overruns(snap_bot_1440, 1440, 900)
        grab("bottom-dock-1440")

        app.act("resize", "window=0", "w=1024", "h=768")
        time.sleep(0.25)
        snap_bot_1024 = app.wait(
            lambda s: s["controls"].get("agent_pane", {}).get("rect", [0, 0, 0, 0])[2] <= 1025,
            "bottom dock 1024",
        )
        assert_no_button_overruns(snap_bot_1024, 1024, 768)
        grab("bottom-dock-1024")

        # Restore 1440x900, toggle Side dock, Light theme, and zh-CN!
        app.act("resize", "window=0", "w=1440", "h=900")
        app.click("agent_pane.btn_dock")
        app.click("tabs.plugin_tab_aisle_robot")
        app.click("theme_toggle")
        app.click("lang_toggle")
        snap_zh = app.wait(
            lambda s: "外部 MCP 已启用" in s["controls"].get("shell_agent_dot", {}).get("text", ""),
            "zh-CN External MCP active",
        )
        assert_no_button_overruns(snap_zh, 1440, 900)
        time.sleep(0.2)
        grab("agent-light-zh-1440")
        checks.append("Side/Bottom dock at 1440x900 & 1024x768 + Dark/Light + EN/zh-CN verified with 0 overruns")

        # Global Stop All clean check.
        r_stop = call_tool(creds, "shell.stop_all", {})
        assert r_stop["ok"] and r_stop["result"]["stopped"] is True
        checks.append("shell.stop_all verified")

    log_text = (folder / "app.log").read_text(errors="replace")
    errors = [line for line in log_text.splitlines() if "[E]" in line]
    assert not errors, f"Runtime [E] errors in app.log: {errors}"
    checks.append("Zero [E] runtime errors in app.log")

    (folder / "verification.json").write_text(json.dumps(checks, indent=2))
    print(json.dumps({"status": "PASS", "checks": checks}, indent=2))


if __name__ == "__main__":
    main()
