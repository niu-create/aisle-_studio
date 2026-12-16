#!/usr/bin/env python3
"""Outer-Loop Codex <-> Dora 0.4.1 <-> Pure-Rust Nexus 3D Skill Factory.

For any declarative physical scenario JSON:
  1. Prompts Codex to author `skill_node.py` using ONLY the reusable Dora 0.4.1
     atomic primitive nodes (`perception_node`, `motion_node`, `arena_node`).
  2. Runs a strict anti-cheat AST/regex guard forbidding `/debug/*` or raw HTTP.
  3. Resets the pure-Rust Metal physics arena (`nano_sim_server`), starts 640x400
     3D URDF video recording, and executes a real 4-node `dora run dataflow.yml`.
  4. Stops recording (`recording.json` + `camera/*.png`) and scores the episode
     via the independent simulator-side physical judge (`POST /debug/judge`).
  5. On failure, feeds structured physical diagnostics + skill stdout + visual
     keyframes (`final.png`, `topdown_final.png`, `head_final.png`) back to Codex
     for iterative refinement (up to `max_rounds`).
  6. On PASS, freezes a reusable Dora Skill Package under `skills/<scenario_id>/`.
"""

from __future__ import annotations

import argparse
import ast
import json
import os
import re
import shutil
import subprocess
import sys
import time
import urllib.error
import urllib.request
from pathlib import Path
from typing import Any

ROOT = Path(__file__).resolve().parent
NODES_DIR = ROOT / "nodes"
SCENARIOS_DIR = ROOT / "scenarios"
RUNS_DIR = ROOT / "runs"
SKILLS_DIR = ROOT / "skills"

DEFAULT_ARENA_URL = os.environ.get("ARENA_URL", "http://127.0.0.1:8766").rstrip("/")
DEFAULT_PYTHON = os.environ.get("DORA_PYTHON", sys.executable)
DEFAULT_DORA_BIN = os.environ.get("DORA_BIN", shutil.which("dora") or "/Users/yuechen/.cargo/bin/dora")
DEFAULT_CODEX_BIN = os.environ.get("CODEX_BIN", shutil.which("codex") or "/opt/homebrew/bin/codex")

FORBIDDEN_PATTERNS = [
    r"/debug/",
    r"debug_eval",
    r"debug_judge",
    r"urllib",
    r"\brequests\b",
    r"http\.client",
    r"\bsocket\b",
    r"\bsubprocess\b",
    r"127\.0\.0\.1",
    r"localhost",
    r"scenarios/",
    r"judge_predicates",
]

SDK_REFERENCE = """
### Reusable Dora 0.4.1 Atomic Primitives (`DoraNanoSkill` in `skill_sdk.py`)
Your script MUST import `DoraNanoSkill` via:
```python
#!/usr/bin/env python3
from __future__ import annotations
import math, os, sys
sys.path.insert(0, os.environ["DORA_NODES_DIR"])
from skill_sdk import DoraNanoSkill
```
Then instantiate `skill = DoraNanoSkill()` once in `main()` and ONLY call its methods (every call travels over real Dora 0.4.1 Arrow IPC to `perception_node`, `motion_node`, and `arena_node`):

1. **Perception (`perception_node`)**:
   - `det = skill.perceive(colors=["red", "yellow"], cube_height_m=0.04, object_heights_m={"yellow": 0.10}, detect_table=True, scan_obstacles=True)`
     Returns:
     - `det["odometry"]`: `{"x_m": float, "y_m": float, "yaw_rad": float, "yaw_deg": float}` (wheel-encoder odometry in world frame starting from robot start pose)
     - `det["encoders_by_name"]`: dict of 17 joint angles (rad)
     - `det["wheel_guard"]`: `{"ok": bool, "tilt_deg": float}`
     - `det["cubes"][color]`:
       - `["fused"]`: `None` or `{"base_xy_m": [x, y], "distance_m": float, "bearing_rad": float, "estimated_width_m": float, "bbox_px": [x0,y0,x1,y1], "area_px": int, "camera": str}`
         (Coordinates are in `base_link`: `+X` forward, `+Y` left, `+Z` up! Floor is at `z = -0.036 m` in `base_link`!)
       - `["held_in_left_wrist"]`: `bool` (True when colored object is visible inside the closed left gripper jaws!)
     - `det["table_edge"]`: `None` or `{"source": str, "distance_m": float, "height_m": float, "normal": [nx, ny], "along": [ax, ay], "midpoint_xy_base": [mx, my]}`
       - `normal = [nx, ny]` is the unit 2D vector in `base_link` pointing FROM the robot INTO the wooden table front face!
       - So when Nano is perfectly perpendicular facing the table front face, `normal` is `[+1.0, 0.0]`! The yaw error (rad) to turn so Nano faces perpendicular into the table is `math.atan2(ny, nx)` (`+` means turn left, `-` means turn right)!
       - `distance_m` is perpendicular distance from `base_link` origin `(0, 0)` to the table front wall (`0.355 m` is the ideal zero-contact docking standoff; NEVER approach closer than `0.33 m`!).
       - `midpoint_xy_base = [mx, my]` is the visible center of the table front face in `base_link` (`my > 0` means table center is to Nano's left, so strafe left `+my` to center on the table!).
     - `det["obstacle_sectors"]`: list of 5 dicts `{"name": "far_left"|"left"|"center"|"right"|"far_right", "angle_deg": float, "min_dist_m": float, "blocked_within_060m": bool}`
   - `s = skill.sense()` -> fast odometry + encoders + wheel_guard without rendering RGB.

2. **Motion & Manipulation (`motion_node` -> `arena_node`)**:
   - `skill.nav_posture()` — folds both arms cleanly inside base footprint (`r < 0.30 m`) for collision-free driving & turning.
   - `skill.observe_posture()` — raises head & opens forward view for all 3 onboard cameras (`head`, `left_wrist`, `right_wrist`).
   - `skill.head_look(pan_rad=0.0, tilt_rad=0.60)` — pans/tilts head camera (`tilt` +0.60 looks down at floor cubes; **use `tilt` +0.08 when scanning/docking a `0.44 m` table so both floor silhouette and upper rim stay unclipped in frame**!).
   - `skill.drive_wheel(speed_m_s=0.10, turn_rad_s=0.0, steps=20, strafe_m_s=0.0, brake=True)` — low-level omni-wheel drive (`speed` in `[-0.15, 0.18]`, `strafe` in `[-0.12, 0.12]`, `turn` in `[-0.80, 0.80]`).
   - `skill.drive_distance(distance_m, speed_m_s=0.11)` — closed-loop odometry forward/backward drive (`+` forward, `-` backward).
   - `skill.strafe_distance(distance_m, speed_m_s=0.08)` — closed-loop odometry lateral strafe (`+` left `+Y`, `-` right `-Y`).
   - `skill.turn_by(angle_deg, turn_rate=0.48)` — closed-loop odometry relative rotation (`+` CCW/left, `-` CW/right).
   - `skill.turn_to_yaw(target_yaw_deg, turn_rate=0.48)` — closed-loop odometry absolute yaw rotation.
   - `skill.nav_plan(start=[x, y], goal=[x, y], obstacles=[{"name": "...", "center": [cx, cy], "half": [hx, hy], "yaw_deg": 0.0}], clearance_m=0.28)` -> `{"ok": bool, "waypoints": [[x, y], ...]}` (pure-Rust A* path planner).
   - `skill.drive_to_xy([x, y], speed_m_s=0.12, tol_m=0.06)` / `skill.follow_waypoints(waypoints, speed_m_s=0.12, tol_m=0.07)`.
   - `skill.open_gripper(val=-0.28)` / `skill.close_gripper(val=0.43)` (URDF `left_j6_gripper` limits are STRICTLY `[-0.30, +0.877]`; `0.43` is the exact seated pinch angle for a 4 cm cube!).
   - `skill.move_arm_ik(target_xyz=[x, y, z], mode="down"|"nearby"|"supported"|"push"|"free", cube_width_m=0.04, steps=60, settle_steps=12, gripper=None)` — pure-Rust 5-DoF left-arm URDF IK in `base_link` coordinates.
   - `skill.grasp_floor_object(target_xy=[cx, cy], object_width_m=0.04, object_height_m=0.04)` — branch-consistent floor grasp + CoM-stable horizontal spoon cradle lift (solves floor grasp branch first, seeds pre-grasp `+8.5 cm` above on same branch, descends, clamps, and cradles cleanly).
   - `skill.cradle_carry_lift(cube_width_m=0.04)` — lifts a grasped 4 cm floor cube cleanly into Nano's CoM-stable horizontal spoon cradle (`left_finger_a` underneath) AND tucks right arm cleanly so mobile carry never drops the cube or clips tables!
   - `skill.cradle_place_on_surface(surface_z_m=0.44, reach_x_m=0.445, reach_y_m=0.16, cube_width_m=0.04)` — raises cradled cube cleanly clear of surface rim, hovers over tabletop, opens & rolls U-spoon to drop cube gently onto tabletop, and retracts to `nav_posture` with zero surface contact!
   - `skill.push_sweep(approach_xyz=[0.33, 0.03, 0.055], push_distance_m=0.45, push_speed_m_s=0.09, retreat_m=0.14)` — non-prehensile push primitive: tucks right arm, lowers closed left-arm paddle behind crate at `approach_xyz`, drives straight forward `push_distance_m`, retreats `retreat_m`, and returns to `observe_posture`!
   - `skill.set_joints(values, steps=55, settle_steps=10)`, `skill.fk()`, `skill.step(steps=20)`, `skill.stop()`.

### Adora Nano Physical Facts (CRITICAL for First-Try Success)
- Base footprint radius is ~`0.21 m`; when arms are folded (`nav_posture()`), max radius is `< 0.30 m`.
- Left arm sits on `+Y` (left) side of the torso (`y ≈ +0.10 m`).
  - Best floor-grasp position for a 4 cm cube in `base_link`: `x ∈ [0.33, 0.39]`, `y ∈ [0.06, 0.13]`.
  - Use visual servo (`drive_distance` + `strafe_distance` or small wheel nudges) to place the detected cube's `base_xy_m` squarely inside `x ∈ [0.34, 0.38], y ∈ [0.07, 0.12]` BEFORE lowering the arm!
  - Floor is at `z = -0.036 m` in `base_link`. A 4 cm cube's center is at `z = -0.016 m`; grasp at `z = -0.011 m` (`pre-grasp` at `z = +0.08 m` with `mode="down"` and `gripper=-0.28`, then `descend` to `[cx, cy, -0.011]` with `mode="nearby"` and `gripper=-0.28`, then `close_gripper(0.43)`, then `cradle_carry_lift(0.04)`!).
- Best docking standoff before `cradle_place_on_surface`:
  - Face perpendicular to `table_edge["normal"]` (`|atan2(ny, nx)| < 0.08 rad`),
  - Center laterally using `midpoint_xy_base[1]` so `|my| < 0.12 m` (table rim centered in front of Nano; left arm reaches at `reach_y_m = 0.16`, so `my ≈ 0.05` is great!),
  - Stand off at `table_edge["distance_m"] ≈ 0.355 m` (`0.345..0.370 m` — NEVER `< 0.33 m`!),
  - Then call `cradle_place_on_surface(surface_z_m=edge["height_m"], reach_x_m=0.445, reach_y_m=0.16, cube_width_m=0.04)`.
- For pushing wide non-graspable crates (`estimated_width_m > 0.085 m`):
  - The `push_sweep` paddle starts at `approach_xyz = [0.33, 0.03, 0.055]` in `base_link`.
  - A 12 cm crate's rear face is `0.06 m` behind its center, so before calling `push_sweep`, align yaw to the push direction (`turn_to_yaw(0.0)`), use `strafe_distance` (NOT yaw turns!) to put crate `base_xy_m[1]` in `[-0.01, +0.06]`, and `drive_distance` to put `base_xy_m[0]` in `[0.40, 0.45]`. Note that `push_sweep` has ~`0.12 m` approach + arm compliance slack, so `push_distance_m = 0.54` moves the crate ~`0.40 m` cleanly in a single straight sweep!
- Print concise `[skill]` progress logs with `flush=True` at every phase so diagnostics are crystal clear.
- STRICT PROHIBITION: NEVER import `urllib`, `requests`, `http`, `socket`, `subprocess`, NEVER touch `/debug/*` or any file in `scenarios/`. Use ONLY `DoraNanoSkill`!
"""


def http_json(arena_url: str, method: str, path: str, payload: dict[str, Any] | None = None) -> dict[str, Any]:
    url = f"{arena_url}{path}"
    data = None
    headers = {}
    if method == "POST":
        data = json.dumps(payload or {}).encode("utf-8")
        headers["Content-Type"] = "application/json"
    req = urllib.request.Request(url, data=data, headers=headers, method=method)
    try:
        with urllib.request.urlopen(req, timeout=60.0) as resp:
            return json.loads(resp.read().decode("utf-8"))
    except urllib.error.HTTPError as e:
        raw = e.read().decode("utf-8", errors="replace")
        raise RuntimeError(f"Arena {method} {path} HTTP {e.code}: {raw}") from e


def http_bytes(arena_url: str, path: str) -> bytes:
    with urllib.request.urlopen(f"{arena_url}{path}", timeout=30.0) as resp:
        return resp.read()


def audit_skill_code(code: str) -> list[str]:
    issues: list[str] = []
    if not code.strip():
        return ["Generated skill_node.py is empty"]
    try:
        ast.parse(code)
    except SyntaxError as e:
        issues.append(f"Python SyntaxError at line {e.lineno}: {e.msg}")
    if "DoraNanoSkill" not in code:
        issues.append("Skill must use DoraNanoSkill over Dora 0.4.1 IPC")
    for pat in FORBIDDEN_PATTERNS:
        if re.search(pat, code):
            issues.append(f"Forbidden pattern matched ({pat}): skill_node.py must ONLY use DoraNanoSkill IPC")
    return issues


def write_dataflow_yaml(
    out_path: Path,
    skill_script: Path,
    arena_url: str,
    python_bin: str,
) -> None:
    python_bin = Path(python_bin).as_posix()
    yaml_text = f"""nodes:
  - id: arena_node
    path: {python_bin}
    args: {NODES_DIR / 'arena_node.py'}
    env:
      ARENA_URL: "{arena_url}"
      PYTHONUNBUFFERED: "1"
    inputs:
      arena_req: motion_node/arena_req
    outputs:
      - arena_res

  - id: perception_node
    path: {python_bin}
    args: {NODES_DIR / 'perception_node.py'}
    env:
      ARENA_URL: "{arena_url}"
      PYTHONUNBUFFERED: "1"
    inputs:
      perceive_req: skill_node/perceive_req
    outputs:
      - perceive_res

  - id: motion_node
    path: {python_bin}
    args: {NODES_DIR / 'motion_node.py'}
    env:
      PYTHONUNBUFFERED: "1"
    inputs:
      motion_req: skill_node/motion_req
      arena_res: arena_node/arena_res
    outputs:
      - arena_req
      - motion_res

  - id: skill_node
    path: {python_bin}
    args: {skill_script}
    env:
      DORA_NODES_DIR: "{NODES_DIR}"
      PYTHONUNBUFFERED: "1"
    inputs:
      perceive_res: perception_node/perceive_res
      motion_res: motion_node/motion_res
    outputs:
      - perceive_req
      - motion_req
"""
    out_path.write_text(yaml_text.replace(chr(92), "/"), encoding="utf-8")


def extract_python_code(text: str) -> str:
    # Prefer fenced ```python ... ``` block if present
    blocks = re.findall(r"```(?:python)?\s*\n(.*?)```", text, flags=re.DOTALL)
    if blocks:
        # Pick the longest block containing DoraNanoSkill (or longest overall)
        matching = [b for b in blocks if "DoraNanoSkill" in b]
        return (max(matching, key=len) if matching else max(blocks, key=len)).strip() + "\n"
    return text.strip() + "\n"


def invoke_codex_for_skill(
    scenario: dict[str, Any],
    round_idx: int,
    round_dir: Path,
    prev_code: str | None = None,
    prev_verdict: dict[str, Any] | None = None,
    prev_log_tail: str | None = None,
    prev_issues: list[str] | None = None,
    prev_images: list[Path] | None = None,
    reasoning_effort: str = "medium",
) -> str:
    prompt_parts = [
        "You are an expert robotics control engineer authoring a standalone Dora 0.4.1 inner-loop skill node (`skill_node.py`) for the Adora Nano floating-base mobile manipulator running inside a real pure-Rust Nexus 3D physics arena.",
        SDK_REFERENCE,
        f"### Target Mission (`{scenario['id']}` — {scenario['title']})",
        scenario["instruction"],
    ]
    if round_idx > 1:
        prompt_parts.append(f"\n### Iteration {round_idx} Feedback (Previous Round FAILED — Diagnose & Fix!)")
        if prev_issues:
            prompt_parts.append("Static audit issues from previous draft:\n" + "\n".join(f"- {x}" for x in prev_issues))
        if prev_verdict:
            checks_txt = json.dumps(prev_verdict.get("checks", []), indent=2)
            prompt_parts.append(f"Independent Physical Judge Verdict (`passed={prev_verdict.get('passed')}`):\n```json\n{checks_txt}\n```")
        if prev_log_tail:
            prompt_parts.append(f"Previous Dora run log tail:\n```\n{prev_log_tail}\n```")
        if prev_code:
            prompt_parts.append(f"Previous `skill_node.py`:\n```python\n{prev_code}\n```")
        if prev_images:
            prompt_parts.append(
                "Attached images show the actual physical end state of the previous round: "
                "1) external operator 3D view (`final.png`), 2) top-down view (`topdown_final.png`), "
                "3) onboard head camera (`head_final.png`). Inspect them carefully and fix the root cause!"
            )

    prompt_parts.append(
        "\n### Output Requirements\n"
        "Return ONLY the complete, self-contained Python source for `skill_node.py` inside a single ```python ... ``` code block. "
        "Keep execution brisk (complete in < 6000 physics ticks / < 120s wall time), use closed-loop onboard perception, and handle edge cases cleanly."
    )
    prompt = "\n\n".join(prompt_parts)
    (round_dir / "codex_prompt.md").write_text(prompt, encoding="utf-8")

    out_msg_path = round_dir / "codex_response.md"
    cmd = [
        DEFAULT_CODEX_BIN,
        "exec",
        "-c",
        f"model_reasoning_effort={reasoning_effort}",
        "--sandbox", "read-only",
        "--skip-git-repo-check",
        "-o",
        str(out_msg_path),
    ]
    for img in (prev_images or []):
        if img.is_file():
            cmd.extend(["--image", str(img)])
    cmd.append("-")

    print(f"[orchestrate] Invoking Codex (round {round_idx}, images={len(prev_images or [])})...", flush=True)
    t0 = time.time()
    proc = subprocess.run(
        cmd,
        input=prompt,
        text=True,
        capture_output=True,
        timeout=300,
    )
    (round_dir / "codex_stdout.log").write_text(proc.stdout + "\n--- STDERR ---\n" + proc.stderr, encoding="utf-8")
    elapsed = time.time() - t0
    print(f"[orchestrate] Codex finished in {elapsed:.1f}s (rc={proc.returncode})", flush=True)
    if not out_msg_path.is_file():
        raise RuntimeError(f"Codex produced no output file (rc={proc.returncode}): {proc.stderr[-600:]}")
    raw = out_msg_path.read_text(encoding="utf-8")
    return extract_python_code(raw)


def execute_dora_trial(
    arena_url: str,
    scenario: dict[str, Any],
    skill_script: Path,
    run_dir: Path,
    dora_bin: str,
    python_bin: str,
) -> tuple[dict[str, Any], str, list[Path]]:
    run_dir.mkdir(parents=True, exist_ok=True)
    dataflow_path = run_dir / "dataflow.yml"
    write_dataflow_yaml(dataflow_path, skill_script, arena_url, python_bin)

    # 1. Reset pure-Rust physics arena to scenario scene
    reset_body: dict[str, Any] = {
        "scene": scenario["scene"],
        "robot_start": scenario.get("robot_start", [0.0, 0.0, 0.0]),
        "dynamic_objects": scenario.get("dynamic_objects", []),
    }
    http_json(arena_url, "POST", "/reset", reset_body)

    # 2. Start 640x400 solid 3D URDF video recording (5 fps -> smooth replay & fast physics)
    http_json(
        arena_url,
        "POST",
        "/video/start",
        {"out_dir": str(run_dir), "fps": 5, "robot": "Adora Nano", "view": "operator"},
    )

    # 3. Execute real 4-node Dora 0.4.1 dataflow
    # CPU simulation on Windows runs considerably slower than the simulation clock.
    timeout_s = max(300, int(scenario.get("timeout_s", 300)))
    if os.name == "nt":
        timeout_s = max(timeout_s, 1800)
    t0 = time.time()
    dora_log = ""
    timed_out = False
    try:
        proc = subprocess.run(
            [dora_bin, "run", str(dataflow_path)],
            cwd=str(run_dir),
            text=True,
            capture_output=True,
            timeout=timeout_s,
        )
        dora_log = proc.stdout + ("\n--- STDERR ---\n" + proc.stderr if proc.stderr else "")
        dora_rc = proc.returncode
    except subprocess.TimeoutExpired as e:
        timed_out = True
        dora_rc = 124
        out = e.stdout.decode("utf-8", errors="replace") if isinstance(e.stdout, bytes) else (e.stdout or "")
        err = e.stderr.decode("utf-8", errors="replace") if isinstance(e.stderr, bytes) else (e.stderr or "")
        dora_log = out + "\n--- TIMEOUT ---\n" + err
    wall_s = time.time() - t0
    (run_dir / "dora.log").write_text(dora_log, encoding="utf-8")

    # 4. Stop video recording (flushes recording.json + camera/*.png + frame.png)
    vid_info = http_json(arena_url, "POST", "/video/stop", {})

    # 5. Evaluate independent simulator-side physical judge & write result.json
    verdict = http_json(
        arena_url,
        "POST",
        "/debug/judge",
        {
            "predicates": scenario["judge_predicates"],
            "write_result_path": str(run_dir / "result.json"),
        },
    )
    if timed_out or dora_rc != 0:
        verdict.update(passed=False, task_success=False)
    verdict["dora_rc"] = dora_rc
    verdict["timed_out"] = timed_out
    verdict["wall_time_s"] = round(wall_s, 2)
    verdict["video_frames"] = vid_info.get("video_frames", 0)
    (run_dir / "verdict.json").write_text(json.dumps(verdict, indent=2), encoding="utf-8")

    # 6. Collect visual keyframes for audit & outer-loop visual debugging
    kf_dir = run_dir / "keyframes"
    kf_dir.mkdir(parents=True, exist_ok=True)
    cam_frames = sorted((run_dir / "camera").glob("*.png"))
    if cam_frames:
        shutil.copy2(cam_frames[0], kf_dir / "start.png")
        shutil.copy2(cam_frames[len(cam_frames) // 2], kf_dir / "mid.png")
        shutil.copy2(cam_frames[-1], kf_dir / "final.png")
    else:
        (kf_dir / "final.png").write_bytes(http_bytes(arena_url, "/camera/observer.png"))
    (kf_dir / "topdown_final.png").write_bytes(http_bytes(arena_url, "/camera/topdown.png"))
    (kf_dir / "head_final.png").write_bytes(http_bytes(arena_url, "/camera/head.png"))

    diag_images = [kf_dir / "final.png", kf_dir / "topdown_final.png", kf_dir / "head_final.png"]
    log_tail = "\n".join(dora_log.splitlines()[-65:])
    return verdict, log_tail, diag_images


def freeze_skill_package(
    scenario: dict[str, Any],
    round_idx: int,
    round_dir: Path,
    verdict: dict[str, Any],
    arena_url: str,
    python_bin: str,
    outer_agent: str = "codex",
) -> Path:
    pkg_dir = SKILLS_DIR / scenario["id"]
    if pkg_dir.exists():
        shutil.rmtree(pkg_dir)
    pkg_dir.mkdir(parents=True, exist_ok=True)
    skill_dst = pkg_dir / "skill_node.py"
    shutil.copy2(round_dir / "skill_node.py", skill_dst)
    write_dataflow_yaml(pkg_dir / "dataflow.yml", skill_dst, arena_url, python_bin)
    shutil.copy2(round_dir / "verdict.json", pkg_dir / "verdict.json")
    shutil.copy2(round_dir / "result.json", pkg_dir / "result.json")
    shutil.copy2(round_dir / "recording.json", pkg_dir / "recording.json")
    shutil.copy2(round_dir / "frame.png", pkg_dir / "frame.png")
    shutil.copytree(round_dir / "keyframes", pkg_dir / "keyframes")
    shutil.copytree(round_dir / "camera", pkg_dir / "camera")
    manifest = {
        "id": scenario["id"],
        "title": scenario["title"],
        "outer_agent": outer_agent,
        "passed": True,
        "solved_on_round": round_idx,
        "sim_time_s": verdict.get("sim_time_s"),
        "wall_time_s": verdict.get("wall_time_s"),
        "ticks": verdict.get("tick"),
        "video_frames": verdict.get("video_frames"),
        "dora_nodes": ["arena_node", "perception_node", "motion_node", "skill_node"],
        "checks": verdict.get("checks"),
    }
    (pkg_dir / "skill.json").write_text(json.dumps(manifest, indent=2), encoding="utf-8")
    return pkg_dir


def run_skill_file_trial(
    scenario_path: Path,
    skill_file: Path,
    arena_url: str,
    dora_bin: str,
    python_bin: str,
    round_idx: int = 1,
    outer_agent: str = "antigravity",
) -> dict[str, Any]:
    scenario = json.loads(scenario_path.read_text(encoding="utf-8"))
    sid = scenario["id"]
    code = skill_file.read_text(encoding="utf-8")
    issues = audit_skill_code(code)
    if issues:
        raise SystemExit(f"STATIC AUDIT REJECTED {skill_file}: {issues}")

    round_dir = RUNS_DIR / sid / f"agent_round_{round_idx}"
    if round_dir.exists():
        shutil.rmtree(round_dir)
    round_dir.mkdir(parents=True, exist_ok=True)
    dst_skill = round_dir / "skill_node.py"
    dst_skill.write_text(code, encoding="utf-8")
    os.chmod(dst_skill, 0o755)

    print(f"\n=== [{outer_agent}] Running {sid} round {round_idx} via real 4-node Dora 0.4.1 ===", flush=True)
    verdict, log_tail, diag_images = execute_dora_trial(
        arena_url=arena_url,
        scenario=scenario,
        skill_script=dst_skill,
        run_dir=round_dir,
        dora_bin=dora_bin,
        python_bin=python_bin,
    )
    passed = bool(verdict.get("passed"))
    print(
        f"[round {round_idx}] VERDICT: passed={passed} ticks={verdict.get('tick')} "
        f"sim_t={verdict.get('sim_time_s', 0):.2f}s wall_t={verdict.get('wall_time_s')}s "
        f"frames={verdict.get('video_frames')} dora_rc={verdict.get('dora_rc')}",
        flush=True,
    )
    for chk in verdict.get("checks", []):
        print(f"    [{'PASS' if chk.get('passed') else 'FAIL'}] {chk.get('name')}: {chk.get('detail')}", flush=True)
    if passed:
        pkg_dir = freeze_skill_package(
            scenario, round_idx, round_dir, verdict, arena_url, python_bin, outer_agent=outer_agent
        )
        print(f"[round {round_idx}] FROZEN REUSABLE DORA SKILL -> {pkg_dir}", flush=True)
    else:
        print("=== LOG TAIL ===\n" + log_tail, flush=True)
    return verdict


def run_scenario(
    scenario_path: Path,
    arena_url: str,
    dora_bin: str,
    python_bin: str,
    max_rounds_override: int | None = None,
    reasoning_effort: str = "medium",
) -> dict[str, Any]:
    scenario = json.loads(scenario_path.read_text(encoding="utf-8"))
    sid = scenario["id"]
    max_rounds = max_rounds_override or int(scenario.get("max_rounds", 4))
    base_dir = RUNS_DIR / sid
    if base_dir.exists():
        shutil.rmtree(base_dir)
    base_dir.mkdir(parents=True, exist_ok=True)

    print(f"\n==================== SCENARIO: {sid} ====================", flush=True)
    print(f"Title: {scenario['title']} (max_rounds={max_rounds})", flush=True)

    prev_code: str | None = None
    prev_verdict: dict[str, Any] | None = None
    prev_log_tail: str | None = None
    prev_issues: list[str] | None = None
    prev_images: list[Path] | None = None
    history: list[dict[str, Any]] = []

    for r in range(1, max_rounds + 1):
        round_dir = base_dir / f"round_{r}"
        round_dir.mkdir(parents=True, exist_ok=True)

        code = invoke_codex_for_skill(
            scenario=scenario,
            round_idx=r,
            round_dir=round_dir,
            prev_code=prev_code,
            prev_verdict=prev_verdict,
            prev_log_tail=prev_log_tail,
            prev_issues=prev_issues,
            prev_images=prev_images,
            reasoning_effort=reasoning_effort,
        )
        skill_path = round_dir / "skill_node.py"
        skill_path.write_text(code, encoding="utf-8")
        os.chmod(skill_path, 0o755)

        issues = audit_skill_code(code)
        if issues:
            print(f"[round {r}] STATIC AUDIT REJECTED: {issues}", flush=True)
            prev_code = code
            prev_issues = issues
            prev_verdict = None
            prev_log_tail = None
            prev_images = None
            history.append({"round": r, "passed": False, "audit_issues": issues})
            continue

        print(f"[round {r}] Running real 4-node Dora 0.4.1 dataflow on Metal arena...", flush=True)
        verdict, log_tail, diag_images = execute_dora_trial(
            arena_url=arena_url,
            scenario=scenario,
            skill_script=skill_path,
            run_dir=round_dir,
            dora_bin=dora_bin,
            python_bin=python_bin,
        )
        passed = bool(verdict.get("passed"))
        print(
            f"[round {r}] VERDICT: passed={passed} ticks={verdict.get('tick')} "
            f"sim_t={verdict.get('sim_time_s', 0):.2f}s wall_t={verdict.get('wall_time_s')}s "
            f"frames={verdict.get('video_frames')} dora_rc={verdict.get('dora_rc')}",
            flush=True,
        )
        for chk in verdict.get("checks", []):
            mark = "PASS" if chk.get("passed") else "FAIL"
            print(f"    [{mark}] {chk.get('name')}: {chk.get('detail')}", flush=True)

        history.append(
            {
                "round": r,
                "passed": passed,
                "ticks": verdict.get("tick"),
                "sim_time_s": verdict.get("sim_time_s"),
                "wall_time_s": verdict.get("wall_time_s"),
                "video_frames": verdict.get("video_frames"),
                "checks": verdict.get("checks"),
            }
        )
        if passed:
            pkg_dir = freeze_skill_package(scenario, r, round_dir, verdict, arena_url, python_bin)
            print(f"[round {r}] FROZEN REUSABLE DORA SKILL -> {pkg_dir}", flush=True)
            summary = {
                "scenario_id": sid,
                "title": scenario["title"],
                "passed": True,
                "solved_on_round": r,
                "skill_dir": str(pkg_dir),
                "history": history,
            }
            (base_dir / "summary.json").write_text(json.dumps(summary, indent=2), encoding="utf-8")
            return summary

        prev_code = code
        prev_verdict = verdict
        prev_log_tail = log_tail
        prev_issues = None
        prev_images = diag_images

    summary = {
        "scenario_id": sid,
        "title": scenario["title"],
        "passed": False,
        "solved_on_round": None,
        "history": history,
    }
    (base_dir / "summary.json").write_text(json.dumps(summary, indent=2), encoding="utf-8")
    return summary


def run_smoke(arena_url: str, dora_bin: str, python_bin: str) -> None:
    smoke_dir = RUNS_DIR / "_smoke"
    if smoke_dir.exists():
        shutil.rmtree(smoke_dir)
    smoke_dir.mkdir(parents=True, exist_ok=True)
    scenario = {
        "id": "_smoke",
        "title": "Dora 0.4.1 4-Node Smoke Test",
        "timeout_s": 60,
        "robot_start": [0.0, 0.0, 0.0],
        "dynamic_objects": ["Red Cube"],
        "scene": {
            "gravity_z": -9.81,
            "friction": 0.9,
            "objects": [
                {
                    "id": "red_cube",
                    "name": "Red Cube",
                    "position_m": [0.62, 0.14, 0.0],
                    "dimensions_m": [0.04, 0.04, 0.04],
                    "movable": True,
                    "color": "#EE221C",
                }
            ],
        },
        "judge_predicates": [
            {"name": "robot_moved", "type": "robot_in_zone", "x_range": [0.08, 0.40], "y_range": [-0.20, 0.20]},
            {"name": "zero_contacts", "type": "zero_contacts", "allow": []},
            {"name": "upright", "type": "wheel_guard_ok"},
        ],
    }
    verdict, log_tail, _ = execute_dora_trial(
        arena_url=arena_url,
        scenario=scenario,
        skill_script=NODES_DIR / "smoke_skill.py",
        run_dir=smoke_dir,
        dora_bin=dora_bin,
        python_bin=python_bin,
    )
    print("=== SMOKE LOG ===\n" + log_tail, flush=True)
    print("=== SMOKE VERDICT ===\n" + json.dumps(verdict, indent=2), flush=True)
    if not verdict.get("passed") or verdict.get("video_frames", 0) < 3:
        sys.exit(1)


def replay_frozen_skill(
    skill_id: str,
    arena_url: str,
    dora_bin: str,
    python_bin: str,
    video_fps: int = 5,
    export_mp4: bool = False,
    speed: float = 2.0,
) -> None:
    if export_mp4:
        import record_videos
        record_videos.record_one(
            skill_id=skill_id,
            arena_url=arena_url,
            dora_bin=dora_bin,
            python_bin=python_bin,
            ffmpeg_bin=shutil.which("ffmpeg") or "ffmpeg",
            sim_fps=video_fps,
            speed=speed,
        )
        return
    scenario_path = SCENARIOS_DIR / f"{skill_id}.json"
    pkg_skill = SKILLS_DIR / skill_id / "skill_node.py"
    scenario = json.loads(scenario_path.read_text(encoding="utf-8"))
    out_dir = RUNS_DIR / f"_replay_{skill_id}"
    if out_dir.exists():
        shutil.rmtree(out_dir)
    verdict, log_tail, _ = execute_dora_trial(
        arena_url=arena_url,
        scenario=scenario,
        skill_script=pkg_skill,
        run_dir=out_dir,
        dora_bin=dora_bin,
        python_bin=python_bin,
    )
    print(f"[replay {skill_id}] passed={verdict.get('passed')} ticks={verdict.get('tick')} frames={verdict.get('video_frames')}", flush=True)
    for chk in verdict.get("checks", []):
        print(f"  [{'PASS' if chk.get('passed') else 'FAIL'}] {chk.get('name')}: {chk.get('detail')}", flush=True)
    if not verdict.get("passed"):
        sys.exit(1)


def main() -> None:
    ap = argparse.ArgumentParser(description="Outer-loop Codex <-> Dora 0.4.1 <-> Nexus 3D Skill Factory")
    ap.add_argument("--arena", default=DEFAULT_ARENA_URL)
    ap.add_argument("--dora-bin", default=DEFAULT_DORA_BIN)
    ap.add_argument("--python-bin", default=DEFAULT_PYTHON)
    ap.add_argument("--smoke", action="store_true", help="Run 4-node Dora smoke test")
    ap.add_argument("--scenario", help="Path or ID of a single scenario to run")
    ap.add_argument("--all", action="store_true", help="Run all scenarios in scenarios/")
    ap.add_argument("--replay-skill", help="Replay a frozen skill package without calling Codex")
    ap.add_argument("--skill-file", help="Run a specific skill_node.py through audit + Dora + judge")
    ap.add_argument("--outer-agent", default="antigravity", help="Agent label for --skill-file runs")
    ap.add_argument("--round", type=int, default=1, help="Round index for --skill-file runs")
    ap.add_argument("--max-rounds", type=int, default=None)
    ap.add_argument("--reasoning", default="medium")
    ap.add_argument("--video-fps", type=int, default=5, help="Sim capture fps for --export-mp4")
    ap.add_argument("--export-mp4", action="store_true", help="Encode 2x H.264 MP4 during --replay-skill")
    ap.add_argument("--speed", type=float, default=2.0, help="Playback speed multiplier for --export-mp4")
    args = ap.parse_args()

    # Health check arena
    health = http_json(args.arena, "GET", "/health")
    print(f"[orchestrate] Arena healthy: {health}", flush=True)

    if args.smoke:
        run_smoke(args.arena, args.dora_bin, args.python_bin)
        return
    if args.replay_skill:
        replay_frozen_skill(
            args.replay_skill,
            args.arena,
            args.dora_bin,
            args.python_bin,
            video_fps=args.video_fps,
            export_mp4=args.export_mp4,
            speed=args.speed,
        )
        return
    if args.skill_file:
        if not args.scenario:
            ap.error("--skill-file requires --scenario")
        p = Path(args.scenario)
        if not p.is_file():
            p = SCENARIOS_DIR / (args.scenario if args.scenario.endswith(".json") else f"{args.scenario}.json")
        v = run_skill_file_trial(
            scenario_path=p,
            skill_file=Path(args.skill_file),
            arena_url=args.arena,
            dora_bin=args.dora_bin,
            python_bin=args.python_bin,
            round_idx=args.round,
            outer_agent=args.outer_agent,
        )
        if not v.get("passed"):
            sys.exit(2)
        return

    paths: list[Path] = []
    if args.all:
        paths = sorted(SCENARIOS_DIR.glob("*.json"))
    elif args.scenario:
        p = Path(args.scenario)
        if not p.is_file():
            p = SCENARIOS_DIR / (args.scenario if args.scenario.endswith(".json") else f"{args.scenario}.json")
        paths = [p]
    else:
        ap.error("Specify --smoke, --scenario <id>, --all, or --replay-skill <id>")

    results = []
    for p in paths:
        res = run_scenario(
            scenario_path=p,
            arena_url=args.arena,
            dora_bin=args.dora_bin,
            python_bin=args.python_bin,
            max_rounds_override=args.max_rounds,
            reasoning_effort=args.reasoning,
        )
        results.append(res)

    report = {
        "total": len(results),
        "passed": sum(1 for r in results if r["passed"]),
        "results": results,
    }
    (RUNS_DIR / "batch_report.json").write_text(json.dumps(report, indent=2), encoding="utf-8")
    print("\n================ FINAL BATCH REPORT ================", flush=True)
    print(json.dumps(report, indent=2), flush=True)
    if report["passed"] != report["total"]:
        sys.exit(2)


if __name__ == "__main__":
    main()
