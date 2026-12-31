"""Self-contained Octos plugin tool wrapper for 把纸杯放到抽屉里 (`nano-cup-to-drawer`).

Protocol:
  argv[1]: tool name (
    nano_cup_to_drawer_status |
    nano_cup_to_drawer_run |
    nano_cup_to_drawer_table_handover |
    nano_cup_to_drawer_nav_open_place
  )
  stdin:   JSON arguments object
  stdout:  JSON {"success": bool, "output": str}
"""
import importlib.util
import json
import os
import subprocess
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
SKILL_DIR = HERE.parent
VENDOR_DIR = SKILL_DIR / ".vendor"


def _candidate_lib_paths() -> list[Path]:
    out = []
    for cand in (
        VENDOR_DIR,
        *(anc / "nano_sky" / "session" / "vision_lib" for anc in HERE.parents),
        *(anc / "nano控制" / "NanoPad" / "lib" for anc in HERE.parents),
    ):
        if cand.is_dir() and cand not in out:
            out.append(cand)
    return out


def _add_candidate_lib_paths():
    for cand in _candidate_lib_paths():
        if str(cand) not in sys.path:
            sys.path.insert(0, str(cand))


def _is_on_robot_linux() -> bool:
    if os.environ.get("NANO_LOCAL_EXEC", "").strip().lower() in ("1", "true", "yes"):
        return True
    return os.name == "posix" and Path("/dev/serial/by-id").is_dir()


def _ensure_runtime_deps():
    """Ensure `cv2`, `onnxruntime`, `PIL`, `numpy` (and `paramiko` when remote) are importable."""
    _add_candidate_lib_paths()
    pkg_map = {
        "cv2": "opencv-python-headless",
        "onnxruntime": "onnxruntime",
        "PIL": "Pillow",
        "numpy": "numpy",
    }
    if not _is_on_robot_linux():
        pkg_map["paramiko"] = "paramiko"
    missing = [pkg for mod, pkg in pkg_map.items() if importlib.util.find_spec(mod) is None]
    if not missing:
        return
    VENDOR_DIR.mkdir(parents=True, exist_ok=True)
    subprocess.run(
        [
            sys.executable,
            "-m",
            "pip",
            "install",
            "--quiet",
            "--disable-pip-version-check",
            "--target",
            str(VENDOR_DIR),
            *missing,
        ],
        check=False,
        capture_output=True,
        timeout=240,
    )
    _add_candidate_lib_paths()


CONTROLLER_PY = HERE / "bimanual_block_cup_to_drawer_task.py"


def _read_args() -> dict:
    raw = sys.stdin.read().strip()
    if not raw:
        return {}
    try:
        data = json.loads(raw)
        return data if isinstance(data, dict) else {}
    except Exception:
        return {}


def _emit(success: bool, payload):
    text = payload if isinstance(payload, str) else json.dumps(payload, ensure_ascii=False)
    print(json.dumps({"success": bool(success), "output": text}, ensure_ascii=True))
    sys.exit(0)


def _extract_last_json_obj(stdout: str):
    if not stdout:
        return None
    lines = stdout.splitlines()
    for i in range(len(lines) - 1, -1, -1):
        s = lines[i].strip()
        if s.startswith("{"):
            chunk = "\n".join(lines[i:])
            end_brace = chunk.rfind("}")
            if end_brace != -1:
                try:
                    return json.loads(chunk[: end_brace + 1])
                except Exception:
                    continue
    return None


def _attach_run_snapshots(parsed: dict) -> dict:
    out_dir = parsed.get("out_dir")
    if out_dir and Path(out_dir).is_dir():
        od = Path(out_dir)
        snaps = {}
        for key, fname in (
            ("left_block_picked_head", "01d-left-block-picked-head.jpg"),
            ("both_held_head", "02d-both-block-and-cup-held-head.jpg"),
            ("block_in_cup_head", "03c-after-block-in-cup-tucked-head.jpg"),
            ("cabinet_docked_head", "04c-cabinet-docked-head.jpg"),
            ("drawer_opened_head", "05-drawer-pulled-open-final-head.jpg"),
            ("cup_inside_drawer_head", "05c-cup-inside-drawer-before-release-head.jpg"),
            ("drawer_closed_final_head", "07-drawer-closed-final-head.jpg"),
        ):
            fp = od / fname
            if fp.is_file():
                snaps[key] = str(fp)
        if snaps:
            parsed["snapshots"] = snaps
    return parsed


def _run_controller(cli_args: list, args: dict, is_dry_run: bool = False):
    if not CONTROLLER_PY.is_file():
        _emit(False, {"success": False, "result": "controller_missing", "output": f"Missing {CONTROLLER_PY}"})

    _ensure_runtime_deps()
    if str(HERE) not in sys.path:
        sys.path.insert(0, str(HERE))
    import robot_auth

    ip_override = (args.get("robot_ip") or "").strip() or None
    host, user, pw = robot_auth.resolve_robot_target(ip_override=ip_override)

    env = os.environ.copy()
    if _is_on_robot_linux():
        env["NANO_LOCAL_EXEC"] = "1"
    env["NANO_ROBOT_IP"] = host
    env["NANO_ROBOT_USER"] = user
    if pw:
        env["NANO_ROBOT_PASSWORD"] = pw
    env["PYTHONUTF8"] = "1"
    env["PYTHONIOENCODING"] = "utf-8"
    extra_py = [str(c) for c in _candidate_lib_paths()]
    if extra_py:
        prev_pp = env.get("PYTHONPATH", "")
        env["PYTHONPATH"] = os.pathsep.join(extra_py + ([prev_pp] if prev_pp else []))

    p = subprocess.run(
        [sys.executable, "-X", "utf8", "-B", str(CONTROLLER_PY), *cli_args],
        capture_output=True,
        text=True,
        env=env,
        cwd=str(SKILL_DIR),
        encoding="utf-8",
        errors="replace",
    )
    stdout = (p.stdout or "").strip()
    stderr = (p.stderr or "").strip()

    parsed = _extract_last_json_obj(stdout)
    if isinstance(parsed, dict):
        if cli_args and cli_args[0] == "status":
            # Also attach `BIMANUAL_TABLE_SCENE` trailing block if present
            marker = "BIMANUAL_TABLE_SCENE:"
            if marker in stdout:
                tail_scene = _extract_last_json_obj(stdout.split(marker, 1)[1])
                if isinstance(tail_scene, dict) and parsed is tail_scene:
                    first_part = _extract_last_json_obj(stdout.split(marker, 1)[0])
                    if isinstance(first_part, dict):
                        first_part["bimanual_table_scene"] = tail_scene
                        parsed = first_part
            parsed["success"] = bool(parsed.get("ok", p.returncode == 0))
            if is_dry_run:
                parsed["dry_run"] = True
                parsed["result"] = "dry_run"
            else:
                parsed["result"] = "status_ok" if parsed["success"] else "status_failed"
        else:
            parsed = _attach_run_snapshots(parsed)
            parsed["result"] = "cup_placed_in_drawer" if parsed.get("success") else "run_failed"
        _emit(bool(parsed.get("success", p.returncode == 0)) and (p.returncode == 0), parsed)

    _emit(
        p.returncode == 0,
        {
            "success": p.returncode == 0,
            "result": "cli_error" if p.returncode != 0 else "ok",
            "returncode": p.returncode,
            "stdout": stdout[-1200:],
            "stderr": stderr[-800:],
        },
    )


def main():
    if len(sys.argv) < 2:
        _emit(False, {"success": False, "output": "missing tool name"})
    tool_name = sys.argv[1].strip()
    args = _read_args()

    if tool_name == "nano_cup_to_drawer_status":
        cli_args = ["status"]
        if bool(args.get("clear_stop", False)):
            cli_args.append("--clear-stop")
        _run_controller(cli_args, args=args, is_dry_run=False)
        return

    mode_map = {
        "nano_cup_to_drawer_run": "run",
        "nano_cup_to_drawer_table_handover": "step-table-and-handover",
        "nano_cup_to_drawer_nav_open_place": "step-nav-open-place",
    }
    if tool_name in mode_map:
        dry_run = bool(args.get("dry_run", False))
        area_clear = bool(args.get("area_clear_confirmed", True))
        clear_stop = bool(args.get("clear_stop", True))
        close_after = bool(args.get("close_drawer_after", True))
        if dry_run:
            cli_args = ["status"]
            if clear_stop:
                cli_args.append("--clear-stop")
            _run_controller(cli_args, args=args, is_dry_run=True)
            return
        if not area_clear:
            _emit(
                False,
                {
                    "success": False,
                    "result": "refused",
                    "output": "安全拦截：请先确认机器人周围 1 米内无人且无障碍物后再启动把纸杯放到抽屉里任务。",
                },
            )
        cli_args = [mode_map[tool_name], "--area-clear-confirmed"]
        if clear_stop:
            cli_args.append("--clear-stop")
        if not close_after:
            cli_args.append("--no-close-drawer-after")
        _run_controller(cli_args, args=args, is_dry_run=False)
        return

    _emit(False, {"success": False, "output": f"unknown tool: {tool_name}"})


if __name__ == "__main__":
    main()
