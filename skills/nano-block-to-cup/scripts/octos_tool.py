"""Self-contained Octos plugin tool wrapper for 木桌抓方块放纸杯 (`nano-block-to-cup`).

100% standalone & cross-machine portable:
  - Runs the bundled `scripts/table_block_to_cup.py` right inside this skill package (zero external repo path dependency!).
  - Supports robot IP / SSH user / password via tool arguments (`robot_ip`), environment variables
    (`NANO_ROBOT_IP`, `NANO_ROBOT_USER`, `NANO_ROBOT_PASSWORD`), `robot_config.local.json`, Windows Credential Manager,
    or passwordless SSH keys (`~/.ssh/id_*`).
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


def _candidate_lib_paths():
    cands = [VENDOR_DIR]
    cands.extend(anc / "nano_sky" / "session" / "vision_lib" for anc in HERE.parents)
    cands.extend(anc / "nano控制" / "NanoPad" / "lib" for anc in HERE.parents)
    return [c for c in cands if c.is_dir()]


def _ensure_runtime_deps():
    """Ensure `numpy`, `cv2`, `PIL`, `onnxruntime`, and `paramiko` are importable on any newly cloned machine.
    If missing, automatically provisions them once into `<skill>/.vendor`.
    """
    for cand in _candidate_lib_paths():
        if str(cand) not in sys.path:
            sys.path.insert(0, str(cand))
    pkg_map = (
        ("numpy", "numpy"),
        ("cv2", "opencv-python-headless"),
        ("PIL", "Pillow"),
        ("onnxruntime", "onnxruntime"),
        ("paramiko", "paramiko"),
    )
    missing = [wheel for mod, wheel in pkg_map if importlib.util.find_spec(mod) is None]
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
    if VENDOR_DIR.is_dir() and str(VENDOR_DIR) not in sys.path:
        sys.path.insert(0, str(VENDOR_DIR))


sys.path.insert(0, str(HERE))
import robot_auth  # noqa: E402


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


def _extract_trailing_json(stdout: str):
    for marker in ("\n{\n", "\n{"):
        idx = stdout.rfind(marker)
        cand = stdout[idx + 1 :] if idx >= 0 else (stdout if stdout.startswith("{") else "")
        if cand:
            try:
                return json.loads(cand)
            except Exception:
                continue
    return None


def main():
    if len(sys.argv) < 2:
        _emit(False, {"success": False, "output": "missing tool name"})
    tool_name = sys.argv[1].strip()
    args = _read_args()

    tool_to_mode = {
        "nano_block_to_cup_status": "status",
        "nano_block_to_cup_run": "run",
        "nano_block_to_cup_pick": "pick",
        "nano_block_to_cup_place": "place",
    }
    mode = tool_to_mode.get(tool_name)
    if mode is None:
        _emit(False, {"success": False, "output": f"unknown tool: {tool_name}"})

    area_clear = bool(args.get("area_clear_confirmed", True))
    clear_stop = bool(args.get("clear_stop", False))
    robot_ip = args.get("robot_ip")

    if mode != "status" and not area_clear:
        _emit(
            False,
            {
                "success": False,
                "result": "refused",
                "output": "安全拦截：请确认机器人周围及木桌/抽屉柜操作区无人员阻挡（area_clear_confirmed=true）后再启动实机运动。",
            },
        )

    _ensure_runtime_deps()
    host, user, pw = robot_auth.resolve_robot_target(ip_override=robot_ip)

    if clear_stop:
        try:
            with robot_auth.open_robot_ssh(ip_override=host, user_override=user) as cl:
                _, out, _ = cl.exec_command("rm -f /tmp/dora_stop && echo OK", timeout=6)
                out.read()
        except Exception as exc:
            _emit(False, {"success": False, "error": f"clear_stop_failed: {exc}"})

    controller_py = HERE / "table_block_to_cup.py"
    cli_args = [mode] + (["--area-clear-confirmed"] if mode != "status" else [])

    env = os.environ.copy()
    env["NANO_ROBOT_IP"] = host
    env["NANO_ROBOT_USER"] = user
    if pw:
        env["NANO_ROBOT_PASSWORD"] = pw
    env["PYTHONUTF8"] = "1"
    env["PYTHONIOENCODING"] = "utf-8"
    extra_py = [str(c) for c in _candidate_lib_paths()]
    if extra_py:
        old_pp = env.get("PYTHONPATH", "")
        env["PYTHONPATH"] = os.pathsep.join(extra_py + ([old_pp] if old_pp else []))

    p = subprocess.run(
        [sys.executable, "-X", "utf8", "-B", str(controller_py), *cli_args],
        cwd=str(SKILL_DIR),
        capture_output=True,
        text=True,
        env=env,
        encoding="utf-8",
        errors="replace",
    )
    stdout = (p.stdout or "").strip()
    stderr = (p.stderr or "").strip()
    parsed = _extract_trailing_json(stdout)
    if isinstance(parsed, dict):
        ok = bool(parsed.get("success", parsed.get("ok", p.returncode == 0)))
        _emit(ok and (p.returncode == 0), parsed)

    _emit(
        p.returncode == 0,
        {"success": p.returncode == 0, "returncode": p.returncode, "stdout": stdout[-2000:], "stderr": stderr[-800:]},
    )


if __name__ == "__main__":
    main()
