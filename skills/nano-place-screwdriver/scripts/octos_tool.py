"""Self-contained Octos plugin tool wrapper for 摆放螺丝刀 (`nano-place-screwdriver`).

Protocol:
  argv[1]: tool name (nano_screwdriver_status | nano_screwdriver_run)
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


def _add_candidate_lib_paths():
    for cand in (
        VENDOR_DIR,
        *(anc / "nano_sky" / "session" / "vision_lib" for anc in HERE.parents),
        *(anc / "nano控制" / "NanoPad" / "lib" for anc in HERE.parents),
        Path(r"D:\nano控制\NanoPad\lib"),
    ):
        if cand.is_dir() and str(cand) not in sys.path:
            sys.path.insert(0, str(cand))


def _ensure_runtime_deps():
    """Ensure `cv2` (opencv-python-headless) and `paramiko` are importable on any newly cloned machine.
    If missing, automatically provisions them once into `<skill>/.vendor`.
    """
    _add_candidate_lib_paths()
    missing = []
    if importlib.util.find_spec("cv2") is None:
        missing.append("opencv-python-headless")
    if importlib.util.find_spec("paramiko") is None:
        missing.append("paramiko")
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
        timeout=180,
    )
    _add_candidate_lib_paths()


def _find_controller_dir() -> Path:
    """Prefer bundled `scripts/screwdriver_rack_task.py` inside this skill package (100% portable)."""
    env_dir = os.environ.get("NANO_SKY_ROOT")
    if env_dir and (Path(env_dir) / "screwdriver_rack_task.py").is_file():
        return Path(env_dir)
    if (HERE / "screwdriver_rack_task.py").is_file():
        return HERE
    for anc in HERE.parents:
        cand = anc / "nano_sky"
        if (cand / "screwdriver_rack_task.py").is_file():
            return cand
    return HERE


CONTROLLER_DIR = _find_controller_dir()
CONTROLLER_PY = CONTROLLER_DIR / "screwdriver_rack_task.py"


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


def _enrich_with_rack_hole(parsed: dict) -> dict:
    try:
        snaps = parsed.get("snapshots") or {}
        head_p = snaps.get("head")
        rw_p = snaps.get("rwrist")
        if str(CONTROLLER_DIR) not in sys.path:
            sys.path.insert(0, str(CONTROLLER_DIR))
        import screwdriver_rack_task as srt
        import numpy as np
        from PIL import Image

        if rw_p and Path(rw_p).is_file() and "screwdriver_black_collar" not in parsed:
            rgb_rw = np.asarray(Image.open(rw_p).convert("RGB"))
            parsed["screwdriver_black_collar"] = srt.detect_black_collar_2d(
                rgb_rw, roi_box=(10, 0, 638, 476), min_cyan_area=120
            )
        if head_p and Path(head_p).is_file():
            rgb_h = np.asarray(Image.open(head_p).convert("RGB"))
            parsed["rack_hole"] = srt.detect_rack_row2_right1_hole_head(rgb_h)
    except Exception as exc:
        parsed["vision_enrich_note"] = str(exc)
    return parsed


def _attach_run_snapshots(parsed: dict) -> dict:
    out_dir = parsed.get("out_dir")
    if out_dir and Path(out_dir).is_dir():
        od = Path(out_dir)
        snaps = {}
        for key, fname in (
            ("grasped_rwrist", "01c-screw-grasped-rwrist.jpg"),
            ("hover_hole_head", "02-screw-hover-rack-hole-head.jpg"),
            ("aligned_head", "02c-screw-hole-aligned-verified-head.jpg"),
            ("low_align_head", "02b-screw-low-hole-align-head.jpg"),
            ("final_head", "03-screw-inserted-final-head.jpg"),
        ):
            fp = od / fname
            if fp.is_file():
                snaps[key] = str(fp)
        parsed["snapshots"] = snaps
    return parsed


def _run_controller(cli_args: list, is_dry_run: bool = False):
    if not CONTROLLER_PY.is_file():
        _emit(False, {"success": False, "result": "controller_missing", "output": f"Missing {CONTROLLER_PY}"})

    _ensure_runtime_deps()
    env = os.environ.copy()
    env["PYTHONUTF8"] = "1"
    env["PYTHONIOENCODING"] = "utf-8"
    if VENDOR_DIR.is_dir():
        prev_pp = env.get("PYTHONPATH", "")
        env["PYTHONPATH"] = f"{VENDOR_DIR}{os.pathsep}{prev_pp}" if prev_pp else str(VENDOR_DIR)

    cmd = [sys.executable, "-X", "utf8", "-B", str(CONTROLLER_PY), *cli_args]
    p = subprocess.run(
        cmd,
        capture_output=True,
        text=True,
        env=env,
        cwd=str(CONTROLLER_DIR),
        encoding="utf-8",
        errors="replace",
    )
    stdout = (p.stdout or "").strip()
    stderr = (p.stderr or "").strip()

    parsed = _extract_last_json_obj(stdout)
    if isinstance(parsed, dict):
        if cli_args and cli_args[0] == "status":
            parsed = _enrich_with_rack_hole(parsed)
            parsed["success"] = bool(parsed.get("ok", p.returncode == 0))
            if is_dry_run:
                parsed["dry_run"] = True
                parsed["result"] = "dry_run"
            else:
                parsed["result"] = "status_ok" if parsed["success"] else "status_failed"
        else:
            parsed = _attach_run_snapshots(parsed)
            parsed["result"] = "placed_in_rack" if parsed.get("success") else "run_failed"
        _emit(bool(parsed.get("success", p.returncode == 0)), parsed)

    _emit(
        p.returncode == 0,
        {
            "success": p.returncode == 0,
            "result": "cli_error" if p.returncode != 0 else "ok",
            "returncode": p.returncode,
            "stdout": stdout[-800:],
            "stderr": stderr[-600:],
        },
    )


def main():
    if len(sys.argv) < 2:
        _emit(False, {"success": False, "output": "missing tool name"})
    tool_name = sys.argv[1].strip()
    args = _read_args()

    if tool_name == "nano_screwdriver_status":
        cli_args = ["status"]
        if bool(args.get("clear_stop", False)):
            cli_args.append("--clear-stop")
        _run_controller(cli_args, is_dry_run=False)
        return

    if tool_name == "nano_screwdriver_run":
        dry_run = bool(args.get("dry_run", False))
        area_clear = bool(args.get("area_clear_confirmed", True))
        clear_stop = bool(args.get("clear_stop", False))
        if dry_run:
            cli_args = ["status"]
            if clear_stop:
                cli_args.append("--clear-stop")
            _run_controller(cli_args, is_dry_run=True)
            return
        if not area_clear:
            _emit(
                False,
                {
                    "success": False,
                    "result": "refused",
                    "output": "安全拦截：请先确认右臂工作区 50 厘米内无人且无遮挡后再启动摆放螺丝刀。",
                },
            )
        cli_args = ["run", "--area-clear-confirmed"]
        if clear_stop:
            cli_args.append("--clear-stop")
        _run_controller(cli_args, is_dry_run=False)
        return

    _emit(False, {"success": False, "output": f"unknown tool: {tool_name}"})


if __name__ == "__main__":
    main()
