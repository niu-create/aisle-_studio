"""Octos plugin tool wrapper for nano-mobile-grasp.

Protocol:
  argv[1]: tool name (nano_stop_all | nano_mobile_grasp_status | nano_mobile_grasp_dock | nano_mobile_grasp_run)
  stdin:   JSON arguments object
  stdout:  JSON {"success": bool, "output": str}
"""
import ctypes
from ctypes import wintypes
import json
import os
import subprocess
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
DEFAULT_HOST = os.environ.get("NANO_ROBOT_HOST", "HwHiAiUser@192.168.1.109")


class Credential(ctypes.Structure):
    _fields_ = [
        ("Flags", wintypes.DWORD),
        ("Type", wintypes.DWORD),
        ("TargetName", wintypes.LPWSTR),
        ("Comment", wintypes.LPWSTR),
        ("LastWritten", wintypes.FILETIME),
        ("BlobSize", wintypes.DWORD),
        ("Blob", ctypes.c_void_p),
        ("Persist", wintypes.DWORD),
        ("AttributeCount", wintypes.DWORD),
        ("Attributes", ctypes.c_void_p),
        ("TargetAlias", wintypes.LPWSTR),
        ("UserName", wintypes.LPWSTR),
    ]


def password_for(target):
    env_pw = os.environ.get("NANO_ROBOT_PASSWORD")
    if env_pw:
        return env_pw
    if os.name != "nt":
        raise RuntimeError("NANO_ROBOT_PASSWORD is not set")
    api = ctypes.WinDLL("advapi32", use_last_error=True)
    ptr = ctypes.POINTER(Credential)()
    if not api.CredReadW("Octos/Nano/" + target, 1, 0, ctypes.byref(ptr)):
        raise RuntimeError("Robot login missing from Windows Credential Manager for " + target)
    try:
        entry = ptr.contents
        return ctypes.string_at(entry.Blob, entry.BlobSize).decode("utf-16-le")
    finally:
        api.CredFree(ptr)


def _read_args():
    raw = sys.stdin.read().strip()
    if not raw:
        return {}
    try:
        data = json.loads(raw)
        return data if isinstance(data, dict) else {}
    except Exception:
        return {}


def _emit(success, payload):
    text = payload if isinstance(payload, str) else json.dumps(payload, ensure_ascii=False)
    print(json.dumps({"success": bool(success), "output": text}, ensure_ascii=True))
    sys.exit(0)


def _run_mobile_cli(subargs):
    try:
        pw = password_for(DEFAULT_HOST)
    except Exception as exc:
        _emit(False, {"success": False, "output": f"credential_error: {exc}"})

    env = os.environ.copy()
    env["NANO_ROBOT_PASSWORD"] = pw
    env["PYTHONUTF8"] = "1"
    env["PYTHONIOENCODING"] = "utf-8"
    cmd = [sys.executable, "-X", "utf8", "-B", str(HERE / "mobile_grasp.py"), *subargs]
    p = subprocess.run(cmd, capture_output=True, text=True, env=env, encoding="utf-8", errors="replace")
    stdout = (p.stdout or "").strip()
    stderr = (p.stderr or "").strip()
    if stdout:
        last_line = stdout.splitlines()[-1].strip()
        try:
            parsed = json.loads(last_line)
            _emit(bool(parsed.get("success", p.returncode == 0)), parsed)
        except Exception:
            pass
    _emit(
        p.returncode == 0,
        {"success": p.returncode == 0, "returncode": p.returncode, "stdout": stdout, "stderr": stderr[-500:]},
    )


def main():
    if len(sys.argv) < 2:
        _emit(False, {"success": False, "output": "missing tool name"})
    tool_name = sys.argv[1].strip()
    args = _read_args()

    if tool_name == "nano_stop_all":
        _run_mobile_cli(["stop"])
        return

    if tool_name == "nano_mobile_grasp_status":
        cli_args = ["status"]
        if bool(args.get("clear_stop", False)):
            cli_args.append("--clear-stop")
        _run_mobile_cli(cli_args)
        return

    if tool_name in ("nano_mobile_grasp_dock", "nano_mobile_grasp_run"):
        area_clear = bool(args.get("area_clear_confirmed", False))
        dry_run = bool(args.get("dry_run", False))
        clear_stop = bool(args.get("clear_stop", False))
        max_iters = args.get("max_dock_iters")
        if not area_clear and not dry_run:
            _emit(
                False,
                {
                    "success": False,
                    "result": "refused",
                    "output": "安全拦截：本技能将移动机器人全向底盘及机械臂，必须先由现场人员明确确认机器人周围 1 米范围内无人且地面无障碍（area_clear_confirmed=true）后方可启动。若仅做三路相机定位预检，请传 dry_run=true。",
                },
            )
        sub = "dock" if tool_name == "nano_mobile_grasp_dock" else "run"
        cli_args = [sub]
        if dry_run:
            cli_args.append("--dry-run")
        if area_clear:
            cli_args.append("--area-clear-confirmed")
        if clear_stop:
            cli_args.append("--clear-stop")
        if isinstance(max_iters, int) and 1 <= max_iters <= 15:
            cli_args.extend(["--max-dock-iters", str(max_iters)])
        _run_mobile_cli(cli_args)
        return

    _emit(False, {"success": False, "output": f"unknown tool: {tool_name}"})


if __name__ == "__main__":
    main()
