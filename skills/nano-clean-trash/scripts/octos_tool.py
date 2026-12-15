"""Octos plugin tool wrapper for 清扫垃圾 (`nano-clean-trash`).

Protocol:
  argv[1]: tool name (nano_clean_trash_status | nano_clean_trash_run)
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


def _run_clean_cli(subargs):
    try:
        pw = password_for(DEFAULT_HOST)
    except Exception as exc:
        _emit(False, {"success": False, "output": f"credential_error: {exc}"})

    env = os.environ.copy()
    env["NANO_ROBOT_PASSWORD"] = pw
    env["PYTHONUTF8"] = "1"
    env["PYTHONIOENCODING"] = "utf-8"
    cmd = [sys.executable, "-X", "utf8", "-B", str(HERE / "clean_trash.py"), *subargs]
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

    if tool_name == "nano_clean_trash_status":
        cli_args = ["status"]
        if bool(args.get("clear_stop", False)):
            cli_args.append("--clear-stop")
        if bool(args.get("no_head_scan", False)):
            cli_args.append("--no-head-scan")
        _run_clean_cli(cli_args)
        return

    if tool_name == "nano_clean_trash_run":
        area_clear = bool(args.get("area_clear_confirmed", True))
        dry_run = bool(args.get("dry_run", False))
        clear_stop = bool(args.get("clear_stop", False))
        max_items = args.get("max_items", 2)
        max_iters = args.get("max_dock_iters", 14)
        cli_args = ["run"]
        if dry_run:
            cli_args.append("--dry-run")
        elif area_clear:
            cli_args.append("--area-clear-confirmed")
        if clear_stop:
            cli_args.append("--clear-stop")
        if isinstance(max_items, int) and 1 <= max_items <= 5:
            cli_args.extend(["--max-items", str(max_items)])
        if isinstance(max_iters, int) and 1 <= max_iters <= 20:
            cli_args.extend(["--max-dock-iters", str(max_iters)])
        _run_clean_cli(cli_args)
        return

    _emit(False, {"success": False, "output": f"unknown tool: {tool_name}"})


if __name__ == "__main__":
    main()
