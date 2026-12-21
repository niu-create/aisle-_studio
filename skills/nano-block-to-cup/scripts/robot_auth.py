"""Portable cross-machine robot SSH config & credential resolver for Adora Nano skills.

Resolution priority (works on any Windows / Linux / macOS machine after `git clone`):
  1. Explicit overrides / environment variables: `NANO_ROBOT_IP`, `NANO_ROBOT_USER`, `NANO_ROBOT_PASSWORD`
  2. Git-ignored local config file `robot_config.local.json` in skill root, `nano_skills/`, repo root, or `~/.octos/`
  3. Windows Credential Manager (`Octos/Nano/<user>@<ip>`, `Octos/Nano/<ip>`) on Windows
  4. Standard SSH agent / `~/.ssh/id_*` key authentication if passwordless SSH is configured
"""
from contextlib import contextmanager
import ctypes
from ctypes import wintypes
import json
import os
from pathlib import Path
from typing import Optional, Tuple

import paramiko

HERE = Path(__file__).resolve().parent


def _candidate_config_paths() -> list[Path]:
    cands = []
    env_cfg = os.environ.get("NANO_ROBOT_CONFIG")
    if env_cfg:
        cands.append(Path(env_cfg))
    for base in [HERE, HERE.parent, HERE.parent.parent, HERE.parent.parent.parent, Path.home() / ".octos"]:
        cands.append(base / "robot_config.local.json")
        cands.append(base / "nano_skills" / "robot_config.local.json")
    return cands


def load_robot_config() -> dict:
    for p in _candidate_config_paths():
        try:
            if p.is_file():
                data = json.loads(p.read_text(encoding="utf-8"))
                if isinstance(data, dict):
                    return data
        except Exception:
            continue
    return {}


def _read_win_cred(targets: Tuple[str, ...]) -> Optional[str]:
    if os.name != "nt":
        return None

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

    try:
        api = ctypes.WinDLL("advapi32", use_last_error=True)
    except Exception:
        return None

    for target in targets:
        ptr = ctypes.POINTER(Credential)()
        if api.CredReadW(target, 1, 0, ctypes.byref(ptr)):
            try:
                entry = ptr.contents
                return ctypes.string_at(entry.Blob, entry.BlobSize).decode("utf-16-le")
            finally:
                api.CredFree(ptr)
    return None


def resolve_robot_target(ip_override: Optional[str] = None, user_override: Optional[str] = None) -> Tuple[str, str, Optional[str]]:
    cfg = load_robot_config()
    host = (ip_override or os.environ.get("NANO_ROBOT_IP") or cfg.get("robot_ip") or "192.168.1.164").strip()
    user = (user_override or os.environ.get("NANO_ROBOT_USER") or cfg.get("robot_user") or "HwHiAiUser").strip()
    if "@" in host:
        user, host = host.split("@", 1)

    pw = os.environ.get("NANO_ROBOT_PASSWORD") or cfg.get("robot_password")
    if not pw:
        pw = _read_win_cred(
            (
                f"Octos/Nano/{user}@{host}",
                f"Octos/Nano/{host}",
                "Octos/Nano/HwHiAiUser@192.168.1.164",
                "Octos/Nano/HwHiAiUser@192.168.1.109",
            )
        )
    return host, user, pw


@contextmanager
def open_robot_ssh(ip_override: Optional[str] = None, user_override: Optional[str] = None):
    host, user, pw = resolve_robot_target(ip_override=ip_override, user_override=user_override)
    cl = paramiko.SSHClient()
    cl.set_missing_host_key_policy(paramiko.AutoAddPolicy())
    try:
        if pw:
            cl.connect(
                host,
                username=user,
                password=pw,
                allow_agent=False,
                look_for_keys=False,
                timeout=12,
                banner_timeout=18,
                auth_timeout=12,
            )
        else:
            # Support passwordless SSH keys (`~/.ssh/id_ed25519` / `id_rsa`) on Linux/macOS/Windows!
            cl.connect(
                host,
                username=user,
                allow_agent=True,
                look_for_keys=True,
                timeout=12,
                banner_timeout=18,
                auth_timeout=12,
            )
    except Exception as exc:
        hint = (
            f"无法通过 SSH 连接 Nano 机器人 ({user}@{host}): {exc}。"
            "新机器首次拉取代码后请运行 `powershell -ExecutionPolicy Bypass -File nano_skills/setup_and_install.ps1 "
            "-RobotIp <机器人IP> -RobotPassword <密码>`，或设置环境变量 NANO_ROBOT_IP / NANO_ROBOT_PASSWORD。"
        )
        raise RuntimeError(hint) from exc

    tr = cl.get_transport()
    if tr is not None:
        tr.set_keepalive(10)
    try:
        yield cl
    finally:
        cl.close()
