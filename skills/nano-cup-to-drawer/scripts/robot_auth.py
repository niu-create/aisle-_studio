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
import signal
import subprocess
from typing import Optional, Tuple

HERE = Path(__file__).resolve().parent


def _candidate_config_paths() -> list[Path]:
    cands = []
    env_cfg = os.environ.get("NANO_ROBOT_CONFIG")
    if env_cfg:
        cands.append(Path(env_cfg))
    bases = [HERE, *list(HERE.parents), Path.home() / ".octos"]
    for base in bases:
        cands.append(base / "robot_config.local.json")
        cands.append(base / "nano_skills" / "robot_config.local.json")
    return cands


def load_robot_config() -> dict:
    for p in _candidate_config_paths():
        try:
            if p.is_file():
                data = json.loads(p.read_text(encoding="utf-8-sig"))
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
    host = (ip_override or os.environ.get("NANO_ROBOT_IP") or cfg.get("robot_ip") or "192.168.1.217").strip()
    user = (user_override or os.environ.get("NANO_ROBOT_USER") or cfg.get("robot_user") or "HwHiAiUser").strip()
    if "@" in host:
        user, host = host.split("@", 1)

    pw = os.environ.get("NANO_ROBOT_PASSWORD") or cfg.get("robot_password")
    if not pw:
        pw = _read_win_cred(
            (
                f"Octos/Nano/{user}@{host}",
                f"Octos/Nano/{host}",
                "Octos/Nano/HwHiAiUser@192.168.1.217",
                "Octos/Nano/HwHiAiUser@192.168.1.164",
                "Octos/Nano/HwHiAiUser@192.168.1.109",
            )
        )
    return host, user, pw


def _make_lan_sock(host: str, port: int = 22, timeout: float = 12.0):
    """Bind directly to a same-/24 local NIC if present so Windows TUN/VPN proxies (e.g. Meta Tunnel 198.18.0.1) never hijack LAN SSH."""
    import socket  # noqa: PLC0415

    parts = host.strip().split(".")
    if len(parts) != 4 or not all(p.isdigit() for p in parts):
        return None
    prefix = ".".join(parts[:3]) + "."
    local_ip = None
    for info in socket.getaddrinfo(socket.gethostname(), None, socket.AF_INET):
        cand = info[4][0]
        if cand.startswith(prefix):
            local_ip = cand
            break
    if not local_ip:
        return None
    s = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    s.bind((local_ip, 0))
    s.settimeout(timeout)
    s.connect((host, port))
    return s


def is_running_on_robot() -> bool:
    """Return True when executing directly on the Adora Nano Linux SBC (`orangepiaipro-20t`)."""
    if os.environ.get("NANO_FORCE_SSH", "").strip().lower() in ("1", "true", "yes"):
        return False
    if os.environ.get("NANO_LOCAL_EXEC", "").strip().lower() in ("1", "true", "yes"):
        return True
    return os.name == "posix" and Path("/dev/serial/by-id").is_dir()


class _LocalChannel:
    def __init__(self, proc: subprocess.Popen):
        self.proc = proc
        self._closed = False

    def recv(self, nbytes: int = 65536) -> bytes:
        if self._closed or self.proc.stdout is None:
            return b""
        try:
            return os.read(self.proc.stdout.fileno(), nbytes)
        except Exception:
            return b""

    def recv_exit_status(self) -> int:
        return int(self.proc.wait())

    def close(self) -> None:
        if self._closed:
            return
        self._closed = True
        if self.proc.poll() is None:
            try:
                if os.name == "posix":
                    os.killpg(os.getpgid(self.proc.pid), signal.SIGTERM)
                else:
                    self.proc.terminate()
            except Exception:
                pass
            try:
                self.proc.wait(timeout=0.5)
            except Exception:
                try:
                    if os.name == "posix":
                        os.killpg(os.getpgid(self.proc.pid), signal.SIGKILL)
                    else:
                        self.proc.kill()
                except Exception:
                    pass
        for pipe in (self.proc.stdin, self.proc.stdout, self.proc.stderr):
            if pipe is not None:
                try:
                    pipe.close()
                except Exception:
                    pass


class _LocalStdin:
    def __init__(self, proc: subprocess.Popen):
        self._proc = proc

    def write(self, data) -> int:
        if self._proc.stdin is None:
            return 0
        raw = data.encode("utf-8") if isinstance(data, str) else bytes(data)
        n = self._proc.stdin.write(raw)
        self._proc.stdin.flush()
        return n

    def flush(self) -> None:
        if self._proc.stdin is not None and not self._proc.stdin.closed:
            self._proc.stdin.flush()

    def close(self) -> None:
        if self._proc.stdin is not None and not self._proc.stdin.closed:
            self._proc.stdin.close()


class _LocalStdout:
    def __init__(self, proc: subprocess.Popen, channel: _LocalChannel):
        self._proc = proc
        self.channel = channel

    def read(self, n: int = -1) -> bytes:
        if self._proc.stdout is None:
            return b""
        return self._proc.stdout.read() if n < 0 else self._proc.stdout.read(n)

    def readline(self) -> str:
        if self._proc.stdout is None:
            return ""
        raw = self._proc.stdout.readline()
        return raw.decode("utf-8", errors="replace") if isinstance(raw, (bytes, bytearray)) else str(raw)


class _LocalStderr:
    def __init__(self, proc: subprocess.Popen):
        self._proc = proc

    def read(self, n: int = -1) -> bytes:
        if self._proc.stderr is None:
            return b""
        return self._proc.stderr.read() if n < 0 else self._proc.stderr.read(n)

    def readline(self) -> str:
        if self._proc.stderr is None:
            return ""
        raw = self._proc.stderr.readline()
        return raw.decode("utf-8", errors="replace") if isinstance(raw, (bytes, bytearray)) else str(raw)


class LocalShellClient:
    """Drop-in local `subprocess` adapter matching Paramiko `SSHClient.exec_command` for zero-SSH on-robot execution."""

    def __init__(self):
        self._channels: list[_LocalChannel] = []

    def exec_command(self, command: str, timeout: Optional[float] = None):
        proc = subprocess.Popen(
            ["bash", "-c", command],
            stdin=subprocess.PIPE,
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
            bufsize=0,
            start_new_session=(os.name == "posix"),
        )
        ch = _LocalChannel(proc)
        self._channels.append(ch)
        return _LocalStdin(proc), _LocalStdout(proc, ch), _LocalStderr(proc)

    def get_transport(self):
        return None

    def close(self) -> None:
        for ch in reversed(self._channels):
            ch.close()
        self._channels.clear()


@contextmanager
def open_robot_ssh(ip_override: Optional[str] = None, user_override: Optional[str] = None):
    if ip_override is None and is_running_on_robot():
        local_cl = LocalShellClient()
        try:
            yield local_cl
        finally:
            local_cl.close()
        return

    import paramiko  # noqa: PLC0415

    host, user, pw = resolve_robot_target(ip_override=ip_override, user_override=user_override)
    cl = paramiko.SSHClient()
    cl.set_missing_host_key_policy(paramiko.AutoAddPolicy())
    last_exc = None
    for attempt in range(4):
        try:
            sock = _make_lan_sock(host, 22, 6.0)
            if pw:
                cl.connect(
                    host,
                    username=user,
                    password=pw,
                    sock=sock,
                    allow_agent=False,
                    look_for_keys=False,
                    timeout=10,
                    banner_timeout=16,
                    auth_timeout=12,
                )
            else:
                cl.connect(
                    host,
                    username=user,
                    sock=sock,
                    allow_agent=True,
                    look_for_keys=True,
                    timeout=10,
                    banner_timeout=16,
                    auth_timeout=12,
                )
            last_exc = None
            break
        except Exception as exc:
            last_exc = exc
            if attempt < 3:
                import time  # noqa: PLC0415
                time.sleep(0.8)
    if last_exc is not None:
        hint = (
            f"无法通过 SSH 连接 Nano 机器人 ({user}@{host}): {last_exc}。"
            "新机器首次拉取代码后请运行 `powershell -ExecutionPolicy Bypass -File nano_skills/setup_and_install.ps1 "
            "-RobotIp <机器人IP> -RobotPassword <密码>`，或设置环境变量 NANO_ROBOT_IP / NANO_ROBOT_PASSWORD。"
        )
        raise RuntimeError(hint) from last_exc

    tr = cl.get_transport()
    if tr is not None:
        tr.set_keepalive(10)
    try:
        yield cl
    finally:
        cl.close()
