"""Portable Nano SSH identity & read-only status helper for `nano-place-screwdriver`.
Never opens a serial device or a motion RPC on its own.
"""
import base64
from contextlib import contextmanager
import hashlib
import io
import json
import os
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
SKILL = HERE.parent


def _resolve_skills_root() -> Path:
    """Locate the sibling `skills/` directory in either Studio (`aisle-_studio/skills`)
    or OCtos (`octos-data/profiles/nano/data/skills`).
    """
    if (SKILL.parent / "nano-mobile-grasp" / "scripts").is_dir():
        return SKILL.parent
    for anc in HERE.parents:
        for rel in (
            Path("octos-service/octos-data/profiles/nano/data/skills"),
            Path("octos-data/profiles/nano/data/skills"),
            Path("aisle-_studio/skills"),
            Path("skills"),
        ):
            cand = anc / rel
            if (cand / "nano-mobile-grasp" / "scripts").is_dir():
                return cand
    return SKILL.parent


SKILLS = _resolve_skills_root()
VENDOR_DIR = SKILL / ".vendor"
if VENDOR_DIR.is_dir() and str(VENDOR_DIR) not in sys.path:
    sys.path.insert(0, str(VENDOR_DIR))
if str(SKILLS / "nano-mobile-grasp" / "scripts") not in sys.path:
    sys.path.insert(0, str(SKILLS / "nano-mobile-grasp" / "scripts"))

import mobile_grasp as mg  # noqa: E402

if mg._find_paramiko_lib() and str(mg._find_paramiko_lib()) not in sys.path:
    sys.path.insert(0, str(mg._find_paramiko_lib()))
import paramiko  # noqa: E402

_raw_host_env = os.environ.get("NANO_ROBOT_HOST", "").strip()
if "@" in _raw_host_env:
    _env_user, _env_ip = _raw_host_env.split("@", 1)
else:
    _env_user, _env_ip = "", _raw_host_env

HOST = os.environ.get("NANO_ROBOT_IP", "").strip() or _env_ip or "192.168.1.164"
USER = _env_user or "HwHiAiUser"
OLD = "192.168.1.109"
PIN = "bByvKK4hbDpvuc0bet7lQQabfHEx71fLip5TeJR6oHw"
# Public ECDSA host key of Adora Nano (`orangepiaipro-20t`), cryptographically verified against SHA-256 `PIN`
PINNED_ECDSA_PUBKEY_B64 = (
    "AAAAE2VjZHNhLXNoYTItbmlzdHAyNTYAAAAIbmlzdHAyNTYAAABBBM0isVJz/3/pggs90m7zZaY8"
    "R23efLvebs3A8weGhJJ/GE0eIiqAQDlj5l+4rLcsCh4jyCa/C5xIDqsOw2ZrEWo="
)

COMMAND = """python3 - <<'PY'
import getpass, glob, json, os, socket, datetime, shutil, subprocess
def video_info(path):
    name = open('/sys/class/video4linux/'+os.path.basename(path)+'/name').read().strip()
    busy = subprocess.run(['fuser',path],capture_output=True).returncode == 0 if shutil.which('fuser') else None
    return dict(name=name, busy=busy)
def owners(path):
    if not shutil.which("fuser"):
        return None
    q = subprocess.run(["fuser", os.path.realpath(path)],capture_output=True,text=True)
    if q.returncode not in (0,1):
        return None
    result = []
    for pid in q.stdout.split():
        if not pid.isdigit():
            continue
        try:
            with open("/proc/"+pid+"/comm") as file:
                name=file.read().strip()
            result.append([pid,name])
        except OSError:
            result.append([pid,"unknown"])
    return result
def controllers():
    names = ("agent_ctrl_daemon", "b_servo_daemon", "dora-motion", "dora_motion",
             "dual_show", "tidy_sort", "mobile_grasp", "clean_trash", "valve_close")
    result = []
    for entry in glob.glob('/proc/[0-9]*/cmdline'):
        if entry.split('/')[2] in (str(os.getpid()),str(os.getppid())): continue
        try:
            data=open(entry,'rb').read(4096)
            for name in names:
                if name.encode() in data: result.append([entry.split('/')[2],name])
        except OSError: pass
    return result
print(json.dumps(dict(
    hostname=socket.gethostname(), user=getpass.getuser(),
    timestamp=datetime.datetime.now(datetime.timezone.utc).isoformat(),
    stop_file=os.path.exists('/tmp/dora_stop'),
    serial_owners={os.path.basename(x):owners(x) for x in glob.glob('/dev/serial/by-id/usb-1a86*')},
    controllers=controllers(),
    serial_links=sorted(os.path.basename(x) for x in glob.glob('/dev/serial/by-id/*')),
    cameras={p:video_info(p) for p in sorted(glob.glob('/dev/video[0-9]*'))},
    video_links={os.path.basename(p):os.path.realpath(p) for p in glob.glob('/dev/v4l/by-id/*')},
    tools=[x for x in ('ffmpeg','v4l2-ctl','fswebcam') if shutil.which(x)],
    gosim=os.path.isfile('/home/HwHiAiUser/.conda/envs/gosim/bin/python'),
    services={str(p): any(row.split()[1].endswith(':%04X'%p) and row.split()[3]=='0A'
        for row in open('/proc/net/tcp').readlines()[1:]) for p in (18771,18765,8891)}
)))
PY"""

WRIST = "usb-JoyandAI_JYU2C-2083_JYU2C-2083-2609080-video-index0"
CAMERA = f"""set -e
dev=/dev/v4l/by-id/{WRIST}
test -c "$dev"
command -v fuser >/dev/null
if fuser "$(readlink -f "$dev")" >/dev/null 2>&1; then exit 3; fi
exec timeout 8 ffmpeg -nostdin -loglevel error -f v4l2 -input_format mjpeg -video_size 640x480 -i "$dev" -frames:v 1 -c:v copy -f mjpeg pipe:1"""


def _load_verified_host_key():
    """Load the robot's ECDSA host key from `~/.ssh/known_hosts` if present, or from the embedded
    public key pin, always verifying its SHA-256 digest equals `PIN`.
    """
    key = None
    kh_path = Path.home() / ".ssh" / "known_hosts"
    if kh_path.is_file():
        try:
            keys = paramiko.HostKeys(str(kh_path))
            for cand_host in (HOST, OLD):
                if cand_host in keys and "ecdsa-sha2-nistp256" in keys[cand_host]:
                    key = keys[cand_host]["ecdsa-sha2-nistp256"]
                    break
        except Exception:
            key = None
    if key is None:
        key = paramiko.ECDSAKey(data=base64.b64decode(PINNED_ECDSA_PUBKEY_B64))
    digest = base64.b64encode(hashlib.sha256(key.asbytes()).digest()).decode().rstrip("=")
    if digest != PIN:
        raise RuntimeError("Nano identity mismatch")
    return key


def _resolve_robot_password() -> str:
    env_pw = os.environ.get("NANO_ROBOT_PASSWORD")
    if env_pw:
        return env_pw
    for h in (HOST, OLD):
        mg.HOST = f"{USER}@{h}"
        try:
            return mg.get_robot_password()
        except RuntimeError:
            continue
    raise RuntimeError(
        f"Robot SSH password not found. Set NANO_ROBOT_PASSWORD or add Windows Credential 'Octos/Nano/{USER}@{HOST}'."
    )


@contextmanager
def pinned_connection():
    key = _load_verified_host_key()
    password = _resolve_robot_password()
    with paramiko.SSHClient() as client:
        client.get_host_keys().add(HOST, key.get_name(), key)
        client.connect(
            HOST,
            username=USER,
            password=password,
            allow_agent=False,
            look_for_keys=False,
            timeout=6,
            auth_timeout=8,
            banner_timeout=8,
        )
        yield client


def read_status(camera=False):
    out_dir = SKILL / "output"
    out_dir.mkdir(parents=True, exist_ok=True)
    with pinned_connection() as client:
        _, out, _ = client.exec_command(COMMAND, timeout=8)
        response = out.read()
        if out.channel.recv_exit_status():
            raise RuntimeError("Remote status query failed")
        status = json.loads(response)
        if camera:
            from PIL import Image
            path = status["video_links"].get(WRIST)
            if not path or status["cameras"][path]["busy"] is not False:
                raise RuntimeError("Right wrist camera unavailable")
            _, out, err = client.exec_command(CAMERA, timeout=12)
            data = out.read()
            if out.channel.recv_exit_status():
                raise RuntimeError("Camera did not respond: " + err.read().decode()[-250:])
            with Image.open(io.BytesIO(data)) as img:
                if img.format != "JPEG":
                    raise ValueError("Unexpected camera format")
                img.verify()
            (out_dir / "snapshot.jpg").write_bytes(data)
            status["snapshot_sha256"] = hashlib.sha256(data).hexdigest()
        (out_dir / ("status.json" if camera else "device_check.json")).write_text(
            json.dumps(status, indent=2), encoding="utf8"
        )
        return status


if __name__ == "__main__":
    print(json.dumps(read_status("--camera" in sys.argv), ensure_ascii=False, indent=2))
