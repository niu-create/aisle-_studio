"""Read Nano identity and service status. Never open a serial device or a motion RPC."""
import base64
import hashlib
import json
import io
import sys
from contextlib import contextmanager
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import paramiko
import robot_auth

HOST, USER, _ = robot_auth.resolve_robot_target()
OLD = "192.168.1.109"
PIN = "bByvKK4hbDpvuc0bet7lQQabfHEx71fLip5TeJR6oHw"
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


@contextmanager
def pinned_connection():
    with robot_auth.open_robot_ssh() as client:
        yield client


def read_status(camera=False):
    with pinned_connection() as client:
        _, out, err = client.exec_command(COMMAND, timeout=8)
        response = out.read()
        if out.channel.recv_exit_status():
            raise RuntimeError("Remote status query failed")
        status = json.loads(response)
        if camera:
            from PIL import Image
            path = status['video_links'].get(WRIST)
            if not path or status["cameras"][path]["busy"] is not False:
                raise RuntimeError("Right wrist camera unavailable")
            _, out, err = client.exec_command(CAMERA, timeout=12)
            data = out.read()
            if out.channel.recv_exit_status():
                raise RuntimeError("Camera did not respond: " + err.read().decode()[-250:])
            jpg = data
            with Image.open(io.BytesIO(jpg)) as img:
                if img.format != "JPEG":
                    raise ValueError("Unexpected camera format")
                img.verify()
            (HERE / "snapshot.jpg").write_bytes(jpg)
            status["snapshot_sha256"] = hashlib.sha256(jpg).hexdigest()
        (HERE / ("status.json" if camera else "device_check.json")).write_text(json.dumps(status, indent=2), encoding="utf8")
        return status


if __name__ == "__main__":
    print(json.dumps(read_status("--camera" in sys.argv), ensure_ascii=False, indent=2))
