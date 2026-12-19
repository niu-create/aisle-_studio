"""Read the active robot daemon, without starting, stopping or moving devices."""
import hashlib
import json
import sys
from datetime import datetime
import probe

sys.path.insert(0, str(probe.SKILLS / "nano-clean-trash/scripts"))
import agent_ctrl as ac

ROOT = probe.HERE / "session"
DIGEST = "87cd29e1eaa995a275efcb03620fbd14ad3d95e81a4efaffc4a1f31af4c7aec1"
OLD_DIGEST = "227ebf7814a6666c20b09b42400cdcbe14591cafb6b99b8cfb05fab2e396b2e5"


def read(cl, cmd, timeout=12):
    _, out, err = cl.exec_command(cmd, timeout=timeout)
    raw = out.read()
    if out.channel.recv_exit_status():
        raise RuntimeError(err.read().decode(errors="replace")[-240:])
    return raw


def scene(cl):
    target = ROOT / datetime.now().strftime("%m%d-%H%M%S")
    target.mkdir(parents=True, exist_ok=False)
    status = json.loads(read(cl, probe.COMMAND))
    print(target, status["timestamp"],status["controllers"],status["serial_owners"],"stop",status["stop_file"])
    (target/"status.json").write_text(json.dumps(status))
    digest = hashlib.sha256(ac.REMOTE_DAEMON_CODE.encode()).hexdigest()
    actual = read(cl, 'sha256sum /tmp/agent_ctrl_daemon.py').decode().split()[0]
    print("daemon match",actual == digest,actual)
    if actual in (DIGEST, OLD_DIGEST) and status["services"]["18771"]:
        for n in range(2):
            result = ac.rpc_robot(cl, {"op":"state","with_lidar":False},timeout=3)
            print(result)
            (target/f"pose{n}.json").write_text(json.dumps(result))
    for name, sn in [('head','2609078'),('wrist','2609080')]:
        if status["cameras"][status["video_links"][probe.WRIST.replace('2609080',sn)]]["busy"]:continue
        for size in (['640x480','352x288'] if name=='head' else ['640x480']):
            try:
                cmd = probe.CAMERA.replace("2609080",sn).replace("-frames:v 1","-ss 0.7 -frames:v 1")
                if name=='head' and size!='640x480':
                    cmd = cmd.replace("-input_format mjpeg","-input_format yuyv422").replace("-c:v copy","-c:v mjpeg")
                frame = read(cl, cmd.replace("640x480",size))
                if frame.startswith(b'\xff\xd8') and frame.endswith(b'\xff\xd9'):
                    (target/f"{name}.jpg").write_bytes(frame)
                    print(name,len(frame))
                    break
            except RuntimeError as e:
                print(str(e)[-120:])
    return target


if __name__ == "__main__":
    import argparse
    parser = argparse.ArgumentParser()
    parser.add_argument("--vision-once", action="store_true")
    args = parser.parse_args()
    with probe.pinned_connection() as cl:
        if args.vision_once:
            from camera_link import cameras
            with cameras(cl):
                scene(cl)
        else:
            scene(cl)
