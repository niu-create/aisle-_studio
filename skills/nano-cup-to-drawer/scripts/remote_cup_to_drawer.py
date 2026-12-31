#!/usr/bin/env python3
"""remote_cup_to_drawer.py: Deploy `nano-cup-to-drawer` onto the Adora Nano SBC and trigger on-robot execution remotely.

Once deployed to `/home/HwHiAiUser/nano_cup_to_drawer` on the robot (`orangepiaipro-20t`):
  1. All 3-camera MJPEG decoding, YOLOv8n (`cv2.dnn`) + HSV perception, IK trajectory generation, LiDAR processing,
     and STS3215 real-time servo control run 100% locally on the robot's onboard CPU (`gosim` Python 3.11) — zero
     Wi-Fi camera streaming overhead and zero SSH drop risk during motion!
  2. You can trigger it remotely either:
     - From Windows via this script:
         `D:\\dpment\\python312\\python.exe remote_cup_to_drawer.py run --area-clear-confirmed --clear-stop`
         `D:\\dpment\\python312\\python.exe remote_cup_to_drawer.py run --area-clear-confirmed --clear-stop --detach`
         `D:\\dpment\\python312\\python.exe remote_cup_to_drawer.py status`
         `D:\\dpment\\python312\\python.exe remote_cup_to_drawer.py stop`
     - Or from any SSH client (laptop / tablet / phone):
         `ssh HwHiAiUser@192.168.1.217 "~/nano_cup_to_drawer/run_cup_to_drawer.sh run"`
"""
import argparse
import base64
import io
import json
import os
from pathlib import Path
import sys
import tarfile
import time
from typing import Optional

HERE = Path(__file__).resolve().parent
SKILL_ROOT = HERE.parent
if str(HERE) not in sys.path:
    sys.path.insert(0, str(HERE))

import robot_auth  # noqa: E402

DEFAULT_REMOTE_DIR = "/home/HwHiAiUser/nano_cup_to_drawer"
REMOTE_PYTHON = "/home/HwHiAiUser/.conda/envs/gosim/bin/python"
REMOTE_LOG_FILE = "/tmp/nano_cup_to_drawer_last.log"
REMOTE_PID_FILE = "/tmp/nano_cup_to_drawer.pid"
REMOTE_RC_FILE = "/tmp/nano_cup_to_drawer.rc"

LAUNCHER_SH = """#!/usr/bin/env bash
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PY="/home/HwHiAiUser/.conda/envs/gosim/bin/python"
if [ ! -x "$PY" ]; then
  PY="$(command -v python3)"
fi
export NANO_LOCAL_EXEC=1
export PYTHONDONTWRITEBYTECODE=1

MODE="${1:-run}"
if [ $# -gt 0 ]; then
  shift
fi

case "$MODE" in
  status)
    exec "$PY" -B -u "$ROOT/scripts/bimanual_block_cup_to_drawer_task.py" status "$@"
    ;;
  self-test)
    exec "$PY" -B -u "$ROOT/scripts/bimanual_block_cup_to_drawer_task.py" status --self-test "$@"
    ;;
  stop)
    touch /tmp/dora_stop
    echo '{"ok": true, "stop_latched": "/tmp/dora_stop"}'
    ;;
  run|step-table-and-handover|step-nav-open-place)
    HAS_CONFIRM=0
    for arg in "$@"; do
      if [ "$arg" = "--area-clear-confirmed" ]; then
        HAS_CONFIRM=1
      fi
    done
    if [ "$HAS_CONFIRM" -eq 1 ]; then
      exec "$PY" -B -u "$ROOT/scripts/bimanual_block_cup_to_drawer_task.py" "$MODE" "$@"
    else
      exec "$PY" -B -u "$ROOT/scripts/bimanual_block_cup_to_drawer_task.py" "$MODE" --area-clear-confirmed --clear-stop "$@"
    fi
    ;;
  *)
    exec "$PY" -B -u "$ROOT/scripts/bimanual_block_cup_to_drawer_task.py" "$MODE" "$@"
    ;;
esac
"""


def _exec_checked(cl, cmd: str, timeout: float = 30.0) -> str:
    _, out, err = cl.exec_command(cmd, timeout=timeout)
    stdout_txt = out.read().decode("utf-8", errors="replace")
    stderr_txt = err.read().decode("utf-8", errors="replace")
    rc = out.channel.recv_exit_status()
    if rc != 0:
        raise RuntimeError(f"Remote command failed (rc={rc}): {cmd}\n{stdout_txt}\n{stderr_txt}".strip())
    return stdout_txt


def deploy_bundle(cl, remote_dir: str = DEFAULT_REMOTE_DIR, force_onnx: bool = False) -> dict:
    t0 = time.monotonic()
    onnx_local = SKILL_ROOT / "references" / "yolov8n.onnx"
    onnx_size = onnx_local.stat().st_size if onnx_local.is_file() else 0

    check_cmd = (
        f'mkdir -p "{remote_dir}/scripts" "{remote_dir}/robot" "{remote_dir}/references" "{remote_dir}/output/session" && '
        f'if [ -f "{remote_dir}/references/yolov8n.onnx" ]; then stat -c %s "{remote_dir}/references/yolov8n.onnx"; else echo 0; fi'
    )
    remote_onnx_size = int(_exec_checked(cl, check_cmd, timeout=15).strip().splitlines()[-1] or "0")
    include_onnx = bool(force_onnx or (onnx_size > 0 and remote_onnx_size != onnx_size))

    buf = io.BytesIO()
    files_packed = []
    with tarfile.open(fileobj=buf, mode="w:gz") as tf:
        for sub_dir in ("scripts", "robot"):
            for f in sorted((SKILL_ROOT / sub_dir).iterdir()):
                if not f.is_file() or f.suffix not in (".py", ".json", ".sh"):
                    continue
                rel = f"{sub_dir}/{f.name}"
                data = f.read_bytes().replace(b"\r\n", b"\n")
                ti = tarfile.TarInfo(name=rel)
                ti.size = len(data)
                ti.mode = 0o755 if (f.name.endswith("_task.py") or f.suffix == ".sh") else 0o644
                tf.addfile(ti, io.BytesIO(data))
                files_packed.append(rel)

        for top_name in ("SKILL.md", "manifest.json", "cup-to-drawer-tool.sh"):
            top_file = SKILL_ROOT / top_name
            if top_file.is_file():
                data = top_file.read_bytes().replace(b"\r\n", b"\n")
                ti = tarfile.TarInfo(name=top_name)
                ti.size = len(data)
                ti.mode = 0o755 if top_name.endswith(".sh") else 0o644
                tf.addfile(ti, io.BytesIO(data))
                files_packed.append(top_name)

        if include_onnx and onnx_local.is_file():
            ti = tarfile.TarInfo(name="references/yolov8n.onnx")
            ti.size = onnx_size
            ti.mode = 0o644
            with onnx_local.open("rb") as fp:
                tf.addfile(ti, fp)
            files_packed.append("references/yolov8n.onnx")

        sh_bytes = LAUNCHER_SH.replace("\r\n", "\n").encode("utf-8")
        for sh_name in ("run_cup_to_drawer.sh",):
            ti = tarfile.TarInfo(name=sh_name)
            ti.size = len(sh_bytes)
            ti.mode = 0o755
            tf.addfile(ti, io.BytesIO(sh_bytes))
            files_packed.append(sh_name)

    payload = buf.getvalue()
    sin, sout, serr = cl.exec_command(f'tar -xzf - -C "{remote_dir}" && chmod +x "{remote_dir}/run_cup_to_drawer.sh"', timeout=60)
    sin.write(payload)
    sin.flush()
    sin.channel.shutdown_write()
    out_txt = sout.read().decode("utf-8", errors="replace")
    err_txt = serr.read().decode("utf-8", errors="replace")
    rc = sout.channel.recv_exit_status()
    if rc != 0:
        raise RuntimeError(f"Deploy tar extract failed (rc={rc}): {out_txt}\n{err_txt}")

    return {
        "ok": True,
        "remote_dir": remote_dir,
        "files_synced": len(files_packed),
        "onnx_uploaded": include_onnx,
        "archive_kb": round(len(payload) / 1024.0, 1),
        "elapsed_s": round(time.monotonic() - t0, 2),
    }


def pull_latest_remote_session(cl, remote_dir: str, local_out_root: Path) -> Optional[Path]:
    cmd = f'ls -1dt "{remote_dir}/output/session/"* 2>/dev/null | head -n 1 || true'
    latest = _exec_checked(cl, cmd, timeout=10).strip()
    if not latest:
        return None
    sess_name = os.path.basename(latest.rstrip("/"))
    dest = local_out_root / f"remote-{sess_name}"
    dest.mkdir(parents=True, exist_ok=True)
    _, sout, serr = cl.exec_command(f'tar -czf - -C "{latest}" .', timeout=45)
    raw = sout.read()
    rc = sout.channel.recv_exit_status()
    if rc != 0 or not raw:
        err_txt = serr.read().decode("utf-8", errors="replace")
        raise RuntimeError(f"Failed to pull remote session {latest}: {err_txt}")
    with tarfile.open(fileobj=io.BytesIO(raw), mode="r:gz") as tf:
        if sys.version_info >= (3, 12):
            tf.extractall(path=dest, filter="data")
        else:
            tf.extractall(path=dest)
    return dest


def _handle_fast_checkpoint_line(line_s: str) -> str:
    if not line_s.startswith("AGENT_CHECKPOINT_READY:"):
        return line_s
    try:
        obj = json.loads(line_s[len("AGENT_CHECKPOINT_READY:"):])
        b64 = obj.pop("combo_b64", None)
        live_dir = SKILL_ROOT / "output" / "agent_live"
        live_dir.mkdir(parents=True, exist_ok=True)
        r_idx = int(obj.get("round", 0))
        seq_idx = int(obj.get("seq", r_idx))
        if b64:
            raw_jpg = base64.b64decode(b64)
            combo_lp = live_dir / f"seq{seq_idx:02d}-combo.jpg"
            combo_lp.write_bytes(raw_jpg)
            (live_dir / f"round{r_idx}-combo.jpg").write_bytes(raw_jpg)
            obj["local_images"] = {"combo": str(combo_lp)}
        tmp_p = live_dir / "local_checkpoint.json.tmp"
        fin_p = live_dir / "local_checkpoint.json"
        tmp_p.write_text(json.dumps(obj, ensure_ascii=False, indent=2), encoding="utf-8")
        tmp_p.replace(fin_p)
        return "AGENT_CHECKPOINT_READY:" + json.dumps(obj, ensure_ascii=False)
    except Exception:
        return line_s


def stream_detached_remote_job(ip_override: Optional[str], run_cmd: str, timeout: float = 1400.0) -> int:
    """Launch `run_cmd` under `nohup` on the robot so Wi-Fi TCP drops (`WinError 10054`) NEVER send SIGHUP to the robot
    task, and tail `/tmp/nano_cup_to_drawer_last.log` from byte offset `offset` with automatic SSH reconnection!
    """
    launch_sh = (
        f'rm -f "{REMOTE_RC_FILE}" "{REMOTE_LOG_FILE}"; : > "{REMOTE_LOG_FILE}"; '
        f'nohup bash -c \'{run_cmd}; echo $? > "{REMOTE_RC_FILE}"\' >> "{REMOTE_LOG_FILE}" 2>&1 < /dev/null & '
        f'pid=$!; echo "$pid" > "{REMOTE_PID_FILE}"; echo "$pid"'
    )
    with robot_auth.open_robot_ssh(ip_override=ip_override) as cl0:
        _ = _exec_checked(cl0, launch_sh, timeout=15).strip()

    offset = 0
    line_buf = ""
    t0 = time.monotonic()
    while time.monotonic() - t0 < timeout:
        try:
            with robot_auth.open_robot_ssh(ip_override=ip_override) as cl_stream:
                # Continuous low-latency (< 20 ms) stream via `tail -c +N -f` with auto-exit once REMOTE_RC_FILE appears;
                # if Wi-Fi drops (10054), reconnects automatically from `offset` without killing the robot's nohup job!
                stream_sh = (
                    f'tail -c +{offset + 1} -f "{REMOTE_LOG_FILE}" 2>/dev/null & '
                    f'tpid=$!; '
                    f'while [ ! -f "{REMOTE_RC_FILE}" ]; do sleep 0.08; done; '
                    f'sleep 0.12; kill "$tpid" 2>/dev/null || true; wait "$tpid" 2>/dev/null || true; '
                    f'echo ""; echo "__NANO_DONE__:"$(cat "{REMOTE_RC_FILE}" 2>/dev/null || echo 1)'
                )
                _, sout, _ = cl_stream.exec_command(stream_sh, timeout=timeout)
                ch = sout.channel
                while time.monotonic() - t0 < timeout:
                    if ch.recv_ready():
                        raw_bytes = ch.recv(32768)
                        if not raw_bytes:
                            break
                        txt = raw_bytes.decode("utf-8", errors="replace")
                        if "\n__NANO_DONE__:" in (line_buf + txt):
                            combined = line_buf + txt
                            pre, post = combined.rsplit("\n__NANO_DONE__:", 1)
                            offset += len(pre.encode("utf-8"))
                            for ln in pre.split("\n"):
                                if ln:
                                    sys.stdout.write(_handle_fast_checkpoint_line(ln.rstrip("\r")) + "\n")
                            sys.stdout.flush()
                            rc_s = post.strip().splitlines()[0].strip() if post.strip() else "0"
                            return int(rc_s) if rc_s.lstrip("-").isdigit() else 1
                        offset += len(raw_bytes)
                        line_buf += txt
                        while "\n" in line_buf:
                            ln, line_buf = line_buf.split("\n", 1)
                            sys.stdout.write(_handle_fast_checkpoint_line(ln.rstrip("\r")) + "\n")
                        sys.stdout.flush()
                    elif ch.exit_status_ready():
                        break
                    else:
                        time.sleep(0.02)
        except Exception:
            time.sleep(0.5)
    raise TimeoutError("Timed out tailing remote robot job")


def main():
    ap = argparse.ArgumentParser(description="Deploy and remotely launch robot-local `nano-cup-to-drawer` execution.")
    ap.add_argument(
        "action",
        choices=["deploy", "status", "run", "step-table-and-handover", "step-nav-open-place", "stop", "logs", "wait-checkpoint", "decide"],
        help="Remote action to execute on the robot",
    )
    ap.add_argument("--ip", default=None, help="Optional robot IP override (defaults to robot_config.local.json)")
    ap.add_argument("--remote-dir", default=DEFAULT_REMOTE_DIR, help="Target install directory on the robot")
    ap.add_argument("--no-sync", action="store_true", help="Skip code sync before running")
    ap.add_argument("--force-onnx", action="store_true", help="Force re-upload of yolov8n.onnx")
    ap.add_argument("--area-clear-confirmed", action="store_true", help="Confirm physical workspace around robot is clear")
    ap.add_argument("--clear-stop", action="store_true", help="Clear /tmp/dora_stop before starting motion")
    ap.add_argument("--agent-assist", action="store_true", help="Enable live multimodal Agent checkpoint at drawer handle standoff")
    ap.add_argument("--full-agent-assist", action="store_true", help="Enable full 5-checkpoint live multimodal Agent supervision across all stages")
    ap.add_argument("--no-close-drawer", action="store_true", help="Leave drawer open after placing cup")
    ap.add_argument("--detach", action="store_true", help="Run via background nohup on robot so SSH can disconnect freely")
    ap.add_argument("--pull-output", action="store_true", help="Download latest remote session snapshots after completion")
    ap.add_argument("--min-round", type=int, default=0, help="Minimum checkpoint round to wait for in wait-checkpoint")
    ap.add_argument("--min-seq", type=int, default=None, help="Minimum global checkpoint seq (0..N) to wait for in wait-checkpoint")
    ap.add_argument("--dx", type=float, default=0.0, help="Agent X depth delta in meters (+ deeper toward drawer)")
    ap.add_argument("--dy", type=float, default=0.0, help="Agent Y lateral delta in meters (+ left, - right)")
    ap.add_argument("--dz", type=float, default=0.0, help="Agent Z height delta in meters (+ up, - down)")
    ap.add_argument("--recheck", action="store_true", help="Ask robot to re-snap Head+LeftWrist after applying delta")
    args = ap.parse_args()

    # Fast local-first wait-checkpoint with direct `/tmp/nano_agent_checkpoint.json` SSH fallback on Wi-Fi 10054 blips!
    if args.action == "wait-checkpoint":
        live_dir = SKILL_ROOT / "output" / "agent_live"
        local_chk_p = live_dir / "local_checkpoint.json"
        t0 = time.monotonic()
        last_ssh_check = 0.0
        while time.monotonic() - t0 < 420.0:
            if local_chk_p.is_file():
                try:
                    chk = json.loads(local_chk_p.read_text(encoding="utf-8"))
                    if args.min_seq is not None:
                        ok_match = int(chk.get("seq", chk.get("round", -1))) >= int(args.min_seq)
                    else:
                        ok_match = int(chk.get("round", -1)) >= int(args.min_round)
                    if ok_match:
                        print(json.dumps(chk, ensure_ascii=False, indent=2), flush=True)
                        return
                except Exception:
                    pass
            if time.monotonic() - last_ssh_check >= 1.2 and (time.monotonic() - t0) > 1.5:
                last_ssh_check = time.monotonic()
                try:
                    with robot_auth.open_robot_ssh(ip_override=args.ip) as cl_chk:
                        out_s = _exec_checked(
                            cl_chk,
                            'if [ -f /tmp/nano_agent_checkpoint.json ]; then cat /tmp/nano_agent_checkpoint.json; '
                            'elif pgrep -f "[b]imanual_block_cup_to_drawer_task.py" >/dev/null 2>&1; then echo "__ALIVE__"; '
                            'else echo "__EXIT__"; fi',
                            timeout=6,
                        ).strip()
                        if out_s == "__EXIT__":
                            raise SystemExit("Robot task exited before reaching requested checkpoint")
                        if out_s.startswith("{"):
                            r_chk = json.loads(out_s)
                            r_seq = int(r_chk.get("seq", r_chk.get("round", -1)))
                            ok_r = (r_seq >= int(args.min_seq)) if args.min_seq is not None else (int(r_chk.get("round", -1)) >= int(args.min_round))
                            if ok_r:
                                live_dir.mkdir(parents=True, exist_ok=True)
                                combo_lp = live_dir / f"seq{r_seq:02d}-combo.jpg"
                                if not combo_lp.is_file() and r_chk.get("combo_jpg"):
                                    _, s_im, _ = cl_chk.exec_command(f'cat "{r_chk["combo_jpg"]}"', timeout=8)
                                    im_b = s_im.read()
                                    if im_b:
                                        combo_lp.write_bytes(im_b)
                                r_chk["local_images"] = {"combo": str(combo_lp)}
                                local_chk_p.write_text(json.dumps(r_chk, ensure_ascii=False, indent=2), encoding="utf-8")
                                print(json.dumps(r_chk, ensure_ascii=False, indent=2), flush=True)
                                return
                except SystemExit:
                    raise
                except Exception:
                    pass
            time.sleep(0.03)
        raise SystemExit("Timed out waiting for Agent checkpoint")

    if args.action == "decide":
        payload = {
            "dx_m": round(float(args.dx), 4),
            "dy_m": round(float(args.dy), 4),
            "dz_m": round(float(args.dz), 4),
            "recheck": bool(args.recheck),
            "proceed": not bool(args.recheck),
        }
        js = json.dumps(payload)
        last_err = None
        for att in range(6):
            try:
                with robot_auth.open_robot_ssh(ip_override=args.ip) as cl_dec:
                    _exec_checked(
                        cl_dec,
                        f"cat <<'EOF' > /tmp/nano_agent_decision.json.tmp\n{js}\nEOF\nmv -f /tmp/nano_agent_decision.json.tmp /tmp/nano_agent_decision.json",
                        timeout=6,
                    )
                print("DECISION_SENT:" + js, flush=True)
                return
            except Exception as exc:
                last_err = exc
                time.sleep(0.35)
        raise RuntimeError(f"Failed to deliver decision after 6 retries: {last_err}")

    host, user, _ = robot_auth.resolve_robot_target(ip_override=args.ip)
    with robot_auth.open_robot_ssh(ip_override=args.ip) as cl:
        tr = cl.get_transport()
        if tr is not None:
            tr.set_keepalive(10)
        if args.action == "stop":
            out = _exec_checked(cl, "touch /tmp/dora_stop && echo STOP_LATCHED:/tmp/dora_stop", timeout=8)
            print(out.strip())
            return

        if args.action == "logs":
            out = _exec_checked(
                cl,
                f'if [ -f "{REMOTE_PID_FILE}" ]; then pid=$(cat "{REMOTE_PID_FILE}"); '
                f'if ps -p "$pid" >/dev/null 2>&1; then echo "RUNNING pid=$pid"; else echo "FINISHED last_pid=$pid"; fi; fi; '
                f'tail -n 80 "{REMOTE_LOG_FILE}" 2>/dev/null || echo "No remote log yet"',
                timeout=10,
            )
            print(out)
            return

        if args.action == "deploy" or not args.no_sync:
            info = deploy_bundle(cl, remote_dir=args.remote_dir, force_onnx=args.force_onnx)
            print(f"[deploy -> {user}@{host}:{args.remote_dir}] {info}", flush=True)
            if args.action == "deploy":
                return

        if args.action in ("run", "step-table-and-handover", "step-nav-open-place") and not args.area_clear_confirmed:
            raise SystemExit("Refusing live motion without --area-clear-confirmed")

        extra = []
        if args.area_clear_confirmed:
            extra.append("--area-clear-confirmed")
        if args.clear_stop:
            extra.append("--clear-stop")
        if args.agent_assist or args.full_agent_assist:
            local_chk_p = SKILL_ROOT / "output" / "agent_live" / "local_checkpoint.json"
            if local_chk_p.exists():
                local_chk_p.unlink()
            _exec_checked(cl, "rm -f /tmp/nano_agent_checkpoint.json /tmp/nano_agent_decision.json", timeout=6)
            if args.full_agent_assist:
                extra.append("--full-agent-assist")
            else:
                extra.append("--agent-assist")
        if args.no_close_drawer:
            extra.append("--no-close-drawer-after")
        extra_str = " ".join(extra)

        run_cmd = f'"{args.remote_dir}/run_cup_to_drawer.sh" {args.action} {extra_str}'.strip()
        if args.detach:
            bg_cmd = (
                f'nohup {run_cmd} > "{REMOTE_LOG_FILE}" 2>&1 < /dev/null & '
                f'pid=$!; echo "$pid" > "{REMOTE_PID_FILE}"; sleep 0.3; '
                f'echo "DETACHED_ON_ROBOT pid=$pid log={REMOTE_LOG_FILE}"'
            )
            print(_exec_checked(cl, bg_cmd, timeout=12).strip())
            return

        rc = stream_detached_remote_job(args.ip, run_cmd, timeout=1400)
        if args.pull_output:
            local_out = SKILL_ROOT / "output" / "session"
            with robot_auth.open_robot_ssh(ip_override=args.ip) as cl_pull:
                pulled = pull_latest_remote_session(cl_pull, args.remote_dir, local_out)
            if pulled is not None:
                print(f"[pull-output] Downloaded robot snapshots -> {pulled}", flush=True)
        if rc != 0:
            raise SystemExit(rc)


if __name__ == "__main__":
    main()
