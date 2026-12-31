#!/usr/bin/env python3
"""Deploy and start the self-contained Onboard OctOS Platform on the Adora Nano robot (`192.168.1.217`).

Sets up:
  1) `/home/HwHiAiUser/nano_cup_to_drawer/` (latest verified bimanual scripts + `onboard_octos_bridge.py` + `onboard_octos_gateway.py`)
  2) `/home/HwHiAiUser/.octos/skills/nano-cup-to-drawer/` & `/home/HwHiAiUser/.octos/profiles/nano/data/skills/nano-cup-to-drawer/`
  3) `/home/HwHiAiUser/.octos/profiles/nano.json` + `/home/HwHiAiUser/.octos/users/nano.json` + `~/.config/octos/config.json`
  4) `/home/HwHiAiUser/nano_cup_to_drawer/start_onboard_octos.sh` + boot autostart (`systemd` / `@reboot` cron)
  5) Live LAN health & `/api/auth/solo` verification on `http://<robot_ip>:50088`.
"""
import argparse
import json
import sys
import time
import urllib.request
from pathlib import Path

HERE = Path(__file__).resolve().parent
SKILL_ROOT = HERE.parent
sys.path.insert(0, str(HERE))
import remote_cup_to_drawer as rcd  # noqa: E402
import robot_auth  # noqa: E402


def _exec(cl, cmd: str, timeout: int = 30, stdin_data: bytes = b"") -> str:
    sin, sout, serr = cl.exec_command(cmd, timeout=timeout)
    if stdin_data:
        sin.write(stdin_data)
        sin.flush()
    sin.channel.shutdown_write()
    out = sout.read().decode("utf-8", errors="replace")
    err = serr.read().decode("utf-8", errors="replace")
    rc = sout.channel.recv_exit_status()
    if rc != 0:
        raise RuntimeError(f"Remote command failed (rc={rc}): {cmd}\nSTDOUT: {out}\nSTDERR: {err}")
    return out


def _write_remote_text(cl, remote_path: str, text: str, executable: bool = False):
    data = text.replace("\r\n", "\n").encode("utf-8")
    mode_cmd = f" && chmod +x '{remote_path}'" if executable else ""
    _exec(cl, f"mkdir -p \"$(dirname '{remote_path}')\" && cat > '{remote_path}'{mode_cmd}", stdin_data=data)


def ensure_remote_running(ip_override=None, deploy_code: bool = True) -> dict:
    host, user, pw = robot_auth.resolve_robot_target(ip_override=ip_override)

    # Fast path if `deploy_code=False` and gateway + solo auth already respond
    if not deploy_code:
        try:
            req = urllib.request.Request(
                f"http://{host}:50088/api/auth/solo",
                data=b"{}",
                headers={"Content-Type": "application/json"},
                method="POST",
            )
            with urllib.request.urlopen(req, timeout=1.8) as resp:
                j = json.loads(resp.read().decode("utf-8"))
                if j.get("token"):
                    return {"ok": True, "host": host, "port": 50088, "already_running": True}
        except Exception:
            pass

    with robot_auth.open_robot_ssh(ip_override=ip_override) as cl:
        remote_dir = "/home/HwHiAiUser/nano_cup_to_drawer"
        if deploy_code:
            sync_info = rcd.deploy_bundle(cl, remote_dir=remote_dir, force_onnx=False)
            print(f"[1/4] Synced code bundle to {host}:{remote_dir}: {sync_info}", flush=True)

            # Build Linux OctOS skill manifest (`name` = `main` / skill folder with `./main` entrypoint)
            manifest_src = json.loads((SKILL_ROOT / "manifest.json").read_text(encoding="utf-8"))
            linux_manifest = dict(manifest_src)
            linux_manifest["name"] = "main"

            main_sh = f"""#!/usr/bin/env bash
set -euo pipefail
export NANO_LOCAL_EXEC=1
export PYTHONDONTWRITEBYTECODE=1
exec /home/HwHiAiUser/.conda/envs/gosim/bin/python -B "{remote_dir}/scripts/octos_tool.py" "${{1:-nano_cup_to_drawer_status}}"
"""
            for sk_dir in (
                "/home/HwHiAiUser/.octos/skills/nano-cup-to-drawer",
                "/home/HwHiAiUser/.octos/profiles/nano/data/skills/nano-cup-to-drawer",
            ):
                _exec(
                    cl,
                    f"rm -rf '{sk_dir}' && mkdir -p '{sk_dir}' && "
                    f"ln -snf '{remote_dir}/scripts' '{sk_dir}/scripts' && "
                    f"ln -snf '{remote_dir}/robot' '{sk_dir}/robot' && "
                    f"ln -snf '{remote_dir}/references' '{sk_dir}/references' && "
                    f"ln -snf '{remote_dir}/SKILL.md' '{sk_dir}/SKILL.md'",
                )
                _write_remote_text(cl, f"{sk_dir}/manifest.json", json.dumps(linux_manifest, ensure_ascii=False, indent=2))
                _write_remote_text(cl, f"{sk_dir}/main", main_sh, executable=True)
                _write_remote_text(cl, f"{sk_dir}/cup-to-drawer-tool.sh", main_sh, executable=True)

            # Write `profiles/nano.json` & `users/nano.json` for robot-local OctOS
            nano_profile = {
                "id": "nano",
                "name": "Nano",
                "enabled": True,
                "data_dir": None,
                "config": {
                    "llm": {
                        "primary": {
                            "family_id": "local",
                            "model_id": "gpt-6.2-astra",
                            "route": {
                                "base_url": "http://127.0.0.1:50162/nano-onboard-bridge/v1",
                                "api_type": "openai",
                            },
                        },
                        "fallbacks": [],
                    },
                    "channels": [],
                    "env_vars": {"NANO_LOCAL_EXEC": "1"},
                    "hooks": [],
                    "admin_mode": False,
                    "format_after_edit": False,
                    "sandbox": {
                        "enabled": False,
                        "mode": "none",
                        "fail_closed": False,
                        "allow_network": True,
                        "workspace_write": True,
                        "allow_toolchains": True,
                    },
                    "plugins": {"require_signed": False},
                },
                "created_at": "2026-12-07T03:36:48.473023800Z",
                "updated_at": "2026-12-30T00:00:00.000000000Z",
                "username": "nano",
                "email": "nano@solo.local",
            }
            nano_user = {
                "id": "nano",
                "email": "nano@solo.local",
                "name": "Nano",
                "role": "admin",
                "created_at": "2026-12-07T03:36:48.473023800Z",
                "last_login_at": "2026-12-30T00:00:00.000000000Z",
            }
            octos_cfg = {
                "provider": "openai",
                "model": "gpt-6.2-astra",
                "base_url": "http://127.0.0.1:50162/nano-onboard-bridge/v1",
                "sandbox": {"enabled": False, "allow_network": True},
                "tool_policy": {
                    "allow": [
                        "nano_cup_to_drawer_status",
                        "nano_cup_to_drawer_run",
                        "nano_cup_to_drawer_table_handover",
                        "nano_cup_to_drawer_nav_open_place",
                        "valve_operate_loop",
                        "meter_detect",
                        "object_operate_loop",
                        "navigate_to_waypoint",
                        "run_patrol",
                        "patrol_status",
                        "patrol_stop",
                    ]
                },
            }
            _write_remote_text(cl, "/home/HwHiAiUser/.octos/profiles/nano.json", json.dumps(nano_profile, ensure_ascii=False, indent=2))
            _write_remote_text(cl, "/home/HwHiAiUser/.octos/users/nano.json", json.dumps(nano_user, ensure_ascii=False, indent=2))
            _write_remote_text(cl, "/home/HwHiAiUser/.config/octos/config.json", json.dumps(octos_cfg, ensure_ascii=False, indent=2))
            _write_remote_text(cl, "/home/HwHiAiUser/.octos/config.json", json.dumps(octos_cfg, ensure_ascii=False, indent=2))
            print("[2/4] Configured onboard OctOS `nano` profile, skills, and tool policy.", flush=True)

            start_sh = f"""#!/usr/bin/env bash
set -euo pipefail
PY="/home/HwHiAiUser/.conda/envs/gosim/bin/python"
OCTOS_BIN="/home/HwHiAiUser/.octos/bin/octos"
ROOT="{remote_dir}"
export HOME="/home/HwHiAiUser"
export OCTOS_HOME="/home/HwHiAiUser/.octos"
export OPENAI_API_KEY="nano-local-bridge"
export NANO_LOCAL_EXEC="1"

ACTION="${{1:-ensure}}"

stop_all() {{
  pkill -f "onboard_octos_gateway.py" 2>/dev/null || true
  pkill -f "octos serve" 2>/dev/null || true
  pkill -f "onboard_octos_bridge.py" 2>/dev/null || true
  sleep 0.4
  rm -f /home/HwHiAiUser/.octos/.octos-serve.lock
}}

if [ "$ACTION" = "stop" ]; then
  stop_all
  exit 0
fi

if [ "$ACTION" = "restart" ]; then
  stop_all
fi

if ! pgrep -f "[o]nboard_octos_bridge.py" >/dev/null 2>&1; then
  nohup "$PY" -u "$ROOT/scripts/onboard_octos_bridge.py" >> /tmp/onboard_octos_bridge.log 2>&1 < /dev/null &
  sleep 0.4
fi

if ! pgrep -f "[o]ctos serve" >/dev/null 2>&1; then
  rm -f /home/HwHiAiUser/.octos/.octos-serve.lock
  nohup "$OCTOS_BIN" serve --solo --danger-full-access --host 127.0.0.1 --port 50080 --data-dir /home/HwHiAiUser/.octos --cwd "$ROOT" >> /tmp/onboard_octos_serve.log 2>&1 < /dev/null &
  sleep 1.2
fi

if ! pgrep -f "[o]nboard_octos_gateway.py" >/dev/null 2>&1; then
  nohup "$PY" -u "$ROOT/scripts/onboard_octos_gateway.py" >> /tmp/onboard_octos_gateway.log 2>&1 < /dev/null &
  sleep 0.4
fi

echo "ONBOARD_OCTOS_READY"
"""
            _write_remote_text(cl, f"{remote_dir}/start_onboard_octos.sh", start_sh, executable=True)

            # Also create a desktop launcher right on the robot's Linux Desktop (`/home/HwHiAiUser/Desktop/`)
            robot_desk_sh = f"""#!/usr/bin/env bash
"{remote_dir}/start_onboard_octos.sh" ensure
xdg-open "http://127.0.0.1:50088/" >/dev/null 2>&1 &
"""
            _write_remote_text(cl, "/home/HwHiAiUser/Desktop/启动Nano-OctOS平台.sh", robot_desk_sh, executable=True)

            # Register `@reboot` cron entry for `HwHiAiUser` (no root password required, reliable on every boot!)
            cron_cmd = (
                f'(crontab -l 2>/dev/null | grep -v "start_onboard_octos.sh" || true; '
                f'echo "@reboot /bin/bash {remote_dir}/start_onboard_octos.sh ensure >/tmp/onboard_octos_boot.log 2>&1") | crontab -'
            )
            _exec(cl, cron_cmd)
            if pw:
                svc_unit = f"""[Unit]
Description=Adora Nano Onboard OctOS Platform (Bridge + OctOS + LAN Gateway)
After=network.target

[Service]
Type=forking
User={user}
WorkingDirectory={remote_dir}
ExecStart=/bin/bash {remote_dir}/start_onboard_octos.sh restart
ExecStop=/bin/bash {remote_dir}/start_onboard_octos.sh stop
Restart=on-failure
RestartSec=3

[Install]
WantedBy=multi-user.target
"""
                _write_remote_text(cl, "/tmp/nano-octos.service", svc_unit)
                try:
                    _exec(
                        cl,
                        "sudo -S mv /tmp/nano-octos.service /etc/systemd/system/nano-octos.service && "
                        "sudo -S systemctl daemon-reload && sudo -S systemctl enable nano-octos.service",
                        stdin_data=(pw + "\n" + pw + "\n" + pw + "\n").encode("utf-8"),
                    )
                except Exception:
                    pass
            print("[3/4] Installed `start_onboard_octos.sh` + boot auto-start.", flush=True)

        act = "restart" if deploy_code else "ensure"
        out_s = _exec(cl, f"/bin/bash '{remote_dir}/start_onboard_octos.sh' {act}")
        print(f"[4/4] Started onboard services: {out_s.strip()}", flush=True)

    # Verify LAN `/api/auth/solo` from Windows host -> `http://<host>:50088/api/auth/solo`
    last_err = None
    for _ in range(10):
        try:
            req = urllib.request.Request(
                f"http://{host}:50088/api/auth/solo",
                data=b"{}",
                headers={"Content-Type": "application/json"},
                method="POST",
            )
            with urllib.request.urlopen(req, timeout=3.0) as resp:
                j = json.loads(resp.read().decode("utf-8"))
                if j.get("token"):
                    return {"ok": True, "host": host, "port": 50088, "token_prefix": j["token"][:12]}
                last_err = f"missing token: {j}"
        except Exception as exc:
            last_err = str(exc)
        time.sleep(0.5)
    raise RuntimeError(f"Onboard OctOS gateway at http://{host}:50088 did not issue solo token: {last_err}")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--ensure-only", action="store_true", help="Fast ensure running without re-uploading code bundle")
    ap.add_argument("--ip", default=None)
    args = ap.parse_args()
    res = ensure_remote_running(ip_override=args.ip, deploy_code=not args.ensure_only)
    print("DEPLOY_ONBOARD_OCTOS_OK:" + json.dumps(res, ensure_ascii=False), flush=True)


if __name__ == "__main__":
    main()
