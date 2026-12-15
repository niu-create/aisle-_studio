"""Octos plugin tool wrapper for nano-right-ground-grasp.

Protocol:
  argv[1]: tool name (nano_right_grasp_status | nano_right_grasp_run | nano_right_grasp_fold)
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


def _start_rgbd_shim_if_needed(env):
    """If 192.168.1.109:8891 is not listening (e.g. 18765 preview holds CP1Z842000EX),
    expose a fast loopback /meta.json + /color.jpg + /depth.npz bridge over 18765/<route>/rgbd/14
    without touching right_ground_grasp.py.
    """
    import io, socket, struct, threading, time, urllib.request
    from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
    from urllib.parse import urlparse
    import numpy as np
    from PIL import Image

    rgbd_url = env.get("NANO_RGBD_URL", "http://192.168.1.109:8891")
    u = urlparse(rgbd_url)
    try:
        with socket.create_connection((u.hostname or "192.168.1.109", u.port or 8891), timeout=0.35):
            return None
    except Exception:
        pass

    route_file = HERE.parents[6] / ".tools" / "astra" / "camera-route.local"
    if not route_file.exists():
        return None
    cb = "http://127.0.0.1:18765/" + route_file.read_text(encoding="utf-8").strip().strip("/")
    op = urllib.request.build_opener(urllib.request.ProxyHandler({}))
    cache = {"ts": 0.0, "meta": b'{"ok":true}', "jpg": b"", "npz": b""}
    lock = threading.Lock()

    def refresh(force=False):
        now = time.monotonic()
        with lock:
            if not force and cache["jpg"] and (now - cache["ts"] < 0.8):
                return dict(cache)
        resp = op.open(f"{cb}/rgbd/14", timeout=4)
        cal = json.loads(resp.headers.get("X-Wrist-Calibration") or "{}")
        raw = resp.read()
        nj = struct.unpack("!I", raw[:4])[0]
        jpg = raw[4:4 + nj]
        png = raw[4 + nj:]
        dep = np.asarray(Image.open(io.BytesIO(png)), dtype=np.float32) * (float(cal.get("scale_mm", 1.0)) * 0.001)
        k = cal.get("k") or [461.7, 461.6, 323.5, 243.2]
        h, w = dep.shape
        buf = io.BytesIO()
        np.savez(buf, depth=dep, fx=float(k[0]), fy=float(k[1]), cx=float(k[2]), cy=float(k[3]), w=int(w), h=int(h))
        snap = {"ts": time.monotonic(), "meta": json.dumps(cal or {"ok": True}).encode(), "jpg": jpg, "npz": buf.getvalue()}
        with lock:
            cache.update(snap)
        return snap

    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *a):
            pass
        def do_GET(self):
            try:
                snap = refresh(force=(self.path == "/meta.json"))
                if self.path == "/meta.json":
                    body, ctype = snap["meta"], "application/json"
                elif self.path == "/color.jpg":
                    body, ctype = snap["jpg"], "image/jpeg"
                elif self.path == "/depth.npz":
                    body, ctype = snap["npz"], "application/octet-stream"
                else:
                    self.send_response(404); self.end_headers(); return
                self.send_response(200)
                self.send_header("Content-Type", ctype)
                self.send_header("Content-Length", str(len(body)))
                self.end_headers()
                self.wfile.write(body)
            except Exception:
                self.send_response(503); self.end_headers()

    srv = ThreadingHTTPServer(("127.0.0.1", 0), Handler)
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    env["NANO_RGBD_URL"] = f"http://127.0.0.1:{srv.server_address[1]}"
    return srv


def _run_grasp_cli(subargs):
    try:
        pw = password_for(DEFAULT_HOST)
    except Exception as exc:
        _emit(False, {"success": False, "output": f"credential_error: {exc}"})

    env = os.environ.copy()
    env["NANO_ROBOT_PASSWORD"] = pw
    env["PYTHONUTF8"] = "1"
    env["PYTHONIOENCODING"] = "utf-8"
    srv = _start_rgbd_shim_if_needed(env)
    cmd = [sys.executable, "-X", "utf8", "-B", str(HERE / "right_ground_grasp.py"), *subargs]
    try:
        p = subprocess.run(cmd, capture_output=True, text=True, env=env, encoding="utf-8", errors="replace")
    finally:
        if srv is not None:
            srv.shutdown()
            srv.server_close()
    stdout = (p.stdout or "").strip()
    stderr = (p.stderr or "").strip()
    if stdout:
        last_line = stdout.splitlines()[-1].strip()
        try:
            parsed = json.loads(last_line)
            if (
                subargs == ["status"]
                and isinstance(parsed, dict)
                and (parsed.get("preflight") or {}).get("all_pass")
                and not (parsed.get("head_block") or {}).get("visible")
            ):
                mob_script = HERE.parents[1] / "nano-mobile-grasp" / "scripts" / "mobile_grasp.py"
                if mob_script.exists():
                    try:
                        pm = subprocess.run(
                            [sys.executable, "-X", "utf8", "-B", str(mob_script), "status"],
                            capture_output=True, text=True, env=env, encoding="utf-8", errors="replace", timeout=45,
                        )
                        m_out = (pm.stdout or "").strip()
                        if m_out:
                            m_json = json.loads(m_out.splitlines()[-1].strip())
                            m_perc = m_json.get("perception") or {}
                            h_scan = m_perc.get("head_scan") or {}
                            parsed["auto_head_scan"] = h_scan
                            parsed["mobile_fused_target"] = m_perc.get("fused_target")
                            parsed["mobile_snapshots"] = m_perc.get("snapshots")
                            if h_scan.get("found") and isinstance(h_scan.get("head_wide"), dict):
                                parsed["head_block"] = h_scan["head_wide"]
                    except Exception as exc:
                        parsed["auto_head_scan_error"] = str(exc)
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

    if tool_name == "nano_right_grasp_status":
        _run_grasp_cli(["status"])
        return

    if tool_name == "nano_right_grasp_run":
        area_clear = bool(args.get("area_clear_confirmed", False))
        dry_run = bool(args.get("dry_run", False))
        allow_j2 = bool(args.get("allow_j2_recover", False))
        target_uv = args.get("target_uv")
        if not area_clear and not dry_run:
            _emit(
                False,
                {
                    "success": False,
                    "result": "refused",
                    "output": "安全拦截：必须先由现场人员明确确认机器人右臂周围 50 cm 内无人（area_clear_confirmed=true），才能启动机械臂。若仅做视觉检测与轨迹预检，请传 dry_run=true。",
                },
            )
        cli_args = ["run"]
        if dry_run:
            cli_args.append("--dry-run")
        if area_clear:
            cli_args.append("--area-clear-confirmed")
        if allow_j2:
            cli_args.append("--allow-j2-recover")
        if isinstance(target_uv, str) and "," in target_uv:
            cli_args.extend(["--target-uv", target_uv.strip()])
        _run_grasp_cli(cli_args)
        return

    if tool_name == "nano_right_grasp_fold":
        _run_grasp_cli(["fold"])
        return

    _emit(False, {"success": False, "output": f"unknown tool: {tool_name}"})


if __name__ == "__main__":
    main()
