#!/usr/bin/env python3
"""Dora 0.4.1 Atomic Node: Pure Onboard RGB Perception & Obstacle Clearance.

Calls ONLY onboard camera/encoder perception endpoints (`/vision/detect`,
`/sense`, `/camera/{head,left_wrist,right_wrist}.png`) on `nano_sim_server`.
Zero privileged simulator state ever crosses this node.
"""

from __future__ import annotations

import json
import os
import sys
import urllib.error
import urllib.request
from pathlib import Path
from typing import Any

import pyarrow as pa
from dora import Node

ARENA_URL = os.environ.get("ARENA_URL", "http://127.0.0.1:8766").rstrip("/")
ALLOWED_ONBOARD_CAMS = {"head", "left_wrist", "right_wrist"}


def http_json(method: str, path: str, payload: dict[str, Any] | None = None) -> dict[str, Any]:
    url = f"{ARENA_URL}{path}"
    data = None
    headers = {}
    if method == "POST":
        data = json.dumps(payload or {}).encode("utf-8")
        headers["Content-Type"] = "application/json"
    req = urllib.request.Request(url, data=data, headers=headers, method=method)
    try:
        with urllib.request.urlopen(req, timeout=30.0) as resp:
            return json.loads(resp.read().decode("utf-8"))
    except urllib.error.HTTPError as e:
        raw = e.read().decode("utf-8", errors="replace")
        try:
            err = json.loads(raw)
        except Exception:
            err = {"ok": False, "error": f"HTTP {e.code}: {raw}"}
        err.setdefault("ok", False)
        return err
    except Exception as e:
        return {"ok": False, "error": f"{type(e).__name__}: {e}"}


def http_bytes(path: str) -> bytes:
    with urllib.request.urlopen(f"{ARENA_URL}{path}", timeout=30.0) as resp:
        return resp.read()


def decode_msg(value: pa.Array) -> dict[str, Any]:
    items = value.to_pylist()
    if not items:
        return {}
    first = items[0]
    if isinstance(first, (bytes, bytearray)):
        first = first.decode("utf-8")
    return json.loads(first) if isinstance(first, str) else dict(first)


def handle_request(req: dict[str, Any]) -> dict[str, Any]:
    op = str(req.get("op", "detect"))
    args = req.get("args") or {}
    if op == "sense":
        sense = http_json("GET", "/sense")
        return {
            "ok": True,
            "tick": sense.get("tick"),
            "sim_time_s": sense.get("sim_time_s"),
            "odometry": sense.get("odometry"),
            "encoders_by_name": sense.get("encoders_by_name"),
            "wheel_guard": sense.get("wheel_guard"),
        }
    if op == "snapshot":
        cam = str(args.get("camera", "head"))
        if cam not in ALLOWED_ONBOARD_CAMS:
            return {"ok": False, "error": f"Camera '{cam}' is not an onboard camera"}
        out_path = str(args.get("out_path", ""))
        if not out_path:
            return {"ok": False, "error": "Missing out_path"}
        try:
            png = http_bytes(f"/camera/{cam}.png")
            p = Path(out_path)
            p.parent.mkdir(parents=True, exist_ok=True)
            p.write_bytes(png)
            return {"ok": True, "camera": cam, "path": str(p), "bytes": len(png)}
        except Exception as e:
            return {"ok": False, "error": f"{type(e).__name__}: {e}"}
    if op == "detect":
        body: dict[str, Any] = {
            "cube_height_m": float(args.get("cube_height_m", 0.04)),
            "detect_table": bool(args.get("detect_table", True)),
            "scan_obstacles": bool(args.get("scan_obstacles", True)),
        }
        if "colors" in args and args["colors"]:
            body["colors"] = list(args["colors"])
        elif "color" in args and args["color"]:
            body["color"] = str(args["color"])
        if "object_heights_m" in args and isinstance(args["object_heights_m"], dict):
            body["object_heights_m"] = args["object_heights_m"]
        det = http_json("POST", "/vision/detect", body)
        sense = http_json("GET", "/sense")
        return {
            "ok": det.get("ok", True),
            "tick": det.get("tick", sense.get("tick")),
            "sim_time_s": sense.get("sim_time_s"),
            "odometry": sense.get("odometry"),
            "encoders_by_name": sense.get("encoders_by_name"),
            "wheel_guard": sense.get("wheel_guard"),
            "cubes": det.get("cubes", {}),
            "table_edge": det.get("table_edge"),
            "obstacle_sectors": det.get("obstacle_sectors", []),
        }
    return {"ok": False, "error": f"Unknown perception op: {op}"}


def main() -> None:
    node = Node()
    for event in node:
        etype = event["type"]
        if etype in ("STOP", "INPUT_CLOSED"):
            break
        if etype != "INPUT" or event["id"] != "perceive_req":
            continue
        req = decode_msg(event["value"])
        req_id = req.get("req_id", "")
        res = handle_request(req)
        reply = {"req_id": req_id, "op": req.get("op", "detect"), "result": res}
        node.send_output("perceive_res", pa.array([json.dumps(reply)]))


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        sys.exit(0)
