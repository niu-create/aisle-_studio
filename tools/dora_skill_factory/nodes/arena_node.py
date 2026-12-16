#!/usr/bin/env python3
"""Dora 0.4.1 Atomic Node: Pure-Rust Nexus 3D Arena Hardware Bridge.

Bridges Dora IPC (`arena_req` -> `arena_res`) strictly to the non-privileged
sensor/control/kinematics HTTP endpoints of `nano_sim_server`.
Never exposes `/debug/eval` or `/debug/judge`.
"""

from __future__ import annotations

import json
import os
import sys
import urllib.error
import urllib.request
from typing import Any

import pyarrow as pa
from dora import Node

ARENA_URL = os.environ.get("ARENA_URL", "http://127.0.0.1:8766").rstrip("/")

ALLOWED_ROUTES: dict[str, tuple[str, str]] = {
    "sense": ("GET", "/sense"),
    "act_wheel": ("POST", "/act/wheel"),
    "act_joint": ("POST", "/act/joint"),
    "act_step": ("POST", "/act/step"),
    "act_stop": ("POST", "/act/stop"),
    "fk": ("POST", "/kinematics/fk"),
    "ik": ("POST", "/kinematics/ik"),
    "nav_plan": ("POST", "/nav/plan"),
}


def http_json(method: str, path: str, payload: dict[str, Any] | None = None) -> dict[str, Any]:
    url = f"{ARENA_URL}{path}"
    data = None
    headers = {}
    if method == "POST":
        data = json.dumps(payload or {}).encode("utf-8")
        headers["Content-Type"] = "application/json"
    req = urllib.request.Request(url, data=data, headers=headers, method=method)
    try:
        # A single blocking joint move can advance up to 1120 ticks. On CPU,
        # wait for its acknowledgement rather than issuing a second motion mid-step.
        timeout = 420.0 if path.startswith("/act/") else 60.0
        with urllib.request.urlopen(req, timeout=timeout) as resp:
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


def decode_msg(value: pa.Array) -> dict[str, Any]:
    items = value.to_pylist()
    if not items:
        return {}
    first = items[0]
    if isinstance(first, (bytes, bytearray)):
        first = first.decode("utf-8")
    return json.loads(first) if isinstance(first, str) else dict(first)


def main() -> None:
    node = Node()
    for event in node:
        etype = event["type"]
        if etype in ("STOP", "INPUT_CLOSED"):
            break
        if etype != "INPUT" or event["id"] != "arena_req":
            continue
        req = decode_msg(event["value"])
        req_id = req.get("req_id", "")
        op = str(req.get("op", ""))
        args = req.get("args") or {}
        if op not in ALLOWED_ROUTES:
            res = {"ok": False, "error": f"Disallowed or unknown arena op: {op}"}
        else:
            method, path = ALLOWED_ROUTES[op]
            res = http_json(method, path, args if method == "POST" else None)
            if "ok" not in res:
                res["ok"] = True
        reply = {"req_id": req_id, "op": op, "result": res}
        node.send_output("arena_res", pa.array([json.dumps(reply)]))


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        sys.exit(0)
