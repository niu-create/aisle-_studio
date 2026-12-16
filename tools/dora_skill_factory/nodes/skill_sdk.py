"""Dora 0.4.1 Skill Client SDK for Codex-generated `skill_node.py`.

Every perception and motion call is dispatched over real Dora 0.4.1 Arrow IPC
topics (`perceive_req`/`perceive_res` and `motion_req`/`motion_res`) to the
separate `perception_node` and `motion_node` processes.
"""

from __future__ import annotations

import json
import uuid
from typing import Any

import pyarrow as pa
from dora import Node


class DoraNanoSkill:
    """Ergonomic RPC client over Dora 0.4.1 topics for Adora Nano skills."""

    def __init__(self) -> None:
        self.node = Node()

    def _rpc(self, out_topic: str, in_topic: str, op: str, args: dict[str, Any] | None = None) -> dict[str, Any]:
        req_id = uuid.uuid4().hex[:12]
        payload = {"req_id": req_id, "op": op, "args": args or {}}
        self.node.send_output(out_topic, pa.array([json.dumps(payload)]))
        while True:
            event = self.node.next()
            if event is None or event["type"] == "STOP":
                return {"ok": False, "error": "Dora stream closed"}
            if event["type"] != "INPUT" or event["id"] != in_topic:
                continue
            items = event["value"].to_pylist()
            if not items:
                continue
            raw = items[0]
            if isinstance(raw, (bytes, bytearray)):
                raw = raw.decode("utf-8")
            msg = json.loads(raw) if isinstance(raw, str) else dict(raw)
            if msg.get("req_id") == req_id:
                return msg.get("result") or {"ok": False, "error": "Empty reply"}

    # ---- Perception atomic node (`perception_node`) ----
    def sense(self) -> dict[str, Any]:
        return self._rpc("perceive_req", "perceive_res", "sense")

    def perceive(
        self,
        colors: list[str] | None = None,
        cube_height_m: float = 0.04,
        object_heights_m: dict[str, float] | None = None,
        detect_table: bool = True,
        scan_obstacles: bool = True,
    ) -> dict[str, Any]:
        args: dict[str, Any] = {
            "cube_height_m": cube_height_m,
            "detect_table": detect_table,
            "scan_obstacles": scan_obstacles,
        }
        if colors is not None:
            args["colors"] = colors
        if object_heights_m is not None:
            args["object_heights_m"] = object_heights_m
        return self._rpc("perceive_req", "perceive_res", "detect", args)

    def snapshot(self, camera: str, out_path: str) -> dict[str, Any]:
        return self._rpc("perceive_req", "perceive_res", "snapshot", {"camera": camera, "out_path": out_path})

    # ---- Motion atomic node (`motion_node`) ----
    def motion(self, op: str, **kwargs: Any) -> dict[str, Any]:
        return self._rpc("motion_req", "motion_res", op, kwargs)

    def nav_posture(self, steps: int = 55) -> dict[str, Any]:
        return self.motion("nav_posture", steps=steps)

    def observe_posture(self, steps: int = 55) -> dict[str, Any]:
        return self.motion("observe_posture", steps=steps)

    def head_look(self, pan_rad: float | None = None, tilt_rad: float | None = None, steps: int = 28) -> dict[str, Any]:
        kw: dict[str, Any] = {"steps": steps}
        if pan_rad is not None:
            kw["pan_rad"] = pan_rad
        if tilt_rad is not None:
            kw["tilt_rad"] = tilt_rad
        return self.motion("head_look", **kw)

    def drive_wheel(
        self,
        speed_m_s: float = 0.0,
        turn_rad_s: float = 0.0,
        steps: int = 20,
        strafe_m_s: float = 0.0,
        brake: bool = True,
    ) -> dict[str, Any]:
        return self.motion(
            "drive_wheel",
            speed_m_s=speed_m_s,
            turn_rad_s=turn_rad_s,
            steps=steps,
            strafe_m_s=strafe_m_s,
            brake=brake,
        )

    def drive_distance(self, distance_m: float, speed_m_s: float = 0.11) -> dict[str, Any]:
        return self.motion("drive_distance", distance_m=distance_m, speed_m_s=speed_m_s)

    def strafe_distance(self, distance_m: float, speed_m_s: float = 0.08) -> dict[str, Any]:
        return self.motion("strafe_distance", distance_m=distance_m, speed_m_s=speed_m_s)

    def turn_by(self, angle_deg: float, turn_rate: float = 0.35) -> dict[str, Any]:
        return self.motion("turn_by", angle_deg=angle_deg, turn_rate=turn_rate)

    def turn_to_yaw(self, target_yaw_deg: float, turn_rate: float = 0.35) -> dict[str, Any]:
        return self.motion("turn_to_yaw", target_yaw_deg=target_yaw_deg, turn_rate=turn_rate)

    def nav_plan(
        self,
        start: list[float],
        goal: list[float],
        obstacles: list[dict[str, Any]],
        clearance_m: float = 0.24,
        bounds: list[float] | None = None,
    ) -> dict[str, Any]:
        kw: dict[str, Any] = {
            "start": start,
            "goal": goal,
            "obstacles": obstacles,
            "clearance_m": clearance_m,
        }
        if bounds is not None:
            kw["bounds"] = bounds
        return self.motion("nav_plan", **kw)

    def drive_to_xy(self, target_xy: list[float], speed_m_s: float = 0.12, tol_m: float = 0.06) -> dict[str, Any]:
        return self.motion("drive_to_xy", target_xy=target_xy, speed_m_s=speed_m_s, tol_m=tol_m)

    def follow_waypoints(self, waypoints: list[list[float]], speed_m_s: float = 0.12, tol_m: float = 0.07) -> dict[str, Any]:
        return self.motion("follow_waypoints", waypoints=waypoints, speed_m_s=speed_m_s, tol_m=tol_m)

    def move_arm_ik(
        self,
        target_xyz: list[float],
        mode: str = "down",
        cube_width_m: float = 0.04,
        steps: int = 60,
        settle_steps: int = 12,
        gripper: float | None = None,
    ) -> dict[str, Any]:
        kw: dict[str, Any] = {
            "target_xyz": target_xyz,
            "mode": mode,
            "cube_width_m": cube_width_m,
            "steps": steps,
            "settle_steps": settle_steps,
        }
        if gripper is not None:
            kw["gripper"] = gripper
        return self.motion("move_arm_ik", **kw)

    def set_joints(self, values: dict[str, float], steps: int = 55, settle_steps: int = 10) -> dict[str, Any]:
        return self.motion("set_joints", values=values, steps=steps, settle_steps=settle_steps)

    def open_gripper(self, val: float = -0.28, steps: int = 35) -> dict[str, Any]:
        return self.motion("open_gripper", val=val, steps=steps)

    def close_gripper(self, val: float = 0.43, steps: int = 48) -> dict[str, Any]:
        return self.motion("close_gripper", val=val, steps=steps)

    def grasp_floor_object(
        self,
        target_xy: list[float],
        object_width_m: float = 0.04,
        object_height_m: float = 0.04,
    ) -> dict[str, Any]:
        return self.motion(
            "grasp_floor_object",
            target_xy=target_xy,
            object_width_m=object_width_m,
            object_height_m=object_height_m,
        )

    def cradle_carry_lift(self, cube_width_m: float = 0.04) -> dict[str, Any]:
        return self.motion("cradle_carry_lift", cube_width_m=cube_width_m)

    def cradle_place_on_surface(
        self,
        surface_z_m: float = 0.44,
        reach_x_m: float = 0.445,
        reach_y_m: float = 0.16,
        cube_width_m: float = 0.04,
    ) -> dict[str, Any]:
        return self.motion(
            "cradle_place_on_surface",
            surface_z_m=surface_z_m,
            reach_x_m=reach_x_m,
            reach_y_m=reach_y_m,
            cube_width_m=cube_width_m,
        )

    def push_sweep(
        self,
        approach_xyz: list[float] | None = None,
        push_distance_m: float = 0.40,
        push_speed_m_s: float = 0.09,
        retreat_m: float = 0.14,
    ) -> dict[str, Any]:
        return self.motion(
            "push_sweep",
            approach_xyz=approach_xyz,
            push_distance_m=push_distance_m,
            push_speed_m_s=push_speed_m_s,
            retreat_m=retreat_m,
        )

    def fk(self) -> dict[str, Any]:
        return self.motion("fk")

    def step(self, steps: int = 20) -> dict[str, Any]:
        return self.motion("step", steps=steps)

    def stop(self) -> dict[str, Any]:
        return self.motion("stop")
