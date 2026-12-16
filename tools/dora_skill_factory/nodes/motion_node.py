#!/usr/bin/env python3
"""Dora 0.4.1 Atomic Node: Composable Motion & Manipulation Primitives.

Receives task-agnostic motion requests on Dora topic `motion_req`, executes them
strictly by sending low-level commands over Dora topic `arena_req` -> `arena_node`
-> `arena_res`, and returns structured acknowledgments on `motion_res`.
"""

from __future__ import annotations

import json
import math
import sys
import uuid
from typing import Any

import pyarrow as pa
from dora import Node

NAV_POSTURE: dict[str, float] = {
    "head_pan_joint": 0.0,
    "head_tilt_joint": 0.60,
    "left_j1_yaw": 0.0,
    "left_j2_pitch": -0.85,
    "left_j3_pitch": -1.25,
    "left_j4_pitch": 1.15,
    "left_j5_roll": 0.0,
    "left_j6_gripper": -0.25,
    "right_j1_yaw": -2.60,
    "right_j2_pitch": 2.15,
    "right_j3_pitch": -0.90,
    "right_j4_pitch": -0.35,
    "right_j5_roll": 0.0,
    "right_j6_gripper": 0.40,
}

OBSERVE_POSTURE: dict[str, float] = {
    "head_pan_joint": 0.0,
    "head_tilt_joint": 0.62,
    "left_j1_yaw": 0.20,
    "left_j2_pitch": 0.0,
    "left_j3_pitch": 0.35,
    "left_j4_pitch": -1.00,
    "left_j5_roll": 0.0,
    "left_j6_gripper": -0.25,
    "right_j1_yaw": -2.60,
    "right_j2_pitch": 2.15,
    "right_j3_pitch": -0.90,
    "right_j4_pitch": -0.35,
    "right_j5_roll": 0.0,
    "right_j6_gripper": 0.40,
}

BASE_Z_M = 0.036
GRIP_OPEN_RAD = -0.295
# Balanced silicone pinch (`0.42`, exact match to `pickup.rs::GRIP_CLOSED_RAD`) across close,
# vertical lift, wrist curl, and carry so the ForceBased gripper never over-penetrates the cube
# or injects multibody reaction impulses into the chassis during wrist curl!
GRIP_GRASP_RAD = 0.42
GRIP_CLOSED_RAD = 0.42
GRIP_PUSH_RAD = 0.65


def wrap_angle(a: float) -> float:
    return (a + math.pi) % (2.0 * math.pi) - math.pi


def clamp(v: float, lo: float, hi: float) -> float:
    return max(lo, min(hi, v))


def decode_msg(value: pa.Array) -> dict[str, Any]:
    items = value.to_pylist()
    if not items:
        return {}
    first = items[0]
    if isinstance(first, (bytes, bytearray)):
        first = first.decode("utf-8")
    return json.loads(first) if isinstance(first, str) else dict(first)


class MotionExecutor:
    def __init__(self, node: Node) -> None:
        self.node = node
        self.pending_motion: list[dict[str, Any]] = []
        self.stopped = False

    def arena_call(self, op: str, args: dict[str, Any] | None = None) -> dict[str, Any]:
        req_id = uuid.uuid4().hex[:12]
        payload = {"req_id": req_id, "op": op, "args": args or {}}
        self.node.send_output("arena_req", pa.array([json.dumps(payload)]))
        while True:
            event = self.node.next()
            if event is None or event["type"] == "STOP":
                self.stopped = True
                return {"ok": False, "error": "Dora stream stopped"}
            if event["type"] == "INPUT_CLOSED" and event["id"] in ("motion_req", "arena_res"):
                self.stopped = True
                return {"ok": False, "error": "Dora input closed"}
            if event["type"] != "INPUT":
                continue
            eid = event["id"]
            msg = decode_msg(event["value"])
            if eid == "arena_res" and msg.get("req_id") == req_id:
                return msg.get("result") or {"ok": False, "error": "Empty arena result"}
            if eid == "motion_req":
                self.pending_motion.append(msg)

    def get_odom(self) -> tuple[float, float, float]:
        s = self.arena_call("sense")
        od = s.get("odometry") or {}
        return (
            float(od.get("x_m", 0.0)),
            float(od.get("y_m", 0.0)),
            float(od.get("yaw_rad", 0.0)),
        )

    def act_joint(
        self, values: dict[str, float], steps: int = 55, settle_steps: int = 10
    ) -> dict[str, Any]:
        return self.arena_call(
            "act_joint",
            {"values": values, "steps": int(steps), "settle_steps": int(settle_steps)},
        )

    def act_wheel(
        self,
        speed_m_s: float = 0.0,
        turn_rad_s: float = 0.0,
        steps: int = 20,
        strafe_m_s: float = 0.0,
        brake: bool = True,
    ) -> dict[str, Any]:
        return self.arena_call(
            "act_wheel",
            {
                "speed_m_s": float(speed_m_s),
                "strafe_m_s": float(strafe_m_s),
                "turn_rad_s": float(turn_rad_s),
                "steps": int(steps),
                "brake": bool(brake),
            },
        )

    def turn_to_yaw(self, target_yaw_rad: float, turn_rate: float = 0.35, tol_deg: float = 3.0) -> dict[str, Any]:
        tol = math.radians(tol_deg)
        last: dict[str, Any] = {"ok": True}
        for _ in range(45):
            _, _, yaw = self.get_odom()
            err = wrap_angle(target_yaw_rad - yaw)
            if abs(err) <= tol:
                break
            rate = clamp(err * 1.9, -abs(turn_rate), abs(turn_rate))
            if abs(rate) < 0.14:
                rate = math.copysign(0.14, err)
            steps = int(clamp(abs(err) / max(abs(rate), 0.12) / 0.01, 5, 22))
            last = self.act_wheel(0.0, rate, steps=steps, brake=(abs(err) < 0.18))
        x, y, yaw = self.get_odom()
        return {
            "ok": True,
            "odometry": {"x_m": x, "y_m": y, "yaw_rad": yaw, "yaw_deg": math.degrees(yaw)},
            "contacts": last.get("contacts", {}),
            "tick": last.get("tick"),
        }

    def turn_by(self, angle_deg: float, turn_rate: float = 0.35) -> dict[str, Any]:
        _, _, yaw0 = self.get_odom()
        return self.turn_to_yaw(wrap_angle(yaw0 + math.radians(angle_deg)), turn_rate=turn_rate)

    def drive_distance(self, distance_m: float, speed_m_s: float = 0.11) -> dict[str, Any]:
        x0, y0, yaw0 = self.get_odom()
        sign = 1.0 if distance_m >= 0.0 else -1.0
        target_d = abs(distance_m)
        spd_lim = clamp(abs(speed_m_s), 0.04, 0.16 if sign > 0 else 0.13)
        last: dict[str, Any] = {"ok": True}
        for _ in range(90):
            x, y, yaw = self.get_odom()
            # Signed progress along initial heading
            prog = (x - x0) * math.cos(yaw0) + (y - y0) * math.sin(yaw0)
            rem = distance_m - prog
            if rem * sign <= 0.012:
                break
            v = sign * clamp(abs(rem) * 1.4, 0.045, spd_lim)
            w = clamp(wrap_angle(yaw0 - yaw) * 1.5, -0.35, 0.35)
            steps = int(clamp(abs(rem) / max(abs(v), 0.04) / 0.01, 6, 20))
            last = self.act_wheel(v, w, steps=steps, brake=(abs(rem) < 0.06))
        self.act_wheel(0.0, 0.0, steps=8, brake=True)
        x, y, yaw = self.get_odom()
        moved = (x - x0) * math.cos(yaw0) + (y - y0) * math.sin(yaw0)
        return {
            "ok": True,
            "requested_m": distance_m,
            "moved_m": round(moved, 4),
            "odometry": {"x_m": x, "y_m": y, "yaw_rad": yaw, "yaw_deg": math.degrees(yaw)},
            "contacts": last.get("contacts", {}),
            "tick": last.get("tick"),
        }

    def strafe_distance(self, distance_m: float, speed_m_s: float = 0.08) -> dict[str, Any]:
        """Moves laterally (`+` left / `-` right) relative to current heading.

        Nano's 3-wheel spheres have isotropic rolling friction, so a short turn-drive-turn
        maneuver is ~10x faster and far more accurate than pure lateral wheel slip.
        """
        x0, y0, yaw0 = self.get_odom()
        d = float(distance_m)
        if abs(d) < 0.015:
            return {
                "ok": True,
                "odometry": {"x_m": x0, "y_m": y0, "yaw_rad": yaw0, "yaw_deg": math.degrees(yaw0)},
                "contacts": {},
            }
        tx = x0 - math.sin(yaw0) * d
        ty = y0 + math.cos(yaw0) * d
        self.drive_to_xy([tx, ty], speed_m_s=max(0.10, abs(speed_m_s)), tol_m=0.015)
        res = self.turn_to_yaw(yaw0, turn_rate=0.35, tol_deg=3.0)
        return res

    def drive_to_xy(
        self, target_xy: list[float], speed_m_s: float = 0.13, tol_m: float = 0.06
    ) -> dict[str, Any]:
        tx, ty = float(target_xy[0]), float(target_xy[1])
        tol = max(0.012, float(tol_m))
        last: dict[str, Any] = {"ok": True}
        for _ in range(90):
            x, y, yaw = self.get_odom()
            dx, dy = tx - x, ty - y
            dist = math.hypot(dx, dy)
            if dist <= tol:
                break
            ang = math.atan2(dy, dx)
            err = wrap_angle(ang - yaw)
            if abs(err) > 0.28:
                w = clamp(err * 1.9, -0.55, 0.55)
                if abs(w) < 0.18:
                    w = math.copysign(0.18, err)
                steps = int(clamp(abs(err) / abs(w) / 0.01, 10, 32))
                last = self.act_wheel(0.0, w, steps=steps, brake=False)
            else:
                v = clamp(dist * 1.2, 0.06, clamp(speed_m_s, 0.07, 0.16))
                w = clamp(err * 1.6, -0.45, 0.45)
                steps = int(clamp(dist / v / 0.01, 12, 35))
                last = self.act_wheel(v, w, steps=steps, brake=(dist < 0.12))
        self.act_wheel(0.0, 0.0, steps=10, brake=True)
        x, y, yaw = self.get_odom()
        return {
            "ok": True,
            "target_xy": [tx, ty],
            "remaining_m": round(math.hypot(tx - x, ty - y), 4),
            "odometry": {"x_m": x, "y_m": y, "yaw_rad": yaw, "yaw_deg": math.degrees(yaw)},
            "contacts": last.get("contacts", {}),
            "tick": last.get("tick"),
        }

    def move_arm_ik(
        self,
        target_xyz: list[float],
        mode: str = "down",
        cube_width_m: float = 0.04,
        steps: int = 60,
        settle_steps: int = 12,
        gripper: float | None = None,
    ) -> dict[str, Any]:
        ik = self.arena_call(
            "ik",
            {"target_xyz": [float(v) for v in target_xyz], "mode": mode, "cube_width_m": float(cube_width_m)},
        )
        if (not ik.get("ok", True) or "values" not in ik) and mode == "nearby":
            # Automatic multi-seed fallback if seeded IK is trapped on an incompatible elbow branch
            ik = self.arena_call(
                "ik",
                {"target_xyz": [float(v) for v in target_xyz], "mode": "down", "cube_width_m": float(cube_width_m)},
            )
        if not ik.get("ok", True) or "values" not in ik:
            return {"ok": False, "error": ik.get("error", "IK failed"), "ik": ik}
        vals = dict(ik["values"])
        if gripper is not None:
            vals["left_j6_gripper"] = float(gripper)
        ack = self.act_joint(vals, steps=steps, settle_steps=settle_steps)
        return {
            "ok": ack.get("ok", False),
            "ik_error_m": ik.get("error_m"),
            "achieved_xyz_base": ik.get("achieved_xyz_base"),
            "tick": ack.get("tick"),
            "contacts": ack.get("contacts", {}),
        }

    def grasp_floor_object(
        self,
        target_xy: list[float],
        object_width_m: float = 0.04,
        object_height_m: float = 0.04,
    ) -> dict[str, Any]:
        """Branch-consistent floor grasp + supported cradle lift atomic primitive.

        Solves the floor grasp pose first via multi-seed `down` IK (locking onto the
        floor-reachable `j3 > 0` elbow branch), then seeds pre-grasp `+8.5 cm` above it
        on the exact same branch so vertical descent never flips elbows or fails IK.
        """
        tx, ty = float(target_xy[0]), float(target_xy[1])
        # Exact vertical center of floor object in `base_link` (`base_z ≈ 0.0337 m`), matching `pickup.rs`
        z_grasp = -BASE_Z_M + float(object_height_m) * 0.5 + 0.004
        z_pre = z_grasp + 0.085

        # 1. Solve floor grasp IK first to pick the floor-reachable elbow branch (`j3 > 0`),
        # keeping `left_j5_roll = 0.0` (parallel to floor cube faces), then seed pre-grasp
        # directly above on the exact same branch.
        grasp_ik = self.arena_call(
            "ik",
            {"target_xyz": [tx, ty, z_grasp], "mode": "down", "cube_width_m": float(object_width_m)},
        )
        if not grasp_ik.get("ok", True) or "values" not in grasp_ik:
            return {"ok": False, "stage": "grasp_ik", "detail": grasp_ik}

        sense = self.arena_call("sense")
        names = sense.get("joint_names") or []
        base_enc = list(sense.get("encoders") or [])
        grasp_vals = dict(grasp_ik["values"])

        def make_seed(vals: dict[str, float]) -> list[float]:
            s = list(base_enc)
            for idx, jn in enumerate(names):
                if jn in vals:
                    s[idx] = float(vals[jn])
            return s

        # Build branch-consistent 5-point Cartesian vertical descent (matching `pickup.rs::ComputeDescend`)
        # from z_grasp + 0.090 m straight down to z_grasp so elbow arc never sweeps sideways into the cube!
        descent_wps: list[dict[str, float]] = [dict(grasp_vals)]
        if names and len(base_enc) == len(names):
            prev_vals = grasp_vals
            for dz in (0.022, 0.044, 0.066, 0.090):
                wp_ik = self.arena_call(
                    "ik",
                    {
                        "target_xyz": [tx, ty, z_grasp + dz],
                        "mode": "nearby",
                        "cube_width_m": float(object_width_m),
                        "encoders": make_seed(prev_vals),
                    },
                )
                if wp_ik.get("ok", True) and "values" in wp_ik:
                    prev_vals = dict(wp_ik["values"])
                    descent_wps.append(prev_vals)
        descent_wps.reverse()  # top pre-grasp -> intermediate vertical waypoints -> z_grasp

        # 3. Open jaws & move through straight Cartesian vertical descent waypoints
        self.act_joint({"left_j6_gripper": GRIP_OPEN_RAD}, steps=25, settle_steps=4)
        ack_desc: dict[str, Any] = {"ok": True}
        for wp_idx, wp in enumerate(descent_wps):
            wp_cmd = dict(wp)
            wp_cmd["left_j6_gripper"] = GRIP_OPEN_RAD
            is_first = wp_idx == 0
            is_last = wp_idx == len(descent_wps) - 1
            ack_desc = self.act_joint(
                wp_cmd,
                steps=55 if is_first else 16,
                settle_steps=6 if is_first else (12 if is_last else 2),
            )
            if not ack_desc.get("ok", False):
                return {"ok": False, "stage": "descend", "detail": ack_desc}

        # 5. Match `pickup.rs::CloseGrip`: step target immediately (`steps=5`) and hold 80 ticks
        # (`0.80 s`) so the 0.22 N*m ForceBased gripper motor cleanly seats the cube at `0.42`!
        self.act_joint({"left_j6_gripper": GRIP_CLOSED_RAD}, steps=5, settle_steps=80)
        lift_res = self.cradle_carry_lift(cube_width_m=float(object_width_m))
        lift_res["grasp_ik_error_m"] = grasp_ik.get("error_m")
        return lift_res

    def cradle_carry_lift(self, cube_width_m: float = 0.04) -> dict[str, Any]:
        """Lifts a grasped floor object cleanly into Nano's CoM-stable horizontal spoon cradle."""
        # 1. Read current arm joints & grip point
        sense = self.arena_call("sense")
        enc = sense.get("encoders_by_name") or {}
        fk = self.arena_call("fk")
        gp = fk.get("left_grip_xyz_base") or [0.34, 0.08, 0.01]

        # 2. Short vertical lift (+4.0 cm, matching `pickup.rs`) to clear the floor cleanly
        # while halving vertical hang slip before immediately curling into the horizontal spoon!
        lift_xyz = [float(gp[0]), float(gp[1]), max(float(gp[2]) + 0.040, 0.032)]
        self.move_arm_ik(
            lift_xyz,
            mode="nearby",
            cube_width_m=cube_width_m,
            steps=40,
            settle_steps=8,
            gripper=GRIP_GRASP_RAD,
        )

        # 3. Curl wrist into +48 deg spoon (`left_j5_roll = 1.35`, `left_finger_a` underneath)
        sense = self.arena_call("sense")
        enc = sense.get("encoders_by_name") or {}
        j2 = float(enc.get("left_j2_pitch", -0.5))
        j3 = float(enc.get("left_j3_pitch", 0.9))
        j4_curl = clamp(-0.84 - j2 - j3, -2.0, 2.0)
        # Smooth ~1.0 rad/s wrist curl (matching `pickup.rs::LIFT` pacing) with balanced `0.42`
        # pinch keeps chassis peak_tilt < 0.5 deg throughout the 135 deg spoon pivot!
        self.act_joint(
            {
                "left_j4_pitch": j4_curl,
                "left_j5_roll": 1.35,
                "left_j6_gripper": GRIP_CLOSED_RAD,
            },
            steps=220,
            settle_steps=10,
        )

        # 4. Scoop smoothly into upper-branch upright-cup carry posture (`j3 < 0`, CoM-stable!)
        # CRITICAL: match `pickup.rs::ComputeLift` by keeping `left_j1_yaw` near `-0.44` (over the
        # center of Nano's 3-wheel support triangle, tri_margin > +45 mm) instead of swinging it
        # outward to `+0.12` over the front-left tipping edge!
        ack = self.act_joint(
            {
                "left_j2_pitch": 0.05,
                "left_j3_pitch": -0.95,
                "left_j4_pitch": -0.67,
                "left_j5_roll": 1.35,
                "left_j6_gripper": GRIP_CLOSED_RAD,
                # Tuck right arm cleanly so table docking never clips
                "right_j1_yaw": -2.60,
                "right_j2_pitch": 2.15,
                "right_j3_pitch": -0.90,
                "right_j4_pitch": -0.35,
            },
            steps=180,
            settle_steps=18,
        )
        return {
            "ok": ack.get("ok", False),
            "tick": ack.get("tick"),
            "contacts": ack.get("contacts", {}),
            "wheel_guard": ack.get("wheel_guard"),
        }

    def cradle_place_on_surface(
        self,
        surface_z_m: float = 0.44,
        reach_x_m: float = 0.445,
        reach_y_m: float = 0.16,
        cube_width_m: float = 0.04,
    ) -> dict[str, Any]:
        """Raises cradled object clear of a surface rim, hovers, releases via U-spoon roll, retracts."""
        # Exact geometry verified in `kinematics.rs::supported_grasp_waypoints_are_reachable_and_clear_of_base`
        place_z_base = (surface_z_m + cube_width_m * 0.5 + 0.106) - BASE_Z_M
        hover_z_base = place_z_base + 0.030
        raise_z_base = clamp(hover_z_base, 0.46, 0.62)

        # 1. Raise close to torso (`x=0.22`) so fingertips never clip the vertical surface front wall
        r1 = self.move_arm_ik(
            [0.22, 0.21, raise_z_base],
            mode="supported",
            cube_width_m=cube_width_m,
            steps=55,
            settle_steps=10,
            gripper=GRIP_CLOSED_RAD,
        )
        if not r1.get("ok"):
            return {"ok": False, "stage": "raise", "detail": r1}

        # 2. Glide horizontally over the surface
        r2 = self.move_arm_ik(
            [reach_x_m, reach_y_m, hover_z_base],
            mode="supported",
            cube_width_m=cube_width_m,
            steps=55,
            settle_steps=10,
            gripper=GRIP_CLOSED_RAD,
        )
        if not r2.get("ok"):
            return {"ok": False, "stage": "hover", "detail": r2}

        # 3. Lower gently into release altitude above tabletop
        r3 = self.move_arm_ik(
            [reach_x_m, reach_y_m, place_z_base],
            mode="supported",
            cube_width_m=cube_width_m,
            steps=40,
            settle_steps=10,
            gripper=GRIP_CLOSED_RAD,
        )
        if not r3.get("ok"):
            return {"ok": False, "stage": "place", "detail": r3}

        # 4. Open jaws & roll U-spoon from +1.35 -> -1.00 so cube drops cleanly onto tabletop
        self.act_joint({"left_j6_gripper": GRIP_OPEN_RAD}, steps=35, settle_steps=8)
        self.act_joint(
            {"left_j5_roll": -1.00, "left_j6_gripper": GRIP_OPEN_RAD},
            steps=60,
            settle_steps=20,
        )

        # 5. Pull arm up & back clear of tabletop before folding
        self.move_arm_ik(
            [max(reach_x_m - 0.14, 0.20), reach_y_m, min(place_z_base + 0.06, 0.60)],
            mode="free",
            cube_width_m=cube_width_m,
            steps=45,
            settle_steps=10,
            gripper=GRIP_OPEN_RAD,
        )
        ack = self.act_joint(NAV_POSTURE, steps=60, settle_steps=25)
        return {
            "ok": ack.get("ok", False),
            "tick": ack.get("tick"),
            "contacts": ack.get("contacts", {}),
            "wheel_guard": ack.get("wheel_guard"),
        }

    def push_sweep(
        self,
        approach_xyz: list[float] | None = None,
        push_distance_m: float = 0.40,
        push_speed_m_s: float = 0.09,
        retreat_m: float = 0.14,
    ) -> dict[str, Any]:
        """Non-prehensile push primitive: lowers closed left arm paddle behind object and sweeps forward."""
        # Tuck right arm so it never touches side walls while pushing
        self.act_joint(
            {
                "right_j1_yaw": -2.60,
                "right_j2_pitch": 2.15,
                "right_j3_pitch": -0.90,
                "right_j4_pitch": -0.35,
                "right_j5_roll": 0.0,
                "right_j6_gripper": 0.40,
                "left_j6_gripper": GRIP_PUSH_RAD,
            },
            steps=40,
            settle_steps=8,
        )
        xyz = approach_xyz or [0.33, 0.03, 0.055]
        r_arm = self.move_arm_ik(
            xyz,
            mode="push",
            steps=60,
            settle_steps=12,
            gripper=GRIP_PUSH_RAD,
        )
        if not r_arm.get("ok"):
            return {"ok": False, "stage": "push_ik", "detail": r_arm}

        drive_res = self.drive_distance(push_distance_m, speed_m_s=push_speed_m_s)
        if retreat_m > 0.01:
            self.drive_distance(-abs(retreat_m), speed_m_s=0.08)
        self.act_joint(OBSERVE_POSTURE, steps=55, settle_steps=12)
        return {
            "ok": True,
            "moved_m": drive_res.get("moved_m"),
            "odometry": drive_res.get("odometry"),
            "contacts": drive_res.get("contacts", {}),
            "tick": drive_res.get("tick"),
        }

    def handle(self, req: dict[str, Any]) -> dict[str, Any]:
        op = str(req.get("op", ""))
        args = req.get("args") or {}
        if op == "nav_posture":
            return self.act_joint(NAV_POSTURE, steps=int(args.get("steps", 55)), settle_steps=12)
        if op == "observe_posture":
            return self.act_joint(OBSERVE_POSTURE, steps=int(args.get("steps", 55)), settle_steps=12)
        if op == "head_look":
            vals: dict[str, float] = {}
            if "pan_rad" in args:
                vals["head_pan_joint"] = float(args["pan_rad"])
            if "tilt_rad" in args:
                vals["head_tilt_joint"] = float(args["tilt_rad"])
            return self.act_joint(vals, steps=int(args.get("steps", 28)), settle_steps=6)
        if op == "drive_wheel":
            return self.act_wheel(
                speed_m_s=float(args.get("speed_m_s", 0.0)),
                turn_rad_s=float(args.get("turn_rad_s", 0.0)),
                steps=int(args.get("steps", 20)),
                strafe_m_s=float(args.get("strafe_m_s", 0.0)),
                brake=bool(args.get("brake", True)),
            )
        if op == "drive_distance":
            return self.drive_distance(
                float(args.get("distance_m", 0.0)),
                speed_m_s=float(args.get("speed_m_s", 0.11)),
            )
        if op == "strafe_distance":
            return self.strafe_distance(
                float(args.get("distance_m", 0.0)),
                speed_m_s=float(args.get("speed_m_s", 0.08)),
            )
        if op == "turn_by":
            return self.turn_by(
                float(args.get("angle_deg", 0.0)),
                turn_rate=float(args.get("turn_rate", 0.35)),
            )
        if op == "turn_to_yaw":
            return self.turn_to_yaw(
                math.radians(float(args.get("target_yaw_deg", 0.0))),
                turn_rate=float(args.get("turn_rate", 0.35)),
            )
        if op == "nav_plan":
            return self.arena_call("nav_plan", args)
        if op == "drive_to_xy":
            return self.drive_to_xy(
                args["target_xy"],
                speed_m_s=float(args.get("speed_m_s", 0.12)),
                tol_m=float(args.get("tol_m", 0.06)),
            )
        if op == "follow_waypoints":
            wps = args.get("waypoints") or []
            spd = float(args.get("speed_m_s", 0.12))
            tol = float(args.get("tol_m", 0.07))
            last: dict[str, Any] = {"ok": True}
            for wp in wps:
                last = self.drive_to_xy(wp, speed_m_s=spd, tol_m=tol)
                if not last.get("ok"):
                    return last
            return last
        if op == "move_arm_ik":
            return self.move_arm_ik(
                args["target_xyz"],
                mode=str(args.get("mode", "down")),
                cube_width_m=float(args.get("cube_width_m", 0.04)),
                steps=int(args.get("steps", 60)),
                settle_steps=int(args.get("settle_steps", 12)),
                gripper=args.get("gripper"),
            )
        if op == "set_joints":
            return self.act_joint(
                {str(k): float(v) for k, v in (args.get("values") or {}).items()},
                steps=int(args.get("steps", 55)),
                settle_steps=int(args.get("settle_steps", 10)),
            )
        if op == "open_gripper":
            return self.act_joint(
                {"left_j6_gripper": float(args.get("val", GRIP_OPEN_RAD))},
                steps=int(args.get("steps", 35)),
                settle_steps=8,
            )
        if op == "close_gripper":
            return self.act_joint(
                {"left_j6_gripper": float(args.get("val", GRIP_CLOSED_RAD))},
                steps=int(args.get("steps", 48)),
                settle_steps=14,
            )
        if op == "grasp_floor_object":
            return self.grasp_floor_object(
                target_xy=args["target_xy"],
                object_width_m=float(args.get("object_width_m", 0.04)),
                object_height_m=float(args.get("object_height_m", 0.04)),
            )
        if op == "cradle_carry_lift":
            return self.cradle_carry_lift(cube_width_m=float(args.get("cube_width_m", 0.04)))
        if op == "cradle_place_on_surface":
            return self.cradle_place_on_surface(
                surface_z_m=float(args.get("surface_z_m", 0.44)),
                reach_x_m=float(args.get("reach_x_m", 0.445)),
                reach_y_m=float(args.get("reach_y_m", 0.16)),
                cube_width_m=float(args.get("cube_width_m", 0.04)),
            )
        if op == "push_sweep":
            return self.push_sweep(
                approach_xyz=args.get("approach_xyz"),
                push_distance_m=float(args.get("push_distance_m", 0.40)),
                push_speed_m_s=float(args.get("push_speed_m_s", 0.09)),
                retreat_m=float(args.get("retreat_m", 0.14)),
            )
        if op == "fk":
            return self.arena_call("fk", args)
        if op == "step":
            return self.arena_call("act_step", {"steps": int(args.get("steps", 20))})
        if op == "stop":
            return self.arena_call("act_stop")
        return {"ok": False, "error": f"Unknown motion op: {op}"}


def main() -> None:
    node = Node()
    executor = MotionExecutor(node)
    while not executor.stopped:
        if executor.pending_motion:
            req = executor.pending_motion.pop(0)
        else:
            event = node.next()
            if event is None or event["type"] == "STOP":
                break
            if event["type"] == "INPUT_CLOSED" and event["id"] == "motion_req":
                break
            if event["type"] != "INPUT" or event["id"] != "motion_req":
                continue
            req = decode_msg(event["value"])
        req_id = req.get("req_id", "")
        res = executor.handle(req)
        reply = {"req_id": req_id, "op": req.get("op", ""), "result": res}
        node.send_output("motion_res", pa.array([json.dumps(reply)]))


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        sys.exit(0)
