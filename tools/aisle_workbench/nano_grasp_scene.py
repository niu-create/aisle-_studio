"""Resolve a pinned Studio task and its collision boxes in the Nano base frame."""

from dataclasses import dataclass
import hashlib
import json
import math
from pathlib import Path
from xml.etree import ElementTree as ET

import numpy as np

FLOOR_Z = -0.0343
COLORS = {
    "blue": [0.10, 0.26, 0.94],
    "red": [0.94, 0.10, 0.08],
    "green": [0.1, 0.86, 0.12],
    "wood": [0.67, 0.53, 0.37],
    "oak": [0.59, 0.42, 0.29],
    "neutral": [0.58, 0.60, 0.62],
}


def vector(value, size):
    numbers = np.asarray(value, dtype=float)
    if numbers.shape != (size,) or not np.all(np.isfinite(numbers)):
        raise ValueError("场景包含无效的坐标或尺寸")
    return numbers


def rotate(v, yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    x, y, z = v
    return np.array([c * x - s * y, s * x + c * y, z])


def attr(nums):
    return " ".join(map(str, nums))


def single(items, what):
    matches = list(items)
    if len(matches) != 1:
        raise ValueError(f"{what}需要唯一，匹配到 {len(matches)} 项")
    return matches[0]


@dataclass
class Box:
    name: str
    center: np.ndarray
    size: np.ndarray
    yaw: float
    color: list
    friction: float

    def add(self, world):
        ET.SubElement(
            world,
            "geom",
            name=self.name,
            type="box",
            pos=attr(self.center),
            size=attr(self.size / 2),
            euler=attr([0, 0, self.yaw]),
            rgba=attr([*self.color, 1]),
            friction=attr([self.friction, 0.005, 0.0001]),
        )


class GraspScene:
    def __init__(self, path):
        self.path = Path(path)
        self.raw = self.path.read_bytes()
        self.digest = hashlib.sha256(self.raw).hexdigest()
        doc = json.loads(self.raw)
        if doc.get("robot") != "Nano":
            raise ValueError("请绑定 Nano 的方块抓取任务")
        scene = doc["scene"]
        self.revision = {k: scene[k] for k in ("name", "id", "revision")}
        instances = scene["instances"]
        assets = {(a["id"], a["revision"]): a for a in doc["assets"]}
        self.video = bool(doc.get("record_video", True))
        self.fps = int(doc.get("video_fps", 20))
        self.table_id = self.surface_name = self.place = None
        self.lift_only = False
        if not 1 <= self.fps <= 60:
            raise ValueError("视频帧率应为 1–60")
        if doc["schema"] == "aisle-studio-nano-pickup-v1":
            self.pick_id = doc["pickup"]
            self.table_id = doc["placement"]["instance"]
            self.surface_name = doc["placement"]["surface"]
        elif doc["schema"] == "aisle-studio-task-v2":
            pick = single(doc["target_objects"], "目标方块")
            self.lift_only = doc["target_surfaces"] == []
            pins = doc.get("parameters") or {}

            def find(name, key):
                return single(
                    (
                        i["id"]
                        for i in instances
                        if i["name"] == name
                        and (not pins.get(key) or pins[key] == i["id"])
                    ),
                    name,
                )

            self.pick_id = find(pick, "pickup_instance")
            if not self.lift_only:
                surface = single(doc["target_surfaces"], "目标桌面")
                table, self.surface_name = surface.rsplit(" / ", 1)
                self.table_id = find(table, "placement_instance")
        else:
            raise ValueError("不支持此任务类型")
        if self.pick_id == self.table_id:
            raise ValueError("请分别选择可抓方块和固定桌面")
        single((i for i in instances if i["id"] == self.pick_id), "目标方块")
        if not self.lift_only:
            single((i for i in instances if i["id"] == self.table_id), "放置面物体")
        self.offset = vector(doc.get("placement_offset_m") or [0, 0], 2)
        reg = scene.get("registration") or {}
        x, y, angle = vector(reg.get("robot_xy_yaw", [0, 0, 0]), 3)
        heading = math.radians(angle)
        self.fixed = []
        self.labels = {"floor": "地面"}
        for instance in instances:
            pin = instance["asset"]
            asset = assets[(pin["id"], pin["revision"])]
            physics, geom = asset["physics"], asset["geometry"]
            position = rotate(
                vector(instance["position_m"], 3) - [x, y, -FLOOR_Z], -heading
            )
            yaw = math.radians(float(instance["yaw_deg"])) - heading

            def position_of(local):
                return position + rotate(vector(local, 3), yaw)

            color = COLORS.get(physics["appearance"]["value"], COLORS["neutral"])
            srgb = (asset.get("photo_fit") or {}).get("srgb")
            if srgb is not None:
                color = (np.clip(vector(srgb, 3), 0, 255) / 255).tolist()
            friction = float(physics["friction"]["value"])
            if not np.isfinite(friction) or friction < 0:
                raise ValueError("无效的摩擦系数")
            boxes = geom["colliders"]
            if not boxes:
                raise ValueError(f"缺少碰撞几何体：{instance['name']}")
            if instance["id"] == self.pick_id:
                b = single(boxes, "方块碰撞体")
                size = vector(b["size_m"], 3)
                if (
                    not physics["movable"]["value"]
                    or not physics["graspable"]["value"]
                    or physics.get("shape") != "box"
                    or min(size) <= 0
                    or (not self.lift_only and not np.allclose(size, size[0]))
                ):
                    raise ValueError("当前只支持一个可移动、可抓取的正方体")
                self.size = size
                self.pick, self.edge = position_of(b["center_m"]), float(size[2])
                self.mass = float(physics["mass_kg"]["value"])
                if not np.isfinite(self.mass) or self.mass <= 0:
                    raise ValueError("请设置正的方块质量")
                self.cube_yaw, self.color, self.friction = yaw, color, friction
                continue
            if physics["movable"]["value"]:
                raise ValueError(f"当前不支持额外的活动物体：{instance['name']}")
            surf = None
            if instance["id"] == self.table_id:
                surf = single(
                    (s for s in geom["surfaces"] if s["name"] == self.surface_name),
                    "放置面",
                )
                self.surface = position_of(surf["center_m"])
                self.surface_half = vector(surf["size_m"], 2) / 2
                self.table_yaw = yaw
            for b in boxes:
                center, size = vector(b["center_m"], 3), vector(b["size_m"], 3)
                if min(size) <= 0:
                    raise ValueError("碰撞几何体尺寸必须为正")
                name = f"obstacle_{len(self.fixed)}"
                if surf is not None:
                    sc = vector(surf["center_m"], 3)
                    if abs(center[2] + size[2] / 2 - sc[2]) < 1e-6 and np.all(
                        abs(center[:2] - sc[:2]) + self.surface_half
                        <= size[:2] / 2 + 1e-6
                    ):
                        name = "table"
                self.labels[name] = f"{instance['name']} / {b['name']}"
                self.fixed.append(
                    Box(name, position_of(center), size, yaw, color, friction)
                )
        if self.lift_only:
            if np.any(self.offset):
                raise ValueError("夹起保持任务请清空放置偏移")
            return
        single((b for b in self.fixed if b.name == "table"), "桌面碰撞体")
        footprint = (
            self.edge
            / 2
            * (
                abs(math.cos(self.cube_yaw - self.table_yaw))
                + abs(math.sin(self.cube_yaw - self.table_yaw))
            )
        )
        if np.any(abs(self.offset) + footprint > self.surface_half + 1e-8):
            raise ValueError("指定落点超出桌面，方块无法完整落在表面内")
        self.place = self.surface + rotate(
            [*self.offset, self.edge / 2], self.table_yaw
        )

    def binding(self):
        if self.lift_only:
            return dict(scene=self.revision, input_sha256=self.digest, frame="base_link",
                        task_mode="lift_hold", pickup_instance=self.pick_id,
                        box_center_m=self.pick.tolist(), box_size_m=self.size.tolist(),
                        box_yaw_rad=self.cube_yaw, floor_z_m=FLOOR_Z,
                        gravity_m_s2=[0, 0, -9.81])
        return dict(
            scene=self.revision,
            input_sha256=self.digest,
            frame="base_link",
            pickup_instance=self.pick_id,
            placement_instance=self.table_id,
            placement_surface=self.surface_name,
            goal_offset_xy_m=self.offset.tolist(),
            cube_center_m=self.pick.tolist(),
            goal_center_m=self.place.tolist(),
            table_top_z_m=float(self.surface[2]),
            cube_edge_m=self.edge,
            geometry="authored collision boxes",
            gravity_m_s2=[0, 0, -9.81],
        )
