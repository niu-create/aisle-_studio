"""Realize scene-authored start regions against the frozen collider geometry."""

import hashlib
import math
import random
import struct

import numpy as np

from authored_scene import intersects, rotate_xy, vec


def sample_areas(scene, assets, selected, random_seed, occupied):
    if not isinstance(selected, list) or not all(isinstance(v, str) for v in selected):
        raise ValueError("Choose scene instances with a start area")
    if len(set(selected)) != len(selected):
        raise ValueError("A start area can only be enabled once per instance")
    items = {item["id"]: item for item in scene["instances"]}
    library = {(a["id"], a["revision"]): a for a in assets}

    def geometry(item):
        pin = item["asset"]
        return library[(pin["id"], pin["revision"])]["geometry"]

    def place(identifier):
        obj = items.get(identifier)
        if obj is None or not obj.get("start_area"):
            raise ValueError(f"Missing start area for {identifier}")
        if any((identifier, axis) in occupied for axis in range(3)):
            raise ValueError(f"Another feature sets the position of {obj['name']}")
        area = obj["start_area"]
        support = area["support"]
        center = np.zeros(3)
        surface_yaw = 0.0
        size = vec(scene["room_m"], 2)
        if support:
            parent_id = support["instance"]
            parent = items.get(parent_id)
            if parent is None:
                raise ValueError(f"Missing support instance for {obj['name']}")
            if parent_id in pending:
                return False
            geom = geometry(parent)
            surface = next(
                (s for s in geom["surfaces"] if s["name"] == support["surface"]), None
            )
            if surface is None:
                raise ValueError(f"Missing named support surface for {obj['name']}")
            local = vec(surface["center_m"], 3)
            size = vec(surface["size_m"], 2)

            def supports_surface(box):
                offset = local - vec(box["center_m"], 3)
                half = vec(box["size_m"], 3) / 2
                return abs(offset[2] - half[2]) < 1e-6 and np.all(
                    np.abs(offset[:2]) + size / 2 <= half[:2] + 1e-7
                )

            if not any(supports_surface(box) for box in geom["colliders"]):
                raise ValueError(
                    f"Named support surface for {obj['name']} lacks a physical collider top"
                )
            surface_yaw = math.radians(parent["yaw_deg"])
            center = vec(parent["position_m"], 3) + rotate_xy(local, surface_yaw)
        bounds = area.get("bounds_m")
        lo, hi = (
            (-size / 2, size / 2)
            if bounds is None
            else (vec(bounds[0], 2), vec(bounds[1], 2))
        )
        if (
            np.any(lo >= hi)
            or np.any(lo < -size / 2 - 1e-7)
            or np.any(hi > size / 2 + 1e-7)
        ):
            raise ValueError(
                f"Start area for {obj['name']} is outside the support or has invalid bounds"
            )
        yaw = math.radians(obj["yaw_deg"]) - surface_yaw
        c, s = abs(math.cos(yaw)), abs(math.sin(yaw))
        minimum, maximum = [], []
        for box in geometry(obj)["colliders"]:
            local = rotate_xy(vec(box["center_m"], 3), yaw)[:2]
            x, y, _ = vec(box["size_m"], 3) / 2
            half = np.array([c * x + s * y, s * x + c * y])
            minimum.append(local - half)
            maximum.append(local + half)
        if not minimum:
            raise ValueError(f"Measure the geometry of {obj['name']}")
        lo = lo - np.min(minimum, axis=0)
        hi = hi - np.max(maximum, axis=0)
        if np.any(hi < lo - 1e-7):
            raise ValueError(
                f"Object footprint exceeds the start area for {obj['name']}"
            )
        rng = random.Random(random_seed(identifier))
        xy = [rng.uniform(a, max(a, b)) for a, b in zip(lo, hi)]
        obj["position_m"] = (center + rotate_xy([*xy, 0], surface_yaw)).tolist()
        obj["support"] = support
        realized[identifier] = dict(
            name=obj["name"],
            support=support,
            local_xy_m=xy,
            position_m=obj["position_m"],
        )
        return True

    pending = set(selected)
    realized = {}
    while pending:
        count = len(pending)
        for identifier in sorted(pending):
            if place(identifier):
                pending.remove(identifier)
        if len(pending) == count:
            raise ValueError("Start-area supports form a cycle")
    return realized


def _boxes(position, yaw, colliders):
    """Use the same yawed boxes as authored_scene.intersects, in room coordinates."""
    quat = [math.cos(yaw / 2), 0, 0, math.sin(yaw / 2)]
    return [
        dict(
            position=position + rotate_xy(box["center_m"], yaw),
            yaw=yaw,
            size=vec(box["size_m"], 3),
            quat=quat,
        )
        for box in colliders
    ]


def _contains(center, size, yaw, boxes):
    for box in boxes:
        xy = rotate_xy(box["position"] - center, -yaw)[:2]
        angle = box["yaw"] - yaw
        c, s = abs(math.cos(angle)), abs(math.sin(angle))
        x, y = box["size"][:2]
        if np.any(abs(xy) * 2 + [c * x + s * y, s * x + c * y] > size + 2e-7):
            return False
    return True


def _support(i, items, assets, bodies, fixed, room):
    """Recover the original support even when an import only saved the height."""
    boxes = bodies[i]
    bottom = min(b["position"][2] - b["size"][2] / 2 for b in boxes)
    link = items[i].get("support")
    if link:
        parent = link["instance"]
        fixed.add(parent)
        surfaces = assets[parent]["geometry"]["surfaces"]
        surface = next((s for s in surfaces if s["name"] == link["surface"]), None)
        if not surface:
            return None
        yaw = math.radians(items[parent]["yaw_deg"])
        center = vec(items[parent]["position_m"], 3) + rotate_xy(
            surface["center_m"], yaw
        )
        size = vec(surface["size_m"], 2)
        if abs(center[2] - bottom) > 1e-7:
            return None
    elif abs(bottom) <= 1e-7:
        return room
    for parent in [link["instance"]] if link else sorted(items):
        if parent == i:
            continue
        for b in bodies[parent]:
            top = b["position"][2] + b["size"][2] / 2
            frame = (b["position"], b["size"][:2], b["yaw"])
            if abs(top - bottom) > 1e-7 or not _contains(*frame, boxes):
                continue
            fixed.add(parent)
            if not link:
                return frame
            # A named area can be smaller than the collider, never larger.
            if _contains(*frame, [dict(position=center, size=size, yaw=yaw)]):
                return center, size, yaw
    return None


def vary_objects(task, flags, seed, occupied, selected, values):
    """Apply bounded offsets last, preserving authored bindings and physical supports."""
    scene = task["scene"]
    items = {i["id"]: i for i in scene["instances"]}
    library = {(a["id"], a["revision"]): a for a in task["assets"]}
    assets = {
        i: library[obj["asset"]["id"], obj["asset"]["revision"]]
        for i, obj in items.items()
    }
    room = (np.zeros(3), vec(scene["room_m"], 2), 0)
    bodies = {
        i: _boxes(
            vec(obj["position_m"], 3),
            math.radians(obj["yaw_deg"]),
            assets[i]["geometry"]["colliders"],
        )
        for i, obj in items.items()
    }
    x, y, heading = scene.get("registration", {}).get("robot_xy_yaw", [0, 0, 0])
    height = 1.55 if task.get("robot") == "G1" else 0.40
    robot = _boxes(
        np.array([x, y, 0]),
        math.radians(heading),
        [dict(center_m=[0, 0, height / 2], size_m=[0.58, 0.62, height])],
    )[0]

    # Find all supports before moving anything, including stacked objects.
    fixed = set(selected) | set(task.get("target_surfaces", []))
    fixed.add((task.get("placement") or {}).get("instance"))
    supports = {i: _support(i, items, assets, bodies, fixed, room) for i in items}

    for i in sorted(supports):
        obj, asset = items[i], assets[i]
        physics = asset["physics"]
        if (
            i in fixed
            or obj["name"] in fixed
            or supports[i] is None
            or not all(
                physics.get(k, {}).get("value") for k in ("movable", "graspable")
            )
        ):
            continue
        move = flags.get("position") and not any(
            (i, axis) in occupied for axis in range(3)
        )
        turn = flags.get("yaw") and (i, "yaw") not in occupied
        if not (move or turn):
            continue
        others = [robot] + [b for j, group in bodies.items() if j != i for b in group]
        applied = False
        for attempt in range(32):
            # Same per-instance stream as the native batch sampler.
            key = f"object-variation:{seed}:{i}:{attempt}".encode()
            u, v, w = struct.unpack(">III", hashlib.sha256(key).digest()[:12])
            pos = obj["position_m"].copy()
            if move:
                r, theta = 0.05 * math.sqrt(u / 2**32), math.tau * v / 2**32
                pos[0] = round(pos[0] + r * math.cos(theta), 12)
                pos[1] = round(pos[1] + r * math.sin(theta), 12)
            yaw = obj["yaw_deg"] + (30 * w / 2**32 - 15 if turn else 0)
            boxes = _boxes(
                vec(pos, 3), math.radians(yaw), asset["geometry"]["colliders"]
            )
            if not _contains(*room, boxes) or not _contains(*supports[i], boxes):
                continue
            if any(intersects(a, b) for a in boxes for b in others):
                continue
            obj.update(position_m=pos, yaw_deg=yaw)
            bodies[i] = boxes
            applied = True
            break

        def record(label, value, unit, **binding):
            name = f"{obj['name']} {label}"
            while name in values:
                name += f" ({i})"
            values[name] = dict(
                value=value,
                type="number",
                unit=unit,
                source="object_variation",
                applied=applied,
                binding=dict(instance=i, **binding),
            )

        if move:
            for axis, value in zip("xy", obj["position_m"]):
                record(axis.upper(), value, "m", kind="position", axis=axis)
        if turn:
            record("朝向", obj["yaw_deg"], "deg", kind="yaw")
