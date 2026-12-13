"""Create an AISLE/Nexus box with the authored mass, pose and contact material."""

import math


def add_scene_box(scene, spec, settings):
    size = spec["size"]
    friction = spec.get(
        "friction",
        settings.get("floor_friction", 0.7) if spec["name"] == "floor" else 0.7,
    )
    mass = spec.get("mass_kg")
    density = mass / math.prod(size) if mass is not None else 500.0
    quat = spec.get("quat", [1.0, 0.0, 0.0, 0.0])
    mesh = spec.get("mesh")
    if mesh is None and not spec.get("restitution"):
        return scene.add_box(
            spec["name"],
            size,
            spec["position"],
            quat_wxyz=quat,
            fixed=spec["fixed"],
            friction=friction,
            density=density,
            color=spec["color"],
        )
    # The AISLE box helper has no restitution argument. Use its native Nexus primitives.
    from aisle.sim.nexus_backend import NexusEntity

    nx = scene.nexus3d
    w, x, y, z = quat
    pose = nx.Pose.from_parts(nx.Vec3(*spec["position"]), nx.Quat.from_xyzw(x, y, z, w))
    body = (
        (
            nx.RigidBodyBuilder.fixed()
            if spec["fixed"]
            else nx.RigidBodyBuilder.dynamic()
        )
        .pose(pose)
        .build()
    )
    if mesh is None:
        builder = nx.ColliderBuilder.cuboid(*(v / 2.0 for v in size))
    elif spec["fixed"]:
        faces = mesh.get("collision_triangles", mesh["triangles"])
        builder = nx.ColliderBuilder.trimesh(
            mesh["vertices"], faces or mesh["triangles"]
        )
        if not faces:
            builder = builder.collision_groups(nx.InteractionGroups.none())
    else:
        builder = nx.ColliderBuilder.convex_hull(mesh["vertices"])
    builder = builder.friction(friction).friction_combine_rule(
        scene.friction_combine_rule
    )
    builder = builder.mass(mass) if mass is not None else builder.density(density)
    collider = builder.restitution(spec.get("restitution", 0.0)).build()
    handle = scene.state.insert_rigid_body_in(0, body, collider, nx.RbdCoupling.NONE)
    if mesh is None:
        scene._register_box_visual(
            handle, collider, size, spec["color"], None, spec["name"]
        )
    else:
        groups = {}
        for tri, color in zip(mesh["triangles"], mesh["colors"], strict=True):
            groups.setdefault(tuple(color), []).append(tri)
        for rgb, faces in groups.items():
            # Compact each material batch so a small material never uploads the entire asset.
            vertex_ids = sorted({v for f in faces for v in f})
            remap = {v: i for i, v in enumerate(vertex_ids)}
            visual = (
                nx.ColliderBuilder.trimesh(
                    [mesh["vertices"][v] for v in vertex_ids],
                    [[remap[v] for v in f] for f in faces],
                )
                .build()
                .shared_shape()
            )
            rgba = [(v / 255.0) ** 2.2 for v in rgb] + [1.0]
            scene.engine.viewer.insert_sensor_shape(
                0, handle, visual, nx.Pose.IDENTITY, rgba
            )
    entity = NexusEntity(
        scene, len(scene.entities), spec["name"], [handle], spec["fixed"]
    )
    scene.entities.append(entity)
    return entity
