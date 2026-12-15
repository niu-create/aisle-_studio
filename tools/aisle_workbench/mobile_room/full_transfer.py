"""Run the fixed Nano right-arm workcell. All coordinates are in base_link, metres."""

import argparse
import os
import contextlib
import hashlib
import zipfile
import cv2
import json
from pathlib import Path
import xml.etree.ElementTree as ET

import mujoco as mj
import numpy as np
from scipy.optimize import least_squares

NAMES = [
    "right_j1_yaw",
    "right_j2_pitch",
    "right_j3_pitch",
    "right_j4_pitch",
    "right_j5_roll",
    "right_j6_gripper",
]
PICK = np.array([0.30, -0.34, 0.25])
PLACE = np.array([0.25, -0.35, 0.25])
EDGE = 0.04
STEP = 0.002


def vector(v):
    return " ".join(str(float(x)) for x in v)


def joint_names(arm):
    if arm not in ("left", "right"):
        raise ValueError("Expected left or right arm")
    return [name.replace("right_", arm + "_") for name in NAMES]


def tcp_offset(arm):
    return [0.00971944, 0.00235211 if arm == "left" else -0.00235211, -0.108]


def add_replay_meshes(folder, base, assets, mesh_data):
    """Use Studio's Nano visuals only on the replay model, never in the solver."""
    robot = ET.parse(folder / "adora_nano.urdf")
    colors = {m.get("name"): m.find("color").get("rgba") for m in robot.findall("material")}
    bodies = {b.get("name"): b for b in base.iter("body")}
    # Three fixed cover/display links share the base frame in the Nano URDF.
    for link in ("base_cover", "screen_frame", "screen_surface"):
        bodies[link] = base
    for link in robot.findall("link"):
        visual = link.find("visual")
        if visual is None:
            continue
        name = link.get("name")
        body = bodies[name]
        source = folder / visual.find("geometry/mesh").get("filename")
        key = "visual_" + name
        color = colors[visual.find("material").get("name")]
        origin = visual.find("origin")
        # MuJoCo accepts at most 200k triangles in a binary STL. Keep every
        # triangle, with multiple geometries in the same local link frame.
        stl = source.read_bytes()
        count = int.from_bytes(stl[80:84], "little")
        if not count or len(stl) != 84 + count*50:
            raise ValueError(f"Invalid Nano mesh: {source.name}")
        for first in range(0, count, 190000):
            part = f"{key}_{first}"
            file = part+".stl"
            n = min(190000, count-first)
            mesh_data[file] = stl[:80] + n.to_bytes(4, "little") + stl[84+first*50:84+(first+n)*50]
            ET.SubElement(assets, "mesh", name=part, file=file, inertia="shell")
            ET.SubElement(body, "geom", name=part, type="mesh", mesh=part, rgba=color,
                          pos=origin.get("xyz"), euler=origin.get("rpy"),
                          contype="0", conaffinity="0", density="0")
    for g in base.iter("geom"):
        if not g.get("name", "").startswith("visual_"):
            g.set("rgba", "0 0 0 0")


def recipe(folder, scene=None, arm="right", *, replay_visuals=False, configure_world=None, dual=False):
    pick, place, edge = (
        (scene.pick, scene.place, scene.edge) if scene else (PICK, PLACE, EDGE)
    )
    urdf = folder / "adora_nano.urdf"
    limits = {j.get("name"): j.find("limit") for j in ET.parse(urdf).findall("joint")}
    xml = ET.parse(folder / "adora_nano_floating.xml").getroot()
    chassis = xml.find(".//geom[@mesh='base_link_c1']")
    if chassis is not None:
        chassis.attrib.pop("mesh")
        chassis.attrib.pop("quat", None)
        chassis.attrib.update(type="box", name="measured_chassis", pos="0 0 .1055", size=".19 .19 .1055")

    ET.SubElement(
        xml,
        "option",
        timestep=str(STEP),
        gravity="0 0 -9.81",
        integrator="implicitfast",
    )
    base = xml.find(".//body[@name='base_link']")
    base.remove(base.find("freejoint"))
    # Keep all Nano bodies/collision meshes. Weld inactive arm, head and wheels at their parked angles.
    from scipy.spatial.transform import Rotation
    parked_left = dict(zip(joint_names("left"), [1.28, 1.84, 0, 1.38, 0, -.25]))
    for name in ("left_j3_pitch","left_j5_roll"):
        parked_left[name] = (float(limits[name].get("lower")) + float(limits[name].get("upper"))) / 2
    for body in base.iter("body"):
        joint = body.find("joint")
        if joint is None or joint.get("name").startswith(("right_", "left_") if dual else "right_"):
            continue
        angle = parked_left.get(joint.get("name"), 0.)
        rot = Rotation.from_quat(np.roll(np.fromstring(body.get("quat","1 0 0 0"),sep=" "),-1))
        local = Rotation.from_rotvec(np.fromstring(joint.get("axis","0 0 1"),sep=" ")*angle)
        pivot = np.fromstring(joint.get("pos","0 0 0"),sep=" ")
        position = np.fromstring(body.get("pos","0 0 0"),sep=" ") + rot.apply(pivot-local.apply(pivot))
        body.set("pos", vector(position))
        body.set("quat", vector(np.roll((rot * local).as_quat(),1)))
        body.remove(joint)
    used = {g.get("mesh") for g in base.iter("geom")}
    mesh_data = {}
    assets = xml.find("asset")
    for mesh in list(assets):
        if mesh.get("name") not in used:
            assets.remove(mesh)
        else:
            path = folder / mesh.get("file")
            mesh_data[path.name] = path.read_bytes()
            mesh.set("file", path.name)
    # The fixed shoulder is fused to the world. Exclude its mating surface at J1 as for other parent-child hinges.
    ET.SubElement(
        ET.SubElement(xml, "contact"),
        "exclude",
        body1=f"{arm}_shoulder",
        body2=f"{arm}_upper_arm",
    )
    if dual:
        ET.SubElement(xml.find("contact"), "exclude", body1="left_shoulder", body2="left_upper_arm")
        left = base.find(".//body[@name='left_wrist_housing']")
        ET.SubElement(left, "site", name="left_tcp", pos=vector(tcp_offset("left")), size=".001", rgba="0 0 0 0")
        ET.SubElement(left, "camera", name="left_wrist_top", pos=vector(np.array(tcp_offset("left")) + [0,0,.063]),
                      quat="1 0 0 0", fovy="67")
    motors = ET.SubElement(xml, "actuator")
    for joint in base.iter("joint"):
        name = joint.get("name")
        limit = limits[name]
        # The physically parked left elbow and roll have narrow mechanical stops.
        # Resolve their contact at the 2 ms physics step without widening the limits.
        if name.startswith("left_") and float(limit.get("upper")) - float(limit.get("lower")) < 0.01:
            joint.set("solreflimit", ".006 1")
        joint.set("range", limit.get("lower") + " " + limit.get("upper"))
        ET.SubElement(
            motors,
            "position",
            joint=name,
            name=name,
            kp="35" if not name.endswith("_j6_gripper") else "12",
            kv="0.5",
            ctrllimited="true",
            ctrlrange=joint.get("range"),
            forcelimited="true",
            forcerange=f"-{limit.get('effort')} {limit.get('effort')}",
        )
    housing = base.find(f".//body[@name='{arm}_wrist_housing']")
    ET.SubElement(
        housing,
        "site",
        name="tcp",
        pos=vector(tcp_offset(arm)),
        size=".001",
        rgba="0 0 0 0",
    )
    offset = np.array(tcp_offset(arm)) + [0, 0, 0.063]
    ET.SubElement(housing, "camera", name="wrist_top", pos=vector(offset), quat="1 0 0 0", fovy="67")
    world = xml.find("worldbody")
    ET.SubElement(
        world,
        "geom",
        type="plane",
        name="floor",
        size="1 1 .01",
        pos="0 0 -.0343" if scene else "0 0 -.035",
        rgba=".22 .25 .28 1",
    )
    if scene:
        for box in scene.fixed:
            box.add(world)
    else:
        ET.SubElement(
            world,
            "geom",
            type="box",
            name="table",
            size=".081 .085 .008",
            pos=vector([0.275, -0.35, pick[2] - edge / 2 - 0.008]),
            rgba=".67 .53 .37 1",
        )
    if place is not None:
        ET.SubElement(world, "site", type="box", name="drop_zone",
                      pos=vector(place - [0, 0, edge / 2 - 0.0001]),
                      size=".026 .026 .0001", rgba=".22 .6 .42 .75")
    cube = ET.SubElement(world, "body", name="cube", pos=vector(pick))
    if scene:
        cube.set("euler", vector([0, 0, scene.cube_yaw]))
    ET.SubElement(cube, "freejoint", name="cube_free")
    ET.SubElement(
        cube,
        "geom",
        type="box",
        name="cube",
        size=vector(scene.size / 2 if scene else [edge / 2] * 3),
        mass=str(scene.mass) if scene else ".045",
        friction=vector([scene.friction if scene else 1.0, 0.005, 0.0001]),
        rgba=vector([*scene.color, 1]) if scene else ".90 .04 .02 1",
    )
    ET.SubElement(world, "light", pos=".3 -.6 1.2", dir="0 .15 -1", directional="true")
    if configure_world is not None:
        configure_world(world, base)
    if replay_visuals:
        add_replay_meshes(folder, base, assets, mesh_data)
    model = mj.MjModel.from_xml_string(ET.tostring(xml, encoding="unicode"), assets=mesh_data)
    # Keep a 2 mm near plane when adding the surrounding room expands the scene bounds.
    model.vis.map.znear = 0.002 / model.stat.extent
    model.vis.map.zfar = 12.0 / model.stat.extent
    return model, limits


def plan(m, pickup=PICK, placement=PLACE, arm="right"):
    d = mj.MjData(m)
    tcp = m.site("tcp").id
    seed = np.array([0.52, 1.45, -1.0, 1.1, 0.0])
    if placement is None and pickup[2] < 0.08:
        # Descending from the shoulder uses the opposite elbow branch to a tabletop reach.
        seed = np.clip([0.0, -0.5, 1.5, 0.4, 0.0], *m.jnt_range[:5].T)

    def solve(goal, stage):
        nonlocal seed

        def error(q):
            d.qpos[:5] = q
            mj.mj_kinematics(m, d)
            return np.r_[
                d.site_xpos[tcp] - goal,
                0.25 * (d.site_xmat[tcp].reshape(3, 3)[:, 2] - [0, 0, 1]),
                0.01 * q[4],
            ]

        bounds = m.jnt_range[:5].T.copy()
        if arm == "left":
            for axis in (2, 4):
                mid = bounds[:, axis].mean()
                bounds[:, axis] = [mid - 1e-10, mid + 1e-10]
        sol = least_squares(error, np.clip(seed, *bounds), bounds=bounds)
        if np.linalg.norm(error(sol.x)[:3]) > 0.001:
            raise ValueError(
                f"{stage}：{arm} arm 无法从当前预抓姿态到达目标 / unreachable TCP {goal.round(4).tolist()} m"
            )
        seed = sol.x
        return sol.x.copy()

    lift = np.array([0, 0, 0.045])
    opened, closed = -0.25, 0.77
    def left_grasp_and_hover(grasp_goal):
        nonlocal seed
        # A nearly fixed elbow cannot follow the straight vertical right-arm path.
        # Find the grasp first, then raise the shoulder while compensating wrist pitch.
        for shoulder in (0.6, -1.4, 1.4, -0.4):
            seed = m.jnt_range[:5].mean(axis=1)
            seed[1] = shoulder
            try:
                grasp = solve(grasp_goal, "下降抓取")
                break
            except ValueError:
                continue
        else:
            raise ValueError("左臂当前限位内未找到目标抓取位姿")
        candidates = []
        for offset in np.linspace(-0.65, 0.65, 131):
            q = grasp.copy()
            q[1] += offset
            q[3] -= offset
            if np.any(q < m.jnt_range[:5, 0]) or np.any(q > m.jnt_range[:5, 1]):
                continue
            d.qpos[:5] = q
            mj.mj_kinematics(m, d)
            delta = d.site("tcp").xpos - grasp_goal
            if delta[2] >= 0.045:
                candidates.append((np.linalg.norm(delta), q))
        if not candidates:
            raise ValueError("左臂在此抓取点没有足够的抬升行程")
        return grasp, min(candidates, key=lambda item: item[0])[1]

    if placement is None:
        grasp_goal = pickup + [0, 0, 0.034 - m.geom("cube").size[2]]
        if arm == "left":
            grasp, pre = left_grasp_and_hover(grasp_goal)
            carry = pre
        else:
            pre = solve(pickup + [0, 0, 0.065], "接近物块")
            grasp = solve(grasp_goal, "下降抓取")
            carry = solve(pickup + [0, 0, 0.065], "提起物块")
        return [
            ("approach", np.r_[pre, opened], 0.5),
            ("descend", np.r_[grasp, opened], 0.9),
            ("close", np.r_[grasp, closed], 1.0),
            ("lift", np.r_[carry, closed], 0.9),
            ("hold", np.r_[carry, closed], 1.0),
        ]
    if arm == "left":
        pinch_offset = np.array([0, 0, 0.034 - m.geom("cube").size[2]])
        pick, pre = left_grasp_and_hover(pickup + pinch_offset)
        place, over = left_grasp_and_hover(placement + pinch_offset)
        carry = pre
    else:
        pre, pick, carry, over, place = [
            solve(position, stage)
            for position, stage in [
                (pickup + lift, "接近方块"),
                (pickup + [0, 0, 0.014], "下降抓取"),
                (pickup + lift, "提起方块"),
                (placement + lift, "搬运至落点上方"),
                (placement + [0, 0, 0.014], "下降放置"),
            ]
        ]
    return [
        (k, np.r_[q, j], t)
        for k, q, j, t in [
            ("approach", pre, opened, 0.5),
            ("descend", pick, opened, 0.9),
            ("close", pick, closed, 1.0),
            ("lift", carry, closed, 0.9),
            ("transfer", over, closed, 1.0),
            ("lower", place, closed, 0.9),
            ("release", place, opened, 1.0),
            ("retreat", over, opened, 0.9),
            ("settle", over, opened, 0.5),
        ]
    ]


def folded_start(m, arm):
    # The left elbow and roll remain at their calibrated stops.
    if arm == "left":
        return np.array([1.28, 1.84, m.jnt_range[2].mean(), 1.38, m.jnt_range[4].mean(), -0.25])
    # Right bus 751, 2026-12-12 10:56:06 +08:00. Three stationary reads.
    # Studio D2 binding uses the live EEPROM midpoint as URDF joint zero.
    ticks = np.array([2040, 968, 3120, 2652, 2092, 1751])
    midpoints = np.array([2009.5, 2012, 2012, 1985.5, 2047, 1562])
    return (ticks - midpoints) * (2 * np.pi / 4095)


def run(folder, out, video=True, scene=None, arm="right", *, planner=None, package=True):
    pickup, placement = (scene.pick, scene.place) if scene else (PICK, PLACE)
    fps = scene.fps if scene else 20
    out.mkdir(parents=True, exist_ok=True)
    if any(out.glob("result.json")) or (out / "handoff.zip").exists():
        raise ValueError("Choose a fresh run directory")
    camera_dir = out / "camera"
    if video:
        camera_dir.mkdir(exist_ok=True)
    m, limits = recipe(folder) if scene is None and arm == "right" else recipe(folder, scene, arm)
    d = mj.MjData(m)
    phases = (planner or plan)(m, pickup, placement, arm)
    parked = phases[0][1].copy()
    start_pose = "offset_open_start"
    wrist_frames = []
    depth_frames = []
    raw_rgbd = video and os.environ.get("AISLE_CAPTURE_RAW_RGBD") == "1"
    rgb_frames = []
    d.qpos[:6] = parked
    d.ctrl[:] = d.qpos[:6]
    mj.mj_forward(m, d)
    cube = m.geom("cube").id
    lift_only = placement is None
    table = None if lift_only else m.geom("table").id
    support_geoms = ({m.geom("floor").id} | {m.geom(box.name).id for box in scene.fixed}
                     if lift_only else set())
    support_height = pickup[2] - m.geom_size[cube, 2]
    fingers = {m.body(f"{arm}_finger_" + s).id for s in "ab"}
    rows = []
    prev = phases[0][1]
    index = 0
    speeds = np.array([float(limits[n].get("velocity")) for n in joint_names(arm)])
    last_command = prev.copy()
    max_lift_streak = lift_streak = bad_contacts = 0
    final_hold_steps = 0
    contacts = {}
    limits_ok = True
    camera = mj.MjvCamera()
    camera.lookat[:] = (pickup + placement) / 2 if arm == "left" and placement is not None else [0.23, -0.30, 0.27]
    if lift_only:
        camera.lookat[:] = pickup + [0, 0, 0.06]
    grasp_view = camera.lookat.copy()
    parked_view = (d.xanchor[1] + d.site("tcp").xpos) / 2
    camera.azimuth = 130
    camera.elevation = -20
    camera.distance = 0.62
    frame_count = 0
    with contextlib.ExitStack() as stack:
        if video:
            renderer = stack.enter_context(mj.Renderer(m, height=320, width=480))
            movie = cv2.VideoWriter(
                str(out / "simulation.mp4"),
                cv2.VideoWriter_fourcc(*"mp4v"),
                fps,
                (480, 320),
            )
            stack.callback(movie.release)
            if not movie.isOpened():
                raise RuntimeError("Could not create the simulation video")
        for phase, target, duration in phases:
            n = round(duration / STEP)
            for i in range(1, n + 1):
                u = i / n
                u = u * u * (3 - 2 * u)
                d.ctrl[:] = prev + (target - prev) * u
                if (
                    np.any(np.abs(d.ctrl - last_command) > speeds * STEP + 1e-8)
                    or np.any(d.ctrl < m.jnt_range[:6, 0])
                    or np.any(d.ctrl > m.jnt_range[:6, 1])
                ):
                    raise ValueError(
                        f"Joint target outside calibrated envelope during {phase}"
                    )
                last_command = d.ctrl.copy()
                mj.mj_step(m, d)
                limits_ok &= bool(
                    np.all(d.qpos[:6] >= m.jnt_range[:6, 0] - 0.002)
                    and np.all(d.qpos[:6] <= m.jnt_range[:6, 1] + 0.002)
                )
                contact_bodies = set()
                supports = set()
                for c in d.contact:
                    if c.dist > 0:
                        continue
                    unexpected = cube not in c.geom
                    if cube in c.geom:
                        other = int(c.geom[0] if c.geom[1] == cube else c.geom[1])
                        other_body = int(m.geom_bodyid[other])
                        contact_bodies.add(other_body)
                        supports.add(other)
                        if scene:
                            # A cube initially on the floor may contact it through pickup.
                            floor_start = (
                                m.geom(other).name == "floor"
                                and abs(pickup[2] - scene.edge / 2 + 0.0343) < 0.001
                                and phase in ("start", "align", "approach", "descend", "close", "lift")
                            )
                            unexpected = (
                                other_body not in fingers
                                and other != table
                                and not floor_start
                            )
                            if (lift_only and phase in ("start", "align", "approach", "descend", "close", "lift")
                                    and other in support_geoms and abs(c.pos[2] - support_height) < 0.002
                                    and abs(c.frame[2]) > 0.98):
                                unexpected = False
                    if unexpected:
                        bad_contacts += 1
                        if scene:
                            pair = []
                            for g in c.geom:
                                geom = m.geom(int(g))
                                pair.append(
                                    scene.labels.get(
                                        geom.name,
                                        geom.name or m.body(int(m.geom_bodyid[g])).name,
                                    )
                                )
                            key = f"{phase} · {pair[0]} / {pair[1]}"
                            contacts[key] = contacts.get(key, 0) + 1
                is_held = (
                    phase in ("lift", "transfer", "hold")
                    and fingers.issubset(contact_bodies)
                    and not (
                        supports - {g for g in supports if m.geom_bodyid[g] in fingers}
                    )
                    and d.geom_xpos[cube, 2] > pickup[2] + 0.025
                )
                if lift_only:
                    extent_z = abs(d.geom_xmat[cube].reshape(3, 3)[2]) @ m.geom_size[cube]
                    is_held = is_held and d.geom_xpos[cube, 2] - extent_z > support_height + 0.025
                    final_hold_steps = final_hold_steps + 1 if phase == "hold" and is_held else 0
                lift_streak = lift_streak + 1 if is_held else 0
                max_lift_streak = max(max_lift_streak, lift_streak)
                if video and index == round(frame_count / (fps * STEP)):
                    renderer.update_scene(d, camera="wrist_top")
                    rgb = renderer.render()
                    if raw_rgbd:
                        rgb_frames.append(rgb.copy())
                    frame = cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR)
                    renderer.enable_depth_rendering()
                    depth = renderer.render().copy()
                    renderer.disable_depth_rendering()
                    depth_frames.append(np.where(np.isfinite(depth) & (depth > 0) & (depth < 6.5), depth * 1000, 0).round().astype(np.uint16))
                    renderer.enable_segmentation_rendering()
                    seg = renderer.render()
                    mask = (seg[:,:,0] == cube) & (seg[:,:,1] == int(mj.mjtObj.mjOBJ_GEOM))
                    yy, xx = np.nonzero(mask)
                    renderer.disable_segmentation_rendering()
                    cam_id = m.camera("wrist_top").id
                    z_axis = d.cam_xmat[cam_id].reshape(3,3)[:,2]
                    wrist_frames.append(dict(frame=frame_count, t=round(d.time,4), phase=phase,
                        pixels=len(xx), centroid_uv=[float(xx.mean()),float(yy.mean())] if len(xx) else None,
                        object_depth_mm=float(np.median(depth[mask])*1000) if len(xx) else None,
                        camera_base_xyz_m=d.cam_xpos[cam_id].tolist(),camera_to_base_rotation=d.cam_xmat[cam_id].reshape(3,3).tolist(),
                        down_angle_deg=float(np.degrees(np.arccos(np.clip(z_axis[2],-1,1))))))
                    if frame_count == 0:
                        (out / "first.png").write_bytes(cv2.imencode(".png", frame)[1].tobytes())
                    movie.write(frame)
                    frame_count += 1
                if index % 10 == 0:
                    rows.append(
                        dict(
                            t=round(d.time, 4),
                            phase=phase,
                            q=d.qpos[:6].copy().tolist(),
                            action=d.ctrl.copy().tolist(),
                            tcp_m=d.site("tcp").xpos.copy().tolist(),
                            cube_m=d.geom_xpos[cube].copy().tolist(),
                            finger_contacts=len(fingers & contact_bodies),
                            table_contact=bool(supports & support_geoms) if lift_only else table in supports,
                            cube_quat_wxyz=d.xquat[m.geom_bodyid[cube]].copy().tolist(),
                        )
                    )
                index += 1
            prev = target
    if video:
        if raw_rgbd:
            np.save(out/"wrist_rgb.npy", np.stack(rgb_frames), allow_pickle=False)
            np.save(out/"wrist_depth_mm.npy", np.stack(depth_frames), allow_pickle=False)
        else:
            np.savez_compressed(out/"depth_mm.npz", depth_mm=np.stack(depth_frames))
        (out/"frames.json").write_text(json.dumps(wrist_frames),encoding="utf8")
    tail = rows[-20:]
    held = [
        r
        for r in rows
        if r["phase"] in ("lift", "transfer", "hold")
        and r["finger_contacts"] == 2
        and not r["table_contact"]
        and r["cube_m"][2] > pickup[2] + 0.025
    ]
    final = np.array(tail[-1]["cube_m"])
    checks = dict(
        lifted_with_both_fingers=max_lift_streak >= 50,
        within_joint_limits=limits_ok,
        collision_free=bad_contacts == 0,
    )
    if lift_only:
        checks["held_until_end"] = final_hold_steps >= round(1.0 / STEP)
    else:
        checks.update(detached_on_table=all(
            r["table_contact"] and r["finger_contacts"] == 0 for r in tail
        ),
        in_goal=float(np.linalg.norm(final - placement)) < 0.012,
        settled=float(np.linalg.norm(np.ptp([r["cube_m"] for r in tail], axis=0)))
        < 0.003,
        )
    result = dict(
        arm=arm, kind=f"nano-{arm}-scene-transfer" if scene else "nano-right-fixed-transfer",
        robot="Nano",
        engine="MuJoCo",
        frame="base_link",
        steps=index,
        video_trace=video,
        video_frames=frame_count,
        video_fps=fps,
        frames=len(rows),
        max_continuous_hold_s=max_lift_streak * STEP,
        start_pose=start_pose, initial_q_rad=parked.tolist(),
        unexpected_contacts=bad_contacts,
        checks=checks,
        task_success=all(checks.values()),
        final_cube_m=final.tolist(),
        airborne_contact_samples=len(held),
    )
    if lift_only:
        result.update(task_mode="lift_hold", final_hold_s=final_hold_steps * STEP,
                      final_lift_m=float(final[2] - pickup[2]))
    else:
        result["placement_error_m"] = float(np.linalg.norm(final - placement))
    out.mkdir(parents=True, exist_ok=True)
    if scene:
        result.update(binding=dict(scene.binding(), start_pose=start_pose), contact_pairs=contacts)
    (out / "observations.json").write_text(json.dumps(rows), encoding="utf8")
    (out / "result.json").write_text(json.dumps(result, indent=2), encoding="utf8")
    if package and result["task_success"]:
        make_handoff(m, folder, out, phases, result, video, scene, arm)
    print(json.dumps(result))
    return result


def make_handoff(m, folder, out, phases, result, video, scene, arm="right"):
    pickup, placement, edge = (
        (scene.pick, scene.place, scene.edge) if scene else (PICK, PLACE, EDGE)
    )
    data = mj.MjData(m)
    stages = []
    for phase, q, duration in phases:
        data.qpos[:6] = q
        mj.mj_kinematics(m, data)
        site = data.site("tcp")
        quaternion = np.zeros(4)
        mj.mju_mat2Quat(quaternion, site.xmat.ravel())
        use_pick = placement is None or phase in {"folded", "approach", "descend", "close", "lift"}
        anchor = pickup if use_pick else placement
        stages.append(
            {
                "phase": phase,
                "anchor": "cube_center_at_pick"
                if use_pick
                else "placement_goal_center",
                "tcp_offset_from_anchor_in_base_axes_m": (site.xpos - anchor).tolist(),
                "tcp_orientation_in_base_wxyz": quaternion.tolist(),
                "simulation_reference_q_rad": q.tolist(),
                "duration_s": duration,
            }
        )
    contract = {
        "schema": "nano.fixed-cube-transfer.v1",
        "task": "pick the cube and release it at the goal on the tabletop",
        "scope": "simulation_reference",
        "arm": arm,
        "frame": "base_link",
        "length_unit": "m",
        "angle_unit": "rad",
        "joint_order": joint_names(arm),
        "simulation_fixture": {
            "base": "fixed",
            "active_arm": arm,
            "start_pose": result["start_pose"],
            "other_arm": "omitted",
            "table_top_z_m": float(scene.surface[2])
            if scene and placement is not None
            else float(pickup[2] - edge / 2),
            "cube_edge_m": edge,
            "cube_mass_kg": scene.mass if scene else 0.045,
            "cube_center_m": pickup.tolist(),
            "goal_center_m": placement.tolist() if placement is not None else None,
        },
        "model_sha256": hashlib.sha256(
            (folder / "adora_nano.urdf").read_bytes()
        ).hexdigest(),
        "required_site_inputs": [
            "calibrated robot base and TCP",
            f"verified {arm}-arm joint mapping and limits",
            "measured cube pose and tabletop in base_link",
            "measured placement goal",
            "available grasp and motion feedback",
        ],
        "tcp": {
            "parent": f"{arm}_wrist_housing",
            "translation_m": tcp_offset(arm),
            "rotation_wxyz": [1, 0, 0, 0],
        },
        "stages": stages,
        "success": {
            "minimum_continuous_two_finger_unsupported_lift_s": 0.1,
            "minimum_lift_m": 0.025,
            "placement_tolerance_m": 0.012,
            "released_stable_window_s": 0.38,
            "maximum_motion_in_window_m": 0.003,
        },
        "on_missing_site_inputs": "return needs_calibration without issuing motion",
        "on_grasp_or_release_unconfirmed": "stop and report failure",
    }
    if scene:
        contract.update(schema="nano.scene-cube-transfer.v1", binding=result["binding"])
    if placement is None:
        contract.update(schema="nano.scene-box-lift-hold.v1", task="Lift the box and hold until the end",
                        success=dict(minimum_final_unsupported_two_finger_hold_s=1.0,
                                     minimum_bottom_clearance_above_initial_support_m=0.025,
                                     within_joint_limits=True, collision_free=True))
        fixture = contract["simulation_fixture"]
        for key in ("cube_edge_m", "table_top_z_m", "goal_center_m"):
            del fixture[key]
        fixture.update(box_size_m=scene.size.tolist(), floor_z_m=-0.0343)
        contract["required_site_inputs"][2:4] = ["measured box pose and support in base_link"]
    (out / "task.json").write_text(json.dumps(contract, indent=2), encoding="utf8")
    skill = Path(__file__).with_name("nano_right_transfer_skill.md")
    if not skill.is_file():
        skill = Path(__file__).with_name("SKILL.md")
    tmp = out / "handoff.tmp"
    with zipfile.ZipFile(tmp, "w", zipfile.ZIP_DEFLATED) as z:
        for name in ["task.json", "result.json", "observations.json"] + (
            ["simulation.mp4"] if video else []
        ):
            z.write(out / name, name)
        z.write(skill, "SKILL.md")
        z.write(__file__, "reproduce.py")
        if scene:
            z.writestr("scene-task.json", scene.raw)
            z.write(
                Path(__file__).with_name("nano_grasp_scene.py"), "nano_grasp_scene.py"
            )
        z.writestr(
            "requirements.txt",
            f"mujoco=={mj.__version__}\nnumpy\nscipy\nopencv-python\n",
        )
        for name in ["adora_nano.urdf", "adora_nano_floating.xml", "provenance.json"]:
            z.write(folder / name, "model/" + name)
        for mesh in ET.parse(folder / "adora_nano_floating.xml").findall(
            ".//asset/mesh"
        ):
            if mesh.get("name").startswith(("base_link_", arm + "_")):
                z.write(folder / mesh.get("file"), "model/" + mesh.get("file"))
    tmp.replace(out / "handoff.zip")


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--model-dir", type=Path, required=True)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--no-video", action="store_true")
    parser.add_argument("--scene", type=Path, help="Pinned Studio task JSON")
    parser.add_argument("--arm", choices=("left", "right"))
    args = parser.parse_args()
    packaged = Path(__file__).with_name("task.json")
    arm = args.arm or (json.loads(packaged.read_bytes())["arm"] if Path(__file__).name == "reproduce.py" and packaged.exists() else "right")
    scene_file = args.scene
    bundled = Path(__file__).with_name("scene-task.json")
    if (
        scene_file is None
        and Path(__file__).name == "reproduce.py"
        and bundled.is_file()
    ):
        scene_file = bundled
    if arm == "left" and not scene_file:
        parser.error("Left arm requires a bound scene")
    if not scene_file:
        raise SystemExit(
            0 if run(args.model_dir, args.out, not args.no_video)["task_success"] else 1
        )
    from nano_grasp_scene import GraspScene

    args.out.mkdir(parents=True, exist_ok=True)
    if any((args.out / name).exists() for name in ("result.json", "handoff.zip")):
        parser.error("Choose a fresh run directory")
    scene = None
    try:
        scene = GraspScene(scene_file)
        result = run(args.model_dir, args.out, scene.video and not args.no_video, scene, arm)
    except (
        ValueError,
        KeyError,
        IndexError,
        TypeError,
        OSError,
        RuntimeError,
    ) as error:
        result = dict(
            arm=arm, kind=f"nano-{arm}-scene-transfer",
            robot="Nano",
            task_success=False,
            error=str(error),
            video_trace=False,
            binding=scene.binding() if scene else {},
            task_mode="lift_hold" if scene and scene.lift_only else "transfer",
        )
        (args.out / "result.json").write_text(
            json.dumps(result, indent=2), encoding="utf8"
        )
        print(json.dumps(result))
    raise SystemExit(0 if result["task_success"] else 1)
