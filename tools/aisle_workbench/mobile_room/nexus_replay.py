from contextlib import contextmanager

"""Evidence frames and MP4 share the same stationary camera azimuth and timestamps."""
import json
from pathlib import Path
import cv2
import numpy as np
from PIL import Image, ImageDraw, ImageFont
import glfw
from OpenGL import GL as gl, GLU as glu
from nexus_grasp import ET, Rotation, transform, FLOOR_Z, make_arm, posture


@contextmanager
def recorder(out, labels, fps=20, heading="Nano 整机"):
    try:
        font = ImageFont.truetype("msyh.ttc", 21)
    except OSError:
        font = ImageFont.load_default()
    folder = out / "camera"
    folder.mkdir()
    count = 0
    movie = cv2.VideoWriter(str(out / "simulation.mp4"), cv2.VideoWriter_fourcc(*"mp4v"), fps, (1152, 432))

    def emit(image, phase, t, second=None):
        nonlocal count
        canvas = Image.new("RGB", (1152, 432), "#111517")
        draw = ImageDraw.Draw(canvas)
        title = labels.get(phase, phase)
        if second is not None:
            title = {"start": "准备抓取", "align": "抬高并对正"}.get(phase, title)
        draw.text((12, 6), heading + " · " + title, font=font)
        draw.text((590, 6), "夹爪近景 · Nexus3D" if second is not None else "Nexus3D", font=font)
        draw.text((965, 6), f"仿真 {t:.1f} 秒", font=font)
        canvas.paste(image, (0, 40))
        if second is not None:
            canvas.paste(second.resize((576, 384), Image.Resampling.BILINEAR), (576, 40))
        rgb = cv2.cvtColor(np.asarray(canvas), cv2.COLOR_RGB2BGR)
        if count % 4 == 0 or phase == "stopped":
            # Same pixels as the evidence movie. A viewer holding an old
            # preview on Windows must never abort a simulation.
            try:
                tmp = out / "preview.rgb.tmp"
                tmp.write_bytes((count + 1).to_bytes(4, "big") + canvas.tobytes())
                tmp.replace(out / "preview.rgb")
            except OSError:
                pass
        movie.write(rgb)
        ok, data = cv2.imencode(".jpg", rgb, [cv2.IMWRITE_JPEG_QUALITY, 85])
        if not ok:
            raise IOError("回放帧编码失败")
        (folder / f"{count:05d}.jpg").write_bytes(data.tobytes())
        count += 1

    try:
        if not movie.isOpened():
            raise IOError("无法打开视频编码器")
        yield emit
    finally:
        movie.release()
    # Do not publish successful evidence if the encoded movie lost any frames.
    check = cv2.VideoCapture(str(out / "simulation.mp4"))
    try:
        if not check.isOpened() or not count or int(check.get(cv2.CAP_PROP_FRAME_COUNT)) != count:
            raise IOError("整机回放不完整")
    finally:
        check.release()


def mesh(path):
    data = np.fromfile(path, dtype=[("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "u2")], offset=84)
    verts = np.ascontiguousarray(data["v"], np.float32)
    norms = np.repeat(np.ascontiguousarray(data["n"]), 3, axis=0)
    handle = gl.glGenLists(1)
    gl.glEnableClientState(gl.GL_VERTEX_ARRAY)
    gl.glEnableClientState(gl.GL_NORMAL_ARRAY)
    gl.glVertexPointerf(verts.reshape(-1, 3))
    gl.glNormalPointerf(norms)
    gl.glNewList(handle, gl.GL_COMPILE)
    gl.glDrawArrays(gl.GL_TRIANGLES, 0, len(data) * 3)
    gl.glEndList()
    gl.glDisableClientState(gl.GL_VERTEX_ARRAY)
    gl.glDisableClientState(gl.GL_NORMAL_ARRAY)
    return handle


def cube():
    handle = gl.glGenLists(1)
    gl.glNewList(handle, gl.GL_COMPILE)
    gl.glBegin(gl.GL_QUADS)
    for axis in range(3):
        for sign in (-1, 1):
            gl.glNormal3dv(np.roll([sign, 0, 0], axis))
            for a, b in [(-1, -1), (-1, 1), (1, 1), (1, -1)]:
                gl.glVertex3dv(np.roll(np.array([sign, a, b]) * 0.5, axis))
    gl.glEnd()
    gl.glEndList()
    return handle


def render(out, folder, boxes, rows, *, fps=20, on_frame=None, target_labels=None):
    if not glfw.init():
        raise RuntimeError("无法初始化离屏回放")
    try:
        glfw.window_hint(glfw.VISIBLE, glfw.FALSE)
        window = glfw.create_window(576, 384, "Studio Nexus3D", None, None)
        if not window:
            raise RuntimeError("无法创建 OpenGL 上下文")
        glfw.make_context_current(window)
        return draw_run(out, Path(folder), boxes, rows, fps=fps, on_frame=on_frame, target_labels=target_labels)
    finally:
        glfw.terminate()


def draw_run(out, folder, boxes, rows, *, fps=20, on_frame=None, target_labels=None):
    for flag in (gl.GL_DEPTH_TEST, gl.GL_NORMALIZE, gl.GL_LIGHTING, gl.GL_LIGHT0, gl.GL_COLOR_MATERIAL):
        gl.glEnable(flag)
    gl.glClearColor(0.09, 0.115, 0.15, 1.0)
    gl.glLightModelfv(gl.GL_LIGHT_MODEL_AMBIENT, [0.42, 0.44, 0.49, 1])
    gl.glLightfv(gl.GL_LIGHT0, gl.GL_DIFFUSE, [0.83, 0.8, 0.75, 1])
    gl.glViewport(0, 0, 576, 384)
    xml = ET.parse(folder / "adora_nano.urdf")
    colors = {
        m.get("name"): np.fromstring(m.find("color").get("rgba"), sep=" ")[:3]
        for m in xml.findall("material")
    }
    models = []
    for link in xml.findall("link"):
        name = link.get("name")
        if "_finger_" in name:
            continue
        for v in link.findall("visual"):
            models.append(
                (
                    name,
                    transform(v.find("origin")),
                    colors[v.find("material").get("name")],
                    mesh(folder / v.find("geometry/mesh").get("filename")),
                )
            )
    static = {"base_link": np.eye(4)}
    for j in xml.findall("joint"):
        if not j.get("name").startswith(("left_", "right_")):
            static[j.find("child").get("link")] = static[j.find("parent").get("link")] @ transform(
                j.find("origin")
            )
    block = cube()
    quad = glu.gluNewQuadric()

    def box(pos, size, color, orient=None, tube=False):
        gl.glPushMatrix()
        gl.glColor3dv(color)
        gl.glTranslated(*pos)
        if orient is not None:
            m = np.eye(4)
            m[:3, :3] = orient
            gl.glMultMatrixd(m.T)
        if tube:
            gl.glRotated(90, 0, 1, 0)
            gl.glTranslated(0, 0, -size[0] / 2)
            glu.gluDisk(quad, 0, size[1] / 2, 32, 1)
            glu.gluCylinder(quad, size[1] / 2, size[1] / 2, size[0], 32, 1)
            gl.glTranslated(0, 0, size[0])
            glu.gluDisk(quad, 0, size[1] / 2, 32, 1)
        else:
            gl.glScaled(*size)
            gl.glCallList(block)
        gl.glPopMatrix()

    arms = [make_arm(folder, side) for side in ("left", "right")]
    dual = len(rows[0]["q"]) == 12
    n = len(rows[0]["objects"])
    room = any(b.name.startswith("wall") for b in boxes)
    rod = boxes[0].name == "rod"

    def view(row, near):
        xy = row["base_xy_m"]
        tips = np.atleast_2d(row.get("tcp_room_m", row["tcp_m"]))
        k = row["target"]
        obj = row["objects"][k]
        tip = tips[k if dual else 0]
        wide = row["phase"] in ("entry", "dock", "transit", "carry")
        if near:
            center = tip + [0, 0, 0.035]
            scale = 0.156
            eye = center + [0.34, -1.0, 0.64]
            if row["phase"] in ("open", "retreat", "settle"):
                center = np.array(obj[:3]) + [0, 0, 0.035]
                eye = center + [0.3, -1.0, 1.3]
        else:
            center = np.array([0.0, 0.0, 0.12]) if wide and room else np.r_[xy, 0.22] + [0.06, -0.1, 0]
            scale = 1.68 if wide and room else 0.65
            eye = center + [-1.2, -2.2, 1.55]
        if target_labels:
            # The floor pair runs with the right arm on the +X side. Look from
            # that side so the base doesn't hide the block during the lift.
            if near:
                eye = center + [0.48, 1.0, 0.48]
            else:
                if not wide:
                    center = np.r_[xy, 0.22] + [0.14, 0.08, 0]
                eye = center + [1.85, -1.7, 1.85]
        gl.glClear(gl.GL_COLOR_BUFFER_BIT | gl.GL_DEPTH_BUFFER_BIT)
        gl.glMatrixMode(gl.GL_PROJECTION)
        gl.glLoadIdentity()
        gl.glOrtho(-1.5 * scale, 1.5 * scale, -scale, scale, -8, 8)
        gl.glMatrixMode(gl.GL_MODELVIEW)
        gl.glLoadIdentity()
        glu.gluLookAt(*eye, *center, 0, 0, 1)
        gl.glLightfv(gl.GL_LIGHT0, gl.GL_POSITION, [0.3, -0.6, 1.0, 0])
        box([0, 0, FLOOR_Z - 0.025], [3.8, 2.8, 0.05] if room else [8, 8, 0.05], [0.45, 0.52, 0.6])
        for i, b in enumerate(boxes):
            if i < n:
                pose = row["objects"][i]
                box(
                    pose[:3],
                    b.size,
                    b.color,
                    Rotation.from_quat(np.roll(pose[3:], -1)).as_matrix(),
                    b.name == "rod",
                )
            else:
                p = b.center.copy()
                s = b.size.copy()
                if b.name.startswith("wall"):
                    p[2], s[2] = FLOOR_Z + 0.04, 0.08
                box(p, s, b.color, Rotation.from_euler("z", b.yaw).as_matrix())
        gl.glPushMatrix()
        gl.glTranslated(*xy, 0.0)
        gl.glRotated(np.degrees(row["yaw_rad"]), 0, 0, 1)
        for name, t, color, handle in models:
            gl.glPushMatrix()
            gl.glMultMatrixd((links[name] @ t).T)
            gl.glColor3dv(color)
            gl.glCallList(handle)
            gl.glPopMatrix()
        gl.glPopMatrix()
        for j, point in enumerate(tips):
            # Match the fixed pad axes per arm in nexus_grasp.simulate.
            b = boxes[j]
            along_y = rod or (not dual and b.size[1] < b.size[0])
            pad_yaw = 0.0 if target_labels else b.yaw
            orientation = Rotation.from_euler("z", pad_yaw + along_y * np.pi / 2).as_matrix()
            for sign in (-1, 1):
                pos = point + sign * orientation[:, 0] * (row["gap_m"][j] + 0.008) / 2
                box(
                    pos,
                    [0.008, 0.025, 0.007 if rod else min(0.022, 0.76 * b.size[2])],
                    [0.24, 0.32, 0.4] if target_labels else [0.08, 0.105, 0.13],
                    orientation,
                )
                box(pos + [0, 0, 0.04], [0.007, 0.017, 0.08], [0.16, 0.2, 0.25], orientation)
            box(point + [0, 0, 0.083], [0.094, 0.023, 0.014], [0.15, 0.21, 0.31], orientation)
        pixels = gl.glReadPixels(0, 0, 576, 384, gl.GL_RGB, gl.GL_UNSIGNED_BYTE)
        return Image.frombytes("RGB", (576, 384), pixels).transpose(Image.Transpose.FLIP_TOP_BOTTOM)

    labels = dict(
        entry="从入口出发",
        dock="导航接近",
        stop="停靠",
        descend="对准下探",
        close="合拢夹爪",
        lift="抬升",
        hold="夹持检查",
        raise_clear="准备搬运",
        carry="搬运",
        lower="下降",
        open="松爪",
        retreat="收回",
        settle="落稳检查",
        transit="前往下一目标",
        reset="复位",
    )
    with recorder(out, labels, fps, "Nano 接触仿真" if target_labels else "Nano 整机") as emit:
        count = 0
        # The solver emits observations at 50 Hz regardless of the video rate.
        for i in range((len(rows) * fps + 49) // 50):
            row = rows[(i * 50) // fps]
            links = static.copy()
            for j, arm in enumerate(arms):
                q = (
                    row["q"][j * 6 : j * 6 + 6]
                    if dual
                    else row["q"]
                    if arm.side == row["arm"]
                    else posture(arm, 0.5, -0.28, 0.29)
                )
                links.update(arm.fk(q))
            phase = row["phase"]
            if target_labels:
                phase = target_labels[row["target"]] + " · " + labels.get(phase, phase)
            emit(view(row, False), phase, row["t"], view(row, True))
            count += 1
            if on_frame and (count == 1 or count % 4 == 0):
                on_frame(row, count)
    return count
