"""Record a comprehensive beginner walkthrough video of AISLE Studio using Makepad offscreen capture.

Walks through the complete end-to-end robotics scene-authoring workflow in real software:
  1. Robot setup (Adora Nano URDF inspection, joint limits, and onboard cameras)
  2. Build a 3D metric room from a real living-room photograph (4 rear-wall corners + shell)
  3. Measure & build a 5-collider oak Coffee table asset from real room + close-up photos
  4. Outline, measure & configure a graspable Red cube asset from real photos
  5. Assemble & register the full 3D task scene (Asset Library placement, Shift+Space fullscreen,
     3D orbit, interactive 3D robot start registration gizmo, and scene revision save)
  6. Bind the pickup-and-place task & prepare the Nano controller
  7. Run the real Nexus physics simulation & inspect the trajectory with ReplayScrubber
"""

from __future__ import annotations

import argparse
import hashlib
import io
import json
import os
import shutil
import subprocess
import sys
import tempfile
import time
from dataclasses import dataclass
from pathlib import Path

from PIL import Image, ImageDraw, ImageFont

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))
from studio_native import NativeStudio  # noqa: E402

BAR_H = 52
FPS = 24
INSTRUCTION = "Pick up the red cube and put it on the coffee table."

SURVEY_FORM_CONTROLS = {
    "asset_name",
    "category",
    "outline",
    "floor_ref",
    "dimension",
    "next_axis",
    "previous_axis",
    "length_value",
    "length_unit",
    "apply_length",
    "clear_marks",
    "edit_marks",
    "edit_physics",
    "asset_shape",
    "movable",
    "appearance",
    "material",
    "friction",
    "restitution",
    "mass",
    "top_thickness",
    "leg_width",
    "graspable",
    "surface_name",
    "preview_physics",
    "rotate_geometry",
    "new_asset",
    "older_asset",
    "next_asset",
}


def load_font(size: int, bold: bool = False) -> ImageFont.FreeTypeFont | ImageFont.ImageFont:
    candidates = (
        [
            "/System/Library/Fonts/Supplemental/Arial Bold.ttf",
            "/System/Library/Fonts/SFNS.ttf",
            "/System/Library/Fonts/HelveticaNeue.ttc",
        ]
        if bold
        else [
            "/System/Library/Fonts/SFNS.ttf",
            "/System/Library/Fonts/HelveticaNeue.ttc",
            "/System/Library/Fonts/Helvetica.ttc",
        ]
    )
    for path in candidates:
        if Path(path).is_file():
            try:
                return ImageFont.truetype(path, size)
            except OSError:
                continue
    return ImageFont.load_default()


@dataclass
class RecordedFrame:
    path: Path
    duration_s: float
    step: str
    title: str
    subtitle: str
    badge: str
    tag: str | None = None


class WalkthroughRecorder:
    """Captures real Makepad offscreen frames and encodes a captioned beginner tutorial MP4."""

    def __init__(self, app: NativeStudio, frame_dir: Path):
        self.app = app
        self.frame_dir = frame_dir
        self.frames: list[RecordedFrame] = []
        self.chapters: list[dict] = []
        self.step = "STEP 1 / 7"
        self.title = "Robot Setup"
        self.subtitle = ""
        self.badge = "LIVE UI"
        self.elapsed_video_s = 0.0

    def chapter(self, step: str, title: str, subtitle: str, badge: str = "LIVE UI") -> None:
        self.step = step
        self.title = title
        self.subtitle = subtitle
        self.badge = badge
        self.chapters.append(
            dict(
                time_s=round(self.elapsed_video_s, 2),
                step=step,
                title=title,
                subtitle=subtitle,
            )
        )
        print(f"[{self.elapsed_video_s:6.1f}s] {step} · {title}: {subtitle}", flush=True)

    def caption(self, subtitle: str, badge: str | None = None) -> None:
        self.subtitle = subtitle
        if badge is not None:
            self.badge = badge

    def snap(self, hold_s: float = 0.65, tag: str | None = None) -> Path:
        dest = self.frame_dir / f"frame-{len(self.frames):05d}.png"
        self.app.act("grab", "w=0", "scale=1", "out=" + str(dest))
        if not dest.is_file():
            raise RuntimeError("Makepad offscreen grab returned no pixels")
        self.frames.append(
            RecordedFrame(
                path=dest,
                duration_s=hold_s,
                step=self.step,
                title=self.title,
                subtitle=self.subtitle,
                badge=self.badge,
                tag=tag,
            )
        )
        self.elapsed_video_s += hold_s
        return dest

    def encode(self, output: Path, thumb_out: Path | None = None) -> dict:
        if not self.frames:
            raise RuntimeError("No frames captured")
        total_s = sum(f.duration_s for f in self.frames)
        sample_img = Image.open(self.frames[0].path)
        win_w, win_h = sample_img.size
        out_w, out_h = win_w, win_h + BAR_H
        if out_h % 2 != 0:
            out_h += 1

        font_pill = load_font(13, bold=True)
        font_title = load_font(15, bold=True)
        font_sub = load_font(14, bold=False)
        font_badge = load_font(12, bold=True)

        def compose(frame: RecordedFrame, progress: float) -> bytes:
            raw = Image.open(frame.path).convert("RGB")
            if raw.size != (win_w, win_h):
                raw = raw.resize((win_w, win_h), Image.Resampling.LANCZOS)
            canvas = Image.new("RGB", (out_w, out_h), (20, 23, 29))
            canvas.paste(raw, (0, 0))
            draw = ImageDraw.Draw(canvas)
            # Subtle separator hairline between real software window and tutorial bar.
            draw.line([(0, win_h), (out_w, win_h)], fill=(45, 52, 66), width=1)

            # Left step pill.
            pill_x, pill_y = 16, win_h + 11
            pill_box = draw.textbbox((0, 0), frame.step, font=font_pill)
            pill_w = (pill_box[2] - pill_box[0]) + 22
            pill_h = 26
            draw.rounded_rectangle(
                [pill_x, pill_y, pill_x + pill_w, pill_y + pill_h],
                radius=6,
                fill=(37, 99, 235),
            )
            draw.text(
                (pill_x + 11, pill_y + 5),
                frame.step,
                font=font_pill,
                fill=(255, 255, 255),
            )

            # Title + subtitle.
            tx = pill_x + pill_w + 14
            ty = win_h + 15
            title_text = frame.title + "   —   "
            draw.text((tx, ty), title_text, font=font_title, fill=(241, 245, 249))
            tb = draw.textbbox((tx, ty), title_text, font=font_title)
            draw.text((tb[2], ty + 1), frame.subtitle, font=font_sub, fill=(196, 206, 220))

            # Right mode/speed badge.
            badge_box = draw.textbbox((0, 0), frame.badge, font=font_badge)
            bw = (badge_box[2] - badge_box[0]) + 18
            bx = out_w - bw - 16
            by = win_h + 12
            is_sim = "SIM" in frame.badge
            draw.rounded_rectangle(
                [bx, by, bx + bw, by + 24],
                radius=5,
                fill=(15, 118, 110) if is_sim else (38, 44, 56),
            )
            draw.text(
                (bx + 9, by + 5),
                frame.badge,
                font=font_badge,
                fill=(236, 254, 255) if is_sim else (186, 198, 214),
            )

            # Bottom 3 px chapter progress bar.
            bar_y = out_h - 3
            draw.rectangle([0, bar_y, out_w, out_h], fill=(32, 37, 47))
            draw.rectangle(
                [0, bar_y, max(1, int(out_w * min(1.0, max(0.0, progress)))), out_h],
                fill=(59, 130, 246),
            )

            buf = io.BytesIO()
            canvas.save(buf, format="PNG")
            return buf.getvalue()

        # Save thumbnail from tagged hero frame (assembled living room) or middle frame.
        if thumb_out is not None:
            hero = next(
                (f for f in self.frames if f.tag == "hero"),
                self.frames[len(self.frames) // 2],
            )
            hero_idx = self.frames.index(hero)
            hero_t = sum(f.duration_s for f in self.frames[:hero_idx])
            hero_png = compose(hero, hero_t / max(total_s, 1e-6))
            Image.open(io.BytesIO(hero_png)).convert("RGB").save(
                thumb_out, format="JPEG", quality=92
            )

        output.parent.mkdir(parents=True, exist_ok=True)
        ff = subprocess.Popen(
            [
                "ffmpeg",
                "-hide_banner",
                "-loglevel",
                "error",
                "-y",
                "-f",
                "image2pipe",
                "-framerate",
                str(FPS),
                "-vcodec",
                "png",
                "-i",
                "-",
                "-c:v",
                "libx264",
                "-preset",
                "medium",
                "-crf",
                "20",
                "-pix_fmt",
                "yuv420p",
                "-movflags",
                "+faststart",
                str(output),
            ],
            stdin=subprocess.PIPE,
        )
        encoded_frames = 0
        t_cursor = 0.0
        try:
            assert ff.stdin is not None
            for frame in self.frames:
                repeat = max(1, round(frame.duration_s * FPS))
                png_bytes = compose(frame, (t_cursor + frame.duration_s * 0.5) / max(total_s, 1e-6))
                for _ in range(repeat):
                    ff.stdin.write(png_bytes)
                    encoded_frames += 1
                t_cursor += frame.duration_s
        finally:
            if ff.stdin is not None:
                ff.stdin.close()
        if ff.wait() != 0:
            raise RuntimeError("ffmpeg encoding failed")
        return dict(
            width=out_w,
            height=out_h,
            window_width=win_w,
            window_height=win_h,
            fps=FPS,
            captured_grabs=len(self.frames),
            encoded_frames=encoded_frames,
            video_seconds=round(encoded_frames / FPS, 2),
            chapters=self.chapters,
        )


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--studio", type=Path, required=True)
    parser.add_argument("--remote", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--session", type=Path, required=True)
    parser.add_argument(
        "--room-photo",
        type=Path,
        default=ROOT / "docs/product/aisle-studio/environment/walkthrough-room.jpg",
    )
    parser.add_argument(
        "--asset-photo",
        type=Path,
        default=ROOT / "docs/product/aisle-studio/environment/survey-fixture.jpg",
    )
    parser.add_argument(
        "--detail-photo",
        type=Path,
        default=ROOT / "docs/product/aisle-studio/environment/survey-detail.jpg",
    )
    parser.add_argument("--backend", choices=["offscreen"], default="offscreen")
    args = parser.parse_args()

    session = args.session.resolve()
    session.mkdir(parents=True, exist_ok=False)
    output = args.output.resolve()
    thumb = output.with_suffix(".jpg")
    receipt_path = output.with_suffix(".json")

    # Stage human-friendly filenames for the photo import strip.
    imports = session / "photos"
    imports.mkdir()
    room_photo = imports / "living-room-wide.jpg"
    asset_photo = imports / "living-room-table.jpg"
    detail_photo = imports / "table-closeup.jpg"
    shutil.copyfile(args.room_photo.resolve(), room_photo)
    shutil.copyfile(args.asset_photo.resolve(), asset_photo)
    shutil.copyfile(args.detail_photo.resolve(), detail_photo)

    app = NativeStudio(args, session)
    comp = "aisle_scene.composer."
    surv = "aisle_scene.project_survey."
    task = "aisle_task.project_task."
    select_all = "logo=1" if sys.platform == "darwin" else "ctrl=1"

    with tempfile.TemporaryDirectory(dir=session) as fdir:
        rec = WalkthroughRecorder(app, Path(fdir))

        def read_ui() -> dict:
            return json.loads(app.report.read_bytes()) if app.report.exists() else {}

        def show(key: str, text: str, timeout: float = 35) -> dict:
            return app.wait(
                lambda s: text in (s["controls"].get(key, {}).get("text") or ""),
                f"{key} to contain {text!r}",
                timeout=timeout,
            )

        def edit_field(key: str, value: str, enter: bool = False) -> None:
            app.click(key)
            app.act("key", "w=0", "c=KeyA", select_all, "wait=1")
            app.act("text", "w=0", "t=" + value, "wait=1")
            if enter:
                app.act("key", "w=0", "c=ReturnKey", "wait=1")

        def survey_click(name: str) -> None:
            key = surv + name
            if name in SURVEY_FORM_CONTROLS:
                app.scroll_to(key, surv + "form_scroll")
            app.click(key)

        def survey_edit(name: str, value: str) -> None:
            survey_click(name)
            app.act("key", "w=0", "c=KeyA", select_all, "wait=1")
            app.act("text", "w=0", "t=" + value, "wait=1")

        def survey_mark(px: float, py: float, kind: str = "click") -> None:
            ctl = surv + "photo_canvas.video_area.frame_image"
            st = app.wait(lambda d: d["controls"][ctl]["rect"][2] > 0, "photo frame")
            x, y, w, h = st["controls"][ctl]["rect"]
            cmd = ("w=0", f"x={x + w * px / 1536.0:.1f}", f"y={y + h * py / 1024.0:.1f}", "wait=1")
            if kind == "click":
                app.act("click", *cmd)
            else:
                app.act("mouse", "k=" + kind, *cmd)

        def room_mark(u: float, v: float) -> None:
            ctl = comp + "photo_source.video_area.frame_image"
            st = app.wait(lambda d: d["controls"][ctl]["rect"][2] > 0, "room photo frame")
            x, y, w, h = st["controls"][ctl]["rect"]
            app.act("click", "w=0", f"x={x + w * u:.1f}", f"y={y + h * v:.1f}", "wait=1")

        def orbit_3d(dx_total: float, dy_total: float, steps: int = 10, hold: float = 0.14) -> None:
            x, y, w, h = app.control(comp + "canvas")["rect"]
            sx, sy = x + w * 0.52, y + h * 0.50
            app.act("mouse", "w=0", "k=down", f"x={sx:.1f}", f"y={sy:.1f}", "alt=1", "wait=1")
            for i in range(1, steps + 1):
                frac = i / steps
                nx, ny = sx + dx_total * frac, sy + dy_total * frac
                app.act("mouse", "w=0", "k=move", f"x={nx:.1f}", f"y={ny:.1f}", "alt=1", "wait=1")
                rec.snap(hold)
            app.act(
                "mouse",
                "w=0",
                "k=up",
                f"x={sx + dx_total:.1f}",
                f"y={sy + dy_total:.1f}",
                "alt=1",
                "wait=1",
            )

        def set_length_unit(want: str) -> None:
            for _ in range(5):
                cur = app.control(surv + "length_unit")["text"].strip()
                if cur == want:
                    return
                survey_click("length_unit")
                time.sleep(0.1)
            raise RuntimeError(f"Could not switch length_unit to {want!r}")

        def select_photo(filename: str) -> None:
            st = read_ui()
            for idx in range(3):
                key = f"{surv}thumb{idx}.select"
                if st["controls"].get(key, {}).get("text") == filename:
                    app.click(key)
                    show(surv + "file_label", filename)
                    return
            raise RuntimeError(f"Photo {filename!r} not found in filmstrip")

        def select_palette_asset(name: str) -> None:
            app.click(comp + "props_asset")
            app.click(comp + "reload")
            time.sleep(0.25)
            # Cycle through palette dropdown until selected_label matches name.
            for attempt in range(12):
                st = app.wait(lambda s: comp + "palette" in s["controls"], "palette")
                cur = st["controls"][comp + "palette"].get("selected_label") or ""
                if cur == name:
                    return
                app.click(comp + "palette")
                if attempt == 0:
                    # Reset near top first.
                    for _ in range(8):
                        app.act("key", "w=0", "c=ArrowUp", "wait=1")
                    app.act("key", "w=0", "c=ReturnKey", "wait=1")
                else:
                    app.act("key", "w=0", "c=ArrowDown", "wait=1")
                    app.act("key", "w=0", "c=ReturnKey", "wait=1")
                time.sleep(0.15)
            raise RuntimeError(f"Asset {name!r} not found in palette")

        def set_object_pose(x_val: str, y_val: str, z_val: str = "0") -> None:
            app.click(comp + "props_object")
            for axis, val in [("x", x_val), ("y", y_val), ("z", z_val)]:
                app.scroll_to(comp + axis, comp + "inspector", whole=True)
                edit_field(comp + axis, val, enter=True)
                time.sleep(0.1)

        with app.launch():
            # ================================================================
            # STEP 1: Robot setup (Adora Nano)
            # ================================================================
            app.wait(lambda s: s["state"]["page"] == "aisle_robot", "Robot tab")
            time.sleep(1.2)
            rec.chapter(
                "STEP 1 / 7",
                "Robot Setup",
                "Choose Adora Nano and review its 3D URDF model, joint limits, and onboard cameras",
            )
            rec.snap(2.2)

            app.click("aisle_robot.joint_mode")
            time.sleep(0.4)
            rec.caption("Check movable joints and safety limits before building the workspace")
            rec.snap(1.8)

            app.click("aisle_robot.cameras_mode")
            time.sleep(0.4)
            rec.caption("Review calibrated head and left/right wrist RGB camera mounts")
            rec.snap(1.8)

            app.click("aisle_robot.robot_mode")
            time.sleep(0.3)
            rec.caption("Switch to the Scene tab to build the metric room from a photograph")
            rec.snap(0.9)

            # ================================================================
            # STEP 2: Build 3D Room from Real Room Photograph
            # ================================================================
            app.click("tabs.plugin_tab_aisle_scene")
            app.wait(lambda s: s["state"]["page"] == "aisle_scene", "Scene tab")
            time.sleep(0.4)
            rec.chapter(
                "STEP 2 / 7",
                "Build Room from Photo",
                "Drop a real room photo onto the 3D canvas to reconstruct metric walls and floor",
            )
            rec.snap(1.6)

            app.click(comp + "canvas", "drop", "path=" + str(room_photo))
            show(comp + "photo_instruction", "upper-left")
            rec.caption("Click the 4 rear-wall corners clockwise: upper-left → upper-right → lower-right → lower-left")
            rec.snap(1.6)

            # Exact measured architectural rear-wall corners on walkthrough-room.jpg.
            corners = [
                (0.318, 0.251, "Corner 1 / 4: upper-left ceiling corner"),
                (0.708, 0.251, "Corner 2 / 4: upper-right ceiling corner"),
                (0.708, 0.625, "Corner 3 / 4: lower-right baseboard corner"),
                (0.318, 0.625, "Corner 4 / 4: lower-left baseboard corner — rectified wall preview ready!"),
            ]
            for u, v, note in corners:
                room_mark(u, v)
                rec.caption(note)
                rec.snap(1.0 if u != 0.318 or v != 0.625 else 1.8)

            show(comp + "photo_instruction", "Rectified wall preview")
            rec.caption("Enter the room's real-world metric dimensions: 6.0 m wide × 6.0 m deep × 2.6 m high")
            edit_field(comp + "photo_width", "6.0")
            rec.snap(0.5)
            edit_field(comp + "photo_depth", "6.0")
            rec.snap(0.5)
            edit_field(comp + "photo_height", "2.6", enter=True)
            rec.snap(1.5)

            app.click(comp + "photo_place")
            show(comp + "header", "4 objects")
            rec.caption("4 editable 3D room parts placed (Floor, Left wall, Right wall, Rear wall)")
            rec.snap(1.8)

            rec.caption("Orbit the 3D viewport to inspect the photo-textured room shell")
            orbit_3d(-120, 22, steps=10, hold=0.14)
            orbit_3d(120, -18, steps=10, hold=0.14)

            # Name and save revision 1 of the room scene.
            app.show_scene_library()
            time.sleep(0.2)
            edit_field(comp + "scene_name", "Living room task", enter=True)
            app.click(comp + "save")
            show(comp + "feedback", "Scene revision saved")
            app.modeling_menu("file", 1)
            rec.caption("Saved 'Living room task' revision 1 — now switch to Photos & assets")
            rec.snap(1.4)

            # ================================================================
            # STEP 3: Measure Oak Coffee Table from Real Asset Photos
            # ================================================================
            app.click("aisle_scene.asset_mode")
            app.wait(lambda s: s["controls"][surv + "file_label"]["visible"], "Photos & assets")
            time.sleep(0.4)
            rec.chapter(
                "STEP 3 / 7",
                "Create 3D Asset from Photo",
                "Drop real furniture & close-up photos into Photos & assets to measure metric geometry",
            )
            rec.snap(1.2)

            for path, desc in [
                (asset_photo, "Imported living-room-table.jpg (real coffee table & red cube photo)"),
                (detail_photo, "Imported table-closeup.jpg (close-up angle of legs and red cube)"),
            ]:
                app.click(surv + "photo_canvas", "drop", "path=" + str(path))
                show(surv + "import_result", path.name)
                rec.caption(desc)
                rec.snap(1.0)

            # Select living-room-table.jpg from the filmstrip by filename.
            select_photo(asset_photo.name)
            survey_edit("room_name", "Living room")
            app.click(surv + "assign_room")
            show(surv + "import_result", "belongs to Living room")
            rec.caption("Tag photos to 'Living room' and open the Assets inspector")
            rec.snap(1.0)

            app.click(surv + "edit_assets")
            survey_click("new_asset")
            survey_edit("asset_name", "Coffee table")
            survey_edit("category", "Furniture")
            rec.caption("Outline the coffee tabletop directly on the real photograph")
            rec.snap(0.8)

            for xy in [(155, 309), (510, 214), (1353, 279), (1223, 438)]:
                survey_mark(*xy)
                rec.snap(0.45)
            # Refine first corner by dragging directly on the photo.
            survey_mark(155, 309, "down")
            survey_mark(188, 327, "move")
            survey_mark(188, 327, "up")
            rec.caption("Mark floor contact points where the table legs rest on the oak floor")
            rec.snap(0.8)

            survey_click("floor_ref")
            for xy in [(211, 752), (1181, 901)]:
                survey_mark(*xy)
                rec.snap(0.55)

            rec.caption("Measure Width (140 cm), Depth (0.8 m), and Height (57.4 cm) with photo rulers")
            survey_click("dimension")
            for axis, pair, length, unit in [
                ("Width", [(188, 327), (1223, 438)], "140", "cm"),
                ("Depth", [(1223, 438), (1353, 279)], "0.8", "m"),
                ("Height", [(1197, 447), (1181, 900)], "57.4", "cm"),
            ]:
                show(surv + "axis_label", axis)
                for xy in pair:
                    survey_mark(*xy)
                    rec.snap(0.35)
                set_length_unit(unit)
                survey_edit("length_value", length)
                survey_click("apply_length")
                show(surv + "measured_values", f"{length} {unit} · measured")
                rec.snap(0.85)
                if axis != "Height":
                    survey_click("next_axis")

            rec.snap(1.2)

            # ================================================================
            # STEP 4: Configure Table Physics & Measure Graspable Red Cube
            # ================================================================
            rec.chapter(
                "STEP 4 / 7",
                "Physics & Graspable Asset",
                "Build 5-collider oak table geometry + landing surface, then create the Red cube",
            )
            survey_click("edit_physics")
            survey_click("asset_shape")  # box -> table (5 colliders)
            show(surv + "geometry_info", "5 colliders")
            survey_click("appearance")  # neutral -> oak
            show(surv + "appearance", "oak")
            survey_edit("material", "Oak")
            survey_edit("surface_name", "Coffee tabletop")
            survey_edit("top_thickness", "0.08")
            survey_edit("leg_width", "0.08")
            survey_click("preview_physics")
            show(surv + "geometry_info", "Coffee tabletop")
            rec.caption("Preview the generated 5-collider oak Coffee table and named placement surface")
            rec.snap(1.4)
            survey_click("rotate_geometry")
            rec.snap(0.9)
            survey_click("rotate_geometry")
            rec.snap(0.9)

            app.click(surv + "save_asset")
            show(surv + "asset_version", "Coffee table · revision 1")
            rec.caption("Saved Coffee table · revision 1 — add close-up photo marks for revision 2")
            rec.snap(1.0)

            select_photo(detail_photo.name)
            survey_click("edit_marks")
            for xy in [(50, 321), (918, 16), (1410, 246)]:
                survey_mark(*xy)
                rec.snap(0.4)
            app.click(surv + "save_asset")
            show(surv + "asset_version", "Coffee table · revision 2")
            rec.snap(1.1)

            # Second asset: graspable Red cube!
            select_photo(asset_photo.name)
            survey_click("new_asset")
            survey_edit("asset_name", "Red cube")
            survey_edit("category", "Graspable object")
            rec.caption("Outline the matte red wooden cube on the floor and measure 4 cm × 4 cm × 4 cm")
            for xy in [(676, 772), (752, 748), (847, 758), (840, 902), (674, 910)]:
                survey_mark(*xy)
                rec.snap(0.35)

            survey_click("dimension")
            for axis, pair in [
                ("Width", [(674, 910), (840, 902)]),
                ("Depth", [(676, 772), (752, 748)]),
                ("Height", [(847, 758), (840, 902)]),
            ]:
                show(surv + "axis_label", axis)
                for xy in pair:
                    survey_mark(*xy)
                set_length_unit("cm")
                survey_edit("length_value", "4")
                survey_click("apply_length")
                show(surv + "measured_values", "4 cm · measured")
                rec.snap(0.55)
                if axis != "Height":
                    survey_click("next_axis")

            survey_click("edit_physics")
            survey_click("movable")
            survey_click("graspable")
            survey_click("appearance")  # neutral -> oak
            survey_click("appearance")  # oak -> red
            show(surv + "appearance", "red")
            survey_edit("material", "Painted wood")
            survey_edit("mass", "0.032")
            survey_click("preview_physics")
            rec.caption("Configured movable, graspable Red cube (4 cm, 0.032 kg) — save revision 1")
            rec.snap(1.3)

            app.click(surv + "save_asset")
            show(surv + "asset_version", "Red cube · revision 1")
            rec.snap(1.3)

            # ================================================================
            # STEP 5: Assemble & Register Complete Task Scene in 3D Layout
            # ================================================================
            app.click("aisle_scene.composer_mode")
            app.wait(lambda s: s["controls"][comp + "canvas"]["visible"], "Scene Layout")
            time.sleep(0.4)
            rec.chapter(
                "STEP 5 / 7",
                "Assemble & Register Task Scene",
                "Place our photo-measured Coffee table and Red cube into the 3D living room",
            )
            rec.snap(1.2)

            select_palette_asset("Coffee table")
            rec.caption("Select Coffee table in the Asset Library (live 3D collider thumbnail) and place it")
            rec.snap(1.3)
            app.click(comp + "add")
            show(comp + "header", "5 objects")
            set_object_pose("0.0", "1.0", "0.0")
            rec.caption("Positioned Coffee table at X = 0.00 m, Y = 1.00 m in front of the rear wall")
            rec.snap(1.3)

            select_palette_asset("Red cube")
            rec.caption("Select Red cube in the Asset Library and place it beside the coffee table")
            rec.snap(1.2)
            app.click(comp + "add")
            show(comp + "header", "6 objects")
            set_object_pose("0.73", "0.20", "0.0")
            rec.caption("Positioned Red cube at X = 0.73 m, Y = 0.20 m on the floor")
            rec.snap(1.4, tag="hero")

            # Demonstrate Shift+Space Fullscreen viewport + smooth 3D orbit!
            rec.caption("Press Shift+Space for distraction-free Fullscreen 3D inspection")
            app.act("key", "w=0", "c=Space", "shift=1", "wait=1")
            time.sleep(0.3)
            rec.snap(1.1)
            orbit_3d(-55, 10, steps=8, hold=0.14)
            orbit_3d(55, -10, steps=8, hold=0.14)
            app.act("key", "w=0", "c=Space", "shift=1", "wait=1")
            time.sleep(0.3)
            rec.caption("Press Shift+Space again to return to the unified 5-tab Studio shell")
            rec.snap(1.1)

            # Demonstrate 3D Room registration gizmo dragging!
            app.click(comp + "props_room")
            app.click(comp + "top_view")
            time.sleep(0.3)
            app.click(comp + "registration_mode")
            app.wait(lambda s: s["controls"][comp + "robot_start"]["visible"], "registration panel")
            rec.caption("Room registration: drag the teal robot start pad directly in 3D (synced live with X Y heading)")
            rec.snap(1.2)

            rx, ry, rw, rh = app.control(comp + "canvas")["rect"]
            scale = min(rw / 800.0, rh / 448.0)
            sx = rx + rw * 0.5
            sy = ry + rh * 0.5 + (247.0 - 224.0) * scale
            app.act("mouse", "w=0", "k=down", f"x={sx:.1f}", f"y={sy:.1f}", "wait=1")
            for step_i in range(1, 7):
                frac = step_i / 6.0
                app.act("mouse", "w=0", "k=move", f"x={sx + 55 * frac:.1f}", f"y={sy - 30 * frac:.1f}", "wait=1")
                rec.snap(0.18)
            app.act("mouse", "w=0", "k=up", f"x={sx + 55:.1f}", f"y={sy - 30:.1f}", "wait=1")
            rec.snap(1.0)
            app.click(comp + "undo")
            app.wait(lambda s: s["controls"][comp + "robot_start"]["text"] == "0 0 0", "undo robot drag")
            app.click(comp + "top_view")
            time.sleep(0.25)
            rec.caption("Undo restores robot start (0, 0, 0°) — save Scene revision 2 and click Create task")
            app.click(comp + "save")
            show(comp + "feedback", "Scene revision saved")
            app.wait(lambda s: s["controls"]["aisle_scene.create_bound_task"]["visible"], "Create task button")
            rec.snap(1.8)

            # ================================================================
            # STEP 6: Bind Pickup-and-Place Task & Prepare Nano Controller
            # ================================================================
            app.click("aisle_scene.create_bound_task")
            app.wait(lambda s: s["state"]["page"] == "aisle_task", "Task tab")
            app.wait(lambda s: s["controls"][task + "activate"]["visible"], "Task binding")
            time.sleep(0.5)
            rec.chapter(
                "STEP 6 / 7",
                "Bind Task & Prepare Controller",
                "Bind Red cube → Coffee tabletop with an instruction, then prepare the controller",
            )
            edit_field(task + "bound_instruction", INSTRUCTION)
            rec.snap(1.8)

            app.click(task + "activate")
            show(task + "result", "saved")
            rec.caption("Task bound and content-addressed — click Continue to Controller →")
            rec.snap(1.6)

            app.click(task + "continue_controller")
            show("aisle_task.binding_status", "Living room task")
            rec.caption("Click Use reference to prepare an offline-verified Nano pickup controller")
            rec.snap(1.4)

            app.click("aisle_task.reference")
            rec.caption("Preparing bound controller for Adora Nano…")
            rec.snap(0.8)
            prep = app.wait(
                lambda s: not s["state"]["busy"]
                and (
                    bool(s["state"].get("controller"))
                    or "fail" in (s["state"].get("status") or "").lower()
                ),
                "controller preparation",
                timeout=120,
            )["state"]
            assert prep.get("controller") and prep["controller"].get("bound_task_sha256"), prep
            rec.caption("Controller prepared and linked to Living room task v2 — open Run")
            rec.snap(1.8)

            # ================================================================
            # STEP 7: Live Nexus Physics Simulation & Evidence ReplayScrubber
            # ================================================================
            app.click("tabs.plugin_tab_aisle_run")
            app.wait(lambda s: s["state"]["page"] == "aisle_run", "Run tab")
            time.sleep(0.4)
            rec.chapter(
                "STEP 7 / 7",
                "Run Simulation & Review Evidence",
                "Start Nexus physics simulation — Adora Nano uses onboard RGB to pick and place the cube",
                badge="LIVE UI",
            )
            rec.snap(1.4)

            app.click("aisle_run.start_run")
            app.wait(lambda s: s["state"]["busy"], "Nexus start", timeout=45)
            rec.caption(
                "Live Nexus 3D physics: Nano approaches the red cube, grasps it, and places it on the oak table",
                badge="SIM",
            )
            # Capture live onboard RGB frames continuously throughout Nexus execution,
            # then pace the completed simulation sequence to ~32 s of smooth 24 fps video.
            sim_start = time.monotonic()
            sim_deadline = sim_start + 1200
            sim_first_idx = len(rec.frames)
            last_grab = 0.0
            while time.monotonic() < sim_deadline:
                st = read_ui()
                now = time.monotonic()
                if now - last_grab >= 0.45:
                    rec.snap(0.12)
                    last_grab = now
                if st and not st["state"]["busy"]:
                    break
                time.sleep(0.12)

            sim_wall_s = max(1.0, time.monotonic() - sim_start)
            sim_slice = rec.frames[sim_first_idx:]
            if sim_slice:
                target_sim_s = min(32.0, sim_wall_s)
                # Downsample captured sim frames evenly to ~240 keyframes across ~32s for smooth playback.
                max_sim_frames = max(1, round(target_sim_s * 8))
                if len(sim_slice) > max_sim_frames:
                    keep = [
                        sim_slice[round(i * (len(sim_slice) - 1) / (max_sim_frames - 1))]
                        for i in range(max_sim_frames)
                    ]
                    rec.frames[sim_first_idx:] = keep
                    sim_slice = rec.frames[sim_first_idx:]
                per_frame = target_sim_s / len(sim_slice)
                speed_x = max(1, round(sim_wall_s / target_sim_s))
                sim_badge = f"{speed_x}× SIM" if speed_x > 1 else "LIVE SIM"
                for frame in sim_slice:
                    frame.duration_s = per_frame
                    frame.badge = sim_badge
                rec.elapsed_video_s = sum(f.duration_s for f in rec.frames)

            final_state = app.wait(lambda s: not s["state"]["busy"], "Nexus completion", timeout=60)["state"]
            sim_result = final_state.get("result") or {}
            print("Nexus simulation finished:", json.dumps(sim_result, indent=2)[:800], flush=True)
            rec.caption("Nexus simulation finished — switch to Evidence to inspect outcome and replay", badge="LIVE UI")
            rec.snap(1.5)

            app.click("tabs.plugin_tab_aisle_evidence")
            app.wait(lambda s: s["state"]["page"] == "aisle_evidence", "Evidence tab")
            time.sleep(0.5)
            verdict_text = app.control("aisle_evidence.verdict")["text"]
            rec.caption(
                f"Evidence verdict: {verdict_text} — scrub the recorded trace with the shared ReplayScrubber",
                badge="LIVE UI",
            )
            rec.snap(2.2)

            # Demonstrate interactive ReplayScrubber if trace samples are present.
            scrub_ctl = read_ui()["controls"].get("aisle_evidence.run_scrubber.scrub", {})
            if scrub_ctl.get("visible") and scrub_ctl.get("rect", [0, 0, 0, 0])[2] > 0:
                sx, sy, sw, sh = scrub_ctl["rect"]
                app.act("mouse", "w=0", "k=down", f"x={sx + sw * 0.85:.1f}", f"y={sy + sh * 0.5:.1f}", "wait=1")
                for frac in (0.70, 0.55, 0.40, 0.25):
                    app.act("mouse", "w=0", "k=move", f"x={sx + sw * frac:.1f}", f"y={sy + sh * 0.5:.1f}", "wait=1")
                    rec.snap(0.35)
                app.act("mouse", "w=0", "k=up", f"x={sx + sw * 0.25:.1f}", f"y={sy + sh * 0.5:.1f}", "wait=1")
                rec.snap(0.9)
                for _ in range(3):
                    app.click("aisle_evidence.run_scrubber.forward")
                    rec.snap(0.45)
                rec.caption("Complete workflow verified: room photo → asset photos → 3D scene → bound task → Nexus run")
                rec.snap(2.4)

        video_meta = rec.encode(output, thumb_out=thumb)

    store = session / "state/aisle/survey"
    saved_assets = sorted(str(p.relative_to(store)) for p in (store / "assets").glob("*/*.json"))
    saved_scenes = sorted(str(p.relative_to(store)) for p in (store / "scenes").glob("*/*.json"))
    receipt = dict(
        app="AISLE Studio",
        backend="offscreen",
        capture="Makepad offscreen Metal window grab",
        output=str(output),
        thumbnail=str(thumb),
        photos=[args.room_photo.name, args.asset_photo.name, args.detail_photo.name],
        saved_assets=saved_assets,
        saved_scenes=saved_scenes,
        simulation_outcome=dict(
            task_success=sim_result.get("task_success"),
            physics_ticks=sim_result.get("physics_ticks"),
            wheel_supported_ticks=sim_result.get("wheel_supported_ticks"),
            bound_task_sha256=sim_result.get("bound_task_sha256"),
        ),
        video=video_meta,
    )
    receipt_path.write_text(json.dumps(receipt, indent=2) + "\n")
    print(f"Walkthrough video written: {output} ({video_meta['video_seconds']} s, {video_meta['width']}x{video_meta['height']})")


if __name__ == "__main__":
    main()
