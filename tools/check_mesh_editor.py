"""Exercise native mesh selection, topology, placement, file drop and reopen via Makepad."""

import time
import argparse
import json
import subprocess
from pathlib import Path
from PIL import Image, ImageChops
from studio_native import NativeStudio

PANE = "aisle_scene.composer."


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    for arg in ("studio", "remote", "session"):
        cli.add_argument("--" + arg, type=Path, required=True)
    cli.add_argument("--backend", default="headless", choices=["headless", "offscreen"])
    cli.add_argument("--model", type=Path, help="Also import a local OBJ or GLB")
    cli.add_argument(
        "--bulk",
        action="store_true",
        help="Also place all named parts of a multi-node GLB",
    )
    cli.add_argument(
        "--devhub", type=Path, help="Capture the running editor with Makepad DevHub"
    )
    args = cli.parse_args()
    folder = args.session.resolve()
    folder.mkdir(parents=True, exist_ok=False)
    app = NativeStudio(args, folder)
    root = folder / "state/aisle/survey"
    checks = []

    def show(key, text):
        field = "selected_label" if key in {"doc_name", "mode_switch"} else "text"
        app.wait(
            lambda s: text in (s["controls"].get(PANE + key, {}).get(field) or ""),
            f"{key} to show {text}",
        )

    def click(key):
        if key in {"mesh_run", "center_fold"}:
            app.scroll_to(PANE + key, PANE + "mesh_panel", whole=True)
        app.click(PANE + key)

    def page():
        app.click("tabs.plugin_tab_aisle_scene")
        app.control(PANE + "focus_editor")

    def edit(key, value):
        if key in {"mesh_name", "mesh_value"}:
            app.scroll_to(PANE + key, PANE + "mesh_panel", whole=True)
        if key in {"x", "y", "yaw", "size_x", "size_y", "size_z"}:
            app.scroll_to(PANE + key, PANE + "inspector", whole=True)
        click(key)
        app.act("key", "w=0", "c=KeyA", "logo=1", "wait=1")
        app.act("text", "w=0", "t=" + value, "wait=1")

    def canvas(u, v):
        x, y, w, h = app.control(PANE + "canvas")["rect"]
        scale = min(w / 800, h / 448)
        return [x + w/2 + (u-400)*scale, y + h/2 + (v-224)*scale]

    def drag(u, v, du, dv, *mods):
        for phase, t in [("down", 0), ("move", 0.5), ("move", 1), ("up", 1)]:
            x, y = canvas(u + du * t, v + dv * t)
            app.act("mouse", "w=0", "k=" + phase, f"x={x}", f"y={y}", *mods, "wait=1")

    def point(u, v):
        x, y = canvas(u, v)
        app.act("click", "w=0", f"x={x}", f"y={y}", "wait=1")

    def key(k, *args):
        app.act("key", "w=0", "c=" + k, *args, "wait=1")

    def grab(name):
        if args.backend == "offscreen":
            app.act("grab", "w=0", "out=" + str(folder / (name + ".png")))

    def inspector(key):
        app.scroll_to(PANE + key, PANE + "inspector")

    with app.launch():
        page()
        panel = folder / "two-triangle-panel.obj"
        panel.write_text("v 0 0 0\nv 1 0 0\nv 1 1 0\nv 0 1 0\nf 1 2 3\nf 1 3 4\n")
        app.click(PANE + "canvas", "drop", "path=" + str(panel.resolve()))
        show("mesh_stats", "4 vertices · 2 faces")
        click("faces")
        app.modeling_menu("select", 1)
        app.modeling_menu("component", 3)
        show("mesh_stats", "4 vertices · 1 face")
        show("measure_value", "1.0000 m²")
        click("undo")
        show("mesh_stats", "4 vertices · 2 faces")
        # Pick the two faces again through the viewport selection menu and invoke the shortcut there.
        app.modeling_menu("select", 1)
        px, py = canvas(400, 224)
        app.act("mouse", "w=0", "k=down", "b=2", f"x={px}", f"y={py}", "wait=1")
        app.act("mouse", "w=0", "k=up", "b=2", f"x={px}", f"y={py}", "wait=1")
        key("KeyJ", "alt=1")
        show("mesh_stats", "4 vertices · 1 face")
        show("mesh_selection", "1 selected · Face mode")
        grab("joined-panel")
        click("mesh_cancel")
        show("mode_switch", "Object Mode")
        checks.append("Face menu and Alt J join an imported triangle pair, preserve square metre area and undo together")
        app.modeling_menu("add", 5)
        show("mesh_stats", "8 vertices · 6 faces")
        # The commit and discard controls stay reachable independently of inspector scrolling.
        for control in ("mesh_apply", "mesh_cancel", "file_menu", "view_menu"):
            x, y, w, h = app.control(PANE + control)["rect"]
            assert 0 <= x < x + w <= 1281 and 0 <= y < y + h <= 801, control
        initial_h = app.control(PANE + "canvas")["rect"][3]
        click("focus_editor")
        app.wait(
            lambda s: s["controls"][PANE + "canvas"]["rect"][3]
            > initial_h + 30,
            "fullscreen viewport expand",
        )
        click("focus_editor")
        app.wait(
            lambda s: abs(s["controls"][PANE + "canvas"]["rect"][3] - initial_h) < 5,
            "unified shell restore",
        )
        checks.append(
            "Visible primary actions and reversible expanded viewport at 1280 × 800"
        )
        app.modeling_menu("view", 3)
        click("vertices")
        click("box_select")
        drag(210, 65, 380, 310)
        show("mesh_selection", "4 selected · Vertex mode")
        key("KeyB")
        drag(210, 65, 188, 310, "ctrl=1")
        show("mesh_selection", "2 selected · Vertex mode")
        key("KeyB")
        drag(210, 65, 188, 310, "shift=1")
        show("mesh_selection", "4 selected · Vertex mode")
        app.modeling_menu("select", 5)
        for phase, (u, v) in [("down", (395, 82)), ("move", (600, 367))]:
            px, py = canvas(u, v)
            app.act("mouse", "w=0", "k=" + phase, f"x={px}", f"y={py}", "wait=1")
        grab("box-selection")
        key("Escape")
        app.act("mouse", "w=0", "k=up", f"x={px}", f"y={py}", "wait=1")
        show("mesh_selection", "4 selected · Vertex mode")
        click("faces")
        checks.append("Depth-tested mesh box selection using the shelf, B and Select menu with add, subtract and cancel")
        point(400, 224)
        show("mesh_selection", "1 selected · Face mode")
        show("measure_value", "0.2500 m²")
        key("KeyL", "ctrl=1")
        show("mesh_selection", "6 selected · Face mode")
        app.modeling_menu("select", 4)
        show("mesh_selection", "0 selected · Face mode")
        point(400, 224)
        show("mesh_selection", "1 selected · Face mode")
        click("mesh_model_tab")
        show("properties_title", "Mesh Data Properties")
        show("mesh_extent", " m")
        show("mesh_selection", "1 selected · Face mode")
        app.scroll_to(PANE + "center_x", PANE + "mesh_panel", whole=True)
        grab("mesh-centre-before")
        field = app.control(PANE + "center_x")
        start = field["value"]
        x, y, w, h = field["rect"]
        for phase, offset in [("down", 0), ("move", 8), ("move", 28)]:
            app.act("mouse", "w=0", "k=" + phase, f"x={x+w/2+offset}", f"y={y+h/2}", "wait=1")
        update = app.wait(lambda s: abs(s["controls"][PANE + "center_x"]["value"] - start) > 0.05,
                          f"centre scrub from {start} at {x+w/2:.1f}, {y+h/2:.1f}")
        changed = update["controls"][PANE + "center_x"]["value"]
        grab("mesh-centre-preview")
        app.act("mouse", "w=0", "k=up", f"x={x+w/2+28}", f"y={y+h/2}", "wait=1")
        assert abs(app.control(PANE + "center_x")["value"] - changed) < 1e-8
        click("undo")
        app.wait(lambda s: abs(s["controls"][PANE + "center_x"]["value"] - start) < 1e-8, "undo selection centre")
        grab("mesh-centre-restored")
        if args.backend == "offscreen":
            left, top, width, height = app.control(PANE + "canvas")["rect"]
            crop = tuple(map(round, (left + 67, top + 80, left + width - 68, top + height - 12)))
            def viewport(name):
                with Image.open(folder / ("mesh-centre-" + name + ".png")) as frame:
                    return frame.convert("RGB").crop(crop)
            initial = viewport("before")
            delta = ImageChops.difference(initial, viewport("preview")).convert("L").histogram()
            assert sum(delta[12:]) > 100, "local coordinate preview must move visible geometry"
            assert ImageChops.difference(initial, viewport("restored")).getbbox() is None
        click("mesh_tool_tab")
        show("properties_title", "Tool Settings")
        show("mesh_selection", "1 selected · Face mode")
        checks.append("Scrub a selected face to an absolute local coordinate and undo one gesture")
        def vector(fields, condition=lambda values: True, reason="metric fields"):
            def ready(snapshot):
                controls = snapshot["controls"]
                return all(PANE + key in controls for key in fields) and condition(
                    [controls[PANE + key]["value"] for key in fields])
            controls = app.wait(ready, reason)["controls"]
            return [controls[PANE + key]["value"] for key in fields]

        # The handle shows only the Move tool's axis. With the default Z, the X shaft and the plane
        # pads are absent, and dragging the selected face itself moves it freely on the ground plane.
        centre_fields = ["center_" + k for k in "xyz"]
        before_centre = vector(centre_fields)

        def axis_choice(index):
            x, y, w, h = app.control(PANE + "mesh_axis")["rect"]
            app.act("click", "w=0", f"x={x + w * (index + 0.5) / 4}", f"y={y + h / 2}", "wait=1")

        click("tool_move")
        hx, hy = canvas(418, 206)
        app.act("mouse", "w=0", "k=move", f"x={hx}", f"y={hy}", "wait=1")
        px, py = canvas(423, 226)
        app.act("mouse", "w=0", "k=move", f"x={px}", f"y={py}", "wait=1")
        time.sleep(0.4)
        hint = app.wait(lambda state: True, "state")["controls"].get(PANE + "tool_hint", {}).get("text") or ""
        assert "Move in XY" not in hint and "Move along X" not in hint, hint
        grab("handle-z-only")
        drag(400, 224, 17, -11)
        moved_centre = vector(centre_fields, lambda v: all(v[k] > before_centre[k] + .001 for k in (0, 1)),
                              "face drag to move both face coordinates")
        assert abs(moved_centre[2] - before_centre[2]) < 1e-8
        click("undo")
        app.wait(lambda state: all(abs(state["controls"][PANE+k]["value"] - v) < 1e-8
                                   for k, v in zip(centre_fields, before_centre)), "undo XY face move")
        checks.append("The Z-constrained handle hides X and the plane pads; dragging the face moves it in XY and undoes once")
        # Choosing X shows the red shaft alone. Grab it halfway, with a small vertical deviation.
        axis_choice(0)
        px, py = canvas(423, 226)
        app.act("mouse", "w=0", "k=move", f"x={px}", f"y={py}", "wait=1")
        show("tool_hint", "Move along X")
        grab("handle-x-only")
        drag(423, 226, 21, -4)
        moved = vector(centre_fields, lambda v: v[0] > before_centre[0] + .001, "drag the X shaft")
        assert all(abs(moved[i] - before_centre[i]) < 1e-8 for i in (1, 2))
        click("undo")
        vector(centre_fields, lambda v: all(abs(a-b) < 1e-8 for a, b in zip(v, before_centre)), "undo X shaft move")
        axis_choice(2)
        checks.append("Choosing X shows only its shaft, which constrains movement to X and undoes once")
        # Restore focus to the face after using the toolbar.
        point(400, 224)
        key("KeyE")
        show("mesh_stats", "12 vertices · 10 faces")
        click("undo")
        show("mesh_stats", "8 vertices · 6 faces")
        click("redo")
        show("mesh_stats", "12 vertices · 10 faces")
        checks.append("Depth-picked face, region extrusion, undo and redo")
        click("tool_inset")
        show("mesh_run", "Inset faces")
        app.scroll_to(PANE + "mesh_preview", PANE + "mesh_panel", whole=True)
        px, py, pw, ph = app.control(PANE + "mesh_preview")["rect"]
        preview_xy = [f"x={px+pw/2}", f"y={py+ph/2}"]
        grab("inset-original")
        app.act("mouse", "w=0", "k=down", *preview_xy, "wait=1")
        grab("inset-preview")
        show("mesh_stats", "12 vertices · 10 faces")
        app.act("mouse", "w=0", "k=up", *preview_xy, "wait=1")
        grab("inset-released")
        show("mesh_stats", "12 vertices · 10 faces")
        click("mesh_run")
        grab("inset-applied")
        if args.backend == "offscreen":
            def inset_pixels(stage):
                with Image.open(folder / f"inset-{stage}.png") as im:
                    return im.convert("RGB").crop(crop)
            initial, previewed, released, applied = (inset_pixels(n) for n in ("original", "preview", "released", "applied"))
            assert sum(ImageChops.difference(initial, previewed).convert("L").histogram()[12:]) > 100
            assert ImageChops.difference(initial, released).getbbox() is None
            assert ImageChops.difference(previewed, applied).getbbox() is None
        checks.append("Held inset preview shows the committed mesh and releasing restores the original")
        show("mesh_stats", "16 vertices · 14 faces")
        click("undo")
        show("mesh_stats", "12 vertices · 10 faces")
        app.scroll_to(PANE + "mesh_grip", PANE + "mesh_panel", whole=True)
        gx, gy, gw, gh = app.control(PANE + "mesh_grip")["rect"]
        def scrub(phase, dx, *modifiers):
            nonlocal gx, gy, gw, gh
            if phase == "down":
                gx, gy, gw, gh = app.control(PANE + "mesh_grip")["rect"]
            app.act("mouse", "w=0", "k=" + phase, f"x={gx + gw/2 + dx}", f"y={gy + gh/2}", *modifiers, "wait=1")

        def amount_is(value):
            app.wait(lambda s: s["controls"][PANE + "mesh_value"]["text"] == value,
                     f"tool amount {value} at {gx+gw/2:.1f}, {gy+gh/2:.1f}")

        grab("scrub-start")
        scrub("down", 0)
        scrub("move", 20, "shift=1")
        amount_is("0.12")
        show("mesh_stats", "12 vertices · 10 faces")
        grab("scrub-fine")
        key("Escape")
        scrub("up", 20)
        amount_is("0.1")
        grab("scrub-cancelled")
        scrub("down", 0)
        scrub("move", 18, "ctrl=1")
        amount_is("0.3")
        grab("scrub-snapped")
        scrub("up", 18)
        show("mesh_stats", "16 vertices · 14 faces")
        show("measure_value", "0.1225 m²")
        grab("scrub-committed")
        click("undo")
        show("mesh_stats", "12 vertices · 10 faces")
        show("measure_value", "0.2500 m²")
        grab("scrub-undone")
        if args.backend == "offscreen":
            def scrub_pixels(stage):
                with Image.open(folder / f"scrub-{stage}.png") as im:
                    return im.convert("RGB").crop(crop)
            original, fine, cancelled, snapped, committed, undone = (
                scrub_pixels(stage) for stage in ("start", "fine", "cancelled", "snapped", "committed", "undone")
            )
            assert sum(ImageChops.difference(original, fine).convert("L").histogram()[12:]) > 100
            assert sum(ImageChops.difference(fine, snapped).convert("L").histogram()[12:]) > 100
            assert all(ImageChops.difference(original, im).getbbox() is None for im in (cancelled, undone))
            assert ImageChops.difference(snapped, committed).getbbox() is None
        checks.append("Tool-amount drag previews fine and snapped insets, Escape restores, release commits once, Undo restores")
        click("tool_loop")
        show("mesh_selection", "Edge mode")
        click("tool_bevel")
        show("mesh_selection", "Vertex mode")
        click("tool_extrude")
        show("mesh_selection", "Face mode")
        checks.append("Mesh shelf exposes face, edge and vertex tools and an inset undoes exactly")
        # Each modeling operation keeps its own quantity and unit within the draft.
        click("tool_rotate")
        show("mesh_unit", "°")
        show("mesh_value", "15")
        edit("mesh_value", "32")
        click("tool_scale")
        show("mesh_value", "1")
        show("mesh_unit", "×")
        click("tool_extrude")
        edit("mesh_value", "0.25")
        click("tool_loop")
        show("mesh_value", "0.5")
        click("tool_rotate")
        show("mesh_value", "32")
        click("tool_extrude")
        show("mesh_value", "0.25")
        checks.append("Mesh angles, scale, cut fraction and extrusion distance retain independent values")
        # Reject a malformed amount before pushing a history entry or mutating geometry.
        edit("mesh_value", "invalid")
        click("mesh_run")
        show("feedback", "finite")
        show("mesh_stats", "12 vertices · 10 faces")
        edit("mesh_value", "0.1")
        click("sketch")
        for u, v in ((95, 105), (165, 105), (140, 180)):
            point(u, v)
        app.scroll_to(PANE + "sketch_end", PANE + "mesh_panel", whole=True)
        click("sketch_end")
        show("mesh_stats", "15 vertices · 11 faces")
        click("undo")
        show("mesh_stats", "12 vertices · 10 faces")
        checks.append(
            "Invalid tool input preserves geometry, drawn polygon commits and undoes"
        )
        app.modeling_menu("view", 2)
        grab("mesh-edit")
        if args.devhub:
            cmd = [str(args.devhub), "inspect", f"mac/{app.proc.pid}", "--read-only"]
            status = json.loads(subprocess.check_output(cmd + ["status"], text=True))
            assert status["pid"] == app.proc.pid
            view = json.loads(
                subprocess.check_output(
                    cmd + ["grab", "w=0", "out=" + str(folder / "devhub-mesh.png")],
                    text=True,
                )
            )
            assert (
                view["sz"] == [1280, 800]
                and (folder / "devhub-mesh.png").stat().st_size > 1000
            )
            (folder / "devhub.json").write_text(
                json.dumps({"status": status, "capture": view}, indent=2)
            )
        click("vertices")
        app.modeling_menu("select", 1)
        show("mesh_selection", "12 selected · Vertex mode")
        click("edges")
        app.modeling_menu("select", 1)
        show("mesh_selection", "20 selected · Edge mode")
        click("faces")
        app.modeling_menu("select", 1)
        show("mesh_selection", "10 selected · Face mode")
        app.modeling_menu("view", 3)
        point(400, 224)
        key("KeyA")
        for code in ("KeyS", "KeyZ", "Key1", "Period", "Key5", "ReturnKey"):
            key(code)
        show("feedback", "Scale applied")
        show("mesh_selection", "10 selected · Face mode")
        click("mesh_color_tab")
        click("material_gold")
        click("mesh_run")
        show("feedback", "Tool applied")
        click("mesh_model_tab")
        edit("mesh_name", "Machined pedestal")
        click("mesh_apply")
        show("header", "1 object")
        # A new object starts at the centre of the view, clear of the robot's start pose. The
        # screen-space steps below expect it at the origin, so place it there explicitly.
        assert max(abs(app.control(PANE + k)["value"]) for k in ("x", "y")) > 0.29, "new object overlaps the robot start"
        inspector("x")
        edit("x", "0")
        edit("y", "0")
        key("ReturnKey")
        app.wait(lambda s: all(abs(s["controls"][PANE + k]["value"]) < 1e-9 for k in ("x", "y")), "object at the origin")
        app.modeling_menu("view", 3)
        click("tool_select")
        point(400, 237)
        for code in ("KeyG", "KeyX", "Minus", "Key1", "Period", "Key2", "Key5", "ReturnKey"):
            key(code)
        show("x", "-1.25")
        key("KeyZ", "logo=1")
        show("x", "0")
        key("KeyG")
        key("KeyX")
        grab("before-typed-move")
        pins = {p: p.read_bytes() for p in root.rglob("*.json")}
        key("Key1")
        grab("during-typed-move")
        show("x", "0")
        key("Escape")
        show("feedback", "Transform cancelled")
        show("yaw", "0")
        grab("cancelled-typed-move")
        assert {p: p.read_bytes() for p in root.rglob("*.json")} == pins
        if args.backend == "offscreen":
            x, y, w, h = app.control(PANE + "canvas")["rect"]
            crop = tuple(round(v) for v in (x+w*.12, y+h*.18, x+w*.88, y+h*.85))
            def geometry(name):
                with Image.open(folder / (name+".png")) as image:
                    return image.convert("RGB").crop(crop)
            before = geometry("before-typed-move")
            def changed(name):
                diff = ImageChops.difference(before, geometry(name)).convert("L")
                return sum(diff.histogram()[12:])
            moved = changed("during-typed-move")
            restored = changed("cancelled-typed-move")
            assert moved > 150 and restored < moved * .05, (moved, restored)
            checks.append(f"Typed move visibly changed {moved} viewport pixels before commit, with {restored} changed after cancellation")

        for code in ("KeyR", "KeyZ", "Key4", "Key5", "ReturnKey"):
            key(code)
        show("yaw", "45")
        key("KeyZ", "logo=1")
        show("yaw", "0")
        checks.append("Viewport keyboard entry moves by -1.25 m, rotates 45 degrees, cancels and undoes")
        edit("size_x", "0.75")
        key("ReturnKey")
        show("size_x", "0.75")
        show("size_z", "0.9")
        def pedestal_extents():
            for file in (root / "assets").glob("*/*.json"):
                document = json.loads(file.read_bytes())
                if document["name"] == "Machined pedestal":
                    vertices = document["mesh"]["vertices"]
                    yield tuple(round(max(v[i] for v in vertices) - min(v[i] for v in vertices), 6) for i in range(3))
        assert {(0.5, 0.5, 0.9), (0.75, 0.5, 0.9)} <= set(pedestal_extents())
        click("undo")
        show("size_x", "0.5")
        checks.append("Resizing in local metres preserves height and undoes as one scene edit")
        click("tool_select")
        start_xy = [app.control(PANE + axis)["value"] for axis in ("x", "y")]
        drag(400, 237, 24, 9)
        app.wait(lambda s: any(abs(s["controls"][PANE + axis]["value"] - initial) > 0.03
                               for axis, initial in zip(("x", "y"), start_xy)), "default Select body drag")
        click("undo")
        app.wait(lambda s: all(abs(s["controls"][PANE + axis]["value"] - initial) < 1e-8
                               for axis, initial in zip(("x", "y"), start_xy)), "undo body drag")
        checks.append("Select tool moves an object by its visible body and Undo restores its pose")
        object_fields = list("xyz")
        for view, label, axes in [(7, "Front", (0, 2)), (8, "Right", (1, 2))]:
            app.modeling_menu("view", view)
            show("viewport_context", label)
            original_pose = vector(object_fields)
            # Start on the solid body away from coloured arrows and pads.
            drag(391, 220, 16, -12)
            new_pose = vector(object_fields, lambda v: all(abs(v[k] - original_pose[k]) > .05 for k in axes),
                              label + " drag to update both coordinates")
            delta = [a - b for a, b in zip(new_pose, original_pose)]
            assert all(abs(delta[k]) > .05 for k in axes) and abs(delta[3-sum(axes)]) < 1e-8, (label, delta)
            click("undo")
            app.wait(lambda state: all(abs(state["controls"][PANE+k]["value"] - v) < 1e-8
                                       for k, v in zip(object_fields, original_pose)), "undo " + label + " drag")
        app.modeling_menu("view", 3)
        show("viewport_context", "Top")
        checks.append("Front and Right object drags follow their visible drafting grids and preserve depth")

        click("tool_rotate")
        drag(400, 237, 30, 0)
        app.wait(lambda s: abs(s["controls"][PANE + "yaw"]["value"] - 18) < 1, "direct yaw drag")
        click("undo")
        show("yaw", "0")
        click("tool_scale")
        drag(400, 237, 24, 0)
        show("feedback", "Mesh applied")
        click("undo")
        app.wait(lambda s: all(abs(s["controls"][PANE + "size_" + axis]["value"] - initial) < 1e-7
                               for axis, initial in zip("xyz", (0.5, 0.5, 0.9))), "undo uniform resize")
        checks.append("Viewport rotation and scaling commit independently and undo")
        dimensions = [app.control(PANE + "size_" + axis)["value"] for axis in "xyz"]
        drag(438, 247, 19, 0)
        app.wait(lambda s: all(abs(s["controls"][PANE + "size_" + axis]["value"] - original * factor) < 0.006
                               for axis, original, factor in zip("xyz", dimensions, (1.5, 1, 1))), "resize only local X using its square")
        click("undo")
        app.wait(lambda s: all(abs(s["controls"][PANE + "size_" + axis]["value"] - original) < 1e-8
                               for axis, original in zip("xyz", dimensions)), "undo resize handle")
        checks.append("Scale X square resizes one dimension with the other two preserved")
        click("grid_lock")
        click("tool_move")
        drag(438, 247, 19, 0)
        show("x", "0.2")
        click("undo")
        show("x", "0")
        click("grid_lock")
        app.modeling_menu("view", 3)
        checks.append("Scene X handle moves by 0.2 m on the 10 cm grid and undoes")
        inspector("mesh_edit")
        left, top, width, height = app.control(PANE + "mesh_edit")["rect"]
        assert width > 170 and height >= 26, "the full geometry row should open the instance mesh"
        app.act("click", "w=0", f"x={left+width-14}", f"y={top+height/2}", "wait=1")
        show("mesh_target", "Scene instance")
        show("mesh_apply", "Done")
        click("mesh_apply")
        show("viewport_context", "Machined pedestal")
        checks.append("Geometry properties open the pinned instance mesh and return to the same object")


        inspector("x")
        edit("x", "1.2")
        edit("y", "0.6")
        edit("yaw", "30")
        key("ReturnKey")
        app.show_scene_library()
        edit("scene_name", "Mesh workshop")
        click("save")
        show("feedback", "Scene revision saved")
        checks.append("Component selection modes and numeric scene placement")
        p = next(root.glob("scenes/*/1.json"))
        scene = json.loads(p.read_text())
        obj = scene["instances"][0]
        assert obj["position_m"] == [1.2, 0.6, 0.0] and obj["yaw_deg"] == 30
        asset = json.loads(
            (root / "assets" / obj["asset"]["id"] / "1.json").read_bytes()
        )
        assert (
            len(asset["mesh"]["faces"]) == 10
            and len(asset["geometry"]["tessellation"]["triangles"]) == 20
        )
        zs = [p[2] for p in asset["mesh"]["vertices"]]
        assert abs(max(zs)-min(zs)-0.9) < 1e-7
        checks.append("Typed S Z 1.5 scales the selected mesh from 0.60 to 0.90 metres on disk")
        assert all(face["color"] == [200, 153, 75] for face in asset["mesh"]["faces"])
        checks.append("Material properties apply and persist face colors on the authored mesh")
        checks.append(
            "Immutable geometry, derived triangulation and instance pose on disk"
        )
        grab("placed")
    with app.launch():
        page()
        show("doc_name", "Mesh workshop")
        app.modeling_menu("object", 1)
        show("mesh_stats", "12 vertices · 10 faces")
        show("mesh_apply", "Done")
        click("mesh_apply")
        if args.model:
            app.click(
                PANE + "canvas",
                "drop",
                "path=" + str(args.model.resolve()),
            )
            app.wait(
                lambda s: s["controls"][PANE + "mesh_stats"]["visible"]
                and "vertices" in s["controls"][PANE + "mesh_stats"]["text"],
                "mesh file import",
            )
            # Edit the imported geometry itself; offset a vertex, preserving topology.
            click("vertices")
            app.modeling_menu("select", 1)
            click("mesh_run")
            show("feedback", "Tool applied")
            grab("imported")
            click("mesh_apply")
            show("header", "2 objects")
            click("save")
            show("feedback", "Scene revision saved")
            doc = json.loads((p.parent / "2.json").read_text())
            assert len(doc["instances"]) == 2
            checks.append(
                "Imported model edited through native file drop and saved in the scene"
            )
        if args.bulk:
            app.click(
                PANE + "canvas",
                "drop",
                "path=" + str(args.model.resolve()),
            )
            click("place_parts")
            show("feedback", "named parts at their file coordinates")
            click("save")
            show("feedback", "Scene revision saved")
            imported = json.loads((p.parent / "3.json").read_text())["instances"][2:]
            assert (
                len(imported) > 1
                and len({tuple(o["position_m"]) for o in imported}) > 1
            )
            assert all(
                (root / "assets" / o["asset"]["id"] / "1.json").is_file()
                for o in imported
            )
            checks.append(
                f"Placed {len(imported)} independently editable nodes at imported positions"
            )
        click("duplicate")
        # Rotation X applies a tilt to the instance mesh and returns to 0°.
        inspector("tilt_x")
        edit("tilt_x", "35")
        key("ReturnKey")
        show("feedback", "applied to the mesh")
        click("undo")
        click("redo")
        click("save")
        show("feedback", "Scene revision saved")
        latest = max(p.parent.glob("*.json"), key=lambda record: int(record.stem))
        updated = json.loads(latest.read_bytes())
        assert updated["instances"][0] == obj
        duplicate = updated["instances"][-1]
        source = updated["instances"][-2]
        assert duplicate["id"] != source["id"] and duplicate["asset"] != source["asset"]
        checks.append(
            "Duplicate, rotate an instance about its local X axis, undo and redo"
        )
        # A new duplicate initially shares an identical pinned mesh. Scaling one
        # instance must preserve the other object's file and saved placement.
        click("duplicate")
        show("header", f"{len(updated['instances']) + 1} objects")
        inspector("scale_x")
        edit("scale_x", "1.5")
        key("ReturnKey")
        show("feedback", "Mesh applied")
        click("save")
        show("feedback", "Scene revision saved")
        latest = max(p.parent.glob("*.json"), key=lambda record: int(record.stem))
        instances = json.loads(latest.read_bytes())["instances"]
        assert instances[:-1] == updated["instances"]
        clone = instances[-1]
        assert clone["id"] != duplicate["id"] and clone["asset"] != duplicate["asset"]
        def x_extent(pin):
            asset_file = root / "assets" / pin["id"] / f"{pin['revision']}.json"
            xs = [point[0] for point in json.loads(asset_file.read_bytes())["mesh"]["vertices"]]
            return max(xs) - min(xs)
        assert abs(x_extent(clone["asset"]) / x_extent(duplicate["asset"]) - 1.5) < 1e-5
        checks.append("Scaling a duplicate by 1.5 preserves the original instance, pin and geometry")
        checks.append("Reopened pinned mesh in a fresh application process")
    (folder / "verification.json").write_text(json.dumps(checks, indent=2))
    print(json.dumps(checks, indent=2))


if __name__ == "__main__":
    main()
