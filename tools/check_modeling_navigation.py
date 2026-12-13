"""Exercise the GPU modeling viewport on an isolated copy of a surveyed room."""

import argparse
import json
import math
import shutil
import time
from pathlib import Path

from PIL import Image, ImageChops
from studio_native import NativeStudio

PANE = "aisle_scene.composer."


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    for flag in ("studio", "remote", "session", "state"):
        cli.add_argument("--" + flag, required=True, type=Path)
    cli.add_argument("--object", required=True)
    cli.add_argument("--backend", default="offscreen", choices=("offscreen", "native"))
    args = cli.parse_args()
    args.session.mkdir(parents=True, exist_ok=False)
    shutil.copytree(args.state, args.session / "state")
    app = NativeStudio(args, args.session)
    checks = {}

    def click(key):
        app.click(PANE + key)

    def key(code):
        app.act("key", "w=0", "c=" + code, "wait=1")

    def capture(name):
        path = args.session / (name + ".png")
        app.act("grab", "w=0", "out=" + str(path))
        x, y, w, h = app.control(PANE + "canvas")["rect"]
        with Image.open(path) as im:
            sx, _, sw, _ = app.control(PANE + "side")["rect"]
            scale = im.width / (sx + sw)
            bounds = (x + 8, y + 32, x + w - 70, y + h - 10)
            return im.convert("RGB").crop(tuple(round(k * scale) for k in bounds))

    def difference(before, after):
        diff = ImageChops.difference(before, after).convert("L").histogram()
        return round(sum(diff[12:]) / sum(diff), 4)

    def mouse(phase, u, v, *mods):
        x, y, w, h = app.control(PANE + "canvas")["rect"]
        app.act(
            "mouse",
            "w=0",
            "k=" + phase,
            f"x={x + w * u}",
            f"y={y + h * v}",
            *mods,
            "wait=1",
        )

    def drag(*mods):
        for phase, t in (
            ("down", 0),
            ("move", 0.33),
            ("move", 0.66),
            ("move", 1),
            ("up", 1),
        ):
            mouse(phase, 0.5 + 0.11 * t, 0.49 + 0.07 * t, "b=2", *mods)

    def assert_changed(label, before, after):
        fraction = difference(before, after)
        assert fraction > 0.015, (label, fraction)
        checks[label] = {"fraction_of_viewport_pixels_changed": fraction}

    def resize(grip, pane, dimension, change):
        left, top, width, height = app.control(PANE + grip)["rect"]
        start = [left + width / 2, top + height / 2]
        before = app.control(PANE + pane)["rect"][dimension + 2]
        for phase, t in [("down", 0), ("move", 0.5), ("move", 1), ("up", 1)]:
            p = start.copy()
            p[dimension] += change * t
            app.act("mouse", "w=0", "k=" + phase, f"x={p[0]}", f"y={p[1]}", "wait=1")
        after = app.control(PANE + pane)["rect"][dimension + 2]
        assert abs(abs(after - before) - abs(change)) <= 2, (
            pane,
            before,
            after,
            change,
        )
        return after

    def wait_text(name, text):
        app.wait(
            lambda s: text
            in (
                s["controls"][PANE + name][
                    "selected_label" if name == "mode_switch" else "text"
                ]
                or ""
            ),
            name + " " + text,
        )

    with app.launch():
        app.click("tabs.plugin_tab_aisle_scene")
        app.control(PANE + "canvas")
        app.wait(lambda s: int(s["controls"][PANE + "tree_count"]["text"] or "0") > 0
                 and bool(s["controls"][PANE + "selected_name"]["text"]), "loaded room and initial selection")
        app.select_scene_object(args.object)
        click("tree_filter")
        app.act("key", "w=0", "c=KeyA", "logo=1", "wait=1")
        key("Backspace")
        wait_text("viewport_context", args.object)
        checks["Outliner and viewport selection"] = args.object
        resize("side_grip", "side", 0, -36)
        resize("side_grip", "side", 0, 36)
        resize("tree_grip", "outliner", 1, 31)
        resize("tree_grip", "outliner", 1, -31)
        checks["Resizable Outliner and Properties regions"] = True
        def axes_across():
            axes = [app.control(PANE + key)["rect"] for key in ("x", "y", "z")]
            return all(abs(axis[1] - axes[0][1]) < 1 for axis in axes) and axes[2][0] > axes[1][0] > axes[0][0]
        assert axes_across(), "standard inspector should place X, Y and Z on one line"
        resize("side_grip", "side", 0, 45)
        axes = [app.control(PANE + k)["rect"] for k in ("x", "y", "z")]
        assert axes[2][1] > axes[1][1] > axes[0][1], "narrow inspector stacks all three axes"
        resize("side_grip", "side", 0, -45)
        assert axes_across()
        checks["Coordinate fields switch between a triplet and a vertical stack when the inspector is resized"] = True
        wait_text("viewport_context", "Perspective")
        before = capture("object")
        click("flat_shading")
        flat = capture("flat-materials")
        assert_changed("Flat material color versus studio light", before, flat)
        click("solid_shading")
        assert difference(before, capture("studio-light")) < 0.005
        app.modeling_menu("view", 13)
        plain = capture("without-shadows")
        shadow_fraction = difference(before, plain)
        assert shadow_fraction > 0.0007, ("missing cast shadows", shadow_fraction)
        app.modeling_menu("view", 13)
        assert difference(before, capture("with-shadows")) < 0.005
        checks["Cast shadows on room geometry"] = {"changed_fraction": shadow_fraction}
        app.modeling_menu("view", 14)
        grid_fraction = difference(before, capture("without-floor-grid"))
        assert grid_fraction > 0.0003, ("missing metric floor grid", grid_fraction)
        app.modeling_menu("view", 14)
        assert difference(before, capture("with-floor-grid")) < 0.005
        checks["Toggle metric guides on the room floor"] = {"changed_fraction": grid_fraction}
        app.modeling_menu("view", 12)
        wait_text("viewport_context", "Orthographic")
        orthographic = capture("room-orthographic")
        assert_changed("Perspective versus orthographic room", before, orthographic)
        app.modeling_menu("view", 12)
        wait_text("viewport_context", "Perspective")
        assert difference(before, capture("room-perspective")) < 0.005
        app.modeling_menu("select", 4)
        enclosed = capture("full-room")
        assert difference(before, enclosed) > 0.05, (
            "revealing the enclosing room did not change the view"
        )
        app.modeling_menu("view", 6)
        cutaway = capture("cutaway")
        assert difference(before, cutaway) < 0.005, (
            "room cutaway did not restore the original shell"
        )
        checks["Reversible architectural cutaway"] = True
        click("wire_overlay")
        wire = capture("wire-overlay")
        assert difference(before, wire) > 0.001, (
            "wire overlay did not change visible surface edges"
        )
        checks["GPU wire overlay"] = True
        click("wire_overlay")
        click("hide_object")
        hidden = capture("hidden")
        wait_text("hide_object", "Show")
        # One bench occupies only a small fraction of a 50-object room. Measure
        # its changed pixels and require the complete viewport to restore below.
        changed = int(difference(before, hidden) * before.width * before.height)
        assert changed > 64, ("visible geometry removed", changed)
        checks["Hide selected object"] = {"changed_pixels": changed}
        click("hide_object")
        restored = capture("restored")
        assert difference(before, restored) < 0.005
        app.modeling_menu("view", 17)
        wait_text("local_view", "Room view")
        wait_text("viewport_context", "Local")
        local = capture("isolated-object")
        assert_changed("Local view frames the selected object", restored, local)
        click("hide_object")
        empty = capture("isolated-hidden")
        def bright_centre(image):
            w, h = image.size
            return sum(image.crop((w//4,h//4,3*w//4,3*h//4)).convert("L").histogram()[115:])
        assert bright_centre(local) > 1000 and bright_centre(empty) < 10, "only the isolated mesh can remain in the viewport"
        click("hide_object")
        drag()
        key("Slash")
        wait_text("local_view", "Local view")
        room = capture("room-after-local-view")
        assert difference(restored, room) < 0.005, "restore the saved room camera and its cutaway"
        checks["Local view excludes other room meshes and restores the original camera after orbit"] = True
        drag()
        orbited = capture("orbited")
        assert_changed("Middle-drag orbit", restored, orbited)
        drag("shift=1")
        panned = capture("panned")
        assert_changed("Shift-middle-drag pan", orbited, panned)
        mouse("scroll", 0.5, 0.5, "dx=0", "dy=-80")
        zoomed = capture("zoomed")
        assert_changed("Wheel zoom", panned, zoomed)
        key("KeyF")
        framed = capture("framed")
        assert_changed("Frame selection", zoomed, framed)
        for code, region in [("KeyT", "tool_shelf"), ("KeyN", "side")]:
            key(code)
            app.wait(
                lambda s: not s["controls"][PANE + region]["visible"],
                region + " hidden",
            )
            key(code)
            app.control(PANE + region)
        key("Tab")
        wait_text("mode_switch", "Edit Mode")
        click("faces")
        # Select an actual visible polygon in the isolated asset.
        for u, v in [(0.5, 0.5), (0.49, 0.46), (0.53, 0.53), (0.45, 0.47)]:
            x, y, w, h = app.control(PANE + "canvas")["rect"]
            app.act("click", "w=0", f"x={x + w * u}", f"y={y + h * v}", "wait=1")
            if "1 selected" in app.control(PANE + "mesh_selection")["text"]:
                break
        wait_text("mesh_selection", "1 selected")
        wait_text("mesh_target", "Scene instance")
        capture("edit")
        click("selection_fold")
        app.wait(lambda state: not state["controls"][PANE + "selection_details"]["visible"],
                 "collapse selection measurements")
        wait_text("selection_fold", "(1)")
        assert app.control(PANE + "mesh_tools")["selected_label"] == "Move"
        click("selection_fold")
        wait_text("mesh_selection", "1 selected")
        checks["Collapse and reopen selection measurements without changing the active tool"] = True
        key("F3")
        palette = lambda state: state["controls"][PANE + "tool_search"]["palette"]
        app.wait(lambda state: palette(state)["open"], "F3 opens mesh tool search")
        app.act("text", "w=0", "t=loop cut", "wait=1")
        app.wait(lambda state: palette(state)["highlighted"] == "Loop cut", "find loop cut")
        capture("search-mesh-tool")
        key("ReturnKey")
        app.wait(lambda state: state["controls"][PANE + "mesh_tools"]["selected_label"] == "Loop cut", "loop cut settings")
        wait_text("mesh_selection", "Edge mode")
        key("F3")
        app.act("text", "w=0", "t=export mesh", "wait=1")
        app.wait(lambda state: palette(state)["highlighted"] == "Export mesh", "find mesh export in Edit Mode")
        key("Escape")
        click("find_tool")
        app.act("text", "w=0", "t=qqq", "wait=1")
        key("ReturnKey")
        app.wait(lambda state: palette(state)["open"] and palette(state)["matches"] == 0, "empty search preserves tool")
        key("Escape")
        app.wait(lambda state: not palette(state)["open"], "Escape dismisses search")
        click("tool_rotate")
        app.wait(lambda state: state["controls"][PANE + "mesh_tools"]["selected_label"] == "Rotate", "shelf and inspector agree")
        checks["Search mesh tools with F3, cancel empty search and sync inspector"] = True
        click("mesh_model_tab")
        wait_text("properties_title", "Mesh Data Properties")
        wait_text("mesh_extent", " m")
        capture("mesh-data-properties")
        click("mesh_tool_tab")
        app.wait(lambda state: state["controls"][PANE + "mesh_tools"]["selected_label"] == "Rotate", "data inspection preserves active operation")
        click("mesh_color_tab")
        wait_text("properties_title", "Material Properties")
        wait_text("mesh_run", "Paint faces")
        click("mesh_tool_tab")
        wait_text("properties_title", "Tool Settings")
        app.wait(lambda state: state["controls"][PANE + "mesh_tools"]["selected_label"] == "Rotate", "restore tool after using face materials")
        checks["Tool, mesh data and material contexts preserve previous modeling tool"] = True
        wait_text("mesh_apply", "Done")
        click("tool_move")
        click("faces")
        x, y, w, h = app.control(PANE + "canvas")["rect"]
        for u, v in [(0.5, 0.5), (0.49, 0.46), (0.53, 0.53), (0.45, 0.47)]:
            app.act("click", "w=0", f"x={x + w * u}", f"y={y + h * v}", "wait=1")
            if "1 selected" in app.control(PANE + "mesh_selection")["text"]:
                break
        wait_text("mesh_selection", "1 selected")
        # The status bar counts the selection against the mesh, and the Median also reads in room
        # coordinates for a placed object. Typing a room X moves the face by the same amount here,
        # because this island is not rotated, and one Undo restores it.
        wait_text("header", "Faces 1/")
        app.scroll_to(PANE + "world_x", PANE + "mesh_panel", whole=True)
        local = [app.control(PANE + "center_" + k)["value"] for k in "xyz"]
        room = [app.control(PANE + "world_" + k)["value"] for k in "xyz"]
        assert abs(room[2] - local[2]) < 1e-6, (local, room)
        click("world_x")
        app.act("key", "w=0", "c=KeyA", "logo=1", "wait=1")
        app.act("text", "w=0", f"t={room[0] + 0.1:.4f}", "wait=1")
        app.act("key", "w=0", "c=ReturnKey", "wait=1")
        app.wait(lambda s: abs(s["controls"][PANE + "center_x"]["value"] - (local[0] + 0.1)) < 1e-4,
                 "room-coordinate median moves the face")
        click("undo")
        app.wait(lambda s: abs(s["controls"][PANE + "center_x"]["value"] - local[0]) < 1e-9, "undo room median")
        checks["Status bar statistics and a room-coordinate Median that moves the selection and undoes"] = True
        click("mesh_run")
        wait_text("mesh_apply", "Apply mesh")
        capture("edit-pending")
        if args.backend == "offscreen":
            for width, height in [(800, 640), (900, 700), (1024, 768), (1200, 768), (1440, 900), (1280, 800)]:
                app.act("window", "k=resize", "w=0", f"width={width}", f"height={height}", "wait=1")
                state = app.wait(lambda s: abs(sum(s["controls"][PANE+"side"]["rect"][::2])-width) < 2,
                                 f"resize to {width}")
                # One header row carries the document, mode, viewport menus and view options. A
                # narrow window wraps the later groups onto a second line rather than clipping them.
                # The wrap is measured from the drawn header, so it settles one frame after a resize.
                header_ids = ("focus_editor", "redo", "find_tool", "component_menu")
                state = app.wait(lambda s: all(
                    s["controls"][PANE + k]["rect"][0] + s["controls"][PANE + k]["rect"][2] <= width
                    for k in header_ids), f"header to settle at {width}")
                controls = state["controls"]
                buttons = tuple(k for k in ("solid_shading", "flat_shading") if controls[PANE + k]["rect"][2] > 0)
                names = ("focus_editor", "file_menu", "doc_name", "mode_switch", "mesh_apply", "mesh_cancel",
                         "vertices", "edges", "faces", "view_menu", "select_menu", "mesh_menu", "component_menu",
                         "find_tool", *buttons, "undo", "redo")
                rects = [controls[PANE + k]["rect"] for k in names]
                assert all(w > 0 and x >= 0 and x + w <= width for x, _, w, _ in rects), (width, rects)
                for i, a in enumerate(rects):
                    for b in rects[i + 1:]:
                        overlap = min(a[0] + a[2], b[0] + b[2]) - max(a[0], b[0])
                        assert overlap <= 1 or min(a[1] + a[3], b[1] + b[3]) - max(a[1], b[1]) <= 1, (width, a, b)
                mode, apply = rects[3:5]
                assert apply[0] - (mode[0] + mode[2]) <= 10, (width, "mesh action separated from mode")
                canvas_top = controls[PANE + "canvas"]["rect"][1]
                assert max(y + h for _, y, _, h in rects) <= canvas_top, (width, "header overlaps the viewport")
                centres = [y + h / 2 for _, y, _, h in rects]
                if width >= 1200:
                    assert max(centres) - min(centres) < 2, (width, "header should be a single row", rects)
            checks["Document actions and viewport menus share one header row, wrapping only below 1200 pixels"] = True
        click("undo")
        wait_text("mesh_apply", "Done")
        app.wait(lambda s: not s["controls"][PANE + "mesh_cancel"]["visible"], "clean mesh has no discard action")
        checks["Apply and discard follow geometry changes and Undo restores clean state"] = True
        app.modeling_menu("view", 6)
        wait_text("viewport_context", "Front")
        front = capture("mesh-front")
        app.modeling_menu("view", 7)
        wait_text("viewport_context", "Right")
        side_view = capture("mesh-right")
        assert_changed("Orthographic front and right", front, side_view)
        app.modeling_menu("view", 3)
        wait_text("viewport_context", "Top")
        x, y, w, h = app.control(PANE + "canvas")["rect"]
        app.act("click", "w=0", f"x={x + w - 45}", f"y={y + 45}", "wait=1")
        wait_text("viewport_context", "Bottom")
        app.modeling_menu("view", 8)
        wait_text("viewport_context", "Back")
        app.act("click", "w=0", f"x={x + w - 45}", f"y={y + 45}", "wait=1")
        wait_text("viewport_context", "Front")
        checks["Axis compass and opposite cardinal views"] = True
        key("Tab")
        wait_text("mode_switch", "Object Mode")
        click("mode_switch")
        key("End")
        key("ReturnKey")
        wait_text("mode_switch", "Edit Mode")
        click("mode_switch")
        key("Home")
        key("ReturnKey")
        wait_text("mode_switch", "Object Mode")
        key("F3")
        app.act("text", "w=0", "t=save scene", "wait=1")
        app.wait(lambda state: palette(state)["highlighted"] == "Save scene", "find scene save in Object Mode")
        key("Escape")
        click("find_tool")
        app.act("text", "w=0", "t=top view", "wait=1")
        key("ReturnKey")
        wait_text("viewport_context", "Top")
        checks["Find and run a scene view command"] = True
        checks["Direct mode selector"] = True
        checks["Tab/T/N and mesh face selection"] = True
        app.select_scene_object(args.object)
        x, y, _, _ = app.control(PANE + "outliner")["rect"]
        app.act("click", "w=0", f"x={x + 14}", f"y={y + 11}", "wait=1")
        capture("mesh-datablock")
        app.act("click", "w=0", f"x={x + 100}", f"y={y + 34}", "wait=1")
        wait_text("mode_switch", "Edit Mode")
        wait_text("viewport_context", args.object)
        x, y, _, _ = app.control(PANE + "outliner")["rect"]
        app.act("click", "w=0", f"x={x + 100}", f"y={y + 34}", "wait=1")
        wait_text("properties_title", "Mesh Data Properties")
        click("mesh_apply")
        wait_text("mode_switch", "Object Mode")
        checks["Expand an Outliner object and edit its pinned mesh"] = args.object
        def scrub(control, *, cancel=False):
            app.scroll_to(PANE + control, PANE + "inspector", whole=True)
            field = app.control(PANE + control)
            start = field["value"]
            x, y, w, h = field["rect"]
            x, y = x + w / 2, y + h / 2
            before = capture("before-" + control)
            for phase, offset in [("down", 0), ("move", 6), ("move", 46)]:
                app.act("mouse", "w=0", "k=" + phase, f"x={x + offset}", f"y={y}", "wait=1")
            expected = start + 0.4
            app.wait(lambda snap: math.isclose(snap["controls"][PANE + control]["value"], expected), "live scrub")
            preview = capture("scrub-" + control)
            # At this point the pointer is still held down. Record actual moving pixels.
            delta = difference(before, preview)
            assert delta > 0.0003, (control, delta)
            if cancel:
                key("Escape")
            app.act("mouse", "w=0", "k=up", f"x={x + 46}", f"y={y}", "wait=1")
            if not cancel:
                click("undo")
            app.wait(lambda snap: math.isclose(snap["controls"][PANE + control]["value"], start), "scrub restored")
            assert difference(before, capture("restored-" + control)) < 0.005
            return {"initial": start, "preview": expected, "changed_fraction": delta}

        checks["Scrub location and undo one gesture"] = scrub("x")
        catalog = args.session / "state/aisle/survey/assets"
        pins = set(catalog.glob("*/*.json"))
        checks["Cancel dimension scrub"] = scrub("size_x", cancel=True)
        assert set(catalog.glob("*/*.json")) == pins
        checks["Resize by dragging a dimension and undo"] = scrub("size_x")
        assert len(set(catalog.glob("*/*.json")) - pins) == 1
        for handle, delta in [("nav_zoom", (0, -38)), ("tool_pan", (36, 17)), ("tool_orbit", (35, 23))]:
            x, y, w, h = app.control(PANE + handle)["rect"]
            x, y = x + w / 2, y + h / 2
            previous = capture("before-handle-" + handle)
            for phase, fraction in [("down", 0), ("move", 0.3), ("move", 1), ("up", 1)]:
                app.act("mouse", "w=0", "k=" + phase, f"x={x + fraction * delta[0]}",
                        f"y={y + fraction * delta[1]}", "wait=1")
            assert_changed("Drag navigation handle " + handle, previous, capture("after-handle-" + handle))
        width = app.control(PANE + "tool_shelf")["rect"][2]
        click("shelf_labels")
        wait_text("tool_rotate", "Rotate")
        app.wait(lambda state: state["controls"][PANE+"tool_shelf"]["rect"][2] > width + 50, "expand the tool shelf")
        capture("wide-tool-shelf")
        click("shelf_labels")
        app.wait(lambda state: state["controls"][PANE+"tool_shelf"]["rect"][2] == width, "collapse the named shelf to its original width")
        checks["Compact icon shelf expands to named tools and collapses"] = True
        # Begin inside the column that a full-height tool rail would cover.
        x, y, _, h = app.control(PANE + "canvas")["rect"]
        left, top, shelf_width, shelf_height = app.control(PANE + "tool_shelf")["rect"]
        start_x, start_y = left + shelf_width / 2, top + shelf_height + 24
        assert x <= start_x and start_y + 45 < y + h
        before = capture("below-tools-before")
        for phase, distance in (("down", 0), ("move", 18), ("move", 40), ("up", 40)):
            app.act("mouse", "w=0", "k=" + phase, "b=2", f"x={start_x + distance}",
                    f"y={start_y + distance}", "wait=1")
        assert_changed("Orbit from exposed viewport below the tool shelf", before, capture("below-tools-after"))
    assert "[E] plugins/aisle/src/scene_editor/" not in (args.session / "app.log").read_text(), "native workspace reported an error"
    (args.session / "verification.json").write_text(json.dumps(checks, indent=2) + "\n")
    print(json.dumps(checks, indent=2))


if __name__ == "__main__":
    main()
