"""Exercise catalog thumbnails, independent mesh revisions and placement in a copied room."""
import argparse
import hashlib
import json
import shutil
from pathlib import Path

from PIL import Image, ImageChops, ImageFilter
from studio_native import NativeStudio

PANE = "aisle_scene.composer."


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    for flag in ("studio", "remote", "session", "state"):
        cli.add_argument("--" + flag, required=True, type=Path)
    cli.add_argument("--backend", choices=("native", "offscreen"), default="offscreen")
    cli.add_argument("--asset", default="Right front island")
    args = cli.parse_args()
    args.session.mkdir(parents=True, exist_ok=False)
    shutil.copytree(args.state, args.session / "state")
    root = args.session / "state/aisle/survey"
    stored = max(root.glob("scenes/*/*.json"), key=lambda f: int(f.stem))
    before = json.loads(stored.read_bytes())
    pin = next(i["asset"] for i in before["instances"] if i["name"] == args.asset)
    original = root / "assets" / pin["id"] / f"{pin['revision']}.json"

    def digest(path):
        return hashlib.sha256(path.read_bytes()).hexdigest()

    initial_asset = digest(original)
    scenes = {f: digest(f) for f in stored.parent.glob("*.json")}
    app = NativeStudio(args, args.session)

    def click(key):
        app.click(PANE + key)

    def visible_text(key, value, field="text"):
        app.wait(lambda s: value in (s["controls"].get(PANE + key, {}).get(field) or ""), value)

    def filter_assets(value):
        click("asset_filter")
        app.act("key", "w=0", "c=KeyA", "logo=1", "wait=1")
        app.act("text", "w=0", "t=" + value, "wait=1")

    def screenshot(stem):
        path = args.session / (stem + ".png")
        app.act("grab", "w=0", "out=" + str(path))
        return path

    with app.launch():
        app.click("tabs.plugin_tab_aisle_scene")
        visible_text("header", f"{len(before['instances'])} objects")
        visible_text("focus_editor", "Studio")
        app.wait(lambda s: s["controls"][PANE + "canvas"]["rect"][0] == 0
                 and s["controls"][PANE + "canvas"]["rect"][2] > 0, "expanded workspace layout")
        click("props_asset")
        app.control(PANE + "asset_grid")
        screenshot("asset-library")
        filter_assets("zz-no-library-match")
        visible_text("asset_count", "0 assets")
        app.control(PANE + "asset_empty")
        filter_assets(args.asset)
        visible_text("asset_count", "1 asset")
        x, y, w, h = app.control(PANE + "asset_grid")["rect"]
        start = (x + w / 8, y + min(40, h / 2))
        app.act("click", "w=0", f"x={start[0]}", f"y={start[1]}", "wait=1")
        visible_text("palette", args.asset, "selected_label")
        filtered = screenshot("asset-filtered")
        sx, _, sw, _ = app.control(PANE + "side")["rect"]
        with Image.open(filtered) as frame:
            scale = frame.width / (sx + sw)
            bounds = (x + 10, y + 8, x + w / 4 - 12, y + 63)
            tile = frame.convert("RGB").crop(tuple(round(n * scale) for n in bounds))
            bright_pixels = sum(occur for occur, rgb in tile.getcolors(tile.width * tile.height) if sum(rgb) > 380)
            assert bright_pixels > 45, ("missing thumbnail geometry", bright_pixels)
        app.scroll_to(PANE + "edit_library_asset", PANE + "inspector", whole=True)
        click("edit_library_asset")
        visible_text("mode_switch", "Edit Mode", "selected_label")
        visible_text("mesh_target", "Library asset")
        visible_text("viewport_context", args.asset)
        click("faces")
        app.modeling_menu("select", 1)
        click("mesh_color_tab")
        app.scroll_to(PANE + "material_gold", PANE + "mesh_panel", whole=True)
        click("material_gold")
        app.scroll_to(PANE + "mesh_run", PANE + "mesh_panel", whole=True)
        click("mesh_run")
        visible_text("feedback", "Tool applied")
        screenshot("asset-material")
        for field, value in (("finish_roughness", "0.18"), ("finish_metallic", "0.92")):
            app.scroll_to(PANE + field, PANE + "mesh_panel", whole=True)
            click(field)
            app.act("key", "w=0", "c=KeyA", "logo=1", "wait=1")
            app.act("text", "w=0", "t=" + value, "wait=1")
            app.act("key", "w=0", "c=ReturnKey", "wait=1")
            app.wait(lambda s: abs(s["controls"][PANE + field]["value"] - float(value)) < .001, field)
        app.scroll_to(PANE + "apply_finish", PANE + "mesh_panel", whole=True)
        click("apply_finish")
        visible_text("feedback", "Surface finish applied")
        screenshot("asset-polished")
        visible_text("mesh_apply", "Save asset")
        click("mesh_apply")
        visible_text("feedback", "library revision")
        visible_text("mode_switch", "Object Mode", "selected_label")
        assert scenes == {f: digest(f) for f in stored.parent.glob("*.json")}
        assert digest(original) == initial_asset
        newest = max(original.parent.glob("*.json"), key=lambda f: int(f.stem))
        saved = json.loads(newest.read_bytes())
        assert saved["id"] == pin["id"] and saved["revision"] == pin["revision"] + 1
        assert {tuple(face["color"]) for face in saved["mesh"]["faces"]} == {(200, 153, 75)}
        assert all(abs(face["finish"]["roughness"] - .18) < .001
                   and abs(face["finish"]["metallic"] - .92) < .001 for face in saved["mesh"]["faces"])
        visible_text("selected_asset_info", f"Revision {saved['revision']}")
        x, y, w, h = app.control(PANE + "asset_grid")["rect"]
        start = (x + w / 8, y + min(40, h / 2))
        x, y, w, h = app.control(PANE + "canvas")["rect"]
        end = (x + w * 0.48, y + h * 0.7)
        def drag_preview():
            for phase, t in [("down", 0), ("move", .25), ("move", .65), ("move", 1)]:
                px, py = [a + (b - a) * t for a, b in zip(start, end)]
                app.act("mouse", "w=0", "k=" + phase, f"x={px}", f"y={py}", "wait=1")
            visible_text("feedback", "Release to place")

        def viewport_image(stem):
            with Image.open(screenshot(stem)) as frame:
                side = app.control(PANE + "side")["rect"]
                ratio = frame.width / (side[0] + side[2])
                return frame.convert("RGB").crop(tuple(round(i * ratio) for i in (x, y+42, x+w-65, y+h-5)))

        empty = viewport_image("asset-before-preview")
        drag_preview()
        preview = viewport_image("asset-in-position")
        # A bounding box can change many pixels. Require a filled patch at least
        # seven pixels across after eroding the difference mask.
        difference = ImageChops.difference(empty, preview).convert("L").point(lambda v: 255 if v > 12 else 0)
        fill_pixels = difference.filter(ImageFilter.MinFilter(7)).histogram()[255]
        assert fill_pixels > 50, ("missing filled placement preview", fill_pixels)
        app.act("key", "w=0", "c=Escape", "wait=1")
        app.act("mouse", "w=0", "k=up", f"x={end[0]}", f"y={end[1]}", "wait=1")
        visible_text("header", f"{len(before['instances'])} objects")
        restored = viewport_image("asset-preview-canceled")
        assert ImageChops.difference(empty, restored).getbbox() is None, "placement preview remained after Escape"
        assert all(digest(f) == value for f, value in scenes.items())
        drag_preview()
        app.act("mouse", "w=0", "k=up", f"x={end[0]}", f"y={end[1]}", "wait=1")
        visible_text("header", f"{len(before['instances']) + 1} objects")
        screenshot("asset-placed")
        click("save")
        visible_text("feedback", "Scene revision saved")
        revised = max(stored.parent.glob("*.json"), key=lambda f: int(f.stem))
        after = json.loads(revised.read_bytes())
        assert after["instances"][:-1] == before["instances"]
        placed = after["instances"][-1]
        assert placed["asset"] == {"id": saved["id"], "revision": saved["revision"]}
        assert placed["position_m"][2] == 0
        assert digest(original) == initial_asset
    result = dict(asset=args.asset, original_asset_sha256=initial_asset, new_revision=saved["revision"],
                  original_instances_preserved=len(before["instances"]), placed=placed,
                  edited_faces=len(saved["mesh"]["faces"]), preview_interior_pixels=fill_pixels,
                  canceled_preview_restored_view=True, color=[200, 153, 75],
                  finish=saved["mesh"]["faces"][0]["finish"])
    (args.session / "verification.json").write_text(json.dumps(result, indent=2) + "\n")
    print(json.dumps(result, indent=2))


if __name__ == "__main__":
    main()
