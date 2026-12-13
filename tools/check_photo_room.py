"""Build four editable room parts from an actual photo using native Studio controls."""

import argparse
import json
import re
from pathlib import Path

from studio_native import NativeStudio


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    for key in ["studio", "remote", "photo", "session"]:
        cli.add_argument("--" + key, type=Path, required=True)
    cli.add_argument("--backend", choices=["offscreen", "native", "headless"], default="offscreen")
    args = cli.parse_args()
    args.session.mkdir(parents=True, exist_ok=False)
    app = NativeStudio(args, args.session)
    pane = "aisle_scene.composer."

    def click(key):
        app.click(pane + key)

    def wait_text(key, text):
        app.wait(lambda s: text in (s["controls"][pane + key].get("text") or ""), text)

    def mark(u, v):
        x, y, w, h = app.control(pane + "photo_source.video_area.frame_image")["rect"]
        app.act("click", "w=0", f"x={x + w*u}", f"y={y + h*v}", "wait=1")

    def edit(key, value):
        click(key)
        app.act("key", "w=0", "c=KeyA", "logo=1", "wait=1")
        app.act("text", "w=0", "t=" + value, "wait=1")

    def grab(name):
        if args.backend != "headless":
            app.act("grab", "w=0", "out=" + str(args.session / (name + ".png")))

    def upload():
        app.click(pane + "canvas", "drop", "path=" + str(args.photo.resolve()))
        wait_text("photo_instruction", "upper-left")

    with app.launch():
        app.click("tabs.plugin_tab_aisle_scene")
        app.control(pane + "focus_editor")
        upload()
        mark(.37, .40)
        click("photo_cancel")
        wait_text("header", "0 objects")
        upload()
        for u, v in [(.37, .40), (.65, .38), (.66, .57), (.65, .38)]:
            mark(u, v)
        wait_text("photo_instruction", "Undo the last corner")
        app.wait(lambda s: s["controls"][pane + "photo_place"]["enabled"] is False, "reject crossed wall")
        click("photo_back")
        mark(.36, .56)
        wait_text("photo_instruction", "Rectified wall preview")
        edit("photo_width", "10")
        edit("photo_depth", "14.5")
        edit("photo_height", "0")
        click("photo_place")
        wait_text("photo_error", "positive")
        edit("photo_height", "3.3")
        app.act("key", "w=0", "c=ReturnKey", "wait=1")
        grab("photo-reference")
        click("photo_place")
        wait_text("header", "4 objects")
        click("undo")
        wait_text("header", "0 objects")
        click("redo")
        wait_text("header", "4 objects")
        app.modeling_menu("file", 3)  # File > Save scene (Open scene file… now sits above it)
        wait_text("feedback", "Scene revision saved")
        grab("photo-room")
        app.show_scene_library()
    store = args.session / "state/aisle/survey"
    scene = json.loads(next((store / "scenes").glob("*/*.json")).read_bytes())
    assert scene["room_m"] == [10., 14.5]
    objects = {obj["name"]: obj for obj in scene["instances"]}
    assert set(objects) == {"Floor", "Left wall", "Right wall", "Rear wall"}
    assets = {}
    for name, obj in objects.items():
        pin = obj["asset"]
        assets[name] = json.loads((store / "assets" / pin["id"] / f"{pin['revision']}.json").read_bytes())
        assert assets[name]["mesh"]["faces"]
    wall = assets["Rear wall"]
    source_id, annotation = next(iter(wall["photos"].items()))
    assert (store / "photos" / source_id / "photo.json").is_file() and len(annotation["outline"]) == 4
    colors = len({tuple(f["color"]) for f in wall["mesh"]["faces"]})
    assert colors > 1
    assert abs(objects["Floor"]["position_m"][2] + .08) < 1e-9
    assert len({i["assembly"] for i in objects.values()}) == 1
    with app.launch():
        app.click("tabs.plugin_tab_aisle_scene")
        wait_text("header", "4 objects")
        app.select_scene_object("Rear wall")
        app.modeling_menu("object", 1)
        app.wait(lambda s: s["controls"][pane + "mode_switch"]["selected_label"] == "Edit Mode", "open wall mesh")
        grab("editable-wall")
        app.modeling_menu("view", 6)
        click("faces")
        click("box_select")
        x, y, w, h = app.control(pane + "canvas")["rect"]
        for phase, u, v in [("down", .45, .45), ("move", .58, .58), ("up", .58, .58)]:
            app.act("mouse", "w=0", "k=" + phase, f"x={x+u*w}", f"y={y+v*h}", "wait=1")
        def selected_count(state):
            match = re.search(r"(\d+) selected · Face mode", state["controls"][pane + "mesh_selection"]["text"])
            return int(match.group(1)) if match else 0
        state = app.wait(lambda s: 1 < selected_count(s) < len(wall["mesh"]["faces"]), "select a local group of rear-wall faces")
        selected_faces = selected_count(state)
        wait_text("mesh_apply", "Done")
        grab("wall-box-selected")
        click("mesh_apply")
        wait_text("header", "4 objects")
    result = dict(room_m=scene["room_m"], height_m=3.3, parts=list(objects),
                  wall_faces=len(wall["mesh"]["faces"]), wall_colors=colors, source_photo=source_id,
                  validated_corner_order=True, cancelled_draft_preserved_scene=True,
                  undo_and_redo=True, reopened_for_mesh_editing=True, box_selected_faces=selected_faces)
    (args.session / "verification.json").write_text(json.dumps(result, indent=2) + "\n")
    print(json.dumps(result))


if __name__ == "__main__":
    main()
