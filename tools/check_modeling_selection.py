"""Exercise Outliner click-through, Undo, and saved picking in the imported lab."""

import argparse
import copy
import json
import shutil
from pathlib import Path

from studio_native import NativeStudio


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ("studio", "remote", "state", "session"):
        parser.add_argument("--" + name, type=Path, required=True)
    parser.add_argument("--backend", choices=["offscreen", "native"], default="offscreen")
    parser.add_argument("--bench-pixel", type=int, nargs=2, default=[448, 433])
    args = parser.parse_args()
    args.session.mkdir(parents=True, exist_ok=False)
    state = args.session / "state"
    shutil.copytree(args.state, state)
    scenes = state / "aisle/survey/scenes"
    source = max(scenes.glob("*/*.json"), key=lambda p: int(p.stem))
    original = json.loads(source.read_bytes())
    bench = "Left front island"
    floor = "Floor and rear wall"
    pane = "aisle_scene.composer."
    app = NativeStudio(args, args.session)

    def wait_text(field, value):
        app.wait(lambda s: value in (s["controls"][pane + field].get("text") or ""), value)

    def open_room():
        app.click("tabs.plugin_tab_aisle_scene")
        wait_text("header", f"{len(original['instances'])} objects")
        app.click(pane + "outliner_options")
        app.click(pane + "pick_column")
        app.click(pane + "outliner_options")

    def toggle(name, expected):
        app.select_scene_object(name)
        x, y, width, _ = app.control(pane + "outliner")["rect"]
        app.act("click", "w=0", f"x={x + width - 54}", f"y={y + 11}", "wait=1")
        wait_text("feedback", name + (" ignores" if expected else " accepts") + " viewport clicks")

    def pick(expected):
        x, y = args.bench_pixel
        app.act("click", "w=0", f"x={x}", f"y={y}", "wait=1")
        app.wait(lambda s: s["controls"][pane + "selected_name"]["text"] == expected,
                 "viewport picks " + expected)

    def save():
        app.click(pane + "save")
        wait_text("feedback", "Scene revision saved")
        latest = max(source.parent.glob("*.json"), key=lambda p: int(p.stem))
        return json.loads(latest.read_bytes())

    with app.launch():
        open_room()
        app.select_scene_object(floor)
        pick(bench)
        toggle(bench, True)
        pick(floor)
        app.click(pane + "undo")
        pick(bench)
        app.click(pane + "redo")
        pick(floor)
        toggle(floor, True)
        app.act("grab", "w=0", "out=" + str(args.session / "click-through.png"))
        saved = save()

    expected = copy.deepcopy(original["instances"])
    for obj in expected:
        if obj["name"] in (bench, floor):
            obj["viewport_click_through"] = True
    assert expected == saved["instances"]
    with app.launch():
        open_room()
        app.select_scene_object("Right front island")
        pick("Right front island")
        toggle(floor, False)
        pick(floor)
        toggle(bench, False)
        pick(bench)
        restored = save()
    assert restored["instances"] == original["instances"]
    results = dict(bench=bench, underlying=floor, bench_pixel=args.bench_pixel,
                   original_objects=len(expected), saved_revision=saved["revision"],
                   restored_revision=restored["revision"], undo_redo_and_reopen=True,
                   original_poses_mesh_revisions_and_visibility_preserved=True)
    (args.session / "verification.json").write_text(json.dumps(results, indent=2) + "\n")
    print(json.dumps(results))


if __name__ == "__main__":
    main()
