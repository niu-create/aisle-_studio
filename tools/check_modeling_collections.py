"""Move two room objects to a collection and verify visibility, history and saved membership."""

import argparse
import copy
import json
import shutil
from pathlib import Path

from studio_native import NativeStudio


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    for key in ("studio", "remote", "state", "session"):
        cli.add_argument("--" + key, type=Path, required=True)
    cli.add_argument("--backend", choices=["offscreen", "native"], default="offscreen")
    cli.add_argument("--members", nargs=2, default=["Left front island", "Right front island"])
    args = cli.parse_args()
    args.session.mkdir(parents=True, exist_ok=False)
    room = args.session / "state"
    shutil.copytree(args.state, room)
    scenes = room / "aisle/survey/scenes"
    source = max(scenes.glob("*/*.json"), key=lambda p: int(p.stem))
    original = json.loads(source.read_bytes())
    collection = "Workstations"
    assert all(o.get("collection") != collection for o in original["instances"])
    app = NativeStudio(args, args.session)
    pane = "aisle_scene.composer."

    def click(key):
        app.click(pane + key)

    def key(code):
        app.act("key", "w=0", "c=" + code, "wait=1")

    def wait(control, text, field="text"):
        app.wait(lambda s: text in (s["controls"][pane + control].get(field) or ""), text)

    def edit(control, text):
        click(control)
        app.act("key", "w=0", "c=KeyA", "logo=1", "wait=1")
        app.act("text", "w=0", "t=" + text, "wait=1")

    def group_eye():
        x, y, w, _ = app.control(pane + "outliner")["rect"]
        app.act("click", "w=0", f"x={x+w-17}", f"y={y+11}", "wait=1")

    def select_group_row():
        edit("tree_filter", collection)
        count_is(2)

    def count_is(expected):
        app.wait(lambda state: state["controls"][pane + "tree_count"]["text"] == str(expected),
                 f"{expected} matching objects")

    def choose(index):
        click("collection_choices")
        key("Home")
        for _ in range(index):
            key("ArrowDown")
        key("ReturnKey")

    def closed():
        app.wait(lambda s: not s["controls"][pane + "collection_bar"]["visible"], "collection editor closed")

    def open_room():
        app.click("tabs.plugin_tab_aisle_scene")
        wait("header", f"{len(original['instances'])} objects")
        app.wait(lambda s: s["controls"][pane + "canvas"]["rect"][0] == 0
                 and s["controls"][pane + "canvas"]["rect"][2] > 0, "expanded room layout")

    with app.launch():
        open_room()
        click("outliner_options")
        hidden_at_open = app.control(pane + "reveal_objects")["text"]
        hidden_count = next(int(part) for part in hidden_at_open.split() if part.isdecimal())
        for index, expected in [(2, hidden_count), (1, len(original["instances"]) - hidden_count),
                                (0, len(original["instances"]))]:
            click("tree_visibility")
            key("Home")
            for _ in range(index):
                key("ArrowDown")
            key("ReturnKey")
            count_is(expected)
            lab_fixtures = {"Left wall cabinets": 1, "Left wall instrument 1": 1,
                            "Left sample rack 3": 1, "Left sample rack 1": 0,
                            "Left front island": 0, "Right wall cabinets": 0, "Floor and rear wall": 0}
            if index == 2 and lab_fixtures.keys() <= {obj["name"] for obj in original["instances"]}:
                for name, matches in lab_fixtures.items():
                    edit("tree_filter", name)
                    app.wait(lambda s: s["controls"][pane + "tree_count"]["text"] == str(matches), name)
                click("tree_filter")
                app.act("key", "w=0", "c=KeyA", "logo=1", "wait=1")
                key("Backspace")
                count_is(hidden_count)

        x, y, width, _ = app.control(pane + "outliner")["rect"]
        # Exercise the outer edge of the assembly eye with the 50-object scrollbar present.
        app.act("click", "w=0", f"x={x + width - 16}", f"y={y + 11}", "wait=1")
        wait("reveal_objects", f"{len(original['instances'])} hidden")
        click("reveal_objects")
        app.wait(lambda s: not s["controls"][pane + "reveal_objects"]["visible"], "root eye reveals the whole room")
        app.modeling_menu("view", 6)
        wait("reveal_objects", hidden_at_open)
        click("outliner_options")
        app.select_scene_object(args.members[0])
        x0 = app.control(pane + "x")["value"]
        app.modeling_menu("view", 17)
        wait("local_view", "Room view")
        app.scroll_to(pane + "x", pane + "inspector", whole=True)
        edit("x", str(x0 + 0.125))
        key("ReturnKey")
        def wait_x(value):
            app.wait(lambda state: abs(state["controls"][pane+"x"]["value"]-value) < 1e-8, "expected object X")
        wait_x(x0 + 0.125)
        app.select_scene_object(args.members[1])
        wait("local_view", "Local view")
        app.select_scene_object(args.members[0])
        wait_x(x0 + 0.125)
        click("undo")
        wait_x(x0)
        app.modeling_menu("object", 4)
        wait("collection_target", args.members[0])
        click("collection_apply")
        wait("feedback", "printable characters")
        edit("collection_name", collection)
        key("ReturnKey")
        closed()
        app.select_scene_object(args.members[1])
        click("move_collection")
        choose(2)
        wait("collection_choices", collection, "selected_label")
        click("collection_apply")
        closed()
        select_group_row()
        group_eye()
        wait("hide_object", "Show")
        app.select_scene_object(args.members[0])
        wait("hide_object", "Show")
        select_group_row()
        group_eye()
        wait("hide_object", "Hide")
        app.act("grab", "w=0", "out=" + str(args.session / "collection.png"))
        click("undo")
        count_is(1)
        click("redo")
        count_is(2)
        click("save")
        wait("feedback", "Scene revision saved")

    saved = json.loads(max(source.parent.glob("*.json"), key=lambda p: int(p.stem)).read_bytes())
    expected = copy.deepcopy(original["instances"])
    members = [o for o in expected if o["name"] in args.members]
    assert len(members) == 2
    for member in members:
        member["collection"] = collection
    assert saved["instances"] == expected
    with app.launch():
        open_room()
        app.select_scene_object(args.members[0])
        click("move_collection")
        wait("collection_choices", collection, "selected_label")
        choose(1)
        click("collection_apply")
        closed()
        edit("tree_filter", collection)
        count_is(1)
        click("save")
        wait("feedback", "Scene revision saved")
    restored = json.loads(max(source.parent.glob("*.json"), key=lambda p: int(p.stem)).read_bytes())
    members[0 if members[0]["name"] == args.members[0] else 1].pop("collection")
    assert restored["instances"] == expected
    result = dict(collection=collection, members=args.members, original_objects=len(expected),
                  grouped_revision=saved["revision"], reopened_revision=restored["revision"],
                  preserved_all_poses_pins_and_assemblies=True, group_visibility_and_history=True, hidden_and_visible_outliner_filters=True,
                  local_edit_survives_outliner_switch_and_undo=True)
    (args.session / "verification.json").write_text(json.dumps(result, indent=2) + "\n")
    print(json.dumps(result))


if __name__ == "__main__":
    main()
