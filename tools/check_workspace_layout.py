"""Measure rendered button text on Studio pages and their secondary views."""

import argparse
import json
import os
from pathlib import Path

from studio_native import NativeStudio


VIEWS = {
    "robot": ["robot_mode", "joint_mode", "cameras_mode", "hardware_mode"],
    "scene": ["composer_mode", "asset_mode", "conditions_mode"],
    "task": ["task_controller", "select_scene", "skill_mode"],
    "run": ["local_run", "experiment_mode"],
    "evidence": ["trial_mode", "ev_mode", "evaluation_mode", "qa_mode", "device_mode"],
}


def measure(controls, page, width):
    checked, issues = {}, {}
    for path, control in controls.items():
        if not path.startswith((f"aisle_{page}.", "tabs.")):
            continue
        bounds, ink = control["rect"], control.get("label_rect")
        if not control["visible"] or not ink or min(ink[2:]) <= 0:
            continue
        x, y, w, h = bounds
        left, top, visible_width, visible_height = control["visible_rect"]
        if min(w, h, visible_width, visible_height) <= 0:
            continue
        # Scroll containers can clip rows vertically. Only rows with a visible
        # centre belong to this view. Test horizontal clipping independently.
        if not top <= y + h / 2 <= top + visible_height:
            continue
        u, v, tw, th = ink
        edges = [
            u - x,
            v - y,
            x + w - u - tw,
            y + h - v - th,
            u - max(0, left),
            min(width, left + visible_width) - u - tw,
        ]
        checked[path] = control["text"]
        if min(edges) < -1.5:
            issues[path] = dict(
                text=control["text"],
                bounds=bounds,
                glyphs=ink,
                visible=control["visible_rect"],
                overrun=round(-min(edges), 2),
            )
    return checked, issues


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ("studio", "remote", "session"):
        parser.add_argument("--" + name, required=True, type=Path)
    args = parser.parse_args()
    args.backend = "offscreen"
    os.environ["DOROBOT_UX_BUTTON_LAYOUT"] = "1"
    folder = args.session.resolve()
    folder.mkdir(parents=True, exist_ok=False)
    app = NativeStudio(args, folder)
    results = []
    with app.launch():
        app.control("tabs.plugin_tab_aisle_robot")
        for width, height in (
            (800, 640),
            (900, 700),
            (1024, 768),
            (1280, 800),
            (1440, 900),
        ):
            app.act(
                "window",
                "k=resize",
                "w=0",
                f"width={width}",
                f"height={height}",
                "wait=1",
            )
            for page, modes in VIEWS.items():
                app.click("tabs.plugin_tab_aisle_" + page)
                prefix = "aisle_" + page + "."
                nav = app.wait(lambda s: s["state"]["page"] == "aisle_" + page)[
                    "controls"
                ]["tabs.plugin_tab_aisle_scene"]
                assert nav["visible"] and nav["rect"][2] > 0, (
                    page,
                    width,
                    "top navigation bar must stay visible by default",
                )
                for mode in modes:
                    app.click(prefix + mode)
                    if page == "task":
                        panel = {
                            "select_scene": "project_task",
                            "task_controller": "row",
                            "skill_mode": "skill_panel",
                        }[mode]
                        app.wait(
                            lambda s: all(
                                s["controls"][prefix + n]["visible"] == (n == panel)
                                for n in ("row", "skill_panel", "project_task")
                            ),
                            panel,
                        )
                    image = f"{page}-{mode}-{width}.png"
                    app.act("grab", "w=0", "out=" + str(folder / image))
                    state = app.wait(lambda s: s["state"]["page"] == "aisle_" + page)
                    checked, issues = measure(state["buttons"], page, width)
                    label = state["controls"][prefix + mode]["text"]
                    assert label in checked.values(), (
                        mode,
                        width,
                        "active tab was not drawn",
                    )
                    results.append(
                        dict(
                            size=[width, height],
                            page=page,
                            view=mode,
                            image=image,
                            buttons=checked,
                            issues=issues,
                        )
                    )
                    (folder / "layout.json").write_text(
                        json.dumps(results, indent=2) + "\n"
                    )
        pane = "aisle_scene.composer."
        app.click("tabs.plugin_tab_aisle_scene")
        app.click("aisle_scene.composer_mode")
        if not app.control(pane + "focus_editor")["text"].startswith("‹"):
            app.click(pane + "focus_editor")
        app.modeling_menu("add", 5)
        app.click(pane + "mesh_model_tab")
        app.scroll_to(pane + "mesh_name", pane + "mesh_panel", whole=True)
        name = "South laboratory preparation table with an adjustable steel frame and integrated storage"
        app.click(pane + "mesh_name")
        app.act("key", "w=0", "c=KeyA", "logo=1", "wait=1")
        app.act("text", "w=0", "t=" + name, "wait=1")
        app.click(pane + "mesh_apply")
        app.wait(
            lambda s: s["controls"][pane + "selected_name"]["text"] == name,
            "full saved object name",
        )
        for width, height in (
            (800, 640),
            (900, 700),
            (1024, 768),
            (1280, 800),
            (1440, 900),
        ):
            app.act(
                "window",
                "k=resize",
                "w=0",
                f"width={width}",
                f"height={height}",
                "wait=1",
            )
            for view in ("outliner", "edit-tools"):
                if view == "edit-tools":
                    app.modeling_menu("object", 1)
                    app.click(pane + "mesh_tool_tab")
                image = f"scene-{view}-{width}.png"
                app.act("grab", "w=0", "out=" + str(folder / image))
                state = app.wait(lambda s: s["state"]["page"] == "aisle_scene")
                checked, issues = measure(state["buttons"], "scene", width)
                assert name in checked.values(), (
                    "Outliner did not expose the full object name"
                )
                controls = state["controls"]
                # Reserve the compass and navigation handles along the right of the viewport.
                x, _, w, _ = controls[pane + "canvas"]["rect"]
                ink_x, _, ink_w, _ = controls[pane + "viewport_context"]["text_ink"]
                assert ink_x + ink_w <= x + w - 90, (
                    "viewport readout covers the compass",
                    width,
                )
                if width == 800 and view == "outliner":
                    app.modeling_menu("view", 17)
                    app.wait(
                        lambda s: "Local"
                        in s["controls"][pane + "viewport_context"]["text"],
                        "isolate using View",
                    )
                    app.modeling_menu("view", 17)
                    app.wait(
                        lambda s: "Local"
                        not in s["controls"][pane + "viewport_context"]["text"],
                        "restore using View",
                    )
                results.append(
                    dict(
                        size=[width, height],
                        page="scene",
                        view=view,
                        image=image,
                        buttons=checked,
                        issues=issues,
                    )
                )
                if view == "edit-tools":
                    app.click(pane + "mesh_apply")
        (folder / "layout.json").write_text(json.dumps(results, indent=2) + "\n")
        app.act("window", "k=resize", "w=0", "width=800", "height=640", "wait=1")
        app.modeling_menu("add", 5)
        app.click(pane + "mesh_tool_tab")
        compact = []
        for index in range(19):
            app.scroll_to(pane + "mesh_tools", pane + "mesh_panel", whole=True)
            app.click(pane + "mesh_tools")
            for code in ["Home", *(["ArrowDown"] * index), "ReturnKey"]:
                app.act("key", "w=0", "c=" + code, "wait=1")
            app.scroll_to(pane + "mesh_run", pane + "mesh_panel", whole=True)
            app.act("grab", "w=0", "out=" + str(folder / f"compact-tool-{index}.png"))
            state = app.wait(lambda s: bool(s["controls"][pane + "mesh_tools"]["selected_label"]))
            tool = state["controls"][pane + "mesh_tools"]["selected_label"]
            buttons, issues = measure(state["buttons"], "scene", 800)
            compact.append({"tool": tool, "buttons": buttons, "issues": issues})
            if tool == "Paint faces":
                app.click(pane + "mesh_tool_tab")
        (folder / "compact-tools.json").write_text(json.dumps(compact, indent=2) + "\n")
        assert len({row["tool"] for row in compact}) == len(compact)
        assert not any(row["issues"] for row in compact), [row for row in compact if row["issues"]]
    errors = [
        (r["size"], r["view"], key, value["text"], value["overrun"])
        for r in results
        for key, value in r["issues"].items()
    ]
    print(
        f"{len(results)} views, {sum(len(r['buttons']) for r in results)} rendered button labels, {len(errors)} overruns"
    )
    for error in errors:
        print(*error)
    if errors:
        raise SystemExit(1)


if __name__ == "__main__":
    main()
