"""Exercise the viewport's contextual commands with physical mouse and keyboard events."""
import argparse
import json
from pathlib import Path

from studio_native import NativeStudio

PANE = "aisle_scene.composer."


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    for flag in ("studio", "remote", "session"):
        cli.add_argument("--" + flag, type=Path, required=True)
    cli.add_argument("--backend", choices=("native", "offscreen", "headless"), default="offscreen")
    args = cli.parse_args()
    args.session.mkdir(parents=True, exist_ok=False)
    app = NativeStudio(args, args.session)
    checks = []

    def rect(name):
        return app.control(PANE + name)["rect"]

    def wait_field(name, field, value):
        app.wait(lambda s: s["controls"].get(PANE + name, {}).get(field) == value, name + " = " + str(value))

    def point(u, v, button):
        x, y, w, h = rect("canvas")
        for phase in ("down", "up"):
            app.act("mouse", "k=" + phase, "w=0", "b=" + str(button),
                    f"x={x + w * u}", f"y={y + h * v}", "wait=1")

    def popup(u, v, title):
        point(u, v, 1)
        wait_field("context_popup", "visible", True)
        wait_field("context_title", "text", title)
        x, y, w, h = rect("canvas")
        px, py, pw, ph = rect("context_popup")
        assert x <= px < px + pw <= x + w + 1 and y <= py < py + ph <= y + h + 1, (rect("canvas"), rect("context_popup"))

    def capture(name):
        if args.backend != "headless":
            app.act("grab", "w=0", "out=" + str(args.session / (name + ".png")))

    def key(code):
        app.act("key", "w=0", "c=" + code, "wait=1")

    with app.launch():
        app.click("tabs.plugin_tab_aisle_scene")
        app.act("window", "k=resize", "w=0", "width=800", "height=640", "wait=1")
        app.wait(lambda snapshot: abs(sum(snapshot["controls"][PANE + "side"]["rect"][::2]) - 800) <= 1,
                 "800-pixel window after resize")
        popup(.98, .96, "Scene")
        wait_field("context_a", "text", "Add cube")
        wait_field("context_e", "visible", False)
        capture("context-background")
        app.click(PANE + "context_a")
        wait_field("mode_switch", "selected_label", "Edit Mode")
        app.click(PANE + "mesh_apply")
        wait_field("mode_switch", "selected_label", "Object Mode")
        name = "South laboratory preparation table with adjustable instrument shelves and a detachable frame"
        app.click(PANE + "selected_name")
        app.act("key", "w=0", "c=KeyA", "logo=1", "wait=1")
        app.act("text", "w=0", "t=" + name, "wait=1")
        key("ReturnKey")
        wait_field("selected_name", "text", name)
        app.modeling_menu("view", 1)
        popup(.50, .50, name)
        wait_field("context_c", "text", "Duplicate")
        title = app.control(PANE + "context_title")
        tx, _, tw, _ = title["text_ink"]
        px, _, pw, _ = rect("context_popup")
        assert tw > 0 and px <= tx and tx + tw <= px + pw, (title, rect("context_popup"))
        capture("context-object")
        key("ArrowDown")
        key("ArrowDown")
        key("ReturnKey")
        app.wait(lambda s: s["controls"][PANE + "tree_count"]["text"] == "2", "two objects after Duplicate")
        app.click(PANE + "undo")
        app.wait(lambda s: s["controls"][PANE + "tree_count"]["text"] == "1", "undo duplicate")
        checks.append("Right-click empty space to add a cube, then duplicate the picked object using the keyboard and undo.")
        popup(.50, .50, name)
        key("ReturnKey")
        wait_field("mode_switch", "selected_label", "Edit Mode")
        popup(.50, .50, "Mesh tools")
        capture("context-mesh")
        x, y, w, h = rect("context_b")
        app.act("mouse", "w=0", "k=move", f"x={x+w/2}", f"y={y+h/2}", "wait=1")
        key("ReturnKey")
        wait_field("mesh_tools", "selected_label", "Inset faces")
        popup(.98, .96, "Mesh tools")
        key("End")
        key("Escape")
        wait_field("context_popup", "visible", False)
        wait_field("mesh_tools", "selected_label", "Inset faces")
        popup(.98, .96, "Mesh tools")
        point(.35, .26, 0)
        wait_field("context_popup", "visible", False)
        wait_field("mesh_apply", "text", "Done")
        checks.append("Choose an Edit Mode operation at the pointer. Escape and outside click preserve the clean draft.")
        checks.append("All three menu types fit inside the viewport at 800 × 640, including at its lower-right corner. A long object name fits inside the title.")
    (args.session / "verification.json").write_text(json.dumps({"backend": args.backend, "checks": checks}, indent=2))


if __name__ == "__main__":
    main()
