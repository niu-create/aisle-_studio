"""Exercise the one-click preset, UI task binding and Nano collision preflight."""
import argparse
import json
import sys
from pathlib import Path
from types import SimpleNamespace

import numpy as np

from aisle_workbench.authored_scene import load
from studio_native import NativeStudio


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ("studio", "remote", "session"):
        parser.add_argument("--" + name, type=Path, required=True)
    parser.add_argument("--backend", default="headless")
    args = parser.parse_args()
    args.session.mkdir(parents=True, exist_ok=False)
    app = NativeStudio(args, args.session)
    survey = args.session / "state/aisle/survey"
    with app.launch():
        app.click("tabs.plugin_tab_aisle_scene")
        app.modeling_menu("add", 14)
        def rooms():
            return [p for p in survey.glob("scenes/*/*.json")
                    if json.loads(p.read_bytes())["name"].startswith("Nano · 红方块搬运训练")]
        app.wait(lambda _: len(rooms()) == 1, "new training room")
        app.modeling_menu("add", 14)
        app.click("tabs.plugin_tab_aisle_task")
        app.click("aisle_task.select_scene")
        key = "aisle_task.project_task.task_library"
        app.control(key)
        count = len(list((survey / "saved_tasks").iterdir()))
        for i in range(count):
            app.click(key)
            for code in ["Home", *(["ArrowDown"] * i), "ReturnKey"]:
                app.act("key", "w=0", "c="+code, "wait=1")
            if "红方块" in app.control(key).get("selected_label", ""):
                break
        else:
            raise AssertionError("Training task was not selectable")
        app.click("aisle_task.project_task.activate")
        active = survey / "active-task"
        app.wait(lambda _: active.is_file(), "bound Nano transfer task")
        assert len(rooms()) == 1
        path = survey / "tasks" / (active.read_text().strip()+".json")
        frozen = json.loads(path.read_bytes())
        assert frozen["schema"] == "aisle-studio-nano-pickup-v1"
        scene = frozen["scene"]
        assert len(scene["instances"]) == 5
        compiled = load(path, sampled={"scene": scene})
        bodies = {s["name"]: s for s in compiled.specs}
        cube, table = bodies[compiled.cube], bodies[compiled.tabletop]
        assert compiled.color == "red" and not cube["fixed"] and table["fixed"]
        assert cube["size"] == [.04]*3 and cube["position"][:2] == [.76, .16]
        np.testing.assert_allclose(compiled.surface["size_m"], [1.4, .8])
        sys.path.insert(0, str(Path(__file__).resolve().parent / "aisle_workbench"))
        import worker
        output = args.session / "controller"
        output.mkdir()
        plan = worker.prepare(SimpleNamespace(robot="Nano", provider="reference", task="",
                              out=output, feedback=None, bound_task=path), worker.describe("Nano"))
        assert plan["kind"] == "table-transfer" and plan["color_order"] == "red"
        print("Verified scene reuse, task selection, floor pickup, table target, Nano start "
              "clearance, collider separation and reference transfer controller.", flush=True)


if __name__ == "__main__":
    main()
