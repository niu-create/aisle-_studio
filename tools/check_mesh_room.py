"""Import a named GLB room with native controls and run G1 in its saved geometry."""

import argparse
import json
import sys
from pathlib import Path
from studio_native import NativeStudio, ROOT


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ("studio", "remote", "session", "model"):
        parser.add_argument("--" + name, type=Path, required=True)
    parser.add_argument(
        "--backend", choices=["headless", "offscreen"], default="offscreen"
    )
    args = parser.parse_args()
    folder = args.session.resolve()
    folder.mkdir(parents=True, exist_ok=False)
    app = NativeStudio(args, folder)
    pane = "aisle_scene.composer."
    with app.launch():
        app.click("tabs.plugin_tab_aisle_scene")
        app.control(pane + "focus_editor")
        app.click(
            pane + "canvas",
            "drop",
            "path=" + str(args.model.resolve()),
        )
        app.click(pane + "place_parts")
        app.wait(
            lambda s: "named parts at their file coordinates"
            in s["controls"][pane + "feedback"]["text"],
            "GLB layout",
            90,
        )
        app.click(pane + "focus_editor")
        app.click(pane + "scene_name")
        app.act("key", "w=0", "c=KeyA", "logo=1", "wait=1")
        app.act("text", "w=0", "t=" + args.model.stem + " · mesh workshop", "wait=1")
        app.click(pane + "save")
        app.wait(
            lambda s: "Scene revision saved" in s["controls"][pane + "feedback"]["text"]
        )
        app.click(pane + "props_room")
        app.scroll_to(pane + "section_view", pane + "inspector", whole=True)
        app.click(pane + "section_view")
        app.click(pane + "focus_editor")
        if args.backend == "offscreen":
            app.act("grab", "w=0", "out=" + str(folder / "Lab section.png"))
            app.modeling_menu("view", 3)
            app.act("grab", "w=0", "out=" + str(folder / "Lab plan.png"))
            app.modeling_menu("object", 1)
            app.act("grab", "w=0", "out=" + str(folder / "Asset editor.png"))
    root = folder / "state/aisle/survey"
    scene = json.loads(next(root.glob("scenes/*/1.json")).read_bytes())
    assets = [json.loads(p.read_bytes()) for p in root.glob("assets/*/1.json")]
    assert len(scene["instances"]) > 1 and all(
        i["assembly"] for i in scene["instances"]
    )
    sys.path.insert(0, str(ROOT / "tools/aisle_workbench"))
    from authored_scene import load
    from g1_stand import simulate
    from worker import save, digest
    from aisle.sim import nexus_backend as nexus

    standing = dict(
        joint="left_shoulder_pitch_joint",
        delta_rad=0.1,
        impact=dict(mass_kg=0.25, speed_m_s=1.2, lateral_m=0.0),
    )
    task_path = folder / "nexus-scene.json"
    save(
        task_path,
        dict(
            schema="aisle-studio-g1-standing-v1",
            robot="G1",
            scene=scene,
            assets=assets,
            standing=standing,
        ),
    )
    compiled = load(task_path)
    out = folder / "g1-nexus"
    out.mkdir()
    robot = ROOT / "data/g1/g1.urdf"
    save(
        out / "source.json",
        dict(
            adapter=nexus.__name__,
            backend=nexus._ensure_nexus().backend_name,
            scene_sha256=compiled.sha256,
            robot_sha256=digest(robot),
        ),
    )
    result = simulate(
        out,
        robot,
        standing,
        impact=True,
        parameters=standing["impact"],
        authored=compiled,
    )
    save(out / "result.json", result)
    print(
        json.dumps(
            dict(
                parts=len(scene["instances"]),
                triangles=sum(
                    len(a["geometry"]["tessellation"]["triangles"]) for a in assets
                ),
                task_success=result["task_success"],
                loaded_steps=result["both_feet_loaded_steps"],
                steps=result["steps"],
            )
        )
    )
    assert (
        result["task_success"] and result["both_feet_loaded_steps"] == result["steps"]
    )


if __name__ == "__main__":
    main()
