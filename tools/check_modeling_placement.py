"""Drop a catalog cube onto a rotated, measured table through the real Studio UI."""
import argparse
import json
import math
import sys
from pathlib import Path

from check_bound_pickup import fixture
from studio_native import NativeStudio, ROOT

PANE = "aisle_scene.composer."


def verify_contacts(folder):
    """Settle the saved scene through the same geometry compiler and Nexus adapter as Studio."""
    sys.path[:0] = [str(ROOT / "tools/aisle_workbench"), str(ROOT / "tools/aisle-validation")]
    from authored_scene import load
    from aisle.sim import nexus_backend as nexus
    from nexus_box import add_scene_box

    root = folder / "state/aisle/survey"
    scene = json.loads(next(root.glob("scenes/*/2.json")).read_bytes())
    assets = [json.loads(p.read_bytes()) for p in root.glob("assets/*/*.json")]
    frozen = folder / "placement-task.json"
    frozen.write_text(json.dumps(dict(schema="aisle-studio-g1-standing-v1", robot="G1",
        scene=scene, assets=assets, standing=dict(joint="left_shoulder_pitch_joint", delta_rad=.10,
        impact=dict(mass_kg=.25, speed_m_s=1.2, lateral_m=0.)))))
    specs = load(frozen).specs
    engine = nexus._ensure_nexus()
    world = nexus._new_scene(engine, {"sim": {"dt": .005, "gravity": [0, 0, -9.81]}}, 1, [.65] * 3)
    bodies = [add_scene_box(world, spec, {}) for spec in specs]
    world.build()
    for _ in range(240):
        world.step()
    results = []
    for body, spec in zip(bodies, specs):
        if spec["fixed"]:
            continue
        actual = body.get_pos().tolist()
        drift = math.dist(spec["position"], actual)
        results.append(dict(instance=spec["instance"], requested_center_m=spec["position"],
                            measured_center_m=actual, drift_m=drift))
    receipt = dict(backend=engine.backend_name, steps=240, dt=.005, cubes=results)
    (folder / "nexus-contacts.json").write_text(json.dumps(receipt, indent=2) + "\n")
    assert len(results) == 3 and all(i["drift_m"] < .005 for i in results), results


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for flag in ["studio", "remote", "session"]:
        parser.add_argument("--" + flag, type=Path, required=True)
    parser.add_argument("--backend", choices=["native", "offscreen"], default="offscreen")
    parser.add_argument("--mesh-state", type=Path, help="Use the imported Left front island mesh from this survey state")
    parser.add_argument("--nexus", action="store_true", help="Settle the saved cube poses under gravity")
    args = parser.parse_args()
    folder = args.session.resolve()
    folder.mkdir(parents=True, exist_ok=False)
    root = folder / "state/aisle/survey"
    initial, assets = fixture(root)
    table = initial["instances"][0]
    table.update(position_m=[0.85, 0.10, 0.], yaw_deg=30.)
    initial.update(instances=[table], room_m=[6., 4.],
                   registration=dict(robot_xy_yaw=[-2., 1., 0.], fixed_cameras={}))
    original = root / "scenes" / initial["id"] / "1.json"
    table_surface = assets[0]["geometry"]["surfaces"][0]
    height = table_surface["center_m"][2]
    target = table_surface["name"]
    link = {"instance": table["id"], "surface": target}
    edge_u = table_surface["size_m"][0] / 2. - .007
    if args.mesh_state:
        survey = args.mesh_state / "aisle/survey"
        source = json.loads(next(survey.glob("scenes/*/1.json")).read_bytes())
        bench = next(item for item in source["instances"] if item["name"] == "Left front island")
        pin = bench["asset"]
        relative = Path("assets") / pin["id"] / f"{pin['revision']}.json"
        raw = (survey / relative).read_bytes()
        (root / relative).parent.mkdir(parents=True)
        (root / relative).write_bytes(raw)
        asset = json.loads(raw)
        table.update(name=bench["name"], asset=pin)
        assert not asset["geometry"]["surfaces"]
        points = asset["mesh"]["vertices"]
        height = max(v[2] for v in points)
        edge_u = max(v[0] for v in points if abs(v[2] - height) < 1e-7) - .007
        target, link = "Mesh top", None
    original.write_text(json.dumps(initial))
    app = NativeStudio(args, folder)

    def click(key):
        app.click(PANE + key)

    def contains(key, text):
        app.wait(lambda s: text in (s["controls"].get(PANE + key, {}).get("text") or ""), text)

    def mouse(phase, pos):
        app.act("mouse", "w=0", "k=" + phase, f"x={pos[0]}", f"y={pos[1]}", "wait=1")

    def world_point(u, v):
        angle = math.radians(table["yaw_deg"])
        x, y, _ = table["position_m"]
        return (x + u * math.cos(angle) - v * math.sin(angle),
                y + u * math.sin(angle) + v * math.cos(angle))

    def project(xy):
        x, y, w, h = app.control(PANE + "canvas")["rect"]
        scale = min(w / 800, h / 448)
        return (x + w / 2 + 80 * scale * xy[0], y + h / 2 + (23 - 80 * xy[1]) * scale)

    def card():
        x, y, w, h = app.control(PANE + "asset_grid")["rect"]
        return x + w / 8, y + min(40, h / 2)

    def grab(name):
        app.act("grab", "w=0", "out=" + str(folder / (name + ".png")))

    first, second, floor = world_point(-.28, .12), world_point(.25, -.16), (-1.2, -.50)
    with app.launch():
        app.click("tabs.plugin_tab_aisle_scene")
        app.modeling_menu("view", 3)
        app.modeling_menu("add", 11)
        click("asset_filter")
        app.act("text", "w=0", "t=Red cube", "wait=1")
        contains("asset_count", "1 asset")

        def hover(xy):
            mouse("down", card())
            mouse("move", project(xy))

        def choose_cube(shortcut):
            if shortcut:
                px, py = project(floor)
                for phase in ("down", "up"):
                    app.act("mouse", "w=0", "k=" + phase, "b=2", f"x={px}", f"y={py}", "wait=1")
                app.act("key", "w=0", "c=KeyA", "shift=1", "wait=1")
            else:
                app.modeling_menu("add", 12)
            palette = lambda state: state["controls"][PANE + "tool_search"]["palette"]
            app.wait(lambda s: palette(s)["open"], "searchable Add menu")
            app.act("text", "w=0", "t=red cube", "wait=1")
            app.wait(lambda s: palette(s)["highlighted"] == "Place Red cube", "matched the catalog item")
            grab("add-search")
            app.act("key", "w=0", "c=ReturnKey", "wait=1")
            contains("feedback", "Click a floor or tabletop")

        hover(first)
        contains("feedback", target)
        contains("feedback", f"{height:.2f} m")
        grab("table-preview")
        app.act("key", "w=0", "c=Escape", "wait=1")
        mouse("up", project(first))
        contains("header", "1 object")
        contains("feedback", "Placement canceled")

        edge = world_point(edge_u, 0.)
        hover(edge)
        contains("feedback", "does not fit")
        grab("overhang-preview")
        mouse("up", project(edge))
        contains("header", "1 object")

        hover(first)
        mouse("up", card())
        contains("header", "1 object")
        click("place_cursor")
        mouse("move", project(first))
        contains("feedback", "Click to place Red cube")
        app.act("key", "w=0", "c=Escape", "wait=1")
        contains("header", "1 object")
        for i, xy in enumerate([first, second, floor]):
            if i == 0:
                hover(xy)
                contains("feedback", target)
                mouse("up", project(xy))
            else:
                choose_cube(shortcut=i == 2)
                if i == 1:
                    mouse("move", project(first))
                    contains("feedback", "Red cube is in the way")
                    mouse("down", project(first))
                    mouse("up", project(first))
                    contains("header", "2 objects")
                    app.act("key", "w=0", "c=Escape", "wait=1")
                    contains("feedback", "Placement canceled")
                    choose_cube(shortcut=True)
                mouse("move", project(xy))
                contains("feedback", "Click to place Red cube")
                contains("feedback", "Room floor" if i == 2 else target)
                grab("click-preview-" + str(i))
                mouse("down", project(xy))
                mouse("up", project(xy))
            contains("header", f"{i + 2} objects")
            if i == 0:
                hover(xy)
                contains("feedback", "Red cube is in the way")
                mouse("up", project(xy))
                contains("header", "2 objects")

        click("undo")
        contains("header", "3 objects")
        click("redo")
        contains("header", "4 objects")
        assert list(original.parent.glob("*.json")) == [original]
        click("save")
        contains("feedback", "Scene revision saved")
    revised = original.with_name("2.json")
    saved = json.loads(revised.read_bytes())
    assert json.loads(original.read_bytes()) == initial
    assert saved["instances"][0]["id"] == table["id"]
    placed = saved["instances"][1:]
    assert len(placed) == 3
    for i, (obj, xy) in enumerate(zip(placed, [first, second, floor])):
        assert obj["asset"]["id"] == "asset-red"
        assert math.dist(obj["position_m"][:2], xy) < .024, (obj, xy)
        assert obj["support"] == (link if i < 2 else None), obj
        assert abs(obj["position_m"][2] - (height if i < 2 else 0.)) < 1e-6
    with app.launch():
        app.click("tabs.plugin_tab_aisle_scene")
        contains("header", "4 objects")
        grab("reopened")
    receipt = dict(backend=args.backend, table=table["name"], target=target, table_yaw_deg=table["yaw_deg"], placements=placed,
                   escape_canceled=True, outside_canceled=True, overhang_rejected=True, occluded_drop_rejected=True,
                   add_menu_and_shift_a=True, inspector_placement=True, click_placement=True,
                   undo_redo=True, reopened_revision=2)
    (folder / "verification.json").write_text(json.dumps(receipt, indent=2) + "\n")
    if args.nexus:
        verify_contacts(folder)
    print(json.dumps(receipt, indent=2))


if __name__ == "__main__":
    main()
