"""Join the flat triangle pairs of an imported Studio object and verify its saved polygon revision."""

import argparse
import collections
import hashlib
import json
import math
import shutil
from pathlib import Path

from studio_native import NativeStudio

PANE = "aisle_scene.composer."


def surface_areas(mesh):
    """Area in square metres per authored color and surface finish, for convex polygons."""
    areas = collections.defaultdict(float)
    for face in mesh["faces"]:
        finish = face.get("finish", {"roughness": 0.65, "metallic": 0.0})
        material = (tuple(face["color"]), finish["roughness"], finish["metallic"])
        a, *points = (mesh["vertices"][i] for i in face["indices"])
        for b, c in zip(points, points[1:]):
            u = [b[k] - a[k] for k in range(3)]
            v = [c[k] - a[k] for k in range(3)]
            cross = [u[(k+1)%3] * v[(k+2)%3] - u[(k+2)%3] * v[(k+1)%3] for k in range(3)]
            areas[material] += math.hypot(*cross) / 2
    return areas


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    for flag in ("studio", "remote", "session", "state"):
        cli.add_argument("--" + flag, required=True, type=Path)
    cli.add_argument("--object", required=True)
    cli.add_argument("--backend", choices=("native", "offscreen"), default="offscreen")
    args = cli.parse_args()
    args.session.mkdir(parents=True, exist_ok=False)
    shutil.copytree(args.state, args.session / "state")
    app = NativeStudio(args, args.session)
    root = args.session / "state/aisle/survey"

    def asset_path(pin):
        return root / "assets" / pin["id"] / f"{pin['revision']}.json"

    def wait_field(key, text, prop="text"):
        return app.wait(lambda s: s["controls"][PANE + key][prop] == text, text)

    with app.launch():
        app.click("tabs.plugin_tab_aisle_scene")
        app.wait(lambda s: bool(s["controls"][PANE + "selected_name"]["text"]), "initial selection")
        scene_name = app.control(PANE + "doc_name")["selected_label"]
        scenes = [json.loads(f.read_bytes()) for f in root.glob("scenes/*/*.json")]
        original = max((s for s in scenes if s["name"] == scene_name), key=lambda s: s["revision"])
        source = next(o for o in original["instances"] if o["name"] == args.object)
        asset = asset_path(source["asset"])
        source_bytes = asset.read_bytes()
        before = json.loads(source_bytes)["mesh"]
        assert all(len(f["indices"]) == 3 for f in before["faces"]), "fixture must be triangulated"
        app.select_scene_object(args.object)
        app.modeling_menu("object", 1)
        app.click(PANE + "faces")
        app.modeling_menu("select", 1)
        app.modeling_menu("component", 3)
        wait_field("feedback", "Tool applied")
        app.act("grab", "w=0", "out=" + str(args.session / "joined.png"))
        joined_stats = app.control(PANE + "mesh_stats")["text"]
        app.click(PANE + "undo")
        wait_field("mesh_stats", f"{len(before['vertices'])} vertices · {len(before['faces'])} faces")
        app.click(PANE + "redo")
        wait_field("mesh_stats", joined_stats)
        app.click(PANE + "mesh_apply")
        wait_field("mode_switch", "Object Mode", "selected_label")
        app.click(PANE + "save")
        wait_field("feedback", "Scene revision saved")

    parent = root / "scenes" / original["id"]
    saved = json.loads((parent / f"{original['revision'] + 1}.json").read_bytes())
    placed = next(o for o in saved["instances"] if o["id"] == source["id"])
    assert [o for o in original["instances"] if o["id"] != source["id"]] == [o for o in saved["instances"] if o["id"] != source["id"]]
    assert {**placed, "asset": source["asset"]} == source
    assert placed["asset"] != source["asset"] and asset.read_bytes() == source_bytes
    after = json.loads(asset_path(placed["asset"]).read_bytes())["mesh"]
    assert after["vertices"] == before["vertices"]
    counts = collections.Counter(len(f["indices"]) for f in after["faces"])
    assert set(counts) <= {3, 4} and counts[4] > 0
    assert counts[3] + 2 * counts[4] == len(before["faces"])
    first, second = surface_areas(before), surface_areas(after)
    assert first.keys() == second.keys()
    assert all(math.isclose(first[k], second[k], rel_tol=1e-9, abs_tol=1e-10) for k in first)
    with app.launch():
        app.click("tabs.plugin_tab_aisle_scene")
        app.wait(lambda s: bool(s["controls"][PANE + "selected_name"]["text"]), "reopened room")
        app.select_scene_object(args.object)
        app.modeling_menu("object", 1)
        wait_field("mesh_stats", joined_stats)
        app.act("grab", "w=0", "out=" + str(args.session / "reopened.png"))
    result = {"object": args.object, "backend": args.backend, "input_faces": len(before["faces"]),
              "vertices": len(before["vertices"]), "triangles": counts[3], "quads": counts[4],
              "material_groups": len(first), "area_m2": sum(first.values()), "max_material_area_delta_m2": max(abs(first[k]-second[k]) for k in first),
              "source_sha256": hashlib.sha256(source_bytes).hexdigest(), "saved_asset": placed["asset"],
              "other_instances_preserved": len(saved["instances"])-1, "undo_redo": True, "reopened": True}
    (args.session / "verification.json").write_text(json.dumps(result, indent=2) + "\n")
    print(json.dumps(result))


if __name__ == "__main__":
    main()
