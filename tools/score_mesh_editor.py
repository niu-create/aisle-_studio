"""Score a completed Studio mesh qualification using native, unit and physics receipts."""

import argparse
import hashlib
import json
import re
from pathlib import Path


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for name in (
        "offscreen",
        "headless",
        "room",
        "workspace-log",
        "contacts-log",
        "out",
    ):
        parser.add_argument("--" + name, type=Path, required=True)
    args = parser.parse_args()
    tests = args.workspace_log.read_text()
    contacts = args.contacts_log.read_text()
    assert "test result: FAILED" not in tests and "test result: ok" in tests

    def unit(name):
        return any(name + " ... ok" in line for line in tests.splitlines())

    def report(path):
        return json.loads(path.read_bytes())

    ui = report(args.offscreen / "verification.json")
    headless = report(args.headless / "verification.json")

    def interaction(text):
        return any(text in line for line in ui)

    doc = report(args.room / "nexus-scene.json")
    assets = doc["assets"]
    instances = doc["scene"]["instances"]
    run = report(args.room / "g1-nexus/result.json")
    bodies = run["scene_execution"]["bodies"]
    workspace = args.offscreen / "state/aisle/survey/scenes"
    first = report(next(workspace.glob("*/1.json")))["instances"][0]
    devhub = report(args.offscreen / "devhub.json")
    fixed = re.search(
        r"gap and shelf final heights \(m\) \[([\d.e+-]+), ([\d.e+-]+)\]", contacts
    )
    moving = re.search(
        r"movable mesh height \(m\) ([\d.e+-]+) visible segmentation IDs (\[.*\])",
        contacts,
    )
    pins = {(a["id"], a["revision"]) for a in assets}
    mesh_bodies = [b for b in bodies if "mesh_triangles" in b]
    groups = {
        "Creation and interchange": {
            "Metric primitives and wound faces": unit(
                "primitives_bounds_winding_and_visible_picking"
            ),
            "Concave OBJ and relative indices": unit(
                "concave_obj_negative_indices_and_invalid_input"
            ),
            "Coloured GLB and polygon OBJ round trips": unit(
                "transforms_material_and_interchange_survive_round_trip"
            ),
            "Draw a polygon and bridge open boundaries": unit(
                "draw_and_bridge_open_faces_and_retry_room_import"
            )
            and interaction("drawn polygon"),
            "Bulk placement preserves named nodes and pins": len(instances) > 1
            and len({o["name"] for o in instances}) == len(instances)
            and all(
                (i["asset"]["id"], i["asset"]["revision"]) in pins for i in instances
            )
            and len({tuple(i["position_m"]) for i in instances}) > 1,
        },
        "Polygon editing": {
            "Visible vertex, edge and face picking": unit(
                "primitives_bounds_winding_and_visible_picking"
            )
            and interaction("Component selection modes"),
            "Extrude a picked face in the native editor": interaction(
                "region extrusion"
            ),
            "Inset and subdivide with continuous topology": unit(
                "connected_extrusion_inset_subdivision_and_loop_cut"
            ),
            "Cut, bevel, dissolve, weld and fill": unit(
                "bevel_split_dissolve_merge_delete_and_cap"
            )
            and unit("connected_extrusion_inset_subdivision_and_loop_cut"),
            "Rotate, scale, mirror, paint and reverse": unit(
                "transforms_material_and_interchange_survive_round_trip"
            ),
        },
        "Room placement": {
            "Save metric translation and yaw": first["position_m"] == [1.2, 0.6, 0.0]
            and first["yaw_deg"] == 30,
            "Drag an axis with grid snapping and undo": interaction("10 cm grid"),
            "Transform a duplicate with independent pins": interaction(
                "rotate an instance"
            ),
            "Snap to the floor or a rotated support": unit(
                "checks_actual_leg_clearance_rotated_bounds_and_bound_support"
            ),
            "Inspect a clipped room, plan and isolated asset": all(
                (args.room / f).stat().st_size > 1000
                for f in ["Lab section.png", "Lab plan.png", "Asset editor.png"]
            )
            and len(
                {
                    hashlib.sha256((args.room / f).read_bytes()).digest()
                    for f in ["Lab section.png", "Lab plan.png", "Asset editor.png"]
                }
            )
            == 3,
        },
        "Interaction and recovery": {
            "Primary actions visible, expanded canvas, independently captured pixels": interaction(
                "expanded viewport"
            )
            and devhub["capture"]["capture_kind"] == "pixels"
            and devhub["capture"]["sz"] == [1280, 800],
            "Invalid input leaves the prior mesh intact": interaction(
                "Invalid tool input"
            ),
            "Native undo and redo restore topology and placement": interaction(
                "undo and redo"
            )
            and any("undo and redo" in row for row in headless),
            "Reopen pinned geometry after a fresh process and retry imports": interaction(
                "fresh application process"
            )
            and unit("draw_and_bridge_open_faces_and_retry_room_import"),
            "Unaided task completion by an independent first-time operator": None,
        },
        "Nexus execution": {
            "Frozen task uses every asset's authored triangles": run["scene_execution"][
                "task_sha256"
            ]
            == hashlib.sha256((args.room / "nexus-scene.json").read_bytes()).hexdigest()
            and len(mesh_bodies) == len(instances)
            and sum(b["mesh_triangles"] for b in mesh_bodies)
            == sum(len(a["geometry"]["tessellation"]["triangles"]) for a in assets),
            "An object falls through a concave gap": bool(
                fixed and abs(float(fixed[1]) - 0.04) < 0.012
            ),
            "Fixed shelf and movable convex mesh make contact at the expected height": bool(
                fixed
                and moving
                and abs(float(fixed[2]) - 0.54) < 0.012
                and abs(float(moving[1]) - 0.54) < 0.012
            ),
            "Native camera produces colour, depth and body segmentation": bool(
                moving and len(json.loads(moving[2])) >= 4
            ),
            "G1 completes the bounded reach with both feet loaded and zero unintended room contacts": run[
                "task_success"
            ]
            and run["within_limits"]
            and run["disturbance"]["passed"]
            and run["wrist_reach"]["passed"]
            and run["steps"] == run["both_feet_loaded_steps"] == 2000
            and not run["scene_contacts"],
        },
    }
    score = sum(4 * sum(bool(v) for v in checks.values()) for checks in groups.values())
    result = dict(
        score=score,
        possible=100,
        criterion_points=4,
        method="Project acceptance rubric; independent usability session unmeasured",
        groups=groups,
    )
    args.out.write_text(json.dumps(result, indent=2) + "\n")
    print(score, "/ 100")
    if score < 95:
        raise SystemExit(1)


if __name__ == "__main__":
    main()
