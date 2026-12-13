"""Score the measured Blender-style workspace gates and retain the visual review."""

import argparse
import hashlib
import json
from pathlib import Path


def read(path):
    return json.loads(path.read_bytes())


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    for flag in ("navigation", "editing", "nexus", "visual", "out"):
        cli.add_argument("--" + flag, required=True, type=Path)
    args = cli.parse_args()
    nav = read(args.navigation / "verification.json")
    edit = read(args.editing / "verification.json")
    sim = read(args.nexus / "g1-nexus/result.json")
    review = read(args.visual)
    for name in ("object.png", "edit.png"):
        digest = hashlib.sha256((args.navigation / name).read_bytes()).hexdigest()
        if digest != review["files"][name]:
            raise ValueError(f"The visual review used a different {name}")
    response = review["response"].strip()
    if response.startswith("```json") and response.endswith("```"):
        response = response[7:-3].strip()
    judgment = json.loads(response)
    categories = ("hierarchy", "viewport", "outliner", "properties")
    for name in categories:
        score = judgment[name]["score"]
        if (
            type(score) is not int
            or not 0 <= score <= 10
            or not judgment[name]["reason"]
        ):
            raise ValueError(f"Invalid visual assessment for {name}")

    def edited(label):
        return any(line.startswith(label) for line in edit)

    def changed(label):
        return nav.get(label, {}).get("fraction_of_viewport_pixels_changed", 0) > 0.015

    camera = {
        label: changed(label)
        for label in (
            "Middle-drag orbit",
            "Shift-middle-drag pan",
            "Wheel zoom",
            "Frame selection",
        )
    }
    camera["Mode and panel shortcuts"] = (
        nav.get("Tab/T/N and mesh face selection") is True
    )
    scene = {
        "Import and place": edited("Imported model edited") and edited("Placed "),
        "Outliner selection and visibility": bool(
            nav.get("Outliner and viewport selection")
        )
        and nav.get("Hide selected object", {}).get("changed_pixels", 0) > 64,
        "Translate": edited("Scene X handle"),
        "Rotate": edited("Viewport rotation and scaling")
        and edited("Duplicate, rotate"),
        "Scale independently": edited("Viewport rotation and scaling")
        and edited("Scaling a duplicate"),
    }
    mesh = {
        "Visible component picking": edited("Depth-picked face")
        and camera["Mode and panel shortcuts"],
        "Component modes": edited("Component selection modes"),
        "Extrusion": edited("Depth-picked face, region extrusion"),
        "Draw polygon": edited(
            "Invalid tool input preserves geometry, drawn polygon commits"
        ),
        "Undo and redo": edited("Depth-picked face, region extrusion, undo and redo"),
    }
    runtime = {
        "Save and reopen": edited("Immutable geometry")
        and edited("Reopened pinned mesh"),
        "Nexus execution": (args.nexus / "nexus-scene.json").is_file()
        and sim["task_success"] is True
        and sim["steps"] > 0
        and sim["both_feet_loaded_steps"] == sim["steps"],
    }
    sections = [(camera, 4), (scene, 3), (mesh, 3), (runtime, 5)]
    interaction = sum(weight * sum(receipts.values()) for receipts, weight in sections)
    visual = sum(judgment[name]["score"] for name in categories)
    total = interaction + visual
    receipt = dict(
        score=total,
        pass_at=95,
        passed=total >= 95,
        visual_score=visual,
        functional_score=interaction,
        visual_review=judgment,
        reviewer=review["model"].split("/snapshots/")[-1],
        images=review["files"],
        navigation=camera,
        scene=scene,
        mesh=mesh,
        runtime=runtime,
    )
    args.out.write_text(json.dumps(receipt, indent=2) + "\n")
    print(f"{total}/100  ({visual}/40 visual, {interaction}/60 functional)")


if __name__ == "__main__":
    main()
