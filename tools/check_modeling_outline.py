"""Measure foreground and background selection contours in the native Studio viewport."""
import argparse
import json
from pathlib import Path

from PIL import Image
from check_bound_pickup import fixture
from studio_native import NativeStudio

PANE = "aisle_scene.composer."


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    for flag in ("studio", "remote", "session"):
        cli.add_argument("--" + flag, required=True, type=Path)
    cli.add_argument("--backend", choices=("native", "offscreen"), default="offscreen")
    args = cli.parse_args()
    args.session.mkdir(parents=True, exist_ok=False)
    root = args.session / "state/aisle/survey"
    scene, assets = fixture(root)
    table, _, block = scene["instances"]
    top, _, blue = assets
    table.update(position_m=[0., 0., 0.], yaw_deg=0.)
    block.update(position_m=[-.33, .02, top["geometry"]["surfaces"][0]["center_m"][2]], yaw_deg=0.)
    scene.update(instances=[table, block], room_m=[6., 4.], registration=dict(robot_xy_yaw=[-2., 1., 0.], fixed_cameras={}))
    for dimension, width in zip(blue["dimensions"], (.28, .28, .22)):
        dimension["value"] = width
    blue["geometry"]["colliders"][0].update(center_m=[0., 0., .11], size_m=[.28, .28, .22])
    (root / "assets" / blue["id"] / "1.json").write_text(json.dumps(blue))
    (root / "scenes" / scene["id"] / "1.json").write_text(json.dumps(scene))
    app = NativeStudio(args, args.session)

    def measure(name):
        path = args.session / (name + ".png")
        app.act("grab", "w=0", "out=" + str(path))
        with Image.open(path) as frame:
            x, y, w, h = app.control(PANE + "canvas")["rect"]
            sx, _, sw, _ = app.control(PANE + "side")["rect"]
            ratio = frame.width / (sx + sw)
            scale = min(w / 800, h / 448)
            px, py, _ = block["position_m"]
            cx = x + w/2 + px * 80 * scale
            cy = y + h/2 + (23-py*80) * scale
            radius = (.14*80 + 4) * scale
            region = tuple(round(v*ratio) for v in (cx-radius, cy-radius, cx+radius, cy+radius))
            patch = frame.convert("RGB").crop(region)
            colors = list(patch.getdata())
            blue_count = sum(b > 135 and b > r*1.3 and b > g*1.1 for r, g, b in colors)
            assert blue_count > len(colors)*.2, (name, "expected the visible blue block", blue_count, region)
            return sum(r > 230 and 85 < g < 177 and b < 88 for r, g, b in colors)

    with app.launch():
        app.click("tabs.plugin_tab_aisle_scene")
        app.modeling_menu("view", 3)
        app.select_scene_object(table["name"])
        hidden_edge = measure("table-selected")
        app.select_scene_object(block["name"])
        visible_edge = measure("cube-selected")
    result = {"backend":args.backend, "orange_pixels_around_cube_with_table_selected":hidden_edge,
              "orange_pixels_around_cube_with_cube_selected":visible_edge}
    (args.session / "verification.json").write_text(json.dumps(result, indent=2) + "\n")
    print(result)
    assert visible_edge >= 20 and hidden_edge <= 3, result


if __name__ == "__main__":
    main()
