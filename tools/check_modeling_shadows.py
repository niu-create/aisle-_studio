"""Verify cast shadows and self-shadowing on known geometry in the native viewport."""

import argparse
import json
from pathlib import Path

from PIL import Image, ImageChops, ImageFilter
from check_scene_editor import fixtures
from studio_native import NativeStudio


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ("studio", "remote", "session"):
        parser.add_argument("--" + name, type=Path, required=True)
    parser.add_argument("--backend", choices=["offscreen", "native"], default="offscreen")
    args = parser.parse_args()
    args.session.mkdir(parents=True, exist_ok=False)
    root = args.session / "state/aisle/survey"
    fixtures(root)
    instances = []
    for name, source, size in [
        ("Slab", "chair", [5., 5., 0.1]),
        ("Block", "ottoman", [0.6, 0.6, 1.2]),
    ]:
        path = root / "assets" / ("fixture-" + source) / "1.json"
        asset = json.loads(path.read_bytes())
        asset["name"] = name
        for dimension, value in zip(asset["dimensions"], size):
            dimension["value"] = value
        collider = asset["geometry"]["colliders"][0]
        collider.update(size_m=size, center_m=[0., 0., size[2]/2])
        path.write_text(json.dumps(asset))
        instances.append(dict(id="object-" + source, name=name,
                              asset=dict(id=asset["id"], revision=1),
                              position_m=[0., 0., -0.1 if name == "Slab" else 0.],
                              yaw_deg=0., support=None))
    path = root / "scenes/scene-shadow/1.json"
    path.parent.mkdir(parents=True)
    path.write_text(json.dumps(dict(id="scene-shadow", revision=1, parent=None,
                                    name="Shadow study", room_m=[6., 6.], instances=instances)))
    app = NativeStudio(args, args.session)
    pane = "aisle_scene.composer."

    def capture(name):
        path = args.session / (name + ".png")
        app.act("grab", "w=0", "out=" + str(path))
        x, y, w, h = app.control(pane + "canvas")["rect"]
        sx, _, sw, _ = app.control(pane + "side")["rect"]
        with Image.open(path) as frame:
            scale = frame.width / (sx + sw)
            bounds = (x + 65, y + 85, x + w - 70, y + h - 45)
            return frame.convert("RGB").crop(tuple(round(v * scale) for v in bounds))

    def changed(a, b):
        return ImageChops.difference(a, b).convert("L").point(lambda v: 255 if v >= 12 else 0)

    def masks(label):
        app.select_scene_object("Slab")
        lit = capture(label + "-lit")
        app.modeling_menu("view", 13)
        unshadowed = capture(label + "-unshadowed")
        app.modeling_menu("view", 13)
        app.click(pane + "flat_shading")
        flat = capture(label + "-flat")
        app.click(pane + "solid_shading")
        return changed(lit, unshadowed), flat

    with app.launch():
        app.click("tabs.plugin_tab_aisle_scene")
        app.modeling_menu("view", 3)
        cast, occupied = masks("block")
        app.select_scene_object("Block")
        app.click(pane + "hide_object")
        bare, empty = masks("slab")

    footprint = changed(occupied, empty).filter(ImageFilter.MaxFilter(7))
    shadow = ImageChops.subtract(cast, footprint)
    pixels = bare.width * bare.height
    result = dict(viewport_pixels=pixels, bare_slab_shadow_pixels=bare.histogram()[255],
                  shadow_pixels_outside_block=shadow.histogram()[255])
    assert result["bare_slab_shadow_pixels"] <= pixels * 0.0002, result
    assert result["shadow_pixels_outside_block"] >= pixels * 0.0005, result
    print(json.dumps(result))
    (args.session / "verification.json").write_text(json.dumps(result, indent=2) + "\n")


if __name__ == "__main__":
    main()
