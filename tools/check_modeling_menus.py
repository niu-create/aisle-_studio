"""Read open Makepad menus from captured pixels, including commands with shortcuts."""
import argparse
import io
import itertools
import json
import re
import subprocess
from pathlib import Path

from PIL import Image, ImageChops, ImageOps
from studio_native import NativeStudio


def normalized(s):
    return re.sub(r"[^a-z0-9]+", "", s.casefold())


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for flag in ("studio", "remote", "session"):
        parser.add_argument("--" + flag, required=True, type=Path)
    parser.add_argument("--ocr", default="tesseract")
    parser.add_argument("--backend", choices=("offscreen", "native"), default="offscreen")
    args = parser.parse_args()
    args.session.mkdir(parents=True, exist_ok=False)
    app = NativeStudio(args, args.session)
    pane = "aisle_scene.composer."
    reports = []

    def key(code):
        app.act("key", "w=0", "c=" + code, "wait=1")

    def read_menu(menu, expected, width, index=1):
        x, y, w, h = app.control(pane + menu + "_menu")["rect"]
        app.click(pane + menu + "_menu")
        key("Home")
        for _ in range(index):
            key("ArrowDown")
        mode = app.control(pane + "mode_switch")["selected_label"].split()[0].lower()
        title = app.control(pane + menu + "_menu")["selected_label"]
        path = args.session / f"{mode}-{title.lower()}-{width}.png"
        app.act("grab", "w=0", "out=" + str(path))
        with Image.open(path) as image:
            rgb = image.convert("RGB")
        scale = rgb.width / width
        # Find the popup border itself so OCR cannot borrow words elsewhere in Studio.
        left = max(0, round((x - 10) * scale))
        top = max(0, round((y + h - 2) * scale))
        right = min(rgb.width, round((x + 480) * scale))
        bottom = rgb.height
        search = rgb.crop((left, top, right, bottom))
        channels = ImageChops.difference(search, Image.new("RGB", search.size, (98, 104, 112))).split()
        mask = ImageChops.lighter(channels[0], ImageChops.lighter(channels[1], channels[2])).point(lambda v: 255 if v <= 1 else 0)
        # Horizontal border runs have a different shape from isolated viewport pixels.
        edges = []
        for row in range(mask.height):
            values = mask.crop((0, row, mask.width, row + 1)).tobytes()
            cursor = 0
            for value, group in itertools.groupby(values):
                count = sum(1 for _ in group)
                if value and count >= 65 * scale:
                    edges.append((row, cursor, cursor + count))
                cursor += count
        assert edges, (menu, width, "missing menu border")
        first = next((e for e in edges if e[0] < 10 * scale), None)
        assert first, (menu, width, edges[:4])
        last = next((e for e in reversed(edges) if e[0] > first[0] + 20 * scale and abs(e[1] - first[1]) < 5 * scale and abs(e[2] - first[2]) < 5 * scale), None)
        assert last, (menu, width, "missing lower edge")
        bounds = (first[1], first[0], first[2], last[0])
        crop = search.crop(bounds)
        ink = ImageOps.invert(ImageOps.grayscale(crop))
        crop.save(path)
        raster = io.BytesIO()
        ink.resize((ink.width * 2, ink.height * 2)).save(raster, format="PNG")
        result = subprocess.check_output([args.ocr, "stdin", "stdout", "--psm", "6"],
                                         input=raster.getvalue(), stderr=subprocess.DEVNULL).decode()
        reports.append({"menu": menu, "width": width, "commands": expected, "read": result.strip(), "popup_width": round(crop.width/scale, 1)})
        (args.session / "menus.json").write_text(json.dumps(reports, indent=2))
        for text in expected:
            assert normalized(text) in normalized(result), (menu, text, result)
        key("Escape")

    with app.launch():
        app.click("tabs.plugin_tab_aisle_scene")
        for width, height in ((800, 640), (1280, 800)):
            app.act("window", "k=resize", "w=0", f"width={width}", f"height={height}", "wait=1")
            app.wait(lambda s: abs(sum(s["controls"][pane+"side"]["rect"][::2]) - width) < 1, "window resize")
            read_menu("file", ["Scene library", "Save scene", "Ctrl/Cmd S", "Import 3D model", "Room from photo"], width, 4)
            read_menu("add", ["Four-legged table", "Box", "Bottle cap", "Open-front room",
                              "Cylinder", "UV sphere", "Import mesh", "Room from photo",
                              "Browse assets", "Find and place", "Shift A"], width)
            read_menu("object", ["Duplicate", "Delete", "Move to collection"], width)
            read_menu("select", ["Previous object", "Hide selected", "Show all"], width)
            read_menu("view", ["Perspective / Orthographic", "Isolate selected object"], width, 17)
        app.modeling_menu("add", 5)
        read_menu("mesh", ["Subdivide", "Mirror", "Delete selection"], 1280)
        for button, commands in [
            ("faces", ["Extrude region", "Inset faces", "Tris to Quads", "Alt J"]),
            ("edges", ["Loop cut", "Dissolve edge", "Bridge edges"]),
            ("vertices", ["Bevel vertices", "Merge at centre", "Split face"]),
        ]:
            app.click(pane + button)
            read_menu("component", commands, 1280)
        read_menu("file", ["Export mesh"], 1280)
    print(f"{len(reports)} menus opened and read from rendered pixels")


if __name__ == "__main__":
    main()
