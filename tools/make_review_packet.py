"""Build an identical visual-review packet for any pair of 2560x1600 Object/Edit Mode captures.

usage: make_review_packet.py OBJECT.png EDIT.png OUT_DIR

Writes the two full frames plus lossless detail crops made by one fixed procedure, so Studio and
Blender are judged on the same evidence:
  *-viewport.png  1280x800 native pixels centred on the selection (its orange highlight)
  *-panel.png     the rightmost 26% of the frame, full height (Outliner and Properties)
  *-header.png    the top 6% of the frame, split into two stacked halves
"""
import shutil
import sys
from pathlib import Path

from PIL import Image


def selection_centre(im):
    w, h = im.size
    x0, x1, y0, y1 = int(w * 0.05), int(w * 0.74), int(h * 0.08), int(h * 0.95)
    small = im.crop((x0, y0, x1, y1)).convert("RGB").reduce(4)
    xs = ys = n = 0
    for i, (r, g, b) in enumerate(small.get_flattened_data() if hasattr(small, "get_flattened_data") else small.getdata()):
        if r > 170 and r - b > 70 and b < g < r and g > 90:
            xs += i % small.width
            ys += i // small.width
            n += 1
    if n < 20:
        return (x0 + x1) // 2, (y0 + y1) // 2
    return x0 + 4 * xs // n, y0 + 4 * ys // n


def packet(name, source, out):
    im = Image.open(source).convert("RGB")
    assert im.size == (2560, 1600), (source, im.size)
    shutil.copy(source, out / f"{name}.png")
    cx, cy = selection_centre(im)
    left = min(max(cx - 640, 0), im.width - 1280)
    top = min(max(cy - 400, 0), im.height - 800)
    im.crop((left, top, left + 1280, top + 800)).save(out / f"{name}-viewport.png")
    im.crop((int(im.width * 0.74), 0, im.width, im.height)).save(out / f"{name}-panel.png")
    header = im.crop((0, 0, im.width, int(im.height * 0.06)))
    half = im.width // 2
    stacked = Image.new("RGB", (half, header.height * 2), (0, 0, 0))
    stacked.paste(header.crop((0, 0, half, header.height)), (0, 0))
    stacked.paste(header.crop((half, 0, im.width, header.height)), (0, header.height))
    stacked.save(out / f"{name}-header.png")
    return cx, cy


if __name__ == "__main__":
    obj, edit, out = Path(sys.argv[1]), Path(sys.argv[2]), Path(sys.argv[3])
    out.mkdir(parents=True, exist_ok=True)
    print("object selection at", packet("object", obj, out))
    print("edit selection at", packet("edit", edit, out))
