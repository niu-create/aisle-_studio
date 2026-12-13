"""Review two native screenshots against the published visual rubric with a local VLM."""

import argparse
import hashlib
import json
from pathlib import Path

from PIL import Image

from mlx_vlm import generate, load
from mlx_vlm.prompt_utils import apply_chat_template

ROOT = Path(__file__).resolve().parents[1]
PROMPT = """Review the visible desktop interface in images 2 and 3, the running Object Mode and Edit Mode screenshots. Image 1 is its Blender-inspired UI design reference. Rate only the four visual categories below. Do not infer working controls, evaluate the lab asset's realism, or give points for intentions. Inspect the actual screenshots for clipping, washed-out labels, ambiguous icons, interruptions and unused space. For each category give an integer score out of ten and a concise observation. Full credit requires a clear observable match. Deduct at least two points for each material defect in a category. Use JSON with keys hierarchy, viewport, outliner, properties, each with score and reason. No other output.

Hierarchy: uninterrupted dark workspace, compact header, narrow tool shelf, dominant 3D viewport, thin status bar.
Viewport: scene fills a useful area, subordinate grid, selected geometry versus unselected geometry clear, legible transform handles and orientation axes.
Outliner: visible collection hierarchy, recognizable object and visibility icons, readable names, one clear active row matching the viewport.
Properties: distinct compact sections, aligned numeric fields with clear axes and units, edit tools and component feedback legible in their context."""


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--model", required=True, type=Path)
    parser.add_argument("--object", required=True, type=Path)
    parser.add_argument("--edit", required=True, type=Path)
    parser.add_argument("--out", required=True, type=Path)
    parser.add_argument(
        "--details",
        type=Path,
        metavar="UI_JSON",
        help="Also inspect lossless sidebar and tool-shelf crops from the same frames",
    )
    args = parser.parse_args()
    images = [
        ROOT / "docs/design/modeling/workspace-target.jpg",
        args.object,
        args.edit,
    ]
    instructions = PROMPT
    if args.details:
        controls = json.loads(args.details.read_bytes())["controls"]
        side = controls["aisle_scene.composer.side"]["rect"]
        shelf = controls["aisle_scene.composer.tool_shelf"]["rect"]
        # Both screenshots were captured at the same window size. Preserve their
        # pixels and their full vertical extent, including the header and footer.
        logical_width = side[0] + side[2]
        for path in [args.object, args.edit]:
            with Image.open(path) as source:
                scale = source.width / logical_width
                detail = Image.new(
                    "RGB", (round((shelf[2] + side[2]) * scale), source.height)
                )
                shelf_w = round(shelf[2] * scale)
                detail.paste(source.crop((0, 0, shelf_w, source.height)), (0, 0))
                detail.paste(
                    source.crop(
                        (round(side[0] * scale), 0, source.width, source.height)
                    ),
                    (shelf_w, 0),
                )
                output = args.out.with_name(
                    args.out.stem + "-" + path.stem + "-detail.png"
                )
                detail.save(output)
                images.append(output)
        instructions += (
            " Images 4 and 5 show the same Object and Edit frames at detail scale. "
            "Each combines its original left toolbar and right sidebar. Judge the overall "
            "composition in the full frames and inspect lettering, hierarchy, tool graphics "
            "and control boundaries at detail scale before assigning each score."
        )
    model, processor = load(str(args.model))
    prompt = apply_chat_template(
        processor, model.config, instructions, num_images=len(images)
    )
    result = generate(
        model,
        processor,
        prompt,
        image=list(map(str, images)),
        max_tokens=700,
        prefill_step_size=32768,
        temperature=0.0,
        verbose=False,
    )
    raw = result.text
    args.out.write_text(
        json.dumps(
            dict(
                model=str(args.model.resolve()),
                prompt=instructions,
                files={
                    p.name: hashlib.sha256(p.read_bytes()).hexdigest() for p in images
                },
                prompt_tokens=result.prompt_tokens,
                generation_tokens=result.generation_tokens,
                finish_reason=result.finish_reason,
                response=raw,
            ),
            indent=2,
        )
    )
    if not raw.strip():
        raise ValueError("Visual reviewer returned an empty assessment")
    print(raw)


if __name__ == "__main__":
    main()
