"""Fixed and bound workcells use the same Nexus3D backend as mobile tasks."""

import argparse
import json
from pathlib import Path
import sys
from types import SimpleNamespace

sys.path.insert(0, str(Path(__file__).resolve().parent / "mobile_room"))
import nexus_grasp as native
from run import save

NAMES = native.NAMES


def run(folder, out, video=True, scene=None, arm="right", *, planned=None):
    out.mkdir(parents=True, exist_ok=True)
    if (out / "result.json").exists():
        raise ValueError("Choose a fresh run directory")
    args = SimpleNamespace(
        arm=arm,
        scene=scene.path if scene else None,
        model_dir=folder,
        out=out,
        no_video=not video,
        planned=planned,
    )
    native.run_one(args, json.loads(scene.raw) if scene else {}, save, fixed=True)
    return json.loads((out / "result.json").read_bytes())


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--model-dir", type=Path, required=True)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--no-video", action="store_true")
    parser.add_argument("--force-video", action="store_true")
    parser.add_argument("--scene", type=Path, help="Pinned Studio task JSON")
    parser.add_argument("--arm", choices=("left", "right"))
    args = parser.parse_args()
    args.out.mkdir(parents=True, exist_ok=True)
    if (args.out / "result.json").exists():
        parser.error("Choose a fresh run directory")
    try:
        doc = json.loads(args.scene.read_bytes()) if args.scene else {}
        if args.scene and not args.force_video and not doc.get("record_video", True):
            args.no_video = True
        ok = native.run_one(args, doc, save, fixed=True)
    except Exception as exc:
        save(
            args.out / "result.json",
            dict(
                engine=native.ENGINE,
                kind="nano-" + (args.arm or "right") + "-scene-transfer",
                robot="Nano",
                arm=args.arm or "right",
                task_success=False,
                error=str(exc),
                video_trace=False,
            ),
        )
        raise
    raise SystemExit(0 if ok else 1)
