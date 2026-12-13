"""Generate diverse teacher demonstrations and evaluate a learned Nano left-arm skill in MuJoCo."""
import argparse
from concurrent.futures import ProcessPoolExecutor
import contextlib
import hashlib
import io
import json
from pathlib import Path

import numpy as np
from nano_grasp_scene import GraspScene
import nano_right_transfer as sim

HERE = Path(__file__).resolve().parent
MODEL = HERE.parents[1] / "data/adora_nano"
FIXTURE = HERE / "fixtures/nano_left_black_transfer.json"


def save(path, data):
    path.write_text(json.dumps(data, ensure_ascii=False, indent=2, allow_nan=False), encoding="utf8")


def sample(template, seed, number):
    # Sample both locations on the table around the shoulder with a small independent radial offset.
    rng = np.random.default_rng([seed, number])
    scene = json.loads(template)
    cube, table = scene["scene"]["instances"]
    table_xy = np.array(table["position_m"][:2])
    shoulder = np.array([0.1111, 0.23])
    def shifted(point):
        delta = np.asarray(point) - shoulder
        angle = rng.uniform(-0.115, 0.115)
        c, s = np.cos(angle), np.sin(angle)
        rotated = np.array([[c,-s],[s,c]]) @ delta
        return shoulder + rotated * (1 + rng.uniform(-0.00055, 0.00055) / np.linalg.norm(delta))
    cube["position_m"][:2] = shifted(cube["position_m"][:2]).tolist()
    scene["placement_offset_m"] = (shifted(table_xy + scene["placement_offset_m"]) - table_xy).tolist()
    scene["record_video"] = False
    return scene


def trial(args):
    directory, template, seed, idx, policy = args
    out = directory / f"{idx:04d}"
    out.mkdir()
    doc = sample(template, seed, idx)
    save(out / "scene.json", doc)
    key = hashlib.sha256((out / "scene.json").read_bytes()).hexdigest()
    try:
        scene = GraspScene(out / "scene.json")
        plan_record = []
        def planner(m, pick, goal, arm):
            if policy is None:
                steps = sim.plan(m, pick, goal, arm)
            else:
                from nano_position_skill import predict
                steps = [(p["phase"], np.array(p["q_rad"]), p["duration_s"])
                         for p in predict(policy, pick, goal)["stages"] if p["phase"] != "folded"]
            plan_record.extend(dict(phase=n, q_rad=q.tolist(), duration_s=s) for n,q,s in steps)
            return steps
        with contextlib.redirect_stdout(io.StringIO()):
            result = sim.run(MODEL, out, False, scene, "left", planner=planner, package=False)
        if result["task_success"] and policy is None:
            plan_record[0]["duration_s"] = 2.2
            save(out / "demo.json", dict(scene_hash=key, pick_m=scene.pick.tolist(),
                 goal_m=scene.place.tolist(), stages=plan_record))
        return dict(id=idx, scene_hash=key, success=result["task_success"],
                    placement_error_m=result["placement_error_m"], checks=result["checks"])
    except ValueError as exc:
        return dict(id=idx, scene_hash=key, success=False, error=str(exc))


def batch(args):
    args.out.mkdir(parents=True, exist_ok=False)
    template = FIXTURE.read_bytes()
    model = json.loads(args.model.read_bytes()) if args.model else None
    testing = model is not None
    if testing and args.seed in model["training_seeds"]:
        raise ValueError("Use a separate seed for evaluation")
    results = []
    success_count = 0
    with ProcessPoolExecutor(max_workers=args.workers) as pool:
        while (len(results) if testing else success_count) < args.count:
            need = args.count - (len(results) if testing else success_count)
            start = len(results)
            if start >= args.count * 20:
                raise RuntimeError("Insufficient successful demonstrations; inspect the recorded trials")
            jobs = [(args.out, template, args.seed, idx, model)
                    for idx in range(start, start + min(need, 2 * args.workers))]
            rows = list(pool.map(trial, jobs))
            results.extend(rows)
            success_count += sum(r["success"] for r in rows)
            save(args.out / "manifest.json", dict(split="evaluation" if testing else "train",
                 seed=args.seed, requested=args.count, successes=success_count, attempts=len(results),
                 policy_version=model["version"] if testing else None, trials=results))
            print(f"{len(results)} trials, {success_count} passed", flush=True)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, required=True, help="Fresh directory")
    parser.add_argument("--count", type=int, default=100)
    parser.add_argument("--workers", type=int, default=4)
    parser.add_argument("--seed", type=int, required=True)
    parser.add_argument("--model", type=Path, help="Evaluate this model on all requested trials, including failures")
    args = parser.parse_args()
    if min(args.count, args.workers) <= 0 or args.seed < 0:
        parser.error("Use positive counts and a nonnegative seed")
    batch(args)
