"""Nano left tabletop skill: estimate joint keyframes from measured block and goal centres."""
import argparse
import hashlib
import json
from pathlib import Path
import sys
import xml.etree.ElementTree as ET

import numpy as np

PHASES = ("approach", "descend", "close", "lift", "transfer", "lower", "release", "retreat", "settle")
JOINTS = ["left_j1_yaw", "left_j2_pitch", "left_j3_pitch", "left_j4_pitch", "left_j5_roll", "left_j6_gripper"]
SCHEMA = "nano.left.black-block.position-skill.v1"
CONTEXT = {"frame":"base_link", "arm":"left", "block_edge_m":0.028}


def vec(value, n):
    v = np.asarray(value, dtype=float)
    if v.shape != (n,) or not np.isfinite(v).all():
        raise ValueError(f"Expected {n} finite numbers")
    return v


def features(points, centre):
    # Use planar coordinates in centimetres; training is restricted to one tabletop height.
    x, y = ((np.atleast_2d(points)[:, :2] - centre) * 100).T
    return np.column_stack((np.ones_like(x), x, y, x*x, x*y, y*y))


def validated(demo, limits):
    pick, goal = (vec(demo[k], 3) for k in ("pick_m","goal_m"))
    if [s["phase"] for s in demo["stages"]] != list(PHASES):
        raise ValueError("Expected the nine ordered grasp phases after the folded start")
    q = np.stack([vec(s["q_rad"], 6) for s in demo["stages"]])
    if np.any(q < limits[:,0]-1e-9) or np.any(q > limits[:,1]+1e-9):
        raise ValueError("Reference joints outside Nano left-arm limits")
    return pick, goal, q


def predict(model, pick, goal):
    if model["schema"] != SCHEMA:
        raise ValueError("Unknown position skill")
    points = [vec(pick,3), vec(goal,3)]
    for point, support in zip(points, model["support_m"]):
        cloud = np.asarray(support)
        if abs(point[2] - np.median(cloud[:,2])) > 0.001 or np.linalg.norm(cloud[:,:2]-point[:2],axis=1).min() > 0.004:
            raise ValueError("Position outside demonstrated workcell; obtain a new demonstration")
    stages = [dict(phase="folded", q_rad=model["parked_rad"], duration_s=0.6)]
    limits = np.asarray(model["limits_rad"])
    for i, name in enumerate(PHASES):
        side = int(i >= 4)
        f = features(points[side], model["centres_xy"][side])[0]
        q = f @ np.asarray(model["weights"][i])
        validated_q = vec(q, 6)
        if np.any(validated_q < limits[:,0]-1e-8) or np.any(validated_q > limits[:,1]+1e-8):
            raise ValueError("Predicted joint target outside calibrated limits")
        stages.append(dict(phase=name, q_rad=q.tolist(), duration_s=model["durations_s"][i]))
    return dict(model_version=model["version"], scope="simulation_reference", **CONTEXT,
                joint_names=JOINTS, stages=stages)


def fit(args):
    manifest = json.loads((args.train / "manifest.json").read_bytes())
    if manifest["split"] != "train" or manifest["successes"] != manifest["requested"]:
        raise ValueError("Expected a complete training split")
    urdf = args.urdf.read_bytes()
    joints = {j.get("name"): j.find("limit") for j in ET.fromstring(urdf).findall("joint")}
    limits = np.array([[float(joints[n].get(key)) for key in ("lower","upper")] for n in JOINTS])
    demos = [json.loads((args.train / f"{r['id']:04d}" / "demo.json").read_bytes())
             for r in manifest["trials"] if r["success"]]
    if any(d["scene_hash"] != r["scene_hash"] for d, r in
           zip(demos, (row for row in manifest["trials"] if row["success"]))):
        raise ValueError("Demonstration does not match its scene manifest")
    successes = len(demos)
    if len({d["scene_hash"] for d in demos}) != successes or successes < 6:
        raise ValueError("Insufficient independent demonstrations")
    ids = set()
    excluded = 0
    for path in sorted(args.feedback.glob("*.json")) if args.feedback else []:
        row = json.loads(path.read_bytes())
        if row.get("schema") != "nano.left.real-trial.v1" or row.get("split") not in ("train","test"):
            raise ValueError(f"Invalid feedback record {path.name}")
        if not row.get("trial_id") or row["trial_id"] in ids:
            raise ValueError("Missing or duplicate real trial_id")
        ids.add(row["trial_id"])
        if row.get("split") != "train" or row.get("outcome") != "success" or row.get("operator_verified") is not True:
            excluded += 1
            continue
        if any(row.get(k) != v for k,v in CONTEXT.items()) or row.get("joint_names") != JOINTS or row.get("angle_unit") != "rad":
            raise ValueError(f"Frame, units or arm mismatch in {path.name}")
        if not row.get("model_version") or not row.get("calibration_id"):
            raise ValueError("Real demonstrations need model and calibration identifiers")
        validated(row, limits)
        demos.append(row)
    examples = [validated(d, limits) for d in demos]
    picks, goals, labels = map(np.asarray, zip(*examples))
    support = [picks[:successes], goals[:successes]]
    for cloud, pts in zip(support, (picks,goals)):
        for p in pts[successes:]:
            if abs(p[2]-np.median(cloud[:,2])) > 0.001 or np.linalg.norm(cloud[:,:2]-p[:2],axis=1).min()>0.004:
                raise ValueError("Real correction outside this workcell; train a separate skill")
    centres = [pts[:,:2].mean(axis=0) for pts in support]
    weights = []
    sample_weight = np.ones(len(demos))
    sample_weight[successes:] = 3.0
    for i in range(len(PHASES)):
        side = int(i >= 4)
        x = features((picks,goals)[side], centres[side])
        w = x.T * sample_weight
        weights.append(np.linalg.solve(w@x + np.diag([0,1,1,1,1,1])*1e-5, w@labels[:,i]).tolist())
    model = dict(schema=SCHEMA, training_seeds=[manifest["seed"]], joint_names=JOINTS,
                 limits_rad=limits.tolist(), centres_xy=[c.tolist() for c in centres],
                 weights=weights, support_m=[p.tolist() for p in support],
                 parked_rad=[1.28,1.84,limits[2].mean(),1.38,limits[4].mean(),-.25],
                 durations_s=[s["duration_s"] for s in demos[0]["stages"]],
                 simulation_episodes=successes, real_training_episodes=len(demos)-successes,
                 excluded_real_records=excluded, robot_sha256=hashlib.sha256(urdf).hexdigest())
    model["version"]="nano-left-"+hashlib.sha256(json.dumps(model,sort_keys=True).encode()).hexdigest()[:12]
    with args.out.open("x",encoding="utf8") as file:
        json.dump(model,file,indent=2,allow_nan=False)
    print(model["version"],successes,"simulated,",len(demos)-successes,"real")


def main():
    p = argparse.ArgumentParser(description=__doc__)
    subs = p.add_subparsers(dest="command",required=True)
    train = subs.add_parser("fit")
    train.add_argument("--train",type=Path,required=True)
    train.add_argument("--urdf",type=Path,required=True)
    train.add_argument("--feedback",type=Path)
    train.add_argument("--out",type=Path,required=True)
    infer = subs.add_parser("predict")
    infer.add_argument("--model",type=Path,default=Path(__file__).with_name("model.json"))
    infer.add_argument("--request",type=Path,help="JSON request; default stdin")
    feedback = subs.add_parser("feedback-template")
    feedback.add_argument("--model",type=Path,default=Path(__file__).with_name("model.json"))
    feedback.add_argument("--request",type=Path,required=True)
    feedback.add_argument("--trial-id",required=True)
    feedback.add_argument("--out",type=Path,required=True)
    args = p.parse_args()
    if args.command == "fit":
        if args.feedback and not args.feedback.is_dir():
            p.error("Feedback directory not found")
        fit(args)
    else:
        try:
            request = json.loads(args.request.read_bytes()) if args.request else json.load(sys.stdin)
            if any(request.get(k)!=v for k,v in CONTEXT.items()):
                raise ValueError("Expected left arm, base_link, 28 mm block")
            model=json.loads(args.model.read_bytes())
            pick = vec(request["pick_m"], 3)
            goal = vec(request["goal_m"], 3)
            if args.command == "predict":
                result = predict(model,pick,goal)
        except (ValueError,KeyError,TypeError,OSError) as exc:
            print(json.dumps({"status":"rejected","reason":str(exc)},ensure_ascii=False))
            return 2
        if args.command == "feedback-template":
            template = dict(schema="nano.left.real-trial.v1", trial_id=args.trial_id,
                            model_version=model["version"], calibration_id="", split="train",
                            outcome="pending", operator_verified=False, angle_unit="rad",
                            joint_names=JOINTS, **CONTEXT, pick_m=request["pick_m"],
                            goal_m=request["goal_m"], evidence="", stages=[
                                dict(phase=name, q_rad=None) for name in PHASES])
            with args.out.open("x",encoding="utf8") as file:
                json.dump(template,file,indent=2)
        else:
            print(json.dumps(dict(status="ok",**result),allow_nan=False))
    return 0


if __name__ == "__main__":
    sys.exit(main())
