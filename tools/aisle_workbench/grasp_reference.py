"""Offline lookup for an exported Nano grasp skill. Uses only the Python standard library."""
import json
import math
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parent.parent


def number(value):
    if type(value) not in (int, float) or not math.isfinite(value):
        raise ValueError("Expected a finite number")
    return value


def vector(value):
    if not isinstance(value, list) or len(value) != 3:
        raise ValueError("Expected three coordinates in metres")
    return [number(x) for x in value]


def lookup(request, library):
    spec = library["spec"]
    if not isinstance(request, dict) or set(request) != set(library["example"]):
        raise ValueError("Expected fields: " + ", ".join(library["example"]))
    if request["arm"] != spec["arm"] or request["frame"] != spec["frame"]:
        raise ValueError("Arm or coordinate frame mismatch")
    size = vector(request["size_m"])
    pick = vector(request["pick_m"])
    yaw = number(request["yaw_rad"])
    goal = vector(request["goal_m"]) if "goal_m" in request else None
    best = None
    limits = library["search_limits"]
    if any(abs(x-y) > limits["size_m"] for x, y in zip(size, spec["size_m"])):
        return {"status": "no_reference", "reason": "size outside library"}
    for row in library["references"]:
        target = row["target"]
        angle = abs(math.remainder(yaw - target["yaw_rad"], math.pi))
        if angle > limits["yaw_rad"]:
            continue
        pairs = [(pick, target["pick_m"])]
        if goal is not None:
            pairs.append((goal, target["goal_m"]))
        if any(abs(a[2] - b[2]) > limits["height_m"] for a, b in pairs):
            continue
        errors = [math.dist(a, b) for a, b in pairs]
        if max(errors) > limits["position_m"]:
            continue
        score = sum(errors) / limits["position_m"] + angle / limits["yaw_rad"]
        if best is None or score < best[0]:
            best = (score, row, errors, angle)
    if best is None:
        return {"status": "no_reference", "reason": "pose outside library"}
    _, row, errors, angle = best
    return dict(status="simulation_reference", execution_authorized=False,
                skill_id=library["id"], spec=spec, reference=row,
                pick_error_m=errors[0], goal_error_m=errors[1] if goal else None,
                yaw_error_rad=angle)


def main():
    octos = len(sys.argv) == 2 and sys.argv[1] == "--octos"
    try:
        if len(sys.argv) != 2:
            raise ValueError("Pass a request JSON path or --octos")
        source = sys.stdin.buffer.read() if octos else Path(sys.argv[1]).read_bytes()
        library = json.loads((ROOT / "references.json").read_bytes())
        result = lookup(json.loads(source), library)
    except (OSError, ValueError, KeyError, TypeError, OverflowError) as error:
        result = {"status": "invalid_request_or_library", "reason": str(error)}
    ok = result["status"] == "simulation_reference"
    if octos:
        print(json.dumps({"success": ok, "output": json.dumps(result, allow_nan=False)}))
    else:
        print(json.dumps(result, indent=2, allow_nan=False))
    return 0 if ok else 2


if __name__ == "__main__":
    sys.exit(main())
