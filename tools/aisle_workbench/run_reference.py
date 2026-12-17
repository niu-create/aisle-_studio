"""Offline runtime for one successful Studio run. Only reads the bundled data."""
import hashlib
import json
from pathlib import Path
import sys


def lookup(root, request):
    if not isinstance(request, dict) or set(request) - {"start", "count"}:
        raise ValueError("Use {} for the overview or supply start and an optional count")
    ref = json.loads((root / "references.json").read_bytes())
    if ref.get("task_success") is not True:
        raise ValueError("No successful reference")
    output = dict(status="simulation_reference", simulation_only=True, execution_authorized=False,
                  reference=ref)
    if request:
        start, count = request.get("start"), request.get("count", 1)
        if type(start) is not int or not 0 <= start < ref["sample_count"]:
            raise ValueError("Sample index outside this recording")
        if type(count) is not int or not 1 <= count <= 25:
            raise ValueError("Request between 1 and 25 samples")
        data = (root / "samples.json").read_bytes()
        if hashlib.sha256(data).hexdigest() != ref["samples_sha256"]:
            raise ValueError("Sample data checksum mismatch")
        samples = json.loads(data)
        if len(samples) != ref["sample_count"]:
            raise ValueError("Incomplete sample data")
        output.update(start=start, samples=samples[start:start + count])
    return output


def main():
    octos = sys.argv[1:] == ["--octos"]
    try:
        if len(sys.argv) != 2:
            raise ValueError("Pass a request JSON path or --octos")
        raw = sys.stdin.buffer.read() if octos else Path(sys.argv[1]).read_bytes()
        result = lookup(Path(__file__).resolve().parent.parent, json.loads(raw))
        payload = json.dumps(result, allow_nan=False)
        ok = True
    except (OSError, ValueError, TypeError, KeyError, OverflowError) as exc:
        ok = False
        payload = json.dumps(dict(status="invalid_request_or_library", reason=str(exc)))
    print(json.dumps(dict(success=ok, output=payload)) if octos else payload)
    return 0 if ok else 2


if __name__ == "__main__":
    sys.exit(main())
