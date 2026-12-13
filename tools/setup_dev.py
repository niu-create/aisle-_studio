#!/usr/bin/env python3
"""Verify or bootstrap a local AISLE Studio source-development environment.

Usage:
    python3 tools/setup_dev.py --check   # Read-only readiness check (CI / onboarding)
    python3 tools/setup_dev.py           # Clone/pin AISLE runtime, install .venv-aisle, fetch G1 meshes
"""

from __future__ import annotations

import argparse
import os
from pathlib import Path
import re
import shutil
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[1]
AISLE_REPO = "https://github.com/moxin-org/AISLE.git"
AISLE_COMMIT = "dbd34a71b6f82a011541b433306ca7e6a705e823"
PYTHON_PACKAGES = [
    "numpy==2.5.5",
    "pillow==13.0.0",
    "dimforge-nexus3d==0.2.1",
    "pyarrow==26.0.1",
    "pyyaml==6.0.3",
    "opencv-python-headless==5.1.0.95",
    "scipy==1.18.1",
]
REQUIRED_IMPORTS = ("numpy", "PIL", "nexus3d", "pyarrow", "yaml", "cv2", "scipy")


def resolve_aisle_root() -> Path:
    if env := os.environ.get("DOROBOT_AISLE_ROOT"):
        return Path(env).expanduser().resolve()
    for candidate in (ROOT.parent / "aisle-workbench-runtime", ROOT.parent / "AISLE"):
        if candidate.is_dir():
            return candidate.resolve()
    return (ROOT.parent / "aisle-workbench-runtime").resolve()


def resolve_python() -> Path | None:
    if env := os.environ.get("DOROBOT_AISLE_PYTHON"):
        p = Path(env).expanduser()
        if p.is_file():
            return p
    local = ROOT / ".venv-aisle/bin/python"
    if local.is_file():
        return local
    return None


def git_head(repo: Path) -> str | None:
    if not (repo / ".git").exists():
        return None
    proc = subprocess.run(
        ["git", "-C", str(repo), "rev-parse", "HEAD"],
        text=True,
        capture_output=True,
    )
    return proc.stdout.strip() if proc.returncode == 0 else None


def check_g1_meshes() -> tuple[int, int]:
    urdf = ROOT / "data/g1/g1.urdf"
    if not urdf.is_file():
        return 0, 1
    refs = sorted(set(re.findall(r'filename="([^"]+)"', urdf.read_text())))
    present = sum(
        1
        for ref in refs
        if (urdf.parent / ref).is_file() and (urdf.parent / ref).stat().st_size > 0
    )
    return present, len(refs)


def check_python_imports(python_bin: Path) -> list[str]:
    script = (
        "import importlib, json; "
        f"mods = {list(REQUIRED_IMPORTS)!r}; "
        "missing = [];\n"
        "for m in mods:\n"
        "    try: importlib.import_module(m)\n"
        "    except Exception: missing.append(m)\n"
        "print(json.dumps(missing))"
    )
    proc = subprocess.run(
        [str(python_bin), "-c", script], text=True, capture_output=True
    )
    if proc.returncode != 0:
        return list(REQUIRED_IMPORTS)
    import json

    try:
        return json.loads(proc.stdout.strip())
    except Exception:
        return list(REQUIRED_IMPORTS)


def run_check() -> int:
    ok = True

    def report(status: str, label: str, detail: str) -> None:
        nonlocal ok
        if status == "FAIL":
            ok = False
        print(f"[{status:4}] {label}: {detail}")

    # 1. Rust toolchain
    cargo = shutil.which("cargo")
    rustc = shutil.which("rustc")
    if cargo and rustc:
        ver = subprocess.run(
            [rustc, "--version"], text=True, capture_output=True
        ).stdout.strip()
        report("OK", "Rust toolchain", ver)
    else:
        report("FAIL", "Rust toolchain", "cargo/rustc not found on PATH")

    # 2. AISLE runtime checkout
    aisle = resolve_aisle_root()
    if aisle.is_dir():
        head = git_head(aisle)
        if head == AISLE_COMMIT:
            report("OK", "AISLE runtime", f"{aisle} @ {head[:12]}")
        elif head:
            report(
                "WARN",
                "AISLE runtime",
                f"{aisle} @ {head[:12]} (README pins {AISLE_COMMIT[:12]})",
            )
        else:
            report("OK", "AISLE runtime", f"{aisle} (non-git checkout)")
    else:
        report(
            "FAIL",
            "AISLE runtime",
            f"Not found at {aisle}. Run `python3 tools/setup_dev.py` or set DOROBOT_AISLE_ROOT.",
        )

    # 3. Python runtime & packages
    py = resolve_python()
    if py:
        missing = check_python_imports(py)
        if not missing:
            report("OK", "AISLE Python", f"{py} (all {len(REQUIRED_IMPORTS)} packages importable)")
        else:
            report(
                "FAIL",
                "AISLE Python",
                f"{py} missing packages: {', '.join(missing)}",
            )
    else:
        report(
            "FAIL",
            "AISLE Python",
            "No .venv-aisle or DOROBOT_AISLE_PYTHON found. Run `python3 tools/setup_dev.py`.",
        )

    # 4. Unitree G1 meshes
    present, total = check_g1_meshes()
    if total > 0 and present == total:
        report("OK", "Unitree G1 meshes", f"{present}/{total} meshes present")
    else:
        report(
            "FAIL",
            "Unitree G1 meshes",
            f"{present}/{total} meshes present. Run `python3 tools/fetch_robot_meshes.py g1`.",
        )

    # 5. Optional authoring & media helpers
    for tool, purpose in (
        ("ffmpeg", "video export/encoding"),
        ("uv", "Python environment bootstrap"),
        ("octos", "DeepSeek AI authoring (optional; offline reference works without it)"),
        ("codex", "Codex AI authoring (optional; offline reference works without it)"),
    ):
        found = shutil.which(tool)
        if found:
            report("OK", f"Tool `{tool}`", found)
        else:
            report("INFO", f"Tool `{tool}`", f"not installed ({purpose})")

    return 0 if ok else 1


def run_bootstrap() -> int:
    aisle = resolve_aisle_root()
    if not aisle.exists():
        print(f"Cloning {AISLE_REPO} into {aisle} ...")
        subprocess.run(["git", "clone", AISLE_REPO, str(aisle)], check=True)
    if (aisle / ".git").exists() and git_head(aisle) != AISLE_COMMIT:
        print(f"Checking out pinned AISLE commit {AISLE_COMMIT[:12]} ...")
        subprocess.run(["git", "-C", str(aisle), "fetch", "--all"], check=True)
        subprocess.run(
            ["git", "-C", str(aisle), "checkout", "--detach", AISLE_COMMIT], check=True
        )

    venv = ROOT / ".venv-aisle"
    py = venv / "bin/python"
    if not py.is_file():
        uv = shutil.which("uv")
        if not uv:
            print("error: `uv` is required to create .venv-aisle", file=sys.stderr)
            return 1
        print(f"Creating Python 3.13 environment at {venv} ...")
        subprocess.run([uv, "venv", "--python", "3.13", str(venv)], check=True)
        subprocess.run(
            [uv, "pip", "install", "--python", str(py), *PYTHON_PACKAGES], check=True
        )

    present, total = check_g1_meshes()
    if present < total:
        print("Fetching Unitree G1 meshes ...")
        subprocess.run(
            [sys.executable, str(ROOT / "tools/fetch_robot_meshes.py"), "g1"],
            check=True,
        )

    print("\nBootstrap complete. Running environment check:")
    return run_check()


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--check",
        action="store_true",
        help="Verify the local development setup without modifying anything.",
    )
    args = parser.parse_args()
    return run_check() if args.check else run_bootstrap()


if __name__ == "__main__":
    raise SystemExit(main())
