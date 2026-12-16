#!/usr/bin/env python3
"""Shoot real full-process 2x-accelerated H.264 MP4 simulation videos on M3 Max Metal.

For each requested frozen Dora skill:
1. Resets the pure-Rust Metal arena (`nano_sim_server`) to the exact scenario.
2. Starts 640x400 solid 3D URDF video capture at `--sim-fps 10` (exact 0.10 s sim time/frame).
3. Runs the frozen 4-node Dora 0.4.1 skill offline (0 LLM calls).
4. Scores via independent pure-Rust `POST /debug/judge` and asserts `passed == True`.
5. Encodes `camera/%06d.png` via `ffmpeg` at `out_fps = sim_fps * speed` (default 20 fps = exact 2.0x)
   upscaled cleanly to 1280x800 H.264 `yuv420p` (`+faststart`), writes into
   `tools/dora_skill_factory/videos/<skill_id>_2x.mp4`, and updates the frozen skill's frames.
"""

from __future__ import annotations

import argparse
import json
import shutil
import subprocess
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parent
sys.path.insert(0, str(ROOT))
import orchestrate  # noqa: E402

VIDEOS_DIR = ROOT / "videos"


def encode_mp4(cam_dir: Path, out_mp4: Path, out_fps: float, ffmpeg_bin: str) -> dict:
    out_mp4.parent.mkdir(parents=True, exist_ok=True)
    if not shutil.which(ffmpeg_bin):
        import imageio_ffmpeg
        ffmpeg_bin = imageio_ffmpeg.get_ffmpeg_exe()
    cmd = [
        ffmpeg_bin,
        "-y",
        "-framerate",
        f"{out_fps:.3f}",
        "-i",
        str(cam_dir / "%06d.png"),
        "-vf",
        "scale=1280:800:flags=lanczos",
        "-c:v",
        "libx264",
        "-preset",
        "medium",
        "-crf",
        "18",
        "-pix_fmt",
        "yuv420p",
        "-movflags",
        "+faststart",
        str(out_mp4),
    ]
    proc = subprocess.run(cmd, capture_output=True, text=True)
    if proc.returncode != 0:
        raise RuntimeError(f"ffmpeg failed ({proc.returncode}): {proc.stderr[-800:]}")

    ffprobe_bin = str(Path(ffmpeg_bin).with_name("ffprobe"))
    if not shutil.which(ffprobe_bin):
        return dict(size_bytes=out_mp4.stat().st_size, duration=len(list(cam_dir.glob("*.png"))) / out_fps)
    probe = subprocess.run(
        [
            ffprobe_bin,
            "-v",
            "error",
            "-select_streams",
            "v:0",
            "-show_entries",
            "stream=codec_name,width,height,r_frame_rate,nb_frames,duration,pix_fmt",
            "-of",
            "json",
            str(out_mp4),
        ],
        capture_output=True,
        text=True,
    )
    info = {}
    if probe.returncode == 0:
        streams = json.loads(probe.stdout).get("streams", [])
        if streams:
            info = streams[0]
    info["size_bytes"] = out_mp4.stat().st_size
    return info


def record_one(
    skill_id: str,
    arena_url: str,
    dora_bin: str,
    python_bin: str,
    ffmpeg_bin: str,
    sim_fps: int,
    speed: float,
) -> dict:
    scenario_path = orchestrate.SCENARIOS_DIR / f"{skill_id}.json"
    pkg_dir = orchestrate.SKILLS_DIR / skill_id
    skill_script = pkg_dir / "skill_node.py"
    if not scenario_path.is_file() or not skill_script.is_file():
        raise FileNotFoundError(f"Missing scenario or frozen skill for '{skill_id}'")

    scenario = json.loads(scenario_path.read_text(encoding="utf-8"))
    run_dir = orchestrate.RUNS_DIR / f"_video_{skill_id}"
    if run_dir.exists():
        shutil.rmtree(run_dir)
    run_dir.mkdir(parents=True, exist_ok=True)

    t0 = time.monotonic()
    # 1. Reset arena
    orchestrate.http_json(
        arena_url,
        "POST",
        "/reset",
        {
            "scene": scenario["scene"],
            "robot_start": scenario.get("robot_start", [0.0, 0.0, 0.0]),
            "dynamic_objects": scenario.get("dynamic_objects", []),
        },
    )
    # 2. Start high-density solid 3D URDF capture
    start_res = orchestrate.http_json(
        arena_url,
        "POST",
        "/video/start",
        {"out_dir": str(run_dir), "fps": sim_fps, "robot": "Adora Nano", "view": "operator"},
    )
    stride_ticks = int(start_res.get("stride_ticks", max(1, 100 // sim_fps)))
    actual_sim_fps = 100.0 / float(stride_ticks)

    # 3. Execute real frozen 4-node Dora 0.4.1 dataflow
    df_path = run_dir / "dataflow.yml"
    orchestrate.write_dataflow_yaml(df_path, skill_script, arena_url, python_bin)
    timeout_s = max(1800 if sys.platform == "win32" else 960, int(scenario.get("timeout_s", 360)) + 480)
    timed_out = False
    try:
        proc = subprocess.run(
            [dora_bin, "run", str(df_path)],
            cwd=str(run_dir),
            capture_output=True,
            text=True,
            timeout=timeout_s,
        )
        rc = proc.returncode
        log_text = (proc.stdout or "") + "\n" + (proc.stderr or "")
    except subprocess.TimeoutExpired as exc:
        timed_out = True
        rc = 124
        log_text = ((exc.stdout or "") if isinstance(exc.stdout, str) else "") + "\n--- TIMEOUT ---\n"
    (run_dir / "dora.log").write_text(log_text, encoding="utf-8")

    # 4. Stop video & score via pure-Rust judge
    vstop = orchestrate.http_json(arena_url, "POST", "/video/stop", {})
    verdict = orchestrate.http_json(
        arena_url,
        "POST",
        "/debug/judge",
        {
            "predicates": scenario["judge_predicates"],
            "write_result_path": str(run_dir / "result.json"),
        },
    )
    wall_s = round(time.monotonic() - t0, 2)
    frames = int(vstop.get("video_frames", 0))
    sim_time_s = float(verdict.get("sim_time_s", 0.0))
    passed = bool(verdict.get("passed")) and not timed_out and rc == 0

    print(
        f"[video {skill_id}] passed={passed} ticks={verdict.get('tick')} "
        f"sim_t={sim_time_s:.2f}s wall_t={wall_s}s frames={frames} "
        f"(actual_sim_fps={actual_sim_fps:.2f}, dora_rc={rc})",
        flush=True,
    )
    for chk in verdict.get("checks", []):
        mark = "PASS" if chk.get("passed") else "FAIL"
        print(f"    [{mark}] {chk.get('name')}: {chk.get('detail')}", flush=True)
    if not passed:
        raise RuntimeError(f"Video capture for {skill_id} failed physical judge!")

    # 5. Encode crisp 1280x800 H.264 2x MP4
    out_fps = actual_sim_fps * speed
    speed_tag = f"{int(speed)}x" if float(speed).is_integer() else f"{speed:.1f}x"
    out_mp4 = VIDEOS_DIR / f"{skill_id}_{speed_tag}.mp4"
    stream_info = encode_mp4(run_dir / "camera", out_mp4, out_fps, ffmpeg_bin)

    # Also refresh frozen skill package's camera/ + recording.json so Studio scrubber gets 10fps frames!
    pkg_cam = pkg_dir / "camera"
    if pkg_cam.exists():
        shutil.rmtree(pkg_cam)
    shutil.copytree(run_dir / "camera", pkg_cam)
    if (run_dir / "result.json").is_file():
        shutil.copy2(run_dir / "result.json", pkg_dir / "verdict.json")
    for fname in ("recording.json", "frame.png", "result.json"):
        src = run_dir / fname
        if src.is_file():
            shutil.copy2(src, pkg_dir / fname)

    entry = {
        "skill_id": skill_id,
        "title": scenario["title"],
        "passed": passed,
        "ticks": verdict.get("tick"),
        "sim_time_s": round(sim_time_s, 2),
        "wall_time_s": wall_s,
        "capture_sim_fps": round(actual_sim_fps, 2),
        "speed_multiplier": speed,
        "output_fps": round(out_fps, 2),
        "frames": frames,
        "mp4_path": str(out_mp4),
        "video_duration_s": round(float(stream_info.get("duration", 0.0)), 2),
        "resolution": f"{stream_info.get('width', 1280)}x{stream_info.get('height', 800)}",
        "codec": stream_info.get("codec_name", "h264"),
        "size_bytes": stream_info.get("size_bytes", 0),
        "checks": verdict.get("checks", []),
    }
    print(
        f"[video {skill_id}] ENCODED -> {out_mp4} "
        f"({entry['resolution']}, {entry['output_fps']} fps, {entry['video_duration_s']}s = "
        f"{sim_time_s / max(entry['video_duration_s'], 0.01):.2f}x, {entry['size_bytes']/1024:.0f} KB)",
        flush=True,
    )
    return entry


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--arena", default="http://127.0.0.1:8766")
    ap.add_argument("--dora-bin", default=str(Path.home() / ".cargo/bin/dora"))
    ap.add_argument("--python-bin", default=sys.executable)
    ap.add_argument("--ffmpeg", default="/opt/homebrew/bin/ffmpeg")
    ap.add_argument("--sim-fps", type=int, default=10, help="Sim capture fps (10 -> 0.10s/frame)")
    ap.add_argument("--speed", type=float, default=2.0, help="Playback speed multiplier (default 2.0)")
    ap.add_argument("skills", nargs="+", help="Frozen skill IDs to shoot")
    args = ap.parse_args()

    health = orchestrate.http_json(args.arena, "GET", "/health")
    print(f"[record_videos] Arena healthy: {health}", flush=True)

    VIDEOS_DIR.mkdir(parents=True, exist_ok=True)
    manifest_path = VIDEOS_DIR / "manifest.json"
    existing = {}
    if manifest_path.is_file():
        try:
            for item in json.loads(manifest_path.read_text(encoding="utf-8")):
                existing[item["skill_id"]] = item
        except Exception:
            pass

    failures = []
    for sid in args.skills:
        item = None
        for attempt in (1, 2):
            try:
                item = record_one(
                    skill_id=sid,
                    arena_url=args.arena,
                    dora_bin=args.dora_bin,
                    python_bin=args.python_bin,
                    ffmpeg_bin=args.ffmpeg,
                    sim_fps=args.sim_fps,
                    speed=args.speed,
                )
                break
            except Exception as exc:
                print(f"[video {sid}] attempt {attempt} failed: {exc}", flush=True)
                if attempt == 2:
                    failures.append(sid)
        if item is not None:
            existing[sid] = item
            manifest_path.write_text(
                json.dumps([existing[k] for k in sorted(existing)], indent=2),
                encoding="utf-8",
            )
    if failures:
        raise SystemExit(f"Failed videos: {failures}")
    print("\n=== ALL REQUESTED 2x VIDEOS RECORDED & VERIFIED ===", flush=True)


if __name__ == "__main__":
    main()
