#!/usr/bin/env python3
"""agent_checkpoint.py: Fast zero-switch multi-camera stitched checkpoint helper for Multimodal Agent-in-the-Loop control.

Supports two modes via environment variables:
  - `NANO_FULL_AGENT_ASSIST=1` (`--full-agent-assist`): Intervenes at all 5 critical pre-trigger physical checkpoints:
      1. `1_cup_preclose`              (Right Arm A seated beside paper cup right before `grip_close`)
      2. `2_block_preclose`            (Left Arm B seated around black block right before `grip_close`)
      3. `3_block_above_cup`           (Left Arm B holding black block over held paper cup mouth right before `grip_open`)
      4. `4_drawer_handle_preclose`    (Left Arm B leveled horizontal jaws seated around upper drawer handle right before `grip_close`)
      5. `5_cup_in_drawer_prerelease`  (Right Arm A holding cup-with-block at target open-drawer placement pose right before `grip_open`)
  - `NANO_AGENT_ASSIST=1` (`--agent-assist`): Intervenes only at `4_drawer_handle_preclose`.
"""
import base64
import io
import json
import os
import pathlib
import time

import cv2
import numpy as np
from PIL import Image

_GLOBAL_CHECKPOINT_SEQ = 0
_RUN_START_MONOTONIC = time.monotonic()


def reset_checkpoint_seq():
    global _GLOBAL_CHECKPOINT_SEQ, _RUN_START_MONOTONIC
    _GLOBAL_CHECKPOINT_SEQ = 0
    _RUN_START_MONOTONIC = time.monotonic()
    if os.name == "posix":
        for p_str in ("/tmp/nano_agent_checkpoint.json", "/tmp/nano_agent_decision.json"):
            try:
                pathlib.Path(p_str).unlink(missing_ok=True)
            except Exception:
                pass


def is_checkpoint_enabled(stage_name: str) -> bool:
    full_on = os.environ.get("NANO_FULL_AGENT_ASSIST", "").strip().lower() in ("1", "true", "yes")
    if full_on:
        return True
    drawer_on = os.environ.get("NANO_AGENT_ASSIST", "").strip().lower() in ("1", "true", "yes")
    if drawer_on and "drawer_handle" in stage_name:
        return True
    return False


def run_visual_checkpoint(
    sess,
    out_dir,
    stage_name: str,
    hold_arm: str,
    get_panels_fn,
    get_state_dict_fn,
    apply_delta_fn,
    max_rounds: int = 2,
    wait_timeout_s: float = 22.0,
    auto_pass_fn=None,
) -> list:
    """Pause safely in low-current `cool_hold`, stream a single stitched multi-camera JPEG inline,
    wait up to `wait_timeout_s` for Agent `(dx_m, dy_m, dz_m, recheck)` decision, and apply 3D adjustment.
    When `auto_pass_fn` confirms onboard sub-4mm visual bullseye (and `NANO_FORCE_ALL_PAUSES` is unset),
    logs `AGENT_AUTO_VERIFIED:` with elapsed time and glides straight through in < 60 ms without cloud freeze!
    """
    global _GLOBAL_CHECKPOINT_SEQ
    if not is_checkpoint_enabled(stage_name):
        return []

    out_dir = pathlib.Path(out_dir)
    force_all = os.environ.get("NANO_FORCE_ALL_PAUSES", "").strip().lower() in ("1", "true", "yes")
    if (not force_all) and auto_pass_fn is not None:
        try:
            ap_info = auto_pass_fn()
            if isinstance(ap_info, dict) and ap_info.get("auto_pass"):
                elapsed_s = round(time.monotonic() - _RUN_START_MONOTONIC, 1)
                rec_auto = {
                    "stage": stage_name,
                    "auto_pass": True,
                    "elapsed_s": elapsed_s,
                    **get_state_dict_fn(),
                    **ap_info,
                }
                print("AGENT_AUTO_VERIFIED:" + json.dumps(rec_auto, ensure_ascii=False), flush=True)
                return [rec_auto]
        except Exception:
            pass

    chk_file = pathlib.Path("/tmp/nano_agent_checkpoint.json") if os.name == "posix" else (out_dir / "agent_checkpoint.json")
    dec_file = pathlib.Path("/tmp/nano_agent_decision.json") if os.name == "posix" else (out_dir / "agent_decision.json")
    rounds_log = []

    for r_idx in range(max_rounds):
        try:
            if dec_file.exists():
                dec_file.unlink()
            if chk_file.exists():
                chk_file.unlink()
        except Exception:
            pass

        seq = _GLOBAL_CHECKPOINT_SEQ
        _GLOBAL_CHECKPOINT_SEQ += 1

        panels_raw = get_panels_fn()
        rendered = []
        for idx_p, item in enumerate(panels_raw):
            im_src, label, draw_fn = item if len(item) == 3 else (item[0], item[1], None)
            if im_src is not None:
                p_im = cv2.resize(im_src, (320, 240), interpolation=cv2.INTER_AREA)
            else:
                p_im = np.zeros((240, 320, 3), dtype=np.uint8)
            if draw_fn is not None:
                draw_fn(p_im)
            cv2.putText(p_im, label, (6, 18), cv2.FONT_HERSHEY_SIMPLEX, 0.48, (255, 240, 60), 1, cv2.LINE_AA)
            rendered.append(p_im)

        combo_rgb = np.hstack(rendered)
        combo_p = out_dir / f"ag-seq{seq:02d}-{stage_name}-r{r_idx}-combo.jpg"
        buf_io = io.BytesIO()
        Image.fromarray(combo_rgb).save(buf_io, format="JPEG", quality=78)
        combo_bytes = buf_io.getvalue()
        combo_p.write_bytes(combo_bytes)
        combo_b64 = base64.b64encode(combo_bytes).decode("ascii")

        cool_res = {}
        if hold_arm in ("A", "B"):
            try:
                cool_res = sess.call({"op": "cool_hold", "arm": hold_arm, "torque_cap": 215})
            except Exception:
                pass

        chk_payload = {
            "seq": seq,
            "stage": stage_name,
            "round": r_idx,
            "hold_arm": hold_arm,
            "hold_pos6": cool_res.get("pos"),
            **get_state_dict_fn(),
            "combo_jpg": str(combo_p),
            "decision_file": str(dec_file),
        }
        chk_file.write_text(json.dumps(chk_payload, ensure_ascii=False), encoding="utf-8")
        stream_payload = dict(chk_payload, combo_b64=combo_b64)
        print("AGENT_CHECKPOINT_READY:" + json.dumps(stream_payload, ensure_ascii=False), flush=True)

        dec = None
        eff_timeout_s = min(25.0, max(5.0, float(os.environ.get("NANO_AGENT_TIMEOUT_S", wait_timeout_s))))
        t_w0 = time.monotonic()
        while time.monotonic() - t_w0 < eff_timeout_s:
            if dec_file.is_file():
                try:
                    dec = json.loads(dec_file.read_text(encoding="utf-8"))
                    break
                except Exception:
                    pass
            time.sleep(0.05)
        try:
            if dec_file.exists():
                dec_file.unlink()
            if chk_file.exists():
                chk_file.unlink()
        except Exception:
            pass

        if not dec:
            rounds_log.append({"seq": seq, "round": r_idx, "timeout_auto_proceed": True})
            break

        dx_m = max(-0.045, min(0.045, float(dec.get("dx_m", 0.0))))
        dy_m = max(-0.055, min(0.055, float(dec.get("dy_m", 0.0))))
        dz_m = max(-0.045, min(0.045, float(dec.get("dz_m", 0.0))))
        moved = (abs(dx_m) >= 0.001 or abs(dy_m) >= 0.001 or abs(dz_m) >= 0.001)
        new_state = apply_delta_fn(dx_m, dy_m, dz_m) if moved else get_state_dict_fn()
        rounds_log.append({
            "seq": seq,
            "round": r_idx,
            "decision": dec,
            "after_state": new_state,
        })
        if not bool(dec.get("recheck", False)):
            break

    return rounds_log
