#!/usr/bin/env python3
"""calib_teach.py: hand-guided grasp calibration for Nano right arm (A) and left arm (B).

Both arms are switched to zero torque (they must start folded/resting) and their joint ticks are streamed read-only.
Sequence (each step is detected automatically by "arm moved, then held still for ~2 s"):
  0) right wrist camera (arm A at its resting observation pose) locates an object on the floor
  1) operator puts the RIGHT jaws around that object at floor level and holds still   -> records A grasp ticks
  2) operator lifts the LEFT arm so the left wrist camera looks down at an object in front-left, holds still
                                                                                       -> records OBS_B + left detection
  3) operator puts the LEFT jaws around that object at floor level and holds still    -> records B grasp ticks
The camera-predicted object position vs. the taught jaw position gives each arm's polar grasp offsets,
written to references/grasp_calibration.json and used by clean_trash.py.
"""
import base64
import json
import math
import os
import sys
import threading
import time
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
SKILL = HERE.parent
SKILLS_ROOT = SKILL.parent
sys.path.insert(0, str(SKILLS_ROOT / "nano-right-ground-grasp" / "robot"))
sys.path.insert(0, str(SKILLS_ROOT / "nano-right-ground-grasp" / "scripts"))
sys.path.insert(0, str(SKILLS_ROOT / "nano-mobile-grasp" / "scripts"))
sys.path.insert(0, str(HERE))
import paramiko  # noqa: E402
import rkin  # noqa: E402
import mobile_grasp as mg  # noqa: E402
import multi_cam_locator as mcl  # noqa: E402
import trash_perception as tp  # noqa: E402
import octos_tool  # noqa: E402

OUT = SKILL / "references" / "grasp_calibration.json"
SNAP = SKILL / "output" / "calib"
J1_TURRET_XY = (0.0388, 0.0)
DUR_S = int(os.environ.get("CALIB_DURATION_S", "600"))


def log(*a):
    print(time.strftime("%H:%M:%S"), *a, flush=True)


REMOTE = r'''
import sys, time, json, fcntl, pathlib
d = pathlib.Path(%(rdir)r); d.mkdir(parents=True, exist_ok=True)
s = d / "sts.py"
if not s.exists():
    s.write_text(%(sts_src)r, encoding="utf-8")
sys.path.insert(0, str(d))
import sts
la = open("/tmp/dora-control-arma.lock", "w"); fcntl.flock(la, fcntl.LOCK_EX | fcntl.LOCK_NB)
A = sts.Bus(%(pa)r).__enter__(); B = sts.Bus(%(pb)r).__enter__()
def rd(bus):
    out = []
    for i in range(1, 7):
        v = None
        for _ in range(3):
            try:
                v = bus.r2(i, sts.PRESENT_POS); break
            except Exception:
                time.sleep(0.004)
        out.append(v)
    return out
for bus in (A, B):
    for i in range(1, 7):
        try: bus.w1(i, sts.TORQUE_ENABLE, 0)
        except Exception: pass
t0 = time.time()
while time.time() - t0 < %(dur)d:
    print("P:" + json.dumps({"t": round(time.time() - t0, 2), "A": rd(A), "B": rd(B)}), flush=True)
    time.sleep(0.1)
'''


class Stream:
    def __init__(self):
        sts_src = (SKILLS_ROOT / "nano-right-ground-grasp" / "robot" / "sts.py").read_text(encoding="utf-8")
        host = octos_tool.DEFAULT_HOST
        user, ip = host.split("@")
        self.cl = paramiko.SSHClient()
        self.cl.set_missing_host_key_policy(paramiko.AutoAddPolicy())
        self.cl.connect(ip, username=user, password=octos_tool.password_for(host), look_for_keys=False, allow_agent=False, timeout=10)
        code = REMOTE % dict(rdir=mg.RDIR, sts_src=sts_src, pa=mg.PORT_A, pb=mg.PORT_B, dur=DUR_S)
        b64 = base64.b64encode(code.encode("utf-8")).decode("ascii")
        self.sin, self.sout, self.serr = self.cl.exec_command(
            f'"{mg.RPY}" -u -B -c "import base64; exec(base64.b64decode(\'{b64}\').decode())"', timeout=DUR_S + 30)
        self.hist = []
        self.lock = threading.Lock()
        self.alive = True
        threading.Thread(target=self._rx, daemon=True).start()

    def _rx(self):
        for line in self.sout:
            line = line.strip()
            if line.startswith("P:"):
                d = json.loads(line[2:])
                with self.lock:
                    self.hist.append(d)
                    self.hist = self.hist[-80:]
        self.alive = False

    def last(self):
        with self.lock:
            return dict(self.hist[-1]) if self.hist else None

    def stable(self, key, secs=2.0, tol=12):
        with self.lock:
            h = list(self.hist)
        n = int(secs / 0.1)
        if len(h) < n:
            return None
        win = [x[key][:5] for x in h[-n:]]
        if any(v is None for w in win for v in w):
            return None
        arr = np.array(win, dtype=float)
        if float((arr.max(axis=0) - arr.min(axis=0)).max()) <= tol:
            return [int(round(v)) for v in arr.mean(axis=0)] + [h[-1][key][5]]
        return None


def maxdiff(a, b):
    return max(abs(int(x) - int(y)) for x, y in zip(a[:5], b[:5]))


def polar(p):
    dx, dy = float(p[0]) - J1_TURRET_XY[0], float(p[1]) - J1_TURRET_XY[1]
    return math.hypot(dx, dy), math.atan2(dy, dx)


def solve_offsets(bot, obs5, det, grasp5):
    arm = rkin.Arm(bot)
    raw = {str(i): int(obs5[i - 1]) for i in range(1, 6)}
    pc, Rc = arm.cam(raw)
    p_obj = pc + Rc @ (np.asarray(det["xyz_cam_m"], dtype=float) * arm.S)
    jaw = arm.jaw({str(i): int(grasp5[i - 1]) for i in range(1, 6)})
    r_o, th_o = polar(p_obj)
    r_j, th_j = polar(jaw)
    return {
        "bot": bot,
        "obs_pos5": [int(v) for v in obs5[:5]],
        "grasp_pos5": [int(v) for v in grasp5[:5]],
        "kind": det.get("kind"),
        "object_arm_m": [round(float(v), 4) for v in p_obj],
        "jaw_arm_m": [round(float(v), 4) for v in jaw],
        "rad_off_m": round(r_o - r_j, 4),
        "tan_off_m": round(r_j * math.sin(th_j - th_o), 4),
        "z_off_m": round(float(jaw[2] - p_obj[2]), 4),
        "jaw_floor_z_m": round(float(jaw[2]), 4),
        "object_height_mm": det.get("height_above_floor_mm"),
    }


def detect(bot, pos5, kind_pref=None):
    try:
        if bot == "A":
            im, _, dep, intr, _ = mcl.fetch_rwrist_rgbd(fresh=True)
        else:
            r = mcl.fetch_lwrist_rgbd(4)
            im, dep, intr = r[0], r[2], r[3]
        sc = tp.detect_wrist_scene_3d(im, dep, intr, pos5, bot=bot)
        items = sc.get("trash_items") or []
        if kind_pref:
            items = sorted(items, key=lambda x: 0 if x["kind"] == kind_pref else 1)
        if items:
            SNAP.mkdir(parents=True, exist_ok=True)
            im.save(SNAP / f"{time.strftime('%Y%m%d-%H%M%S')}-{bot}-obs.jpg")
        return items[0] if items else None
    except Exception as exc:
        log("detect error", bot, repr(exc)[:160])
        return None


def main():
    st = Stream()
    t_end = time.time() + DUR_S
    while st.last() is None and time.time() < t_end:
        time.sleep(0.2)
    cur = st.last()
    log("arms streaming. A=", cur["A"], "B=", cur["B"])
    result = {"time": time.strftime("%Y-%m-%d %H:%M:%S")}
    OUT.parent.mkdir(parents=True, exist_ok=True)

    # 0) right wrist sees an object while A rests at its observation pose
    det_a = None
    while det_a is None and time.time() < t_end:
        a_obs = st.stable("A", 1.0)
        if a_obs:
            det_a = detect("A", a_obs[:5], "black_block")
        if det_a is None:
            time.sleep(1.0)
    log("STEP0 right-wrist object:", det_a and det_a["kind"], det_a and det_a["xyz_chassis_m"])
    result["A_obs_det"] = det_a

    # 1) right jaws placed around the object near the floor
    a_grasp = None
    while a_grasp is None and time.time() < t_end:
        s = st.stable("A", 2.0)
        if s and maxdiff(s, a_obs) > 120 and rkin.Arm("A").jaw({str(i): s[i - 1] for i in range(1, 6)})[2] < -0.20:
            a_grasp = s
        time.sleep(0.2)
    if a_grasp:
        result["A"] = solve_offsets("A", a_obs, det_a, a_grasp)
        log("STEP1 right taught:", json.dumps(result["A"], ensure_ascii=False))
        OUT.write_text(json.dumps(result, ensure_ascii=False, indent=1), encoding="utf-8")

    # 2) left arm raised so its wrist camera looks at an object in front-left
    b_rest = st.last()["B"]
    b_obs, det_b = None, None
    last_try = None
    while det_b is None and time.time() < t_end:
        s = st.stable("B", 1.5)
        if s and maxdiff(s, b_rest) > 150 and (last_try is None or maxdiff(s, last_try) > 25):
            last_try = s
            d = detect("B", s[:5])
            if d:
                b_obs, det_b = s, d
            else:
                log("STEP2 left camera sees no trash at", s[:5], "- adjust left arm view")
        time.sleep(0.3)
    if det_b:
        log("STEP2 left obs pose:", b_obs[:5], "object:", det_b["kind"], det_b["xyz_chassis_m"])
        result["OBS_B"] = b_obs[:5]
        result["B_obs_det"] = det_b

    # 3) left jaws placed around that object near the floor
    b_grasp = None
    while det_b and b_grasp is None and time.time() < t_end:
        s = st.stable("B", 2.0)
        if s and maxdiff(s, b_obs) > 100 and rkin.Arm("B").jaw({str(i): s[i - 1] for i in range(1, 6)})[2] < -0.20:
            b_grasp = s
        time.sleep(0.2)
    if b_grasp:
        result["B"] = solve_offsets("B", b_obs, det_b, b_grasp)
        log("STEP3 left taught:", json.dumps(result["B"], ensure_ascii=False))

    OUT.write_text(json.dumps(result, ensure_ascii=False, indent=1), encoding="utf-8")
    log("saved", OUT, "A" in result, "B" in result)
    try:
        st.cl.close()
    except Exception:
        pass


if __name__ == "__main__":
    main()
