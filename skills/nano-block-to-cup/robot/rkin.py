"""rkin.py: self-contained SO-101 kinematics for the robot (numpy only). It is a port of kin.py plus AISLE UrdfChain.forward.
Geometry comes from rkin_geom.json, exported from AISLE's URDF chains on the Mac, with the per-bot plane calibration
(delta, camera mount Rx/tx, depth scale S).
Frames: arm base (URDF base_link), x forward, z up. Raw ticks <-> rad: (raw - EEPROM mid) * TICK, then + delta."""
import json, math, os
import numpy as np

TICK = 2 * math.pi / 4095
G = json.load(open(os.environ.get('DORA_GEOM') or os.path.join(os.path.dirname(os.path.abspath(__file__)), 'rkin_geom.json')))   # DORA_GEOM: the twin's calibration
G_TCP = np.array([0.0, 0.003, -0.036])          # jaw centre in the TCP frame

def _rot(axis, a):
    x, y, z = np.asarray(axis, float) / np.linalg.norm(axis); c, s = math.cos(a), math.sin(a); C = 1 - c
    return np.array([[c + x * x * C, x * y * C - z * s, x * z * C + y * s, 0], [y * x * C + z * s, c + y * y * C, y * z * C - x * s, 0],
                     [z * x * C - y * s, z * y * C + x * s, c + z * z * C, 0], [0, 0, 0, 1.]])

class Chain:
    def __init__(self, js):
        self.js = [(np.array(j['origin']), j['axis'], j['kind']) for j in js]
    def forward(self, q):
        T = np.eye(4); k = 0
        for o, ax, kind in self.js:
            T = T @ o
            if kind != 'fixed': T = T @ _rot(ax, float(q[k])); k += 1
        return T[:3, 3].copy(), T[:3, :3].copy()

CHAIN, LOWER, WRIST, SHOULDER = (Chain(G[k]) for k in ('chain', 'lower', 'wrist', 'shoulder'))
WS_MIN, WS_MAX = np.array(G['ws_min']), np.array(G['ws_max'])
SEEDS = [np.array(s) for s in G['seeds']]

class Arm:
    def __init__(self, bot, limits=None):
        c = G[bot]; self.bot = bot
        self.lim = {str(k): tuple(v) for k, v in (limits or c['limits']).items()}
        self.mid = {k: (a + b) / 2 for k, (a, b) in self.lim.items()}
        self.delta = np.array(c['delta']); self.Rx = np.array(c['Rx']); self.tx = np.array(c['tx']); self.S = c['S']
    def q(self, raw): return np.array([(raw[str(i)] - self.mid[str(i)]) * TICK for i in range(1, 6)])
    def raw(self, q): return {str(i): int(round(self.mid[str(i)] + q[i - 1] / TICK)) for i in range(1, 6)}
    def fk(self, raw): return CHAIN.forward(self.q(raw) + self.delta)
    def jaw(self, raw):
        p, R = self.fk(raw); return p + R @ G_TCP
    def cam(self, raw):
        """camera pose in the arm frame: X_arm = pc + Rc @ X_cam"""
        p, R = self.fk(raw); return p + R @ self.tx, R @ self.Rx
    def envelope(self, raw):
        """shoulder-load envelope: wrist <= 0.165 m and TCP <= 0.30 m ahead of the shoulder along the pan heading"""
        q = self.q(raw) + self.delta; sh = SHOULDER.forward(q[:2])[0]; hdg = np.array([math.cos(q[0]), math.sin(q[0]), 0])
        xw = float((WRIST.forward(q[:4])[0] - sh) @ hdg); xt = float((CHAIN.forward(q)[0] - sh) @ hdg)
        return (xw <= 0.165 and xt <= 0.30), dict(x_wrist=round(xw, 3), x_tcp=round(xt, 3))
    def ik_step(self, raw, x_goal, iters=2, lam=0.02, point='jaw'):
        """a few damped-least-squares steps (joints 1-4; roll fixed) moving the jaw centre (or TCP) towards x_goal.
        Returns raw targets (dict, joints '1'-'4'), clamped to the EEPROM limits (20-tick margin)."""
        q = self.q(raw) + self.delta
        f = (lambda qq: (lambda p, R: p + R @ G_TCP)(*CHAIN.forward(qq))) if point == 'jaw' else (lambda qq: CHAIN.forward(qq)[0])
        for _ in range(iters):
            x = f(q); e = np.asarray(x_goal, float) - x
            J = np.zeros((3, 4)); h = 1e-4
            for j in range(4):
                dq = np.zeros(5); dq[j] = h; J[:, j] = (f(q + dq) - x) / h
            Wt = np.diag([1.0, 2.0, 1.0, 0.7])     # penalise shoulder motion (load) a little
            dq4 = np.linalg.solve(J.T @ J + lam * Wt, J.T @ e)
            n = np.abs(dq4).max()
            if n > 0.05: dq4 *= 0.05 / n                # at most ~3 deg per step
            q[:4] += dq4
        r = self.raw(q - self.delta)
        out = {}
        for k in '1234':
            lo, hi = self.lim[k]; out[k] = int(min(max(r[k], lo + 20), hi - 20))
        return out
