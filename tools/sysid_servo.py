"""Identify KISTAR Hand joint servo + friction parameters from real recordings (MuJoCo replay).

For every finger the recorded joint command is replayed (with a fitted transport delay) into a MuJoCo model of the
hand whose joints carry a position actuator, and the per-joint parameters are fitted so that the simulated joint
angles follow the measured ones on contact-free stretches:

    kp [N m/rad], kv [N m s/rad] (actuator), armature [kg m^2], frictionloss [N m], effort (force limit) [N m],
    and one delay [s] per finger.

Gravity is off and the palm is fixed (the recordings move the arm). Joint limits are disabled during the fit.
Recordings are only read (h5py "r").

  python tools/sysid_servo.py --hand rss --mjcf robots/hands/kistar_hand/kistar_hand_right_paxini.xml \
      --train <t1_free h5 ...> --test <other h5 ...> --out robots/hands/kistar_hand/sysid/servo_paxini_right.json
  python tools/sysid_servo.py --hand nmi --mjcf robots/hands/kistar_hand/kistar_hand_right.xml --train <...> --out ...
"""
from __future__ import annotations

import argparse
import json
import multiprocessing as mp
import time
from pathlib import Path

import h5py
import mujoco
import numpy as np
from mujoco import rollout
from scipy.optimize import differential_evolution

C2R = np.pi / 8192.0
FINGERS = ["thumb", "index", "middle", "ring"]
RATE = 100.0
# field names per recorder: joint position, joint command, motor current, contact signal (per finger)
FORMATS = {
    "rss": dict(q="03_hand_r_j_pos", cmd="06_hand_r_j_cmd", cur="04_hand_r_j_cur", contact="30_hand_r_paxini_ft"),
    "nmi": dict(q="03_hand_j_pos", cmd="04_hand_j_tar", cur="05_hand_j_cur", contact="07_hand_j_tac"),
}
# log10 bounds of kp, kv, armature, frictionloss, effort (per joint), then delay [s] (per finger)
LB = np.array([-0.5, -3.0, -6.0, -5.0, -1.3]); UB = np.array([2.5, 0.3, -2.0, -1.0, 0.0])
DELAY = (0.0, 0.15)


def contact_free(g, fmt: str, lag_rows: int = 5, block_deg: float = 3.0, still_dps: float = 15.0, pad_s: float = 0.3) -> np.ndarray:
    """(T, 4) bool: finger is free of contact.

    1) fingertip sensor quiet (Paxini |F| < 0.3 N, or 1-DoF pressure near its resting level), and
    2) no joint of the finger is blocked: a joint that has (almost) stopped (|dq/dt| < still_dps) while it is
       still more than block_deg away from its delayed command (constant per-recording offset removed) is held by
       an object on some phalanx, not only the fingertip. Fast free motion is kept even if it lags the command.
       Rows within pad_s of a blocked row are dropped too.
    """
    F = FORMATS[fmt]
    c = g[F["contact"]][:]
    if fmt == "rss":                                   # Paxini 3-axis force per finger [N]
        free = np.linalg.norm(c.reshape(-1, 4, 3), axis=2) < 0.3
    else:
        base = np.percentile(c, 20, axis=0)            # 1-DoF pressure; resting level differs per finger
        free = c < base + 60
    q = g[F["q"]][:].astype(float) * C2R; cmd = g[F["cmd"]][:].astype(float) * C2R
    lag_rows = 7 if fmt == "rss" else lag_rows          # 70 ms (Paxini hand) / 50 ms (NMI hand), data-level lag
    r = np.zeros_like(q); r[lag_rows:] = q[lag_rows:] - cmd[:-lag_rows]
    r -= np.median(r, axis=0)
    v = np.gradient(q, axis=0) * RATE
    v = np.apply_along_axis(lambda x: np.convolve(x, np.ones(5) / 5, mode="same"), 0, v)
    stuck = (np.abs(r) > np.radians(block_deg)) & (np.abs(v) < np.radians(still_dps))
    blocked = stuck.reshape(-1, 4, 4).any(axis=2)
    pad = int(pad_s * RATE)
    if pad and blocked.any():
        k = np.ones(2 * pad + 1)
        blocked = np.stack([np.convolve(blocked[:, f], k, mode="same") > 0 for f in range(4)], 1)
    return free & ~blocked


def load_segments(files: list[str], fmt: str, seg_s: float, min_s: float, min_move_deg: float):
    """Contact-free, moving stretches per finger, cut into pieces of at most seg_s seconds."""
    F = FORMATS[fmt]; out = {f: [] for f in range(4)}
    for p in files:
        with h5py.File(p, "r") as h:
            for dn in sorted(k for k in h if k.startswith("Demo_")):
                g = h[dn]
                q = g[F["q"]][:].astype(float) * C2R; cmd = g[F["cmd"]][:].astype(float) * C2R
                cur = g[F["cur"]][:].astype(float); free = contact_free(g, fmt)
                if np.ptp(q) == 0:                     # zero-filled robot fields
                    continue
                for fi in range(4):
                    m = free[:, fi]
                    edges = np.flatnonzero(np.diff(np.r_[0, m.astype(int), 0]))
                    for a, b in zip(edges[::2], edges[1::2]):
                        L = int(seg_s * RATE)
                        for s in range(a, b, L):
                            e = min(s + L, b)
                            if e - s < min_s * RATE:
                                continue
                            j = slice(4 * fi, 4 * fi + 4)
                            if np.degrees(np.ptp(cmd[s:e, j], 0)).max() < min_move_deg:
                                continue
                            out[fi].append(dict(file=Path(p).name, demo=dn, start=s, q=q[s:e, j], cmd=cmd[max(0, s - 30):e, j],
                                                pad=s - max(0, s - 30), cur=cur[s:e, j]))   # this finger's 4 joints
    return out


class Sim:
    def __init__(self, mjcf: str, finger: int, dt: float = 0.001):
        self.m = mujoco.MjModel.from_xml_path(mjcf)
        self.m.opt.timestep = dt; self.m.opt.gravity[:] = 0
        self.m.jnt_limited[:] = 0
        self.m.actuator_ctrllimited[:] = 0
        self.m.dof_damping[:] = 0                     # damping is carried by the actuator kv
        self.d = mujoco.MjData(self.m)
        self.sub = int(round(1.0 / RATE / dt))
        names = [f"right_hand_{FINGERS[finger]}_{n}_joint" for n in range(4)]
        self.jid = [mujoco.mj_name2id(self.m, mujoco.mjtObj.mjOBJ_JOINT, n) for n in names]
        self.dof = [self.m.jnt_dofadr[j] for j in self.jid]; self.qa = [self.m.jnt_qposadr[j] for j in self.jid]
        self.act = [int(np.flatnonzero(self.m.actuator_trnid[:, 0] == j)[0]) for j in self.jid]

    def set_params(self, x: np.ndarray):
        P = 10 ** x[:20].reshape(4, 5)
        for k in range(4):
            kp, kv, arm, fr, eff = P[k]; a, dof = self.act[k], self.dof[k]
            self.m.actuator_gainprm[a, 0] = kp; self.m.actuator_biasprm[a, 1] = -kp; self.m.actuator_biasprm[a, 2] = -kv
            self.m.actuator_forcerange[a] = [-eff, eff]; self.m.actuator_forcelimited[a] = 1
            self.m.dof_armature[dof] = arm; self.m.dof_frictionloss[dof] = fr
        self.delay = x[20]

    def run(self, seg) -> tuple[np.ndarray, np.ndarray]:
        q, cmd, pad = seg["q"], seg["cmd"], seg["pad"]
        T = len(q); t = np.arange(T) / RATE
        tc = (np.arange(len(cmd)) - pad) / RATE
        mujoco.mj_resetData(self.m, self.d)
        v0 = (q[min(2, T - 1)] - q[0]) / (min(2, T - 1) / RATE)
        for k in range(4):
            self.d.qpos[self.qa[k]] = q[0, k]; self.d.qvel[self.dof[k]] = v0[k]
        out = np.empty((T, 4)); frc = np.empty((T, 4))
        for i in range(T):
            out[i] = [self.d.qpos[a] for a in self.qa]; frc[i] = [self.d.actuator_force[a] for a in self.act]
            for s in range(self.sub):
                ts = t[i] + s / (RATE * self.sub) - self.delay
                for k in range(4):
                    self.d.ctrl[self.act[k]] = np.interp(ts, tc, cmd[:, k])
                mujoco.mj_step(self.m, self.d)
        return out, frc


_W: dict = {}


def _init(mjcf, finger, segs):
    sim = Sim(mjcf, finger); _W["sim"] = sim; _W["segs"] = segs
    T = max(len(s["q"]) for s in segs); _W["T"] = T
    _W["valid"] = np.array([[i < len(s["q"]) for i in range(T)] for s in segs])
    _W["q"] = np.array([np.pad(s["q"], ((0, T - len(s["q"])), (0, 0)), mode="edge") for s in segs])
    # initial states (qpos, qvel of this finger from the recording; everything else zero)
    st = []
    for s in segs:
        mujoco.mj_resetData(sim.m, sim.d); q = s["q"]; n = min(2, len(q) - 1)
        for k in range(4):
            sim.d.qpos[sim.qa[k]] = q[0, k]; sim.d.qvel[sim.dof[k]] = (q[n, k] - q[0, k]) * RATE / n
        x0 = np.empty(mujoco.mj_stateSize(sim.m, mujoco.mjtState.mjSTATE_FULLPHYSICS))
        mujoco.mj_getState(sim.m, sim.d, x0, mujoco.mjtState.mjSTATE_FULLPHYSICS); st.append(x0)
    _W["x0"] = np.array(st); _W["data"] = [mujoco.MjData(sim.m)]


def _controls(x):
    """(nseg, T*sub, nu) delayed, interpolated commands for this finger's actuators."""
    sim, segs, T = _W["sim"], _W["segs"], _W["T"]
    ts = np.arange(T * sim.sub) / (RATE * sim.sub) - x[20]
    U = np.zeros((len(segs), T * sim.sub, sim.m.nu))
    for i, s in enumerate(segs):
        tc = (np.arange(len(s["cmd"])) - s["pad"]) / RATE
        for k in range(4):
            U[i, :, sim.act[k]] = np.interp(ts, tc, s["cmd"][:, k])
    return U


def _loss(x):
    sim = _W["sim"]; sim.set_params(x)
    st, _ = rollout.rollout(sim.m, _W["data"], _W["x0"], _controls(x))
    nq = sim.m.nq
    qs = st[:, sim.sub - 1::sim.sub, 1:1 + nq][:, :, sim.qa]          # state after each 100 Hz row
    qs = np.concatenate([_W["q"][:, :1], qs[:, :-1]], 1)                  # row i = state at the start of row i
    if not np.all(np.isfinite(qs)):
        return 1e3
    v = _W["valid"][:, :, None]
    mse = ((qs - _W["q"]) ** 2 * v).sum(1) / v.sum(1)                    # (segments, 4)
    return float(np.mean(np.sqrt(mse)))                                   # mean RMS over segments and joints [rad]


def evaluate(mjcf, finger, x, segs):
    sim = Sim(mjcf, finger); sim.set_params(x); rms, rms_hold, fc, cc = [], [], [], []
    for s in segs:
        out, frc = sim.run(s)
        rms.append(np.sqrt(np.mean((out - s["q"]) ** 2, 0)))
        lag = int(round(x[20] * RATE)); held = s["cmd"][s["pad"] - lag: s["pad"] - lag + len(s["q"])]
        if len(held) == len(s["q"]):
            rms_hold.append(np.sqrt(np.mean((held - s["q"]) ** 2, 0)))
        fc.append(frc); cc.append(s["cur"])
    fc, cc = np.concatenate(fc), np.concatenate(cc)
    r_cur = [float(np.corrcoef(fc[:, k], cc[:, k])[0, 1]) if np.std(fc[:, k]) > 0 and np.std(cc[:, k]) > 0 else float("nan") for k in range(4)]
    return dict(rms_deg=np.degrees(np.median(rms, 0)).round(3).tolist(),
                rms_deg_delayed_command=np.degrees(np.median(rms_hold, 0)).round(3).tolist() if rms_hold else None,
                corr_force_vs_current=np.round(r_cur, 3).tolist(), n_segments=len(segs))


def fit_finger(mjcf, finger, train, workers, maxiter, popsize, seed):
    lb = np.r_[np.tile(LB, 4), DELAY[0]]; ub = np.r_[np.tile(UB, 4), DELAY[1]]
    with mp.get_context("fork").Pool(workers, initializer=_init, initargs=(mjcf, finger, train)) as pool:
        r = differential_evolution(_loss, list(zip(lb, ub)), maxiter=maxiter, popsize=popsize, seed=seed, tol=1e-4,
                                   mutation=(0.5, 1.0), recombination=0.7, polish=False, updating="deferred",
                                   workers=pool.map, init="sobol")
    return r.x, float(r.fun), int(r.nit)


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--hand", choices=list(FORMATS), required=True, help="recorder format of the h5 files")
    ap.add_argument("--mjcf", required=True)
    ap.add_argument("--train", nargs="+", required=True)
    ap.add_argument("--test", nargs="*", default=[])
    ap.add_argument("--out", required=True)
    ap.add_argument("--seg_s", type=float, default=4.0)
    ap.add_argument("--min_s", type=float, default=1.5)
    ap.add_argument("--min_move_deg", type=float, default=3.0)
    ap.add_argument("--max_train", type=int, default=24, help="max training segments per finger (spread over the data)")
    ap.add_argument("--trim", type=float, default=0.2, help="drop this fraction of worst segments and refit (contact leaks)")
    ap.add_argument("--workers", type=int, default=24)
    ap.add_argument("--maxiter", type=int, default=40)
    ap.add_argument("--popsize", type=int, default=6)
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--fingers", default="0,1,2,3")
    a = ap.parse_args()
    t0 = time.time()
    allseg = load_segments(a.train, a.hand, a.seg_s, a.min_s, a.min_move_deg)
    testseg = load_segments(a.test, a.hand, a.seg_s, a.min_s, a.min_move_deg) if a.test else {f: [] for f in range(4)}
    res = {"hand_format": a.hand, "mjcf": Path(a.mjcf).name, "train_files": [Path(p).name for p in a.train],
           "test_files": [Path(p).name for p in a.test], "settings": {k: v for k, v in vars(a).items() if k not in ("train", "test", "out")},
           "joints": {}, "delay_s": {}, "fit": {}}
    for fi in map(int, a.fingers.split(",")):
        segs = allseg[fi]
        tr, va = segs[0::2], segs[1::2]                 # alternate pieces: train / held-out (same files)
        if len(tr) > a.max_train:
            tr = [tr[i] for i in np.linspace(0, len(tr) - 1, a.max_train).astype(int)]
        print(f"[{FINGERS[fi]}] segments train {len(tr)} held-out {len(va)} test {len(testseg[fi])}", flush=True)
        x, f0, nit = fit_finger(a.mjcf, fi, tr, a.workers, a.maxiter, a.popsize, a.seed)
        if a.trim > 0 and len(tr) >= 8:                 # drop the worst-fitting pieces (likely hidden contact) and refit
            sim = Sim(a.mjcf, fi); sim.set_params(x)
            err = [np.sqrt(np.mean((sim.run(s)[0] - s["q"]) ** 2)) for s in tr]
            keep = np.argsort(err)[: int(round(len(tr) * (1 - a.trim)))]
            tr = [tr[i] for i in sorted(keep)]
            x, f0, nit = fit_finger(a.mjcf, fi, tr, a.workers, a.maxiter, a.popsize, a.seed + 1)
        P = 10 ** x[:20].reshape(4, 5)
        for k in range(4):
            res["joints"][f"right_hand_{FINGERS[fi]}_{k}_joint"] = dict(kp=float(P[k, 0]), kv=float(P[k, 1]), armature=float(P[k, 2]),
                                                                       frictionloss=float(P[k, 3]), effort=float(P[k, 4]), damping=0.0)
        res["delay_s"][FINGERS[fi]] = float(x[20])
        res["fit"][FINGERS[fi]] = dict(train_loss_rad=f0, generations=nit, n_train=len(tr),
                                      train=evaluate(a.mjcf, fi, x, tr), held_out=evaluate(a.mjcf, fi, x, va) if va else None,
                                      test=evaluate(a.mjcf, fi, x, testseg[fi]) if testseg[fi] else None)
        print(f"[{FINGERS[fi]}] {json.dumps(res['fit'][FINGERS[fi]])}  ({(time.time() - t0) / 60:.1f} min)", flush=True)
        Path(a.out).parent.mkdir(parents=True, exist_ok=True)
        Path(a.out).write_text(json.dumps(res, indent=1))
    print("wrote", a.out)


if __name__ == "__main__":
    main()
