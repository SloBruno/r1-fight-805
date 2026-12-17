"""Robustness sweep: repeated moves under latency / gain / friction / mass perturbations. No hardware."""
import json
import sys

import numpy as np

from .mimic_core import MimicCore
from .sim_mujoco import ROOT, Sim

MOVES = ["R1+Up", "R1+Left", "R1+Right", "R1+Down", "R1+Select", "R2+Select", "X", "B", "Up", "Left", "Right", "Down"]


def trial(latency_ticks=0, kp_scale=1.0, friction=1.5, mass_scale=1.0, seed=0, moves=MOVES, reps=2):
    core = MimicCore(ROOT / "pack")
    sim = Sim(core)
    floor = 0
    sim.m.geom_friction[floor][0] = friction
    sim.m.body_mass[:] *= mass_scale
    sim.seat()
    rng = np.random.default_rng(seed)
    pend_tgt = []
    seq = [m for _ in range(reps) for m in moves]
    fired, min_z, max_tilt, fell_at = 0, 9, 0, None
    t = 0
    base_kp = core.kp.copy()
    core.kp = (base_kp * kp_scale).astype(np.float32)  # plant gain error (the policy itself does not read kp)
    for i in range(int(3 / 0.02) + len(seq) * int(3.0 / 0.02)):
        k = i - int(3 / 0.02)
        if k >= 0 and k % int(3.0 / 0.02) == 0:
            core.press(seq[k // int(3.0 / 0.02)])
        q, dq, w, quat = sim.state()
        q = q + rng.normal(0, 0.002, q.shape)
        w = w + rng.normal(0, 0.02, 3)
        tgt = core.step(q, dq, w, quat)
        pend_tgt.append(tgt)
        use = pend_tgt.pop(0) if len(pend_tgt) > latency_ticks else pend_tgt[0]
        for _ in range(10):
            sim._torque(use)
            import mujoco
            mujoco.mj_step(sim.m, sim.d)
        mt = sim.metrics()
        min_z, max_tilt = min(min_z, mt["z"]), max(max_tilt, mt["tilt_deg"])
        if core.status == "fall pose" and fell_at is None:
            fell_at = round(i * 0.02, 2)
    return {"latency_ticks": latency_ticks, "kp_scale": kp_scale, "friction": friction, "mass_scale": mass_scale,
            "moves": len(seq), "min_z": round(min_z, 3), "max_tilt": round(max_tilt, 1), "fell_at_s": fell_at}


if __name__ == "__main__":
    cases = [dict(), dict(latency_ticks=1), dict(kp_scale=0.85), dict(kp_scale=1.15), dict(friction=0.7),
             dict(mass_scale=1.1), dict(latency_ticks=1, kp_scale=0.85, friction=0.8, mass_scale=1.1, seed=3)]
    out = [trial(**c) for c in cases]
    for r in out:
        print(json.dumps(r))
    sys.exit(0 if all(r["fell_at_s"] is None for r in out) else 1)
