"""Suspended (base held in the air) + --scope upper, as in the first real test. No hardware."""
import json, mujoco, numpy as np
from .mimic_core import MimicCore
from .sim_mujoco import ROOT, Sim
from .real_runner import UPPER

core = MimicCore(ROOT / "pack"); sim = Sim(core); sim.seat()
sim.d.qpos[2] += 0.15; mujoco.mj_forward(sim.m, sim.d)
base = sim.d.qpos[:7].copy()
seq = [(3, None), (2, "R1+Up"), (2, "R1+Left"), (2, "R1+Right"), (2.5, "R1+Select"), (3, "X"), (2, None)]
leg_err, arm_v, prev = 0, 0, None
for dur, act in seq:
    if act: core.press(act)
    for _ in range(int(dur / 0.02)):
        tgt = core.step(*sim.state())
        full = core.default.copy(); full[UPPER] = tgt[UPPER]
        for _ in range(10):
            sim._torque(full); mujoco.mj_step(sim.m, sim.d)
            sim.d.qpos[:7] = base; sim.d.qvel[:6] = 0
        q = sim.d.qpos[sim.qadr]
        leg_err = max(leg_err, float(np.max(np.abs(q[:12] - core.default[:12]))))
        if prev is not None: arm_v = max(arm_v, float(np.max(np.abs(q[14:] - prev[14:]))) / 0.02)
        prev = q.copy()
print(json.dumps({"max_leg_deviation_rad": round(leg_err, 3), "max_arm_speed_rad_s": round(arm_v, 2), "status": core.status}))
