import json, numpy as np, mujoco, importlib
import r1fight.sim_air_probe as P  # model + helpers (probe runs only as __main__)
from r1fight.keymap import KEYMAP
from r1fight.mimic_core import projected_gravity
out = {}
for k in "1234567890tjlkxbyg":
    P.core.reset(None); mujoco.mj_resetData(P.m, P.d); P.seat()
    seq = [(2, None), (0.02, KEYMAP[k][0]), (6, None)]
    fell = False; mt = 0
    for dur, act in seq:
        if act: P.core.press(act)
        for _ in range(max(1, int(dur/0.02))):
            tg = P.core.step(*P.state())
            for _ in range(10): P.torque(tg); mujoco.mj_step(P.m, P.d)
            g = projected_gravity(P.d.qpos[3:7]); mt = max(mt, float(np.degrees(np.arccos(-g[2]))))
            fell |= P.core.status == "fall pose" or P.d.qpos[2] < 0.35
    out[k] = ("CAIU" if fell else "ok", round(mt))
    print(k, KEYMAP[k][1], out[k], flush=True)
