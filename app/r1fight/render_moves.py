"""Render one short MuJoCo clip per fight move + a key map (shared with real_runner). No hardware."""
import json
import sys
from pathlib import Path

import imageio.v3 as iio
import mujoco
import numpy as np

from .mimic_core import MimicCore
from .sim_mujoco import ROOT, Sim

from .keymap import KEYMAP  # noqa: E402


def render(key, out_dir, w=320, h=240):
    combo, label, _ = KEYMAP[key]
    core = MimicCore(ROOT / "pack")
    sim = Sim(core)
    sim.seat()
    r = mujoco.Renderer(sim.m, h, w)
    cam = mujoco.MjvCamera()
    cam.type = mujoco.mjtCamera.mjCAMERA_TRACKING
    cam.trackbodyid = sim.torso
    cam.distance, cam.elevation, cam.azimuth = 2.4, -8, 140
    seq = [(1.5, None)]
    if key == "u":  # needs a fall first
        seq = [(1.5, None), (4.0, "L2+Down")]
    seq.append((0.0, combo))
    name = core.buttons.get(combo)
    n = core._nrows(name) if name in core.clips else 110 if key == "u" else 0
    seq.append((n * 0.02 + 1.5, None))
    frames, fell, max_tilt = [], False, 0.0
    i = 0
    for dur, act in seq:
        if act:
            core.press(act)
        for _ in range(max(1, int(round(dur / 0.02)))):
            sim.tick()
            i += 1
            m = sim.metrics()
            max_tilt = max(max_tilt, m["tilt_deg"])
            fell |= core.status == "fall pose" and key not in "zcu"
            if i % 2 == 0:
                r.update_scene(sim.d, cam)
                frames.append(r.render().copy())
    path = out_dir / f"move_{key}.mp4"
    iio.imwrite(path, np.stack(frames), fps=25, codec="libx264", macro_block_size=16)
    return {"key": key, "combo": combo, "label": label, "file": path.name, "seconds": round(len(frames) / 25, 1),
            "clip_s": round(n * 0.02, 1), "fell_in_sim": bool(fell), "max_tilt_deg": round(max_tilt, 1)}


if __name__ == "__main__":
    out = ROOT / "out" / "dashboard"
    out.mkdir(parents=True, exist_ok=True)
    keys = sys.argv[1:] or [k for k in KEYMAP if k != "s"]
    res = []
    for k in keys:
        res.append(render(k, out))
        print(json.dumps(res[-1]), flush=True)
    (out / "moves.json").write_text(json.dumps(res, ensure_ascii=False, indent=1))
