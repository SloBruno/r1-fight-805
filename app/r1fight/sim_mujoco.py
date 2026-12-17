"""Headless MuJoCo sim2sim harness for MimicCore. No DDS, no robot.

Plant follows unitree-mujoco-web: joint PD on the 24 policy joints at 500 Hz, motor-space ankle damping,
extra hinges (waist pitch, wrist pitch/yaw) held at 0 with kp 20 / kd 1, actuatorfrcrange torque limits.
"""
from __future__ import annotations

import argparse
import json
from pathlib import Path

import mujoco
import numpy as np

from .mimic_core import MimicCore, projected_gravity

ROOT = Path(__file__).resolve().parents[1]
import os
MODELS_DIR = Path(os.environ.get("R1_MODELS_DIR", Path.home() / "sim/unitree-mujoco-web/public/assets/models/r1"))
MODEL = MODELS_DIR / "scene.xml"
ANKLE_PAIRS = [
    (("left_ankle_pitch_joint", "left_ankle_roll_joint"), (-0.3663, 0.3658, 0.5716, 0.5710)),
    (("right_ankle_pitch_joint", "right_ankle_roll_joint"), (0.3663, -0.3658, 0.5716, 0.5710)),
]
SUBSTEPS = 10


class Sim:
    def __init__(self, core: MimicCore, model_path=MODEL):
        self.core = core
        self.m = mujoco.MjModel.from_xml_path(str(model_path))
        self.d = mujoco.MjData(self.m)
        m = self.m
        jid = lambda n: mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, n)
        self.qadr = np.array([m.jnt_qposadr[jid(n)] for n in core.joint_names])
        self.vadr = np.array([m.jnt_dofadr[jid(n)] for n in core.joint_names])
        self.lim = np.array([m.jnt_actfrcrange[jid(n)][1] for n in core.joint_names])
        self.extra = []
        for j in range(m.njnt):
            n = mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_JOINT, j)
            if m.jnt_type[j] == mujoco.mjtJoint.mjJNT_HINGE and n not in core.joint_names:
                self.extra.append((m.jnt_qposadr[j], m.jnt_dofadr[j], m.jnt_actfrcrange[j][1] or 1e9))
        self.pairs = []
        for (a, b), mm in ANKLE_PAIRS:
            ia, ib = core.joint_names.index(a), core.joint_names.index(b)
            det = mm[0] * mm[3] - mm[1] * mm[2]
            self.pairs.append((ia, ib, mm, (mm[3] / det, -mm[1] / det, -mm[2] / det, mm[0] / det)))
        self.feet = [mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, b)
                     for b in ("left_ankle_roll_link", "right_ankle_roll_link")]
        self.torso = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, "torso_link")

    def _min_foot_z(self):
        zs = []
        for g in range(self.m.ngeom):
            if self.m.geom_bodyid[g] not in self.feet:
                continue
            c, h = self.m.geom_aabb[g][:3], self.m.geom_aabb[g][3:]
            R = self.d.geom_xmat[g].reshape(3, 3)
            for sx in (-1, 1):
                for sy in (-1, 1):
                    for sz in (-1, 1):
                        p = self.d.geom_xpos[g] + R @ (c + h * np.array([sx, sy, sz]))
                        zs.append(p[2])
        return min(zs)

    def seat(self, q24=None):
        d = self.d
        mujoco.mj_resetData(self.m, d)
        d.qpos[0:3] = [0, 0, 1.0]
        d.qpos[3:7] = [1, 0, 0, 0]
        d.qpos[self.qadr] = self.core.default if q24 is None else q24
        mujoco.mj_forward(self.m, d)
        d.qpos[2] += 0.02 - self._min_foot_z()
        d.qvel[:] = 0
        mujoco.mj_forward(self.m, d)

    def state(self):
        d = self.d
        return d.qpos[self.qadr].copy(), d.qvel[self.vadr].copy(), d.qvel[3:6].copy(), d.qpos[3:7].copy()

    def _torque(self, tgt):
        d, c = self.d, self.core
        q, dq = d.qpos[self.qadr], d.qvel[self.vadr]
        tau = c.kp * (tgt - q) - c.kd * dq
        for ia, ib, mm, mi in self.pairs:
            va, vb = self.vadr[ia], self.vadr[ib]
            kdA = c.kd[ia] * mm[0] ** 2 + c.kd[ib] * mm[2] ** 2
            kdB = c.kd[ia] * mm[1] ** 2 + c.kd[ib] * mm[3] ** 2
            dA = mi[0] * d.qvel[va] + mi[1] * d.qvel[vb]
            dB = mi[2] * d.qvel[va] + mi[3] * d.qvel[vb]
            tA, tB = kdA * dA, kdB * dB
            tau[ia] = c.kp[ia] * (tgt[ia] - q[ia]) - (mi[0] * tA + mi[2] * tB)
            tau[ib] = c.kp[ib] * (tgt[ib] - q[ib]) - (mi[1] * tA + mi[3] * tB)
        tau = np.clip(tau, -self.lim, self.lim)
        d.qfrc_applied[:] = 0
        d.qfrc_applied[self.vadr] = tau
        for qa, va, lim in self.extra:
            d.qfrc_applied[va] = np.clip(20.0 * (0 - d.qpos[qa]) - 1.0 * d.qvel[va], -lim, lim)

    def tick(self, cmd=(0, 0, 0)):
        tgt = self.core.step(*self.state(), cmd=cmd)
        for _ in range(SUBSTEPS):
            self._torque(tgt)
            mujoco.mj_step(self.m, self.d)
        return tgt

    def metrics(self):
        g = projected_gravity(self.d.qpos[3:7])
        tilt = float(np.degrees(np.arccos(np.clip(-g[2], -1, 1))))
        return {"z": float(self.d.qpos[2]), "torso_z": float(self.d.xpos[self.torso][2]), "tilt_deg": tilt,
                "xy": [float(self.d.qpos[0]), float(self.d.qpos[1])]}


def run_scenario(seq, pack=ROOT / "pack", video=None):
    """seq: list of (seconds, action) where action is a combo string, a cmd tuple, or None."""
    core = MimicCore(pack)
    sim = Sim(core)
    sim.seat()
    renderer = frames = None
    if video:
        renderer = mujoco.Renderer(sim.m, 480, 640)
        cam = mujoco.MjvCamera()
        cam.type = mujoco.mjtCamera.mjCAMERA_TRACKING
        cam.trackbodyid = sim.torso
        cam.distance, cam.elevation, cam.azimuth = 2.6, -10, 140
        frames = []
    log, t = [], 0.0
    for dur, act in seq:
        cmd = (0, 0, 0)
        if isinstance(act, str):
            core.press(act)
        elif act is not None:
            cmd = act
        for _ in range(int(round(dur / 0.02))):
            sim.tick(cmd)
            t += 0.02
            mt = sim.metrics()
            mt.update(t=round(t, 2), status=core.status, act=act if isinstance(act, str) else None)
            log.append(mt)
            if renderer is not None and len(log) % 2 == 0:  # 25 fps
                renderer.update_scene(sim.d, cam)
                frames.append(renderer.render().copy())
    if video and frames:
        import imageio.v3 as iio
        iio.imwrite(video, np.stack(frames), fps=25, codec="libx264")
    return log


DEFAULT_SEQ = [(3.0, None), (2.0, "R1+Up"), (2.0, "R1+Left"), (2.0, "R1+Right"), (2.5, "R1+Select"),
               (3.0, "X"), (3.0, None)]


def summarize(log):
    worst_tilt = max(r["tilt_deg"] for r in log)
    min_z = min(r["z"] for r in log)
    fell = any(r["status"] == "fall pose" for r in log)
    events = {}
    for r in log:
        if r["status"].startswith("clip"):
            events.setdefault(r["status"].split()[1], 0)
            events[r["status"].split()[1]] += 1
    return {"duration_s": log[-1]["t"], "min_base_z": round(min_z, 3), "max_tilt_deg": round(worst_tilt, 1),
            "fall_detected": fell, "final": {k: log[-1][k] for k in ("z", "tilt_deg", "xy", "status")},
            "clip_ticks": events}


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--video")
    ap.add_argument("--log")
    a = ap.parse_args()
    lg = run_scenario(DEFAULT_SEQ, video=a.video)
    if a.log:
        Path(a.log).write_text("\n".join(json.dumps(r) for r in lg))
    print(json.dumps(summarize(lg), indent=1))
