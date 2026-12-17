"""Probe: EDU 24-dof fight policy on the R1 AIR model (20 dof; waist + wrist roll absent -> read 0, action dropped)."""
import json, sys, mujoco, numpy as np
from .mimic_core import MimicCore, projected_gravity
from .sim_mujoco import ANKLE_PAIRS, ROOT
from .sim_mujoco import MODELS_DIR
AIR = str(MODELS_DIR / "air_scene.xml")
core = MimicCore(ROOT / "pack"); m = mujoco.MjModel.from_xml_path(AIR); d = mujoco.MjData(m)
ids = [mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, n) for n in core.joint_names]
have = np.array([i >= 0 for i in ids]); print("missing:", [n for n, i in zip(core.joint_names, ids) if i < 0])
qa = np.array([m.jnt_qposadr[i] if i >= 0 else -1 for i in ids]); va = np.array([m.jnt_dofadr[i] if i >= 0 else -1 for i in ids])
lim = np.array([m.jnt_actfrcrange[i][1] if i >= 0 else 0 for i in ids])
pairs = []
for (a, b), mm in ANKLE_PAIRS:
    ia, ib = core.joint_names.index(a), core.joint_names.index(b); det = mm[0]*mm[3]-mm[1]*mm[2]
    pairs.append((ia, ib, mm, (mm[3]/det, -mm[1]/det, -mm[2]/det, mm[0]/det)))
feet = [mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, b) for b in ("left_ankle_roll_link", "right_ankle_roll_link")]
def seat():
    d.qpos[:3] = [0, 0, 1]; d.qpos[3:7] = [1, 0, 0, 0]
    d.qpos[qa[have]] = core.default[have]; mujoco.mj_forward(m, d)
    z = min(d.geom_xpos[g][2] - m.geom_rbound[g] for g in range(m.ngeom) if m.geom_bodyid[g] in feet)
    d.qpos[2] += 0.02 - z; mujoco.mj_forward(m, d)
def state():
    q = np.zeros(24, np.float32); dq = np.zeros(24, np.float32)
    q[have] = d.qpos[qa[have]]; dq[have] = d.qvel[va[have]]
    return q, dq, d.qvel[3:6].copy(), d.qpos[3:7].copy()
def torque(t):
    q, dq = d.qpos[qa[have]], d.qvel[va[have]]
    tau = np.zeros(24); tau[have] = core.kp[have]*(t[have]-q) - core.kd[have]*dq
    for ia, ib, mm, mi in pairs:
        A, B = va[ia], va[ib]; kdA = core.kd[ia]*mm[0]**2+core.kd[ib]*mm[2]**2; kdB = core.kd[ia]*mm[1]**2+core.kd[ib]*mm[3]**2
        dA = mi[0]*d.qvel[A]+mi[1]*d.qvel[B]; dB = mi[2]*d.qvel[A]+mi[3]*d.qvel[B]
        tau[ia] = core.kp[ia]*(t[ia]-d.qpos[qa[ia]])-(mi[0]*kdA*dA+mi[2]*kdB*dB); tau[ib] = core.kp[ib]*(t[ib]-d.qpos[qa[ib]])-(mi[1]*kdA*dA+mi[3]*kdB*dB)
    d.qfrc_applied[:] = 0; d.qfrc_applied[va[have]] = np.clip(tau[have], -lim[have], lim[have])
def main():
    res = {}
    from .keymap import KEYMAP
    seq = [(2, None)] + [(3.5, KEYMAP[k][0]) for k in "123456x7890tjlk"]
    seat(); fell_at = None; t = 0; maxtilt = 0
    for dur, act in seq:
        if act: core.press(act)
        for _ in range(int(dur/0.02)):
            tg = core.step(*state())
            for _ in range(10): torque(tg); mujoco.mj_step(m, d)
            t += 0.02; g = projected_gravity(d.qpos[3:7]); tilt = float(np.degrees(np.arccos(-g[2]))); maxtilt = max(maxtilt, tilt)
            if fell_at is None and (core.status == "fall pose" or d.qpos[2] < 0.35):
                fell_at = (round(t, 1), act)
    print(json.dumps({"fell_at": fell_at, "max_tilt": round(maxtilt, 1), "final_z": round(float(d.qpos[2]), 2)}))


if __name__ == "__main__":
    main()
