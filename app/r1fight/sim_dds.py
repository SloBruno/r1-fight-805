"""SIM ONLY: MuJoCo R1 with a unitree_hg DDS surface (rt/lowstate out, rt/lowcmd in) + live viewer.

Locked to DDS domain 1 on `lo` (the robot is domain 0 on a real NIC). Refuses anything else.
Before the first rt/lowcmd the sim plays the role of the firmware controller: it holds the default pose.
After that it applies the last received per-motor PD command (q, dq, tau, kp, kd), like the real motors.

  python -m r1fight.sim_dds [--mode suspended|gantry|free] [--no-viewer]
"""
from __future__ import annotations

import argparse
import threading
import time
from pathlib import Path

import mujoco
import numpy as np

from .mimic_core import MimicCore
from .real_runner import SLOTS
from .sim_mujoco import ROOT, Sim

DOMAIN, IFACE = 1, "lo"
# unitree_hg slots not driven by the policy -> model joints (held at 0 by the plant)
N_SLOTS = 35


class DDSSim(Sim):
    def __init__(self, core, suspended):
        super().__init__(core)
        m = self.m
        self.suspended = suspended
        # full slot -> (qadr, vadr, torque limit) table for the 24 policy joints + the 5 unmanaged ones
        self.slot_q, self.slot_v, self.slot_lim = {}, {}, {}
        for i, sl in enumerate(SLOTS):
            self.slot_q[sl], self.slot_v[sl], self.slot_lim[sl] = self.qadr[i], self.vadr[i], self.lim[i]
        self.kp = np.zeros(len(SLOTS)); self.kd = np.zeros(len(SLOTS))
        self.tgt = core.default.astype(np.float64).copy()
        self.tau_ff = np.zeros(len(SLOTS)); self.dq_des = np.zeros(len(SLOTS))
        self.kp[:], self.kd[:] = core.kp, core.kd  # "firmware" hold until first lowcmd
        self.lock = threading.Lock()
        self.cmd_count = 0

    def set_cmd(self, msg):
        tgt = np.empty(len(SLOTS)); kp = np.empty(len(SLOTS)); kd = np.empty(len(SLOTS))
        dq = np.empty(len(SLOTS)); tau = np.empty(len(SLOTS))
        for i, sl in enumerate(SLOTS):
            mc = msg.motor_cmd[sl]
            tgt[i], kp[i], kd[i], dq[i], tau[i] = mc.q, mc.kp, mc.kd, mc.dq, mc.tau
        if not (np.all(np.isfinite(tgt)) and np.all(np.isfinite(kp)) and np.all(np.isfinite(kd))):
            return  # a non-finite command must not reach the plant
        with self.lock:
            self.tgt, self.kp, self.kd, self.dq_des, self.tau_ff = tgt, kp, kd, dq, tau
            self.cmd_count += 1

    def _torque_cmd(self):
        d = self.d
        with self.lock:
            tgt, kp, kd, dqd, ff = self.tgt, self.kp, self.kd, self.dq_des, self.tau_ff
        q, dq = d.qpos[self.qadr], d.qvel[self.vadr]
        tau = kp * (tgt - q) + kd * (dqd - dq) + ff
        for ia, ib, mm, mi in self.pairs:  # motor-space ankle damping, same as sim_mujoco
            va, vb = self.vadr[ia], self.vadr[ib]
            kdA = kd[ia] * mm[0] ** 2 + kd[ib] * mm[2] ** 2
            kdB = kd[ia] * mm[1] ** 2 + kd[ib] * mm[3] ** 2
            dA = mi[0] * d.qvel[va] + mi[1] * d.qvel[vb]
            dB = mi[2] * d.qvel[va] + mi[3] * d.qvel[vb]
            tA, tB = kdA * (mi[0] * 0 + 0 - dA), kdB * (0 - dB)
            tau[ia] = kp[ia] * (tgt[ia] - q[ia]) + ff[ia] + (mi[0] * tA + mi[2] * tB)
            tau[ib] = kp[ib] * (tgt[ib] - q[ib]) + ff[ib] + (mi[1] * tA + mi[3] * tB)
        tau = np.clip(tau, -self.lim, self.lim)
        d.qfrc_applied[:] = 0
        d.qfrc_applied[self.vadr] = tau
        for qa, va, lim in self.extra:
            d.qfrc_applied[va] = np.clip(20.0 * (0 - d.qpos[qa]) - 1.0 * d.qvel[va], -lim, lim)

    def lowstate_arrays(self):
        d = self.d
        return (d.qpos[self.qadr].copy(), d.qvel[self.vadr].copy(), d.qpos[3:7].copy(), d.qvel[3:6].copy(),
                d.qfrc_applied[self.vadr].copy())


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--mode", choices=["suspended", "gantry", "free"], default="suspended",
                    help="suspended: base pinned 15 cm up (upper scope); gantry: base pinned on the floor until released "
                         "(Enter in the viewer, or --release-after); free: free base from the start")
    ap.add_argument("--release-file", help="gantry: release when this file appears")
    ap.add_argument("--release-after", type=float, default=0, help="gantry: seconds until release (0 = viewer Enter only)")
    ap.add_argument("--no-viewer", action="store_true")
    ap.add_argument("--seconds", type=float, default=0, help="auto-exit (0 = until closed)")
    a = ap.parse_args()

    import unitree_sdk2py.core.channel as channel
    from unitree_sdk2py.idl.default import unitree_hg_msg_dds__LowState_
    from unitree_sdk2py.idl.unitree_hg.msg.dds_ import LowCmd_, LowState_
    from unitree_sdk2py.utils.crc import CRC
    channel.ChannelConfigHasInterface = ('<CycloneDDS><Domain><General><Interfaces><NetworkInterface '
                                         'name="$__IF_NAME__$" priority="default" multicast="default"/>'
                                         '</Interfaces></General></Domain></CycloneDDS>')
    channel.ChannelFactoryInitialize(DOMAIN, IFACE)

    core = MimicCore(ROOT / "pack")
    sim = DDSSim(core, a.mode != "free")
    sim.seat()
    released = threading.Event()
    if a.mode == "free":
        released.set()
    if a.mode == "suspended":
        sim.d.qpos[2] += 0.15
        mujoco.mj_forward(sim.m, sim.d)
    base = sim.d.qpos[:7].copy()

    sub = channel.ChannelSubscriber("rt/lowcmd", LowCmd_)
    sub.Init(sim.set_cmd, 10)
    pub = channel.ChannelPublisher("rt/lowstate", LowState_)
    pub.Init()
    crc, msg = CRC(), unitree_hg_msg_dds__LowState_()
    msg.mode_machine = 5

    viewer = None
    if not a.no_viewer:
        from mujoco import viewer as mjviewer
        vd = mujoco.MjData(sim.m)
        viewer = mjviewer.launch_passive(sim.m, vd, key_callback=lambda k: released.set() if (k == 257 and a.mode == "gantry") else None)
    snap = {"qpos": sim.d.qpos.copy()}
    stop_view = threading.Event()

    def view_loop():
        # Rendering may block for hundreds of ms; keep it off the physics/DDS thread (50 ms runner watchdog).
        while viewer is not None and viewer.is_running() and not stop_view.is_set():
            vd.qpos[:] = snap["qpos"]
            mujoco.mj_forward(sim.m, vd)
            viewer.sync()
            time.sleep(0.03)

    if viewer is not None:
        threading.Thread(target=view_loop, daemon=True).start()
    print(f"[sim_dds] R1 on DDS domain {DOMAIN} / {IFACE}; mode={a.mode}; viewer={viewer is not None}", flush=True)

    dt, n, t0 = sim.m.opt.timestep, 0, time.monotonic()
    last, maxgap = t0, 0.0
    nxt = t0
    try:
        while viewer is None or viewer.is_running():
            nxt += dt
            now = time.monotonic(); maxgap = max(maxgap, now - last); last = now
            sim._torque_cmd()
            mujoco.mj_step(sim.m, sim.d)
            if a.mode == "gantry" and not released.is_set() and a.release_after and time.monotonic() - t0 > a.release_after:
                released.set(); print("[sim_dds] gantry released", flush=True)
            if a.mode == "gantry" and a.release_file and not released.is_set() and Path(a.release_file).exists():
                released.set(); print("[sim_dds] gantry released (file)", flush=True)
            if not released.is_set():
                sim.d.qpos[:7] = base; sim.d.qvel[:6] = 0
            n += 1
            q, dq, quat, gyro, tau = sim.lowstate_arrays()
            for i, sl in enumerate(SLOTS):
                ms = msg.motor_state[sl]
                ms.mode, ms.q, ms.dq, ms.tau_est = 1, float(q[i]), float(dq[i]), float(tau[i])
                ms.temperature = [35, 35]
            msg.imu_state.quaternion = [float(x) for x in quat]
            msg.imu_state.gyroscope = [float(x) for x in gyro]
            msg.tick = int((time.monotonic() - t0) * 1000)
            msg.crc = crc.Crc(msg)
            pub.Write(msg)
            if viewer is not None and n % 10 == 0:
                snap["qpos"] = sim.d.qpos.copy()
            if n % 1000 == 0:
                mt = sim.metrics()
                print(f"[sim_dds] t={n*dt:.1f}s cmds={sim.cmd_count} maxgap={maxgap*1000:.0f}ms z={mt['z']:.2f} tilt={mt['tilt_deg']:.1f} xy=({mt['xy'][0]:.2f},{mt['xy'][1]:.2f})", flush=True)
                maxgap = 0.0
            if a.seconds and time.monotonic() - t0 > a.seconds:
                break
            sl = nxt - time.monotonic()
            if sl > 0:
                time.sleep(sl)
            elif sl < -0.1:
                nxt = time.monotonic()  # fell behind; don't spiral
    finally:
        stop_view.set()
        if viewer is not None:
            viewer.close()


if __name__ == "__main__":
    main()
