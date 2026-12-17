"""Transport-agnostic port of the R1 firmware MimicCore (FSM 805 "MimicPunch" / fight mode).

Source of truth: unitree-mujoco-web `src/core/drivers/r1_fw.ts::R1MimicDriver` (decoded from r1_controller
1.0.2.181/223) and the pack config `config.yaml` (values from ai_sport 1.0.2.154 `motions/mimic_punch.yaml`).

This module never touches DDS or hardware. It maps a measured state (24 policy dofs, pelvis gyro, pelvis
quaternion) to a 24-dof joint target at 50 Hz. Safety gating and transport live elsewhere.
"""
from __future__ import annotations

import csv
import math
from dataclasses import dataclass
from pathlib import Path

import numpy as np
import onnxruntime as ort
import yaml

F32 = np.float32
NDOF = 24
FRAME = 6 + 3 * NDOF  # 78
HIST = 10
DT = 0.02


def _f32(x):
    return np.asarray(x, dtype=F32)


def projected_gravity(quat_wxyz) -> np.ndarray:
    """R(q)^T * [0,0,-1] (world gravity expressed in the body frame)."""
    w, x, y, z = (float(v) for v in quat_wxyz)
    # third row of R scaled by -1 == -(R^T e_z)
    return _f32([-2 * (x * z - w * y), -2 * (y * z + w * x), -(1 - 2 * (x * x + y * y))])


@dataclass
class Clip:
    name: str
    rows: np.ndarray  # (N, 64)
    rot_detect: int
    cool: float
    api: int | None


class MimicCore:
    def __init__(self, pack_dir: str | Path, providers=None):
        pack = Path(pack_dir)
        cfg = yaml.safe_load((pack / "config.yaml").read_text())
        r1 = cfg["r1"]
        m = r1["mimic"]
        assert m["mimic_name"] == "punch"
        self.joint_names: list[str] = list(r1["joint_names"])
        assert len(self.joint_names) == NDOF
        self.default = _f32(m["default_dof_pos"])
        self.kp = _f32(m["kp"])
        self.kd = _f32(m["kd"])
        self.action_scale = float(m["action_scale"])
        self.lim_idx = list(m["limits_joint_idx"])
        self.lower = _f32(m["dof_lower_limits"])
        self.upper = _f32(m["dof_upper_limits"])
        self.obs_scale = _f32(m["obs_scale"])
        tw = m["twist"]
        self.tw_scale = _f32(tw["scale"])
        self.tw_offset = _f32(tw["offset"])
        self.tw_min = _f32(tw["min"])
        self.tw_decay = F32(tw["decay"])
        dt, rc = 1.0 / tw["fs"], 1.0 / (tw["fc"] * 6.28318548)
        self.alpha = F32(dt / (dt + rc))
        self.default_traj = m["default_traj"]
        self.front_get_up = m["front_get_up"]
        self.back_get_up = m["back_get_up"]
        self.fall_down_length = float(m["fall_down_length"])
        self.front_down = _f32(m["front_down_jpos"])
        self.back_down = _f32(m["back_down_jpos"])
        self.transit_length = float(m["transit_length"])
        self.buttons: dict[str, str] = dict(m["buttons"])
        self.labels = {}
        for g in cfg.get("control_ui", {}).get("actions", []):
            for it in g["items"]:
                self.labels[it["combo"]] = it["label"]

        self.clips: dict[str, Clip] = {}
        self.api_map: dict[int, str] = {}
        for name, p in m["clips"].items():
            rows = np.loadtxt(pack / "aux" / f"{p['file']}.csv", delimiter=",", dtype=F32, ndmin=2)
            assert rows.shape[1] == 64, (name, rows.shape)
            api = p.get("api")
            self.clips[name] = Clip(name, rows, int(p["rot_detect"]), float(p["cool"]), api)
            if api is not None:
                self.api_map[int(api)] = name
        for combo, name in self.buttons.items():
            assert name == "get_up" or name in self.clips, (combo, name)

        providers = providers or ["CPUExecutionProvider"]
        self.net_twist = ort.InferenceSession(str(pack / "checkpoints" / "805_fight.onnx"), providers=providers)
        self.net_clip = ort.InferenceSession(str(pack / "aux" / "clip.onnx"), providers=providers)
        self.reset(None)

    # ------------------------------------------------------------------ state
    def reset(self, state):
        """state: (q24, dq24, gyro3, quat_wxyz) or None (only allowed before first step)."""
        self.lpf = None
        self.tw = np.zeros(3, F32)
        self.frame = 0
        self.track = self.default_traj
        self.transit = 0.0
        self.fall_t = 0.0
        self.fall_state = 2  # 0 front, 1 back, 2 none
        self.cooling: dict[str, int] = {}
        self.used = 0
        self.queue: list[int] = []
        self.pending: list[str] = []
        self.last = np.zeros(NDOF, F32)
        self.net_act = np.zeros(NDOF, F32)
        self.last_tgt = np.zeros(64, F32)
        self.next = self._row(self.track, 0)
        self.fall_start = self.default.copy()
        self.fall_des = self.default.copy()
        self.hist: list[np.ndarray] = []
        if state is not None:
            f = self._obs_frame(*state)
            self.hist = [f.copy() for _ in range(HIST)]

    def _row(self, name, k):
        r = self.clips[name].rows
        return r[min(max(k, 0), len(r) - 1)]

    def _nrows(self, name):
        c = self.clips.get(name)
        return 0 if c is None else len(c.rows)

    def _obs_frame(self, q, dq, gyro, quat):
        sc = self.obs_scale
        f = np.empty(FRAME, F32)
        f[0:3] = _f32(gyro) * sc[0]
        f[3:6] = projected_gravity(quat) * sc[1]
        f[6:6 + NDOF] = (_f32(q) - self.default) * sc[2]
        f[6 + NDOF:6 + 2 * NDOF] = _f32(dq) * sc[3]
        f[6 + 2 * NDOF:] = self.last * sc[4]
        return np.clip(f, -100, 100).astype(F32)

    # ------------------------------------------------------------------ inputs
    def press(self, combo: str):
        """Remote combo (e.g. 'R1+Up') or 'Start' (stop the move) or 'api:<id>'. Handled at the next step."""
        self.pending.append(combo)

    def _twist_decay(self, c, t, mn):
        step = self.tw_decay
        if (abs(c) < abs(t) and t * c >= 0) or t * c < 0:
            return F32(t - (-1 if t < 0 else 1) * step)
        if abs(c) > abs(t) and t * c >= 0:
            return t if mn > abs(c) else c
        return c

    def _update_twist(self, cmd):
        s = self.tw_scale
        ly = np.clip(cmd[0] / s[0], -1, 1)
        lx = np.clip(-cmd[1] / s[1], -1, 1)
        rx = np.clip(-cmd[2] / s[2], -1, 1)
        inp = _f32([ly * s[0], -lx * s[1], -rx * s[2]])
        self.lpf = inp if self.lpf is None else (self.alpha * inp + (1 - self.alpha) * self.lpf).astype(F32)
        c = self.lpf.copy()
        c[0] = max(c[0], F32(-0.8))
        self.tw[0] = self._twist_decay(c[0], self.tw[0], self.tw_min[0])
        self.tw[1] = self._twist_decay(c[1], self.tw[1], self.tw_min[1])
        self.tw[2] = 0 if abs(c[2]) < self.tw_min[2] else c[2]

    def _set_motion(self, name):
        if name == "get_up":
            if self.fall_t < self.fall_down_length:
                return
            g = {0: self.front_get_up, 1: self.back_get_up}.get(self.fall_state)
            if g and g in self.clips:
                self.track, self.frame, self.transit = g, 0, 0.0
            return
        if self.fall_state != 2 or name not in self.clips:
            return
        self.track, self.frame, self.transit = name, 0, 0.0
        self.cooling[name] = round(self.clips[name].cool / DT)
        self.used += 1

    def _can_fire(self):
        return self.frame == -1 or self.frame >= self._nrows(self.track) - 10

    def _buttons(self):
        pend, self.pending = self.pending, []
        for c in pend:
            if c == "Start":
                if self.frame >= 0:
                    self.frame = self._nrows(self.track)
                    self.transit = self.transit_length
                    self.last_tgt = self.next
                self.queue = []
            elif c.startswith("api:"):
                self.queue.append(min(max(int(c[4:]), 0), 1000))
            else:
                name = self.buttons.get(c)
                if name and self.cooling.get(name, 0) <= 0 and self._can_fire():
                    self._set_motion(name)
                    self.queue = []
        if self.queue and self._can_fire():
            name = self.api_map.get(self.queue.pop(0))
            if name:
                self._set_motion(name)

    def _track_offline(self, q, quat):
        if self.frame >= 0:
            n = self._nrows(self.track)
            if self.transit == 0:
                self.next = self._row(self.track, self.frame)
            else:
                r = float(np.clip(self.transit / self.transit_length, 0, 1))
                d = self._row(self.default_traj, 1 << 30)
                self.next = ((1 - r) * d + r * self.last_tgt).astype(F32)
            if self.frame >= n and self.transit == 0:
                self.frame = -1
            else:
                self.frame = min(self.frame + 1, 100000)
                self.transit = float(np.clip(self.transit - DT, 0, self.transit_length))
        check = self.frame == -1 or self.clips[self.track].rot_detect == 1
        g = projected_gravity(quat)
        if check and (self.fall_t > 0 or g[2] > -0.5):
            if self.fall_t == 0:
                self.fall_start = _f32(q).copy()
                self.frame = -1
            a = float(np.clip(self.fall_t / self.fall_down_length, 0, 1))
            self.fall_state = 1 if g[0] >= -0.1 else 0
            down = self.front_down if self.fall_state == 0 else self.back_down
            self.fall_des = ((1 - a) * self.fall_start + a * down).astype(F32)
            self.fall_t = min(self.fall_t + DT, 10000.0)
        else:
            self.fall_t, self.fall_state = 0.0, 2
        for k in list(self.cooling):
            self.cooling[k] = max(self.cooling[k] - 1, 0)

    # ------------------------------------------------------------------ step
    def step(self, q, dq, gyro, quat_wxyz, cmd=(0.0, 0.0, 0.0)) -> np.ndarray:
        """One 50 Hz tick. Returns the 24-dof joint target (policy dof order)."""
        q, dq, gyro, quat = _f32(q), _f32(dq), _f32(gyro), _f32(quat_wxyz)
        for name, v, n in (("q", q, NDOF), ("dq", dq, NDOF), ("gyro", gyro, 3), ("quat", quat, 4)):
            if v.shape != (n,) or not np.all(np.isfinite(v)):
                raise ValueError(f"invalid {name}")
        if not self.hist:
            self.reset((q, dq, gyro, quat))
        self._buttons()
        f = self._obs_frame(q, dq, gyro, quat)
        self.hist.append(f)
        self.hist = self.hist[-HIST:]
        p_obs = np.stack(self.hist)[None].astype(F32)
        self._update_twist(_f32(cmd))
        self._track_offline(q, quat)
        if self.frame >= 0:
            out = self.net_clip.run(None, {"p_obs": p_obs, "cmd": self.next[None].astype(F32)})[0][0]
        else:
            d, t = 0.087266, self.tw
            x = F32(t[0] * math.cos(d) - t[1] * math.sin(d))
            y = F32(t[0] * math.sin(d) + t[1] * math.cos(d))
            z = t[2]
            if abs(x) < 0.2 and abs(z) > 0.4:
                x = F32(0.2)
            c = _f32([x, y, z]) + self.tw_offset
            out = self.net_twist.run(None, {"p_obs": p_obs, "cmd": c[None]})[0][0]
        self.net_act = (np.clip(out[:NDOF], -10, 10) * self.action_scale).astype(F32)
        tgt = (self.default + self.net_act).astype(F32)
        for j in self.lim_idx:
            tgt[j] = min(max(tgt[j], self.lower[j]), self.upper[j])
        self.last = self.net_act.copy()
        if self.fall_state != 2:
            tgt = self.fall_des.copy()
            self.last[:] = 0
        if not np.all(np.isfinite(tgt)):
            raise FloatingPointError("non-finite target")
        return tgt

    @property
    def status(self) -> str:
        if self.fall_state != 2:
            return "fall pose"
        if self.frame >= 0:
            return f"clip {self.track} {self.frame}/{self._nrows(self.track)}"
        return "idle (guard)"
