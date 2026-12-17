"""R1 fight-mode executor over DDS (rt/lowstate -> MimicCore -> rt/lowcmd).

DEFAULT IS DRY RUN: subscribes to rt/lowstate only, runs the policy on the real state and logs the targets it WOULD
send. In dry run no publisher is created and no mode RPC is called, so the robot cannot be moved by this program.

--live (operator only, robot suspended, E-stop in hand) requires typing the confirmation phrase, then:
  r  check state, release any observed controller, verify release, hold pose, ramp to guard
     Releasing the controller can make the robot fall; mode compatibility is unverified.
  p  start the policy (after the ramp finished)      --scope upper (default): legs held, waist+arms from policy
  moves: see r1fight/keymap.py (dashboard: out/dashboard/index.html)   s  stop current move
  q / Ctrl+C  damping (kp=0) on every commanded joint, then exit
Watchdogs (500 Hz writer): lowstate age > 50 ms or non-finite state/target -> damping.
Full-scope policy tilt > 60 deg is reported as a warning; it does not trigger damping.
After exit the firmware controller is NOT restored: use the remote / reboot as for the official SDK example.
"""
from __future__ import annotations

import argparse
import json
import math
import os
import queue
import select
import sys
import termios
import threading
import time
import tty
from pathlib import Path

import numpy as np

from .mimic_core import NDOF, MimicCore, projected_gravity

PACK = Path(__file__).resolve().parents[1] / "pack"
LOGDIR = Path(__file__).resolve().parents[1] / "logs"
CONFIRM = "EU ENTENDO OS RISCOS"
# policy dof -> unitree_hg LowCmd/LowState slot (mimic_punch.yaml client_joint_idx == SDK joint_idx_in_idl)
SLOTS = [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 15, 16, 17, 18, 19, 22, 23, 24, 25, 26]
HEAD_SLOTS, HEAD_KP, HEAD_KD = [29, 30], [50.0, 10.0], [2.0, 0.1]
UPPER = list(range(12, 24))  # waist roll/yaw + both arms
from .keymap import KEYMAP, FLOOR_KEYS  # noqa: E402
KEYS = {k: v[0] for k, v in KEYMAP.items()}
# walking (hold-to-walk: arrow keys / , . ; released -> stop after WALK_HOLD_S). Values exceed the policy dead bands
# Pack maxima: twist scale [1.0, 1.0, 1.5] (inputs clipped to +-1 x scale), backward clamped at -0.8 in MimicCore.
WALK = {"UP": (1.0, 0.0, 0.0), "DOWN": (-0.8, 0.0, 0.0), "LEFT": (0.0, 0.0, 1.5), "RIGHT": (0.0, 0.0, -1.5),
        ",": (0.0, 1.0, 0.0), ".": (0.0, -1.0, 0.0)}
WALK_HOLD_S = 0.6
STALE_S, TILT_LIMIT_DEG, RAMP_S, DAMP_KD, WRITE_DT = 0.05, 60.0, 3.0, 3.0, 0.002


class Supervisor:
    """Pure state machine producing the per-slot command; transport-free so it can be tested with fakes."""

    def __init__(self, core: MimicCore, scope: str = "upper"):
        assert scope in ("upper", "full")
        self.core, self.scope = core, scope
        self.phase = "idle"  # idle -> seed -> ramp -> hold -> policy ; any -> damp
        self.reason = ""
        self.tilt_warning = False
        self.lock = threading.Lock()
        self.exit_requested = threading.Event()
        self.inflight = set()
        self.ramp_from = None
        self.ramp_t0 = 0.0
        self.head_hold = None
        self.target = core.default.copy()

    def begin_operation(self, name, damping=False):
        # Reservation is the operation's linearization point. The actual SDK
        # call follows without the lock and may run or finish after a stop.
        with self.lock:
            if self.phase == "uncertain":
                if not (damping and self.exit_requested.is_set()):
                    return False
            elif (self.phase == "damp") != damping:
                return False
            self.inflight.add(name)
            return True

    def end_operation(self, name):
        with self.lock:
            self.inflight.discard(name)

    def _damp_locked(self, reason):
        if self.phase not in ("damp", "uncertain"):
            if self.inflight:
                self.phase, self.reason = "uncertain", f"{reason}; in-flight {sorted(self.inflight)} outcome uncertain"
            else:
                self.phase, self.reason = "damp", reason

    def damp(self, reason):
        with self.lock:
            self._damp_locked(reason)

    def uncertain(self, reason):
        with self.lock:
            self.phase, self.reason = "uncertain", reason

    def seed(self, q24, head_q):
        with self.lock:
            if self.phase != "idle":
                return False
            self.target = np.asarray(q24, np.float32).copy()
            self.head_hold = list(head_q)
            self.phase = "seed"
            return True

    def start_ramp(self, q24, now):
        with self.lock:
            if self.phase != "seed":
                return False
            self.ramp_from, self.ramp_t0, self.phase = np.asarray(q24, np.float32).copy(), now, "ramp"
            return True

    def start_policy(self, state):
        with self.lock:
            if self.phase != "hold":
                return False
            self.core.reset(state)
            self.phase = "policy"
            return True

    def policy_target(self, tgt24):
        with self.lock:
            if self.phase != "policy":
                return
            t = np.asarray(tgt24, np.float32)
            if not np.all(np.isfinite(t)):
                self._damp_locked("non-finite policy target")
                return
            t = np.clip(t, self.core.lower, self.core.upper)
            if self.scope == "upper":
                full = self.core.default.copy()
                full[UPPER] = t[UPPER]
                t = full
            self.target = t

    def command(self, now, state_age, quat, include_phase=False):
        """Returns (q24, kp24, kd24) to write this writer tick, applying watchdogs."""
        with self.lock:
            c = self.core
            if self.phase == "uncertain":
                # The existing writer may try damping after an admitted call
                # returns. Uncertainty remains sticky; this is not receipt.
                if not self.exit_requested.is_set() or self.head_hold is None:
                    return None
                out = (self.target, np.zeros(NDOF, np.float32), np.full(NDOF, DAMP_KD, np.float32))
                return (*out, True) if include_phase else out
            self.tilt_warning = False
            if self.phase not in ("idle", "damp"):
                if state_age > STALE_S:
                    self._damp_locked(f"lowstate stale {state_age*1000:.0f} ms")
                elif quat is None or not np.all(np.isfinite(quat)):
                    self._damp_locked("non-finite imu")
                elif self.phase == "policy" and self.scope == "full":
                    g = projected_gravity(quat)
                    self.tilt_warning = math.degrees(math.acos(max(-1.0, min(1.0, -float(g[2]))))) > TILT_LIMIT_DEG
            if self.phase == "damp":
                out = (self.target, np.zeros(NDOF, np.float32), np.full(NDOF, DAMP_KD, np.float32))
                return (*out, True) if include_phase else out
            if self.phase == "ramp":
                a = min(1.0, (now - self.ramp_t0) / RAMP_S)
                a = a * a * (3 - 2 * a)  # smoothstep
                self.target = ((1 - a) * self.ramp_from + a * c.default).astype(np.float32)
                if a >= 1.0:
                    self.phase = "hold"
            out = (self.target, c.kp, c.kd)
            return (*out, False) if include_phase else out


# ---------------------------------------------------------------------------------------------- DDS
def dds_init(interface):
    from importlib.metadata import version
    import unitree_sdk2py.core.channel as channel
    if version("cyclonedds") != "0.10.2":
        raise SystemExit("Use the r1-sdk venv (CycloneDDS 0.10.2).")
    channel.ChannelConfigHasInterface = ('<CycloneDDS><Domain><General><Interfaces><NetworkInterface '
                                         'name="$__IF_NAME__$" priority="default" multicast="default"/>'
                                         '</Interfaces></General></Domain></CycloneDDS>')
    channel.ChannelFactoryInitialize(0, interface)
    return channel


class StateReader(threading.Thread):
    def __init__(self, channel):
        super().__init__(daemon=True)
        from unitree_sdk2py.idl.unitree_hg.msg.dds_ import LowState_
        self.sub = channel.ChannelSubscriber("rt/lowstate", LowState_)
        self.sub.Init()
        self.msg, self.t, self.count, self.stop = None, 0.0, 0, False
        self.state_lock = threading.Lock()

    def run(self):
        while not self.stop:
            m = self.sub.Read(timeout=0.05)
            if m is not None:
                received = time.monotonic()
                with self.state_lock:
                    self.msg, self.t = m, received
                    self.count += 1

    def snapshot_sample(self):
        with self.state_lock:
            m, t, count = self.msg, self.t, self.count
        if m is None:
            return None, math.inf, count, t
        ms = m.motor_state
        q = np.array([ms[s].q for s in SLOTS], np.float32)
        dq = np.array([ms[s].dq for s in SLOTS], np.float32)
        gyro = np.array(m.imu_state.gyroscope, np.float32)
        quat = np.array(m.imu_state.quaternion, np.float32)  # w x y z
        head = [float(ms[s].q) for s in HEAD_SLOTS]
        return dict(q=q, dq=dq, gyro=gyro, quat=quat, head=head, mode_machine=int(m.mode_machine),
                    temp=[list(ms[s].temperature) for s in SLOTS]), time.monotonic() - t, count, t

    def snapshot(self):
        state, age, _, _ = self.snapshot_sample()
        return state, age


def preflight(reader, seconds=2.0, sample=None):
    t0 = time.monotonic()
    while reader.snapshot_sample()[2] < 50 and time.monotonic() - t0 < seconds + 3:
        time.sleep(0.05)
    s, age, count, _ = sample if sample is not None else reader.snapshot_sample()
    probs = []
    if count < 50:
        probs.append("fewer than 50 rt/lowstate samples")
    if s is None:
        return None, probs + ["no rt/lowstate samples"]
    if not math.isfinite(age) or age < 0 or age > STALE_S:
        probs.append(f"state age {age*1000:.0f} ms")
    for k in ("q", "dq", "gyro", "quat", "head"):
        if not np.all(np.isfinite(s[k])):
            probs.append(f"non-finite {k}")
    if abs(float(np.linalg.norm(s["quat"])) - 1) > 0.05:
        probs.append("imu quaternion not unit")
    return s, probs


def activation_preflight(reader, msc, cancelled=lambda: False, before_release=lambda: None, authority=None):
    """Called only on operator r; release an observed service, then verify."""
    def checked_mode():
        code, mode = msc.CheckMode()
        if type(code) is not int or code != 0 or not isinstance(mode, dict) or not isinstance(mode.get("name"), str):
            raise ValueError("CheckMode failed or returned an invalid response")
        return mode["name"]

    def checked_state():
        state, problems = preflight(reader, seconds=-3)
        if problems:
            raise ValueError("; ".join(problems))
        return state

    name = checked_mode()
    checked_state()  # Immediately before any release; never trust the startup sample.
    if cancelled():
        raise ValueError("activation cancelled")
    if name:
        print(f"Releasing observed motion service {name!r}; compatibility is unverified", flush=True)
        before_release()  # Durable before RPC: timeout/crash may still release.
        if authority is not None and not authority.begin_operation("release"):
            raise ValueError("activation cancelled")
        try:
            result = msc.ReleaseMode()
        finally:
            if authority is not None:
                authority.end_operation("release")
        release_done = time.monotonic()
        if not isinstance(result, tuple) or len(result) != 2 or type(result[0]) is not int or result[0] != 0:
            raise ValueError("ReleaseMode failed or returned an invalid response")
        if checked_mode() != "":
            raise ValueError("motion service still active after release")
        deadline = time.monotonic() + STALE_S
        while reader.snapshot_sample()[3] <= release_done:
            if cancelled() or time.monotonic() >= deadline:
                raise ValueError("no fresh post-release lowstate sample")
            time.sleep(0.001)
    return checked_state()  # RPCs can consume the freshness window.


def keyreader():
    fd = sys.stdin.fileno()
    old = termios.tcgetattr(fd)
    tty.setcbreak(fd)

    pending: list = []
    arrows = {b"\x1b[A": "UP", b"\x1b[B": "DOWN", b"\x1b[C": "RIGHT", b"\x1b[D": "LEFT"}

    def get():
        # read raw bytes from the fd (NOT sys.stdin: its buffer hides the rest of an escape sequence from select)
        if select.select([fd], [], [], 0)[0]:
            data = os.read(fd, 256)
            i = 0
            while i < len(data):
                if data[i:i + 1] == b"\x1b":
                    seq = data[i:i + 3]
                    if len(seq) < 3 and select.select([fd], [], [], 0.02)[0]:
                        data += os.read(fd, 256)
                        seq = data[i:i + 3]
                    if seq in arrows:
                        pending.append(arrows[seq])
                    i += 3
                else:
                    pending.append(data[i:i + 1].decode(errors="ignore"))
                    i += 1
        return pending.pop(0) if pending else None

    return get, lambda: termios.tcsetattr(fd, termios.TCSADRAIN, old)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--interface", default="enp46s0")
    ap.add_argument("--live", action="store_true", help="allow publishing rt/lowcmd (operator only)")
    ap.add_argument("--scope", choices=["upper", "full"], default="upper")
    ap.add_argument("--allow-floor", action="store_true", help="enable get-down/get-up keys (z c u)")
    ap.add_argument("--command-socket", help="optional private local socket for state-checked commands")
    ap.add_argument("--ipc-managed", action="store_true", help="use authenticated IPC lifecycle instead of terminal")
    ap.add_argument("--seconds", type=float, default=20, help="dry-run duration")
    ap.add_argument("--dry-moves", default="1,2,3", help="moves injected during dry run (policy is open-loop "
                    "w.r.t. the real body there; only checks the pipeline)")
    a = ap.parse_args()
    if a.ipc_managed and (not a.live or not a.command_socket):
        ap.error("--ipc-managed requires --live and --command-socket")
    from .session_fence import SessionFence
    # Keep the descriptor until process exit, even if cleanup returns while a
    # daemon writer is still blocked inside transport.
    global _runner_fence
    _runner_fence = SessionFence()
    _runner_fence.__enter__()
    run(a, _runner_fence)


def run(a, fence):
    from .identity import tree_digest
    identity = {"pack_sha256": tree_digest(PACK), "code_sha256": tree_digest(Path(__file__).resolve().parent, python_only=True)}
    core = MimicCore(PACK)
    if (identity["pack_sha256"] != tree_digest(PACK) or
            identity["code_sha256"] != tree_digest(Path(__file__).resolve().parent, python_only=True)):
        raise SystemExit("pack or code changed while loading; nothing was published")
    channel = dds_init(a.interface)
    reader = StateReader(channel)
    reader.start()
    s, probs = preflight(reader)
    print(json.dumps({"preflight_problems": probs, "lowstate_samples": reader.count,
                      "mode_machine": None if s is None else s["mode_machine"],
                      "head_q": None if s is None else s["head"]}), flush=True)
    if probs:
        raise SystemExit("preflight failed; nothing was published")
    LOGDIR.mkdir(exist_ok=True)
    log = open(LOGDIR / time.strftime(f"{'live' if a.live else 'dry'}-%Y%m%dT%H%M%S.jsonl"), "w")

    if not a.live:
        # passive: policy runs on the real state; NO publisher, NO RPC
        moves = [KEYS[k] for k in a.dry_moves.split(",") if k in KEYS]
        n, t_next, worst = 0, time.monotonic(), 0.0
        while n < int(a.seconds / 0.02):
            t_next += 0.02
            st, age = reader.snapshot()
            if n and n % 150 == 0 and moves:
                core.press(moves.pop(0))
            t0 = time.perf_counter()
            tgt = core.step(st["q"], st["dq"], st["gyro"], st["quat"])
            worst = max(worst, time.perf_counter() - t0)
            log.write(json.dumps({"t": n * 0.02, "age_ms": age * 1000, "status": core.status,
                                  "q": st["q"].round(4).tolist(), "target": tgt.round(4).tolist()}) + "\n")
            n += 1
            time.sleep(max(0.0, t_next - time.monotonic()))
        reader.stop = True
        print(json.dumps({"dry_run_ticks": n, "max_infer_ms": round(worst * 1000, 2), "log": log.name,
                          "published": False}), flush=True)
        return

    # ------------------------------------------------------------------ live (operator)
    print(__doc__)
    if a.scope == "upper":
        print("Scope: upper (legs locked). Robot SUSPENDED, area clear, E-stop in hand.")
    else:
        print("Scope: full. Feet ON THE GROUND, gantry slack but catching, area clear, E-stop in hand.")
    if not a.ipc_managed and input(f'Type "{CONFIRM}" to continue: ').strip() != CONFIRM:
        raise SystemExit("not confirmed; nothing was published")
    from unitree_sdk2py.comm.motion_switcher.motion_switcher_client import MotionSwitcherClient
    from unitree_sdk2py.idl.default import unitree_hg_msg_dds__LowCmd_
    from unitree_sdk2py.idl.unitree_hg.msg.dds_ import LowCmd_
    from unitree_sdk2py.utils.crc import CRC

    sup = Supervisor(core, a.scope)
    pub = None  # Construct only after activation checks.
    crc, cmd = CRC(), unitree_hg_msg_dds__LowCmd_()
    stop_writer = threading.Event()
    writer_started = threading.Event()
    writer_failed = threading.Event()
    # The process-lifetime fence also serializes recovery with marker creation.
    marker = fence.marker
    marker_owned = False
    def mark_uncertain():
        nonlocal marker_owned
        token = fence.begin_incident()
        marker_owned = True
        print(f"INTERLOCK incident token: {token}", flush=True)
    if marker.exists():
        sup.uncertain("persistent release/output interlock; operator recovery required")

    def writer():
        nxt = time.monotonic()
        first = True
        first_sample = None
        while not stop_writer.is_set():
            nxt += WRITE_DT
            if first:
                first_sample = reader.snapshot_sample()
                st, problems = preflight(reader, seconds=-3, sample=first_sample)
                if problems or not sup.seed(st["q"], st["head"]):
                    sup.damp("invalid first-write state: " + "; ".join(problems))
                    return
                first = False
                age = 0.0
            else:
                st, age = reader.snapshot()
            output = sup.command(time.monotonic(), age, None if st is None else st["quat"], include_phase=True)
            if output is None:
                return
            q, kp, kd, damping_frame = output
            cmd.mode_pr = 0
            cmd.mode_machine = 0 if st is None else st["mode_machine"]
            for i, sl in enumerate(SLOTS):
                mc = cmd.motor_cmd[sl]
                mc.mode, mc.q, mc.dq, mc.tau, mc.kp, mc.kd = 1, float(q[i]), 0.0, 0.0, float(kp[i]), float(kd[i])
            for j, sl in enumerate(HEAD_SLOTS):
                mc = cmd.motor_cmd[sl]
                damp = damping_frame
                mc.mode, mc.q, mc.dq, mc.tau = 1, float(sup.head_hold[j]), 0.0, 0.0
                mc.kp, mc.kd = (0.0, HEAD_KD[j]) if damp else (HEAD_KP[j], HEAD_KD[j])
            cmd.crc = crc.Crc(cmd)
            if first_sample is not None:
                age_now = time.monotonic() - first_sample[3]
                if not math.isfinite(age_now) or not 0 <= age_now <= STALE_S:
                    sup.damp("first-write state expired")
                    return
                first_sample = None
            try:
                # Compare against the phase that produced this frame, not a
                # stale check made before encoding/CRC.
                if not sup.begin_operation("write", damping_frame):
                    continue
                try:
                    result = pub.Write(cmd)
                finally:
                    sup.end_operation("write")
                if result is not True:
                    raise RuntimeError("DDS Write did not report success")
            except Exception as exc:
                writer_failed.set()
                sup.uncertain(f"writer failed: {exc}")
                return
            writer_started.set()
            time.sleep(max(0.0, nxt - time.monotonic()))

    get, restore = (lambda: None, lambda: None) if a.ipc_managed else keyreader()
    keys = queue.Queue(maxsize=128)
    stop_keys = threading.Event()
    exit_requested = sup.exit_requested

    def read_keys():
        try:
            while not stop_keys.is_set():
                key = get()
                if key == "q":
                    exit_requested.set()
                    sup.damp("operator q")
                    return
                if key is not None:
                    try:
                        keys.put_nowait(key)
                    except queue.Full:
                        pass
                stop_keys.wait(0.001)
        except Exception:
            sup.damp("terminal input failed")

    key_thread = threading.Thread(target=read_keys, daemon=True)
    key_thread.start()
    wt = None
    walk_cmd, walk_until = (0.0, 0.0, 0.0), 0.0
    print("Andar (segure; só --scope full): setas = frente/trás/girar, ',' '.' = lado, espaço = parar", flush=True)
    print("Teclas: r=verificar+guarda  p=policy  q=amortecer+sair  | golpes: " +
          "  ".join(f"{k}={v[1]}" for k, v in KEYMAP.items()), flush=True)
    ipc = None
    last_tilt_warning = False
    try:
        if a.command_socket:
            from .command_ipc import CommandIPC
            ipc = CommandIPC(a.command_socket, sup, a.allow_floor, identity, lifecycle_queue=keys if a.ipc_managed else None)
            ipc.start()
        def apply_ipc_walk(key):
            nonlocal walk_cmd, walk_until
            if key == " ":
                walk_cmd, walk_until = (0.0, 0.0, 0.0), 0.0
            else:
                walk_cmd, walk_until = WALK[key], time.monotonic() + WALK_HOLD_S
        t_next = time.monotonic()
        while True:
            try:
                k = keys.get_nowait()
            except queue.Empty:
                k = None
            st, age = reader.snapshot()
            if k == "q":
                sup.damp("operator q")
                break
            if k == "r" and sup.phase == "idle":
                msc = MotionSwitcherClient()
                msc.SetTimeout(5.0)
                msc.Init()
                # r explicitly authorizes release of the observed service; the SDK
                # supplies no R1 compatibility allowlist. Verify release before output.
                try:
                    st = activation_preflight(reader, msc, lambda: sup.phase in ("damp", "uncertain"), mark_uncertain, sup)
                except Exception as exc:
                    if marker.exists():
                        sup.uncertain(f"release outcome uncertain: {exc}")
                    print(f"activation rejected: {exc}", flush=True)
                    continue
                # Use the exact validated snapshot to seed the first command.
                if sup.phase == "damp":
                    continue
                try:
                    if not marker_owned:
                        mark_uncertain()  # Already-released mode still needs a crash interlock.
                    if not sup.begin_operation("publisher"):
                        continue
                    try:
                        pub = channel.ChannelPublisher("rt/lowcmd", LowCmd_)
                    finally:
                        sup.end_operation("publisher")
                    if not sup.begin_operation("publisher_init"):
                        continue
                    try:
                        pub.Init()
                    finally:
                        sup.end_operation("publisher_init")
                    wt = threading.Thread(target=writer, daemon=True)
                    if not sup.begin_operation("writer_start"):
                        wt = None
                        continue
                    try:
                        wt.start()
                    finally:
                        sup.end_operation("writer_start")
                    started = writer_started.wait(1.0)
                    if exit_requested.is_set():
                        continue  # let the same writer attempt damping if it returns
                    if not started or writer_failed.is_set():
                        raise RuntimeError("writer did not confirm successful write")
                    ramp_sample = reader.snapshot_sample()
                    st, problems = preflight(reader, seconds=-3, sample=ramp_sample)
                    ramp_age = time.monotonic() - ramp_sample[3]
                    if problems or not math.isfinite(ramp_age) or not 0 <= ramp_age <= STALE_S:
                        sup.damp("invalid ramp state: " + "; ".join(problems))
                        continue
                    if sup.start_ramp(st["q"], time.monotonic()):
                        print("ramping to guard pose (3 s)...", flush=True)
                except Exception as exc:
                    stop_writer.set()
                    sup.uncertain(f"activation/output uncertain: {exc}")
                    print(f"activation rejected: {exc}", flush=True)
            elif k == "p":
                ok = sup.start_policy((st["q"], st["dq"], st["gyro"], st["quat"]))
                print("policy ON" if ok else f"cannot start policy in phase {sup.phase}", flush=True)
            elif k in WALK:
                walk_cmd, walk_until = WALK[k], time.monotonic() + WALK_HOLD_S
            elif k == " ":
                walk_cmd, walk_until = (0.0, 0.0, 0.0), 0.0
            elif k in FLOOR_KEYS and not a.allow_floor:
                print("deitar/levantar bloqueado (use --allow-floor)", flush=True)
            elif k in KEYS and sup.phase == "policy":
                core.press(KEYS[k])
                print(f"golpe: {KEYMAP[k][1]}", flush=True)
            if ipc is not None:
                ipc.process_one(apply_ipc_walk)
            with sup.lock:
                tilt_warning = sup.tilt_warning
            if tilt_warning != last_tilt_warning:
                print("WARNING: tilt > 60 degrees (no automatic damping)" if tilt_warning else
                      "Tilt warning cleared", flush=True)
                last_tilt_warning = tilt_warning
            if sup.phase == "policy" and time.monotonic() >= t_next:
                t_next = time.monotonic() + 0.02
                try:
                    cmd_now = walk_cmd if (a.scope == "full" and time.monotonic() < walk_until) else (0.0, 0.0, 0.0)
                    tgt = core.step(st["q"], st["dq"], st["gyro"], st["quat"], cmd=cmd_now)
                except (ValueError, FloatingPointError) as e:
                    sup.damp(f"policy error: {e}")
                    tgt = None
                if tgt is not None:
                    sup.policy_target(tgt)
                log.write(json.dumps({"t": time.monotonic(), "phase": sup.phase, "status": core.status,
                                      "age_ms": age * 1000, "q": st["q"].round(4).tolist(),
                                      "target": sup.target.round(4).tolist()}) + "\n")
            if sup.phase == "uncertain" and exit_requested.is_set():
                print(f"INTERLOCK: {sup.reason}; damping not confirmed", flush=True)
                break
            if sup.phase == "damp":
                print(f"Damping requested: {sup.reason}; delivery not confirmed", flush=True)
                break
            time.sleep(0.001)
    except KeyboardInterrupt:
        exit_requested.set()
        sup.damp("Ctrl+C")
    finally:
        stop_keys.set()
        key_thread.join(1.0)
        restore()
        if wt is not None:
            if sup.phase != "uncertain":
                sup.damp(sup.reason or "exit")
            time.sleep(2.0)  # keep publishing damping
            stop_writer.set()
            wt.join(1.0)
        if ipc is not None:
            ipc.close()
        reader.stop = True
        log.close()
        print(f"exit: phase={sup.phase} reason={sup.reason} log={log.name}", flush=True)
        print("Firmware controller not restored: use the remote / power-cycle as after the SDK example.")


if __name__ == "__main__":
    main()
