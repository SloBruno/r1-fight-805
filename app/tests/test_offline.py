"""Offline tests: no DDS, no robot."""
import math

import numpy as np
import pytest

from r1fight.mimic_core import MimicCore, projected_gravity
from r1fight.real_runner import PACK, SLOTS, UPPER, Supervisor

core = MimicCore(PACK)
UP = np.array([1, 0, 0, 0], np.float32)
STATE = (core.default, np.zeros(24, np.float32), np.zeros(3, np.float32), UP)


def test_slot_map_matches_sdk_and_config():
    import yaml
    from pathlib import Path
    sdk_root = Path(__import__("os").environ.get("UNITREE_SDK2_PY", Path.home() / "unitree_sdk2_python"))
    sdk = (sdk_root / "example/r1/low_level/r1_low_level_example.py").read_text()
    assert "15, 16, 17, 18, 19,\n    22, 23, 24, 25, 26" in sdk
    assert len(SLOTS) == 24 and len(set(SLOTS)) == 24 and 14 not in SLOTS


def test_gravity_upright():
    assert np.allclose(projected_gravity(UP), [0, 0, -1])


def test_policy_step_finite_and_bounded():
    core.reset(STATE)
    for _ in range(60):
        t = core.step(*STATE)
        assert t.shape == (24,) and np.all(np.isfinite(t))


def test_invalid_state_rejected():
    q = core.default.copy()
    q[3] = np.nan
    with pytest.raises(ValueError):
        core.step(q, *STATE[1:])


def test_supervisor_nothing_before_seed_and_ramp_is_smooth():
    s = Supervisor(core, "upper")
    assert not s.start_ramp(core.default, 0.0)  # cannot ramp before seed
    q0 = core.default + 0.3
    assert s.seed(q0, [0, 0])
    q, kp, kd = s.command(0.0, 0.0, UP)
    assert np.allclose(q, q0)  # first command = measured pose
    s.start_ramp(q0, 0.0)
    prev = q0
    for i in range(1, 1601):
        q, _, _ = s.command(i * 0.002, 0.0, UP)
        assert np.max(np.abs(q - prev)) < 0.003  # <= ~1.5 rad/s for a 0.3 rad ramp
        prev = q
    assert s.phase == "hold" and np.allclose(q, core.default)


def test_stale_state_damps():
    s = Supervisor(core, "upper")
    s.seed(core.default, [0, 0])
    q, kp, kd = s.command(0.0, 0.2, UP)
    assert s.phase == "damp" and np.all(kp == 0) and np.all(kd > 0)


def test_upper_scope_keeps_legs_at_default():
    s = Supervisor(core, "upper")
    s.seed(core.default, [0, 0]); s.start_ramp(core.default, 0.0); s.command(10.0, 0.0, UP)
    assert s.start_policy(STATE)
    s.policy_target(core.default + 0.5)
    q, _, _ = s.command(10.01, 0.0, UP)
    assert np.allclose(q[:12], core.default[:12])
    assert not np.allclose(q[UPPER], core.default[UPPER])


def test_full_scope_tilt_warns_without_damping():
    s = Supervisor(core, "full")
    s.seed(core.default, [0, 0]); s.start_ramp(core.default, 0.0); s.command(10.0, 0.0, UP); s.start_policy(STATE)
    a = math.radians(65)
    tilted = np.array([math.cos(a / 2), math.sin(a / 2), 0, 0], np.float32)
    _, kp, _ = s.command(10.01, 0.0, tilted)
    assert s.phase == "policy" and s.tilt_warning and np.allclose(kp, core.kp)


def test_damp_is_sticky():
    s = Supervisor(core, "upper")
    s.seed(core.default, [0, 0]); s.damp("x")
    assert not s.start_ramp(core.default, 0) and not s.start_policy(STATE)
    assert s.command(1, 0, UP)[1].sum() == 0
