"""Transport-free watchdog and floor action regression tests."""
import math
import unittest
import uuid

import numpy as np
from r1fight.real_runner import Supervisor
from r1fight.command_ipc import CommandIPC, Request


class Core:
    def __init__(self):
        self.default = np.zeros(24)
        self.kp = np.full(24, 10.)
        self.kd = np.ones(24)
        self.lower = -np.ones(24)
        self.upper = np.ones(24)
        self.calls = []

    def press(self, action):
        self.calls.append(action)

    def reset(self, state):
        pass


def tilted(degrees):
    a = math.radians(degrees) / 2
    return np.array([math.cos(a), math.sin(a), 0., 0.])


class TiltPolicyTests(unittest.TestCase):
    def setUp(self):
        self.core = Core()
        self.sup = Supervisor(self.core, 'full')
        self.sup.phase = 'policy'
        self.ipc = CommandIPC('/unused', self.sup, False)

    def request(self, kind, action=None):
        msg = {'type': kind, 'session': self.ipc.token, 'id': uuid.uuid4().hex}
        if action is not None:
            msg['action'] = action
        req = Request(msg)
        self.ipc.requests.put_nowait(req)
        self.ipc.process_one(lambda _: None)
        return req.result

    def test_tilt_warns_without_damping_and_clears(self):
        for angle in (65, 90, 180):
            q, kp, kd = self.sup.command(1, 0, tilted(angle))
            self.assertEqual(self.sup.phase, 'policy')
            np.testing.assert_array_equal(kp, self.core.kp)
            self.assertTrue(self.request('status')['tilt_warning'])
        self.sup.command(2, 0, tilted(0))
        self.assertFalse(self.request('status')['tilt_warning'])

    def test_floor_actions_blocked_or_accepted_even_when_tilted(self):
        for action in ('floor_front', 'floor_back', 'get_up'):
            self.assertFalse(self.request('action', action)['ok'])
        self.assertEqual(self.core.calls, [])
        self.ipc.allow_floor = True
        for action in ('floor_front', 'floor_back', 'get_up'):
            self.assertTrue(self.request('action', action)['accepted_by_runner'])
            _, kp, _ = self.sup.command(1, 0, tilted(90))
            self.assertEqual(self.sup.phase, 'policy')
            np.testing.assert_array_equal(kp, self.core.kp)
        self.assertEqual(len(self.core.calls), 3)

    def test_stale_and_nonfinite_still_damp(self):
        for age, quat in ((.2, tilted(90)), (0, np.array([float('nan'), 0, 0, 0])), (0, None)):
            self.sup.phase = 'policy'
            _, kp, kd = self.sup.command(1, age, quat)
            self.assertEqual(self.sup.phase, 'damp')
            self.assertTrue(np.all(kp == 0))
            self.assertTrue(np.all(kd == 3))
        self.sup.phase = 'policy'
        self.sup.policy_target(np.full(24, float('nan')))
        self.assertEqual(self.sup.phase, 'damp')

    def test_explicit_exit_still_damps(self):
        self.sup.command(1, 0, tilted(90))
        self.assertTrue(self.request('exit')['accepted_by_runner'])
        _, kp, kd = self.sup.command(2, 0, tilted(90))
        self.assertEqual(self.sup.phase, 'damp')
        self.assertTrue(np.all(kp == 0))
        self.assertTrue(np.all(kd == 3))


if __name__ == '__main__':
    unittest.main()
