"""Robot-free GUI adapter tests; no SDK modules imported."""
import tempfile
import time
import unittest
from pathlib import Path

from r1fight.desktop_gui import Controller, IPCClient, ACTIONS, KEYMAP


class FakeTransport:
    def __init__(self):
        self.messages = []
        self.phase = 'idle'
        self.fail = False
        self.token = 'test-session'
    def request(self, msg):
        self.messages.append(dict(msg))
        if self.fail:
            raise TimeoutError('fake blocked response')
        if msg['type'] == 'status':
            return dict(ok=True, phase=self.phase, scope='full', allow_floor=False,
                        session=self.token, identity={'fake': True}, tilt_warning=False)
        return dict(ok=True, accepted_by_runner=True, session=self.token)


class AdapterTests(unittest.TestCase):
    def setUp(self):
        self.transport = FakeTransport()
        self.c = Controller(self.transport)
        self.c.poll()
    def policy(self):
        self.transport.phase = 'policy'
        self.c.poll()
    def test_inventory_exactly_matches_runner(self):
        self.assertEqual(set(ACTIONS.values()), set(KEYMAP))
        self.assertEqual(len(ACTIONS), len(KEYMAP))
    def test_acceptance_does_not_mean_active(self):
        self.c.command('prepare', confirmed=True)
        self.assertEqual(self.c.phase, 'idle')
        self.assertEqual(self.c.pending, 'prepare')
        self.assertFalse(self.c.can('prepare'))
        self.transport.phase = 'ramp'; self.c.poll()
        self.assertEqual(self.c.pending, 'prepare')
        self.transport.phase = 'hold'; self.c.poll()
        self.assertIsNone(self.c.pending)
        self.c.command('start', confirmed=True)
        self.assertEqual(self.c.phase, 'hold')
        self.transport.phase = 'policy'; self.c.poll()
        self.assertIsNone(self.c.pending)
    def test_confirmation_and_phase_checks(self):
        with self.assertRaises(ValueError): self.c.command('prepare')
        with self.assertRaises(ValueError): self.c.command('start', confirmed=True)
        with self.assertRaises(ValueError): self.c.command('action', action='straight')
    def test_hold_release_focus_loss_and_space(self):
        self.policy()
        for action in ('forward','back','rotate_left','rotate_right','strafe_left','strafe_right'):
            self.c.hold(action); self.c.tick()
            self.assertEqual(self.transport.messages[-1]['action'], action)
            self.c.release(); self.c.tick()
            self.assertEqual(self.transport.messages[-1]['action'], 'stop')
        self.c.hold('forward'); self.c.focus_lost(); self.c.tick()
        self.assertIsNone(self.c.held)
        self.assertEqual(self.transport.messages[-1]['action'], 'stop')
        self.c.hold('forward'); self.c.space_stop(); self.c.tick()
        self.assertEqual(self.transport.messages[-1]['action'], 'stop')
    def test_floor_and_upper_gates(self):
        self.policy()
        with self.assertRaises(ValueError): self.c.command('action', action='floor_front')
        self.c.scope = 'upper'
        with self.assertRaises(ValueError): self.c.hold('forward')
        self.c.space_stop(); self.c.tick()
    def test_all_actions_and_unique_ids(self):
        self.policy(); self.c.allow_floor = True
        for action in ACTIONS:
            self.c.command('action', action=action)
        msgs=[m for m in self.transport.messages if m['type']=='action']
        self.assertEqual({m['action'] for m in msgs}, set(ACTIONS))
        self.assertEqual(len({m['id'] for m in msgs}), len(msgs))
    def test_failure_and_changed_session_latch_uncertainty(self):
        self.policy(); self.c.hold('forward'); self.transport.fail = True
        self.c.tick()
        self.assertTrue(self.c.uncertain); self.assertIsNone(self.c.held)
        self.transport.fail = False; self.c.poll()
        self.assertFalse(self.c.can('action'))
        self.assertTrue(self.c.can('exit'))
        self.c.command('exit')
        self.assertTrue(self.c.uncertain)
        self.assertTrue(self.c.exiting)
    def test_session_change_never_adopted(self):
        self.transport.token = 'other'; self.c.poll()
        self.assertTrue(self.c.uncertain)
        self.assertEqual(self.c.session, 'test-session')
    def test_uncertain_phase_and_lifecycle_deadline(self):
        self.transport.phase = 'uncertain'; self.c.poll()
        self.assertTrue(self.c.uncertain)
        self.assertFalse(self.c.can('prepare'))
        self.c = Controller(self.transport); self.transport.phase='idle'; self.c.poll()
        self.c.command('prepare', confirmed=True)
        self.c.pending_since -= 60; self.c.poll()
        self.assertTrue(self.c.uncertain)
    def test_prepare_tolerates_ipc_silence_until_deadline(self):
        self.c = Controller(self.transport); self.transport.phase='idle'; self.c.poll()
        self.c.command('prepare', confirmed=True)
        orig = self.transport.request
        def silent(message): raise TimeoutError('timed out')
        self.transport.request = silent
        self.c.poll()
        self.assertFalse(self.c.uncertain)
        self.assertFalse(self.c.can('start'))
        self.c.pending_since -= 60; self.c.poll()
        self.assertTrue(self.c.uncertain)
    def test_prepare_tolerates_runner_busy_replies_but_not_session_change(self):
        self.c = Controller(self.transport); self.transport.phase='idle'; self.c.poll()
        self.c.command('prepare', confirmed=True)
        orig = self.transport.request
        self.transport.request = lambda m: {'ok': False, 'error': 'expired'}
        self.c.poll(); self.assertFalse(self.c.uncertain)
        self.transport.request = lambda m: {'ok': False, 'error': 'invalid or busy'}
        self.c.poll(); self.assertFalse(self.c.uncertain)
        self.transport.request = orig; self.transport.token = 'other'
        self.c.poll(); self.assertTrue(self.c.uncertain)
    def test_busy_reply_without_prepare_still_fails_closed(self):
        self.transport.request = lambda m: {'ok': False, 'error': 'expired'}
        self.c.poll(); self.assertTrue(self.c.uncertain)
    def test_ipc_silence_without_prepare_still_fails_closed(self):
        self.transport.request = lambda m: (_ for _ in ()).throw(TimeoutError('timed out'))
        self.c.poll()
        self.assertTrue(self.c.uncertain)
    def test_exit_clears_walk_and_is_one_way(self):
        self.policy(); self.c.hold('forward'); self.c.command('exit'); self.c.tick()
        self.assertTrue(self.c.exiting)
        self.assertIsNone(self.c.held)
        self.assertFalse(self.c.can('action'))
        self.assertFalse(any(m.get('action') == 'forward' for m in self.transport.messages))


class FakeProcessTests(unittest.TestCase):
    def test_actual_authenticated_socket_and_process_lifecycle(self):
        from r1fight.desktop_gui import LocalSession
        with tempfile.TemporaryDirectory() as d:
            s = LocalSession(Path(d))
            try:
                s.start()
                deadline=time.monotonic()+4
                while not s.socket.exists() and time.monotonic()<deadline: time.sleep(.02)
                c=Controller(IPCClient(s.socket, s.process.pid)); c.poll()
                self.assertEqual(c.phase, 'idle')
                c.command('prepare', confirmed=True)
                deadline=time.monotonic()+4
                while c.phase!='hold' and time.monotonic()<deadline: c.poll(); time.sleep(.03)
                self.assertEqual(c.phase,'hold')
                c.command('start', confirmed=True)
                deadline=time.monotonic()+2
                while c.phase!='policy' and time.monotonic()<deadline: c.poll(); time.sleep(.03)
                self.assertEqual(c.phase,'policy')
                c.hold('forward'); c.tick(); c.release(); c.tick()
                c.command('exit'); s.process.wait(timeout=4)
                self.assertEqual(s.process.returncode,0)
                self.assertFalse(s.socket.exists())
                text=s.log_path.read_text()
                self.assertIn('walk: UP', text); self.assertIn("walk:  ", text)
                self.assertIn('FAKE ONLY',text)
            finally:
                if s.process and s.process.poll() is None:
                    s.process.terminate(); s.process.wait(timeout=2)
                s.close_log()
    def test_physical_launch_is_unconditionally_blocked(self):
        from r1fight.desktop_gui import LocalSession
        with tempfile.TemporaryDirectory() as d:
            s=LocalSession(Path(d))
            with self.assertRaisesRegex(RuntimeError,'physical'):
                s.start(physical=True)
            self.assertIsNone(s.process)


if __name__ == '__main__': unittest.main()
