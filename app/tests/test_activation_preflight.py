import sys, types, unittest, time
sys.modules.setdefault('onnxruntime', types.ModuleType('onnxruntime'))
import numpy as np
from r1fight.real_runner import activation_preflight

class Reader:
    count = 50
    age = .001
    def snapshot_sample(self):
        state, age = self.snapshot()
        return state, age, self.count, time.monotonic() - age
    def snapshot(self):
        return dict(q=np.zeros(24), dq=np.zeros(24), gyro=np.zeros(3), quat=np.array([1.,0,0,0]), head=[0.,0.]), self.age
class Switch:
    def __init__(self, answers, release=(0,None), on_release=None):
        self.answers=iter(answers); self.release=release; self.calls=0; self.on_release=on_release
    def CheckMode(self):
        answer=next(self.answers)
        if isinstance(answer, Exception): raise answer
        return answer
    def ReleaseMode(self):
        self.calls+=1
        if self.on_release: self.on_release()
        return self.release
class Tests(unittest.TestCase):
    def test_rejections(self):
        for answer in [(1,None), (0,None), (0,{}), (0,{'name':None}), RuntimeError('rpc'), (False,{'name':''})]:
            with self.subTest(answer=answer):
                switch=Switch([answer])
                with self.assertRaises(Exception): activation_preflight(Reader(),switch)
                self.assertEqual(switch.calls,0)
        for count,age in [(49,0), (50,.051), (50,float('nan')), (50,-1)]:
            reader=Reader(); reader.count=count; reader.age=age; switch=Switch([(0,{'name':'active'})])
            with self.assertRaises(ValueError): activation_preflight(reader,switch)
            self.assertEqual(switch.calls,0)
    def test_release_and_recheck(self):
        active=(0,{'name':'observed-service'}); empty=(0,{'name':''})
        switch=Switch([active,empty]); self.assertEqual(len(activation_preflight(Reader(),switch)['q']),24); self.assertEqual(switch.calls,1)
        for release, after in [((1,None),empty), (None,empty), ((False,None),empty), ((0,None),active), ((0,None),(1,None)), ((0,None),(0,{}))]:
            with self.subTest(release=release,after=after):
                switch=Switch([active,after], release)
                with self.assertRaises(Exception): activation_preflight(Reader(),switch)
        reader=Reader(); switch=Switch([active,empty],on_release=lambda:setattr(reader,'age',1))
        with self.assertRaises(ValueError): activation_preflight(reader,switch)
    def test_already_released(self):
        switch=Switch([(0,{'name':''})]); activation_preflight(Reader(),switch); self.assertEqual(switch.calls,0)

class FreshnessTests(unittest.TestCase):
    def test_stalled_sample_rejected_even_when_recent(self):
        class Frozen(Reader):
            def __init__(self): self.t = time.monotonic()
            def snapshot_sample(self):
                s, _ = self.snapshot()
                return s, time.monotonic()-self.t, self.count, self.t
        switch = Switch([(0, {'name':'active'}), (0, {'name':''})])
        with self.assertRaisesRegex(ValueError, 'post-release'):
            activation_preflight(Frozen(), switch)
        self.assertEqual(switch.calls, 1)

    def test_post_release_nonfinite_rejected(self):
        class Bad(Reader):
            def snapshot(self):
                s, age = super().snapshot()
                s['q'][0] = float('nan') if switch.calls else 0
                return s, age
        switch = Switch([(0, {'name':'active'}), (0, {'name':''})])
        with self.assertRaisesRegex(ValueError, 'non-finite'):
            activation_preflight(Bad(), switch)

class AtomicSnapshotTests(unittest.TestCase):
    def test_snapshot_keeps_message_timestamp_and_count_together(self):
        import threading
        from r1fight.real_runner import StateReader
        reader = StateReader.__new__(StateReader)
        reader.state_lock = threading.Lock()
        entered, proceed = threading.Event(), threading.Event()
        class Motors:
            def __getitem__(self, index):
                entered.set(); proceed.wait(1)
                return types.SimpleNamespace(q=1., dq=0., temperature=[20])
        def message(motors):
            return types.SimpleNamespace(motor_state=motors, mode_machine=1,
                imu_state=types.SimpleNamespace(gyroscope=[0,0,0], quaternion=[1,0,0,0]))
        reader.msg, reader.t, reader.count = message(Motors()), time.monotonic(), 49
        results = []
        thread = threading.Thread(target=lambda: results.append(reader.snapshot_sample()))
        thread.start(); self.assertTrue(entered.wait(1))
        with reader.state_lock:
            reader.msg = message([types.SimpleNamespace(q=2., dq=0., temperature=[20])]*35)
            reader.t = time.monotonic(); reader.count = 50
        proceed.set(); thread.join(1)
        self.assertFalse(thread.is_alive())
        state, _, count, _ = results[0]
        self.assertEqual(count, 49)
        self.assertEqual(state['q'][0], 1.)
