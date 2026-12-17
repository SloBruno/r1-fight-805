"""Offline execution of main's actual writer and IPC loop. No DDS is loaded."""
import builtins
import multiprocessing as mp
import os
import queue
import socket
import sys
import tempfile
import time
import threading
import types
import unittest
from pathlib import Path

import numpy as np


def runner(path, out, blocked=None, scenario=None):
    sys.modules['onnxruntime']=types.ModuleType('onnxruntime')
    os.environ['R1_FIGHT_STATE_DIR'] = str(Path(path).parent / 'state')
    import r1fight.real_runner as r
    import r1fight.identity as identity
    class Core:
        def __init__(self, _):
            self.default = np.zeros(24); self.kp = np.ones(24)*10; self.kd = np.ones(24)
            self.lower = -np.ones(24); self.upper = np.ones(24); self.status = 'idle'
        def reset(self, state): pass
        def step(self, *args, **kwargs): return self.default
    class Reader:
        def __init__(self, channel): self.count=100; self.stop=False; self.snapshots=0; self.released=False; self.written=False; self.initialized=False; self.frozen_at=None
        def start(self): pass
        def snapshot_sample(self):
            state, age = self.snapshot()
            stamp = self.frozen_at if self.frozen_at is not None else time.monotonic()-age
            return state, time.monotonic()-stamp, self.count, stamp
        def snapshot(self):
            self.snapshots+=1
            if scenario and self.snapshots >= 3 and scenario.get('few'): self.count=49
            age=1.0 if scenario and self.snapshots >= 3 and scenario.get('stale') else 0.
            value = (0.1 if not self.released else (0.3 if self.written else 0.2)) if scenario and scenario.get('distinct') else 0.
            if scenario and scenario.get('invalid_first') and self.initialized: value=float('nan')
            return dict(q=np.full(24,value),dq=np.zeros(24),gyro=np.zeros(3),quat=np.array([1.,0.,0.,0.]),head=[value,value],mode_machine=1),age
    reader_instance = None
    original_reader = Reader
    def make_reader(channel):
        nonlocal reader_instance
        reader_instance = original_reader(channel)
        return reader_instance
    class Motor: pass
    class Cmd:
        def __init__(self): self.motor_cmd=[Motor() for _ in range(35)]
    class Pub:
        def __init__(self,*args): out.put('publisher') if scenario else None
        def Init(self):
            if scenario and scenario.get('freeze_during_init'):
                reader_instance.frozen_at=time.monotonic()
            if scenario and scenario.get('slow_init'): time.sleep(.08)
            reader_instance.initialized=True
        def Write(self,cmd):
            if blocked is not None:
                out.put('write-blocked')
                blocked.wait(30)
            if scenario and scenario.get('write') == 'raise': raise RuntimeError('write failed')
            if scenario and scenario.get('write') == 'false': return False
            if scenario and scenario.get('distinct'):
                out.put(('frame', [cmd.motor_cmd[i].q for i in r.SLOTS+r.HEAD_SLOTS]))
                reader_instance.written=True
            else:
                out.put([(cmd.motor_cmd[i].kp,cmd.motor_cmd[i].kd) for i in r.SLOTS+r.HEAD_SLOTS])
            return True
    class Switch:
        def SetTimeout(self, _): pass
        def Init(self): pass
        def __init__(self): self.checks=0
        def CheckMode(self):
            self.checks+=1
            if scenario and scenario.get('barrier') and self.checks == 1:
                scenario['barrier'].wait(timeout=5)
            if scenario and scenario.get('slow_check'):
                out.put('check-entered')
                time.sleep(.35)
            if scenario:
                return scenario['answers'][min(self.checks-1,len(scenario['answers'])-1)]
            return 0,{'name': ''}
        def ReleaseMode(self):
            out.put('release')
            reader_instance.released=True
            return scenario.get('release',(0,None)) if scenario else (0,None)
        def SelectMode(self,*args): out.put('SELECT_MODE_FORBIDDEN')
    class CRC:
        def Crc(self,cmd): return 0
    modules={
        'unitree_sdk2py.comm.motion_switcher.motion_switcher_client': {'MotionSwitcherClient':Switch},
        'unitree_sdk2py.idl.default': {'unitree_hg_msg_dds__LowCmd_':Cmd},
        'unitree_sdk2py.idl.unitree_hg.msg.dds_': {'LowCmd_':Cmd},
        'unitree_sdk2py.utils.crc': {'CRC':CRC},
    }
    for name, values in modules.items():
        parts=name.split('.')
        for i in range(1,len(parts)+1):
            n='.'.join(parts[:i]); sys.modules.setdefault(n,types.ModuleType(n))
        sys.modules[name].__dict__.update(values)
    r.MimicCore=Core; r.StateReader=make_reader; r.dds_init=lambda _: types.SimpleNamespace(ChannelPublisher=Pub)
    if scenario and scenario.get('gate_operation'):
        gate_ready = threading.Event()
        gate_stop = threading.Event()
        old_begin, old_damp = r.Supervisor.begin_operation, r.Supervisor.damp
        def gated_begin(self, name, damping=False):
            if name == scenario['gate_operation'] and not damping:
                if scenario.get('gate_after_reservation'):
                    admitted = old_begin(self, name, damping)
                    out.put('gate-' + name); gate_ready.set()
                    if not gate_stop.wait(3): raise RuntimeError('stop gate timed out')
                    return admitted
                out.put('gate-' + name); gate_ready.set()
                if not gate_stop.wait(3): raise RuntimeError('stop gate timed out')
            return old_begin(self, name, damping)
        def gated_damp(self, reason):
            old_damp(self, reason)
            if scenario.get('observe_stop') and reason == 'operator q':
                out.put(('stop-phase', self.phase, self.reason))
            gate_stop.set()
        r.Supervisor.begin_operation, r.Supervisor.damp = gated_begin, gated_damp
    if scenario and scenario.get('observe_stop') and not scenario.get('gate_operation'):
        prior_damp = r.Supervisor.damp
        def observed_damp(self, reason):
            prior_damp(self, reason)
            if reason == 'operator q': out.put(('stop-phase', self.phase, self.reason))
        r.Supervisor.damp = observed_damp
    original_ramp = r.Supervisor.start_ramp
    def record_ramp(self, q, now):
        out.put(('ramp', list(q)))
        return original_ramp(self, q, now)
    if scenario and scenario.get('distinct'): r.Supervisor.start_ramp = record_ramp
    identity.tree_digest=lambda *args,**kwargs: 'a'*64
    r.LOGDIR=Path(path).parent; r.RAMP_S=.02
    start=time.monotonic(); sent_r=False
    def get():
        nonlocal sent_r
        if scenario:
            if scenario.get('gate_operation'):
                if gate_ready.is_set(): return 'q'
            elif time.monotonic()-start > .15: return 'q'
            if scenario.get('no_r'): return None
        if not sent_r: sent_r=True; return 'r'
        if time.monotonic()-start>.12: return 'p'
        return None
    def forbidden(*args): raise AssertionError('managed lifecycle used terminal')
    r.keyreader=forbidden if scenario and scenario.get('managed') else lambda: (get,lambda:None)
    builtins.input=forbidden if scenario and scenario.get('managed') else lambda _:r.CONFIRM
    sys.argv=['real_runner','--live','--command-socket',path] + (['--ipc-managed'] if scenario and scenario.get('managed') else [])
    r.main()


def request(path,msg):
    import json
    with socket.socket(socket.AF_UNIX) as s:
        s.settimeout(1); s.connect(path); s.sendall(json.dumps(msg).encode()+b'\n')
        with s.makefile('rb') as f: return json.loads(f.readline())

class RunnerFakeSDK(unittest.TestCase):
    def test_managed_lifecycle_requires_confirmation_and_starts_without_terminal(self):
        with tempfile.TemporaryDirectory() as d:
            path=os.path.join(d,'s'); out=mp.Queue()
            proc=mp.Process(target=runner,args=(path,out,None,{'answers':[(0,{'name':''})], 'managed':True}))
            proc.start()
            try:
                deadline=time.monotonic()+4
                while not os.path.exists(path) and time.monotonic()<deadline: time.sleep(.01)
                status=request(path,{'type':'status'}); token=status['session']
                self.assertEqual(status['phase'],'idle')
                self.assertFalse(request(path,{'type':'prepare','session':'bad','id':'x','confirmed':True})['ok'])
                self.assertFalse(request(path,{'type':'prepare','session':token,'id':'y'})['ok'])
                with self.assertRaises(queue.Empty): out.get(timeout=.1)
                msg={'type':'prepare','session':token,'id':'prepare','confirmed':True}
                self.assertTrue(request(path,msg)['ok'])
                self.assertTrue(request(path,msg)['ok'])
                self.assertFalse(request(path,{**msg, 'confirmed':False})['ok'])
                deadline=time.monotonic()+4
                while time.monotonic()<deadline:
                    status=request(path,{'type':'status'})
                    if status['phase']=='hold': break
                    time.sleep(.01)
                self.assertEqual(status['phase'],'hold')
                self.assertTrue(request(path,{'type':'start','session':token,'id':'start','confirmed':True})['ok'])
                deadline=time.monotonic()+2
                while time.monotonic()<deadline:
                    status=request(path,{'type':'status'})
                    if status['phase']=='policy': break
                    time.sleep(.01)
                self.assertEqual(status['phase'],'policy')
                self.assertTrue(request(path,{'type':'exit','session':token,'id':'exit'})['ok'])
                events=[]; deadline=time.monotonic()+5
                while proc.is_alive() and time.monotonic()<deadline:
                    try: events.append(out.get(timeout=.05))
                    except queue.Empty: pass
                proc.join(1); self.assertEqual(proc.exitcode,0)
                self.assertIn('publisher', events)
                self.assertNotIn('SELECT_MODE_FORBIDDEN', events)
                self.assertTrue(any(isinstance(e,list) and all(kp == 0 for kp,kd in e) for e in events))
            finally:
                if proc.is_alive(): proc.terminate(); proc.join()
                out.close()

    def test_managed_exit_during_check_prevents_release(self):
        with tempfile.TemporaryDirectory() as d:
            path=os.path.join(d,'s'); out=mp.Queue()
            scenario={'answers':[(0,{'name':'active'}),(0,{'name':''})], 'managed':True, 'slow_check':True}
            proc=mp.Process(target=runner,args=(path,out,None,scenario)); proc.start()
            try:
                deadline=time.monotonic()+4
                while not os.path.exists(path) and time.monotonic()<deadline: time.sleep(.01)
                token=request(path,{'type':'status'})['session']
                self.assertTrue(request(path,{'type':'prepare','session':token,'id':'p','confirmed':True})['ok'])
                self.assertEqual(out.get(timeout=2),'check-entered')
                self.assertTrue(request(path,{'type':'exit','session':token,'id':'e'})['ok'])
                proc.join(4); self.assertEqual(proc.exitcode,0)
                with self.assertRaises(queue.Empty): out.get(timeout=.2)
            finally:
                if proc.is_alive(): proc.terminate(); proc.join()
                out.close()

    def test_hung_write_exits_uncertain_without_second_writer(self):
        with tempfile.TemporaryDirectory() as d:
            out, unblock = mp.Queue(), mp.Event()
            scenario = {'answers': [(0, {'name': ''})], 'observe_stop': True}
            proc = mp.Process(target=runner, args=(os.path.join(d, 's'), out, unblock, scenario))
            proc.start(); events = []; deadline = time.monotonic() + 7
            try:
                while proc.is_alive() and time.monotonic() < deadline:
                    try: events.append(out.get(timeout=.05))
                    except queue.Empty: pass
                proc.join(.2)
                self.assertFalse(proc.is_alive())
                self.assertEqual(proc.exitcode, 0)
                self.assertFalse(unblock.is_set())
                self.assertEqual(events.count('write-blocked'), 1)
                self.assertTrue(any(isinstance(e, tuple) and e[0] == 'stop-phase' and e[1] == 'uncertain' for e in events))
                self.assertFalse(any(isinstance(e, list) for e in events))
                self.assertTrue((Path(d)/'state'/'release-uncertain').exists())
            finally:
                if proc.is_alive(): proc.terminate(); proc.join()
                out.close()

    def test_q_after_reservation_can_precede_actual_sdk_call(self):
        for operation in ('release', 'publisher', 'write'):
            with self.subTest(operation=operation), tempfile.TemporaryDirectory() as d:
                out = mp.Queue()
                scenario = {'answers': [(0, {'name': 'active'}), (0, {'name': ''})],
                            'gate_operation': operation, 'gate_after_reservation': True,
                            'observe_stop': True}
                proc = mp.Process(target=runner, args=(os.path.join(d, 's'), out, None, scenario))
                proc.start(); events = []; deadline = time.monotonic() + 7
                try:
                    while proc.is_alive() and time.monotonic() < deadline:
                        try: events.append(out.get(timeout=.05))
                        except queue.Empty: pass
                    proc.join(1)
                    self.assertFalse(proc.is_alive())
                    while True:
                        try: events.append(out.get_nowait())
                        except queue.Empty: break
                    stop = next(i for i, e in enumerate(events) if isinstance(e, tuple) and e[0] == 'stop-phase')
                    self.assertEqual(events[stop][1], 'uncertain')
                    if operation == 'write':
                        call = next(i for i, e in enumerate(events) if isinstance(e, list))
                        self.assertTrue(any(kp != 0 for kp, kd in events[call]))
                    else:
                        call = events.index(operation)
                    self.assertLess(stop, call)
                    damping = [i for i, e in enumerate(events) if isinstance(e, list) and all(kp == 0 for kp, kd in e)]
                    if operation == 'write':
                        self.assertTrue(damping)
                        self.assertGreater(damping[0], call)
                    else:
                        self.assertFalse(damping)
                finally:
                    if proc.is_alive(): proc.terminate(); proc.join()
                    out.close()

    def test_q_during_blocked_write_marks_uncertain_without_waiting(self):
        with tempfile.TemporaryDirectory() as d:
            out, unblock = mp.Queue(), mp.Event()
            scenario = {'answers': [(0, {'name': ''})], 'observe_stop': True}
            proc = mp.Process(target=runner, args=(os.path.join(d, 's'), out, unblock, scenario))
            proc.start(); events = []; deadline = time.monotonic() + 3
            try:
                while time.monotonic() < deadline:
                    event = out.get(timeout=2); events.append(event)
                    if isinstance(event, tuple) and event[0] == 'stop-phase': break
                self.assertIn('write-blocked', events)
                stop = next(x for x in events if isinstance(x, tuple) and x[0] == 'stop-phase')
                self.assertEqual(stop[1], 'uncertain')
                self.assertIn('write', stop[2])
                self.assertFalse(unblock.is_set())
                self.assertTrue((Path(d)/'state'/'release-uncertain').exists())
            finally:
                unblock.set()
                deadline = time.monotonic() + 5
                while proc.is_alive() and time.monotonic() < deadline:
                    try: events.append(out.get(timeout=.05))
                    except queue.Empty: pass
                proc.join(.2)
                if proc.is_alive(): proc.terminate(); proc.join()
                out.close()
            self.assertEqual(proc.exitcode, 0)
            self.assertTrue(any(isinstance(e, list) and all(kp == 0 for kp, kd in e) for e in events))

    def test_stop_at_final_authority_boundaries(self):
        for operation in ('release', 'publisher', 'publisher_init', 'write'):
            with self.subTest(operation=operation), tempfile.TemporaryDirectory() as d:
                out = mp.Queue()
                scenario = {'answers': [(0, {'name': 'active'}), (0, {'name': ''})],
                            'gate_operation': operation}
                proc = mp.Process(target=runner, args=(os.path.join(d, 's'), out, None, scenario))
                proc.start(); events = []; deadline = time.monotonic() + 6
                while proc.is_alive() and time.monotonic() < deadline:
                    try: events.append(out.get(timeout=.05))
                    except queue.Empty: pass
                proc.join(1)
                if proc.is_alive(): proc.terminate(); proc.join(); self.fail('runner timed out')
                while True:
                    try: events.append(out.get_nowait())
                    except queue.Empty: break
                self.assertEqual(proc.exitcode, 0)
                self.assertIn('gate-' + operation, events)
                if operation == 'release': self.assertNotIn('release', events)
                if operation in ('release', 'publisher'): self.assertNotIn('publisher', events)
                frames = [x for x in events if isinstance(x, list)]
                if operation == 'publisher':
                    self.assertIn('release', events)
                    self.assertEqual(frames, [])  # released, but no publisher exists to damp
                self.assertTrue(all(all(kp == 0 for kp, kd in frame) for frame in frames))
                out.close()

    def test_first_frame_and_ramp_use_distinct_post_release_samples(self):
        for slow in (False, True):
            with self.subTest(slow=slow), tempfile.TemporaryDirectory() as d:
                out=mp.Queue()
                scenario={'answers':[(0,{'name':'active'}),(0,{'name':''})], 'distinct':True, 'slow_init':slow}
                proc=mp.Process(target=runner,args=(os.path.join(d,'s'),out,None,scenario)); proc.start()
                events=[]; deadline=time.monotonic()+5
                while proc.is_alive() and time.monotonic()<deadline:
                    try: events.append(out.get(timeout=.05))
                    except queue.Empty: pass
                proc.join(1)
                if proc.is_alive(): proc.terminate(); proc.join(); self.fail('runner timed out')
                while True:
                    try: events.append(out.get_nowait())
                    except queue.Empty: break
                self.assertEqual(proc.exitcode,0)
                frames=[x[1] for x in events if isinstance(x,tuple) and x[0]=='frame']
                ramps=[x[1] for x in events if isinstance(x,tuple) and x[0]=='ramp']
                self.assertTrue(frames); self.assertTrue(ramps)
                np.testing.assert_allclose(frames[0], [0.2]*26)
                np.testing.assert_allclose(ramps[0], [0.3]*24)
                out.close()

    def test_frozen_sample_during_slow_init_never_writes(self):
        with tempfile.TemporaryDirectory() as d:
            out=mp.Queue()
            scenario={'answers':[(0,{'name':'active'}),(0,{'name':''})], 'distinct':True,
                      'slow_init':True, 'freeze_during_init':True}
            proc=mp.Process(target=runner,args=(os.path.join(d,'s'),out,None,scenario)); proc.start()
            events=[]; deadline=time.monotonic()+5
            while proc.is_alive() and time.monotonic()<deadline:
                try: events.append(out.get(timeout=.05))
                except queue.Empty: pass
            proc.join(1)
            if proc.is_alive(): proc.terminate(); proc.join(); self.fail('runner timed out')
            while True:
                try: events.append(out.get_nowait())
                except queue.Empty: break
            self.assertEqual(proc.exitcode,0)
            self.assertIn('publisher',events)
            self.assertFalse(any(isinstance(x,tuple) and x[0] in ('frame','ramp') for x in events))
            self.assertTrue((Path(d)/'state'/'release-uncertain').exists())
            out.close()

    def test_nonfinite_first_snapshot_never_writes(self):
        with tempfile.TemporaryDirectory() as d:
            out=mp.Queue(); scenario={'answers':[(0,{'name':'active'}),(0,{'name':''})], 'distinct':True, 'invalid_first':True}
            proc=mp.Process(target=runner,args=(os.path.join(d,'s'),out,None,scenario)); proc.start()
            events=[]; deadline=time.monotonic()+5
            while proc.is_alive() and time.monotonic()<deadline:
                try: events.append(out.get(timeout=.05))
                except queue.Empty: pass
            proc.join(1)
            if proc.is_alive(): proc.terminate(); proc.join(); self.fail('runner timed out')
            while True:
                try: events.append(out.get_nowait())
                except queue.Empty: break
            self.assertEqual(proc.exitcode,0)
            self.assertIn('publisher',events)
            self.assertFalse(any(isinstance(x,tuple) and x[0] in ('frame','ramp') for x in events))
            out.close()

    def test_concurrent_fight_activation_one_release(self):
        # Hold the first runner inside fake CheckMode while the second starts.
        with tempfile.TemporaryDirectory() as d:
            out = mp.Queue()
            scenario = {'answers': [(0, {'name':'active'}), (0, {'name':''})], 'slow_check': True}
            first = mp.Process(target=runner, args=(os.path.join(d, 's0'), out, None, scenario))
            second = mp.Process(target=runner, args=(os.path.join(d, 's1'), out, None, scenario))
            first.start()
            try:
                self.assertEqual(out.get(timeout=5), 'check-entered')
                second.start(); second.join(5)
                self.assertEqual(second.exitcode, 1)
                first.join(8)
                self.assertEqual(first.exitcode, 0)
                events = []
                while True:
                    try: events.append(out.get_nowait())
                    except queue.Empty: break
                self.assertEqual(events.count('release'), 0)
                self.assertEqual(events.count('publisher'), 0)
                self.assertFalse((Path(d)/'state'/'release-uncertain').exists())
            finally:
                for p in (first, second):
                    if p.is_alive(): p.terminate(); p.join(1)
                out.close()

    def test_failed_release_and_writer_persist_restart_interlock(self):
        active=(0,{'name':'observed'}); empty=(0,{'name':''})
        for scenario in ({'answers':[active], 'release':(1,None)},
                         {'answers':[active,active]},
                         {'answers':[empty], 'write':'false'},
                         {'answers':[empty], 'write':'raise'}):
            with self.subTest(scenario=scenario), tempfile.TemporaryDirectory() as d:
                for attempt in range(2):
                    out=mp.Queue(); proc=mp.Process(target=runner,args=(os.path.join(d,'s'),out,None,scenario)); proc.start()
                    events=[]; deadline=time.monotonic()+7
                    while proc.is_alive() and time.monotonic()<deadline:
                        try: events.append(out.get(timeout=.05))
                        except queue.Empty: pass
                    proc.join(1)
                    if proc.is_alive(): proc.terminate(); proc.join(); self.fail('runner timed out')
                    self.assertEqual(proc.exitcode,0)
                    while True:
                        try: events.append(out.get_nowait())
                        except queue.Empty: break
                    self.assertTrue((Path(d)/'state'/'release-uncertain').exists())
                    if attempt:
                        self.assertNotIn('release',events)
                        self.assertNotIn('publisher',events)
                    out.close()

    def test_q_during_blocked_empty_check_prevents_publisher(self):
        with tempfile.TemporaryDirectory() as d:
            out=mp.Queue()
            scenario={'answers':[(0, {'name':''})], 'slow_check':True}
            proc=mp.Process(target=runner,args=(os.path.join(d,'s'),out,None,scenario)); proc.start()
            events=[]
            try:
                deadline=time.monotonic()+5
                while proc.is_alive() and time.monotonic()<deadline:
                    try: events.append(out.get(timeout=.05))
                    except queue.Empty: pass
                proc.join(1)
                self.assertEqual(proc.exitcode,0)
                while True:
                    try: events.append(out.get_nowait())
                    except queue.Empty: break
                self.assertIn('check-entered',events)
                self.assertNotIn('release',events)
                self.assertNotIn('publisher',events)
            finally:
                if proc.is_alive(): proc.terminate(); proc.join(1)
                out.close()

    def test_q_during_blocked_check_prevents_release_and_publisher(self):
        with tempfile.TemporaryDirectory() as d:
            out=mp.Queue()
            scenario={'answers':[(0, {'name':'active'}), (0, {'name':''})], 'slow_check':True}
            proc=mp.Process(target=runner,args=(os.path.join(d,'s'),out,None,scenario)); proc.start()
            events=[]
            try:
                deadline=time.monotonic()+5
                while proc.is_alive() and time.monotonic()<deadline:
                    try: events.append(out.get(timeout=.05))
                    except queue.Empty: pass
                proc.join(1)
                self.assertEqual(proc.exitcode,0)
                while True:
                    try: events.append(out.get_nowait())
                    except queue.Empty: break
                self.assertIn('check-entered',events)
                self.assertNotIn('release',events, 'release occurred after q was available')
                self.assertNotIn('publisher',events, 'publisher constructed after q was available')
            finally:
                if proc.is_alive(): proc.terminate(); proc.join(1)
                out.close()

    def test_real_activation_path(self):
        active=(0,{'name':'observed'}); empty=(0,{'name':''})
        cases=[({'answers':[active,empty]}, True, True),
               ({'answers':[active], 'no_r':True}, False, False),
               ({'answers':[(1,None)]}, False, False),
               ({'answers':[(0,{})]}, False, False),
               ({'answers':[active], 'stale':True}, False, False),
               ({'answers':[active], 'few':True}, False, False),
               ({'answers':[active], 'release':(1,None)}, True, False),
               ({'answers':[active,active]}, True, False),
               ({'answers':[empty]}, False, True)]
        for scenario, released, published in cases:
            with self.subTest(scenario=scenario), tempfile.TemporaryDirectory() as d:
                out=mp.Queue(); proc=mp.Process(target=runner,args=(os.path.join(d,'s'),out,None,scenario)); proc.start()
                events=[]; deadline=time.monotonic()+6
                while proc.is_alive() and time.monotonic()<deadline:
                    try: events.append(out.get(timeout=.05))
                    except queue.Empty: pass
                proc.join(1)
                if proc.is_alive(): proc.terminate(); proc.join(); self.fail('runner timed out')
                self.assertEqual(proc.exitcode,0)
                while True:
                    try: events.append(out.get_nowait())
                    except queue.Empty: break
                self.assertEqual('release' in events,released)
                self.assertEqual('publisher' in events,published)
                self.assertNotIn('SELECT_MODE_FORBIDDEN',events)
                if not published: self.assertFalse(any(isinstance(x,list) for x in events))
                out.close()

    def test_blocked_write_can_exit_without_damping_publication(self):
        # A daemon writer can be killed by process exit while blocked in Write.
        # Process death is not evidence that a damping frame was published.
        with tempfile.TemporaryDirectory() as d:
            path=os.path.join(d,'s'); out=mp.Queue(); blocked=mp.Event()
            proc=mp.Process(target=runner,args=(path,out,blocked)); proc.start()
            try:
                self.assertEqual(out.get(timeout=4), 'write-blocked')
                deadline=time.monotonic()+5; status=None
                while time.monotonic()<deadline:
                    try:
                        status=request(path,{'type':'status'})
                        if status.get('phase')=='uncertain': break
                    except (OSError,ValueError): pass
                    time.sleep(.01)
                self.assertEqual(status['phase'], 'uncertain')
                self.assertTrue(request(path,{'type':'exit','session':status['session'],'id':'blocked-exit'})['accepted_by_runner'])
                proc.join(6)
                self.assertEqual(proc.exitcode, 0)
                with self.assertRaises(queue.Empty): out.get(timeout=.2)
            finally:
                if proc.is_alive(): proc.terminate(); proc.join(2)
                out.close()

    def test_exit_writes_damping_and_exits(self):
        with tempfile.TemporaryDirectory() as d:
            path=os.path.join(d,'s'); out=mp.Queue(); proc=mp.Process(target=runner,args=(path,out)); proc.start()
            frames=[]
            try:
                deadline=time.monotonic()+4; status=None
                while time.monotonic()<deadline:
                    while True:
                        try: frames.append(out.get_nowait())
                        except queue.Empty: break
                    try:
                        status=request(path,{'type':'status'})
                        if status.get('phase')=='policy': break
                    except (OSError,ValueError): pass
                    time.sleep(.01)
                self.assertEqual(status['phase'],'policy')
                reply=request(path,{'type':'exit','session':status['session'],'id':'exit-1'})
                self.assertTrue(reply['accepted_by_runner'])
                deadline=time.monotonic()+4
                while proc.is_alive() and time.monotonic()<deadline:
                    try: frames.append(out.get(timeout=.02))
                    except queue.Empty: pass
                proc.join(1)
                while True:
                    try: frames.append(out.get_nowait())
                    except queue.Empty: break
                self.assertEqual(proc.exitcode,0)
                self.assertNotIn('SELECT_MODE_FORBIDDEN',frames)
                damping=[f for f in frames if isinstance(f,list) and all(kp==0 for kp,kd in f)]
                self.assertTrue(damping)
                self.assertTrue(all(kd==3.0 for kp,kd in damping[-1][:24]))
                self.assertEqual([kd for kp,kd in damping[-1][24:]],[2.0,0.1])
            finally:
                if proc.is_alive(): proc.terminate(); proc.join(1)
                out.close()

if __name__=='__main__': unittest.main()
