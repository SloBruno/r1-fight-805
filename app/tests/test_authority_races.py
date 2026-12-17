import sys
import threading
import types
import unittest

sys.modules.setdefault('onnxruntime', types.ModuleType('onnxruntime'))
import numpy as np
from r1fight.real_runner import Supervisor

class Core:
    default = np.zeros(24)

class AuthorityRaces(unittest.TestCase):
    def test_stop_wins_before_each_operation_reservation(self):
        for operation in ('release', 'publisher', 'publisher_init', 'write'):
            with self.subTest(operation=operation):
                sup = Supervisor(Core())
                ready, proceed = threading.Event(), threading.Event()
                calls = []
                def worker():
                    ready.set(); proceed.wait(2)
                    if sup.begin_operation(operation, False):
                        calls.append(operation)
                        sup.end_operation(operation)
                t = threading.Thread(target=worker); t.start()
                self.assertTrue(ready.wait(1)); sup.damp('operator q'); proceed.set(); t.join(1)
                self.assertFalse(t.is_alive()); self.assertEqual(calls, [])

    def test_stop_during_inflight_write_is_nonblocking_and_uncertain(self):
        sup = Supervisor(Core())
        started, finish = threading.Event(), threading.Event()
        def writer():
            self.assertTrue(sup.begin_operation('write', False))
            started.set(); finish.wait(2); sup.end_operation('write')
        t = threading.Thread(target=writer); t.start()
        self.assertTrue(started.wait(1)); sup.damp('operator q')
        self.assertEqual(sup.phase, 'uncertain')
        finish.set(); t.join(1)
        self.assertEqual(sup.phase, 'uncertain')
