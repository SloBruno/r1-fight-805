import os
import json
import socket
import threading
import tempfile
import time
import unittest
import uuid

import numpy as np
from r1fight.command_ipc import CommandIPC, Request
from r1fight.real_runner import Supervisor

class Core:
    def __init__(self):
        self.default = np.zeros(24)
        self.calls = []
    def press(self, action):
        self.calls.append(action)

class CommandTests(unittest.TestCase):
    def setUp(self):
        self.core = Core()
        self.sup = Supervisor(self.core, 'full')
        self.ipc = CommandIPC('/unused', self.sup, False)
        self.walks = []
    def request(self, kind, action=None, session=None, expired=False):
        message = {'type': kind, 'session': self.ipc.token if session is None else session, 'id': uuid.uuid4().hex}
        if action is not None:
            message['action'] = action
        req = Request(message)
        if expired:
            req.deadline = time.monotonic() - 1
        self.ipc.requests.put_nowait(req)
        self.ipc.process_one(self.walks.append)
        return req.result
    def test_phase_race_and_expiry(self):
        self.sup.phase = 'policy'
        stale = self.request('status')
        self.assertEqual(stale['phase'], 'policy')
        self.sup.damp('stale')
        self.assertFalse(self.request('action', 'straight')['ok'])
        self.assertEqual(self.core.calls, [])
        self.sup.phase = 'policy'
        self.assertFalse(self.request('action', 'straight', expired=True)['ok'])
        self.assertFalse(self.request('action', 'straight', session='old')['ok'])
        self.assertTrue(self.request('action', 'straight')['accepted_by_runner'])
        self.assertEqual(self.core.calls, ['R1+Up'])

    def test_confirmed_exit_damps_and_blocks_later_actions(self):
        self.sup.phase = 'policy'
        self.assertFalse(self.request('exit', session='old')['ok'])
        self.assertEqual(self.sup.phase, 'policy')
        result = self.request('exit')
        self.assertTrue(result['accepted_by_runner'])
        self.assertEqual(self.sup.phase, 'damp')
        self.assertFalse(self.request('action', 'straight')['ok'])
        self.assertEqual(self.core.calls, [])
    def test_uncertain_survives_exit_and_watchdog(self):
        self.sup.uncertain('unknown output')
        result = self.request('exit')
        self.assertTrue(result['accepted_by_runner'])
        self.assertTrue(self.sup.exit_requested.is_set())
        self.assertEqual(self.sup.phase, 'uncertain')
        self.assertEqual(self.sup.reason, 'unknown output')
        self.assertFalse(self.request('action', 'straight')['ok'])
        self.sup.damp('terminal q')
        self.assertEqual(self.sup.phase, 'uncertain')
        self.assertIsNone(self.sup.command(time.monotonic(), 999, None))
        self.assertEqual(self.sup.phase, 'uncertain')
        self.assertEqual(self.core.calls, [])

    def test_exit_not_blocked_by_full_idempotency_cache(self):
        self.sup.phase = 'policy'
        self.ipc.cache_limit = 0
        self.assertTrue(self.request('exit')['accepted_by_runner'])
        self.assertEqual(self.sup.phase, 'damp')
    def test_floor_lifecycle_and_walk(self):
        self.assertIs(self.request('status')['allow_floor'], False)
        self.ipc.allow_floor = True
        self.assertIs(self.request('status')['allow_floor'], True)
        self.ipc.allow_floor = False
        self.sup.phase = 'policy'
        for action in ('floor_front', 'floor_back', 'get_up', 'r', 'p', 'q'):
            self.assertFalse(self.request('action', action)['ok'])
        self.ipc.allow_floor = True
        self.assertTrue(self.request('action', 'floor_front')['ok'])
        self.assertTrue(self.request('walk', 'forward')['ok'])
        self.assertEqual(self.walks, ['UP'])
        self.sup.scope = 'upper'
        self.assertFalse(self.request('walk', 'forward')['ok'])
    def test_real_socket_to_actual_supervisor(self):
        with tempfile.TemporaryDirectory() as directory:
            endpoint = CommandIPC(os.path.join(directory, 'sock'), self.sup, False)
            endpoint.start()
            self.sup.phase = 'policy'
            stopped = threading.Event()
            def loop():
                while not stopped.is_set():
                    endpoint.process_one(self.walks.append)
                    time.sleep(.001)
            worker = threading.Thread(target=loop)
            worker.start()
            try:
                client = socket.socket(socket.AF_UNIX)
                client.settimeout(1)
                client.connect(endpoint.path)
                f = client.makefile('rwb', buffering=0)
                def send(message):
                    f.write(json.dumps(message).encode() + b'\n')
                    return json.loads(f.readline())
                status = send({'type':'status'})
                self.assertEqual(status['phase'], 'policy')
                self.sup.damp('watchdog')
                rejected = send({'type':'action','action':'straight','session':status['session'], 'id':uuid.uuid4().hex})
                self.assertFalse(rejected['ok'])
                self.assertEqual(self.core.calls, [])
                f.close()
                client.close()
            finally:
                stopped.set()
                worker.join()
                endpoint.close()

    def test_socket_idempotency_and_disconnect(self):
        with tempfile.TemporaryDirectory() as directory:
            endpoint = CommandIPC(os.path.join(directory, 'sock'), self.sup, False)
            endpoint.start()
            self.sup.phase = 'policy'
            stopped = threading.Event()
            def loop():
                while not stopped.is_set():
                    endpoint.process_one(self.walks.append)
                    time.sleep(.001)
            worker = threading.Thread(target=loop)
            worker.start()
            def send(msg, drop=False):
                with socket.socket(socket.AF_UNIX) as c:
                    c.settimeout(2)
                    c.connect(endpoint.path)
                    c.sendall(json.dumps(msg).encode()+b'\n')
                    if drop:
                        # Wait for side effect, then abandon the unread reply.
                        deadline = time.monotonic()+1
                        while len(self.core.calls) < 2 and time.monotonic() < deadline:
                            time.sleep(.001)
                        return
                    with c.makefile('rb') as f:
                        return json.loads(f.readline())
            try:
                msg = {'type':'action','action':'straight','session':endpoint.token,'id':'same-id'}
                first = send(msg)
                self.assertTrue(first['ok'])
                self.assertEqual(send(msg), first)
                self.assertFalse(send({**msg, 'action':'hook_left'})['ok'])
                self.assertFalse(send({**msg, 'id':''})['ok'])
                self.assertEqual(len(self.core.calls), 1)
                concurrent = {**msg, 'id':'concurrent'}
                results = []
                threads = [threading.Thread(target=lambda: results.append(send(concurrent))) for _ in range(2)]
                for t in threads: t.start()
                for t in threads: t.join()
                self.assertEqual(len(results), 2)
                self.assertEqual(results[0], results[1])
                self.assertTrue(results[0]['ok'])
                self.assertEqual(len(self.core.calls), 2)
                lost = {**msg, 'id':'lost'}
                with socket.socket(socket.AF_UNIX) as c:
                    c.settimeout(2)
                    c.connect(endpoint.path)
                    c.sendall(json.dumps(lost).encode()+b'\n')
                    deadline = time.monotonic()+1
                    while len(self.core.calls) < 3 and time.monotonic() < deadline:
                        time.sleep(.001)
                    self.assertEqual(len(self.core.calls), 3)
                self.assertTrue(send(lost)['ok'])
                self.assertEqual(len(self.core.calls), 3)
                endpoint.cache_limit = 3
                self.assertFalse(send({**msg, 'id':'overflow'})['ok'])
                self.assertEqual(send(msg), first)
            finally:
                stopped.set()
                worker.join()
                endpoint.close()

    def test_socket_permissions_and_cleanup(self):
        with tempfile.TemporaryDirectory() as directory:
            path = os.path.join(directory, 'sock')
            endpoint = CommandIPC(path, self.sup, False)
            endpoint.start()
            self.assertEqual(os.stat(path).st_mode & 0o777, 0o600)
            endpoint.close()
            self.assertFalse(os.path.exists(path))

if __name__ == '__main__':
    unittest.main()
