import importlib.util
import json
import os
from pathlib import Path
import subprocess
import tempfile
import threading
import time
import unittest

import numpy as np
from r1fight.command_ipc import CommandIPC
from r1fight.real_runner import Supervisor
from r1fight.identity import tree_digest

UI = Path(os.environ.get('R1_UI_WORKTREE', '/home/bruno/r1-ui-responsive-activation'))
PACK = Path('/home/bruno/r1_fight/pack')
ROOT = Path(__file__).resolve().parents[1]

class Core:
    def __init__(self):
        self.default = np.zeros(24)
        self.calls = []
    def press(self, action):
        self.calls.append(action)

class ContractTest(unittest.TestCase):
    def test_real_node_client_with_actual_runner(self):
        spec = importlib.util.spec_from_file_location('snapshot', UI / 'server/r1_luta_snapshot.py')
        snapshot = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(snapshot)
        with tempfile.TemporaryDirectory() as directory:
            base = Path(directory)
            pack = snapshot.copy_tree(str(PACK), base / 'pack', False)
            self.assertEqual(pack, snapshot.PACK)
            code = snapshot.copy_tree(str(ROOT / 'r1fight'), base / 'code', True)
            identity = {'pack_sha256': tree_digest(base / 'pack'), 'code_sha256': tree_digest(base / 'code', python_only=True)}
            self.assertEqual(identity, {'pack_sha256': pack, 'code_sha256': code})
            self.assertEqual(identity, {'pack_sha256': snapshot.PACK, 'code_sha256': snapshot.CODE})
            core = Core()
            supervisor = Supervisor(core, 'full')
            supervisor.phase = 'policy'
            endpoint = CommandIPC(str(base / 'sock'), supervisor, True, identity)
            endpoint.start()
            stop = threading.Event()
            def process():
                while not stop.is_set():
                    endpoint.process_one(lambda key: None)
                    time.sleep(.001)
            worker = threading.Thread(target=process)
            worker.start()
            script = '''
import assert from 'node:assert/strict';
import {connectRunner} from './server/r1_ipc_client.mjs';
const expected = JSON.parse(process.argv[2]);
const runner = connectRunner(process.argv[1], {expected, timeoutMs: 1000});
for (let i=0; i<10; i++) assert.deepEqual(await runner.status(), {phase:'policy', scope:'full', allow_floor:true, tilt_warning:false});
assert.deepEqual(await runner.command('action', 'straight'), {accepted_by_runner:true});
assert.deepEqual(await runner.command('action', 'floor_front'), {accepted_by_runner:true});
const bad = connectRunner(process.argv[1], {expected:{...expected, pack_sha256:'0'.repeat(64)}, timeoutMs:1000});
await assert.rejects(bad.status(), /identity mismatch/);
await assert.rejects(bad.command('action','straight'), /status required/);
runner.close(); bad.close();
'''
            try:
                result = subprocess.run(['node','--input-type=module','-e',script,endpoint.path,json.dumps({**identity, 'scope': 'full'})], cwd=UI, capture_output=True, text=True, timeout=20)
                self.assertEqual(result.returncode, 0, result.stderr)
                self.assertEqual(core.calls, ['R1+Up', 'L2+Down'])
            finally:
                stop.set()
                worker.join()
                endpoint.close()

    def test_tampered_approved_pack_rejected_by_snapshot(self):
        spec = importlib.util.spec_from_file_location('snapshot', UI / 'server/r1_luta_snapshot.py')
        snapshot = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(snapshot)
        with tempfile.TemporaryDirectory() as directory:
            base = Path(directory)
            root = base / 'source'
            root.mkdir()
            snapshot.copy_tree(str(ROOT / 'r1fight'), root / 'r1fight', True)
            snapshot.copy_tree(str(PACK), root / 'pack', False)
            target = next(p for p in (root / 'pack').rglob('*') if p.is_file())
            with target.open('ab') as f: f.write(b'tamper')
            runtime = base / 'private' / 'runtime'
            with self.assertRaisesRegex(ValueError, 'pack identity mismatch'):
                snapshot.prepare(str(root), str(runtime), tree_digest(root / 'r1fight', True), snapshot.PACK)

if __name__ == '__main__':
    unittest.main()
