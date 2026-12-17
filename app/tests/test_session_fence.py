import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

from r1fight.session_fence import SessionFence


class FenceTests(unittest.TestCase):
    def test_crash_lock_and_recovery_generation(self):
        with tempfile.TemporaryDirectory() as d:
            env = dict(os.environ, R1_FIGHT_STATE_DIR=d, PYTHONUNBUFFERED='1')
            script = ('from r1fight.session_fence import SessionFence; import time; '
                      'f=SessionFence(); f.__enter__(); print(f.begin_incident(),flush=True); time.sleep(60)')
            proc = subprocess.Popen([sys.executable, '-c', script], env=env, stdout=subprocess.PIPE, text=True)
            try:
                token = proc.stdout.readline().strip()
                self.assertEqual(len(token), 64)
                for args in ([], ['--operator-ack', '--incident-token', token]):
                    result = subprocess.run([sys.executable, '-m', 'r1fight.session_fence', *args], env=env, capture_output=True)
                    self.assertNotEqual(result.returncode, 0)
                self.assertTrue(Path(d, 'release-uncertain').exists())
            finally:
                proc.kill(); proc.wait(); proc.stdout.close()
            with SessionFence(d) as fence:
                with self.assertRaises(ValueError): fence.recover(token, False)
                with self.assertRaises(ValueError): fence.recover('wrong', True)
                with self.assertRaises(FileExistsError): fence.begin_incident()
                fence.recover(token, True)
                new_token = fence.begin_incident()
                self.assertNotEqual(token, new_token)
                with self.assertRaises(ValueError): fence.recover(token, True)
                self.assertEqual(json.loads(fence.marker.read_text())['incident_token'], new_token)
                fence.recover(new_token, True)

    def test_legacy_requires_separate_ack_and_unknown_is_not_legacy(self):
        with tempfile.TemporaryDirectory() as d, SessionFence(d) as f:
            f.marker.write_text('Release/output attempted; operator recovery required.\n')
            with self.assertRaises(ValueError): f.recover(None, True)
            f.recover(None, True, True)
            f.marker.write_text('{broken')
            with self.assertRaises(ValueError): f.recover(None, True, True)
            self.assertTrue(f.marker.exists())

    def test_cli_no_dds_and_exact_token(self):
        with tempfile.TemporaryDirectory() as d:
            with SessionFence(d) as f: token = f.begin_incident()
            env = dict(os.environ, R1_FIGHT_STATE_DIR=d)
            result = subprocess.run([sys.executable, '-m', 'r1fight.session_fence', '--operator-ack', '--incident-token', token], env=env, capture_output=True, text=True)
            self.assertEqual(result.returncode, 0, result.stderr)
            self.assertFalse(Path(d, 'release-uncertain').exists())

    def test_inspect_cli_states_and_flag_rejection(self):
        with tempfile.TemporaryDirectory() as d:
            env = dict(os.environ, R1_FIGHT_STATE_DIR=d)
            run = lambda *a: subprocess.run([sys.executable, '-m', 'r1fight.session_fence', *a], env=env, capture_output=True, text=True)
            res = run('--inspect')
            self.assertEqual(res.returncode, 0, res.stderr)
            self.assertEqual(json.loads(res.stdout), {'status': 'clear'})
            self.assertNotEqual(run('--inspect', '--operator-ack').returncode, 0)
            with SessionFence(d) as f:
                busy = run('--inspect')
                self.assertEqual(busy.returncode, 0, busy.stderr)
                self.assertEqual(json.loads(busy.stdout), {'status': 'busy'})
                token = f.begin_incident()
            inc = run('--inspect')
            self.assertEqual(inc.returncode, 0, inc.stderr)
            self.assertEqual(json.loads(inc.stdout), {'status': 'incident', 'incident_token': token})
            Path(d, 'release-uncertain').write_text('Release/output attempted; operator recovery required.\n')
            self.assertEqual(json.loads(run('--inspect').stdout), {'status': 'legacy'})
            Path(d, 'release-uncertain').write_text('{bad')
            self.assertEqual(json.loads(run('--inspect').stdout), {'status': 'malformed'})
            self.assertTrue(Path(d, 'release-uncertain').exists())

if __name__ == '__main__': unittest.main()
