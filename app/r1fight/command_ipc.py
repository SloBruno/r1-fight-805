"""Optional local command endpoint with authenticated operator exit.

A reply confirms only processing by the runner, not DDS delivery or motion.
"""
import json
import os
import queue
import re
import select
import secrets
import socket
import stat
import struct
import threading
import time

ACTIONS = dict(straight='1', hook_left='2', hook_right='3', hook_low='4', punch_combo='5', attack_combo='6', front_kick='7', side_kick_left='8', side_kick_right='9', knee='0', turn='t', dodge_left='j', dodge_right='l', dodge_back='k', block='x', boxing_stance='b', taunt_ready='y', taunt='g', floor_front='z', floor_back='c', get_up='u', stop_move='s')
WALK = dict(forward='UP', back='DOWN', rotate_left='LEFT', rotate_right='RIGHT', strafe_left=',', strafe_right='.', stop=' ')
TTL = .2
# Refuse new commands at capacity rather than allowing an evicted ID to execute again.
CACHE_LIMIT = 4096
ID_PATTERN = re.compile(r"[A-Za-z0-9_-]{1,64}\Z")

class Request:
    def __init__(self, message, conn=None):
        self.message = message
        self.conn = conn
        self.deadline = time.monotonic() + TTL
        self.lock = threading.Lock()
        self.done = threading.Event()
        self.cancelled = False
        self.result = None

class CommandIPC:
    def __init__(self, path, supervisor, allow_floor, identity=None, lifecycle_queue=None):
        self.path, self.supervisor, self.allow_floor = path, supervisor, allow_floor
        self.lifecycle_queue = lifecycle_queue
        self.identity = dict(identity) if identity is not None else None
        self.token = secrets.token_urlsafe(24)
        self.requests = queue.Queue(maxsize=1)
        self.stop = threading.Event()
        self.listener = None
        self.thread = None
        self.cache_limit = CACHE_LIMIT
        self.results = {}  # lifetime of the token; guarded by supervisor.lock

    def start(self):
        parent = os.path.dirname(os.path.abspath(self.path))
        st = os.stat(parent)
        if st.st_uid != os.getuid() or stat.S_IMODE(st.st_mode) & 0o077:
            raise ValueError('socket directory must be private and owned by current user')
        sock = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
        try:
            sock.bind(self.path)  # do not remove or replace an existing endpoint
            os.chmod(self.path, 0o600)
            sock.listen(1)
            sock.settimeout(.1)
        except BaseException:
            sock.close()
            raise
        self.listener = sock
        self.thread = threading.Thread(target=self._serve, daemon=True)
        self.thread.start()

    def _serve(self):
        while not self.stop.is_set():
            try:
                conn, _ = self.listener.accept()
            except socket.timeout:
                continue
            except OSError:
                break
            with conn:
                try:
                    _, uid, _ = struct.unpack('3i', conn.getsockopt(socket.SOL_SOCKET, socket.SO_PEERCRED, 12))
                    if uid != os.getuid():
                        continue
                    conn.settimeout(.1)
                    buf = b''
                    last = time.monotonic()
                    while not self.stop.is_set() and time.monotonic() - last < 1.0:
                        try:
                            data = conn.recv(4096)
                        except socket.timeout:
                            continue
                        if not data:
                            break
                        last = time.monotonic()
                        buf += data
                        if len(buf) > 8192:
                            break
                        while b'\n' in buf:
                            line, buf = buf.split(b'\n', 1)
                            try:
                                msg = json.loads(line)
                                if not isinstance(msg, dict):
                                    raise ValueError()
                                req = Request(msg, conn)
                                if msg.get("type") == "exit":
                                    self.process_one(lambda _: None, req)
                                else:
                                    self.requests.put_nowait(req)
                                if not req.done.wait(TTL):
                                    with req.lock:
                                        req.cancelled = True
                                    reply = {'ok': False, 'error': 'expired'}
                                else:
                                    reply = req.result
                            except (ValueError, queue.Full):
                                reply = {'ok': False, 'error': 'invalid or busy'}
                            conn.sendall((json.dumps(reply) + '\n').encode())
                except (OSError, UnicodeError):
                    pass

    def process_one(self, apply_walk, req=None):
        """Call from the runner loop; phase check and action share supervisor lock."""
        if req is None:
            try:
                req = self.requests.get_nowait()
            except queue.Empty:
                return
        with req.lock:
            if req.cancelled or time.monotonic() >= req.deadline:
                req.result = {'ok': False, 'error': 'expired'}
            else:
                msg = req.message
                with self.supervisor.lock:
                    phase = self.supervisor.phase
                    disconnected = False
                    if req.conn is not None:
                        try:
                            if select.select([req.conn], [], [], 0)[0]:
                                disconnected = not req.conn.recv(1, socket.MSG_PEEK | socket.MSG_DONTWAIT)
                        except (OSError, ValueError):
                            disconnected = True
                    if disconnected or time.monotonic() >= req.deadline:
                        req.result = {'ok': False, 'error': 'expired or disconnected'}
                    elif msg.get('type') == 'status':
                        req.result = {'ok': True, 'phase': phase, 'scope': self.supervisor.scope, 'allow_floor': self.allow_floor, 'session': self.token, 'monotonic': time.monotonic(), 'identity': self.identity, 'tilt_warning': self.supervisor.tilt_warning}
                    elif msg.get('type') == 'heartbeat':
                        req.result = {'ok': True, 'session': self.token}
                    elif msg.get('session') != self.token:
                        req.result = {'ok': False, 'error': 'session mismatch'}
                    else:
                        request_id = msg.get('id')
                        if not isinstance(request_id, str) or not ID_PATTERN.fullmatch(request_id):
                            req.result = {'ok': False, 'error': 'invalid request id'}
                        else:
                            fingerprint = json.dumps({k: v for k, v in msg.items() if k not in ('id', 'session')}, sort_keys=True, separators=(',', ':'), ensure_ascii=True)
                            previous = self.results.get(request_id)
                            if previous is not None:
                                req.result = previous[1] if previous[0] == fingerprint else {'ok': False, 'error': 'request id conflict'}
                            elif len(self.results) >= self.cache_limit and not (msg.get('type') == 'exit' and set(msg) == {'type', 'session', 'id'}):
                                req.result = {'ok': False, 'error': 'request cache full'}
                            else:
                                # Reserve before invoking external code. Even an exception may
                                # have followed a side effect, so never re-execute that ID.
                                req.result = {'ok': False, 'error': 'command failed'}
                                cache = len(self.results) < self.cache_limit
                                if cache:
                                    self.results[request_id] = (fingerprint, req.result)
                                try:
                                    if msg.get('type') == 'exit' and set(msg) == {'type', 'session', 'id'}:
                                        # Already holding supervisor.lock: this is the same
                                        # one-way transition as terminal q, not mode selection.
                                        self.supervisor.exit_requested.set()
                                        self.supervisor._damp_locked('operator confirmed exit')
                                        req.result = {'ok': True, 'accepted_by_runner': True, 'session': self.token}
                                    elif msg.get('type') in ('prepare', 'start') and self.lifecycle_queue is not None:
                                        kind = msg['type']
                                        expected = 'idle' if kind == 'prepare' else 'hold'
                                        if set(msg) != {'type', 'session', 'id', 'confirmed'} or msg.get('confirmed') is not True:
                                            req.result = {'ok': False, 'error': 'explicit confirmation required'}
                                        elif phase != expected or self.supervisor.exit_requested.is_set():
                                            req.result = {'ok': False, 'error': 'invalid lifecycle phase'}
                                        else:
                                            self.lifecycle_queue.put_nowait('r' if kind == 'prepare' else 'p')
                                            req.result = {'ok': True, 'accepted_by_runner': True, 'session': self.token}
                                    elif phase != 'policy':
                                        req.result = {'ok': False, 'error': 'policy not active'}
                                    else:
                                        kind, action = msg.get('type'), msg.get('action')
                                        key = (ACTIONS if kind == 'action' else WALK if kind == 'walk' else {}).get(action) if isinstance(action, str) else None
                                        if key is None or (key in ('z', 'c', 'u') and not self.allow_floor) or (kind == 'walk' and action != 'stop' and self.supervisor.scope != 'full'):
                                            req.result = {'ok': False, 'error': 'unsupported or disabled'}
                                        elif kind == 'action':
                                            from .keymap import KEYMAP
                                            self.supervisor.core.press(KEYMAP[key][0])
                                            req.result = {'ok': True, 'accepted_by_runner': True, 'session': self.token}
                                        else:
                                            apply_walk(key)
                                            req.result = {'ok': True, 'accepted_by_runner': True, 'session': self.token}
                                except Exception:
                                    # Side effect outcome is uncertain; preserve failure for retries.
                                    pass
                                if cache:
                                    self.results[request_id] = (fingerprint, req.result)
            req.done.set()

    def close(self):
        self.stop.set()
        if self.listener is not None:
            self.listener.close()
        if self.thread is not None:
            self.thread.join(1.0)
        if self.listener is not None:
            try:
                os.unlink(self.path)
            except FileNotFoundError:
                pass
