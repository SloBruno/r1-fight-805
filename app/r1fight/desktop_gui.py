"""Standalone robot-free Fight GUI. Physical execution deliberately NOT released.

Only stdlib/Tk and the runner's command inventory are imported. No SDK, policy,
mode RPC, terminal injection or actuator publisher is loaded by this module.
"""
from __future__ import annotations
import argparse
from collections import deque
import json
import os
from pathlib import Path
import socket
import stat
import struct
import subprocess
import sys
import threading
import time
import uuid

from .command_ipc import ACTIONS, WALK
from .keymap import KEYMAP, FLOOR_KEYS

PHYSICAL_BLOCKER = ('Execução física bloqueada: runner e392a7e permite chamadas SDK '
                    'já reservadas após STOP; escrita DDS bloqueada não tem cancelamento '
                    'nem confirmação física de amortecimento. Esta versão é SOMENTE TESTE LOCAL.')

TRANSIENT_DURING_PREPARE = {'expired', 'invalid or busy', 'expired or disconnected', 'Resposta IPC ausente / inválida'}
REAL_CONFIRM = 'EU ENTENDO OS RISCOS'
REAL_WARNING = ('ROBÔ REAL: executor real_runner --live no PC. Mesmos bloqueios abertos do runner: chamada SDK já reservada pode '
                'executar após STOP, escrita DDS não é cancelável, sem confirmação física de amortecimento. Robô no suspensor, '
                'E-stop físico na mão; Q não é E-stop.')


class IPCClient:
    """One bounded connection per request; never retry an ambiguous command."""
    def __init__(self, path, pid):
        self.path, self.pid = Path(path), pid
    def request(self, message):
        parent = self.path.parent.stat()
        endpoint = self.path.stat()
        if (parent.st_uid != os.getuid() or stat.S_IMODE(parent.st_mode) & 0o077 or
                endpoint.st_uid != os.getuid() or not stat.S_ISSOCK(endpoint.st_mode) or
                stat.S_IMODE(endpoint.st_mode) & 0o077):
            raise RuntimeError('Endpoint IPC não privado / proprietário incorreto')
        with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as conn:
            conn.settimeout(.35)
            conn.connect(str(self.path))
            pid, uid, _ = struct.unpack('3i', conn.getsockopt(socket.SOL_SOCKET, socket.SO_PEERCRED, 12))
            if uid != os.getuid() or pid != self.pid:
                raise RuntimeError('Identidade do processo IPC mudou')
            conn.sendall(json.dumps(message).encode() + b'\n')
            buf = b''
            while b'\n' not in buf:
                part = conn.recv(4096)
                if not part or len(buf) + len(part) > 8192:
                    raise RuntimeError('Resposta IPC ausente / inválida')
                buf += part
            reply = json.loads(buf.split(b'\n', 1)[0])
            if not isinstance(reply, dict):
                raise RuntimeError('Resposta IPC não é objeto')
            return reply


class Controller:
    """Transport-independent, serialized adapter; GUI never performs socket IO."""
    def __init__(self, transport):
        self.transport = transport
        self.phase, self.scope = 'connecting', 'upper'
        self.session = None
        self.allow_floor = False
        self.uncertain = False
        self.exiting = False
        self.held = None
        self.stop_pending = False
        self.pending = None
        self.pending_since = 0.
        self.last_status = 0.
        self.receipt = 'Nenhum comando enviado'
        self.error = ''
        self.tilt_warning = False
        self.identity = None
    def fail(self, message):
        self.uncertain = True
        self.held = None
        self.stop_pending = False
        self.error = str(message) + ' — resultado incerto; sem repetição automática. Use E-stop físico se necessário.'
    def poll(self):
        try:
            reply = self.transport.request({'type': 'status'})
            if not reply.get('ok') or not isinstance(reply.get('session'), str):
                raise RuntimeError(reply.get('error', 'status inválido'))
            if self.session and reply['session'] != self.session:
                raise RuntimeError('Sessão IPC mudou; reconexão não autoriza movimento')
            phase = reply.get('phase')
            if phase not in ('idle','seed','ramp','hold','policy','damp','uncertain'):
                raise RuntimeError('Fase do runner inválida')
            self.session = reply['session']
            self.phase = phase
            self.scope = reply.get('scope', 'upper')
            self.allow_floor = reply.get('allow_floor') is True
            self.identity = reply.get('identity')
            self.tilt_warning = reply.get('tilt_warning') is True
            self.last_status = time.monotonic()
            if phase in ('damp','uncertain'):
                self.held = None
                self.uncertain = True
                self.error = 'Runner em ' + phase + '; amortecimento / imobilidade não confirmados.'
            if self.pending and phase == ('hold' if self.pending == 'prepare' else 'policy'):
                self.pending = None
            elif self.pending and time.monotonic()-self.pending_since > (45 if self.pending == 'prepare' else 8):
                # prepare = release firmware controller + verify + 3 s ramp: far longer than a policy start
                raise RuntimeError('Transição não confirmada em %d s' % (45 if self.pending == 'prepare' else 8))
        except OSError as exc:
            # The runner executes prepare (release + verify + ramp) inline in its main loop and does not serve IPC meanwhile:
            # transport timeouts are expected then. Bounded by the prepare deadline; anything else still fails closed.
            if self.pending == 'prepare' and time.monotonic()-self.pending_since <= 45:
                return
            self.fail(exc)
        except Exception as exc:
            # While prepare runs inline the runner answers queued status polls with 'expired' / 'invalid or busy' (TTL .2 s, queue 1).
            if self.pending == 'prepare' and time.monotonic()-self.pending_since <= 45 and str(exc) in TRANSIENT_DURING_PREPARE:
                return
            self.fail(exc)
    def can(self, kind, action=None):
        if kind == 'exit':
            return self.session is not None and not self.exiting
        if self.uncertain or self.exiting or not self.session or self.pending:
            return False
        if time.monotonic()-self.last_status > .75:
            return False
        if kind == 'prepare': return self.phase == 'idle'
        if kind == 'start': return self.phase == 'hold'
        if kind not in ('walk','action') or self.phase != 'policy': return False
        if kind == 'walk': return action in WALK and (action == 'stop' or self.scope == 'full')
        return action in ACTIONS and (ACTIONS[action] not in FLOOR_KEYS or self.allow_floor)
    def command(self, kind, action=None, confirmed=False):
        if not self.can(kind, action):
            raise ValueError('Comando bloqueado pelo estado atual')
        if kind in ('prepare','start') and confirmed is not True:
            raise ValueError('Confirmação explícita obrigatória')
        msg = dict(type=kind, session=self.session, id=uuid.uuid4().hex)
        if kind in ('prepare','start'): msg['confirmed'] = True
        if action is not None: msg['action'] = action
        if kind == 'exit':
            self.held = None
            self.stop_pending = False
            self.exiting = True
        try:
            reply = self.transport.request(msg)
            if not reply.get('ok') or reply.get('accepted_by_runner') is not True or reply.get('session') != self.session:
                raise RuntimeError(reply.get('error', 'aceitação não confirmada'))
            self.receipt = f'Aceito pelo runner: {kind} {action or ""} — NÃO comprova movimento / DDS'
            if kind in ('prepare','start'):
                self.pending, self.pending_since = kind, time.monotonic()
        except Exception as exc:
            self.fail(exc)
    def hold(self, action):
        if action == 'stop' or not self.can('walk', action):
            raise ValueError('Andar bloqueado')
        self.held = action
    def release(self):
        self.held = None
        self.stop_pending = True
    focus_lost = release
    space_stop = release
    def tick(self):
        if self.stop_pending:
            self.stop_pending = False
            if self.can('walk', 'stop'): self.command('walk', action='stop')
        elif self.held and self.can('walk', self.held):
            self.command('walk', action=self.held)
        elif self.held:
            self.release()


class LocalSession:
    """Own only a fake child. No physical bypass flag or external socket attach."""
    def __init__(self, root=None, sim=None, real=None):
        self.sim, self.sim_process, self.sim_log = sim, None, None
        self.real = real  # None or dict(interface=, scope=, allow_floor=)
        base = Path(root or Path.home()/'.local/state/r1-fight-gui')
        self.directory = base / uuid.uuid4().hex
        self.socket = self.directory/'command.sock'
        self.log_path = self.directory/'runner.log'
        self.process = None
        self.log = None
    def start(self, physical=False):
        if physical: raise RuntimeError('physical launch blocked: ' + PHYSICAL_BLOCKER)
        if self.process is not None: raise RuntimeError('Sessão já iniciada; abra uma nova janela para reiniciar')
        self.directory.mkdir(parents=True, mode=0o700)
        os.chmod(self.directory, 0o700)
        self.log = self.log_path.open('xb')
        cwd = Path(__file__).resolve().parents[1]
        if self.sim:
            self._start_sim(cwd)
            return
        if self.real:
            self._start_real(cwd)
            return
        self.process = subprocess.Popen([sys.executable, '-m', 'r1fight.desktop_fake_runner', '--socket', str(self.socket)],
                                        cwd=cwd, stdin=subprocess.DEVNULL,
                                        stdout=self.log, stderr=subprocess.STDOUT, close_fds=True)
    def _start_real(self, cwd):
        """The UNMODIFIED real_runner, live, on the PC against the robot bus. The GUI only sends state-checked IPC
        commands; release (r) and policy start (p) still need the GUI's own confirmations. Robot must be on the gantry."""
        py = os.environ.get('R1_SIM_PYTHON', str(Path.home()/'sim/envs/mujoco_g1/bin/python'))
        env = {k: v for k, v in os.environ.items() if k not in ('PYTHONPATH', 'AMENT_PREFIX_PATH', 'LD_LIBRARY_PATH', 'CYCLONEDDS_URI')}
        # Operator decision: a previous session's release-uncertain marker is cleared automatically on every real launch.
        from .session_fence import SessionFence
        with SessionFence() as fence:
            st = fence.inspect()
            if st['status'] == 'incident':
                fence.recover(st['incident_token'], operator_ack=True)
            elif st['status'] == 'legacy':
                fence.recover(None, operator_ack=True, legacy_ack=True)
        cmd = [py, '-u', '-m', 'r1fight.real_runner', '--live', '--ipc-managed', '--command-socket', str(self.socket),
               '--scope', self.real['scope'], '--interface', self.real['interface']]
        if self.real['allow_floor']: cmd.append('--allow-floor')
        self.process = subprocess.Popen(cmd, cwd=cwd, env=env, stdin=subprocess.DEVNULL,
                                        stdout=self.log, stderr=subprocess.STDOUT, close_fds=True)
    def _start_sim(self, cwd):
        """MuJoCo R1 sim (DDS domain 1 / lo) + the unmodified real_runner via sim_runner. Never the robot."""
        import shutil
        py = os.environ.get('R1_SIM_PYTHON', str(Path.home()/'sim/envs/mujoco_g1/bin/python'))
        env = {k: v for k, v in os.environ.items() if k not in ('PYTHONPATH', 'AMENT_PREFIX_PATH', 'LD_LIBRARY_PATH', 'CYCLONEDDS_URI')}
        fence = Path.home()/'.local/state/r1fight-sim'
        shutil.rmtree(fence, ignore_errors=True)  # sim-only incident fence; the real r1fight marker is never touched
        env['R1_FIGHT_STATE_DIR'] = str(fence)
        # The 50 ms lowstate watchdog is unforgiving under CPU contention: cap BLAS/ORT threads and pin each process.
        for k in ('OMP_NUM_THREADS', 'OPENBLAS_NUM_THREADS', 'MKL_NUM_THREADS'): env[k] = '1'
        def pin(cpus):
            return lambda: os.sched_setaffinity(0, cpus) if hasattr(os, 'sched_setaffinity') and (os.cpu_count() or 0) >= 12 else None
        mode = 'suspended' if self.sim == 'suspended' else 'gantry'
        self.sim_log = (self.directory/'sim.log').open('xb')
        self.sim_process = subprocess.Popen([py, '-u', '-m', 'r1fight.sim_dds', '--mode', mode, '--release-file', str(self.directory/'release-gantry')] +
                                           (['--release-after', os.environ['R1_SIM_RELEASE_AFTER']] if os.environ.get('R1_SIM_RELEASE_AFTER') else []), cwd=cwd, env=env, preexec_fn=pin({8, 10}),
                                            stdin=subprocess.DEVNULL, stdout=self.sim_log, stderr=subprocess.STDOUT, close_fds=True)
        time.sleep(4)
        if self.sim_process.poll() is not None:
            raise RuntimeError('sim MuJoCo encerrou; veja ' + str(self.directory/'sim.log'))
        scope = 'upper' if self.sim == 'suspended' else 'full'
        self.process = subprocess.Popen([py, '-u', '-m', 'r1fight.sim_runner', '--live', '--ipc-managed',
                                         '--command-socket', str(self.socket), '--scope', scope, '--allow-floor'],
                                        cwd=cwd, env=env, preexec_fn=pin({6, 4}), stdin=subprocess.DEVNULL,
                                        stdout=self.log, stderr=subprocess.STDOUT, close_fds=True)
    def release_gantry(self):
        (self.directory/'release-gantry').touch()
    def stop_sim(self):
        if self.sim_process is not None and self.sim_process.poll() is None:
            self.sim_process.terminate()
    def close_log(self):
        if self.log:
            self.log.close(); self.log = None


class App:
    def __init__(self, root, sim=None, real=None):
        import tkinter as tk
        from tkinter import ttk
        self.root = root
        self.real = real
        self.session = LocalSession(sim=sim, real=real)
        self.controller = None
        self.lock = threading.Lock()
        self.intents = deque(maxlen=32)
        self.stop_event = threading.Event()
        self.exit_intent = False
        self.error = ''
        self.release_epoch = 0
        self.zero_intent = False
        self.ui_heartbeat = time.monotonic()
        root.title('R1 PRO · Fight 805 · ROBÔ REAL (suspenso)' if real else 'R1 PRO · Fight 805 · SIMULAÇÃO MuJoCo (sem robô)' if sim else 'R1 PRO · Fight 805 · TESTE LOCAL SEM ROBÔ')
        root.geometry('1120x1080')
        root.minsize(1000,1020)
        import tkinter.font as tkfont
        for name in ('TkDefaultFont','TkTextFont','TkMenuFont','TkHeadingFont'):
            tkfont.nametofont(name).configure(family='DejaVu Sans',size=10)
        style = ttk.Style(root); style.theme_use('clam')
        style.configure('.',font=('DejaVu Sans',10))
        style.configure('TButton', padding=7)
        style.configure('Title.TLabel', font=('DejaVu Sans',20,'bold'))
        main = ttk.Frame(root, padding=18); main.pack(fill='both',expand=True)
        ttk.Label(main,text='R1 PRO  /  FIGHT 805',style='Title.TLabel').pack(anchor='w')
        ttk.Label(main,text=(REAL_WARNING if real else PHYSICAL_BLOCKER),foreground='#9c2800',wraplength=1060).pack(anchor='w',pady=8)
        self.status=tk.StringVar(value='Parado · nenhum processo iniciado')
        self.readiness=tk.StringVar(value='Prontidão: sem sessão / sem feedback físico')
        self.receipt=tk.StringVar(value='Aceitação de comando ≠ política ativa ≠ movimento confirmado')
        self.errors=tk.StringVar(value='')
        ttk.Label(main,textvariable=self.status,font=('Sans',15,'bold')).pack(anchor='w')
        ttk.Label(main,textvariable=self.readiness).pack(anchor='w',pady=4)
        ttk.Label(main,textvariable=self.receipt,wraplength=1060).pack(anchor='w')
        row=ttk.Frame(main); row.pack(fill='x',pady=12)
        self.launch=ttk.Button(row,text='1 · Abrir executor ROBÔ REAL' if real else '1 · Abrir executor TESTE LOCAL',command=self.start); self.launch.pack(side='left',padx=3)
        self.prepare=ttk.Button(row,text='2 · Confirmar liberação + guarda',command=lambda:self.confirm('prepare')); self.prepare.pack(side='left',padx=3)
        self.activate=ttk.Button(row,text='3 · Iniciar política',command=lambda:self.confirm('start')); self.activate.pack(side='left',padx=3)
        if sim == 'gantry':
            ttk.Button(row,text='SOLTAR GANTRY (sim)',command=self.session.release_gantry).pack(side='left',padx=3)
        self.exit=ttk.Button(row,text='Q · Amortecer + sair do executor',command=self.request_exit); self.exit.pack(side='left',padx=3)
        walk=ttk.LabelFrame(main,text='Andar — segure; solte / perca foco = zero · ESPAÇO = parar andar',padding=8)
        walk.pack(fill='x',pady=6)
        self.walk_buttons=[]
        for col,(action,label) in enumerate((('forward','↑ Frente'),('back','↓ Trás'),('rotate_left','← Girar'),('rotate_right','→ Girar'),('strafe_left',', Lado E'),('strafe_right','. Lado D'))):
            b=ttk.Button(walk,text=label)
            b.grid(row=0,column=col,padx=3,sticky='ew'); walk.columnconfigure(col,weight=1)
            b.bind('<ButtonPress-1>',lambda e,a=action:self.enqueue('hold',a))
            b.bind('<ButtonRelease-1>',lambda e:self.release())
            b.bind('<Leave>',lambda e:self.release())
            self.walk_buttons.append(b)
        ttk.Button(walk,text='ESPAÇO · ZERO de caminhada (não é E-stop)',command=self.release).grid(row=1,column=0,columnspan=6,sticky='ew',pady=5)
        actions=ttk.LabelFrame(main,text='Todas as ações do keymap real · chão só quando habilitado no executor',padding=6)
        actions.pack(fill='x',pady=6)
        self.action_buttons={}
        reverse={key:action for action,key in ACTIONS.items()}
        for i,(key,(_,label,group)) in enumerate(KEYMAP.items()):
            action=reverse[key]
            b=ttk.Button(actions,text=f'{key.upper()} · {label}',command=lambda a=action:self.enqueue('action',a))
            b.grid(row=i//3,column=i%3,padx=3,pady=3,sticky='ew')
            actions.columnconfigure(i%3,weight=1)
            self.action_buttons[action]=b
        ttk.Label(main,text='Q solicita amortecimento kp=0 e saída; não restaura firmware.\n'
                  'STOP aceito não confirma imobilidade. Não há rearmar / reconectar automático.\n'
                  'Inclinação >60°: somente aviso. Watchdogs do runner não são alterados.',wraplength=1060).pack(anchor='w',pady=8)
        ttk.Label(main,textvariable=self.errors,foreground='#a12121',wraplength=1060).pack(anchor='w')
        self.logs=tk.Text(main,height=6,wrap='word',state='disabled',font=('Monospace',9)); self.logs.pack(fill='both',expand=True,pady=6)
        ttk.Button(main,text='Fechar janela (só após executor encerrar)',command=self.close).pack(anchor='e')
        root.protocol('WM_DELETE_WINDOW',self.close)
        root.bind('<KeyPress>',self.key_down)
        root.bind('<KeyRelease>',self.key_up)
        root.bind('<FocusOut>',lambda e:root.after_idle(self.check_focus))
        root.bind('<Unmap>',lambda e:self.release())
        self.down=set()
        self.release_after={}
        self.refresh()
    def start(self):
        try:
            if self.real:
                from tkinter import simpledialog
                phrase = simpledialog.askstring('ROBÔ REAL', 'Robô suspenso, área livre, E-stop na mão.\nDigite exatamente: ' + REAL_CONFIRM, parent=self.root)
                if (phrase or '').strip() != REAL_CONFIRM:
                    self.error = 'Não confirmado; nada foi iniciado'; return
            self.session.start()
            self.launch.configure(state='disabled')
            threading.Thread(target=self.worker,daemon=True).start()
        except Exception as exc: self.error=str(exc)
    def enqueue(self,kind,action=None,confirmed=False):
        with self.lock:
            if self.exit_intent: return
            if len(self.intents)>=32:
                self.error='Fila cheia; comando rejeitado'; return
            self.intents.append((kind,action,confirmed,self.release_epoch))
    def release(self):
        self.down.clear()
        with self.lock:
            self.release_epoch+=1
            self.intents=deque((x for x in self.intents if x[0]!='hold'),maxlen=32)
            self.zero_intent = True
    def check_focus(self):
        if self.root.focus_displayof() is None: self.release()
    def confirm(self,kind):
        from tkinter import messagebox
        self.release()
        text=('Liberar controlador pode causar QUEDA. Confirma suporte apropriado, área livre, '
              'E-stop acessível e comando intencional de liberação + guarda?'
              if kind=='prepare' else 'Iniciar a política após a guarda? Controles neutros, área livre e E-stop acessível?')
        ok=messagebox.askyesno('Confirmação explícita · TESTE LOCAL',text,parent=self.root)
        # The modal dialog blocks refresh(): without this the worker sees a 'stalled UI' and drops the just-queued command.
        self.ui_heartbeat=time.monotonic()
        if ok:
            self.enqueue(kind,confirmed=True)
    def request_exit(self):
        self.release()
        with self.lock:
            self.exit_intent=True; self.intents.clear()
    def key_down(self,event):
        key=event.keysym
        if key in self.release_after:
            self.root.after_cancel(self.release_after.pop(key))
        if key in self.down: return 'break'
        self.down.add(key)
        walks={'Up':'forward','Down':'back','Left':'rotate_left','Right':'rotate_right','comma':'strafe_left','period':'strafe_right'}
        if key=='space': self.release(); return 'break'
        if key.lower()=='q': self.request_exit(); return 'break'
        if key in walks: self.enqueue('hold',walks[key]); return 'break'
        reverse={v:k for k,v in ACTIONS.items()}
        if event.char.lower() in reverse:
            self.enqueue('action',reverse[event.char.lower()]); return 'break'
    def key_up(self,event):
        key=event.keysym
        if key in self.release_after: self.root.after_cancel(self.release_after[key])
        def released():
            self.release_after.pop(key,None); self.down.discard(key)
            if key in ('Up','Down','Left','Right','comma','period'): self.release()
        # X11 key autorepeat sends Release+Press pairs while a key is held: debounce so holding an arrow does not stop every ~30 ms.
        self.release_after[key]=self.root.after(120,released)
        return 'break'
    def worker(self):
        process = self.session.process
        assert process is not None
        deadline=time.monotonic()+5
        while not self.session.socket.exists():
            if process.poll() is not None or time.monotonic()>deadline:
                self.error='Executor não abriu IPC. Consulte o log abaixo.'; return
            time.sleep(.03)
        self.controller=Controller(IPCClient(self.session.socket,process.pid))
        next_poll=0.
        while not self.stop_event.is_set():
            c=self.controller
            if process.poll() is not None: break
            if time.monotonic()>=next_poll:
                c.poll(); next_poll=time.monotonic()+.15
            # Only this worker sends commands; exit/zero have priority over the queue.
            with self.lock:
                exiting=self.exit_intent
                ui_stale=time.monotonic()-self.ui_heartbeat>.3
                zero=self.zero_intent or ui_stale
                if ui_stale:
                    self.release_epoch+=1
                    self.intents.clear()  # never replay motion queued before a GUI stall
                self.zero_intent=False
                intent=self.intents.popleft() if self.intents and not exiting and not zero else None
                if exiting: c.held=None
            try:
                if exiting and c.can('exit'): c.command('exit')
                if zero: c.release()
                if intent:
                    kind,action,confirmed,epoch=intent
                    if kind=='hold':
                        with self.lock:
                            if epoch==self.release_epoch: c.hold(action)
                    else: c.command(kind,action,confirmed)
                c.tick()
            except Exception as exc:
                self.error=str(exc)
            self.stop_event.wait(.08)
        self.session.close_log()
    def trace(self, line):
        # Diagnostic: append only when the state line changes (ignoring the status age), so a stuck button can be explained afterwards.
        key = line.split(' idade_status=')[0] + line.split(' err=', 1)[-1]
        if key == getattr(self, '_trace_key', None): return
        self._trace_key = key
        try:
            with (self.session.directory/'gui.log').open('a') as f: f.write(f'{time.strftime("%H:%M:%S")} {line}\n')
        except OSError: pass
    def refresh(self):
        self.ui_heartbeat=time.monotonic()
        c=self.controller
        alive=self.session.process is not None and self.session.process.poll() is None
        if c:
            stale=time.monotonic()-c.last_status>.75
            self.status.set(f'FAKE / LOCAL · Fase: {c.phase} · '+('INCERTO / BLOQUEADO' if c.uncertain or stale else 'IPC respondendo'))
            self.readiness.set(f'Escopo: {c.scope} · chão: {c.allow_floor} · aguardando: {c.pending or "—"} · feedback físico: NÃO EXISTE')
            self.receipt.set(c.receipt)
            self.prepare.configure(state='normal' if c.can('prepare') and alive else 'disabled')
            self.activate.configure(state='normal' if c.can('start') and alive else 'disabled')
            self.exit.configure(state='normal' if c.can('exit') and alive else 'disabled')
            for action,b in self.action_buttons.items(): b.configure(state='normal' if c.can('action',action) and alive else 'disabled')
            for b in self.walk_buttons: b.configure(state='normal' if c.can('walk','forward') and alive else 'disabled')
            self.errors.set('\n'.join(x for x in (self.error,c.error,'AVISO: inclinação >60°; sem amortecimento automático' if c.tilt_warning else '') if x))
            self.trace(f'fase={c.phase} incerto={c.uncertain} pend={c.pending} sessao={bool(c.session)} idade_status={time.monotonic()-c.last_status:.2f}s err={self.errors.get()!r}')
        else:
            for b in [self.prepare,self.activate,self.exit,*self.walk_buttons,*self.action_buttons.values()]: b.configure(state='disabled')
            self.errors.set(self.error)
        if self.session.process is not None and not alive:
            self.status.set(f'Executor encerrado · código {self.session.process.returncode} · NÃO confirma estado físico')
            for b in [self.prepare,self.activate,self.exit,*self.walk_buttons,*self.action_buttons.values()]: b.configure(state='disabled')
        if self.session.log_path.exists():
            try:
                with self.session.log_path.open('rb') as f:
                    f.seek(max(0,self.session.log_path.stat().st_size-7000)); text=f.read().decode(errors='replace')
                self.logs.configure(state='normal'); self.logs.delete('1.0','end')
                self.logs.insert('end',f'Log: {self.session.log_path}\n{text}'); self.logs.see('end'); self.logs.configure(state='disabled')
            except OSError as exc: self.error=str(exc)
        self.root.after(150,self.refresh)
    def close(self):
        from tkinter import messagebox
        if self.session.process is not None and self.session.process.poll() is None:
            self.request_exit()
            messagebox.showwarning('Saída solicitada','A janela permanece aberta até o executor encerrar.\n'
                                   'Se a saída ficar incerta, não reinicie. Em hardware use o E-stop.',parent=self.root)
            return
        self.stop_event.set(); self.session.close_log(); self.session.stop_sim(); self.root.destroy()


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--sim', choices=['suspended', 'gantry'],
                        help='MuJoCo R1 sim (DDS domain 1/lo) driven by the real runner; suspended=upper scope, '
                             'gantry=full scope (walk; Enter in the viewer releases the gantry)')
    parser.add_argument('--real', action='store_true', help='drive the REAL robot via the unmodified real_runner (suspended, E-stop in hand)')
    parser.add_argument('--interface', default='enp46s0', help='robot-bus NIC for --real')
    parser.add_argument('--scope', choices=['upper', 'full'], default='full', help='--real scope')
    parser.add_argument('--allow-floor', action='store_true', help='--real: enable deitar/levantar')
    args=parser.parse_args()  # no arbitrary socket option
    if args.real and args.sim: parser.error('--real and --sim are exclusive')
    real = dict(interface=args.interface, scope=args.scope, allow_floor=args.allow_floor) if args.real else None
    import tkinter as tk
    root=tk.Tk(); App(root, sim=args.sim, real=real); root.mainloop()

if __name__=='__main__': main()
