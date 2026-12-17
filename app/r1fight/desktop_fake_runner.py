"""Inert endpoint exercising the REAL authenticated CommandIPC; no SDK import."""
import argparse
from pathlib import Path
import queue
import threading
import time
from .command_ipc import CommandIPC


class Core:
    def press(self, combo): print('FAKE action: '+combo,flush=True)


class FakeSupervisor:
    def __init__(self):
        self.lock=threading.Lock()
        self.phase='idle'
        self.scope='full'
        self.tilt_warning=False
        self.exit_requested=threading.Event()
        self.core=Core()
    def _damp_locked(self,reason):
        self.phase='damp'
        print('FAKE damping requested: '+reason+'; no hardware exists',flush=True)


def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--socket',required=True)
    args=ap.parse_args()
    sup=FakeSupervisor(); lifecycle=queue.Queue(maxsize=128)
    ipc=CommandIPC(args.socket,sup,False,{'fake':True,'physical':False},lifecycle_queue=lifecycle)
    print('FAKE ONLY — no SDK, no DDS, no RPC, no policy / hardware',flush=True)
    ipc.start(); ramp_until=None
    try:
        while not sup.exit_requested.is_set():
            ipc.process_one(lambda key:print('FAKE walk: '+key,flush=True))
            try: key=lifecycle.get_nowait()
            except queue.Empty: key=None
            with sup.lock:
                if key=='r' and sup.phase=='idle':
                    sup.phase='ramp'; ramp_until=time.monotonic()+.3
                    print('FAKE release accepted; ramping',flush=True)
                if ramp_until is not None and time.monotonic()>=ramp_until and sup.phase=='ramp':
                    sup.phase='hold'; ramp_until=None
                    print('FAKE guard ready',flush=True)
                if key=='p' and sup.phase=='hold':
                    sup.phase='policy'; print('FAKE policy active',flush=True)
            time.sleep(.005)
    finally:
        ipc.close()
        print('FAKE exit complete (no physical stop evidence)',flush=True)

if __name__=='__main__': main()
