"""Real Tk event-loop smoke test with inert local CommandIPC child only."""
import os
from pathlib import Path
import tempfile
import time
import unittest
from unittest.mock import patch

from r1fight.desktop_gui import App, LocalSession


@unittest.skipUnless(os.environ.get('DISPLAY'), 'requires local Tk display')
class TkTests(unittest.TestCase):
    def test_gui_lifecycle_hold_release_focus_errors_and_exit(self):
        import tkinter as tk
        root=tk.Tk()
        tmp=tempfile.TemporaryDirectory()
        app=App(root); app.session=LocalSession(Path(tmp.name))
        def pump(until=lambda:False, seconds=2):
            end=time.monotonic()+seconds
            while time.monotonic()<end:
                root.update()
                if until(): return
                time.sleep(.01)
            self.assertTrue(until(), 'Tk condition timed out')
        def capture(name):
            if os.environ.get('R1_GUI_SCREENSHOTS'):
                from PIL import ImageGrab
                target=Path(os.environ['R1_GUI_SCREENSHOTS']); target.mkdir(parents=True,exist_ok=True)
                root.update()
                ImageGrab.grab(bbox=(root.winfo_rootx(),root.winfo_rooty(),root.winfo_rootx()+root.winfo_width(),root.winfo_rooty()+root.winfo_height())).save(target/name)
        try:
            root.update(); capture('before-stopped.png')
            app.launch.invoke()
            pump(lambda:app.controller is not None and app.controller.phase=='idle')
            pump(lambda:str(app.prepare['state'])=='normal')
            self.assertEqual(len(app.action_buttons),22)
            with patch('tkinter.messagebox.askyesno',return_value=False): app.confirm('prepare')
            self.assertIsNone(app.controller.pending)
            with patch('tkinter.messagebox.askyesno',return_value=True): app.prepare.invoke()
            pump(lambda:app.controller.phase=='hold')
            pump(lambda:str(app.activate['state'])=='normal')
            with patch('tkinter.messagebox.askyesno',return_value=True): app.activate.invoke()
            pump(lambda:app.controller.phase=='policy')
            pump(lambda:str(app.walk_buttons[0]['state'])=='normal')
            b=app.walk_buttons[0]
            b.event_generate('<ButtonPress-1>',x=5,y=5)
            pump(lambda:app.controller.held=='forward')
            b.event_generate('<ButtonRelease-1>',x=5,y=5)
            pump(lambda:app.controller.held is None)
            for method in (app.release,app.check_focus):
                app.enqueue('hold','forward'); pump(lambda:app.controller.held=='forward')
                if method==app.check_focus:
                    with patch.object(root,'focus_displayof',return_value=None): method()
                else: method()
                pump(lambda:app.controller.held is None)
            # A frozen GUI must not leave the worker renewing nonzero walk forever.
            app.enqueue('hold','forward'); pump(lambda:app.controller.held=='forward')
            time.sleep(.65)
            self.assertIsNone(app.controller.held)
            root.update()
            app.action_buttons['straight'].invoke()
            pump(lambda:'action straight' in app.controller.receipt)
            capture('after-policy-fake.png')
            app.controller.fail('synthetic disconnected transport')
            pump(lambda:'synthetic disconnected' in app.errors.get())
            self.assertTrue(root.winfo_exists())
            self.assertEqual(str(app.action_buttons['straight']['state']),'disabled')
            app.request_exit()
            pump(lambda:app.session.process.poll() is not None,seconds=4)
            self.assertTrue(root.winfo_exists())
            self.assertEqual(app.session.process.returncode,0)
            app.close()
        finally:
            if app.session.process and app.session.process.poll() is None:
                app.session.process.terminate(); app.session.process.wait(timeout=2)
            try: root.destroy()
            except tk.TclError: pass
            tmp.cleanup()

if __name__=='__main__': unittest.main()
