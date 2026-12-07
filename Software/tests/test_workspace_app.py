"""Exercise Copy Live Beam -> Calculate in the real Tk app without hardware."""
import json
import gc
import os
from pathlib import Path
import tempfile
import time
import tkinter as tk
from tkinter import ttk
import unittest
from unittest.mock import patch

from lamp_kinematics import workspace_app


class WorkspaceAppTests(unittest.TestCase):
    def setUp(self):
        # Tk cycles must be collected on the UI thread, never by the serial
        # worker's allocations while running several app instances in one test.
        self.gc_enabled = gc.isenabled()
        gc.collect()
        gc.disable()

    def tearDown(self):
        gc.collect()
        if self.gc_enabled:
            gc.enable()

    def test_follow_requires_button_and_passes_fixed_distance_and_angles(self):
        arm = workspace_app.Arm.load()
        calls, failures, stopped, edits = [], [], [], []
        class Bus:
            def __init__(self, port): pass
            def feedback(self, ident):
                return dict(raw=arm.home[ident-1], load=0, voltage=12.2, temperature=30)
            def read(self, *args): return b'\x01'
            def write(self, *args): raise AssertionError('Unexpected motor write')
            position = write
            def close(self): pass
        def follow(bus, arm, safety, monitor, target, settings, stop, *args, **kw):
            calls.append(settings)
            edits.append(kw['sphere_distance_edit'])
            stopped.append(stop.wait(2))
        class Root(tk.Tk):
            def __init__(self):
                super().__init__(); self.attributes('-alpha', 0)
            def report_callback_exception(self, exc, value, traceback): failures.append(str(value))
            def mainloop(self):
                def descendants(w):
                    yield w
                    for c in w.winfo_children(): yield from descendants(c)
                def begin():
                    if calls: failures.append('Follow started automatically')
                    widgets = list(descendants(self))
                    buttons = {str(w.cget('text')): w for w in widgets if isinstance(w, ttk.Button)}
                    buttons['START FINGER FOLLOW'].invoke()
                    def edit_sphere():
                        apply = buttons['Apply Sphere distance']
                        field = next(w for w in apply.master.winfo_children() if isinstance(w, ttk.Entry))
                        if str(field.cget('state')) != 'normal':
                            failures.append('Sphere distance entry disabled during tracking')
                        field.delete(0, 'end')
                        field.insert(0, '175')
                        apply.invoke()
                        if not edits or edits[0]() is None or edits[0]()[1] != 175.:
                            failures.append('Sphere distance edit did not reach the running session')
                    self.after(100, edit_sphere)
                    def end_follow():
                        button = next((w for w in descendants(self) if isinstance(w, ttk.Button)
                                       and str(w.cget('text')) == 'STOP FINGER FOLLOW'), None)
                        if button is None:
                            failures.append('Stop-follow toggle not displayed')
                        else:
                            button.invoke()
                        self.after(150, lambda: self.tk.call(self.protocol('WM_DELETE_WINDOW')))
                    self.after(200, end_follow)
                self.after(250, begin)
                self.after(3000, self.destroy)
                super().mainloop()
        previous = Path.cwd()
        with tempfile.TemporaryDirectory() as directory:
            try:
                os.chdir(directory)
                with patch.object(workspace_app, 'ServoBus', Bus), patch.object(tk, 'Tk', Root), \
                     patch.object(workspace_app, 'run_follow', follow), \
                     patch.object(workspace_app.FingerTarget, 'read', return_value=((100, 0, 0), time.monotonic(), None, 'table')), \
                     patch('sys.argv', ['workspace_app', '--port', 'TEST', '--distance-mm', '234', '--camera-side-azimuth', '0', '--speed-deg-s', '45']):
                    workspace_app.main()
            finally: os.chdir(previous)
        self.assertEqual(failures, [])
        self.assertEqual(stopped, [True])
        self.assertEqual(calls, [{'distance_mm': 234., 'sphere_distance_mm': 160., 'mode': 'table',
                                  'elevation': 45., 'azimuth': -180., 'auto_angles': True,
                                  'speed_deg_s': 45., 'acceleration': 10}])

    def test_angle_substitution_does_not_overwrite_requested_azimuth(self):
        arm = workspace_app.Arm.load()
        raw = arm.home
        failures, result = [], {}
        class Bus:
            def __init__(self, port): pass
            def feedback(self, ident):
                return dict(raw=raw[ident-1], load=0, voltage=12.2, temperature=30)
            def read(self, ident, address, count): return b'\x01'
            def write(self, *args): raise AssertionError('Unexpected motion')
            position = goal = write
            def close(self): pass
        planner = workspace_app.plan_table_auto
        def substitute(arm, safety, start, xy, elevation, azimuth, height, **kw):
            p = planner(arm, safety, start, xy, elevation, 0, height, **kw)
            p.update(angles_adjusted=True, requested_elevation_deg=elevation, requested_azimuth_deg=azimuth)
            return p
        class Root(tk.Tk):
            def __init__(self):
                super().__init__(); self.attributes('-alpha', 0)
            def report_callback_exception(self, exc, value, traceback): failures.append(str(value))
            def mainloop(self):
                stage, deadline = 0, time.monotonic()+6
                def descendants(w):
                    yield w
                    for c in w.winfo_children(): yield from descendants(c)
                def step():
                    nonlocal stage
                    widgets = list(descendants(self))
                    entry = next(w for w in widgets if isinstance(w, ttk.Entry) and
                                 str(w.grid_info().get('row')) == '3')
                    buttons = {str(w.cget('text')): w for w in widgets if isinstance(w, ttk.Button)}
                    text = next(w for w in widgets if isinstance(w, tk.Text)).get('1.0', 'end')
                    if time.monotonic() > deadline:
                        failures.append('Timed out waiting for adjusted preview')
                        self.tk.call(self.protocol('WM_DELETE_WINDOW')); return
                    if stage == 0:
                        entry.delete(0, 'end'); entry.insert(0, '0')
                        buttons['CALCULATE IK + SIMULATE (no motion)'].invoke()
                        stage = 1
                    elif '"angles_adjusted": true' in text:
                        result['requested_azimuth'] = entry.get()
                        result['effective_azimuth'] = json.loads(text)['azimuth_deg']
                        result['requested_beam'] = json.loads(text)['requested_azimuth_deg']
                        self.tk.call(self.protocol('WM_DELETE_WINDOW')); return
                    self.after(35, step)
                self.after(200, step); self.after(8000, self.destroy)
                super().mainloop()
        previous = Path.cwd()
        with tempfile.TemporaryDirectory() as directory:
            try:
                os.chdir(directory)
                with patch.object(workspace_app, 'ServoBus', Bus), patch.object(tk, 'Tk', Root), \
                     patch.object(workspace_app, 'plan_table_auto', substitute), \
                     patch('sys.argv', ['workspace_app', '--port', 'TEST']):
                    workspace_app.main()
            finally: os.chdir(previous)
        self.assertEqual(failures, [])
        self.assertEqual(result, {'requested_azimuth': '0', 'effective_azimuth': 0, 'requested_beam': -180})

    def test_out_of_range_warning_recovers_and_clear_and_home_events_reach_gui(self):
        arm = workspace_app.Arm.load()
        readings = list(arm.home)
        readings[2] = arm.low[2]-1
        failures, stages = [], []

        class Bus:
            def __init__(self, port): pass
            def feedback(self, ident):
                return dict(raw=readings[ident-1], load=0, voltage=12.2, temperature=30)
            def read(self, ident, address, count):
                if address == 40: return b'\x01'
                raise AssertionError('Unexpected register read')
            def write(self, *args):
                raise AssertionError('Recovery recheck/already-home must not write motors')
            position = goal = write
            def close(self): pass

        class Root(tk.Tk):
            def __init__(self):
                super().__init__(); self.attributes('-alpha', 0)
            def report_callback_exception(self, exc, value, traceback): failures.append(str(value))
            def mainloop(self):
                stage, deadline = 0, time.monotonic()+6
                def descendants(w):
                    yield w
                    for c in w.winfo_children(): yield from descendants(c)
                def step():
                    nonlocal stage
                    widgets = list(descendants(self))
                    view = next(w for w in widgets if isinstance(w, workspace_app.ArmView))
                    buttons = {str(w.cget('text')): w for w in widgets if isinstance(w, ttk.Button)}
                    text = next(w for w in widgets if isinstance(w, tk.Text)).get('1.0', 'end')
                    if time.monotonic() > deadline:
                        failures.append('Recovery UI timed out at stage '+str(stage))
                        self.tk.call(self.protocol('WM_DELETE_WINDOW')); return
                    if stage == 0 and view.error and view.raw:
                        readings[:] = arm.home
                        stages.append('warning'); stage = 1
                    elif stage == 1 and view.error is None and view.raw == arm.home:
                        buttons['Clear / recheck'].invoke()
                        stages.append('automatic recovery'); stage = 2
                    elif stage == 2 and 'Healthy feedback confirmed' in text:
                        buttons['Go HOME + clear'].invoke()
                        stages.append('cleared'); stage = 3
                    elif stage == 3 and 'HOME reached' in text:
                        self.assert_recovered = view.error is None
                        stages.append('home')
                        self.tk.call(self.protocol('WM_DELETE_WINDOW')); return
                    self.after(35, step)
                self.after(200, step)
                self.after(8000, self.destroy)
                super().mainloop()

        previous = Path.cwd()
        with tempfile.TemporaryDirectory() as directory:
            try:
                os.chdir(directory)
                with patch.object(workspace_app, 'ServoBus', Bus), patch.object(tk, 'Tk', Root), \
                     patch.object(workspace_app, 'execute_direct', wraps=workspace_app.execute_direct) as execution, \
                     patch('sys.argv', ['workspace_app', '--port', 'TEST', '--home-speed-deg-s', '25']):
                    workspace_app.main()
            finally:
                os.chdir(previous)
        self.assertEqual(failures, [])
        self.assertEqual(stages, ['warning', 'automatic recovery', 'cleared', 'home'])
        self.assertEqual(execution.call_args.kwargs['speed_raw'], 284)

    def test_copy_and_calculate_reproduce_live_pose_without_motor_writes(self):
        raw = (2984, 731, 1525, 2100)
        failures, result = [], {}

        class ReadOnlyBus:
            def __init__(self, port):
                self.closed = False
                result["bus"] = self

            def feedback(self, ident):
                return dict(raw=raw[ident-1], load=0, voltage=12.2, temperature=34)

            def read(self, ident, address, count):
                if (address, count) != (40, 1):
                    raise AssertionError("Unexpected register read")
                return b"\x01"

            def write(self, *args):
                failures.append("Unexpected motor write")
                raise AssertionError(failures[-1])

            position = goal = write

            def close(self):
                self.closed = True

        real_root = tk.Tk

        class TestRoot(real_root):
            def __init__(self):
                super().__init__()
                self.attributes("-alpha", 0)

            def report_callback_exception(self, exc, value, traceback):
                failures.append(str(value))

            def mainloop(self):
                stage, deadline = 0, time.monotonic()+5

                def descendants(widget):
                    yield widget
                    for child in widget.winfo_children():
                        yield from descendants(child)

                def close():
                    self.tk.call(self.protocol("WM_DELETE_WINDOW"))

                def step():
                    nonlocal stage
                    widgets = list(descendants(self))
                    buttons = {str(w.cget("text")): w for w in widgets if isinstance(w, ttk.Button)}
                    text = next(w for w in widgets if isinstance(w, tk.Text))
                    start = buttons["START MOVING toward red pose"]
                    if time.monotonic() > deadline:
                        failures.append("Timed out waiting for live pose preview")
                        close()
                        return
                    if stage == 0:
                        self.update_idletasks()
                        result["root_height"] = self.winfo_height()
                        result["button_layout"] = []
                        for label, w in buttons.items():
                            ancestor = w.master
                            while ancestor is not None and not isinstance(ancestor, workspace_app.ScrollPanel):
                                ancestor = ancestor.master
                            if ancestor is not None:
                                fraction = max(0, w.winfo_rooty()-ancestor.content.winfo_rooty()-10)/max(1, ancestor.content.winfo_height())
                                ancestor.canvas.yview_moveto(fraction)
                                self.update_idletasks()
                            result["button_layout"].append((label, w.winfo_rooty()-self.winfo_rooty(), w.winfo_height(), w.winfo_ismapped()))
                            if ancestor is not None:
                                ancestor.canvas.yview_moveto(0)
                                self.update_idletasks()
                        buttons["COPY LIVE BEAM: target + angles + height"].invoke()
                        stage = 1
                    elif stage == 1 and "table_hit_mm" in text.get("1.0", "end"):
                        buttons["CALCULATE IK + SIMULATE (no motion)"].invoke()
                        stage = 2
                    elif stage == 2 and str(start.cget("state")) == "normal":
                        result["plan"] = json.loads(text.get("1.0", "end"))
                        close()
                        return
                    self.after(30, step)

                self.after(250, step)
                # Last resort keeps a callback failure from leaving a test window.
                self.after(7000, self.destroy)
                super().mainloop()

        previous = Path.cwd()
        with tempfile.TemporaryDirectory() as directory:
            try:
                os.chdir(directory)
                with patch.object(workspace_app, "ServoBus", ReadOnlyBus), \
                     patch.object(tk, "Tk", TestRoot), \
                     patch("sys.argv", ["workspace_app", "--port", "TEST"]):
                    workspace_app.main()
            finally:
                os.chdir(previous)
        self.assertEqual(failures, [])
        self.assertTrue(result["bus"].closed)
        self.assertEqual(result["plan"]["end"], list(raw))
        self.assertTrue(result["plan"]["height_automatic"])
        self.assertFalse(result["plan"]["angles_adjusted"])
        self.assertLess(result["plan"]["rounded_spot_error_mm"], 1e-6)
        for label, y, height, mapped in result["button_layout"]:
            self.assertTrue(mapped, f"Hidden control: {label}")
            self.assertGreater(height, 10, f"Clipped control: {label}")
            self.assertLessEqual(y+height, result["root_height"], f"Control below window: {label}")


if __name__ == "__main__":
    unittest.main()
