"""Interactive projected 3D skeleton. Drawing and view controls never move motors."""
import math
import time
import tkinter as tk
from tkinter import ttk


def project(point, azimuth, elevation):
    """Orthographic screen-plane coordinates, in mm; angles in degrees."""
    a, e = math.radians(azimuth), math.radians(elevation)
    x, y, z = point
    return (-math.sin(a)*x + math.cos(a)*y,
            -math.sin(e)*math.cos(a)*x - math.sin(e)*math.sin(a)*y + math.cos(e)*z)


def unproject_table(u, v, azimuth, elevation, z=0.):
    a, e = math.radians(azimuth), math.radians(elevation)
    determinant = math.sin(e)
    if abs(determinant) < 1e-4:
        raise ValueError("Choose Top or 3D view to select a table point")
    v -= math.cos(e)*z
    return ((-math.sin(e)*math.sin(a)*u-math.cos(a)*v)/determinant,
            (math.sin(e)*math.cos(a)*u-math.sin(a)*v)/determinant, z)


class ArmView(ttk.Frame):
    def __init__(self, parent, arm):
        super().__init__(parent)
        self.arm = arm
        self.raw = self.goal_raw = None
        self.last_read = None
        self.error = None
        self.azimuth, self.elevation, self.zoom = -65, 25, 1.0
        self.drag = None
        self.press = None
        self.dragged = False
        self.on_target = None
        self.target = None
        self.safety = None
        self.workspace_points = []
        self.calibration_points = {}
        self.calibration_origin = None
        self.calibration_test = None
        self.index_finger = None
        self.tracking_surface = None
        self._draw_job = None
        self._background_key = self._scene_key = None
        self._workspace_version = 0
        self.show_workspace = tk.BooleanVar(value=False)
        toolbar = ttk.Frame(self)
        toolbar.pack(fill="x")
        ttk.Label(toolbar, text="LIVE 3D ARM", font=("Arial", 12, "bold")).pack(side="left", padx=8)
        ttk.Checkbutton(toolbar, text='Workspace dots', variable=self.show_workspace,
                        command=self.draw).pack(side='left', padx=4)
        for label, az, el in (("3D", -65, 25), ("Side", -90, 0), ("Top", -90, 90)):
            ttk.Button(toolbar, text=label, width=5,
                       command=lambda a=az, e=el: self.set_view(a, e)).pack(side="right", padx=2)
        self.canvas = tk.Canvas(self, background="#111923", highlightthickness=0, width=620, height=560)
        self.canvas.pack(fill="both", expand=True)
        self.canvas.bind("<Configure>", lambda e: self.draw())
        self.canvas.bind("<ButtonPress-1>", self.press_mouse)
        self.canvas.bind("<ButtonRelease-1>", self.release_mouse)
        self.canvas.bind("<B1-Motion>", self.orbit)
        self.canvas.bind("<MouseWheel>", self.wheel)
        ttk.Label(self, text="Drag to orbit | Wheel to zoom | View controls do not move the arm.").pack(pady=5)
        self._refresh_job = self.after(100, self.refresh)

    def set_safety(self, safety, points=()):
        self.safety = safety
        self.workspace_points = list(points)
        self._workspace_version += 1
        self.draw()

    def set_target(self, point):
        self.target = point
        self.draw()

    def set_tracking_surface(self, surface):
        self.tracking_surface = surface
        self.draw()

    def set_calibration(self, points, origin=None):
        self.calibration_points = dict(points)
        self.calibration_origin = origin
        self.calibration_test = None
        self.draw()

    def set_calibration_test(self, ray):
        self.calibration_test = ray
        self.draw()

    def set_index_finger(self, ray):
        self.index_finger = ray
        self.draw()

    def screen_metrics(self):
        width = max(self.canvas.winfo_width(), 200)
        height = max(self.canvas.winfo_height(), 200)
        return width, height, min(width/850, height/650)*self.zoom

    def press_mouse(self, event):
        self.drag = self.press = (event.x, event.y)
        self.dragged = False

    def release_mouse(self, event):
        if self.press and not self.dragged and self.on_target:
            width, height, scale = self.screen_metrics()
            try:
                point = unproject_table((event.x-width*.48)/scale,
                                        (height*.68-event.y)/scale,
                                        self.azimuth, self.elevation,
                                        self.safety.table_z if self.safety else 0.)
                self.on_target(point)
            except ValueError as exc:
                self.mark_fault(str(exc))
        self.drag = self.press = None

    def set_view(self, az, el):
        self.azimuth, self.elevation = az, el
        self.draw()

    def orbit(self, event):
        if self.drag:
            if self.press and math.dist((event.x, event.y), self.press) >= 4:
                self.dragged = True
            if not self.dragged:
                return
            dx, dy = event.x-self.drag[0], event.y-self.drag[1]
            self.azimuth += dx * .5
            self.elevation = max(-10, min(90, self.elevation+dy*.5))
            self.drag = (event.x, event.y)
            self.draw()

    def wheel(self, event):
        self.zoom = max(.4, min(4., self.zoom * (1.1 if event.delta > 0 else 1/1.1)))
        self.draw()

    def set_raw(self, raw):
        self.arm.raw_to_angles(raw, enforce_limits=False)
        self.raw = tuple(raw)
        self.last_read = time.monotonic()
        self.error = None
        self.draw()

    def set_goal(self, raw=None):
        self.goal_raw = tuple(raw) if raw is not None else None
        self.draw()

    def mark_fault(self, message):
        self.error = message
        self.draw()

    def refresh(self):
        self.draw()
        self._refresh_job = self.after(100, self.refresh)

    def destroy(self):
        for job in (self._draw_job, self._refresh_job):
            if job is not None:
                self.after_cancel(job)
        super().destroy()

    def draw(self):
        # Encoder, detector and UI updates often arrive in the same tick.
        # Coalesce them instead of rebuilding hundreds of canvas items repeatedly.
        if self._draw_job is None and self.winfo_exists():
            self._draw_job = self.after_idle(self._draw_pending)

    def _draw_pending(self):
        self._draw_job = None
        self._render()

    def _render(self):
        c = self.canvas
        width, height, scale = self.screen_metrics()
        stale = self.last_read is None or time.monotonic()-self.last_read > 1 or self.error is not None
        finger_fresh = bool(self.index_finger and time.monotonic()-self.index_finger['captured_at'] <= .8)
        background = (width, height, scale, self.azimuth, self.elevation,
                      self.show_workspace.get(), self._workspace_version, self.tracking_surface)
        scene = (background, self.arm, self.safety, self.raw, self.goal_raw, self.target,
                 self.error, stale, self.calibration_points, self.calibration_origin,
                 self.calibration_test, self.index_finger, finger_fresh)
        if scene == self._scene_key:
            return
        self._scene_key = scene
        c.delete('dynamic')

        def xy(p):
            u, v = project(p, self.azimuth, self.elevation)
            return width*.48 + scale*u, height*.68 - scale*v

        def line(a, b, color, thickness=1, **kwargs):
            c.create_line(*xy(a), *xy(b), fill=color, width=thickness, **kwargs)

        if background != self._background_key:
            c.delete('background')
            for value in range(-400, 401, 100):
                line((-400, value, 0), (400, value, 0), '#263444', tags='background')
                line((value, -400, 0), (value, 400, 0), '#263444', tags='background')
            if self.show_workspace.get():
                # Display-only samples; motor safety always uses the full model.
                step = max(1, math.ceil(len(self.workspace_points)/150))
                for p in self.workspace_points[::step]:
                    x, y = xy(p)
                    c.create_oval(x-1, y-1, x+1, y+1, fill='#36546c', outline='', tags='background')
            if self.tracking_surface is not None:
                surface = self.tracking_surface

                def curve(points, color, dash=None):
                    c.create_line(*(v for point in points for v in xy(point)),
                                  fill=color, dash=dash, tags='background')

                for az in (0., math.pi/3, 2*math.pi/3):
                    r = surface.sphere_radius
                    curve(((r*math.cos(t)*math.cos(az), r*math.cos(t)*math.sin(az),
                            surface.table_z+r*math.sin(t))
                           for t in (math.pi*i/24 for i in range(25))), '#51667e', (3, 5))
                for r, color, dash in ((surface.sphere_radius, '#51667e', (3, 5)),
                                       (surface.table_radius, '#4b9caa', None)):
                    curve(((r*math.cos(t), r*math.sin(t), surface.table_z)
                           for t in (math.tau*i/48 for i in range(49))), color, dash)
            self._background_key = background
            c.tag_lower('background')
        if finger_fresh:
            point = self.index_finger['point_mm']
            line(self.index_finger['origin_mm'], point, '#ff92ed', 2, dash=(4, 4))
            x, y = xy(point)
            c.create_oval(x-7, y-7, x+7, y+7, fill='#ff92ed', outline='white', width=2)
            surface = self.index_finger.get('surface', 'table')
            label = {'fist': 'Fist center', 'open_palm': 'Open palm center',
                     'victory': 'V sign'}.get(self.index_finger.get('gesture'), 'Index tip')
            c.create_text(x+12, y-15, text=f'{label} ({surface}): {point[0]:.1f}, {point[1]:.1f}, {point[2]:.1f} mm',
                          fill='#ff92ed', anchor='w')
        for label, point in self.calibration_points.items():
            x, y = xy(point)
            c.create_oval(x-5, y-5, x+5, y+5, fill='#cc98ff', outline='white')
            c.create_text(x+9, y-10, text=f'{label} ({point[0]:.1f}, {point[1]:.1f})', fill='#dfbbff', anchor='w')
            if self.calibration_origin is not None:
                line(self.calibration_origin, point, '#82649f', 1, dash=(3, 5))
        if self.calibration_test and self.calibration_origin is not None:
            point = self.calibration_test['point_mm']
            baseline = self.calibration_test.get('baseline_point_mm')
            if baseline is not None:
                bx, by = xy(baseline)
                c.create_rectangle(bx-5, by-5, bx+5, by+5, outline='#ffe268', width=2)
                c.create_text(bx+10, by-10, text='Baseline', fill='#ffe268', anchor='w')
                line(baseline, point, '#ffbb77', 2)
            line(self.calibration_test.get('origin_mm', self.calibration_origin), point, '#00eaff', 2, dash=(6, 3))
            x, y = xy(point)
            c.create_oval(x-5, y-5, x+5, y+5, fill='#00eaff')
            c.create_text(x+10, y+8, text='Calibration test', fill='#00eaff', anchor='nw')
        if self.target is not None:
            x, y = xy(self.target)
            c.create_oval(x-6, y-6, x+6, y+6, fill="#ffe268", outline="#fff9bf", width=2)
            c.create_text(x+10, y+10, text=f"Target ({self.target[0]:.0f}, {self.target[1]:.0f}, {self.target[2]:.0f})",
                          fill="#ffe268", anchor="nw")
        for endpoint, color, label in (((100, 0, 0), "#ff7f7f", "+X"),
                                       ((0, 100, 0), "#8edb82", "+Y"),
                                       ((0, 0, 100), "#7caaff", "+Z")):
            line((0, 0, 0), endpoint, color, 2, arrow="last")
            x, y = xy(endpoint)
            c.create_text(x+12, y, text=label, fill=color)
        state = "WAITING FOR SERVO FEEDBACK" if self.raw is None else (
            "STALE / FAULT: last known pose" if stale else "LIVE: measured servo positions")
        c.create_text(15, 18, text=state, fill="#ffb85c" if stale else "#74e5b1", anchor="nw", font=("Arial", 11, "bold"))
        c.create_text(15, 43, text="Green: encoder pose | Red: IK goal | Yellow: target\n"
                      "Grid: 100 mm | Teal ring: table limit | Dashed arcs: sphere",
                      fill="#afc1d5", anchor="nw")

        def chain(raw, color, ghost=False):
            angles = self.arm.raw_to_angles(raw, enforce_limits=ghost)
            points = self.arm.joint_points(angles)
            for a, b in zip(points, points[1:]):
                line(a, b, color, 3 if ghost else 6, dash=(6, 5) if ghost else ())
            if not ghost:
                for point, label in zip(points, ("ID1 / base", "ID2", "ID3", "ID4", "Camera / ring")):
                    x, y = xy(point)
                    c.create_oval(x-5, y-5, x+5, y+5, fill=color, outline="#ecf4ff")
                    c.create_text(x+10, y-12, text=label, fill="#ecf4ff", anchor="w")
                pose = self.arm.forward(angles)
                tip = points[-1]
                beam_end = tuple(p+70*d for p, d in zip(tip, pose["direction"]))
                line(tip, beam_end, "#ffe380", 2, arrow="last")
                p = pose["position_mm"]
                info = ("Joint angles (deg): " + "  ".join(f"{q:+.2f}" for q in angles)
                        + "\nRaw: " + "  ".join(str(v) for v in raw)
                        + f"\nModel camera XYZ (mm): {p[0]:.1f}, {p[1]:.1f}, {p[2]:.1f}"
                        + f"\nHead elevation: {pose['pitch_deg']:+.2f} deg")
                d = pose["direction"]
                beam_tilt = math.degrees(math.atan2(-d[2], math.hypot(*d[:2])))
                beam_azimuth = math.degrees(math.atan2(d[1], d[0]))
                info += f"\nWorld beam: down tilt {beam_tilt:.2f} deg, azimuth {beam_azimuth:.2f} deg"
                table_z = self.safety.table_z if self.safety else 0.
                if d[2] < -1e-6 and p[2] > table_z:
                    distance = (table_z-p[2])/d[2]
                    hit = tuple(a+distance*b for a, b in zip(p, d))
                    info += f"\nTable hit XY (mm): {hit[0]:.2f}, {hit[1]:.2f}"
                c.create_text(15, height-15, text=info, fill="#e1ebf5", anchor="sw", font=("Consolas", 10))
            if self.target is not None:
                pose = self.arm.forward(angles)
                tip, direction = pose["position_mm"], pose["direction"]
                if direction[2] < -1e-6:
                    table_z = self.safety.table_z if self.safety else 0.
                    distance = (table_z-tip[2])/direction[2]
                    if 0 < distance < 2000:
                        hit = tuple(p+distance*d for p, d in zip(tip, direction))
                        line(tip, hit, '#ffda66' if ghost else color, 3 if ghost else 2,
                             dash=(4, 4), arrow='last' if ghost else 'none')
                        if ghost:
                            sx, sy = xy(tip)
                            c.create_oval(sx-5, sy-5, sx+5, sy+5, fill=color, outline='white')
                            c.create_text(sx+10, sy-12, text=f'IK camera ({tip[0]:.1f}, {tip[1]:.1f}, {tip[2]:.1f})',
                                          fill='#ff939b', anchor='w')
                            mx, my = xy(tuple((a+b)/2 for a, b in zip(tip, hit)))
                            c.create_text(mx+10, my, text='Light → target', fill='#ffda66', anchor='w')
                        x, y = xy(hit)
                        c.create_oval(x-3, y-3, x+3, y+3, fill=color, outline="")

        if self.goal_raw is not None:
            chain(self.goal_raw, "#ff666f", True)
        if self.raw is not None:
            warning = None
            if self.safety:
                try:
                    self.safety.check_raw(self.raw)
                except ValueError as exc:
                    warning = str(exc)
            chain(self.raw, "#ff666f" if warning else ("#d4a269" if stale else "#62dcb6"))
            if warning:
                c.create_text(15, 76, text="SAFETY: " + warning, fill="#ff9393", anchor="nw", width=width-30)
            if not warning:
                try:
                    self.arm.raw_to_angles(self.raw)
                except ValueError as exc:
                    c.create_text(15, 76, text=str(exc), fill='#ff9393', anchor='nw', width=width-30)
        if self.error:
            c.create_text(15, 90, text=str(self.error), fill="#ff9393", width=width-30, anchor="nw")
        c.addtag_all('dynamic')
        c.dtag('background', 'dynamic')
