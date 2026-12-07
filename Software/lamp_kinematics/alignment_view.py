"""Read-only camera/encoder alignment wizard; never opens the motor port."""
from collections import deque
from datetime import datetime
import io
import json
from pathlib import Path
import queue
import threading
import time
import tkinter as tk
from tkinter import filedialog, ttk
import urllib.request

from PIL import Image, ImageTk

from .camera_calibration import (arm_signature, canvas_to_image, fit_mapping,
                                  camera_geometry, fitted_camera_parameters, image_to_canvas,
                                  moving_camera_ray, reference_ray, validate_quad)
from .finger_tracking import project_fingertip


def target_label(ray):
    if ray.get('gesture') == 'thumb_up':
        return 'Thumbs up'
    if ray.get('gesture') == 'thumb_down':
        return 'Thumbs down'
    if ray.get('gesture') == 'victory':
        return 'V sign'
    return 'Index tip (optical flow)' if ray['source'] == 'optical_flow' else 'Index tip'


class AlignmentWindow:
    def __init__(self, parent, arm, table_z, request_sample, on_points, on_test_point, stop_callback=None, on_finger=None):
        self.arm, self.table_z = arm, table_z
        self.request_sample, self.on_points, self.on_test_point = request_sample, on_points, on_test_point
        self.on_finger = on_finger or (lambda ray: None)
        self.finger_ray = None
        self.tracking_surface = None
        self.surface_mode = None
        self.window = tk.Toplevel(parent)
        self.window.title('Lamp — four-mark camera alignment')
        self.window.geometry(f'1180x790+{640 if parent.winfo_screenwidth() >= 1820 else 0}+30')
        self.window.protocol('WM_DELETE_WINDOW', self.hide)
        self.closed = threading.Event()
        self.network = queue.Queue(maxsize=2)
        self.thread = None
        self.latest = self.reference = self.photo = None
        self.frame_meta, self.latest_at = {}, 0.
        self.last_frame_id, self.frame_changed_at = None, 0.
        self.samples = deque(maxlen=24)
        self.pending = None
        self.session = None
        self.directory = None
        self.display_mode = 'live'
        self.baseline = None
        self.last_click = None
        self.url = tk.StringVar(value='http://127.0.0.1:8765/frame.jpg')
        self.status = tk.StringVar(value='Connect camera, hold the arm still, then capture the reference image.')
        self.live_hit = tk.StringVar(value='Waiting for encoder feedback...')
        self.point_info = [tk.StringVar(value=f'P{i+1}: not recorded') for i in range(4)]
        self.test_info = tk.StringVar(value='Four-point fit needs an independent fifth-point accuracy check.')
        self.track_finger = tk.BooleanVar(value=True)
        self.finger_info = tk.StringVar(value='Index tip: waiting for camera')
        top = ttk.Frame(self.window, padding=6)
        top.pack(fill='x')
        ttk.Label(top, text='Camera URL').pack(side='left')
        ttk.Entry(top, textvariable=self.url, width=50).pack(side='left', padx=5)
        ttk.Button(top, text='Connect camera', command=self.connect).pack(side='left', padx=4)
        ttk.Button(top, text='Pause preview', command=self.pause).pack(side='left')
        ttk.Checkbutton(top, text='Plot index tip', variable=self.track_finger,
                        command=self.update_finger).pack(side='left', padx=8)
        if stop_callback:
            tk.Button(top, text='STOP / HOLD', command=stop_callback, bg='#bd1825', fg='white',
                      font=('Arial', 12, 'bold')).pack(side='right', padx=6)
        body = ttk.Panedwindow(self.window, orient='horizontal')
        body.pack(fill='both', expand=True)
        image_area = ttk.Frame(body)
        tools = ttk.Frame(body, padding=10)
        body.add(image_area, weight=3)
        body.add(tools, weight=2)
        self.mode_label = ttk.Label(image_area, text='LIVE — center crosshair', font=('Arial', 12, 'bold'))
        self.mode_label.pack(pady=5)
        self.canvas = tk.Canvas(image_area, width=640, height=480, bg='#111923', highlightthickness=0)
        self.canvas.pack(fill='both', expand=True)
        self.canvas.bind('<Configure>', lambda e: self.draw())
        self.canvas.bind('<Button-1>', self.click)
        ttk.Label(tools, text='FOUR-MARK ALIGNMENT', font=('Arial', 13, 'bold')).pack(anchor='w', pady=8)
        ttk.Label(tools, text='1. Show all four table marks in one camera view.\n'
                  '2. Capture reference; click P1–P4 around the perimeter.\n'
                  '3. Use motor controls to center the crosshair on each mark.\n'
                  '4. Record P1–P4, then fit the mapping.', wraplength=390).pack(anchor='w', pady=8)
        ttk.Button(tools, text='1. CAPTURE REFERENCE IMAGE + POSE', command=lambda: self.sample('reference')).pack(fill='x', pady=5)
        row = ttk.Frame(tools)
        row.pack(fill='x', pady=5)
        ttk.Button(row, text='Live / crosshair', command=lambda: self.mode('live')).pack(side='left', padx=2)
        ttk.Button(row, text='Reference / marks', command=lambda: self.mode('reference')).pack(side='left', padx=2)
        ttk.Button(tools, text='Undo last reference click', command=self.undo).pack(fill='x', pady=4)
        for i in range(4):
            ttk.Button(tools, text=f'RECORD P{i+1} — mark centered on crosshair',
                       command=lambda index=i: self.sample('point', index)).pack(fill='x', pady=(9, 1))
            ttk.Label(tools, textvariable=self.point_info[i], wraplength=390).pack(anchor='w')
        ttk.Button(tools, text='FIT + SAVE PIXEL → TABLE MAPPING', command=self.fit).pack(fill='x', pady=12)
        ttk.Button(tools, text='Load saved alignment', command=self.load).pack(fill='x', pady=3)
        ttk.Button(image_area, text='NEW COMPARISON — next click sets baseline', command=self.new_comparison).pack(fill='x', pady=4)
        ttk.Label(tools, textvariable=self.live_hit, wraplength=390, foreground='#187a64').pack(anchor='w', pady=9)
        ttk.Label(image_area, textvariable=self.test_info, wraplength=650, padding=7).pack(fill='x')
        ttk.Label(image_area, textvariable=self.finger_info, wraplength=650,
                  foreground='#a32e87', padding=5).pack(fill='x')
        ttk.Label(self.window, textvariable=self.status, wraplength=1140, padding=8).pack(fill='x')
        self.window.after(80, self.poll)
        self.connect()

    def hide(self):
        self.pause()
        self.window.withdraw()

    def show(self):
        self.window.deiconify()
        self.window.lift()
        self.connect()

    def reset_for_home(self, arm, reason='HOME'):
        if self.session and (self.session.get('pixel_to_head_ray') or self.session.get('homography')):
            try:
                data = self.session if self.session.get('pixel_to_head_ray') else fitted_camera_parameters(self.session, self.arm)
                if json.dumps(data['geometry'], sort_keys=True) != json.dumps(camera_geometry(arm), sort_keys=True):
                    raise ValueError('Camera geometry changed')
                self.session, self.arm = data, arm
                self.reference = None
                self.pending = self.baseline = self.last_click = None
                self.samples.clear()
                self.on_finger(None)
                self.save()
                self.refresh_points()
                self.mode('live')
                self.status.set(f'{reason} updated. Fitted camera parameters retained; table points discarded. Check the live fingertip projection.')
                return True
            except (ValueError, OSError, KeyError) as exc:
                self.status.set(f'Camera mapping could not be retained: {exc}')
        self.arm = arm
        self.session = self.reference = self.directory = self.pending = None
        self.samples.clear()
        self.baseline = self.last_click = None
        self.on_points({}, None)
        for i, value in enumerate(self.point_info):
            value.set(f'P{i+1}: not recorded')
        self.mode('live')
        self.status.set('HOME reference changed. Saved files are retained; capture a new camera reference and survey.')
        return False

    def pause(self):
        self.closed.set()
        self.status.set('Preview paused. The Pi camera idles when preview requests stop.')

    def connect(self):
        self.mode('live')
        if self.thread and self.thread.is_alive() and not self.closed.is_set():
            return
        old = self.closed
        old.set()
        self.closed = threading.Event()
        stopped = self.closed
        url = self.url.get().strip()
        if not url.startswith(('http://', 'https://')):
            self.status.set('Enter an HTTP camera frame URL.')
            return
        def fetch():
            last_error = None
            while not stopped.is_set():
                try:
                    started = time.monotonic()
                    with urllib.request.urlopen(url, timeout=2) as response:
                        data = response.read(4_000_001)
                        if len(data) > 4_000_000:
                            raise ValueError('Camera frame is too large')
                        with Image.open(io.BytesIO(data)) as source:
                            frame = source.convert('RGB')
                        meta = {key: response.headers.get(key) for key in (
                            'X-Frame-Id', 'X-Rotation-Deg', 'X-Lens-Position', 'X-Autofocus', 'X-Sensor-Timestamp-Ns',
                            'X-Index-Fingertip', 'X-Capture-Age-Ms')}
                        meta['source_url'] = url
                    finished = time.monotonic()
                    try:
                        age = float(meta['X-Capture-Age-Ms'])/1000
                        meta['captured_at'] = (started+finished)/2-age if age >= 0 and finished-started < .4 else 0.
                    except (ValueError, TypeError):
                        meta['captured_at'] = 0.
                    event = ('frame', frame, meta, time.monotonic())
                    last_error = None
                except Exception as exc:
                    if str(exc) == last_error:
                        stopped.wait(.5)
                        continue
                    last_error = str(exc)
                    event = ('error', str(exc))
                if stopped.is_set():
                    break
                try:
                    self.network.put_nowait(event)
                except queue.Full:
                    try:
                        self.network.get_nowait()
                    except queue.Empty:
                        pass
                    self.network.put_nowait(event)
                stopped.wait(.15)
        self.thread = threading.Thread(target=fetch, daemon=True)
        self.thread.start()
        self.status.set('Connecting camera...')

    def update_motors(self, rows):
        if len(rows) != 4 or any('raw' not in r for r in rows):
            return
        raw = tuple(r['raw'] for r in rows)
        self.samples.append((rows[0].get('sample_at_monotonic', time.monotonic()), raw))
        from .planning import table_observation
        try:
            live = table_observation(self.arm, raw, self.table_z, enforce_limits=False)
            p = live['table_hit_mm']
            self.live_hit.set(f'Live center ray → table X {p[0]:.2f}, Y {p[1]:.2f} mm' if p else
                              'Live center ray does not intersect the table in front of the camera.')
        except ValueError as exc:
            self.live_hit.set(str(exc))

    def still_raw(self):
        now = time.monotonic()
        recent = [(t, r) for t, r in self.samples if now-t < .9]
        if len(recent) < 4 or now-recent[-1][0] > .45 or recent[-1][0]-recent[0][0] < .5:
            raise ValueError('Wait for at least half a second of fresh motor feedback.')
        lifted = [self.arm.continuous_raw(r) for _, r in recent]
        if any(max(r[i] for r in lifted)-min(r[i] for r in lifted) > 2 for i in range(4)):
            raise ValueError('The arm is still moving. Center the mark and let it settle before recording.')
        return recent[-1][1]

    def update_finger(self):
        ray = None
        try:
            if not self.track_finger.get() or self.display_mode != 'live' or self.closed.is_set():
                raise ValueError('Index plotting paused')
            if self.latest is None:
                raise ValueError('Waiting for camera')
            detection = json.loads(self.frame_meta.get('X-Index-Fingertip') or '{}')
            ray = project_fingertip(self.session, self.arm, list(self.samples), detection,
                                   self.latest.size, self.frame_meta.get('X-Rotation-Deg'),
                                   self.frame_meta.get('captured_at', 0.), time.monotonic(),
                                   surface=self.tracking_surface, surface_mode=self.surface_mode)
            p = ray['point_mm']
            ray['source'] = detection.get('source', 'landmark')
            label = target_label(ray)
            if p is None:
                self.finger_info.set(f"{label} visible · ray misses the {ray['surface']}.")
            else:
                self.finger_info.set(f"{label} on {ray['surface']}: X {p[0]:.1f}, Y {p[1]:.1f}, Z {p[2]:.1f} mm (estimated).")
        except (ValueError, TypeError, KeyError, OverflowError) as exc:
            self.finger_info.set(f'Index tip: {exc}')
        changed = self.finger_ray != ray
        self.finger_ray = ray
        if changed:
            self.on_finger(ray)
        return changed

    def sample(self, kind, index=None):
        try:
            if self.pending:
                raise ValueError('A pose read is already pending.')
            if self.latest is None or time.monotonic()-self.latest_at > .8 or time.monotonic()-self.frame_changed_at > 2:
                raise ValueError('A fresh live camera frame is required. Connect the camera first.')
            if kind == 'point':
                if not self.session or len(self.session.get('pixels', [])) != 4:
                    raise ValueError('Capture a reference image and click all four marks first.')
                if self.display_mode != 'live':
                    raise ValueError('Switch to Live / crosshair before centering and recording a mark.')
                if list(self.latest.size) != self.session['image_size']:
                    raise ValueError('Camera resolution changed; capture a new reference.')
            raw = self.still_raw()
            token = time.time_ns()
            self.pending = {'request_id': token, 'kind': kind, 'index': index, 'expected_raw': raw,
                            'image': self.latest.copy(), 'camera': dict(self.frame_meta), 'at': time.monotonic()}
            request = {k: self.pending[k] for k in ('request_id', 'kind', 'index', 'expected_raw')}
            if not self.request_sample(request):
                self.pending = None
                return
            self.status.set('Reading the stationary arm pose. No motor commands are sent.')
        except ValueError as exc:
            self.status.set(str(exc))

    def receive_sample(self, value):
        pending = self.pending
        if not pending or value['request']['request_id'] != pending['request_id']:
            return
        self.pending = None
        try:
            if time.monotonic()-pending['at'] > 1 or max(map(abs, self.arm.raw_deltas(value['raw'], pending['expected_raw']))) > 2:
                raise ValueError('Pose/image sample became stale or the arm moved; record again.')
            if pending['kind'] == 'test':
                ray = moving_camera_ray(self.session, self.arm, value['raw'], pending['pixel'])
                self.record_test(ray, pending['pixel'], value['raw'], pending['camera'], pending['image'], view='live')
                return
            elif pending['kind'] == 'reference':
                self.reference = pending['image']
                stamp = datetime.now().strftime('%Y%m%d-%H%M%S-%f')
                self.directory = Path('captures/camera-alignment')/stamp
                self.directory.mkdir(parents=True, exist_ok=True)
                self.reference.save(self.directory/'reference.png')
                self.session = {'version': 1, 'kind': 'fixed_pose_planar_survey',
                                'created_unix': time.time(), 'arm': arm_signature(self.arm),
                                'table_z': self.table_z, 'image_size': list(self.reference.size),
                                'reference_image': 'reference.png', 'reference_raw': list(value['raw']),
                                'reference_pose': value['pose'], 'camera': pending['camera'],
                                'pixels': [], 'survey': [None]*4, 'homography': None,
                                'note': 'Fixed reference pose; uncorrected lens distortion. Image center is assumed optical center.'}
                self.baseline = self.last_click = None
                self.mode('reference')
                self.status.set('Reference frozen. Click P1, P2, P3, P4 around the perimeter in order.')
                self.on_points({}, None)
            else:
                hit = value['pose']['table_hit_mm']
                if hit is None or value['pose']['direction'][2] >= -.001:
                    raise ValueError('Aim downward at the selected table mark before recording.')
                i = pending['index']
                record = {'raw': list(value['raw']), 'pose': value['pose'],
                          'table_point_mm': list(hit), 'time_unix': time.time(), 'camera': pending['camera'],
                          'aim_image': f'point-{i+1}.png'}
                pending['image'].save(self.directory/record['aim_image'])
                self.session['survey'][i] = record
                self.session['homography'] = None
                self.status.set(f'P{i+1} recorded at X {hit[0]:.2f}, Y {hit[1]:.2f} mm. Partial session saved.')
            self.save()
            self.refresh_points()
            self.draw()
        except (ValueError, OSError) as exc:
            self.status.set(str(exc))

    def mode(self, mode):
        if mode == 'reference' and self.reference is None:
            self.status.set('Capture the reference image first.')
            return
        self.display_mode = mode
        self.mode_label.config(text='LIVE — aim using the center crosshair' if mode == 'live' else
                               'FROZEN REFERENCE — click Live / crosshair for updating video')
        self.draw()

    def click(self, event):
        image = self.reference if self.display_mode == 'reference' else self.latest
        if not image:
            return
        try:
            pixel = canvas_to_image((event.x, event.y), image.size,
                                    (self.canvas.winfo_width(), self.canvas.winfo_height()))
            if self.display_mode == 'reference' and self.session and len(self.session['pixels']) < 4:
                self.session['pixels'].append(list(pixel))
                if len(self.session['pixels']) == 4:
                    try:
                        validate_quad(self.session['pixels'])
                    except ValueError:
                        self.session['pixels'].pop()
                        raise
                    self.status.set('Four reference pixels saved. Center LIVE crosshair on P1, then Record P1.')
                    self.mode('live')
                else:
                    self.status.set(f'P{len(self.session["pixels"])} pixel saved. Click P{len(self.session["pixels"])+1}.')
                self.save()
                self.refresh_points()
                self.draw()
            elif self.session and (self.session.get('homography') or self.session.get('pixel_to_head_ray')):
                if self.display_mode == 'live':
                    if self.pending:
                        raise ValueError('Wait for the pending camera pose read.')
                    if time.monotonic()-self.latest_at > .8 or time.monotonic()-self.frame_changed_at > 2:
                        raise ValueError('Wait for fresh live camera frames before testing.')
                    raw = self.still_raw()
                    if list(image.size) != self.session['image_size'] or self.frame_meta.get('X-Rotation-Deg') != self.session['camera'].get('X-Rotation-Deg'):
                        raise ValueError('Camera size/rotation changed; use the frozen reference or recalibrate.')
                    token = time.time_ns()
                    self.pending = {'request_id': token, 'kind': 'test', 'index': None,
                                    'expected_raw': raw, 'pixel': list(pixel), 'image': image.copy(),
                                    'camera': dict(self.frame_meta), 'at': time.monotonic()}
                    request = {k: self.pending[k] for k in ('request_id', 'kind', 'index', 'expected_raw')}
                    if not self.request_sample(request):
                        self.pending = None
                    else:
                        self.status.set('Reading current motor pose to project this clicked pixel. No movement is commanded.')
                    return
                ray = reference_ray(self.session['homography'], pixel,
                                    self.session['reference_pose']['position_mm'], self.table_z)
                self.record_test(ray, pixel, self.session['reference_raw'], self.session['camera'], image)
        except (ValueError, OSError) as exc:
            self.status.set(str(exc))

    def undo(self):
        if self.session and self.session.get('pixels'):
            self.session['pixels'].pop()
            self.session['homography'] = None
            self.mode('reference')
            self.save()
            self.refresh_points()
            self.draw()

    def new_comparison(self):
        self.baseline = None
        self.last_click = None
        self.on_test_point(None)
        self.mode('live')
        if self.closed.is_set():
            self.connect()
        if self.session:
            self.session['test_baseline'] = None
            self.save()
        self.test_info.set('Click one stationary physical point to set the baseline. Move the camera, then click that SAME point in Live view.')

    def record_test(self, ray, pixel, raw, camera, image, view=None):
        p = ray['point_mm']
        try:
            changed_focus = abs(float(camera.get('X-Lens-Position'))-float(self.session['camera'].get('X-Lens-Position'))) > .1
        except (TypeError, ValueError):
            changed_focus = False
        tests = self.session.setdefault('click_tests', [])
        record = {'time_unix': time.time(), 'pixel': list(pixel), 'raw': list(raw),
                  'ray': ray, 'camera': camera, 'view': view or self.display_mode,
                  'focus_changed_from_reference': changed_focus}
        image_name = f'click-test-{len(tests)+1:04d}-{time.time_ns()}.png'
        image.save(self.directory/image_name)
        record['image'] = image_name
        if self.baseline is None:
            self.baseline = record
            self.session['test_baseline'] = record
            message = f'Baseline: X {p[0]:.2f}, Y {p[1]:.2f} mm. Move the camera, then click this SAME stationary point in Live view.'
        else:
            old = self.baseline['ray']['point_mm']
            dx, dy = p[0]-old[0], p[1]-old[1]
            distance = (dx*dx+dy*dy)**.5
            record['difference_mm'] = {'dx': dx, 'dy': dy, 'distance': distance}
            message = (f'Current X {p[0]:.2f}, Y {p[1]:.2f} mm\n'
                       f'Change from baseline: ΔX {dx:+.2f}, ΔY {dy:+.2f} mm | distance {distance:.2f} mm')
        if changed_focus:
            message += '\nAutofocus changed; this test includes its effect on calibration.'
        tests.append(record)
        self.last_click = {'pixel': list(pixel), 'view': view or self.display_mode}
        self.test_info.set(message)
        self.status.set('Click test saved. Ray follows measured arm position; motors were not commanded.')
        self.save()
        self.on_test_point({**ray, 'baseline_point_mm': self.baseline['ray']['point_mm']})
        self.draw()

    def fit(self):
        try:
            if not self.session or len(self.session.get('pixels', [])) != 4 or any(r is None for r in self.session['survey']):
                raise ValueError('Click all four reference pixels and record all four centered marks first.')
            self.session['homography'] = fit_mapping(self.session['pixels'],
                                         [r['table_point_mm'][:2] for r in self.session['survey']])
            self.baseline = None
            self.session['test_baseline'] = None
            self.save()
            self.status.set(f'Mapping saved: {self.directory / "alignment.json"}. Live video active; click a stationary mark to start testing.')
            self.mode('live')
        except (ValueError, OSError) as exc:
            self.status.set(str(exc))

    def save(self):
        if self.session:
            path = self.directory/('camera-ray-fit.json' if self.session.get('pixel_to_head_ray') else 'alignment.json')
            temp = path.with_suffix('.tmp')
            temp.write_text(json.dumps(self.session, indent=2), encoding='utf-8')
            temp.replace(path)

    def load(self):
        path = filedialog.askopenfilename(parent=self.window, initialdir='captures/camera-alignment',
                                          filetypes=[('Alignment JSON', '*.json')])
        if not path:
            return
        self.load_path(path)

    def load_path(self, path):
        try:
            data = json.loads(Path(path).read_text(encoding='utf-8'))
            if data.get('kind') == 'head_ray_fit':
                if data.get('version') != 2 or json.dumps(data['geometry'], sort_keys=True) != json.dumps(camera_geometry(self.arm), sort_keys=True):
                    raise ValueError('Camera fit geometry/directions changed.')
                data['table_z'] = self.table_z
                self.session, self.reference, self.directory = data, None, Path(path).parent
                self.baseline = self.last_click = None
                self.refresh_points()
                self.mode('live')
                self.status.set('Fitted camera parameters loaded. Uses current motor pose; no old table marks retained.')
                return
            if data.get('version') != 1 or json.dumps(data['arm'], sort_keys=True) != json.dumps(arm_signature(self.arm), sort_keys=True):
                raise ValueError('Calibration does not match the current arm geometry/encoder calibration.')
            if data['table_z'] != self.table_z or len(data['survey']) != 4 or len(data['pixels']) > 4:
                raise ValueError('Invalid alignment file or different table height.')
            if len(data['pixels']) == 4:
                validate_quad(data['pixels'])
            if data.get('homography'):
                data['homography'] = fit_mapping(data['pixels'], [r['table_point_mm'][:2] for r in data['survey']])
            directory = Path(path).parent
            with Image.open(directory/Path(data['reference_image']).name) as source:
                reference = source.convert('RGB')
            if list(reference.size) != data['image_size']:
                raise ValueError('Reference image dimensions do not match.')
            self.session, self.reference, self.directory = data, reference, directory
            self.baseline = data.get('test_baseline')
            self.last_click = None
            self.refresh_points()
            self.mode('live' if data.get('homography') else 'reference')
            if data.get('homography') and self.closed.is_set():
                self.connect()
            self.status.set('Saved alignment loaded. Live video active. No arm movement has been commanded.' if data.get('homography') else
                            'Partial alignment loaded; reference image shown for selecting marks.')
            self.test_info.set('Click a stationary mark to set the baseline, then move the camera and click the same mark in Live view.')
        except (ValueError, OSError, KeyError, TypeError) as exc:
            self.status.set(f'Cannot load alignment: {exc}')

    def refresh_points(self):
        if not self.session:
            return
        if self.session.get('pixel_to_head_ray'):
            self.on_points({}, None)
            for value in self.point_info:
                value.set('Camera ray fit loaded; survey mark not needed.')
            return
        dots = {}
        for i, record in enumerate(self.session['survey']):
            pixel = self.session['pixels'][i] if i < len(self.session['pixels']) else None
            text = f'P{i+1} pixel {tuple(round(v, 1) for v in pixel)}' if pixel else f'P{i+1}: pixel not selected'
            if record:
                p = record['table_point_mm']
                dots[f'P{i+1}'] = p
                text += f' → table ({p[0]:.1f}, {p[1]:.1f}) mm'
            self.point_info[i].set(text)
        self.on_points(dots, self.session['reference_pose']['position_mm'])

    def draw(self):
        self.canvas.delete('all')
        frame = self.reference if self.display_mode == 'reference' else self.latest
        if frame is None:
            self.canvas.create_text(20, 40, text='Waiting for Pi camera...', fill='white', anchor='nw')
            return
        cw, ch = max(2, self.canvas.winfo_width()), max(2, self.canvas.winfo_height())
        w, h = frame.size
        scale = min(cw/w, ch/h)
        dw, dh = max(1, round(w*scale)), max(1, round(h*scale))
        self.photo = ImageTk.PhotoImage(frame.resize((dw, dh), Image.Resampling.BILINEAR))
        self.canvas.create_image(cw/2, ch/2, image=self.photo, anchor='center')
        # White shadow plus cyan crosshair stays visible on bright/dark paper.
        cx, cy = image_to_canvas(((w-1)/2, (h-1)/2), frame.size, (cw, ch))
        for color, width in (('#101820', 5), ('#00ffff', 2)):
            self.canvas.create_line(cx-24, cy, cx+24, cy, fill=color, width=width)
            self.canvas.create_line(cx, cy-24, cx, cy+24, fill=color, width=width)
            self.canvas.create_oval(cx-7, cy-7, cx+7, cy+7, outline=color, width=width)
        if self.display_mode == 'reference' and self.session:
            for i, pixel in enumerate(self.session['pixels']):
                x, y = image_to_canvas(pixel, frame.size, (cw, ch))
                self.canvas.create_oval(x-6, y-6, x+6, y+6, outline='#ffdd55', width=2)
                self.canvas.create_text(x+10, y-10, text=f'P{i+1}', fill='#ffdd55', anchor='w')
        if self.last_click and self.last_click['view'] == self.display_mode:
            x, y = image_to_canvas(self.last_click['pixel'], frame.size, (cw, ch))
            self.canvas.create_oval(x-8, y-8, x+8, y+8, outline='#ff7676', width=2)
        if self.display_mode == 'live' and self.finger_ray:
            x, y = image_to_canvas(self.finger_ray['pixel'], frame.size, (cw, ch))
            self.canvas.create_oval(x-7, y-7, x+7, y+7, fill='#ff92ed', outline='white', width=2)
            label = target_label(self.finger_ray)
            self.canvas.create_text(x+12, y-12, text=label, fill='#ff92ed', anchor='w')

    def poll(self):
        frame_changed = False
        try:
            while True:
                event = self.network.get_nowait()
                if event[0] == 'frame':
                    _, self.latest, self.frame_meta, self.latest_at = event
                    frame_changed = True
                    if self.status.get().startswith(('Connecting camera', 'Camera preview:')):
                        self.status.set('Camera connected; continuous autofocus and center crosshair active. '
                                        'Hold the arm still and capture the reference image.' if not self.session else
                                        'Camera reconnected. Continue the alignment sequence.')
                    ident = self.frame_meta.get('X-Frame-Id')
                    if ident is None or ident != self.last_frame_id:
                        self.last_frame_id, self.frame_changed_at = ident, self.latest_at
                else:
                    self.status.set('Camera preview: '+event[1])
        except queue.Empty:
            pass
        finger_changed = self.update_finger()
        if self.display_mode == 'live' and (frame_changed or finger_changed):
            self.draw()
        if self.pending and time.monotonic()-self.pending['at'] > 3:
            self.pending = None
            self.status.set('Pose read timed out. Wait for the arm to settle and record again.')
        if self.display_mode == 'live':
            age = max(time.monotonic()-self.latest_at, time.monotonic()-self.frame_changed_at)
            if self.latest is None:
                text = 'LIVE — connecting to camera...'
            elif self.closed.is_set():
                text = 'PREVIEW PAUSED — click Connect camera'
            elif age > 2:
                text = f'LIVE STREAM STALE ({age:.1f}s) — reconnect camera'
            else:
                text = f'LIVE — frame {self.last_frame_id or "—"} | autofocus | age {age:.1f}s'
            self.mode_label.config(text=text)
        try:
            self.window.after(80, self.poll)
        except tk.TclError:
            self.closed.set()
