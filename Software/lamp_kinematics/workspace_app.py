"""Table targets, red/green IK preview, and guarded motor execution."""
import argparse
import json
import math
from pathlib import Path
import queue
import threading
import time
import tkinter as tk
from tkinter import ttk

from .arm_view import ArmView
from .calibration_actions import free_joint
from .model import Arm
from .motion import POSITION_TOLERANCE_RAW
from .planning import plan_table, plan_table_auto, table_observation
from .safety import SafetyModel
from .servo_bus import ServoBus
from .direct_motion import HealthMonitor, SPEED_DEG_S, SPEED_RAW, check_command_envelope, execute_direct, hold_direct
from .manual_motor import send_target
from .recovery import home_plan, recheck
from .scroll_panel import ScrollPanel
from .servo_routes import probe_block_reason
from .azimuth import camera_side_to_beam, beam_to_camera_side
from .follow import (DEFAULT_GESTURE_SPEED, MAX_GESTURE_SPEED, MIN_GESTURE_SPEED,
                     DEFAULT_SPHERE_DISTANCE, FingerTarget, run_follow)
from .tracking_surface import TrackingSurface
from .motor_speed import MAX_SPEED_DEG_S, speed_to_raw, MAX_ACCELERATION, validate_acceleration


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", required=True)
    parser.add_argument('--motor-panel', action='store_true')
    parser.add_argument('--alignment', action='store_true')
    parser.add_argument('--limits', action='store_true', help='Open the joint constraint editor')
    parser.add_argument('--rehome', action='store_true', help='Open manual HOME realignment on startup')
    parser.add_argument('--target', nargs=2, type=float, default=(360., 0.), metavar=('X_MM', 'Y_MM'))
    parser.add_argument('--camera-side-azimuth', type=float, help='Target-to-camera azimuth: 0 puts the camera on the +X side')
    parser.add_argument('--distance-mm', type=float, help='Start with fixed camera-to-target distance enabled')
    parser.add_argument('--sphere-distance-mm', type=float, default=DEFAULT_SPHERE_DISTANCE,
                        help='Initial sphere camera-to-target distance')
    parser.add_argument('--speed-deg-s', type=float, default=40., help='Common motor speed, 0.1–60 degrees/s')
    parser.add_argument('--home-speed-deg-s', type=float, default=4., help='HOME return speed, 0.1–60 degrees/s')
    parser.add_argument('--limits-draft', help='Restore unsaved staged limits in HOME-relative degrees')
    parser.add_argument('--wrap-probe', action='store_true', help='Show the supervised ID2 crossing test')
    parser.add_argument('--calibration', help='Load a saved alignment file without repeating the survey')
    args = parser.parse_args()
    probe_blocked = probe_block_reason()
    arm = Arm.load()
    safety = SafetyModel.load(arm)
    commands, events = queue.Queue(), queue.Queue()
    frames = queue.Queue(maxsize=1)
    stop, shutdown = threading.Event(), threading.Event()
    stop.set()
    epoch = 0
    finger_target = FingerTarget()
    logfile = open("workspace-test.log", "a", encoding="utf-8", buffering=1)

    def emit(kind, value):
        events.put((kind, value))
        logfile.write(json.dumps({"time": time.time(), "event": kind, "value": value})+"\n")

    def publish(rows):
        sampled_at = time.monotonic()
        rows = [{**row, 'sample_at_monotonic': sampled_at} for row in rows]
        try:
            frames.get_nowait()
        except queue.Empty:
            pass
        frames.put_nowait(rows)

    def motion_feedback(feedback):
        publish([{"id": i, **f} for i, f in enumerate(feedback, 1)])

    def worker():
        nonlocal arm, safety
        bus, plan, probe_plan = None, None, None
        monitor = HealthMonitor()
        direct_active = False
        active_envelope = None
        previous_warning = None
        def stationary_raw(token):
            samples = []
            feedback = None
            for i in range(6):
                if token != epoch or shutdown.is_set():
                    raise ValueError('HOME capture cancelled')
                feedback = monitor.read(bus, arm, enforce_limits=False)
                samples.append([r['raw'] for r in feedback])
                if i < 5:
                    shutdown.wait(.1)
            lifted = [arm.continuous_raw(s) for s in samples]
            if any(max(s[j] for s in lifted)-min(s[j] for s in lifted) > 2 for j in range(4)):
                raise ValueError('The arm moved during HOME capture. Align it and let it settle, then read again.')
            return samples[-1], feedback
        try:
            from .rehome import REHOME_PENDING, firmware_home_limits, firmware_home_readings, sync_home_limits
            if REHOME_PENDING.exists():
                raise ValueError(f'Unresolved HOME firmware limits journal: {REHOME_PENDING}')
            pending_encoder = Path(__file__).resolve().parents[1]/'config/encoder-center-pending.json'
            if pending_encoder.exists():
                raise ValueError('Unresolved encoder calibration journal; motor connection disabled until recovery: '+str(pending_encoder))
            bus = ServoBus(args.port)
            emit("message", "Connected read-only. Select a table dot, calculate, then Start.")
            while not shutdown.is_set():
                if stop.is_set() and direct_active:
                    emit('message', hold_direct(bus, arm, monitor))
                    direct_active = False
                try:
                    action, data, token = commands.get(timeout=.1)
                except queue.Empty:
                    try:
                        f = monitor.read(bus, arm, enforce_limits=False)
                        rows = [{"id": ident, **r, 'torque': bus.read(ident, 40, 1)[0]}
                                for ident, r in enumerate(f, 1)]
                        publish(rows)
                        if direct_active and active_envelope:
                            check_command_envelope(*active_envelope, [r['raw'] for r in rows], arm=arm)
                        safety.check_raw([r["raw"] for r in rows])
                        if previous_warning is not None:
                            emit('cleared', 'Live pose is back inside the constraints; warning cleared. No movement commanded.')
                        previous_warning = None
                    except Exception as exc:
                        stop.set()
                        plan = None
                        if direct_active:
                            skip = (getattr(exc, 'ident', None),) if getattr(exc, 'inhibit_writes', False) else ()
                            emit('message', hold_direct(bus, arm, monitor, skip))
                            direct_active = False
                        warning = str(exc)
                        if warning != previous_warning:
                            emit("fault", warning+". Motion paused; manually freed joints remain free.")
                            previous_warning = warning
                    continue
                if token != epoch:
                    emit("cancelled", "Request cancelled by STOP/settings change")
                    continue
                try:
                    if action == "calculate":
                        f = monitor.read(bus, arm)
                        motion_feedback(f)
                        emit("request", {**data, "live": table_observation(arm, [r["raw"] for r in f], safety.table_z)})
                        planner = plan_table_auto if data["auto_angles"] else plan_table
                        distance_option = {'distance_mm': data['distance_mm']} if data.get('distance_mm') is not None else {}
                        plan = planner(arm, safety, [r["raw"] for r in f],
                                          data["xy"], data["elevation"], data["azimuth"], data["height"],
                                          cancelled=lambda: token != epoch or shutdown.is_set(), independent=True, **distance_option)
                        from .joint_limits import angle_limits
                        minimum, maximum = angle_limits(arm)
                        plan['limits_used_deg'] = list(zip(minimum, maximum))
                        plan['source_azimuth_deg'] = beam_to_camera_side(plan['azimuth_deg'])
                        plan['requested_source_azimuth_deg'] = data.get('source_azimuth', beam_to_camera_side(data['azimuth']))
                        if token == epoch:
                            emit("plan", {"token": token, "plan": plan})
                    elif action == 'follow':
                        plan = None
                        was_active, direct_active = direct_active, False
                        run_follow(bus, arm, safety, monitor, finger_target, data, stop,
                                   lambda: token != epoch or shutdown.is_set(), motion_feedback,
                                   lambda p: emit('follow_plan', {'token': token, 'plan': p}),
                                   lambda m: emit('message', m), initially_active=was_active,
                                   status=lambda m: emit('follow_status', {'token': token, 'message': m}),
                                   distance_changed=lambda mode, d, g: emit('follow_distance', {
                                       'token': token, 'mode': mode, 'distance': d, 'gesture': g}),
                                   gesture_speed=lambda: gesture_speed_mm_s,
                                   mode_changed=lambda mode: emit('follow_mode', {'token': token, 'mode': mode}),
                                   sphere_distance_edit=lambda: sphere_distance_request if token == epoch else None)
                        active_envelope = None
                        emit('done', 'Finger following stopped. Press START FINGER FOLLOW to enable it again.')
                    elif action == "capture":
                        f = monitor.read(bus, arm)
                        motion_feedback(f)
                        live = table_observation(arm, [r["raw"] for r in f], safety.table_z)
                        safety.check_raw(live["raw"])
                        if live["table_hit_mm"] is None:
                            raise ValueError("Live beam does not point down onto the tabletop")
                        if token == epoch:
                            emit("capture", {"token": token, "live": live})
                    elif action in ("start", 'home'):
                        if action == 'home':
                            plan = home_plan(bus, arm, safety, monitor)
                            emit('message', f"HOME path checked. Raw targets {arm.home}; joint angles {arm.home_angles}. Returning at {data['speed_deg_s']:g} degrees/s.")
                        if plan is None or stop.is_set():
                            raise ValueError("No current validated preview. Calculate again.")
                        selected, plan = plan, None
                        outcome = execute_direct(bus, arm, selected, stop, lambda m: emit("message", m),
                                                 motion_feedback, safety, monitor,
                                                 speed_raw=speed_to_raw(data['speed_deg_s'], arm.counts),
                                                 acceleration=data['acceleration'])
                        direct_active = not stop.is_set()
                        active_envelope = (selected['start'], selected['end']) if direct_active else None
                        state = (outcome or {}).get("status")
                        if action == 'home' and state in ('already_at_goal', 'completed'):
                            motion_feedback(recheck(bus, arm, safety, monitor))
                            previous_warning = None
                            emit('cleared', 'HOME reached; current feedback and constraints checked. Errors/warnings cleared.')
                        message = ("Already at goal; no motion or torque writes were needed." if state == "already_at_goal" else
                                   "Movement completed; retaining motor position commands." if state == "completed" else
                                   f"Motors settled with remaining errors {outcome['error_raw']} counts; target commands remain active." if state == "settled_offset" else
                                   "Movement stopped; inspect hold acknowledgements.")
                        emit("done", message+" Calculate a fresh preview before another move.")
                    elif action == 'manual_move':
                        plan = None
                        direct_active = True
                        ident, angle, speed, acceleration = data
                        result = send_target(bus, arm, safety, ident, angle, speed, stop,
                                             monitor=monitor, acceleration=acceleration)
                        direct_active = bool(result)
                        active_envelope = (result['start_raw'], result['end_raw']) if result else None
                        if result:
                            emit('cleared', 'Healthy manual motor command accepted.')
                        emit('done', f"Motor command sent: {result}. Live feedback remains visible.")
                    elif action == 'manual_speed':
                        monitor.read(bus, arm)
                        ident, speed = data
                        raw_speed = speed_to_raw(speed, arm.counts)
                        if not stop.is_set():
                            for joint in range(1, 5):
                                if stop.is_set():
                                    break
                                bus.write(joint, 46, raw_speed.to_bytes(2, 'little'))
                        emit('done', f'All motors: speed set to {speed:g}°/s.')
                    elif action == 'clear_fault':
                        f = recheck(bus, arm, safety, monitor)
                        motion_feedback(f)
                        previous_warning = None
                        emit('cleared', 'Healthy feedback confirmed; controls ready.')
                    elif action == 'camera_sample':
                        # Surveying only reads geometry. It must not require a
                        # motion-admissible pose or authorize movement there.
                        f = monitor.read(bus, arm, enforce_limits=False)
                        raw = [r['raw'] for r in f]
                        motion_feedback(f)
                        emit('camera_sample', {'request': data, 'raw': raw,
                             'pose': table_observation(arm, raw, safety.table_z, enforce_limits=False),
                             'sample_at_monotonic': time.monotonic()})
                    elif action == 'probe_approach':
                        feedback = monitor.read(bus, arm)
                        raw = [r['raw'] for r in feedback]
                        lifted = arm.continuous_raw(raw)[1]
                        target = list(raw); target[1] = 4 if 0 <= lifted < arm.counts else 4092
                        angle = arm.raw_to_angles(target)[1]
                        plan = None
                        direct_active = True
                        result = send_target(bus, arm, safety, 2, angle, 4., stop, monitor=monitor)
                        direct_active = bool(result)
                        active_envelope = (result['start_raw'], result['end_raw']) if result else None
                        emit('done', f'ID2 approach commanded toward raw {target[1]} at 4 degrees/s. Wait for it to settle, then Preview crossing.')
                    elif action == 'probe_preview':
                        from .wrap_probe import preview_probe
                        raw, feedback = stationary_raw(token)
                        probe_plan = preview_probe(arm, safety, raw)
                        emit('probe_preview', {'token': token, 'plan': probe_plan})
                    elif action == 'probe_run':
                        from .wrap_probe import run_probe
                        if probe_plan is None or stop.is_set():
                            raise ValueError('Preview the small crossing test first')
                        selected, probe_plan = probe_plan, None
                        direct_active = False
                        outcome = run_probe(bus, arm, safety, monitor, selected, stop,
                                            lambda m: emit('message', m), motion_feedback)
                        directory = Path('captures/wrap-tests'); directory.mkdir(parents=True, exist_ok=True)
                        record = directory/f'probe-{time.time_ns()}.json'
                        record.write_text(json.dumps(outcome, indent=2), encoding='utf-8')
                        emit('probe_result', {**outcome, 'record': str(record)})
                    elif action == 'limits_capture':
                        raw, feedback = stationary_raw(token)
                        index = data['index']
                        if index not in range(4) or data['edge'] not in ('min', 'max'):
                            raise ValueError('Invalid constraint capture')
                        motion_feedback(feedback)
                        emit('limits_captured', {**data, 'angle': arm.raw_to_angles(raw, enforce_limits=False)[index]})
                    elif action == 'limits_save':
                        from .joint_limits import save_limits
                        feedback = monitor.read(bus, arm, enforce_limits=False)
                        if token != epoch or shutdown.is_set():
                            raise ValueError('Constraint save cancelled')
                        arm, saved = save_limits(arm, data['minimum'], data['maximum'])
                        safety = SafetyModel.load(arm)
                        plan, direct_active, previous_warning = None, False, None
                        motion_feedback(feedback)
                        emit('limits_saved', {**saved, 'raw': [r['raw'] for r in feedback]})
                    elif action in ('rehome_preview', 'rehome_save'):
                        from .rehome import propose_home, save_home
                        raw, feedback = stationary_raw(token)
                        mapped_raw = firmware_home_readings(raw, data['selected'])
                        candidate, proposed = propose_home(arm, mapped_raw, data['selected'])
                        firmware_limits = firmware_home_limits(candidate, data['selected'])
                        candidate_safety = SafetyModel.load(candidate)
                        candidate_safety.check_raw(mapped_raw)
                        if token != epoch or shutdown.is_set():
                            raise ValueError('HOME capture cancelled')
                        if action == 'rehome_preview':
                            emit('rehome_preview', {**proposed, 'raw': raw})
                        else:
                            if max(map(abs, arm.raw_deltas(raw, data['raw']))) > 2:
                                raise ValueError('Pose changed since the preview. Read the aligned pose again before saving.')
                            with sync_home_limits(bus, firmware_limits,
                                                  encoder_shift={i: (r, m) for i, (r, m) in enumerate(zip(raw, mapped_raw), 1) if r != m},
                                                  cancelled=lambda: token != epoch or shutdown.is_set()):
                                feedback = monitor.read(bus, candidate)
                                candidate_safety.check_raw([r['raw'] for r in feedback])
                                if token != epoch or shutdown.is_set():
                                    raise ValueError('HOME save cancelled')
                                arm, saved = save_home(arm, mapped_raw, data['selected'])
                            safety = candidate_safety
                            plan, direct_active, previous_warning = None, False, None
                            motion_feedback(feedback)
                            emit('rehome_saved', {**saved, 'raw': [r['raw'] for r in feedback]})
                    elif action in ("hold", "free"):
                        direct_active = False
                        plan = None
                        hold_feedback = monitor.read(bus, arm) if action == 'hold' else None
                        for ident in data:
                            if shutdown.is_set() or token != epoch:
                                break
                            if action == "hold":
                                if bus.read(ident, 33, 1) != b'\x00':
                                    raise ValueError(f'ID{ident}: not position mode')
                                bus.position(ident, hold_feedback[ident-1]['raw'])
                                if token != epoch or shutdown.is_set():
                                    break
                                bus.write(ident, 40, (1,))
                            else:
                                free_joint(bus, ident)
                            emit("message", f"ID{ident}: {action.upper()} confirmed")
                        emit("done", "Torque action finished; earlier joints may have changed if interrupted.")
                except Exception as exc:
                    stop.set()
                    plan = None
                    if REHOME_PENDING.exists():
                        direct_active = False
                        raise
                    if direct_active:
                        skip = (getattr(exc, 'ident', None),) if getattr(exc, 'inhibit_writes', False) else ()
                        emit('message', hold_direct(bus, arm, monitor, skip))
                        direct_active = False
                    if action in ('limits_capture', 'limits_save'):
                        emit('limits_error', str(exc))
                    elif action in ('rehome_preview', 'rehome_save'):
                        emit('rehome_error', str(exc))
                    else:
                        message = str(exc)
                        if action == 'home':
                            message = ('HOME blocked: '+message+'. Support the arm and use Free to reposition it '
                                       'inside the safe range, then Clear / recheck or HOME. Health/collision limits remain active.')
                        emit("fault", message)
        except Exception as exc:
            emit("fault", str(exc))
        finally:
            if bus:
                if direct_active:
                    emit('message', hold_direct(bus, arm, monitor))
                bus.close()
            emit("closed", "Connection closed; no automatic release")

    root = tk.Tk()
    root.title("Lamp workspace — table target / safe IK / live arm")
    root.geometry(f"{min(1420, root.winfo_screenwidth()-40)}x{min(900, root.winfo_screenheight()-90)}")
    root.minsize(980, 600)
    body = ttk.Panedwindow(root, orient="horizontal")
    body.pack(fill="both", expand=True)
    left = ttk.Frame(body)
    fixed_controls = ttk.Frame(left, padding=8)
    fixed_controls.pack(fill='x')
    scrolling = ScrollPanel(left)
    scrolling.pack(fill='both', expand=True)
    controls = scrolling.content
    view = ArmView(body, arm)
    view.set_safety(safety, safety.sample_workspace())
    body.add(left, weight=1)
    body.add(view, weight=2)
    busy = calculating = closing = False
    following = False
    ready = False
    latched_fault = None
    preview_start = None
    status = tk.StringVar(value="Connecting read-only...")
    xvar, yvar = tk.StringVar(value=f'{args.target[0]:g}'), tk.StringVar(value=f'{args.target[1]:g}')
    default_side = args.camera_side_azimuth if args.camera_side_azimuth is not None else (math.degrees(math.atan2(args.target[1], args.target[0]))+180) % 360
    tilt, azimuth, height = tk.StringVar(value="45"), tk.StringVar(value=f'{default_side:g}'), tk.StringVar(value="100")
    reference = tk.StringVar(value="From table")
    auto_angles = tk.BooleanVar(value=True)
    auto_height = tk.BooleanVar(value=True)
    fixed_distance = tk.BooleanVar(value=args.distance_mm is not None)
    distance = tk.StringVar(value=f'{args.distance_mm:g}' if args.distance_mm is not None else '250')
    common_speed = tk.StringVar(value=f'{args.speed_deg_s:g}')
    home_speed = tk.StringVar(value=f'{args.home_speed_deg_s:g}')
    adjustment_info = tk.StringVar(value="Requested angles are tried first; safe substitutes appear here.")
    applying_substitution = False
    motor_info = tk.StringVar(value="Waiting for real encoder readings...")
    movement_info = tk.StringVar(value="No movement requested.")
    movement_percent = tk.DoubleVar(value=0.)
    editable, torque_buttons = [], []
    manual_buttons = []
    motor_live = [tk.StringVar(value='—') for _ in range(4)]
    motor_targets = [tk.StringVar(value='0') for _ in range(4)]
    acceleration_setting = tk.StringVar(value='10')
    gesture_speed_mm_s = DEFAULT_GESTURE_SPEED
    gesture_speed_setting = tk.StringVar(value=f'{gesture_speed_mm_s:g}')
    sphere_distance = tk.StringVar(value=f'{args.sphere_distance_mm:g}')
    sphere_distance_displayed = sphere_distance.get()
    sphere_distance_request = None
    follow_mode = 'table'
    follow_mode_label = tk.StringVar(value='Tracking mode: Desk')
    motor_speeds = [common_speed]*4
    motor_health = [tk.StringVar(value='Waiting for feedback') for _ in range(4)]
    motors_initialized = False
    motor_panel = None
    alignment = None
    rehome_window = None
    limits_window = None
    probe_ready, probe_start_raw, probe_run_button = False, None, None
    probe_window, probe_preview_button = None, None
    probe_live = tk.StringVar(value='Waiting for fresh feedback...')
    surface_path = Path('config/tracking-surface.json')
    tracking_surface = None
    surface_status = tk.StringVar(value='Set the tracking radii to enable sphere fallback.')
    try:
        if surface_path.exists():
            radii = json.loads(surface_path.read_text(encoding='utf-8'))
            tracking_surface = TrackingSurface(float(radii['table_radius_mm']),
                                               float(radii['sphere_radius_mm']), safety.table_z)
            surface_status.set('Saved tabletop and sphere radii active.')
            view.set_tracking_surface(tracking_surface)
    except (OSError, ValueError, TypeError, KeyError) as exc:
        surface_status.set(f'Could not load tracking radii: {exc}')
    table_radius = tk.StringVar(value=f'{tracking_surface.table_radius:.3f}' if tracking_surface else '')
    sphere_radius = tk.StringVar(value=f'{tracking_surface.sphere_radius:.3f}' if tracking_surface else '')

    def invalidate(*_):
        nonlocal epoch, ready, probe_ready, following
        if applying_substitution:
            return
        epoch += 1
        following = False
        stop.set()
        ready = False
        probe_ready = False
        if probe_run_button is not None:
            probe_run_button.config(state='disabled')
        view.set_goal()
        start_button.config(state="disabled")

    def halt():
        invalidate()
        status.set("STOP latched. Hold acknowledgements appear below. Support the arm.")

    tk.Button(fixed_controls, text="STOP / HOLD", command=halt, bg="#bd1825", fg="white",
              font=("Arial", 20, "bold")).pack(fill="x", pady=3)
    ttk.Label(fixed_controls, text="Space / Escape also stop. Scroll below for all controls.",
              foreground="#a00000", wraplength=420).pack(pady=5)
    speed_row = ttk.Frame(fixed_controls)
    speed_row.pack(fill='x', pady=3)
    ttk.Label(speed_row, text=f'All motors speed (°/s; 0.1–{MAX_SPEED_DEG_S:g})').pack(side='left')
    speed_entry = ttk.Spinbox(speed_row, textvariable=common_speed, from_=.1,
                             to=MAX_SPEED_DEG_S, increment=1, width=8)
    speed_entry.pack(side='right')
    editable.append(speed_entry)
    home_speed_row = ttk.Frame(fixed_controls)
    home_speed_row.pack(fill='x', pady=3)
    ttk.Label(home_speed_row, text=f'HOME speed (°/s; 0.1–{MAX_SPEED_DEG_S:g})').pack(side='left')
    home_speed_entry = ttk.Spinbox(home_speed_row, textvariable=home_speed, from_=.1,
                                  to=MAX_SPEED_DEG_S, increment=1, width=8)
    home_speed_entry.pack(side='right')
    editable.append(home_speed_entry)
    acceleration_row = ttk.Frame(fixed_controls)
    acceleration_row.pack(fill='x', pady=3)
    ttk.Label(acceleration_row, text=f'Motor acceleration (1-{MAX_ACCELERATION})').pack(side='left')
    acceleration_entry = ttk.Spinbox(acceleration_row, textvariable=acceleration_setting,
                                     from_=1, to=MAX_ACCELERATION, increment=1, width=8)
    acceleration_entry.pack(side='right')
    editable.append(acceleration_entry)

    def selected_gesture_speed():
        try:
            speed = float(gesture_speed_setting.get())
            if MIN_GESTURE_SPEED <= speed <= MAX_GESTURE_SPEED:
                return speed
        except ValueError:
            pass
        raise ValueError(f'Use a gesture distance speed from {MIN_GESTURE_SPEED:g} to {MAX_GESTURE_SPEED:g} mm/s.')

    def update_gesture_speed(*_):
        nonlocal gesture_speed_mm_s
        try:
            gesture_speed_mm_s = selected_gesture_speed()
        except ValueError:
            pass  # Keep the last valid value while the entry is being edited.

    gesture_speed_row = ttk.Frame(fixed_controls)
    gesture_speed_row.pack(fill='x', pady=3)
    ttk.Label(gesture_speed_row, text='Gesture distance speed (mm/s)').pack(side='left')
    ttk.Spinbox(gesture_speed_row, textvariable=gesture_speed_setting, from_=MIN_GESTURE_SPEED,
                to=MAX_GESTURE_SPEED, increment=5, width=8).pack(side='right')
    gesture_speed_setting.trace_add('write', update_gesture_speed)

    sphere_distance_row = ttk.Frame(fixed_controls)
    sphere_distance_row.pack(fill='x', pady=3)
    ttk.Label(sphere_distance_row, text='Sphere camera–target distance (mm)').pack(side='left')

    def apply_sphere_distance():
        nonlocal sphere_distance_displayed, sphere_distance_request
        try:
            requested = float(sphere_distance.get())
            if not math.isfinite(requested) or requested <= safety.floor_clearance:
                raise ValueError
        except ValueError:
            status.set(f'Enter a Sphere distance greater than {safety.floor_clearance:g} mm.')
            return
        sphere_distance_displayed = f'{requested:g}'
        sphere_distance.set(sphere_distance_displayed)
        if following:
            sphere_distance_request = (epoch, requested)
        status.set(f'Sphere distance set to {sphere_distance_displayed} mm.')

    ttk.Button(sphere_distance_row, text='Apply Sphere distance',
               command=apply_sphere_distance).pack(side='right', padx=(4, 0))
    sphere_distance_entry = ttk.Entry(sphere_distance_row, textvariable=sphere_distance, width=10)
    sphere_distance_entry.pack(side='right')
    sphere_distance_entry.bind('<Return>', lambda e: apply_sphere_distance())
    ttk.Label(fixed_controls, textvariable=follow_mode_label).pack(anchor='w', pady=2)

    def selected_acceleration():
        try:
            return validate_acceleration(int(acceleration_setting.get()))
        except ValueError:
            raise ValueError(f'Use a whole-number acceleration from 1 to {MAX_ACCELERATION}') from None
    ttk.Label(controls, text="1. Select a table dot (or copy the live beam).\n2. Set direction; height is automatic by default.\n3. Calculate red preview, then Start.",
              justify="left").pack(anchor="w", pady=6)
    form = ttk.Frame(controls)
    form.pack(fill="x")
    for row, (label, variable) in enumerate((("Table X (mm)", xvar), ("Table Y (mm)", yvar),
                                            ("Desk tilt (deg)", tilt), ("Camera-side azimuth (0° = +X)", azimuth),
                                            ("Light/source Z (mm)", height),
                                            ("Desk camera–target distance (mm)", distance))):
        ttk.Label(form, text=label).grid(row=row, column=0, sticky="w", pady=3)
        entry = ttk.Entry(form, textvariable=variable, width=14)
        entry.grid(row=row, column=1, sticky="ew", padx=8)
        editable.append(entry)
        if variable is height:
            height_entry = entry
        if variable is distance:
            distance_entry = entry
    combo = ttk.Combobox(form, textvariable=reference, state="readonly",
                         values=("From table", "From downward vertical"), width=24)
    combo.grid(row=6, column=0, columnspan=2, pady=5)
    editable.append(combo)

    def select_target(point):
        if busy or calculating:
            status.set("Stop/wait before changing the selected dot")
            return
        xvar.set(f"{point[0]:.2f}")
        yvar.set(f"{point[1]:.2f}")
        view.set_target((float(xvar.get()), float(yvar.get()), safety.table_z))
        status.set("Table dot selected. Set angles and Calculate IK.")

    view.on_target = select_target
    view.set_target((*args.target, safety.table_z))

    def radial():
        try:
            bearing = math.degrees(math.atan2(float(yvar.get()), float(xvar.get())))
            azimuth.set(f"{beam_to_camera_side(bearing):.9f}")
        except ValueError:
            status.set("Enter numeric X/Y first")

    radial_button = ttk.Button(controls, text="Place camera on base side of dot", command=radial)
    radial_button.pack(fill="x", pady=4)
    editable.append(radial_button)

    def capture():
        nonlocal calculating
        invalidate()
        calculating = True
        commands.put(("capture", None, epoch))
        status.set("Reading live table intersection and beam angles (no motion)...")

    capture_button = ttk.Button(controls, text="COPY LIVE BEAM: target + angles + height", command=capture)
    capture_button.pack(fill="x", pady=3)
    editable.append(capture_button)
    ttk.Label(controls, text="Angle from table: 90° is straight down.\nPolar from downward vertical: 0° is straight down.\nNot every dot/azimuth is reachable with this arm.",
              wraplength=420).pack(pady=5)
    ttk.Label(controls, text='Camera-side azimuth is measured FROM the dot TO the camera.\n0°: camera on +X side, light points toward −X.\n180°: camera on −X side, light points toward +X.', wraplength=420).pack(anchor='w')
    auto_checkbox = ttk.Checkbutton(controls, text="Auto-adjust unreachable angles", variable=auto_angles)
    auto_checkbox.pack(anchor="w", pady=3)
    editable.append(auto_checkbox)
    height_checkbox = ttk.Checkbutton(controls, text="Choose source height automatically", variable=auto_height)
    height_checkbox.pack(anchor="w", pady=3)
    editable.append(height_checkbox)
    distance_checkbox = ttk.Checkbutton(controls, text='Fix camera–target distance', variable=fixed_distance)
    distance_checkbox.pack(anchor='w', pady=3)
    editable.append(distance_checkbox)
    ttk.Label(controls, text='Fixed distance overrides source-height selection.\nAngle substitution keeps this distance unchanged.', wraplength=420).pack(anchor='w')
    ttk.Label(controls, textvariable=adjustment_info, wraplength=420, foreground="#8c3d00").pack(pady=3)

    def calculate():
        nonlocal calculating
        invalidate()
        try:
            speed_to_raw(float(common_speed.get()), arm.counts)
            angle = float(tilt.get())
            elevation = angle if reference.get() == "From table" else 90-angle
            values = {"xy": (float(xvar.get()), float(yvar.get())), "elevation": elevation,
                      "azimuth": camera_side_to_beam(float(azimuth.get())), "source_azimuth": float(azimuth.get()),
                      "height": None if auto_height.get() or fixed_distance.get() else float(height.get()),
                      "distance_mm": float(distance.get()) if fixed_distance.get() else None,
                      "auto_angles": auto_angles.get()}
        except ValueError:
            status.set("Enter numeric coordinates and angles")
            return
        view.set_target((*values["xy"], safety.table_z))
        calculating = True
        commands.put(("calculate", values, epoch))
        status.set("Calculating IK and certifying the whole path...")

    calculate_button = ttk.Button(controls, text="CALCULATE IK + SIMULATE (no motion)", command=calculate)
    calculate_button.pack(fill="x", pady=5)

    def start():
        nonlocal busy, ready
        if not ready:
            return
        try:
            speed = float(common_speed.get())
            speed_to_raw(speed, arm.counts)
            acceleration = selected_acceleration()
        except ValueError as exc:
            status.set(str(exc))
            return
        busy = True
        ready = False  # Preview staleness checks must not cancel an active move.
        stop.clear()
        commands.put(("start", {'speed_deg_s': speed, 'acceleration': acceleration}, epoch))
        status.set(f'Starting direct IK movement at {speed:g} degrees/s...')

    start_button = ttk.Button(controls, text="START MOVING toward red pose", command=start, state="disabled")
    start_button.pack(fill="x", pady=5)

    def start_follow():
        nonlocal busy, following, sphere_distance_displayed, sphere_distance_request
        if busy or calculating or closing or not thread.is_alive():
            return
        try:
            selected_gesture_speed()
            d = float(distance.get())
            sphere = float(sphere_distance.get())
            angle = float(tilt.get())
            elevation = angle if reference.get() == 'From table' else 90-angle
            source = float(azimuth.get())
            speed = float(common_speed.get())
            speed_to_raw(speed, arm.counts)
            acceleration = selected_acceleration()
            if not all(map(math.isfinite, (d, sphere, elevation, source))) or min(d, sphere) <= safety.floor_clearance or not 0 < elevation <= 90:
                raise ValueError('Set both camera-target distances above floor clearance and tilt in (0, 90].')
            values = {'distance_mm': d, 'sphere_distance_mm': sphere, 'mode': follow_mode, 'elevation': elevation,
                      'azimuth': camera_side_to_beam(source), 'auto_angles': auto_angles.get(), 'speed_deg_s': speed,
                      'acceleration': acceleration}
            if tracking_surface is not None:
                values['table_radius_mm'] = tracking_surface.table_radius
        except (ValueError, TypeError) as exc:
            status.set(str(exc))
            return
        fixed_distance.set(True)
        invalidate()
        sphere_distance_request = None
        sphere_distance_displayed = sphere_distance.get()
        busy = following = True
        stop.clear()
        commands.put(('follow', values, epoch))
        preferred = d if follow_mode == 'table' else sphere
        movement_info.set(f'FOLLOWING at {speed:g}°/s, preferred distance {preferred:g} mm. STOP / Space / Escape holds.')
        status.set('Finger following enabled. Missing fingers retain the last safe goal; reacquisition resumes automatically.')

    follow_button = ttk.Button(fixed_controls, text='START FINGER FOLLOW', command=start_follow)
    follow_button.pack(fill='x', pady=3)
    ttk.Label(controls, text='Thumbs up moves 20 mm farther. Thumbs down moves 20 mm closer. Release between steps.\nFinger follow tries the set distance first, then nearby distances if needed.\nSTOP FINGER FOLLOW / Space / Escape ends tracking.', wraplength=420).pack(anchor='w', pady=4)
    ttk.Label(controls, text='Hold a V sign to switch Desk / Sphere. Release the sign before switching again.',
              wraplength=420).pack(anchor='w', pady=4)
    ttk.Label(controls, text='Sphere tilt is chosen automatically to minimize motor travel.',
              wraplength=420).pack(anchor='w', pady=4)

    def save_surface(capture_live=False):
        nonlocal tracking_surface
        if busy or calculating or closing:
            return
        try:
            if capture_live:
                if view.raw is None or time.monotonic()-view.last_read > .5:
                    raise ValueError('Wait for a fresh encoder reading.')
                hit = table_observation(arm, view.raw, safety.table_z,
                                        enforce_limits=False)['table_hit_mm']
                if hit is None:
                    raise ValueError('Aim the camera toward the tabletop first.')
                radius = math.hypot(*hit[:2])
            else:
                radius = float(table_radius.get())
            sphere = float(sphere_radius.get()) if sphere_radius.get().strip() else radius
            updated = TrackingSurface(radius, sphere, safety.table_z)
            draft = surface_path.with_suffix('.tmp')
            draft.write_text(json.dumps({'table_radius_mm': radius, 'sphere_radius_mm': sphere},
                                        indent=2)+'\n', encoding='utf-8')
            draft.replace(surface_path)
        except (OSError, ValueError) as exc:
            surface_status.set(f'Tracking radii unchanged. {exc}')
            return
        tracking_surface = updated
        table_radius.set(f'{radius:.3f}')
        sphere_radius.set(f'{sphere:.3f}')
        view.set_tracking_surface(updated)
        finger_target.update(None)
        if alignment is not None:
            alignment.tracking_surface = updated
            alignment.update_finger()
        surface_status.set(f'Table radius {radius:.1f} mm, sphere radius {sphere:.1f} mm. Saved.')

    surface_controls = ttk.LabelFrame(controls, text='Finger tracking surface')
    surface_controls.pack(fill='x', pady=5)
    for label, var in (('Table radius (mm)', table_radius), ('Sphere radius (mm)', sphere_radius)):
        row = ttk.Frame(surface_controls)
        row.pack(fill='x', padx=5, pady=2)
        ttk.Label(row, text=label).pack(side='left')
        entry = ttk.Entry(row, textvariable=var, width=10)
        entry.pack(side='right')
        editable.append(entry)
    for label, command in (('Set table radius from live aim', lambda: save_surface(True)),
                           ('Apply and save radii', save_surface)):
        button = ttk.Button(surface_controls, text=label, command=command)
        button.pack(fill='x', padx=5, pady=2)
        editable.append(button)
    ttk.Label(surface_controls, textvariable=surface_status, wraplength=400).pack(anchor='w', padx=5, pady=2)
    torque_row = ttk.Frame(controls)
    torque_row.pack(fill="x", pady=5)

    def torque(action, ids=(1, 2, 3, 4)):
        nonlocal busy
        invalidate()
        busy = True
        commands.put((action, ids, epoch))

    def probe_request(action):
        nonlocal busy
        if probe_blocked:
            status.set(probe_blocked)
            return
        if busy or calculating or closing:
            return
        if action == 'probe_run' and not probe_ready:
            return
        invalidate()
        busy = True
        if action == 'probe_run':
            stop.clear()
        if action == 'probe_approach':
            stop.clear()
        commands.put((action, None, epoch))
        status.set('Checking the small ID2 crossing preview...' if action == 'probe_preview' else 'Starting the supervised ID2 crossing probe...')

    def open_probe():
        nonlocal probe_window, probe_run_button, probe_preview_button
        if probe_window is not None:
            probe_window.deiconify(); probe_window.lift(); return
        probe_window = tk.Toplevel(root)
        probe_window.title('Lamp — ID2 crossing test ONLY')
        probe_window.geometry('720x520+20+30')
        probe_window.protocol('WM_DELETE_WINDOW', probe_window.withdraw)
        area = ttk.Frame(probe_window, padding=14); area.pack(fill='both', expand=True)
        tk.Button(area, text='STOP / HOLD', bg='#bd1825', fg='white', font=('Arial', 22, 'bold'), command=halt).pack(fill='x')
        ttk.Label(area, textvariable=probe_live, font=('Consolas', 18, 'bold')).pack(pady=12)
        if probe_blocked:
            ttk.Label(area, text=probe_blocked, foreground='#a00000', wraplength=680,
                      font=('Arial', 12, 'bold')).pack(pady=15)
            bind_keys(probe_window)
            return
        ttk.Label(area, text='Support the arm and keep its path clear. Other joints retain their positions.\n'
                  'Step 1 moves ID2 near the encoder boundary at 4°/s; from HOME this is about 76°.\n'
                  'Wait for it to settle near raw 4–8 or 4088–4094.\n'
                  'Step 3 is the SMALL crossing test: about 1° at nominal 0.9°/s.\n'
                  'Wrong direction beyond two counts stops it. Space / Escape also stop.', wraplength=680).pack(anchor='w', pady=8)
        b = ttk.Button(area, text='1. POSITION ID2 NEAR ZERO (moves at 4°/s)', command=lambda: probe_request('probe_approach'))
        b.pack(fill='x', pady=5); manual_buttons.append(b)
        probe_preview_button = ttk.Button(area, text='2. PREVIEW CROSSING (no movement)', command=lambda: probe_request('probe_preview'))
        probe_preview_button.pack(fill='x', pady=5)
        probe_run_button = ttk.Button(area, text='3. RUN THE SMALL CROSSING PROBE', command=lambda: probe_request('probe_run'), state='disabled')
        probe_run_button.pack(fill='x', pady=5)
        b = ttk.Button(area, text='Hold current pose (no HOME movement)', command=lambda: torque('hold'))
        b.pack(fill='x', pady=5); torque_buttons.append(b)
        ttk.Label(area, textvariable=status, wraplength=680).pack(fill='x', pady=8)
        bind_keys(probe_window)

    for label, action in (("Hold all here", "hold"), ("Free all — support arm", "free")):
        button = ttk.Button(torque_row, text=label, command=lambda a=action: torque(a))
        button.pack(side="left", fill="x", expand=True, padx=3)
        torque_buttons.append(button)

    def recovery(action):
        nonlocal busy
        if busy or calculating or closing or not thread.is_alive():
            return
        data = None
        if action == 'home':
            try:
                speed = float(home_speed.get())
                speed_to_raw(speed, arm.counts)
                data = {'speed_deg_s': speed, 'acceleration': selected_acceleration()}
            except ValueError as exc:
                status.set(str(exc))
                return
        invalidate()
        stop.clear()
        busy = True
        commands.put((action, data, epoch))
        status.set('Checking the HOME return path before moving...' if action == 'home' else
                   'Rechecking current feedback and constraints; no movement commanded...')

    recovery_row = ttk.Frame(fixed_controls)
    recovery_row.pack(fill='x', pady=2)
    for label, action in (('Clear / recheck', 'clear_fault'), ('Go HOME + clear', 'home')):
        button = ttk.Button(recovery_row, text=label, command=lambda a=action: recovery(a))
        button.pack(side='left', fill='x', expand=True, padx=3)
        torque_buttons.append(button)

    def open_motors():
        nonlocal motor_panel, probe_run_button
        if motor_panel is not None:
            motor_panel.deiconify()
            motor_panel.lift()
            return
        motor_panel = tk.Toplevel(root)
        motor_panel.title('Lamp — motor commands (shared IK controller)')
        motor_panel.geometry('640x600+0+40')
        motor_panel.protocol('WM_DELETE_WINDOW', motor_panel.withdraw)
        if root.winfo_screenwidth() >= 1760:
            root.geometry(f'{min(1420, root.winfo_screenwidth()-640)}x{min(900, root.winfo_screenheight()-90)}+640+0')
        tk.Button(motor_panel, text='STOP / HOLD', command=halt, bg='#bd1825', fg='white',
                  font=('Arial', 21, 'bold')).pack(fill='x', pady=5)
        motor_scrolling = ScrollPanel(motor_panel)
        motor_scrolling.pack(fill='both', expand=True)
        area = motor_scrolling.content
        ttk.Label(area, text='ID2 crossing test: support arm, Free ID2, manually place it near raw 4–8.\n'
                  'Preview, then Run. Only ID2 is commanded: ~1° at 0.9°/s.\n'
                  'Wrong direction >2 counts stops the test. Space / Escape / STOP also stop.',
                  wraplength=600).pack(anchor='w', pady=5)
        probe_row = ttk.Frame(area); probe_row.pack(fill='x')
        for label, action in (('Free ID2', 'free'),):
            b = ttk.Button(probe_row, text=label, command=lambda: torque('free', (2,)))
            b.pack(side='left'); torque_buttons.append(b)
        b = ttk.Button(probe_row, text='Hold current pose', command=lambda: torque('hold'))
        b.pack(side='left', padx=3); torque_buttons.append(b)
        b = ttk.Button(probe_row, text='Preview crossing (no motion)', command=lambda: probe_request('probe_preview'))
        b.pack(side='left', padx=3)
        if probe_blocked:
            b.config(state='disabled')
        else:
            manual_buttons.append(b)
        probe_run_button = ttk.Button(probe_row, text='RUN crossing probe', command=lambda: probe_request('probe_run'), state='disabled')
        probe_run_button.pack(side='left', padx=3)
        ttk.Label(area, text='Live motor angles — same connection and protections as IK').pack(pady=4)
        form = ttk.Frame(area)
        form.pack(fill='x', pady=5)
        for c, label in enumerate(('Motor', 'Actual °', 'Target °', 'Speed °/s', '', '')):
            ttk.Label(form, text=label).grid(row=0, column=c, padx=4)
        def manual(action, ident):
            nonlocal busy
            if busy or calculating:
                return
            try:
                data = ((ident, float(motor_targets[ident-1].get()), float(motor_speeds[ident-1].get()),
                         selected_acceleration())
                        if action == 'manual_move' else (ident, float(motor_speeds[ident-1].get())))
            except ValueError as exc:
                status.set(str(exc))
                return
            invalidate()
            stop.clear()
            busy = True
            commands.put((action, data, epoch))
        for i in range(4):
            r = i*2+1
            ttk.Label(form, text=f'ID{i+1}').grid(row=r, column=0, padx=5)
            ttk.Label(form, textvariable=motor_live[i], width=9).grid(row=r, column=1)
            ttk.Entry(form, textvariable=motor_targets[i], width=10).grid(row=r, column=2, padx=3)
            speed_widget = ttk.Spinbox(form, textvariable=motor_speeds[i], from_=.1, to=MAX_SPEED_DEG_S, increment=1, width=8)
            speed_widget.grid(row=r, column=3, padx=3)
            editable.append(speed_widget)
            for c, text, action in ((4, 'Move', 'manual_move'), (5, 'Apply speed', 'manual_speed')):
                b = ttk.Button(form, text=text, command=lambda a=action, j=i+1: manual(a, j))
                b.grid(row=r, column=c, padx=3)
                manual_buttons.append(b)
            ttk.Label(form, textvariable=motor_health[i]).grid(row=r+1, column=0, columnspan=6,
                                                              sticky='w', pady=(2, 10))
        for label, action in (('Clear / recheck', 'clear_fault'), ('Go HOME + clear', 'home')):
            b = ttk.Button(area, text=label, command=lambda a=action: recovery(a))
            b.pack(anchor='w', pady=2)
            torque_buttons.append(b)
        ttk.Button(area, text='Re-home / realign reference…', command=open_rehome).pack(anchor='w', pady=4)
        ttk.Button(area, text='Edit joint constraints…', command=open_limits).pack(anchor='w', pady=4)
        ttk.Label(area, textvariable=status, wraplength=600).pack(anchor='w', pady=8)
        ttk.Label(area, text='Angles are relative to straight-up HOME: all four joints are 0°.\n'
                  'Temperature ≥55°C continuously 5s; load ≥600/1000 continuously 1.5s.').pack(anchor='w')
        bind_keys(motor_panel)

    ttk.Button(controls, text='Open motor commands / live angles', command=open_motors).pack(fill='x', pady=3)
    ttk.Button(controls, text='Open ID2 crossing test', command=open_probe).pack(fill='x', pady=3)
    def open_rehome():
        nonlocal rehome_window
        if rehome_window is not None:
            rehome_window.show()
            return
        from .rehome_view import RehomeWindow
        def request(action, data):
            nonlocal busy
            if busy or calculating or closing:
                status.set('Stop/wait for the current operation before capturing HOME.')
                return False
            invalidate()
            busy = True
            commands.put((action, data, epoch))
            return True
        rehome_window = RehomeWindow(root, request, halt, lambda: torque('free'), lambda: torque('hold'))
        bind_keys(rehome_window.window)
    ttk.Button(controls, text='Re-home / realign reference…', command=open_rehome).pack(fill='x', pady=3)
    def open_limits():
        nonlocal limits_window
        if limits_window is not None:
            limits_window.show()
            return
        from .limits_view import LimitsWindow
        def request(action, data):
            nonlocal busy
            if busy or calculating or closing or not thread.is_alive():
                limits_window.info.set('Stop/wait for the current operation first.')
                return False
            invalidate()
            busy = True
            commands.put((action, data, epoch))
            return True
        limits_window = LimitsWindow(root, arm, request, halt, torque)
        if args.limits_draft:
            limits_window.load_draft(args.limits_draft)
        bind_keys(limits_window.window)
    ttk.Button(fixed_controls, text='Edit joint constraints…', command=open_limits).pack(fill='x', pady=3)
    def open_alignment():
        nonlocal alignment
        if alignment is not None:
            alignment.show()
            return
        from .alignment_view import AlignmentWindow
        open_motors()
        def request_sample(data):
            if busy or calculating or closing or not thread.is_alive():
                alignment.status.set('Wait for motor motion/calculation to finish before recording a camera pose.')
                return False
            commands.put(('camera_sample', data, epoch))
            return True
        def finger_updated(ray):
            view.set_index_finger(ray if ray is not None and ray['point_mm'] is not None else None)
            finger_target.update(ray, tracking_surface)
        alignment = AlignmentWindow(root, arm, safety.table_z, request_sample,
                                    view.set_calibration, view.set_calibration_test, stop_callback=halt,
                                    on_finger=finger_updated)
        alignment.tracking_surface = tracking_surface
        alignment.surface_mode = follow_mode
        bind_keys(alignment.window)
        if args.calibration:
            alignment.load_path(args.calibration)
    ttk.Button(controls, text='Open camera / four-mark alignment', command=open_alignment).pack(fill='x', pady=3)
    ttk.Label(controls, text='Shared speed above | temperature ≥55°C for 5s | load ≥600 for 1.5s',
              wraplength=420).pack(anchor="w", pady=2)
    ttk.Progressbar(controls, variable=movement_percent, maximum=100).pack(fill="x", pady=2)
    ttk.Label(controls, textvariable=movement_info, wraplength=420,
              font=("Arial", 10, "bold")).pack(anchor="w", pady=3)
    ttk.Label(controls, text=f"Floor clearance: {safety.floor_clearance:g} mm\nNonadjacent centerline gap: {safety.link_clearance:g} mm\n"
              "Checks joint limits, whole links, and paths.\nClearances are initial values, not measured body sizes.",
              wraplength=420).pack(pady=5)
    ttk.Label(controls, textvariable=motor_info, wraplength=420).pack(pady=5)
    ttk.Label(controls, textvariable=status, wraplength=420).pack(pady=5)
    details = tk.Text(controls, width=54, height=7)
    details.pack(fill="both", expand=True)
    for var in (xvar, yvar, tilt, azimuth, height, distance, common_speed, home_speed, reference, auto_angles, auto_height, fixed_distance):
        var.trace_add("write", invalidate)

    def stop_key(event):
        halt()
        return "break"

    root.bind_class("WorkspaceStopKeys", "<KeyPress-space>", stop_key)
    root.bind_class("WorkspaceStopKeys", "<KeyRelease-space>", lambda e: "break")
    root.bind_class("WorkspaceStopKeys", "<KeyPress-Escape>", stop_key)

    def bind_keys(widget):
        widget.bindtags(("WorkspaceStopKeys", *widget.bindtags()))
        for child in widget.winfo_children():
            bind_keys(child)
    bind_keys(root)
    if args.motor_panel:
        root.after(200, open_motors)
    if args.alignment:
        root.after(400, open_alignment)
    if args.limits:
        root.after(650, open_limits)
    if args.wrap_probe:
        root.after(800, open_probe)
    if args.rehome:
        root.after(900, open_rehome)

    def close():
        nonlocal closing
        closing = True
        halt()
        shutdown.set()
        if alignment is not None:
            alignment.closed.set()
    root.protocol("WM_DELETE_WINDOW", close)
    thread = threading.Thread(target=worker, daemon=True)
    thread.start()

    def poll():
        nonlocal busy, calculating, ready, preview_start, applying_substitution, latched_fault, motors_initialized, probe_ready, probe_start_raw, following
        nonlocal follow_mode, sphere_distance_displayed
        try:
            rows = frames.get_nowait()
            if all("raw" in row for row in rows):
                view.set_raw([r["raw"] for r in rows])
                if alignment is not None:
                    alignment.update_motors(rows)
                if limits_window is not None:
                    limits_window.update_motors(rows)
                q = arm.raw_to_angles([r['raw'] for r in rows], enforce_limits=False)
                probe_live.set(f"ID2: {q[1]:+.3f}°   RAW: {rows[1]['raw']}"+
                               ('   FREE' if rows[1].get('torque') == 0 else '   HOLD'))
                for i, (r, angle) in enumerate(zip(rows, q)):
                    motor_live[i].set(f'{angle:+.2f}')
                    motor_health[i].set(f"Raw {r['raw']} | load {r['load']}/1000 | {r['temperature']}°C")
                    if not motors_initialized:
                        motor_targets[i].set(f'{angle:.3f}')
                motors_initialized = True
                if latched_fault:
                    view.mark_fault(latched_fault)
                if ready and preview_start is not None and max(
                        abs(v) for v in arm.raw_deltas([r["raw"] for r in rows], preview_start)) > 2:
                    invalidate()
                    status.set("Arm moved since preview. Calculate a fresh path.")
                if probe_ready and probe_start_raw is not None and max(map(abs, arm.raw_deltas([r['raw'] for r in rows], probe_start_raw))) > 2:
                    probe_ready = False
                    status.set('Arm moved since crossing preview; preview again.')
                motor_info.set(" | ".join(f"ID{r['id']}: {r['raw']}"+
                    (f" {'FREE' if r['torque']==0 else 'HOLD'}" if "torque" in r else "") for r in rows))
            else:
                view.mark_fault("Incomplete feedback; last-known model")
        except queue.Empty:
            pass
        while True:
            try:
                kind, value = events.get_nowait()
            except queue.Empty:
                break
            if kind == 'follow_mode':
                if following and value['token'] == epoch:
                    follow_mode = value['mode']
                    follow_mode_label.set('Tracking mode: Desk' if follow_mode == 'table' else 'Tracking mode: Sphere')
                    view.set_target(None)
                    if alignment is not None:
                        alignment.surface_mode = follow_mode
                        alignment.update_finger()
                continue
            if kind == 'follow_distance':
                if following and value['token'] == epoch:
                    display = f"{value['distance']:g}"
                    if value['mode'] == 'sphere':
                        if sphere_distance.get() == sphere_distance_displayed:
                            sphere_distance.set(display)
                        sphere_distance_displayed = display
                    else:
                        applying_substitution = True
                        try:
                            distance.set(display)
                        finally:
                            applying_substitution = False
                    gesture = {'thumb_up': 'Thumbs up', 'thumb_down': 'Thumbs down', 'manual': 'Sphere distance set'}
                    status.set(f"{gesture.get(value['gesture'], 'Adjusting distance')} · preferred distance {display} mm")
                continue
            if kind == 'follow_status':
                if following and value['token'] == epoch:
                    status.set(value['message'])
                    movement_info.set(value['message'])
                    latched_fault = None
                    view.error = None
                continue
            if kind == 'follow_plan':
                if following and value['token'] == epoch:
                    p = value['plan']
                    if p.get('transition_mode'):
                        view.set_target(None)
                        view.set_goal(p['end'])
                        label = 'Desk' if p['transition_mode'] == 'table' else 'Sphere'
                        status.set(f'V sign accepted. {label} tracking resumes when the camera is aimed.')
                        movement_info.set('LOWERING TOWARD DESK' if label == 'Desk' else 'RAISING TO LEVEL')
                        latched_fault = None
                        continue
                    point = p['tracking_target_mm']
                    view.set_target(point)
                    view.set_goal(p['end'])
                    preferred = p['preferred_camera_target_distance_mm']
                    planned = p['camera_target_distance_mm']
                    distance_text = f'distance {planned:.1f} mm'
                    if not math.isclose(planned, preferred):
                        distance_text += f' (preferred {preferred:g} mm)'
                    if p['tracking_surface'] == 'sphere':
                        distance_text += f" | tilt {p['elevation_deg']:+.1f}° from horizontal"
                    movement_info.set(f"FOLLOWING: {p['tracking_surface']} ({point[0]:.1f}, {point[1]:.1f}, {point[2]:.1f}) mm; "
                                      f"{distance_text}; {p['speed_deg_s']:g} degrees/s. STOP / Space / Escape holds.")
                    latched_fault = None
                continue
            if kind == 'camera_sample':
                if alignment is not None:
                    alignment.receive_sample(value)
                continue
            elif kind == 'probe_preview':
                busy = False
                if value['token'] == epoch:
                    latched_fault = None
                    view.error = None
                    probe_ready = True
                    probe_start_raw = value['plan']['start']
                    view.set_goal(value['plan']['end'])
                    details.delete('1.0', 'end'); details.insert('end', json.dumps(value['plan'], indent=2))
                    status.set('Crossing preview ready. Support the arm; click RUN crossing probe in the motor panel.')
                continue
            elif kind == 'probe_result':
                busy = calculating = ready = probe_ready = False
                view.set_goal()
                message = value.get('reason', value['status'])+' | Record: '+value['record']
                status.set(message); movement_info.set(message)
                details.delete('1.0', 'end'); details.insert('end', json.dumps(value, indent=2))
                if value['status'] == 'short_path_confirmed':
                    latched_fault = None
                else:
                    latched_fault = message
                    view.mark_fault(message)
                continue
            elif kind in ('limits_captured', 'limits_saved', 'limits_error'):
                busy = calculating = ready = False
                if kind == 'limits_saved':
                    view.arm = arm
                    view.set_goal()
                    view.set_safety(safety, safety.sample_workspace())
                    if alignment is not None:
                        alignment.reset_for_home(arm, reason='Joint constraints')
                    if limits_window is not None:
                        limits_window.set_arm(arm)
                    try:
                        safety.check_raw(value['raw'])
                        latched_fault = None
                        view.set_raw(value['raw'])
                    except ValueError as exc:
                        latched_fault = str(exc)
                        view.mark_fault(latched_fault)
                    status.set('Joint constraints saved and active. Calculate a fresh IK preview.')
                elif kind == 'limits_error':
                    status.set('Constraints not changed: '+str(value))
                if limits_window is not None:
                    limits_window.receive(kind, value)
                continue
            elif kind == 'cleared':
                latched_fault = None
                busy = calculating = ready = False
                view.error = None
                view.set_goal()
                view.draw()
                status.set(str(value))
                movement_info.set(str(value))
                details.insert('end', '\n'+str(value)+'\n')
                details.see('end')
                continue
            elif kind in ('rehome_preview', 'rehome_saved', 'rehome_error'):
                busy = calculating = ready = False
                if rehome_window is not None:
                    rehome_window.receive(kind, value)
                if kind == 'rehome_saved':
                    latched_fault = None
                    view.arm = arm
                    view.set_goal()
                    view.set_calibration({}, None)
                    view.set_safety(safety, safety.sample_workspace())
                    view.set_raw(value['raw'])
                    if limits_window is not None:
                        limits_window.set_arm(arm)
                    camera_retained = False
                    if alignment is not None:
                        camera_retained = alignment.reset_for_home(arm)
                    q = arm.raw_to_angles(value['raw'])
                    for i, angle in enumerate(q):
                        motor_targets[i].set(f'{angle:.3f}')
                    status.set('HOME reference corrected. IK previews cleared; motors unchanged. '+
                               ('Fitted camera parameters retained; table marks discarded.' if camera_retained else 'Camera alignment must be loaded/captured.'))
                    movement_info.set('HOME corrected. Calculate a new IK preview before moving.')
                elif kind == 'rehome_error':
                    status.set('HOME was not changed: '+str(value))
                else:
                    status.set('Aligned HOME readings ready to review. Save from the re-home window.')
                continue
            elif kind == "capture":
                calculating = False
                if value["token"] != epoch:
                    continue
                live = value["live"]
                applying_substitution = True
                try:
                    xvar.set(f"{live['table_hit_mm'][0]:.9f}")
                    yvar.set(f"{live['table_hit_mm'][1]:.9f}")
                    angle = live["elevation_deg"] if reference.get() == "From table" else 90-live["elevation_deg"]
                    tilt.set(f"{angle:.9f}")
                    azimuth.set(f"{beam_to_camera_side(live['azimuth_deg']):.9f}")
                    height.set(f"{live['position_mm'][2]:.9f}")
                    distance.set(f"{math.dist(live['position_mm'], live['table_hit_mm']):.9f}")
                finally:
                    applying_substitution = False
                view.set_target(live["table_hit_mm"])
                adjustment_info.set("Copied measured beam. Calculate should reproduce this pose within encoder rounding.")
                status.set("Live target/angles copied. Click Calculate to check the FK → IK round trip; no motion.")
                details.delete("1.0", "end")
                details.insert("end", json.dumps(live, indent=2))
            elif kind == "plan":
                calculating = False
                if value["token"] != epoch:
                    continue
                plan = value["plan"]
                latched_fault = None
                applying_substitution = True
                try:
                    height.set(f"{plan['height_mm']:.9f}")
                finally:
                    applying_substitution = False
                height_mode = 'from distance' if plan.get('distance_fixed') else 'automatic' if plan['height_automatic'] else 'fixed'
                height_info = f"Source Z {plan['height_mm']:.1f} mm ({height_mode})."
                if 'camera_target_distance_mm' in plan:
                    height_info += f" Camera–target distance {plan['camera_target_distance_mm']:.1f} mm ({'fixed' if plan.get('distance_fixed') else 'calculated'})."
                height_info += f" Base yaw {plan['angles_deg'][0]:.2f}°; camera side {beam_to_camera_side(plan['azimuth_deg']):.2f}°; light travel {plan['azimuth_deg']:.2f}°."
                if plan.get("angles_adjusted"):
                    requested_tilt = plan["requested_elevation_deg"] if reference.get() == "From table" else 90-plan["requested_elevation_deg"]
                    effective_tilt = plan["elevation_deg"] if reference.get() == "From table" else 90-plan["elevation_deg"]
                    adjustment_info.set(f"AUTO-SUBSTITUTED: tilt {requested_tilt:.2f}° → {effective_tilt:.2f}°; "
                                        f"camera side {plan['requested_source_azimuth_deg']:.2f}° → {plan['source_azimuth_deg']:.2f}°. "+height_info)
                else:
                    adjustment_info.set("Requested angles are feasible. "+height_info)
                if plan.get('target_behind_base_heading'):
                    low, high = plan.get('limits_used_deg', [(None, None)])[0]
                    extra = (f" Target bearing {plan['target_bearing_deg']:.1f}°; saved base range {low:.1f}°…{high:.1f}°."
                             if low is not None else '')
                    adjustment_info.set(adjustment_info.get()+' FOLDED-BACK POSTURE: target is behind the base heading.'+extra)
                preview_start = plan["start"]
                ready = True
                view.set_goal(plan["end"])
                largest = max(map(abs, arm.raw_deltas(plan["end"], plan["start"])))
                movement_percent.set(0.)
                if largest <= POSITION_TOLERANCE_RAW:
                    movement_info.set("Already at this goal within encoder tolerance. No movement is needed.")
                else:
                    movement_info.set(f"Largest joint move: {largest*360/arm.counts:.2f}°. "
                                      f"About {largest/speed_to_raw(float(common_speed.get()), arm.counts):.1f} s nominal at {float(common_speed.get()):g}°/s.")
                status.set(f"Red preview ready. Path certified; rounded beam spot error {plan['rounded_spot_error_mm']:.2f} mm (model).")
                details.delete("1.0", "end")
                details.insert("end", json.dumps(plan, indent=2))
            else:
                if kind == "message" and value.startswith(("temperature diagnostics ", "fault diagnostics ")):
                    details.insert("end", "\n"+value+"\n")
                    details.see("end")
                    continue
                if kind == "message" and value.startswith("feedback "):
                    feedback = json.loads(value[len("feedback "):])
                    movement_percent.set(feedback["measured_progress_percent"])
                    remaining = max(map(abs, arm.raw_deltas(feedback["target_raw"], feedback["raw"])))
                    movement_info.set(f"Measured joint progress: {feedback['measured_progress_percent']:.1f}% | "
                                      f"largest remaining: {remaining} counts\n"
                                      f"Nominal ramp remaining: {feedback['remaining_estimate_s']:.1f} s")
                    # Keep full feedback in the log; do not replace the visible
                    # movement status with a multi-line raw JSON payload.
                    continue
                details.insert("end", f"\n{kind}: {value}\n")
                details.see("end")
                status.set(str(value))
                if kind in ("fault", "done", "closed", "cancelled"):
                    following = False
                    busy = calculating = ready = False
                    view.set_goal()
                if kind in ("fault", "closed"):
                    latched_fault = str(value)
                    movement_info.set("MOVEMENT STOPPED: "+str(value))
                    view.mark_fault(str(value))
                elif kind == "done":
                    movement_info.set(str(value))
        active = busy or calculating or closing or not thread.is_alive()
        follow_button.config(text='STOP FINGER FOLLOW' if following else 'START FINGER FOLLOW',
                             command=halt if following else start_follow,
                             state='normal' if following else 'disabled' if active else 'normal')
        for widget in editable:
            widget.config(state="disabled" if active else ("readonly" if widget is combo else "normal"))
        height_entry.config(state="disabled" if active or auto_height.get() or fixed_distance.get() else "normal")
        height_checkbox.config(state='disabled' if active or fixed_distance.get() else 'normal')
        distance_entry.config(state='normal' if fixed_distance.get() and not active else 'disabled')
        calculate_button.config(state="disabled" if active else "normal")
        for button in torque_buttons:
            button.config(state="disabled" if active else "normal")
        for button in manual_buttons:
            button.config(state='disabled' if active else 'normal')
        start_button.config(state="normal" if ready and not active else "disabled")
        if probe_run_button is not None:
            probe_run_button.config(state='normal' if probe_ready and not active and not probe_blocked else 'disabled')
        if probe_preview_button is not None:
            near = view.raw is not None and (1 <= view.raw[1] <= 8 or 4088 <= view.raw[1] <= 4094)
            probe_preview_button.config(state='normal' if near and not active else 'disabled')
        if closing and not thread.is_alive():
            logfile.close()
            root.destroy()
            return
        root.after(50, poll)
    root.after(50, poll)
    root.mainloop()


if __name__ == "__main__":
    main()
