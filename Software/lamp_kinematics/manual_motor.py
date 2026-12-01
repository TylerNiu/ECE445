"""Direct joint-angle controls with live feedback; no software stall timer."""
import argparse
import json
import math
import queue
import threading
import time
import tkinter as tk
from tkinter import ttk

from .arm_view import ArmView
from .calibration_actions import free_joint, hold_joint
from .model import Arm
from .motion import checked_feedback, hold_healthy
from .safety import SafetyModel
from .servo_bus import ServoBus, ServoFault
from .servo_routes import require_verified_route
from .motor_speed import MAX_SPEED_DEG_S, speed_to_raw, DEFAULT_ACCELERATION, validate_acceleration


def send_target(bus, arm, safety, ident, angle, speed, stop, monitor=None, *, acceleration=DEFAULT_ACCELERATION):
    """Send one full position goal; verify the whole independently moving box."""
    if ident not in (1, 2, 3, 4) or not math.isfinite(angle):
        raise ValueError('Invalid joint/angle')
    validate_acceleration(acceleration)
    speed_to_raw(speed, arm.counts)
    if stop.is_set():
        return
    feedback = monitor.read(bus, arm) if monitor else checked_feedback(bus, arm)
    actual = tuple(f['raw'] for f in feedback)
    torque = [bus.read(i, 40, 1)[0] for i in range(1, 5)]
    previous = [int.from_bytes(bus.read(i, 42, 2), 'little') if torque[i-1] else actual[i-1]
                for i in range(1, 5)]
    q = list(arm.raw_to_angles(actual))
    q[ident-1] = angle
    target = arm.angles_to_raw(q)[ident-1]
    upcoming = list(previous)
    upcoming[ident-1] = target
    safety.validate_raw_transition(actual, previous, upcoming)
    require_verified_route(arm, actual, previous, check_target_margin=False)
    require_verified_route(arm, actual, upcoming)
    if stop.is_set():
        return
    raw_speed = speed_to_raw(speed, arm.counts)
    bus.position(ident, target, speed=raw_speed, acceleration=acceleration)
    if not stop.is_set() and not torque[ident-1]:
        bus.write(ident, 40, (1,))
    return {'id': ident, 'target_raw': target, 'target_angle_deg': angle,
            'start_raw': actual, 'end_raw': tuple(upcoming),
            'speed_deg_s': raw_speed*360/arm.counts}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--port', default='COM12')
    args = parser.parse_args()
    arm = Arm.load()
    safety = SafetyModel.load(arm)
    commands, events = queue.Queue(), queue.Queue()
    stop, shutdown = threading.Event(), threading.Event()
    epoch = 0
    log = open('manual-motor.log', 'a', encoding='utf-8', buffering=1)

    def emit(kind, value):
        events.put((kind, value))
        if kind != 'frame':
            log.write(json.dumps({'time': time.time(), 'event': kind, 'value': value})+'\n')

    def worker():
        bus = None
        active, fault = False, False
        try:
            bus = ServoBus(args.port)
            emit('status', 'Connected read-only. Enter a joint angle and click Move.')
            while not shutdown.is_set():
                try:
                    if stop.is_set() and active:
                        emit('status', hold_healthy(bus, arm))
                        active = False
                    try:
                        action, data, token = commands.get_nowait()
                    except queue.Empty:
                        action = None
                    if action and token == epoch:
                        if action == 'move':
                            if fault:
                                raise ValueError('Clear the fault before a new move')
                            result = send_target(bus, arm, safety, *data, stop)
                            if result:
                                active = True
                                emit('command', result)
                        elif action == 'speed':
                            ident, value = data
                            if fault or stop.is_set():
                                raise ValueError('Clear the fault/STOP before applying speed')
                            checked_feedback(bus, arm)
                            raw_speed = speed_to_raw(value, arm.counts)
                            if not stop.is_set():
                                bus.write(ident, 46, raw_speed.to_bytes(2, 'little'))
                                emit('status', f'ID{ident} speed updated to {raw_speed*360/arm.counts:.2f}°/s')
                        elif action == 'clear':
                            f = checked_feedback(bus, arm)
                            safety.check_raw([row['raw'] for row in f])
                            fault = False
                            stop.clear()
                            emit('clear', 'Healthy feedback confirmed. Manual controls ready.')
                        elif action in ('hold', 'free'):
                            active = False
                            for ident in range(1, 5):
                                if token != epoch or shutdown.is_set():
                                    break
                                if action == 'hold':
                                    hold_joint(bus, arm, ident)
                                else:
                                    free_joint(bus, ident)
                            emit('status', f'{action.title()} command finished.')
                    f = checked_feedback(bus, arm)
                    raw = [row['raw'] for row in f]
                    safety.check_raw(raw)
                    q = arm.raw_to_angles(raw)
                    rows = []
                    for ident, (row, angle) in enumerate(zip(f, q), 1):
                        goal = int.from_bytes(bus.read(ident, 42, 2), 'little')
                        rows.append({**row, 'angle': angle, 'goal': goal,
                                     'torque': bus.read(ident, 40, 1)[0]})
                    emit('frame', rows)
                except Exception as exc:
                    if not fault:
                        stop.set()
                        if active:
                            skip = (exc.ident,) if isinstance(exc, ServoFault) and exc.inhibit_writes and exc.ident else ()
                            emit('status', hold_healthy(bus, arm, skip))
                        active, fault = False, True
                        emit('fault', str(exc))
                shutdown.wait(.08)
        except Exception as exc:
            emit('fault', str(exc))
        finally:
            if bus:
                if active:
                    emit('status', hold_healthy(bus, arm))
                bus.close()
            emit('closed', 'Connection closed.')

    root = tk.Tk()
    root.title('Lamp — direct motor angles and speed')
    root.geometry('1320x760+0+40')
    root.minsize(1140, 680)
    left = ttk.Frame(root, padding=12)
    left.pack(side='left', fill='y')
    view = ArmView(root, arm)
    view.set_safety(safety)
    view.pack(side='right', fill='both', expand=True)
    status = tk.StringVar(value='Connecting read-only...')
    closing = blocked = False
    initialized = False
    moves = []
    live, target, speed, health = [], [], [], []

    def halt():
        nonlocal epoch
        epoch += 1
        stop.set()
        status.set('STOP requested; hold acknowledgements follow.')

    tk.Button(left, text='STOP / HOLD', command=halt, bg='#bd1825', fg='white',
              font=('Arial', 25, 'bold'), height=2).pack(fill='x', pady=6)
    ttk.Label(left, text='DIRECT MOTOR CONTROL — no one-second stall cutoff',
              font=('Arial', 11, 'bold')).pack(pady=8)
    ttk.Label(left, text='Joint degrees: upright HOME = ID1 0°, ID2 90°, ID3 0°, ID4 0°.\n'
              'Move sends the entered angle. Speed can be changed while moving.\n'
              'Joint limits, collision checks, load and temperature protection stay active.',
              wraplength=600).pack(anchor='w', pady=6)
    form = ttk.Frame(left)
    form.pack(fill='x', pady=6)
    for col, text in enumerate(('Motor', 'Actual °', 'Enter angle °', 'Speed °/s', '', '')):
        ttk.Label(form, text=text).grid(row=0, column=col, padx=4, pady=5)

    def submit(action, ident):
        nonlocal epoch
        try:
            values = (ident, float(target[ident-1].get()), float(speed[ident-1].get())) if action == 'move' else (ident, float(speed[ident-1].get()))
        except ValueError:
            status.set('Enter a numeric angle and speed.')
            return
        epoch += 1
        stop.clear()
        commands.put((action, values, epoch))

    for index in range(4):
        live.append(tk.StringVar(value='—'))
        target.append(tk.StringVar(value='0'))
        speed.append(tk.StringVar(value='5'))
        health.append(tk.StringVar(value='Waiting for feedback'))
        row = 1+index*2
        ttk.Label(form, text=f'ID{index+1}', font=('Arial', 11, 'bold')).grid(row=row, column=0, padx=5)
        ttk.Label(form, textvariable=live[index], width=9, font=('Consolas', 12)).grid(row=row, column=1)
        ttk.Entry(form, textvariable=target[index], width=11).grid(row=row, column=2, padx=4)
        ttk.Spinbox(form, textvariable=speed[index], from_=.1, to=MAX_SPEED_DEG_S, increment=.5, width=8).grid(row=row, column=3, padx=4)
        for col, text, action in ((4, 'Move', 'move'), (5, 'Apply speed', 'speed')):
            button = ttk.Button(form, text=text, command=lambda a=action, i=index+1: submit(a, i))
            button.grid(row=row, column=col, padx=3)
            moves.append(button)
        ttk.Label(form, textvariable=health[index]).grid(row=row+1, column=0, columnspan=6, sticky='w', pady=(2, 12))

    buttons = ttk.Frame(left)
    buttons.pack(fill='x', pady=8)
    for text, action in (('Hold all here', 'hold'), ('Free all', 'free'), ('Read / clear fault', 'clear')):
        def request(a=action):
            nonlocal epoch
            epoch += 1
            if a in ('hold', 'free'):
                stop.set()
            commands.put((a, None, epoch))
        ttk.Button(buttons, text=text, command=request).pack(side='left', padx=4)
    ttk.Label(left, textvariable=status, wraplength=600, foreground='#8a1900').pack(anchor='w', pady=8)
    ttk.Label(left, text='Space / Escape stop. Support the arm before Free.\n'
              'Staying short of a target is displayed; it does not trigger a stall fault.', wraplength=600).pack(anchor='w', pady=8)
    thread = threading.Thread(target=worker, daemon=True)
    thread.start()

    def close():
        nonlocal closing
        closing = True
        halt()
        shutdown.set()
    root.protocol('WM_DELETE_WINDOW', close)
    def key(event):
        halt()
        return 'break'
    root.bind_class('ManualStop', '<KeyPress-space>', key)
    root.bind_class('ManualStop', '<KeyRelease-space>', lambda e: 'break')
    root.bind_class('ManualStop', '<KeyPress-Escape>', key)
    def bind(widget):
        widget.bindtags(('ManualStop', *widget.bindtags()))
        for child in widget.winfo_children():
            bind(child)
    bind(root)

    def poll():
        nonlocal initialized, blocked
        while not events.empty():
            kind, value = events.get_nowait()
            if kind == 'frame':
                raw = [row['raw'] for row in value]
                view.set_raw(raw)
                if blocked:
                    view.mark_fault('Manual motion paused; read/clear fault before moving.')
                for i, row in enumerate(value):
                    live[i].set(f'{row["angle"]:+.2f}')
                    q = list(raw)
                    q[i] = row['goal']
                    try:
                        goal_angle = arm.raw_to_angles(q, enforce_limits=False)[i]
                        goal_text = f'{goal_angle:+.2f}°'
                    except ValueError:
                        goal_text = str(row['goal'])
                    health[i].set(f'Raw {row["raw"]} | goal {goal_text} | '
                                  f'{"HOLD" if row["torque"] else "FREE"} | load {row["load"]}/1000 | {row["temperature"]}°C')
                    if not initialized:
                        target[i].set(f'{row["angle"]:.3f}')
                initialized = True
            elif kind == 'command':
                status.set(f'ID{value["id"]} target {value["target_angle_deg"]:.2f}° at {value["speed_deg_s"]:.2f}°/s. '
                           'Watching actual feedback; no stall timer.')
            else:
                status.set(str(value))
                if kind == 'fault':
                    blocked = True
                    view.mark_fault(str(value))
                elif kind == 'clear':
                    blocked = False
            for button in moves:
                button.config(state='disabled' if blocked or closing else 'normal')
        if closing and not thread.is_alive():
            log.close()
            root.destroy()
            return
        root.after(60, poll)
    root.after(60, poll)
    root.mainloop()


if __name__ == '__main__':
    main()
