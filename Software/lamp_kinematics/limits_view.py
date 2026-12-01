"""Quick joint-limit teaching with the controller's shared read-only feedback."""
import time
import json
from pathlib import Path
import tkinter as tk
from tkinter import ttk

from .joint_limits import angle_limits, raw_intervals, propose_limits
from .scroll_panel import ScrollPanel


class LimitsWindow:
    def __init__(self, parent, arm, request, stop, torque):
        self.arm, self.request = arm, request
        self.window = tk.Toplevel(parent)
        self.window.title('Lamp — edit joint constraints')
        self.window.geometry('900x610+40+40')
        self.window.protocol('WM_DELETE_WINDOW', self.window.withdraw)
        tk.Button(self.window, text='STOP / HOLD', command=stop, bg='#bd1825', fg='white',
                  font=('Arial', 18, 'bold')).pack(fill='x', padx=10, pady=5)
        panel = ScrollPanel(self.window); panel.pack(fill='both', expand=True)
        area = panel.content
        ttk.Label(area, text='1. Support the arm and Free the joint you are teaching.\n'
                  '2. Move it by hand to a safe end position; click Use current under MIN or MAX.\n'
                  '3. Repeat at the other end, then Save. You can also type limits in degrees.\n'
                  'Leave clearance before mechanical stops. Saving does not move motors.',
                  wraplength=850).pack(anchor='w', pady=7)
        self.minimum = [tk.StringVar() for _ in range(4)]
        self.maximum = [tk.StringVar() for _ in range(4)]
        self.live = [tk.StringVar(value='Waiting...') for _ in range(4)]
        self.info = tk.StringVar(value='Software constraints only. HOME references and servo EEPROM stay unchanged.')
        self.last_feedback = 0.
        table = ttk.Frame(area); table.pack(fill='x', pady=5)
        for c, text in enumerate(('Joint', 'Actual ° / raw', 'MIN °', '', 'MAX °', '', 'Torque')):
            ttk.Label(table, text=text).grid(row=0, column=c, padx=5)
        for i, label in enumerate(('ID1 base', 'ID2 shoulder', 'ID3 elbow', 'ID4 wrist')):
            r = i+1
            ttk.Label(table, text=label).grid(row=r, column=0, padx=4, pady=12)
            ttk.Label(table, textvariable=self.live[i], width=17).grid(row=r, column=1)
            ttk.Entry(table, textvariable=self.minimum[i], width=10).grid(row=r, column=2)
            ttk.Button(table, text='Use current', command=lambda j=i: self.capture(j, 'min')).grid(row=r, column=3, padx=3)
            ttk.Entry(table, textvariable=self.maximum[i], width=10).grid(row=r, column=4)
            ttk.Button(table, text='Use current', command=lambda j=i: self.capture(j, 'max')).grid(row=r, column=5, padx=3)
            row = ttk.Frame(table); row.grid(row=r, column=6)
            ttk.Button(row, text='Free', command=lambda j=i: torque('free', (j+1,))).pack(side='left')
            ttk.Button(row, text='Hold', command=lambda j=i: torque('hold', (j+1,))).pack(side='left')
        ttk.Button(area, text='SAVE CONSTRAINTS (no movement)', command=self.save).pack(fill='x', pady=8)
        ttk.Button(area, text='Discard edits / reload saved constraints', command=lambda: self.set_arm(self.arm)).pack(fill='x')
        ttk.Label(area, textvariable=self.info, wraplength=840, foreground='#a00000', font=('Arial', 10, 'bold')).pack(anchor='w', pady=10)
        self.active_info = tk.StringVar()
        ttk.Label(area, textvariable=self.active_info, wraplength=840).pack(anchor='w', pady=6)
        ttk.Label(area, text='Joint angles are relative to straight-up HOME: [0, 0, 0, 0]°.\n'
                  'Captured limits may be outside the old constraints. Save to apply new ranges to IK and motion.\n'
                  'Tabletop/collision and motor health protections remain active.', wraplength=840).pack(anchor='w')
        self.set_arm(arm)

    def show(self):
        self.window.deiconify(); self.window.lift()

    def load_draft(self, path):
        data = json.loads(Path(path).read_text(encoding='utf-8'))
        for i in range(4):
            self.minimum[i].set(str(data['minimum'][i])); self.maximum[i].set(str(data['maximum'][i]))
        self.info.set('UNSAVED draft restored in HOME-relative degrees. Wrapped encoder ranges are supported; Save to apply.')

    def set_arm(self, arm):
        self.arm = arm
        low, high = angle_limits(arm)
        for i in range(4):
            self.minimum[i].set(f'{low[i]:.9f}'); self.maximum[i].set(f'{high[i]:.9f}')
        self.active_info.set('ACTIVE saved limits: '+ ' | '.join(f'ID{i+1}: {low[i]:.2f}° … {high[i]:.2f}°' for i in range(4)))
        self.active_info.set(self.active_info.get()+'\nEquivalent raw intervals: '+
                             ' | '.join(f'ID{i+1}: '+ ' or '.join(f'{lo}…{hi}' for lo, hi in raw_intervals(arm, i)) for i in range(4)))

    def update_motors(self, rows):
        self.last_feedback = time.monotonic()
        q = self.arm.raw_to_angles([r['raw'] for r in rows], enforce_limits=False)
        for i, angle in enumerate(q):
            torque = 'FREE' if rows[i].get('torque') == 0 else 'HOLD' if rows[i].get('torque') == 1 else '?'
            self.live[i].set(f'{angle:+.2f} / {rows[i]["raw"]} {torque}')

    def capture(self, index, edge):
        if time.monotonic()-self.last_feedback > .8:
            self.info.set('Waiting for fresh motor feedback.'); return
        if self.request('limits_capture', {'index': index, 'edge': edge}):
            self.info.set('Reading a stationary encoder sample; hold the joint still...')

    def save(self):
        try:
            low = [float(v.get()) for v in self.minimum]
            high = [float(v.get()) for v in self.maximum]
            propose_limits(self.arm, low, high)
            if self.request('limits_save', {'minimum': low, 'maximum': high}):
                self.info.set('Saving and backing up constraints...')
        except ValueError as exc:
            self.info.set('NOT SAVED. Previous limits remain active. '+str(exc))

    def receive(self, kind, value):
        if kind == 'limits_captured':
            values = self.minimum if value['edge'] == 'min' else self.maximum
            values[value['index']].set(f'{value["angle"]:.9f}')
            self.info.set(f'ID{value["index"]+1} {value["edge"]} captured at {value["angle"]:.2f}°. Save when ready.')
        elif kind == 'limits_saved':
            self.info.set('Constraints saved and active. Backup: '+value['backup'])
        else:
            self.info.set('Constraints not changed: '+str(value))
