"""Operator-guided HOME correction; physical pose must be aligned by the user."""
import tkinter as tk
from tkinter import ttk


class RehomeWindow:
    def __init__(self, parent, request, stop, free, hold):
        self.request = request
        self.candidate = None
        self.window = tk.Toplevel(parent)
        self.window.title('Lamp — re-home / realign reference')
        self.window.geometry('730x570+60+50')
        self.window.protocol('WM_DELETE_WINDOW', self.window.withdraw)
        area = ttk.Frame(self.window, padding=14)
        area.pack(fill='both', expand=True)
        tk.Button(area, text='STOP / HOLD', command=stop, bg='#bd1825', fg='white',
                  font=('Arial', 20, 'bold')).pack(fill='x', pady=5)
        ttk.Label(area, text='Correct the HOME reference', font=('Arial', 14, 'bold')).pack(anchor='w', pady=8)
        ttk.Label(area, text='1. Support the arm; use Free all if aligning by hand.\n'
                  '2. Place selected joints in their physical HOME pose: all links straight UP,\n'
                  '   head in line with the arm, base facing its original forward direction.\n'
                  '3. Read the pose, review the new encoder references, then save.\n'
                  'Saving updates software HOME and the selected servos’ stored position limits.\n'
                  'Keep joints supported and free while their limits are written.',
                  wraplength=690).pack(anchor='w', pady=5)
        row = ttk.Frame(area)
        row.pack(fill='x', pady=5)
        ttk.Button(row, text='Free all — support arm', command=free).pack(side='left', padx=3)
        ttk.Button(row, text='Hold all here', command=hold).pack(side='left', padx=3)
        self.selected = [tk.BooleanVar(value=True) for _ in range(4)]
        row = ttk.Frame(area)
        row.pack(fill='x', pady=5)
        for i, var in enumerate(self.selected):
            ttk.Checkbutton(row, text=f'ID{i+1}', variable=var, command=self.changed).pack(side='left', padx=12)
        ttk.Button(area, text='READ ALIGNED POSE (no motion)', command=self.preview).pack(fill='x', pady=7)
        self.info = tk.StringVar(value='No encoder reference has been changed.')
        ttk.Label(area, textvariable=self.info, wraplength=690, font=('Consolas', 10)).pack(anchor='w', pady=8)
        self.save_button = ttk.Button(area, text='SAVE THIS ALIGNED POSE AS HOME', command=self.save, state='disabled')
        self.save_button.pack(fill='x', pady=6)
        ttk.Label(area, text='HOME joint angles remain [0°, 0°, 0°, 0°]. Raw limits move with the corrected zero\n'
                  'to preserve their calibrated angle ranges. Previous configuration is backed up.\n'
                  'Saving clears IK previews; fitted camera rays remain valid with unchanged mounting.',
                  wraplength=690).pack(anchor='w', pady=6)

    def show(self):
        self.window.deiconify()
        self.window.lift()

    def changed(self):
        self.candidate = None
        self.save_button.config(state='disabled')

    def preview(self):
        self.changed()
        if self.request('rehome_preview', {'selected': [v.get() for v in self.selected]}):
            self.info.set('Reading a stationary encoder sample...')

    def save(self):
        if self.candidate and self.request('rehome_save', self.candidate):
            self.save_button.config(state='disabled')
            self.info.set('Checking that the aligned pose is still stationary, then saving...')

    def receive(self, kind, data):
        if kind == 'rehome_preview':
            if tuple(data['selected']) != tuple(v.get() for v in self.selected):
                self.changed()
                self.info.set('Joint selection changed. Read the aligned pose again.')
                return
            self.candidate = data
            lines = [f"ID{i+1}: old HOME {old:4d} → new HOME {new:4d}  (shift {delta:+d} counts)"
                     for i, (old, new, delta) in enumerate(zip(data['old_home_raw'], data['new_home_raw'], data['delta_raw']))]
            lines.extend(f"ID{i+1}: firmware limits {data['safe_min_raw'][i]}..{data['safe_max_raw'][i]}"
                         for i, selected in enumerate(data['selected']) if selected)
            if data['limits_clipped_at_encoder_boundary']:
                lines.append('Some safe ranges shrink at encoder 0/4095; no wraparound is enabled.')
            self.info.set('\n'.join(lines))
            self.save_button.config(state='normal')
        elif kind == 'rehome_saved':
            self.changed()
            self.info.set('HOME saved and firmware limits verified.\nBackup: '+data['backup'])
        else:
            self.info.set(str(data))
            self.changed()
