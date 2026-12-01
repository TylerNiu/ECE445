# Supervised ID2 raw-zero crossing test

## Result: unsafe crossing reported, test disabled

On 2026-11-11 the operator manually observed raw zero crossing followed by the
motor reversing and attempting a full rotation. This is an operator observation,
not a captured successful/failed instrumented probe trace. The evidence is saved
under `captures/wrap-tests/operator-report-1794441291099551900.json`; the persistent
`config/wrap-probe-lock.json` disables further probes. Ordinary crossing routes
remain blocked. A subsequent read-only snapshot found ID2 raw 875, mode 0,
phase 12, hardware angle limits 0..4095, offset bytes [85, 0], firmware/model
bytes [3, 10, 0, 9, 3]. No EEPROM or mode changes were made.

Preferred next correction: recenter the encoder near physical HOME and update
the corresponding software raw reference/bounds, preserving HOME-relative joint
angles and fitted camera rays. This moves the raw boundary out of the working
range. Do not remove the lockout or assume modulo position goals select the
desired physical travel direction. The setup instructions below are historical;
the probe is currently disabled.

## Historical test setup

Open the motor panel; use the crossing buttons at its top. Startup is read-only.

1. Support the arm with the shoulder clear of the table, brackets and stops.
2. Click **Free ID2** and position it manually near raw 4–8. Other joints keep
   their existing torque states. Do not force joints marked HOLD.
3. Hold it still and click **Preview crossing (no motion)**. The preview checks
   fresh stationary encoders, health, joint constraints and geometric clearance.
4. Click **RUN crossing probe** while watching the arm and keeping Stop accessible.

Only ID2 receives commands. The native goal crosses raw zero by approximately
12 counts (1.05 degrees), with speed register 10 (nominal 0.9 degrees/s for the
current unit setting). A short-path response rolls raw counts through 0/4095.
A long-path response starts moving away from the intended crossing and is
stopped after more than two counts of wrong-way feedback. Overshoot beyond the
small probe interval, another joint moving over five counts, health/geometry
faults and operator Stop terminate the test. A fresh-feedback hold is attempted
on ID2 afterward; the other three motors receive no probe commands. Support
the arm and use the physical power cutoff if a hold cannot be confirmed.

The result and timestamped raw trace are saved under `captures/wrap-tests/`.
Possible outcomes include `short_path_confirmed`, `wrong_direction`, `overshoot`,
`inconclusive` and `stopped`. A successful forward probe can be followed by a
new Preview/Run from raw 4088–4094 for the reverse crossing. A single success
does not enable ordinary wrapped execution or establish behavior in both
directions. No servo operating mode, angle limits or EEPROM are changed.

This experiment is separate from the usual firmware-route guard. That guard
remains active everywhere except inside this bounded, explicitly started probe.
