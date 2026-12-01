# Quick joint constraint teaching

Click **Edit joint constraints…** at the top of the main controller, or in the
motor commands window. This editor uses the same motor connection and live
feedback. Opening it does not change motor torque or positions.

1. Support the arm and click **Free** for the joint you are measuring.
2. Move it by hand to the smallest safe displayed angle, leaving clearance
   before a hard stop or collision. Click **Use current** beside **MIN**.
3. Move it to the largest safe angle. Click **Use current** beside **MAX**.
4. Repeat for other joints, or type the desired MIN/MAX angles directly.
5. Click **SAVE CONSTRAINTS (no movement)**. New limits immediately apply to
   IK and motor commands; calculate a fresh preview before moving.

The MIN/MAX fields are calibrated joint degrees, not raw encoder counts. All four
upright HOME joint angles are zero. This reference,
encoder directions and dimensions are preserved. The raw readout helps compare
with the physical motors. Capturing requires a stationary sample of fresh live
feedback. Captures outside the old movement range are permitted for teaching.

Edits remain staged until Save. HOME must remain inside each interval, MIN must
be below MAX, and limits must remain within HOME +/-180 degrees (less than one
full turn). Wrapped raw intervals are accepted. Reversed signs are handled;
saved raw bounds use continuous counts around HOME and may be negative or exceed
4095. Actual servo packets use modulo-4096 counts. Save does not change servo
EEPROM. If a joint is outside its old range, save
its valid new range before trying Hold; current movement/hold checks still apply.

Saving updates `config/arm.json` atomically and backs up the previous file under
`config/history/arm-before-limits-<timestamp>.json`. If the arm remains outside
the new range or violates geometric constraints, its warning remains visible.
Tabletop/collision and health checks stay active. A fitted camera ray model is
retained because joint limits do not change camera geometry or HOME.

A rejected save applies nothing: the editor shows NOT SAVED and lists the
ACTIVE saved ranges separately from the draft entries. ID2 reaches raw zero at
+76.640625 degrees, but its -90 to +90 degree constraint is valid: equivalent
raw intervals are 0..1896 OR 3944..4095. IK ranking, path validation, warning
colors and motion monitoring use continuous coordinates rather than treating
that interval as an almost-full-turn movement.
The simulation warning names the joint and its currently active angle/raw limits.

Joint observations use the shortest signed cyclic count difference from HOME.
For ID2 HOME raw 872, raw 0 reads +76.640625 degrees and raw 4095 reads
+76.728515625 degrees; the display/FK/camera model do not jump to -283 degrees.
The angle branch cut is opposite HOME, at +/-180 degrees, outside the lamp's
intended joint range. Saving wrapped ranges and previewing their IK are supported.
Actual short-path hardware execution across raw zero has not been verified;
such execution is rejected before motor writes with a firmware-route warning.
Moves entirely on either side of the boundary are supported. Recentring the servo encoder at
physical HOME can move the raw boundary outside the working range; Waveshare
documents register 40 value 128 as calibration of the current position to 2048:
[ST servo memory map](https://docs.waveshare.com/Memory_Map_Explanation/ST_Servo_Memory_Map_Explanation).
That hardware calibration was not performed as part of the display conversion.
