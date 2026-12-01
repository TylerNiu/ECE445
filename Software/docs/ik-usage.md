# Initial analytical IK implementation

The laptop can now run FK and IK without additional packages or hardware.
From `C:/ECE445/Software`:

```powershell
python -m lamp_kinematics fk 0 0 0 0
python -m lamp_kinematics ik 0 0 429.12 --pitch 90
python -m lamp_kinematics table 360 0 --elevation 45 --source-height 100
python -m unittest discover -s tests -v
```

All lengths are millimeters and angles are degrees. XYZ origin is at the table
under the base yaw axis; +X is the chosen radial direction at base HOME, +Z is up. +Y completes
a right-handed frame. Positive base yaw is counterclockwise from above; positive
pitch raises a link. Joint angles are relative, while `--pitch` is the head's
absolute elevation from horizontal. The CLI never connects to a motor or Pi.

## Configuration and direction correction

`config/arm.json` uses lengths 149.91 / 120.25 / 58.96 mm and shoulder height
100 mm. Current HOME raw positions are stored in `config/arm.json` and updated by realignment. `joint_home_angles_deg` is [0, 0, 0, 0].
The previous horizontal reference is archived in `config/arm.before-upright-home.json`.
The supplied
safe intervals are checked before a result is accepted, not used to clip an
unreachable goal.

After manual comparison with the live model, the user reported IDs 1 and 3
reversed and IDs 2 and 4 correct. Current encoder signs are
`[-1, -1, -1, +1]`: increasing raw decreases base yaw, shoulder elevation, and
relative elbow angle, but increases relative head angle. This supersedes the
earlier direction assumptions. HOME values and angular offsets are unchanged.
ARM-time captured poses must not overwrite these calibration HOME values.

Public joint angles are zero at upright HOME. `joint_geometry_offsets_deg`
adds a fixed internal 90-degree shoulder offset for FK/IK; changing this public
reference does not change physical poses, raw HOME counts, or fitted camera rays.

At HOME the model predicts the camera/ring reference at (0, 0, 429.12),
pointing straight up along +Z. A zero shoulder joint angle therefore means upright (90 degrees above the table). The model assumes no shoulder radial/lateral
offset and that the camera/ring reference and beam lie along the head link.
It does not yet model optical mounting errors, collision clearance, cable
constraints, flex, transmission backlash, velocity, acceleration, or thermal
limits. `hardware_verified` remains false. Raw outputs are previews only.

## Pose IK

`ik X Y Z --pitch P` sets the desired camera/ring reference position and head
elevation. It subtracts the rotated final 58.96 mm segment, solves the shoulder
and elbow triangle for both elbow branches, and computes head joint angle from
the desired elevation. It rejects unreachable or joint-limited candidates and
validates accepted candidates using FK. Encoder rounding error is reported.

The solver searches positive and negative source-radius branches, including
folded configurations with the camera behind the base's oriented radial axis.
Pitch is the angle in that oriented joint plane; its horizontal direction can
oppose base yaw. The Python API can constrain `yaw_deg` explicitly. On the base
axis, yaw is underdetermined and taken from `--seed`. A full-extension
solution is accepted geometrically but is singular for differential motion;
hardware trajectories must avoid unstable or collision-prone paths.

Pass a previous pose before the subcommand, for example:

```powershell
python -m lamp_kinematics --seed 0 -49 -69 -16 ik 260 0 100 --pitch -45
```

Seed angles must themselves satisfy supplied raw limits. Solutions are ranked
by squared joint travel from seed, encouraging branch continuity. This is not a
trajectory generator and does not guarantee safe travel between endpoints.

## Tabletop aiming

`table X Y --elevation A --source-height H` keeps the camera/ring reference H mm
above table z=0 and aims radially/down at the tabletop target. A is measured
downward from horizontal, in (0, 90] degrees. Source height removes the otherwise
free distance along the beam. The model currently uses the camera reference as
the light-source reference; actual optical offsets remain to be calibrated.

The source is placed inward from the target by H/tan(A), then pose IK is solved.
Source positions crossing the base axis and both oriented yaw planes are included.
Light azimuth follows target bearing, rather than being independently chosen:
the yaw-plus-planar mechanism cannot generally fulfill arbitrary azimuth plus
arbitrary target location. Unreachable requests fail explicitly. Changing the
height/elevation may yield another admissible pose, but the solver never changes
them silently.

The graphical [workspace workbench](workspace-testing.md) also supports an
automatic source height. It prefers the live height, rather than silently
requiring the old 100 mm default. Its Copy Live Beam button fills the measured
table intersection and beam angles for a direct FK -> IK consistency check.

The table example above requests target (360, 0, 0), source height 100 mm, and a
45-degree downward beam. This is a simulation example, not a command to place
the physical head 100 mm above the table; physical clearance must be checked.

Next hardware step: verify the encoder directions and read actual servo feedback
without moving, then test one small supported joint change before enabling any
coordinated IK command. The current Pi camera detector remains paused for cooling.

## Supervised small live IK test with STOP button

The direct USB adapter was detected as CH343 on COM12 during the initial checks.
It is a different interface from the ESP32's 115200-baud Pi command UART.

```powershell
python -m lamp_kinematics.live_test --port COM12
```

This opens a GUI, initially read-only, with a large red STOP/HOLD button. Press
Space/Escape or close the window to request the same stop. Keep the arm supported
and the motor supply cutoff accessible. An on-screen stop requires a functioning
laptop and USB link; it is not an independent emergency stop.

1. Click **Read positions + preview IK**. The default target moves the current
   modeled camera reference 0.2 mm inward, maintaining its current height, yaw,
   and head pitch. It uses actual servo readings, not assumed HOME.
2. Check the displayed start/goal raws. Any solution requiring more than 3 degrees
   change on a joint is rejected. Input displacement is restricted to 0.05-1 mm.
3. Click **START** when ready. This replaces old goals with current positions,
   enables torque, and executes this one small test. No startup movement occurs.
4. Click **STOP / HOLD** at any time. A new preview and explicit Start are needed
   for another test. No automatic return to HOME is performed.

Goals ramp slowly using a trapezoidal velocity profile (triangular for short
moves), with fixed acceleration of 8 counts/s² and commanded velocity at most
8 counts/s (~0.70 degrees/s) and a servo speed setting of 10 counts/s (~0.88
degrees/s). Each goal is constrained to within 12 counts (~1.05 degrees) of the
latest read position. These bounds limit the remaining commanded travel if the
controller fails; they do not provide an independent hardware watchdog.

Reported servo errors, read/write timeouts, temperature >=55 C, reported load
>=600 (60% scale), unexpected supply voltage outside 10-13 V, persistent tracking
error/stall, and motion timeout stop the test. Those conservative software
thresholds are not calibrated collision-force limits. The controller also polls
feedback while idle, but does not clear faults or automatically restart.

The stop response attempts to set healthy joints' goals to their current read
positions while retaining torque. It does not automatically release the arm.
It skips a fault-reporting or excessive-load/temperature servo rather than
clearing that servo's protection by issuing another position goal. Failed hold
acknowledgements are explicitly reported; do not interpret them as a confirmed
physical stop. Watch the arm and support it if any joint loses holding torque.

Servo commands are sequential acknowledged writes. Collision clearance, actual
physical speed, and optical alignment remain unverified. The initial small test
is not permission for large workspace moves. Events are logged locally to
`ik-live-test.log`; motor motion still requires the user's Start click.

## Review after initial ID3 stall

The actual log showed normal voltage/temperature, small reported effort, and a
stationary ID3 while its goal was capped only four counts away. That supports a
possible friction/control-resolution issue, not a confirmed overload diagnosis.
The next revision permits up to 12 counts of lead at the same low speeds and
retains the one-second sustained-error stall timer and all fault thresholds.
Physical success still requires a supervised test; simulated friction is not
proof of the real cause.

The review also corrected these control paths:

- Initialize speed/acceleration once at Start; streaming updates write only goal
  position register 42. Register layout was checked against the
  [official Feetech library](https://github.com/ftservo/FTServo_Arduino/blob/main/src/SMS_STS.h).
- Check rounded goals against the three-degree excursion cap and keep every
  motion goal on its planned segment as well as within the measured-position lead.
- Require directed two-count progress to reset a stall timer; one-count jitter
  no longer masks a stationary joint.
- Latch known faulted joint IDs through stop handling, even if a later read looks
  clean. Report an unconfirmed hold as a fault rather than successful completion.
- Cancel queued Start and stale preview responses on STOP. Intercept Space before
  button bindings so releasing Space cannot accidentally activate a focused Start.
- Check serial short writes and preserve the ID/error code of rejected replies.
  Remove the potentially unbounded output flush; acknowledged reads still verify
  transactions within their response deadlines, subject to OS/driver behavior.

Tests cover FK/IK, supplied limits/signs, protocol bytes/checksums, simulated
stiction and blocked motors, mid-motion STOP, and faults during execution. The
camera remains paused; the old ESP32/gesture prototypes are not part of this
laptop controller. No collision-free or hardware-independent stop guarantee is
implied by the tests.

The subsequent actual run reached raw errors [0, 1, 2, -3] relative to its
requested goals. A mismatch between two-count completion tolerance and a
three-count stall threshold falsely treated this near-goal settling as a stall.
Completion and stall detection now share a three-count tolerance (~0.264 degrees
per joint). Completion requires five consecutive accepted feedback cycles after
the trajectory finishes, and logs actual/requested raw values and model-based
position residual. This tolerance is not a measured Cartesian accuracy claim.
No speed, overload/load, temperature, travel, or communication limit was raised.

The workspace controller's later large move exposed another startup issue: the
old distance-scaled smoothstep dwelled at four/five counts of error long enough
to trip the stall timer before ID3 moved. Fixed acceleration now makes startup
independent of total move length. For an advancing ramp, the timer requires
eight counts of unserved error; final goals closer than that are still monitored
at their remaining distance. The three-count completion tolerance, twelve-count
lead cap, speed limits, and all load/temperature/communication checks are retained.
The workbench displays measured progress and nominal duration. A no-op goal is
reported explicitly without torque/goal writes. Regression tests replay the
actual logged start/goal and verify blocked-motion, final-stiction, and STOP cases.

## Live 3D model comparison

The same live-test window now includes a rotatable 3D skeleton driven by actual
servo position reads, both while idle (about 4 Hz) and during a test. No new
serial connection is opened by the view. It shares the controller's existing
connection; do not run a second application against the same COM port.

- Solid green: measured encoder angles mapped through the arm model.
- Dashed orange: the latest preview's final joint pose, not measured feedback.
- Yellow arrow: assumed camera/light direction.
- Table grid: 100 mm spacing. Base-frame axes and joint IDs are labeled.
- Raw readings, relative joint angles, absolute head elevation, and modeled
  camera XYZ are displayed. Stale or faulted data is labeled as last known pose.

Drag the model to orbit, scroll to zoom, or select Side/Top/3D. These controls
change only the virtual viewpoint, never motor targets. STOP remains accessible
beside the model, and Space/Escape applies while the model has focus too.

Compare the Side view with the real arm from the side and Top view from above.
Check which joints rotate and whether their direction and approximate angles
agree. The model is an ideal centerline skeleton, not a CAD mesh or independent
camera measurement. It cannot reveal link flex, backlash, or incorrect geometric
calibration by itself; the physical comparison is how those errors are found.
Do not force powered joints by hand to create movement. Use the supervised small
test or an appropriate supported manual-calibration procedure.

## Manual Hold/Free calibration viewer

Close the slow IK test window first (only one application can own COM12), then:

```powershell
python -m lamp_kinematics.calibration_view --port COM12
```

This is a separate encoder-driven monitor with no IK or target-movement controls.
It polls each motor's actual encoder and torque register continuously. Startup
does not write anything: if a joint was already holding, it will remain holding
until you explicitly click Free. Exit also leaves the current torque states
unchanged; it does not silently lock or release any joint.

Support the mechanism before using **Free**, especially on shoulder/elbow. Start
with one joint at a time rather than Free All. Rotate only a joint whose readout
confirms **FREE**, and watch the solid model and raw reading update. Compare
Side and Top views. Do not force a joint marked HOLD.

**Hold here** reads the selected motor's current position, checks position mode
and supplied safe limits, writes that current goal, then enables torque. It never
commands HOME. Hold All preflights all four, then holds them sequentially; failures
are reported and can leave earlier joints holding. Free only disables torque on
the selected IDs and reads it back. Those writes occur only after button clicks.

For diagnosis, the viewer can display valid 0-4095 encoder readings even outside
the configured movement limits, with a warning. Motion/hold commands still enforce
their limits. Single-turn encoder wrap at 0/4095 is not unwrapped; do not rotate a
joint through that boundary or a mechanical stop during this initial calibration.
Missing or invalid feedback is shown as stale/last-known pose rather than new data.
