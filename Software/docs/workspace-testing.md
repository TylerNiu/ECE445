# Table-target IK workbench and shared kinematic guard

Run on the laptop after closing other COM12 applications:

```powershell
python -m lamp_kinematics.workspace_app --port COM12 --motor-panel
```

Startup is read-only. Green is the live arm reconstructed from actual encoder
readings; red is the calculated goal. No movement occurs on a table click or
Calculate. The yellow dot is the selected tabletop target. Drag to orbit, scroll
to zoom, and use Top view for the easiest point selection. Side view is edge-on
to the table and cannot uniquely pick a table point.

Current runtime: the original IK interface is preserved, with a motor-command
side panel sharing the same serial worker and encoder feedback. The panel can
be reopened using **Open motor commands / live angles**. IK sends full motor
targets at the same rounded 14 degrees/s setting validated in manual testing
(159 encoder counts/s). There is no one-second software stall cutoff.
Temperature >=55 C must persist continuously for 5 seconds, and load >=600/1000
for 1.5 seconds. A normal sample resets only that joint/signal's timer. Timers
persist across commands and continue while the motors hold after a move.
Packet errors, servo hardware error flags, invalid voltage, joint bounds, and
collision checks remain active. The servo's built-in protection is unchanged.

Before direct IK movement, the entire box of independent joint progress is
checked, including previous goals, instead of assuming synchronized motors.
Rejected paths cannot send motor goals. If motors settle short of their targets,
the measured encoder errors are reported explicitly; requested goals remain
active and health monitoring continues. Reaching the target is not inferred
from the command alone. STOP replaces goals with measured positions on healthy
joints, and failures to acknowledge hold remain visible.

The streamed speed/lead/stall descriptions below record the earlier controller;
the current workspace uses the direct behavior described above. The separate
small `live_test` tool retains the earlier conservative streamed controller.

## Workflow

1. Select a dot on the grid or enter X/Y in millimeters. The base origin is on
   the tabletop beneath the base yaw axis. Grid spacing is 100 mm.
2. Set a tilt angle and its reference: **From table** means 90 degrees is straight
   down; **From downward vertical** is a polar angle where 0 is straight down.
   Azimuth is counterclockwise from base +X when viewed from above.
3. Leave **Choose source height automatically** checked. A point plus a beam
   direction leaves distance along the beam free. The planner first tries the
   measured source height, then searches height at 2 mm spacing through the
   enclosing vertical reach. Uncheck it to enforce a particular light/source Z.
   An arbitrary fixed height can rule out an otherwise reachable table spot.
4. Click **Calculate IK + Simulate**. This reads actual joints, solves the optical
   pose, checks joint limits and collisions, and certifies the whole interpolated
   path. The red pose and its projected table spot appear only for a passing plan.
5. Inspect the red pose. Click **Start Moving** to follow it slowly. Green follows
   actual feedback rather than commanded targets. STOP/HOLD, Space, Escape, or
   closing the window requests a latched stop. A new calculation is required
   afterward. Editing settings or moving the arm invalidates a stale preview.

To set camera-to-target range, check **Fix camera–target distance** and enter
the distance in millimeters. This is the straight-line distance from the camera
to the table dot, not its height or horizontal separation. It overrides source
height selection. Auto-adjusting unreachable angles keeps this distance fixed;
an unreachable distance produces an error instead of silently changing it.
Uncheck the option to use the existing height selection again. For the workspace
UI, camera-side azimuth 0° puts the camera on the +X side of the target.

## Continuous index-finger following

**All motors speed (°/s)** above the scrolling controls is shared by IK,
finger following, and all four manual motor rows. Range: 0.1–60 degrees/s;
default: 14 degrees/s. Stop following, edit the speed, then restart following.
The speed controls are disabled during active motion. Manual **Apply speed**
updates all four motor speed registers. **HOME speed** is a separate setting with
the same range and a default of 4 degrees/s, used by **Go HOME + clear**. Higher speeds
are newly available software settings, not mechanically validated operating limits.

Keep the live camera window open with **Plot index tip** enabled and the saved
ray fit loaded. Set **Camera–target distance (mm)** and the desired tilt/camera-side
azimuth, then show one hand and click **START FINGER FOLLOW** above the scrolling
controls. This button commands motion; startup and ordinary fingertip plotting
remain read-only. The distance field is used and fixed-distance mode is enabled.

The latest projected tabletop fingertip is smoothed with a 0.15 s time constant;
three distinct frames spanning at least 0.15 s are required to start. Goals update
at up to 5 Hz while motors are moving, using actual encoder feedback and the
selected common speed. A 3 mm target deadband reduces jitter. Each update
checks joint bounds, the tabletop, centerline collisions, firmware wrap guards,
and independent travel including the previous motor goals. Auto-adjust angles,
if enabled, keeps the requested camera-to-target distance fixed.

Missing/multiple hands, a detection older than 0.5 s, and a large detection jump
pause target updates while retaining the last certified motor goal. The arm
continues toward that goal and stays there. Tracking remains enabled, including
for stationary fingers, and reacquisition resumes updates automatically after
three confirmed frames. Unreachable targets/paths are skipped with a warning;
they do not replace the last safe goal or disable tracking. Starting without a
finger waits without commanding movement. **STOP FINGER FOLLOW**, STOP / HOLD,
Space, or Escape ends the session and attempts the existing supervised hold.
Motor health, communication, and actual geometric faults still stop motion.
Changing settings stops the session. The target remains an assumed
point on the tabletop; a finger above the table will project to a different spot.

Following uses a changing-goal motion guard: measured travel between samples
is bounded by the selected speed plus 12 encoder counts of stepping/regulation
slack, motor goal registers must match acknowledged commands, and the independent
joint box spanning the previous measurement, current measurement, and outstanding
goals must remain safe. It does not apply the static start-to-end interval guard
to continuous retargeting, because braking after a target reversal can cross that
interval. Point-to-point IK and HOME keep their existing interval guard.

The preview shows the largest joint travel and nominal duration at the existing
slow speed. During motion a progress bar follows measured joint travel, with
remaining encoder counts and nominal ramp time. Full raw feedback stays in the
log instead of obscuring the visible status. If the arm is already within three
counts of the goal, Start explicitly reports that no movement is needed and
does not enable torque or rewrite goals.

The workspace trajectory now uses fixed acceleration of 120 counts/s² (about
10.5 degrees/s²), up to 60 counts/s commanded speed (about 5.3 degrees/s). Long moves no longer spend several seconds creeping
through one-count targets because acceleration shrank with total distance. Short
moves use a triangular velocity profile; longer moves add constant-speed travel.
The servo's own speed cap is initialized to 80 counts/s (about 7.0 degrees/s),
with acceleration register 1 unchanged. The preview and controller use the same
validated `WORKSPACE_MOTION` settings. A 421-count move has a nominal duration
of 7.52 seconds, versus 53.63 seconds with the previous workspace profile.
Hold/STOP still use the original 10-count/s hold setting. The separate small
`live_test` retains its original 8-count/s trajectory and 10-count/s servo cap.
Joint limits, twelve-count lead bound, collision checks, stall handling, load,
voltage, and temperature checks are unchanged by the speed increase. Zero or
out-of-range servo speed settings are rejected before transmission.

During an advancing ramp, the one-second stall timer arms at eight counts of
unserved error, within the unchanged twelve-count maximum lead. Smaller final
goals arm the timer at their actual remaining distance instead. Three-count
settling tolerance is unchanged. Directed two-count feedback progress resets
the timer; one-count jitter does not. This addresses the logged premature ID3
stop at raw 1525 / goal 1530. A joint that remains stuck above final tolerance
still faults; the change does not prove that a physical obstruction is absent.

Protection faults record the exact triggering temperature/load/position and
three subsequent read-only samples. A later normal sample does not clear the
fault or permit more position writes to that joint during the stop. The final
hold warning preserves the original cause, and the display stays fault-marked
until a fresh calculation passes health/pose checks. Hold/Free buttons appear
above the expanding movement/fault message so they remain accessible.

The subsequent hardware run captured ID3 reporting 82 C once, followed immediately
by 36/36/36 C, with load 64/1000. An isolated bulk temperature reading at or above
55 C now blocks new command generation while it is corroborated. It is rejected
as an unconfirmed sample only if three fresh full-feedback packets AND three
separate temperature-register reads are all below 55 C. The
[manufacturer's register definitions](https://github.com/ftservo/FTServo_Arduino/blob/main/src/SMS_STS.h)
place temperature at address 63. Any hot corroborating value, hardware error,
communication failure, load >=600, or invalid supply still stops motion. Load
spikes are never filtered. Rejected temperature samples and all six corroborating
readings are logged. Once a fault is raised, later normal diagnostics do not
automatically clear it. These checks address observed readback inconsistency;
they do not calibrate or independently verify the servo's temperature sensor.

**COPY LIVE BEAM: target + angles + height** reads the actual encoders and fills
the exact modeled table intersection, world beam angles, and source Z. Click
Calculate afterward to check that the red pose reproduces the green pose.
This removes mouse-picking error from an FK -> IK consistency check. The live
view also displays world beam angles and table-hit XY continuously. Its "Head
elevation" is a cumulative joint-plane angle and can exceed 180 degrees; use the
world beam values when comparing with the input cells.

Both signed source radii and both elbow branches are searched. An arm folded
behind the oriented base-yaw axis is valid; it does not require rotating the
base 180 degrees. A green measured pose at its measured beam intersection is
covered by regression tests, including the reported encoder snapshot
`2984 731 1525 2100` (source Z about 275.97 mm).

**Use dot's radial azimuth** explicitly fills one angle compatible with the
planar arm. You can enter an independent azimuth, but the solver
rejects geometrically impossible combinations instead of changing the requested
angle. This four-joint yaw-plus-planar mechanism cannot aim at every dot at every
azimuth. A vertical beam does not have a meaningful horizontal azimuth.

**Auto-adjust unreachable angles** is enabled by default. Exact requested angles
are tried first. If they cannot produce a safe pose/path, the planner searches
feasible tilt/azimuth combinations while keeping the table dot unchanged. Source
height is fixed only when automatic height is unchecked. It ranks directions by
their 3D angular difference from the requested
beam, searches tilt at one-degree spacing, then refines around the best feasible
grid result at 0.1 degree. The live beam's exact tilt is also a candidate. This is
a bounded search, not a global continuous optimum or proof of unreachability.

On success the actual angle cells are replaced with the substitute, a separate
label shows requested -> substituted values and the chosen source height. The
red preview uses those settings. The log preserves the original request, live
pose, and reason for substitution, including failed requests.
Uncheck the option for strict angles. Invalid starting poses, invalid numbers,
or failure to find a safe substitute still block movement. Nothing starts
automatically: inspect the new preview and explicitly click Start.

Example with fixed height: table dot (360,0), tilt 45 degrees from table, azimuth
0, source Z=100 mm. It is model-reachable from upright HOME under the initial guard. It is
not a request to move automatically. Larger paths can take minutes at the
selected workspace speed. Increasing speed does not resolve the observed
temperature-readback inconsistency; a confirmed alarm will still stop motion.

Hold/Free All remain available while idle. Support the arm before Free All.
Use the separate manual-calibration viewer for individual Hold/Free buttons.
Manually freed joints cannot be stopped by software; an unsafe manual pose is
warned about, the model turns red, and autonomous motion is blocked. The app
does not unexpectedly re-enable torque to restrain a manually moved arm.

## What is the workspace?

The user-selected constraints are the table surface, supplied raw joint limits,
and no collisions between nonadjacent arm segments/joints. There are no measured
table edges or additional obstacles yet. The grid is not a measured table edge.
The faint point cloud shows samples of valid camera positions under these
constraints, not an exact solid boundary and not proof a path is safe.

`config/workspace.json` initially sets:

- Table Z: 0 mm.
- Moving joint/link centerline floor clearance: 10 mm.
- Minimum nonadjacent segment separation: 10 mm.

The base support from table origin to shoulder is fixed and may touch the table.
All three moving link segments must remain above the floor clearance. Adjacent
segments intentionally meet at a common joint and are exempt from pairwise
distance checking; nonadjacent segments, including the base support, are checked
along their entire lengths. Segment-to-segment distance includes interior
crossings, not just joint endpoints. Joint endpoints are included in those
segments. Unknown servo housings, the ring's diameter, cables, and link thickness
are not CAD-modeled: these initial line clearances need physical validation and
may need increasing to enclose the real mechanism. There is no guarantee of
physical collision avoidance from unmeasured centerline geometry alone.

## Checks before and during motor motion

`safety.py` is independent of the renderer. It checks raw joint bounds, tabletop
half-space containment, and nonadjacent segment distance. Containment of both
ends covers the entire straight link because the allowed half-space is convex.

Path validation does not rely solely on sampled frames. Each angular interval
is enclosed by conservative displacement bounds derived from downstream link
lengths and joint-angle excursions. If these bounds do not prove floor and
self-clearance, the interval is subdivided. Unsafe midpoint poses or intervals
that cannot be certified within the finite budget are rejected. This is
kinematic validation, not a simulation of inertia, gravity, or structural flex.

At Start, the controller independently recalculates the guard rather than
trusting the GUI preview. It rejects a stale start pose, checks again after
preflight, and only then begins torque/motion writes. On every control update it
checks the measured pose and the proposed motor goals before transmitting them.
A conservative joint-angle box covers independent progress of the four motors
between actual/previous/new goals, plus three encoder counts of allowance. This
accounts for sequential writes rather than assuming perfectly synchronous joints.

A violation latches the motion off and attempts to hold healthy joints at their
current readings. Known hardware/temperature/load faults are not cleared by
rewriting those joints' goals. Loss of communication or a failed hold remains an
unconfirmed stop. Feedback has finite latency, and real overshoot, external
forces, wrong calibration, software/USB failure, or unmodeled physical bodies can
defeat these assumptions. Keep the existing support and power-cutoff precautions.

## Without a GUI / future Pi use

`model.py`, `safety.py`, `planning.py`, and `motion.py` implement the same model,
planning and execution without importing Tk or the 3D view. The Pi can use them
without rendering. No Pi motor deployment or ESP32 firmware changes are made by
this workbench change. The current servo connection remains laptop -> USB adapter.

For an entirely offline headless check:

```powershell
python -m lamp_kinematics.safety_check --raw 2964 850 2057 1291
python -m lamp_kinematics.safety_check --raw 2964 850 2057 1291 --end-raw 2964 1404 2851 1103
```

These commands never connect to hardware. Events from the live workbench are
recorded in `workspace-test.log`. Test coverage includes segment crossings,
unsafe paths with safe endpoints, blocked motors, fault/STOP paths, impossible
azimuth requests, table-point picking, and a no-Tk headless import check.
