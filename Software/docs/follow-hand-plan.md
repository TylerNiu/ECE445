# Follow-hand development plan

Repository setup only: the items below are future implementation work.

The selected approach is moving-camera continuous fingertip tracking on a
calibrated tabletop, with user-selected light elevation and azimuth. See the
[continuous-tracking design note](continuous-tracking-design.md) for geometry,
coordinated control, feasibility limits, and validation stages.
The fingertip can be anywhere in the usable image: calibrated pixel rays locate
the target without centering first. Perception updates run alongside a smooth,
bounded motion trajectory rather than alternating observation and movement.

## 1. Communication baseline

Define a versioned newline-delimited protocol shared by both endpoints, covering
status, ping/response, arm/disarm, hold, bounded movement, and errors. Bound input
lengths, reject malformed or out-of-range values, acknowledge commands, and
discard stale commands after reconnect. Boot and reconnect must start disarmed.
First verify round trips with motor power disconnected.

## 2. Motor control and safety

Identify the physical joints and their servo IDs. Record calibrated absolute
position bounds, direction, speed and acceleration limits for each joint.
Enforce them on the ESP32 regardless of Pi input. Check feedback before arming.
Test supported, individual movements before coordinated control.

Provide a controller watchdog tied to fresh control updates, not merely a
background connection heartbeat. Tracking loss, camera stalls, link loss, and
explicit pause must stop new motion. Define and test the servo-level hold
behavior, including failures to read or write a joint. Holding torque is not an
emergency power cutoff; support the lamp during tests.

## 3. Perception preview

Extract a hand target from landmarks separately from gesture labels. Add target
confidence, temporal filtering, a dead zone, and a stable reacquisition period.
Use a selected hand consistently. Show target and proposed commands in a
motor-free preview before enabling output.

The mapping depends on mounting: a camera moving with the lamp can use image
centering feedback; a fixed camera requires a calibrated mapping to the desired
lamp direction or workspace. Select that mapping once the mounting is known.

## 4. Closed-loop integration

Run bounded-rate commands through the acknowledged link. Require explicit
arming and a latched pause. Do not automatically resume after a fault or reset.
Check response to jitter, occlusion, changing hands, delayed frames, unplugged
UART, malformed packets, servo faults, and shutdown before full follow mode.
