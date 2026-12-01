# Continuous fingertip tracking design note

Date: 2026-11-10

Status: proposed control architecture, recorded from the design discussion.
Not implemented or validated on the lamp. Joint geometry, calibration, and
hardware feasibility remain to be established.

The subsequently supplied joint arrangement and dimensions are recorded in
[arm-geometry.md](arm-geometry.md). That yaw-plus-three-parallel-joints geometry
restricts independently selectable light azimuth; use its task limitation when
developing the controller below.

## Intended behavior

Continuously illuminate the tabletop point indicated by the index fingertip,
while maintaining a user-selected light elevation and azimuth. Gestures adjust
those direction setpoints. Track landmark 8 as the positional target while
retaining the full hand detection for gesture recognition.

The camera moves with the mechanism. Track the fingertip anywhere inside its
usable field of view; do not require camera centering. Joint assignments and
available degrees of freedom remain to be verified.

## Key change from acquire-then-illuminate

Do not alternate between finishing camera centering and finishing illumination.
On every valid camera frame, estimate the tabletop target using the current
camera pose, then update a coordinated lamp solution. The fingertip need not be
exactly centered to locate it: use its actual pixel ray. Visibility is a
constraint; exact centering is not a control objective in this approach.

Revision from the follow-up discussion: the intended behavior is simultaneous
observation and motion, not move-to-center, measure, then move-to-illuminate.
The perception and motion loops run independently, exchanging timestamped
estimates. Neither waits for a motor to finish reaching a pose before continuing.

Store and filter target positions in a fixed base/table frame. Never interpret
image motion alone as finger motion: moving the camera also moves the image.
Do not run separate controllers that write conflicting targets to shared joints.

## Frames, calibration, and timing

- B: fixed lamp-base frame; tabletop plane is n dot p + b = 0 in B.
- C: camera optical frame; conventional +X right, +Y down, +Z forward.
- L: light frame, with a calibrated axis pointing along the emitted beam.
- q: measured joint positions, with calibrated zero offsets and directions.
- T_BC(q), T_BL(q): forward-kinematics transforms including camera and light
  mounting offsets. Camera and light axes need not coincide.
- K and distortion coefficients: calibrated camera intrinsics at the actual
  processing resolution. A checkerboard is one possible calibration aid.

Associate each frame with its capture time and obtain/interpolate joint
feedback for that time. Using command targets or newer joint positions as if
they were the exposure-time pose biases localization while the lamp moves.
Account for camera buffering and feedback latency; reject stale observations.

The prototype mirrors frames before inference. For calibrated geometry, either
infer on unmirrored frames and mirror only the display, or undo the exact pixel
flip before applying the original calibration (u_original = width - 1 - u_flip
for pixel-center coordinates). Keep the normalized-to-pixel convention explicit.

## Estimate the tabletop target every frame

### Pixel offset to viewing direction

Let A_C = [0, 0, 1] be the optical-axis direction. For an undistorted pixel and
a conventional zero-skew intrinsic matrix:

  x = (u - cx) / fx
  y = (v - cy) / fy
  r_C = normalize([x, y, 1])

Here fx, fy are focal lengths in pixels, and (cx, cy) is the calibrated principal
point, which need not be the exact image midpoint. These normalized x/y are
camera-plane coordinates, not MediaPipe's width/height-normalized coordinates.

For a horizontal offset du at v = cy, the signed angle from A_C is:

  theta_x = atan(du / fx)

For both offsets, the total angle from A_C is:

  theta = atan(sqrt(x*x + y*y))

Example only: if fx = 600 pixels, an offset of +100 pixels corresponds to
atan(100/600) = approximately 9.46 degrees to the right. This is not a measured
calibration for the project's camera. Constant degrees per pixel is only a
small-angle approximation; use calibrated undistortion and the ray formula.

The pixel-to-ray mapping is fixed in C for fixed camera intrinsics, resolution,
crop, and zoom. Its direction in B changes with the moving camera, so transform
it with capture-time forward kinematics every frame. A ray alone gives direction,
not distance; the known tabletop plane supplies the missing depth constraint.

### Transform and intersect

1. Select the same hand consistently and obtain fingertip pixel (u, v).
2. Undistort it to normalized camera coordinates (x, y).
3. Form r_C = normalize([x, y, 1]).
4. Use capture-time forward kinematics to get camera center c_B and rotation
   R_BC. Then r_B = R_BC r_C.
5. Intersect the ray with the calibrated table plane:

   s = -(n dot c_B + b) / (n dot r_B)

   p_raw = c_B + s r_B

6. Reject a near-zero denominator, s <= 0, points outside the usable table,
   implausible jumps, missing/stale feedback, or stale images. Near-parallel rays
   amplify small errors and must not drive the lamp.
7. Filter accepted positions in B using timestamp-aware smoothing. Only use
   short-horizon prediction after measured latency and noise justify it; never
   extrapolate indefinitely through tracking loss.

This locates the projection of the fingertip onto the plane along the viewing
ray. A finger above the tabletop causes systematic error, especially at shallow
viewing angles. One camera cannot verify table contact from this assumption
alone. MediaPipe's wrist-relative Z is not measured camera-to-finger depth.

## Desired light direction and remaining freedom

For the special case where B has tabletop z = 0 and +Z upward, define elevation
alpha from the horizontal table and azimuth beta from +X toward +Y. The desired
beam direction toward the table is:

  d = [cos(alpha) cos(beta), cos(alpha) sin(beta), -sin(alpha)]

If the target is p_target, possible source positions are:

  p_light = p_target - lambda d, lambda > 0

Target plus beam direction leaves source distance lambda free. Choose it
explicitly (for example by fixing source height), or let the coordinated solver
choose a bounded reachable distance that improves visibility and reduces motion.
Avoid grazing elevations; a fixed positive source height requires sin(alpha) > 0.
For tilted tables, define the angles in a calibrated table basis and transform
the direction to B.

## Coordinated continuous controller

At each fresh target update, solve for q_goal and, if not fixed, lambda together:

  beam intersection error: p_light(q) + lambda d_light(q) - p_target
  beam direction error:    d_light(q) versus requested d
  posture/motion cost:     change from measured q and previous valid solution

Use constrained IK or constrained optimization. Treat joint limits, collision
clearance, permitted speeds/accelerations, positive source distance, and target
visibility with an image margin as constraints. Make beam accuracy and direction
the primary task. Allow the fingertip to move within the usable image rather
than spending joints on exact camera centering.
Only relax requested illumination angles within an explicitly defined allowed
tolerance; otherwise report an infeasible request and hold.

Warm-start from the previous solution and prefer the same IK branch to avoid
joint jumps. Send small rate-limited trajectory updates, not discontinuous full
pose jumps. Recompute using actual feedback as the camera and lamp move.

### Smooth motion between observations

Separate three activities:

1. Perception updates a timestamped filtered tabletop target when a fresh frame
   arrives. Use the newest valid estimate rather than building a queue of old
   frames or motor goals.
2. IK produces reachable joint references near the current motion branch while
   the mechanism is already moving. Discard stale solver results and reject
   jumps or infeasible solutions.
3. A fixed-period motion controller follows a rolling trajectory with bounded
   joint velocity and acceleration (and preferably bounded jerk). Replan from
   the current commanded position AND velocity, preserving velocity continuity;
   do not restart a stop-to-stop movement at every frame. The ESP32/servo layer
   continues executing between Pi observations, subject to its watchdog.

Higher observation frequency does not require higher motor speed. It permits
smaller corrections to an ongoing smooth trajectory. Motor speed is determined
by target motion, kinematics, and configured limits. If the hand outruns those
limits, the lamp must lag safely rather than accelerate without bound. Discrete
digital measurements are compatible with continuous-looking physical motion;
the harmful behavior is repeatedly stopping or jumping between complete poses.

An alternative once the geometry is known is differential IK: map tabletop and
direction error plus estimated target velocity through the task Jacobian to
bounded joint velocities. Integrate those into servo position references with
the same acceleration limits. This avoids repeatedly selecting unrelated IK
solutions, but still needs singularity handling and reachability constraints.

In general, hitting a table point supplies two constraints and fixing beam
direction supplies two more. Exact camera centering would add unnecessary
constraints and is excluded. Four joints may support the four primary task
constraints, but feasibility is not guaranteed: check actual geometry, task
Jacobian/rank, workspace, and visibility over the whole trajectory.
If the camera and beam axes are coincident, some constraints overlap; with
offset parallel axes, close-range parallax still matters. If visibility and the
light task cannot coexist, change the mounting, relax a requirement explicitly,
or add an independent camera axis/fixed camera. Software alone cannot add DOFs.

## Loop and loss behavior

```text
Perception loop (on fresh frames, while motors move):
  image + capture-time joint feedback
    -> fingertip pixel -> calibrated ray -> table point in B
    -> latest timestamped filtered target

Motion loop (fixed-period, while perception runs):
  latest valid target + angle setpoints + joint feedback
    -> continuous-branch IK with camera visibility constraint
    -> rolling smooth trajectory -> ESP32 limits/watchdog -> servos
```

Start disarmed. Acquire a stable target without movement, then require explicit
arming. Use separate gesture filtering/debouncing to adjust angle setpoints
without changing hand identity or accidentally issuing legacy HOME/motor steps.
Ramp angle changes to keep trajectories continuous. A gesture that hides the
fingertip may temporarily invalidate the positional target.

On invalid tracking, stop advancing the trajectory; do not keep chasing a stale
target. On sustained loss, stale feedback, camera stall, link fault, or repeated
IK failure, enter a latched hold/disarmed state with explicit re-arm after stable
reacquisition. The ESP32 must independently enforce a fresh-control watchdog;
background PING messages must not renew motion authorization. Define safe
servo hold/deceleration behavior and verify it under load before integration.

Exact update rates, timeouts, tolerances, and motion bounds must be selected
from measured latency and supported hardware tests, not assumed here.

## Validation before motor-enabled following

1. Simulate FK, ray/plane intersections, and IK using the actual link geometry.
   Check feasible/infeasible angle requests, joint limits, and IK branch changes.
2. Calibrate camera intrinsics, tabletop plane, joint offsets, and camera/light
   mounting transforms. Check predicted versus observed table reference points.
3. Show the projected fingertip target and proposed light intersection in a
   motor-free preview. Measure position error at known tabletop points.
4. With a stationary tabletop target and supported, manually moved mechanism,
   verify that its estimated B-frame position stays fixed. This directly tests
   moving-camera compensation and time alignment.
5. Validate independent motor commands, feedback, stopping, and watchdogs.
6. Enable slow following within a small verified region. Measure table spot
   error, angular error, latency, jitter, visibility margin, and fault response.

Next implementation milestone: a motor-free geometric preview with explicit
calibration inputs and simulated/replayed joint feedback. Do not add live IK
motor commands until the geometry and compatible Pi/ESP32 protocol exist.
