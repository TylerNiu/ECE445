# Resume the validated lamp setup

Last validated by the operator: 2026-11-11. IK/manual controls, moving-camera
pixel-to-table projection, and index fingertip plotting work. Continuous
finger-following IK is now available for testing with **START FINGER FOLLOW**. Plotting
alone never moves motors; enable following explicitly after setting distance and
checking the fingertip projection.

## Start next time

1. Connect the motor adapter and power on the Pi. Keep the camera mounting fixed.
   COM12 and Pi IP `10.192.36.65` were last used; either may change.
2. On the laptop, open a terminal and run this command. Enter the Pi account
   password when prompted; leave the terminal open. It starts the camera if it
   is not already running and forwards the preview to the laptop:

   ```powershell
   ssh -L 127.0.0.1:8765:127.0.0.1:8765 pi@10.192.36.65 "cd /home/pi/robotic-lamp-vision; if ! pgrep -f '^.venv/bin/python camera_alignment_stream.py' >/dev/null; then nohup .venv/bin/python camera_alignment_stream.py --rotate 180 --port 8765 --hand-model hand_landmarker.task > camera-alignment.log 2>&1 < /dev/null & fi; sleep infinity"
   ```

   If the preview already works at `http://127.0.0.1:8765/status`, reuse that
   existing tunnel instead. Do not open a second controller on the motor port.
3. In another terminal:

   ```powershell
   cd C:\ECE445\Software
   .\resume-lamp.ps1
   ```

   Use `-Port COMxx` if the USB port number changed. Startup is read-only and
   loads the fitted camera ray parameters automatically; no old table marks are loaded.
4. Open **Re-home / realign reference**. Support the arm, use Free if needed,
   and align the links straight UP with the base facing the SAME yaw-zero
   direction as this session. Read the aligned pose, then save HOME.
   Fitted pixel-to-head ray parameters are independent of encoder HOME offsets.
   The live table intersection is calculated again using the current arm pose.
   No motor movement is commanded by saving HOME. Hold the supported arm when ready.
5. Point toward the table and touch one known spot with the index fingertip.
   Check that the pink table marker agrees before adding automatic following.

If geometry, encoder directions, camera mounting, resolution or image rotation
changed, repeat camera alignment. Restoring HOME must restore the same physical
pose, not redefine the base's forward direction. A raised fingertip is projected
onto the table and does not give true fingertip height. Autofocus remains on;
the four-point fit approximates wide-angle lens distortion.

## Saved state

- `config/arm.json`: latest measured zeros, signs, lengths and safe joint ranges.
- `config/workspace.json`: tabletop and centerline collision limits.
- `config/resume.json`: fitted-parameter path and last-used connections.
- `config/camera-ray-fit.json`: reusable pixel-to-head ray matrix, image size and
  mount/geometry metadata. No table points, homography or old arm pose.
- `captures/camera-alignment/20261111-003203-292354/`: full calibration, reference
  images, surveyed marks and click tests. P3/P4 were operator-provided table XY.
- `checkpoints/`: dated source/config archive, calibration directory, Pi deployment bundle,
  environment versions and SHA-256 manifest from the saved working session.
- `docs/camera-alignment.md`: mapping assumptions and finger plotting behavior.

HOME angles `[0, 0, 0, 0]`, raw signs `[-1, -1, -1, +1]`, lengths
`149.91/120.25/58.96 mm`, shoulder height `100 mm`. Current measured raw HOME is
stored in configuration, not hardcoded in the launcher.

Shared IK/follow/manual speed: **All motors speed** above the left controls,
0.1–60 degrees/s, default 14. Stop tracking before editing. **HOME speed** is
independent, with the same range and a default of 4 degrees/s.
Runtime health policy: temperature at or
above 55 C continuously for 5 s, load at or above 600/1000 continuously for 1.5 s.
Voltage/native servo errors and geometric limits retain their existing checks.
Body safety uses link centerlines and configured gaps, not a full CAD model.

## Clear warnings and return HOME

The workbench's **Camera-side azimuth** is measured from target to camera.
0 degrees puts the camera on the dot's +X side; light travels toward -X.
The planner/CLI's beam-travel azimuth is the opposite vector (UI value +180
degrees). The summary prints both conventions and base yaw separately.

**Clear / recheck** reads health and geometry without moving; a resolved fault
clears the red latched display. When a manually repositioned arm returns inside
the constraints, its live constraint warning clears automatically. No motion
resumes automatically.

**Go HOME + clear** checks the current pose and the full return path, then sends
the saved raw encoder HOME goal at 4 degrees/s (joint angles `[0, 0, 0, 0]`).
It does not solve IK or add another 90 degrees. STOP remains available.
Every position command is read back, and movement more than 8 encoder counts
outside a joint's start-to-goal interval stops the move, including joints
commanded to stay still. A failed readback is a fault, not successful motion.
Errors clear only after reaching HOME and passing a fresh health/geometry check.
This button moves the arm; **Re-home / realign reference** instead changes the
software zero after you physically align it.

An arm already outside its joint limits or violating the tabletop/collision
clearance cannot take an unchecked automatic return path. HOME then stays
blocked: support the arm, use Free and reposition it within the safe region,
then recheck/HOME. Temperature, load, voltage and native servo errors remain active.

The left controls scroll on short displays; STOP, Clear and HOME remain fixed
at the top. The motor panel also scrolls. IK with automatic source height ranks
all sampled-height/yaw/elbow candidates by total absolute motor travel, then the
largest individual joint move, then camera distance from the base. It no longer
chooses the first feasible height. Requested beam angles remain the first choice;
angle substitution still searches nearby directions only when necessary.

**Workspace dots** in the 3D toolbar is off by default. Enabling it displays at
most 150 samples, cached along with the grid until the view changes. Stationary
scenes skip redraws; arm/fingertip updates redraw the dynamic overlays only.
The dots are display samples, independent of the mathematical safety checks.

## End a session

Close the controller normally to release the USB port. It does not automatically
free or lock the motors. Support the arm before disconnecting motor power.
Close the SSH terminal; the camera idles after 10 s without preview requests.
Calibration edits are saved atomically as they are made. Old survey files are
archived only as provenance; the resume path uses the independent fitted rays.
