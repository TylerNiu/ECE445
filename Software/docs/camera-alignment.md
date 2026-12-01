# Four-mark camera alignment

Run the existing IK workbench with both added panels:

```powershell
python -m lamp_kinematics.workspace_app --port COM12 --motor-panel --alignment
```

The original IK/table interface remains available. Camera recording uses its
single existing motor connection and sends read requests only. Manual angle
commands remain in the motor panel. Nothing moves automatically during alignment.
STOP/HOLD and Space/Escape work from all three windows.

## Sequence

1. Put four distinguishable marks on the fixed table/paper. Arrange the camera so
   all four marks are visible. Keep the base and paper fixed for the entire session.
2. With the arm settled, click **CAPTURE REFERENCE IMAGE + POSE**. This freezes one
   image and records the actual encoder pose. Click P1–P4 around the perimeter in
   clockwise or counterclockwise order, without crossing the quadrilateral.
3. The view switches back to live video. Use the motor controls to center its
   cyan crosshair on physical P1. Let the arm settle, then click **RECORD P1**.
4. Repeat for P2, P3, and P4. The app records actual motor readings and the modeled
   center-ray/table intersection. The points appear in purple in the existing 3D
   workbench, with rays from the saved reference camera origin.
5. Click **FIT + SAVE PIXEL → TABLE MAPPING**. In Reference view, clicking a pixel
   plots its mapped table point and cyan reference ray. Check a fifth known mark
   or ruler-measured distance to assess real accuracy; fitting four marks exactly
   does not measure calibration accuracy.

The image center is marked by a cyan crosshair, dark outline and central circle.
The Pi uses continuous autofocus, 640×480 frames, and the existing 180° rotation.
Recording requires fresh video/encoder feedback and at least half a second of
stationary motor samples. An upward or nearly horizontal center ray is rejected
when recording a table point. Reference capture itself does not require the
camera's center ray to hit the table, provided all four marks can be seen.

Each click/record saves the partial session in
`captures/camera-alignment/<timestamp>/alignment.json`. The folder also contains
`reference.png` and an aiming image for each surveyed point. **Load saved alignment**
restores partial or complete sessions. Geometry/encoder calibration must match.

The fitted homography belongs to the frozen reference pose. The live click test
uses it to construct reference rays, then rotates those rays by the measured
head-frame rotation and uses the current modeled camera position. This allows
testing after camera translation and rotation without reusing the old homography
as if the camera were stationary. The model assumes a rigid camera mount and
the camera center defined by the arm geometry. Lens distortion is still uncorrected.
Continuous autofocus stays enabled; focus changes are flagged and saved because
they can also affect the pixel/ray correspondence. No automatic hand tracking or
motor movement is triggered by a click. Survey coordinates inherit the arm model.

## Same-point test before/after moving the camera

Load the saved alignment, or supply its JSON path using `--calibration PATH`.
No new four-point survey is needed.

1. Click **NEW COMPARISON**. In Reference view, click a clearly identifiable
   stationary mark to set the baseline. Alternatively, use a live click with the
   arm stationary to set the baseline at its current pose.
2. Move the camera using the motor controls or a supported manual adjustment.
   Leave the base, paper, and physical test mark fixed.
3. Select **Live / crosshair**, let the arm settle, and click that SAME mark.
4. Read ΔX, ΔY and total planar distance from the baseline below the video.
   The 3D view shows a yellow baseline square and the latest cyan point/ray.

Clicks are paired with a fresh read of actual encoders and rejected if the arm
is moving or the video/pose becomes stale. Pixel resizing/letterboxing is accounted
for. The image size and rotation must match the calibration. Test images, pixels,
poses, focus metadata, ray results and differences are appended to `click_tests`
in the session's `alignment.json`. Resetting the baseline retains earlier test
records. A HOME correction invalidates the fitted mapping and baseline.

Calibration marks may lie outside the permitted motor workspace. Read-only
surveying accepts valid single-turn encoder readings outside motion limits;
normal motor commands retain all joint and collision checks. Manually supplied
table coordinates are recorded as operator measurements, without fabricated
encoder poses.

## Pi preview

The preview server has no servo access. Omit `--hand-model` for camera-only use:

```bash
cd ~/robotic-lamp-vision
.venv/bin/python camera_alignment_stream.py --port 8765 --rotate 180
```

It serves `/frame.jpg` and `/status` on Pi loopback. Forward it from the laptop:

```powershell
ssh -N -L 127.0.0.1:8765:127.0.0.1:8765 pi@10.192.36.65
```

Use `http://127.0.0.1:8765/frame.jpg` in the alignment window. The server captures
at 10 FPS and stops camera capture after ten seconds without preview requests.
**Pause preview** or closing the alignment panel stops requests; reconnecting
wakes the camera. The server and tunnel are not installed as boot services.

## Index fingertip plotting (no automatic motion)

For resuming, use `config/camera-ray-fit.json` through `resume-lamp.ps1`. This
exports the fitted model as a 3x3 pixel-to-head-frame ray matrix. The four survey
points and old reference arm pose are not loaded or needed at runtime. HOME
encoder changes do not change this rigid camera model. Table intersection uses
the current measured arm pose. See [resume.md](resume.md).

Enable the Pi's HandLandmarker using its existing model:

```bash
.venv/bin/python camera_alignment_stream.py --port 8765 --rotate 180 --hand-model hand_landmarker.task
```

`hand_landmarker.task` can be extracted from the already-installed
`gesture_recognizer.task` ZIP bundle. The detector uses hand landmarks internally
but exports only landmark 8, the index fingertip; it does not classify gestures.
One visible hand is required. Two visible hands suppress the point rather than
selecting one unpredictably.

Load the saved alignment and leave **Plot index tip** checked in Live view.
Touch the tabletop with the index fingertip. A pink point appears on the video
and at its estimated table XY in the 3D view, with a ray from the modeled camera.
This overlay is independent of the yellow IK target and cyan click comparison;
it never issues motor commands or automatically selects an IK goal.

The JPEG and detection belong to the same frame. Capture age is transmitted in
the response, and the laptop estimates capture time using the HTTP round trip.
Encoder samples near that time are interpolated for the pose-aware projection.
This is approximate synchronization, not hardware timestamp synchronization.
Frames older than 0.8 seconds, encoder gaps over 0.25 seconds, changed camera
resolution/rotation, missing calibration, hand loss, or ambiguous multiple hands
clear the point. Pausing preview or disabling the checkbox also clears it.

The intersection assumes the fingertip is on the table. A raised fingertip gives
the ray's tabletop intersection, not its actual 3D height. Keep the base/table
reference fixed. Wide-angle lens distortion and autofocus changes remain sources
of error in the four-point approximation.
