# Working session handoff — 2026-11-11

Operator confirmed that the camera mapping, moved-camera validation and index
finger detection/table plotting work. Stop here; no automatic following exists.

Resume instructions: [resume.md](resume.md). Launcher: `resume-lamp.ps1`.
Active fit: `config/camera-ray-fit.json`. This is a pixel-to-rigid-head ray matrix,
not a persistent mapping to the old table marks. It contains no four points or
old reference pose. Restoring physical HOME is sufficient to recover the arm
frame if mounting/geometry are unchanged. Current motor encoders determine the
camera origin/orientation for every new projection.

Original survey/images remain archived as provenance; do not load them in the
resume path or use their former table coordinates as current targets. Fitted
parameters were compared against the working survey at its four image pixels
and image center with matching world rays/table intersections. Tests also check
reuse after encoder-zero changes, GUI parameter loading, hand-loss clearing,
stale frame/encoder rejection and absence of automatic motor requests.

Next requested implementation: feed the continuously estimated fingertip table
point into IK and guarded continuous motor control. Keep the existing interface,
live green encoder arm, red IK preview, manual motor commands, STOP, headless
geometric checks and health monitoring. Camera recognition remains separate from
motor control. Do not start automatic following as part of saving/resuming.

Pi service is an on-demand Python preview/detector, not a boot service. Camera
rotation is 180 degrees, continuous autofocus, 640x480 at 10 fps. Only index tip
is exposed; two hands suppress the point. A fingertip above the table projects
to its ray/table intersection rather than a measured 3D point. Base and camera
mounting must remain stable during each session.

Snapshots in `checkpoints/` include the local source/config, original survey
folder and Pi deployment files/models/package pins. No password is stored in the resume
script. SSH uses the existing known-host trust. The USB controller must have a
single owner; normally exit the old app before starting a new one.

The Pi stopped responding while this checkpoint was saved. Its deployment bundle
was assembled from the locally saved matching scripts/model and verified package
pins; no fresh Pi filesystem or virtual-environment backup was possible.
