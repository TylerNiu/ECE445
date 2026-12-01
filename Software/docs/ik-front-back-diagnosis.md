# Front/back IK asymmetry — 2026-11-11

## Later clarification: UI azimuth convention

The operator confirmed that UI azimuth means the direction FROM the target TO
the camera: 0 degrees places the camera on the dot's +X side, pointing light
toward -X. The old UI passed that value straight into the camera-to-target beam
solver, producing the observed 180-degree side reversal. The interface now
converts source azimuth to beam azimuth by adding 180 degrees. The low-level
planner/CLI still use explicitly documented beam-travel azimuth.

For the reported dot (-199.78, 3.62), the old 0-degree beam request placed the
camera near (-224.51, 4.13, 48.23), on the -X side. With UI camera-side azimuth
0, the request becomes beam azimuth 180; the computed camera is on the +X side
of that dot. A regression test verifies the side and forward table intersection.
Requested input values remain unchanged when an angle is substituted.

The updated constraints were also confirmed active: the reported preview used
wrist +93.25 degrees, beyond the previous +84.9-degree bound. Logs/previews now
include the exact limit ranges used. Base yaw remains limited to +/-90 degrees;
targets near bearing 179 degrees still require a folded/signed-radius branch
unless the operator measures and permits a wider base range. This is reported
separately from camera-side azimuth. The gold preview arrow shows light travel;
the red endpoint is labelled with camera XYZ.

## Earlier range diagnosis (historical limits)

The tabletop solver searches both oriented yaw planes and elbow branches. Its
front/back mirror equations are correct in the reproduced case; the configured
joint limits are not symmetric about upright HOME.

At diagnosis the approximate allowed joint angles were:

| Joint | Allowed degrees |
| --- | --- |
| Base yaw | -83.1 to +86.9 |
| Shoulder | +16.6 to +156.5 |
| Elbow | -77.8 to +72.2 |
| Wrist | -25.0 to +84.9 |

For a target at (-200, 0), camera height 196 mm, down elevation 80.2 degrees,
and beam azimuth 180 degrees, the safe back pose is approximately
`[0, 103.97, 71.89, 84.29]` joint degrees. Reflection across X=0 gives the
front pose `[0, 76.03, -71.89, -84.29]`, at target (+200, 0) with beam azimuth 0.
It preserves camera height and mirrored position/direction. The wrist lower
limit rejects this front pose. A simulation-only wrist interval extended to
-85 degrees admits it, with under 0.5 mm tabletop error after encoder rounding.
This diagnostic did not change physical/configured joint limits or move motors.

For more distant targets, e.g. +/-360 mm at elevation 45 degrees, both mirrored
poses already fit the current wrist range. The asymmetry therefore depends on
target and beam geometry; it is not a universal 180-degree coordinate rotation.

Another issue was the UI: auto-substitution wrote its effective azimuth/tilt
back into the request fields. Clicking a new target then reused that substituted
direction, making a previous opposite-facing solution appear to be the request.
The UI now retains requested angles, labels azimuth as WORLD BEAM azimuth, and
shows effective angles and base yaw separately in the preview summary.

Beam azimuth is the light's horizontal travel direction from camera to target.
It is distinct from the base joint yaw. A folded arm can have a 180-degree
difference between those values while correctly aiming at the target.

For diagnosing unreachable requests, turn off **Auto-adjust unreachable angles**
and compare the exact requested pose with the configured bounds. Measure physical
wrist/shoulder/elbow travel before widening limits. Do not add a global 180-degree
flip or relax a physical limit merely to make the mirrored solution appear.
