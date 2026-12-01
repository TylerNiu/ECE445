# Arm geometry and kinematic convention

Recorded 2026-11-10. Preliminary model; not calibrated for motor commands.

## Confirmed by the user

- Four motors: a base motor rotates the entire arm in azimuth, followed by
  three arm joints whose rotation axes are parallel to each other.
- Base-box height: 60.99 mm. This is not yet a confirmed shoulder-axis height
  above the tabletop; mounting offsets must be measured separately.
- After clarifying that ID2 is the shoulder-side end of the 149.91 mm link,
  the user reports tabletop-to-ID2 rotation-center height of approximately
  10 cm = 100 mm. Use h = 100 mm for the initial model, not the 60.99 mm
  box height. This supersedes the earlier 24.5 cm interpretation; the reference
  point of that earlier measurement was not established. This is a ruler
  estimate; its uncertainty has not been quantified.
- HOME reference correction: the user subsequently identified the current live
  pose as straight UP. Three read-only samples agreed on raw positions
  [2964, 850, 2057, 1291], with torque=0 on all motors. Those values now map to
  geometric angles [0, 90, 0, 0] degrees. This supersedes the earlier horizontal
  HOME interpretation from the drawing. No motor was moved or locked to capture it.

## Supplied servo calibration

Source: `C:/Users/chris/Downloads/ROBOT_IK_CALIBRATION.md`, reviewed 2026-11-10.
These are supplied records, not measurements repeated during this session.

| Joint | ID | HOME raw | Safe minimum raw | Safe maximum raw | Increasing raw |
|---|---:|---:|---:|---:|---|
| Base yaw | 1 | 2964 | 1975 | 3909 | Negative yaw |
| Shoulder | 2 | 850 | 93 | 1685 | Negative pitch |
| Elbow | 3 | 2057 | 1236 | 2942 | Negative relative pitch |
| Head pitch | 4 | 1291 | 1006 | 2257 | Positive relative pitch |

For direct-drive joints, the supplied scale gives:

  q_i = q_home_i + sign_i * (raw_i - home_raw_i) * 2*pi / 4096

Here q_home = [0, pi/2, 0, 0]. The raw HOME values above are the new live
snapshot; supplied safe intervals are unchanged. After manual comparison with
the live model, the user reported ID1 and ID3 flipped, while ID2 and ID4 matched.
The current signs are [-1, -1, -1, +1], with the HOME offsets unchanged.
The old configuration is archived in `config/arm.before-upright-home.json`.

No wraparound is intended within the supplied safe intervals. Positive planar
pitch raises the straight chain. Use sign=-1 for IDs 1, 2, and 3, and sign=+1
for ID4, following the user's manual direction checks. This supersedes the
earlier assumption that ID3 and ID4 had the same sign. Positive base yaw is
counterclockwise when viewed from above (+X toward +Y); increasing ID1 raw now
correctly produces the opposite yaw direction in the model.
Do not recapture arbitrary ARM positions as these fixed calibration HOME values.

## Read from the supplied drawing; confirm before calibration

- Shoulder to elbow axis: L1 = 149.91 mm.
- Elbow to head-side axis: L2 = 120.25 mm.
- Head-side axis to indicated lamp-front reference: 58.96 mm. This does not
  establish the optical source position, beam direction, or camera transform.

The supplied calibration document identifies the 58.96 mm endpoint specifically
as the camera reference point. At the corrected upright HOME pose, assuming that
segment is collinear, shoulder-to-camera displacement is 329.12 mm vertically.
The camera optical center/axis and light source/axis still need mounting offsets
relative to that reference point.

## Proposed ideal model

Assume the base yaw axis is vertical, the three parallel axes are horizontal,
and the shoulder origin lies on the base yaw axis. These mounting assumptions
still need confirmation. Any lateral/radial shoulder offset must be included.

Define base-frame +Z upward, q0 as base yaw, and q1/q2/q3 as relative shoulder,
elbow, and head pitch angles. In the arm plane, positive pitch raises the arm
from horizontal. All equations use radians and consistent length units.

For shoulder-axis height h and zero shoulder radial offset, the head-side joint
position is:

  r = L1 cos(q1) + L2 cos(q1 + q2)
  z = h + L1 sin(q1) + L2 sin(q1 + q2)
  p_wrist = [r cos(q0), r sin(q0), z]

The head pitch is phi = q1 + q2 + q3, before a calibrated optical mounting
offset. The source/camera positions require full head mounting transforms;
do not substitute the housing-front dimension without confirming its meaning.

## Inverse kinematics starting point

For a desired head-side joint position (x, y, z) and head pitch phi, on the
outward-reaching branch r >= 0:

  q0 = atan2(y, x)
  r = sqrt(x*x + y*y)
  z_rel = z - h
  D = (r*r + z_rel*z_rel - L1*L1 - L2*L2) / (2 L1 L2)
  q2 = atan2(+/-sqrt(1 - D*D), D)
  q1 = atan2(z_rel, r) - atan2(L2 sin(q2), L1 + L2 cos(q2))
  q3 = phi - q1 - q2

Reject abs(D) > 1 beyond numerical tolerance; do not clamp unreachable targets
into reach. Evaluate both elbow branches against joint limits, clearance, and
continuity. Base-axis targets r = 0 leave yaw ambiguous. The implemented solver
also evaluates q0 = atan2(y,x)+pi with signed r = -sqrt(x*x+y*y), so folded
negative-radial configurations are included. For camera/source targets it first
subtracts the oriented last-link offset before solving the two-link triangle.
These formulas assume a desired wrist pose, not a tabletop point directly.
Convert the desired optical pose through measured mounting offsets first.

## Task limitation

For a beam axis lying in the arm plane, its horizontal projection is aligned
with base yaw (or the opposite direction). The arm cannot translate sideways
within a fixed-yaw plane. Consequently, target location and arbitrary beam
azimuth are coupled. Four motors do not guarantee four independent constraints
for tabletop position plus beam direction. Verify reachable combinations with
the actual offsets before promising independently selectable illumination angles.

## Measurements still needed

1. Shoulder offsets from the base yaw axis. Initial tabletop-to-shoulder-axis
   height is now recorded as approximately 100 mm; refine if validation requires.
2. Confirmation of the two joint-axis distances read from the drawing.
3. Head-joint-to-light-source and head-joint-to-camera transforms, including
   beam and optical-axis directions.
4. Each joint's servo ID, zero-reference pose, count-to-angle scale, direction,
   safe position range, speed/acceleration limits, and any transmission ratio.
5. Validation that the base axis is normal to the table and arm axes are
   horizontal as assumed; account for measured mounting errors if necessary.
