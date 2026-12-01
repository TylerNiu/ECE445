# Re-home / realign reference

Open **Re-home / realign reference…** from the IK workbench or motor panel.
The dialog corrects the software's encoder-to-angle reference; opening it or
saving calibration does not command a motor position or enable torque.

1. Support the mechanism and use **Free all** if aligning by hand.
2. Put the selected joints in their physical HOME pose. With all selected, the
   three links and head are straight UP, and the base faces its original +X
   forward direction. HOME angles remain `[0, 0, 0, 0]` degrees.
3. Select all four joints or only those requiring correction.
4. Click **READ ALIGNED POSE**. The controller samples the encoders for half a
   second and rejects motion/jitter exceeding two counts. Review old/new HOME
   counts and the proposed shifts.
5. Click **SAVE THIS ALIGNED POSE AS HOME** only after physical alignment. A
   second stationary sample must still match the preview within two counts.

The saved values update `config/arm.json`; the old file is copied to
`config/history/arm-before-rehome-<timestamp>.json`. Reload is immediate for IK,
the live 3D model, motor-angle readouts and workspace safety checks. Encoder
directions and link dimensions do not change. Safe raw intervals shift by the
same amount as HOME to preserve their calibrated physical angle intervals.
Continuous raw intervals may cross encoder 0/4095. They shift with HOME without
clipping, preserving the same continuous joint-degree ranges.

IK previews are cleared after saving. A loaded fitted camera ray model survives
encoder HOME changes. It stores rays in the rigid head frame, not a table-point
mapping or old encoder pose. Table intersections are recomputed from the current
arm pose. The camera mounting and geometric model must remain unchanged.
Check one table point after realignment. The resume launcher loads the fitted
parameters automatically. Old survey files remain on disk as provenance.

HOME recovery can read valid encoders outside the old configured safe ranges,
because a shifted zero can invalidate those old ranges. Normal motor movement
still enforces its joint limits, collision checks and health protections. Saving
does not rewrite servo EEPROM or discover a physical HOME automatically. Encoder
readings alone cannot verify that the operator has placed the arm straight up.
