# ID2 encoder zero moved — 2026-11-11

The operator requested raw encoder zero at the physical location previously
reported as 3938, while keeping upright joint HOME at 0 degrees. Applied:

`new_raw = (old_raw + 158) mod 4096`

- Old raw 3938 now corresponds to raw zero.
- The equivalent upright HOME reference moved from raw 872 to raw 1030.
- ID2's saved continuous raw interval shifted from -152..1821 to 6..1979.
- Joint-degree limits, encoder direction, FK geometry and fitted camera rays
  were preserved. No other servo was written and no operating mode changed.
- Offset bytes changed from [85, 0] to [73, 8]. Native calibration established
  feedback offset polarity -1 before the exact requested offset was written.
- The EEPROM lock was restored to its original value 1 and offset readback was
  verified. A power-cycle retention check has not yet been performed.

The servo was FREE for calibration. This firmware was observed to implicitly
enable holding on a goal write, so FREE was explicitly reapplied and verified
after priming its measured-current goal. The final audit recorded torque OFF,
raw 4091, stored goal 4091, offset [73, 8], lock 1. The old configuration and
calibration journal are in config/history. A pending/uncertain calibration
journal blocks controller startup rather than risking mismatched coordinates.

## Operator's next step

Support the arm. With ID2 FREE, manually align the links in the physical
straight-up HOME pose; use the re-home dialog to Read and Save. Do not press
Go HOME from the current out-of-range endpoint. The actual endpoint was around
90.97 degrees and remains outside the saved +90-degree joint limit until the
operator repositions it. Other joints retain their existing torque states.

The requested wrap location is only six encoder counts (0.53 degrees) outside
the +90-degree limit. Powered goals within 32 counts (2.8 degrees) of raw zero
are refused to retain an operational boundary buffer. Actual wrapped servo
execution remains locked; moving the encoder origin does not change the
observed unsafe firmware behavior at its new raw boundary. Choose a wrap point
farther outside the mechanical range if the full near-edge range is required.

Hardware register behavior follows the [Waveshare ST servo memory map](https://docs.waveshare.com/Memory_Map_Explanation/ST_Servo_Memory_Map_Explanation).
