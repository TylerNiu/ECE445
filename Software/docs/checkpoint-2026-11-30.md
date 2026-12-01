# Software checkpoint - November 30, 2026

Rollback tag: `checkpoint-2026-11-30-before-pi-reconnect`.

Saved before resuming hardware work: Python source, tests, Pi camera scripts,
ESP32 prototype, current arm/constraint configuration, fitted camera rays,
calibration history, and local dependency versions in
`config/checkpoint-environment-2026-11-30.json`. The original gesture prototype
is also retained in the repository's `gesture_lamp_uart_4_servos` directory.

The current interface is `python -m lamp_kinematics.workspace_app --port COM12
--motor-panel --alignment --calibration config/camera-ray-fit.json` (one line).
It includes continuous finger following, fixed camera-target distance, editable
constraints, encoder feedback, and separate movement/HOME speed settings.
Startup is read-only. The Pi camera is separate; the laptop currently controls
servos directly over USB. Final ESP32/PCB integration is not established here.

Verification: `python -m unittest discover -s tests` passed 185 tests on November
30. Tk teardown printed stale `after` callback warnings; the test run reported
OK. This is offline verification, not a fresh physical tracking test.

Several earlier notes describe historical stages (including "not implemented"
statements); use `docs/workspace-testing.md` and the source for the later behavior.
`config/resume.json` also contains an outdated next-step description.

To restore the software after inspecting/backing up newer changes:

```powershell
git -C C:\ECE445 status
git -C C:\ECE445 restore --source=checkpoint-2026-11-30-before-pi-reconnect -- Software
```

Git excludes environments, logs, bulk captures, checkpoint archives, and downloaded
model binaries. Existing copies remain local; model sources and Pi package pins
are documented in `docs/pi-vision-setup.md` and `docs/resume.md`.
This tag is not a Pi SD-card image. Software rollback does not undo physical
servo EEPROM changes. Saved HOME/encoder mappings must still correspond to the
actual hardware; the earlier ID2 encoder reindex is documented in
`docs/encoder-zero-3938.md`.
