# Robotic lamp software

Software workspace for the ECE 445 gesture-controlled robotic lamp. This folder
belongs to the existing `C:/ECE445` Git repository; it is not a separate repository.

## Layout

```text
Software/
  raspberry_pi/          Camera processing and high-level command generation
    pi5_gestures.py      Existing MediaPipe gesture prototype
    requirements.txt    Python dependency starting point
  esp32/
    esp32_lamp/
      esp32_lamp.ino     Existing half-duplex servo ping diagnostic
  docs/
    current-status.md   Code review and integration gaps
    follow-hand-plan.md Follow-hand development stages
  tests/                Future host-side and integration tests
```

The source files were copied unchanged from `../gesture_lamp_uart_4_servos/` on
2026-11-10. That original folder is preserved. Make subsequent software changes
here.

## Current capabilities

- The Pi prototype uses OpenCV/Picamera2 and MediaPipe Gesture Recognizer, with
  five-frame gesture filtering, keyboard arming, and a serial heartbeat.
- The ESP32 sketch accepts `P` on its diagnostic serial console and pings servo
  ID 1 through GPIO39 RX, GPIO40 TX, and active-low GPIO38 transmitter enable.
- **The Pi and ESP32 programs do not yet implement a shared command protocol.**
  The ESP32 has no movement, Pi command UART, arming, or watchdog implementation.
- Follow-hand motion is not implemented. No physical communication or motion
  has been verified during this repository setup.

The old prototype README describes functionality absent from the actual ESP32
sketch. Use [the code review](docs/current-status.md) as the baseline.

## Development setup

### Local camera inspector (Windows)

`raspberry_pi/vision_viewer.py` runs the gesture recognizer without opening a
serial port. It displays a mirrored camera preview, numbered landmarks, all 21
normalized and world landmark coordinates, returned gesture scores,
handedness, and processing timing. It supports one hand, matching the prototype.
Press Q or Escape, or close the window, to exit. No video is recorded.

```powershell
.\.venv\Scripts\python.exe raspberry_pi\vision_viewer.py
```

Use `--device 1` to select another camera. The model defaults to
`raspberry_pi/gesture_recognizer.task`. Download the model from Google's
[version 1 gesture model](https://storage.googleapis.com/mediapipe-models/gesture_recognizer/gesture_recognizer/float16/1/gesture_recognizer.task).
The local Windows environment was installed with MediaPipe 1.2.2 and OpenCV
5.0.0.93. For a fresh Windows environment, install `mediapipe==1.2.2` (which
includes the OpenCV contrib dependency). The model and environment are ignored
by Git.

### Raspberry Pi prototype

For the camera-only detector installed on the Pi, see
[Pi vision setup](docs/pi-vision-setup.md). Its entry point is `vision_probe.py`;
it can run over SSH without a display or serial connection.

Use Python 3 on the Raspberry Pi. Create a virtual environment and install
`raspberry_pi/requirements.txt` after confirming dependency compatibility with
the target Pi OS/Python version. OpenCV and Picamera2 may need OS packages.
The gesture prototype also requires a separately supplied
`gesture_recognizer.task` model. Dependencies and camera execution have not been
validated here.

Open `esp32/esp32_lamp/esp32_lamp.ino` in the Arduino IDE with the matching
ESP32-S3 board support. The current diagnostic uses only the Arduino core.
Confirm PCB pin assignments before upload.

For a local Python syntax check (no camera or serial dependencies required):

```powershell
python -m py_compile raspberry_pi/pi5_gestures.py
```

## Integration order

1. Verify the existing single-servo ping diagnostic with the lamp supported.
2. Implement and test a common Pi/ESP32 link protocol without movement.
3. Configure joint assignments and verified position/speed limits; test each
   joint manually, including hold and communication-loss behavior.
4. Add camera-only hand-follow preview, then explicitly armed motor control.

See [the follow-hand plan](docs/follow-hand-plan.md). Keep perception on the Pi
and enforce final motor limits and watchdogs independently on the ESP32.

The proposed moving-camera control approach is recorded in the
[continuous-tracking design note](docs/continuous-tracking-design.md).
See [arm geometry](docs/arm-geometry.md) for the supplied mechanical dimensions,
initial forward/inverse equations, and remaining calibration measurements.

The laptop's offline analytical solver is ready for model testing:
`python -m lamp_kinematics fk 0 90 0 0`. See [IK usage](docs/ik-usage.md) for
pose solving, tabletop aiming, direction conventions, and tests. It has no motor
interface; raw position outputs are previews.

For the next live test, run `python -m lamp_kinematics.workspace_app --port COM12`.
It provides table-dot selection, red/green IK preview, and shared headless
table/self-collision guards before and during slow motion. See
[workspace testing](docs/workspace-testing.md) for operation and model limitations.
