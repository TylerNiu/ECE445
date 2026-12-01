# Raspberry Pi camera-only vision check

Installed 2026-11-10 on the project's Pi 5, hostname `pi`, using 64-bit
Raspberry Pi OS (Debian 13), Python 3.13.5, and Camera Module 3 Wide
(`imx708_wide`). Its IP during setup was `10.192.36.65`; DHCP can change it.
No credentials are stored in this repository.

## Installed location

`/home/pi/robotic-lamp-vision/` contains the camera-only `vision_probe.py`,
the existing `pi5_gestures.py` prototype, gesture model, and a separate `.venv`.
The prototype still expects a serial link and is not the camera test entry point.
Do not run it against the laptop's direct servo adapter.

The OS already supplied Picamera2/libcamera and NumPy. The environment inherits
system packages as recommended by the
[Picamera2 manual](https://datasheets.raspberrypi.com/camera/picamera2-manual.pdf).
MediaPipe and its OpenCV dependency are installed inside the environment.

```bash
python3 -m venv --system-site-packages ~/robotic-lamp-vision/.venv
~/robotic-lamp-vision/.venv/bin/python -m pip install -r requirements-pi-vision.txt
```

The exact vision package pins are in `raspberry_pi/requirements-pi-vision.txt`.
The model is Google's
[Gesture Recognizer float16 version 1](https://storage.googleapis.com/mediapipe-models/gesture_recognizer/gesture_recognizer/float16/1/gesture_recognizer.task).
The locally downloaded model was copied to the Pi, rather than redownloaded.

## Run over SSH without a display

```bash
cd ~/robotic-lamp-vision
.venv/bin/python vision_probe.py --duration 30
```

Show a hand in the camera's view. The program processes 640x480 unmirrored
frames and emits one JSON observation per second, including all 21 normalized
landmarks, all 21 hand-centered world landmarks, handedness, gesture scores,
and inference time. The final summary reports processed and hand-detected frame
counts. Gesture recognition is not required for landmarks to be reported.

Sensor timestamps are camera metadata in nanoseconds; the separate processing
timestamp is a monotonically increasing input to MediaPipe. They are not yet
aligned with motor feedback or laptop time for moving-camera geometry.

## Optional local display

From a terminal on the Pi desktop:

```bash
cd ~/robotic-lamp-vision
.venv/bin/python vision_probe.py --duration 0 --preview
```

Q/Escape or Ctrl+C ends the check. A normal SSH terminal without a graphical
session should use headless mode instead. This program opens no serial ports,
sends no motor commands, and saves no images or video. It is a vision diagnostic,
not the continuous tracking controller.

## Laptop browser preview through SSH

The diagnostic also supports `--http-port 8765`. This starts an unmirrored,
annotated JPEG preview and a JSON `/status` endpoint bound only to the Pi's
loopback interface. The page includes a collapsible list of all landmark data.
JPEGs are held in memory rather than recorded to disk. Launch on the Pi:

```bash
cd ~/robotic-lamp-vision
.venv/bin/python vision_probe.py --duration 0 --http-port 8765
```

The installed camera was upside down, so its active preview now uses
`--rotate 180`. Rotation is applied before inference, keeping preview and
landmark coordinates consistent. `/status` includes `rotation_deg`. The
default remains 0 for other mountings. Future pixel-to-ray calibration must
account for this rotation (or calibrate on the same rotated images).

In a separate laptop terminal, forward the local port:

```powershell
ssh -N -L 127.0.0.1:8765:127.0.0.1:8765 pi@10.192.36.65
```

Then open `http://127.0.0.1:8765` on the laptop. Keep the SSH connection open.
Stop the detector with Ctrl+C in its launching terminal and close the tunnel
when finished. Only one program should use the camera at a time.

During setup the preview was launched in the background on the Pi, with stderr
in `~/robotic-lamp-vision/preview-error.log` and observation stdout discarded.
It is not enabled as a boot service. The laptop tunnel runs in the active tool
session. HTTP status and a valid JPEG were retrieved successfully; automatic
browser launch was blocked by the execution policy, so opening the link is manual.

## Initial test result

A 45-second headless run completed normally: 1,335 processed frames, 29.33 FPS
including startup, and approximately 31 ms per inference on frames without a
detected hand. It reported zero hand-detected frames, so that run verifies the
camera/inference pipeline but not successful hand recognition. Performance when
tracking a hand must be measured separately.

Installed versions checked directly: MediaPipe 1.2.2, OpenCV 5.0.0, NumPy 2.2.4.
The Pi's `installed-packages.txt` records the local environment's installed pip
packages. Pip also reported an inherited `types-seaborn` / `pandas-stubs` typing
dependency mismatch; camera capture and inference ran despite that unrelated
system-package metadata warning.
