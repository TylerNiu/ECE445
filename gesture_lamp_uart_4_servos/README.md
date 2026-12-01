# Raspberry Pi 5 + ESP32-S3: FOUR-servo gesture-controlled lamp (prototype)

- `esp32_lamp/esp32_lamp.ino`: Arduino firmware for four Feetech ST3215/STS serial bus servos.
- `pi5_gestures.py`: MediaPipe gesture recognition on Raspberry Pi 5, GPIO UART to ESP32-S3.
- `requirements.txt`: Python dependencies.

**The four motor IDs and hand mapping are placeholders, not verified physical joint assignments.** This example has not been compiled on your ESP32-S3, connected to your PCB, or load-tested. Verify your motor interface, physical joint limits and direction before use. Changing to four servos does not itself establish how all four motors are wired or what each motor moves.

## Critical hardware checks

1. Pi 5 physical pin 8 (GPIO14 TX) -> ESP32 GPIO16 (RX, PI_TX). Pi 5 physical pin 10 (GPIO15 RX) <- ESP32 GPIO17 (TX, PI_RX). Connect GND (e.g. Pi pin 6). Both use 3.3 V logic. NO 5 V on UART pins.
   On Raspberry Pi 5, use `dtoverlay=uart0-pi5` in `/boot/firmware/config.txt` (under `[all]`), disable serial console, reboot, and verify `/dev/ttyAMA0` maps to header UART before use.
2. ESP32-S3 uses `Serial2` at 115200 for Pi commands on GPIO16 RX/GPIO17 TX. The separate servo `Serial1` bus at 1 Mbps has **unconfigured pin placeholders (-1)**, and motor operation is intentionally disabled until you set the actual PCB servo bus pins. It needs a **3.3V-compatible half-duplex STS interface**. The ST3215 data signal is half-duplex, not a normal separate RX+TX push-pull bus. Do not tie the two ESP32 pins together. If your custom PCB has independent servo channels instead of one shared STS bus, the firmware must be changed to use those channels.
3. The four servos on a shared bus must have **four distinct IDs**. Example assumes IDs `1,2,3,4`. Read positions and check all four IDs before attempting movement. Repeated factory ID 1 will not work on one bus.
4. Power servos from a suitably protected motor supply. Do not power them from the ESP32. Provide adequate common signal GND and an accessible motor-power cutoff. Cutting power can let the lamp fall under gravity; mechanically support it first.
5. The firmware moves **30 counts at a time** (~2.6° for a 4096-count revolution) and stops at ±90 counts from the pose captured at ARM. This is only a modest *relative* software bound, **not a verified mechanical collision limit**. Test each joint unloaded and supported.
6. `HOLD` commands observed positions; it does **not** disable torque and is **not an emergency stop**.

## Arduino IDE on ESP32-S3

- Install Espressif's ESP32 board support.
- Install Feetech's `SCServo` / `FTServo_Arduino` library: https://github.com/ftservo/FTServo_Arduino
- Open `esp32_lamp/esp32_lamp.ino` and configure `SERVO_RX_PIN`, `SERVO_TX_PIN` and `motorIds[4]` to your hardware.
- USB CDC On Boot is optional for diagnostics; Pi communication uses GPIO16/17 UART, not USB.
- Compile and upload; the firmware expects all four servos to respond to `ARM`.

## Raspberry Pi 5 installation

On 64-bit Raspberry Pi OS:

```bash
sudo apt update
sudo apt install -y python3-venv python3-opencv python3-picamera2
python3 -m venv ~/lamp-env --system-site-packages
source ~/lamp-env/bin/activate
python -m pip install -r requirements.txt
curl -L -o gesture_recognizer.task https://storage.googleapis.com/mediapipe-models/gesture_recognizer/gesture_recognizer/float16/1/gesture_recognizer.task
ls -l /dev/ttyAMA0
```

In case of USB serial permissions errors: `sudo usermod -a -G dialout "$USER"`, then log out and in.

### Test all FOUR servos manually first

```bash
python pi5_gestures.py --port /dev/ttyAMA0 --manual
```

At the prompt, send `STATUS` (four positions should be returned), then `ARM`. Test **one at a time**: `M1+`, `M1-`, `M2+`, `M2-`, `M3+`, `M3-`, `M4+`, `M4-`. Use `HOME`, `HOLD`, `DISARM` as needed. `LEFT`/`RIGHT` and `UP`/`DOWN` remain aliases for M1 and M2. If any ID fails, `ARM` is rejected.

### Camera gesture mode

USB camera:

```bash
python pi5_gestures.py --port /dev/ttyAMA0 --camera usb --device 0
```

CSI camera: use `--camera picam` instead. Add `--swap-hands` if MediaPipe left/right labels appear reversed on your camera.

| Gesture | Left hand | Right hand |
|---|---|---|
| Thumb up | Servo ID 1: positive | Servo ID 3: positive |
| Thumb down | Servo ID 1: negative | Servo ID 3: negative |
| Victory / peace | Servo ID 2: positive | Servo ID 4: positive |
| Index pointing up | Servo ID 2: negative | Servo ID 4: negative |
| Open palm | All four return to captured ARM positions | Same |
| Closed fist | All four HOLD | Same |

The vision code tracks **one hand at a time**, using which hand is recognized as the motor group selector. On-screen handedness should be checked. Press `A` to ARM (program waits for an `OK ARM` acknowledgement); `X` to HOLD; `Q` to exit. The same gesture held continuously commands only **one small increment**; change or relax the gesture before repeating. No valid hand for 0.8 seconds sends HOLD. A 1.6-second serial-heartbeat loss disarms the ESP32 and attempts to hold all four motors.

## What must be customized next

The left/right-hand mapping is only a placeholder. Once you identify what each of the four servo IDs physically controls and the joint's safe travel range, replace it with appropriate coordinated gestures and hard joint limits. For a custom PCB with four independent servo interfaces rather than a single half-duplex serial bus, update the Arduino hardware driver accordingly.

## References

- Feetech official Arduino library: https://github.com/ftservo/FTServo_Arduino
- MediaPipe Gesture Recognizer: https://developers.google.com/edge/mediapipe/solutions/vision/gesture_recognizer/python
- ESP32-S3 CDC: https://docs.espressif.com/projects/arduino-esp32/en/latest/tutorials/cdc_dfu_flash.html

## GPIO UART link-only check before wiring motors

With ESP32 code uploaded, servos disconnected/unpowered, and the three UART wires installed, send `PING` and expect `PONG` at 115200. Motors remain disabled until correct servo interface pins are configured.

```bash
python - <<'PY'
import serial, time
s = serial.Serial("/dev/ttyAMA0",115200,timeout=1)
s.write(b"PING\n")
time.sleep(.1)
print(s.read(300).decode(errors="replace"))
s.close()
PY
```

Do not assume `/dev/serial0` maps to the 40-pin header on Pi 5. Keep serial console disabled and use the UART0 overlay.
