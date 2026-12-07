# Standalone Pi and ESP32 lamp

The Pi runs the camera, landmark detection, and camera calibration. It sends a
head-frame bearing, the encoder pose at capture time, and a gesture to the
ESP32-S3 over 3.3 V GPIO UART. The ESP32 projects the bearing onto the selected
surface, solves IK, and checks the independent motion envelope before sending
servo goals. The laptop workspace is optional for calibration and diagnostics.

- Desk distance and Sphere distance are fixed at 300 mm. If exact aiming fails,
  the controller checks nearby targets in distance order within its planning
  budget. It keeps the last certified goal if none of the samples is safe.
- Desk starts at 45° down and uses nearby feasible tilt when needed. Sphere
  scores sampled poses by total motor travel from the encoders.
- Point to follow. The camera ray selects Desk when it hits the tabletop
  workspace and Sphere otherwise. An upper sphere intersection is required
  for Sphere. A V sign still switches modes manually, with a short hold
  before automatic selection resumes.
- The first acquisition chooses the largest visible hand. Position, scale,
  and handedness help keep that hand selected as its apparent size changes.
  The camera can use the index joint or palm if the index tip is out of frame.
- Hold an open palm to increase brightness or a closed fist to decrease it.
  The arm can follow the detected index fingertip during either gesture.
  Thumb gestures have no distance action in this setup.

## Connections

Use the Pi 5's 40-pin header for the 115200 baud, 8N1 connection. The USB
connector is used for flashing. Servo diagnostics run over GPIO UART so the
control loop does not depend on a USB serial monitor. Leave the power pins out of
the UART connection and use each board's normal power input.

| Raspberry Pi 5 header | ESP32-S3 |
| --- | --- |
| Physical pin 7, GPIO4 TX (`PI_TX`) | GPIO16 RX |
| Physical pin 29, GPIO5 RX (`PI_RX`) | GPIO17 TX |
| Physical pin 6, GND | GND |

ESP32 GPIO18 is reserved for `VBUS_SENSE` in the schematic.

Enable `dtoverlay=uart2-pi5` in the `[all]` section of
`/boot/firmware/config.txt` to use `/dev/ttyAMA2` after boot. For the current
session, run `sudo dtoverlay uart2-pi5`.
Keep the serial login console off on the lamp port.
`/dev/serial0` typically selects the Pi 5 debug connector.

The remaining connections use the servo interface and light driver separately
from the project PCB.

| Connection | ESP32-S3 pin |
| --- | --- |
| STS serial interface receive | GPIO39 |
| STS serial interface transmit | GPIO40 |
| STS interface transmit enable, active high | GPIO38 |
| LED driver PWM input, active high | GPIO4 |

The STS line uses a powered, logic-compatible half-duplex interface at 1 Mbps.
The standalone sketch follows the supplied motor test and drives GPIO38 high
to transmit and low to receive.
Use the existing driver if it exposes these logic signals, or wire an
equivalent interface with the same enable polarity. Disconnect the old laptop
motor adapter from the servo data line before attaching the ESP32 interface.
Keep the established servo supply and the MOSFET or LED driver for the light.
Connect their signal grounds to ESP32 ground. GPIO4 drives the PWM input.

## Build and try the data path

Use Arduino-ESP32 3.3.12 and ESP32S3 Dev Module with USB CDC on boot enabled.
The checked-in calibration snapshot is in
`esp32/standalone_lamp/arm_config.h`. Update the snapshot when changing HOME,
joint directions, limits, or workspace dimensions.

```powershell
arduino-cli compile --fqbn esp32:esp32:esp32s3:CDCOnBoot=cdc,USBMode=hwcdc esp32/standalone_lamp
```

Flash the sketch to the verified ESP32-S3 USB port. Start the launcher on the
Pi with the GPIO UART device. It starts the brightness camera stream when needed.

The compiled component images can also be flashed from the Pi with
`esptool`. Substitute the verified ESP32-S3 device for `/dev/ttyACM0`.

```sh
cd ~/robotic-lamp-vision
.flash-venv/bin/python -m esptool --chip esp32s3 --port /dev/ttyACM0 read-mac
.flash-venv/bin/python -m esptool --chip esp32s3 --port /dev/ttyACM0 write-flash \
  0x0 standalone_lamp.ino.bootloader.bin 0x8000 standalone_lamp.ino.partitions.bin \
  0xe000 boot_app0.bin 0x10000 standalone_lamp.ino.bin
```

```sh
cd ~/robotic-lamp-vision
ls -l /dev/ttyAMA2
sh run_standalone_lamp.sh --port /dev/ttyAMA2
```

The first run verifies the serial handshake, feedback, and brightness with
motion disarmed. For a supervised run, support the arm in the straight-up pose
and use `sh run_standalone_lamp.sh --port /dev/ttyAMA2 --set-home --arm`.
The ESP32 waits for steady encoders, records the current pose as HOME for the
session, and checks the saved raw limits before arming. HOME capture sends no
servo writes and does not change the raw travel limits or their EEPROM values.

If a physically correct HOME has shifted outside those limits, stop the bridge,
support the arm, make sure the servo torque is off, and hold it steady at
straight-up HOME with servo power available for EEPROM readback. Run:

```sh
sh run_standalone_lamp.sh --port /dev/ttyAMA2 --realign-home
```

This explicitly restores each encoder to its configured nominal HOME count and
programs the matching raw limits, preserving the calibrated angular envelope.
The service exits disarmed. An interrupted write blocks arming across reboots.
With the arm supported and changed servos free, use `--recover-home` to restore
the recorded servo registers before trying realignment again.

`Ctrl+C` requests a hold and turns off the LED. A stale camera stream or lost link also requests a hold
and turns off the LED. Firmware faults require checking the motor and
restarting the ESP32 before arming again.

[ESP32-S3 USB CDC guide](https://docs.espressif.com/projects/arduino-esp32/en/latest/tutorials/cdc_dfu_flash.html)
· [Raspberry Pi UART configuration](https://www.raspberrypi.com/documentation/computers/configuration.html#configuring-uarts)
· [Arduino-ESP32 LEDC documentation](https://docs.espressif.com/projects/arduino-esp32/en/latest/api/ledc.html)
· [Espressif flash commands](https://docs.espressif.com/projects/esptool/en/latest/esp32s3/esptool/basic-commands.html)
