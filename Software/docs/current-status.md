# Existing code review

Reviewed 2026-11-10. These findings come from source inspection, not hardware
tests. The original `pi5_gestures_simple.py` was not found; the available script
is `pi5_gestures.py`.

## Raspberry Pi

- MediaPipe Tasks Gesture Recognizer in VIDEO mode, one hand, confidence >= 0.70.
- OpenCV USB capture or Picamera2 CSI capture; preview is mirrored.
- Five matching frames gate a distinct gesture command.
- Left hand: thumb up/down sends `M1+`/`M1-`; victory/pointing up sends
  `M2+`/`M2-`. Right hand selects motors 3 and 4 instead.
- Open palm sends `HOME`; closed fist sends `HOLD`.
- Serial is 115200 baud. A background thread sends `PING` every 0.3 seconds.
- `A` requests `ARM` and waits for `OK ARM`; `X` sends `HOLD`; exit attempts
  `HOLD` then `DISARM`. Missing recognized commands for 0.8 seconds sends `HOLD`.

This is discrete gesture control, not hand-position following. Keyboard HOLD
does not latch a pause: a later stable gesture can issue another command.
The heartbeat continues if vision processing stalls. Incoming reset/disarm
messages do not update the Pi's armed state. These must be addressed before
motor integration.

## ESP32

- `Serial` is the diagnostic console at 115200 baud, not a dedicated Pi UART.
- `Serial1` drives the servo interface at 1 Mbps, RX39/TX40, enable38.
- Typing `P` transmits an ID-1 ping and checks for an exact successful reply.
- No movement commands, position reads, speed limits, joint configuration,
  arming, LED PWM, or communication watchdog exist yet.

The Pi's `PING` text contains `P` and may trigger a diagnostic ping if sent to
this console, but the sketch does not return `PONG` or acknowledge `ARM`.
This is not a compatible application link.

## Unknown hardware facts

Camera mounting, physical joint-to-ID assignments, safe joint ranges and speeds,
Pi link pins, and the PCB's complete bus topology remain unverified. The source
records pins and one motor ID; their presence does not establish hardware
correctness. No movement behavior is added by this repository setup.
