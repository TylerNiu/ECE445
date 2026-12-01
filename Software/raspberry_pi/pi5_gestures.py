#!/usr/bin/env python3
"""Raspberry Pi 5: MediaPipe gesture recognition -> GPIO UART -> ESP32-S3.

Requires a downloaded gesture_recognizer.task model.
Commands are only transmitted while armed via keyboard 'a' (or manual ARM).
Supported cameras: USB webcam via OpenCV, or CSI via Picamera2.
"""

import argparse
from collections import deque
import pathlib
import sys
import threading
import time

import serial

# Hand-based mapping lets the seven built-in MediaPipe gestures address four motors.
# These are MOTOR IDs, not physical joint assignments. Verify each with --manual.
GESTURE_TO_COMMAND = {
    "Open_Palm": "HOME",
    "Closed_Fist": "HOLD",
}
HAND_COMMANDS = {
    "Left":  {"Thumb_Up": "M1+", "Thumb_Down": "M1-",
              "Victory": "M2+", "Pointing_Up": "M2-"},
    "Right": {"Thumb_Up": "M3+", "Thumb_Down": "M3-",
              "Victory": "M4+", "Pointing_Up": "M4-"},
}

def gesture_command(label, hand, swap_hands=False):
    if label in GESTURE_TO_COMMAND:
        return GESTURE_TO_COMMAND[label]
    if swap_hands:
        hand = {"Left": "Right", "Right": "Left"}.get(hand, hand)
    return HAND_COMMANDS.get(hand, {}).get(label)



class Link:
    def __init__(self, port):
        self.serial = serial.Serial(port, baudrate=115200, timeout=0.05, write_timeout=1)
        self.lock = threading.Lock()
        self.stop_event = threading.Event()
        self.worker = threading.Thread(target=self._heartbeat, daemon=True)
        self.worker.start()

    def send(self, cmd):
        with self.lock:
            self.serial.write((cmd.upper() + "\n").encode("ascii"))
        print("Pi -> ESP32:", cmd)

    def messages(self):
        lines = []
        while self.serial.in_waiting:
            line = self.serial.readline().decode("ascii", errors="replace").strip()
            if line:
                print("ESP32 -> Pi:", line)
                lines.append(line)
        return lines

    def wait_for_arm(self, timeout=2.0):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            for line in self.messages():
                if line.startswith("OK ARM"):
                    return True
                if line.startswith("ERR ARM"):
                    return False
            time.sleep(0.04)
        return False

    def _heartbeat(self):
        while not self.stop_event.wait(0.3):
            try:
                with self.lock:
                    self.serial.write(b"PING\n")
            except serial.SerialException:
                self.stop_event.set()
                return

    def close(self):
        try:
            self.send("HOLD")
            self.send("DISARM")
        except serial.SerialException:
            pass
        self.stop_event.set()
        self.worker.join(timeout=1)
        self.serial.close()


class Camera:
    def __init__(self, source, device):
        self.source = source
        if source == "picam":
            try:
                from picamera2 import Picamera2
            except ImportError as exc:
                raise RuntimeError("Install python3-picamera2 with apt for the CSI camera") from exc
            self.cam = Picamera2()
            self.cam.configure(self.cam.create_preview_configuration(
                main={"size": (640, 480), "format": "RGB888"}
            ))
            self.cam.start()
        else:
            import cv2
            self.cam = cv2.VideoCapture(device)
            self.cam.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
            self.cam.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
            if not self.cam.isOpened():
                raise RuntimeError(f"Cannot open USB camera {device}")

    def read(self):
        if self.source == "picam":
            # Picamera2 RGB888 buffers are BGR-ordered as seen by OpenCV.
            return self.cam.capture_array()
        ok, frame = self.cam.read()
        return frame if ok else None

    def close(self):
        if self.source == "picam":
            self.cam.stop()
        else:
            self.cam.release()


def manual(link):
    print("Type STATUS, ARM, M1+, M1-, ... M4+, M4-, HOME, HOLD, DISARM or QUIT")
    while True:
        try:
            cmd = input("lamp> ").strip().upper()
        except (EOFError, KeyboardInterrupt):
            break
        if cmd in ("Q", "QUIT", "EXIT"):
            break
        if cmd:
            link.send(cmd)
            time.sleep(0.08)
            link.messages()


def vision(link, args):
    import cv2
    import numpy as np
    import mediapipe as mp

    model_path = pathlib.Path(args.model)
    if not model_path.is_file():
        raise FileNotFoundError(
            f"Gesture model not found: {model_path}. Download it following README.md"
        )

    options = mp.tasks.vision.GestureRecognizerOptions(
        base_options=mp.tasks.BaseOptions(model_asset_path=str(model_path.resolve())),
        running_mode=mp.tasks.vision.RunningMode.VIDEO,
        num_hands=1,
    )
    camera = Camera(args.camera, args.device)
    samples = deque(maxlen=5)
    last_command = None
    last_visible = time.monotonic()
    armed = False
    print("Press A in video window to ARM; X to HOLD; Q to quit.")
    print("Left hand: thumb=servo1; victory/index=servo2")
    print("Right hand: thumb=servo3; victory/index=servo4")
    print("Open palm=HOME; fist=HOLD. Use --swap-hands if labels are reversed.")
    try:
        with mp.tasks.vision.GestureRecognizer.create_from_options(options) as recognizer:
            while True:
                frame_bgr = camera.read()
                if frame_bgr is None:
                    raise RuntimeError("Camera stopped returning frames")
                frame_bgr = cv2.flip(frame_bgr, 1)
                frame_rgb = np.ascontiguousarray(cv2.cvtColor(frame_bgr, cv2.COLOR_BGR2RGB))
                mp_image = mp.Image(image_format=mp.ImageFormat.SRGB, data=frame_rgb)
                result = recognizer.recognize_for_video(
                    mp_image, int(time.monotonic() * 1000)
                )
                label = "None"
                hand = "Unknown"
                if result.handedness and result.handedness[0]:
                    hand = result.handedness[0][0].category_name
                if result.gestures and result.gestures[0]:
                    match = result.gestures[0][0]
                    if match.score >= 0.70:
                        label = match.category_name

                command = gesture_command(label, hand, args.swap_hands)
                if command is not None:
                    last_visible = time.monotonic()
                samples.append(command)

                # Require 5 matching frames before each distinct movement.
                stable = len(samples) == 5 and len(set(samples)) == 1
                if armed and stable and command is not None:
                    if command != last_command:
                        link.send(command)
                        last_command = command
                elif armed and stable and command is None:
                    last_command = None
                if armed and time.monotonic() - last_visible > 0.8:
                    if last_command != "HOLD":
                        link.send("HOLD")
                        last_command = "HOLD"

                status = "ARMED" if armed else "DISARMED"
                cv2.putText(frame_bgr, f"{status}  {hand}  gesture={label}", (12, 30),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 255), 2)
                cv2.putText(frame_bgr, "A=arm  X=hold  Q=quit", (12, 60),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.65, (0, 255, 0), 2)
                cv2.imshow("Lamp gesture control", frame_bgr)
                link.messages()
                key = cv2.waitKey(1) & 0xff
                if key == ord('q'):
                    break
                if key == ord('a'):
                    link.send("ARM")
                    armed = link.wait_for_arm()
                    print("ARM accepted" if armed else "ARM FAILED: all four motors must respond")
                    last_command = None
                    samples.clear()
                if key == ord('x'):
                    link.send("HOLD")
                    last_command = "HOLD"
    finally:
        camera.close()
        cv2.destroyAllWindows()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", required=True,
                        help="Raspberry Pi 5 UART0 pins 8/10: /dev/ttyAMA0 (with uart0-pi5 overlay)")
    parser.add_argument("--manual", action="store_true", help="test without camera")
    parser.add_argument("--camera", choices=["usb", "picam"], default="usb")
    parser.add_argument("--device", type=int, default=0, help="USB webcam index")
    parser.add_argument("--model", default="gesture_recognizer.task")
    parser.add_argument("--swap-hands", action="store_true", help="reverse MediaPipe Left/Right mappings")
    args = parser.parse_args()

    link = Link(args.port)
    try:
        # GPIO UART does not reset the ESP32 upon opening.
        time.sleep(1.5)
        link.messages()
        if args.manual:
            manual(link)
        else:
            vision(link, args)
    finally:
        link.close()


if __name__ == "__main__":
    try:
        main()
    except (RuntimeError, FileNotFoundError, serial.SerialException) as exc:
        print(f"ERROR: {exc}", file=sys.stderr)
        sys.exit(1)
