"""Local camera-only MediaPipe inspector. No serial connection or motor commands."""
import argparse
from pathlib import Path
import time

import cv2
import mediapipe as mp
import numpy as np


NAMES = ["wrist", "thumb CMC", "thumb MCP", "thumb IP", "thumb tip",
         "index MCP", "index PIP", "index DIP", "index tip",
         "middle MCP", "middle PIP", "middle DIP", "middle tip",
         "ring MCP", "ring PIP", "ring DIP", "ring tip",
         "pinky MCP", "pinky PIP", "pinky DIP", "pinky tip"]
EDGES = [(0, 1), (1, 2), (2, 3), (3, 4), (0, 5), (5, 6), (6, 7),
         (7, 8), (5, 9), (9, 10), (10, 11), (11, 12), (9, 13),
         (13, 14), (14, 15), (15, 16), (13, 17), (0, 17),
         (17, 18), (18, 19), (19, 20)]
TITLE = "Lamp vision inspector - camera only"


def text(image, value, x, y, color=(220, 225, 235), scale=0.43):
    cv2.putText(image, value, (x, y), cv2.FONT_HERSHEY_SIMPLEX,
                scale, color, 1, cv2.LINE_AA)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--device", type=int, default=0)
    parser.add_argument("--model", type=Path,
                        default=Path(__file__).with_name("gesture_recognizer.task"))
    args = parser.parse_args()
    if not args.model.is_file():
        raise RuntimeError(f"Missing model: {args.model}")
    options = mp.tasks.vision.GestureRecognizerOptions(
        base_options=mp.tasks.BaseOptions(model_asset_path=str(args.model.resolve())),
        running_mode=mp.tasks.vision.RunningMode.VIDEO,
        num_hands=1,
        canned_gesture_classifier_options=mp.tasks.components.processors.ClassifierOptions(
            max_results=-1, score_threshold=0.0),
    )
    camera = cv2.VideoCapture(args.device)
    try:
        if not camera.isOpened():
            raise RuntimeError(f"Cannot open camera {args.device}. Check camera permissions.")
        camera.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
        camera.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
        cv2.namedWindow(TITLE, cv2.WINDOW_NORMAL)
        cv2.resizeWindow(TITLE, 1400, 860)
        last_timestamp = -1
        started = time.monotonic()
        frames = 0
        first_hand = True
        with mp.tasks.vision.GestureRecognizer.create_from_options(options) as recognizer:
            while True:
                ok, frame = camera.read()
                if not ok:
                    raise RuntimeError("Camera stopped returning frames")
                frame = cv2.flip(frame, 1)
                height, width = frame.shape[:2]
                timestamp = max(last_timestamp + 1, int(time.monotonic() * 1000))
                last_timestamp = timestamp
                image = mp.Image(image_format=mp.ImageFormat.SRGB,
                                 data=cv2.cvtColor(frame, cv2.COLOR_BGR2RGB))
                before = time.monotonic()
                result = recognizer.recognize_for_video(image, timestamp)
                latency = (time.monotonic() - before) * 1000
                frames += 1
                fps = frames / max(time.monotonic() - started, 0.001)
                if frames == 1:
                    print(f"READY camera={args.device} frame={width}x{height} inference_ms={latency:.1f}", flush=True)
                canvas = np.full((860, 1400, 3), (25, 22, 20), dtype=np.uint8)
                text(canvas, "CAMERA ONLY | Q / Esc: quit | mirrored input | 1 hand maximum",
                     15, 25, (80, 230, 120), 0.6)
                text(canvas, f"{width}x{height} | {fps:.1f} FPS average | inference {latency:.1f} ms",
                     15, 52, scale=0.55)
                if result.hand_landmarks:
                    if first_hand:
                        print("HAND DETECTED: landmarks, world landmarks, handedness and gestures available", flush=True)
                        first_hand = False
                    points = result.hand_landmarks[0]
                    worlds = result.hand_world_landmarks[0]
                    pixels = [(round(p.x * width), round(p.y * height)) for p in points]
                    for a, b in EDGES:
                        cv2.line(frame, pixels[a], pixels[b], (70, 220, 70), 2)
                    for i, point in enumerate(pixels):
                        cv2.circle(frame, point, 4, (0, 180, 255), -1)
                        text(frame, str(i), point[0] + 6, point[1] - 5, (255, 255, 255))
                    text(canvas, "ID / joint       image X      Y      Z       world X      Y      Z (m)",
                         670, 85, (80, 230, 120))
                    for i, (p, w) in enumerate(zip(points, worlds)):
                        row = (f"{i:02} {NAMES[i]:11}  {p.x:+.3f}  {p.y:+.3f}  {p.z:+.3f}"
                               f"     {w.x:+.3f}  {w.y:+.3f}  {w.z:+.3f}")
                        text(canvas, row, 670, 115 + 25 * i)
                    text(canvas, "Handedness: " + ", ".join(
                        f"{c.category_name} {c.score:.3f}" for c in result.handedness[0]),
                         15, 585, scale=0.55)
                    text(canvas, "Gesture categories and scores (not landmark accuracy):", 15, 615)
                    for i, category in enumerate(result.gestures[0]):
                        text(canvas, f"{category.category_name}: {category.score:.4f}",
                             15 + (i // 4) * 300, 643 + (i % 4) * 23)
                else:
                    text(canvas, "No hand detected - show your hand to the camera", 670, 120,
                         (0, 190, 255), 0.65)
                canvas[80:560, 15:655] = cv2.resize(frame, (640, 480))
                text(canvas, "Image: X right, Y down; X/Y normalized to image; Z relative to wrist.", 15, 770)
                text(canvas, "World: estimated meters, origin near hand center; not camera-to-hand position.", 15, 795)
                text(canvas, "Values are live estimates. No recordings are saved. No motors are connected by this app.", 15, 820)
                cv2.imshow(TITLE, canvas)
                key = cv2.waitKey(1) & 0xff
                if key in (ord("q"), ord("Q"), 27) or cv2.getWindowProperty(TITLE, cv2.WND_PROP_VISIBLE) < 1:
                    break
    finally:
        camera.release()
        cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
