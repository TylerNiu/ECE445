"""Camera-only Pi hand/gesture check; emits JSON observations, never motor commands."""
import argparse
import json
from pathlib import Path
import time
import threading
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import cv2
import mediapipe as mp
import numpy as np
from picamera2 import Picamera2


def landmarks(values):
    return [{"x": p.x, "y": p.y, "z": p.z} for p in values]


def categories(values):
    return [{"label": c.category_name, "score": c.score} for c in values]


def start_preview(port):
    state = {"jpeg": None, "observation": {"event": "starting"}}
    lock = threading.Lock()

    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *args):
            pass

        def do_GET(self):
            path = self.path.split("?", 1)[0]
            with lock:
                jpeg = state["jpeg"]
                observation = state["observation"]
            if path == "/frame.jpg":
                if jpeg is None:
                    self.send_error(503, "Camera starting")
                    return
                data, kind = jpeg, "image/jpeg"
            elif path == "/status":
                data, kind = json.dumps(observation).encode(), "application/json"
            elif path == "/":
                kind = "text/html; charset=utf-8"
                data = b'''<!doctype html><title>Pi camera - hand detection</title>
<style>body{background:#161b22;color:#eee;font:18px sans-serif;margin:24px}
img{width:min(90vw,960px);border:1px solid #666}pre{font-size:14px;white-space:pre-wrap}</style>
<h2>Pi camera - live hand detection</h2><p>Camera only. No motor commands. Unmirrored view.</p>
<img id="view"><p id="label">Starting...</p><details><summary>All landmark data</summary><pre id="data"></pre></details>
<script>
const v=document.querySelector('#view');
function frame(){v.src='/frame.jpg?t='+Date.now()}
v.onload=()=>setTimeout(frame,100);v.onerror=()=>setTimeout(frame,500);frame();
async function status(){try{let d=await(await fetch('/status')).json();
document.querySelector('#data').textContent=JSON.stringify(d,null,2);
document.querySelector('#label').textContent=d.hands?.length?
d.hands.map(h=>h.handedness.map(c=>c.label).join('/')+' | '+h.gestures.map(c=>c.label+' '+c.score.toFixed(2)).join(', ')).join('; '):'No hand detected';
}catch(e){}setTimeout(status,500)}status();</script>'''
            else:
                self.send_error(404)
                return
            self.send_response(200)
            self.send_header("Content-Type", kind)
            self.send_header("Cache-Control", "no-store")
            self.send_header("Content-Length", str(len(data)))
            self.end_headers()
            try:
                self.wfile.write(data)
            except (BrokenPipeError, ConnectionResetError):
                pass

    server = ThreadingHTTPServer(("127.0.0.1", port), Handler)
    threading.Thread(target=server.serve_forever, daemon=True).start()
    return server, state, lock


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--model", type=Path,
                        default=Path(__file__).with_name("gesture_recognizer.task"))
    parser.add_argument("--duration", type=float, default=30,
                        help="Seconds to run; 0 runs until interrupted")
    parser.add_argument("--preview", action="store_true", help="Display on a local desktop")
    parser.add_argument("--rotate", type=int, choices=(0, 180), default=0,
                        help="Rotate input before detection; use 180 for an upside-down mounting")
    parser.add_argument("--http-port", type=int,
                        help="Serve a local-only browser preview; forward over SSH to view remotely")
    args = parser.parse_args()
    if args.duration < 0:
        parser.error("duration must be nonnegative")
    if not args.model.is_file():
        parser.error(f"Missing model: {args.model}")
    options = mp.tasks.vision.GestureRecognizerOptions(
        base_options=mp.tasks.BaseOptions(model_asset_path=str(args.model.resolve())),
        running_mode=mp.tasks.vision.RunningMode.VIDEO, num_hands=1)
    camera = Picamera2()
    # Picamera2 RGB888 arrays are BGR byte ordered for OpenCV.
    camera.configure(camera.create_video_configuration(
        main={"size": (640, 480), "format": "RGB888"},
        controls={"FrameRate": 30}))
    frames = detected = 0
    last_report = last_timestamp = -1
    start = time.monotonic()
    server = None
    try:
        if args.http_port:
            server, preview_state, preview_lock = start_preview(args.http_port)
        camera.start()
        with mp.tasks.vision.GestureRecognizer.create_from_options(options) as recognizer:
            print(json.dumps({"event": "ready", "camera": camera.camera_properties.get("Model"),
                              "size": [640, 480], "mirrored": False,
                              "rotation_deg": args.rotate}), flush=True)
            while args.duration == 0 or time.monotonic() - start < args.duration:
                capture_start = time.monotonic()
                with camera.captured_request() as request:
                    frame = request.make_array("main")
                    metadata = request.get_metadata()
                if args.rotate == 180:
                    frame = cv2.rotate(frame, cv2.ROTATE_180)
                timestamp = max(last_timestamp + 1, int(capture_start * 1000))
                last_timestamp = timestamp
                image = mp.Image(image_format=mp.ImageFormat.SRGB,
                                 data=np.ascontiguousarray(cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)))
                inference_start = time.monotonic()
                result = recognizer.recognize_for_video(image, timestamp)
                latency = (time.monotonic() - inference_start) * 1000
                frames += 1
                detected += bool(result.hand_landmarks)
                now = time.monotonic()
                if now - last_report >= 1 or server:
                    hands = []
                    for i, points in enumerate(result.hand_landmarks):
                        hands.append({"handedness": categories(result.handedness[i]),
                                      "gestures": categories(result.gestures[i]),
                                      "landmarks": landmarks(points),
                                      "world_landmarks": landmarks(result.hand_world_landmarks[i])})
                    observation = {"event": "observation", "elapsed_s": now - start,
                                      "sensor_timestamp_ns": metadata.get("SensorTimestamp"),
                                      "processing_timestamp_ms": timestamp,
                                      "inference_ms": round(latency, 2),
                                      "rotation_deg": args.rotate, "hands": hands}
                    if server:
                        with preview_lock:
                            preview_state["observation"] = observation
                    if now - last_report >= 1:
                        print(json.dumps(observation), flush=True)
                        last_report = now
                if args.preview or server:
                    h, w = frame.shape[:2]
                    for points in result.hand_landmarks:
                        for i, p in enumerate(points):
                            xy = (round(p.x * w), round(p.y * h))
                            cv2.circle(frame, xy, 4, (0, 220, 255), -1)
                            cv2.putText(frame, str(i), xy, cv2.FONT_HERSHEY_SIMPLEX,
                                        0.4, (255, 255, 255), 1)
                    if result.gestures and result.gestures[0]:
                        top = result.gestures[0][0]
                        cv2.putText(frame, f"{top.category_name} {top.score:.2f}", (15, 30),
                                    cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 0), 2)
                    if server:
                        ok, encoded = cv2.imencode(".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, 80])
                        if ok:
                            with preview_lock:
                                preview_state["jpeg"] = encoded.tobytes()
                if args.preview:
                    cv2.imshow("Pi vision check - Q to quit", frame)
                    if cv2.waitKey(1) & 0xff in (ord("q"), 27):
                        break
    except KeyboardInterrupt:
        pass
    finally:
        if server:
            server.shutdown()
            server.server_close()
        camera.stop()
        camera.close()
        if args.preview:
            cv2.destroyAllWindows()
        elapsed = time.monotonic() - start
        print(json.dumps({"event": "summary", "frames": frames,
                          "hand_frames": detected, "elapsed_s": round(elapsed, 2),
                          "fps": round(frames / max(elapsed, 0.001), 2)}), flush=True)


if __name__ == "__main__":
    main()
