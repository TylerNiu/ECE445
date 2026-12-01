"""Loopback camera preview with optional index-tip detection. No servo access."""
import argparse
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import threading
import time

import cv2
from libcamera import controls
from picamera2 import Picamera2
from fingertip_flow import FingertipFlow
from distance_gesture import distance_gesture


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--flip-vertical', action='store_true')
    parser.add_argument('--port', type=int, default=8765)
    parser.add_argument('--rotate', type=int, choices=(0, 180), default=180)
    parser.add_argument('--flip-horizontal', action='store_true',
                        help='Correct a left-to-right reflected camera feed before detection')
    parser.add_argument('--hand-model', help='Enable index-tip detection using this HandLandmarker task')
    args = parser.parse_args()
    detector = None
    flow = FingertipFlow()
    if args.hand_model:
        import mediapipe as mp
        detector = mp.tasks.vision.HandLandmarker.create_from_options(
            mp.tasks.vision.HandLandmarkerOptions(
                base_options=mp.tasks.BaseOptions(model_asset_path=args.hand_model),
                running_mode=mp.tasks.vision.RunningMode.VIDEO, num_hands=2,
                min_hand_detection_confidence=.6, min_hand_presence_confidence=.6,
                min_tracking_confidence=.6))
    camera = Picamera2()
    camera.configure(camera.create_video_configuration(main={'size': (640, 480), 'format': 'RGB888'},
                     controls={'FrameRate': 10, 'AfMode': controls.AfModeEnum.Continuous}))
    state = {'jpeg': None, 'id': 0, 'last_client': time.monotonic(), 'sensor_timestamp_ns': None,
             'lens_position': None, 'capture_at': None, 'tip': {'state': 'disabled'}}
    lock = threading.Lock()

    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *args):
            pass

        def do_GET(self):
            with lock:
                state['last_client'] = time.monotonic()
                data = dict(state)
            if self.path.split('?', 1)[0] == '/frame.jpg':
                body = data['jpeg']
                if body is None:
                    self.send_error(503, 'Camera waking; retry shortly')
                    return
                if data['capture_at'] is None or time.monotonic()-data['capture_at'] > 2:
                    self.send_error(503, 'Pi camera capture stalled; restart camera capture and check the sensor ribbon cable')
                    return
                kind = 'image/jpeg'
            elif self.path.split('?', 1)[0] in ('/', '/status'):
                body = json.dumps({'camera': camera.camera_properties.get('Model'), 'size': [640, 480],
                                   'rotation_deg': args.rotate, 'mirrored': False, 'autofocus': 'continuous',
                                   'lens_position': data['lens_position'],
                                   'frame_id': data['id'], 'index_fingertip': data['tip'],
                                   'distance_gestures': detector is not None,
                                   'victory_gesture': detector is not None,
                                   'frame_age_ms': 1000*(time.monotonic()-data['capture_at']) if data['capture_at'] else None,
                                   'capture_state': 'idle' if data['jpeg'] is None else 'stale' if data['capture_at'] is None or time.monotonic()-data['capture_at'] > 2 else 'ready',
                                   'sensor_timestamp_ns': data['sensor_timestamp_ns']}).encode()
                kind = 'application/json'
            else:
                self.send_error(404)
                return
            self.send_response(200)
            for key, value in {'Content-Type': kind, 'Content-Length': len(body), 'Cache-Control': 'no-store',
                               'X-Frame-Id': data['id'], 'X-Rotation-Deg': args.rotate,
                               'X-Lens-Position': data['lens_position'], 'X-Autofocus': 'continuous',
                               'X-Sensor-Timestamp-Ns': data['sensor_timestamp_ns'],
                               'X-Index-Fingertip': json.dumps(data['tip']),
                               'X-Capture-Age-Ms': 1000*(time.monotonic()-data['capture_at']) if data['capture_at'] else -1}.items():
                self.send_header(key, str(value))
            self.end_headers()
            try:
                self.wfile.write(body)
            except (BrokenPipeError, ConnectionResetError):
                pass

    server = ThreadingHTTPServer(('127.0.0.1', args.port), Handler)
    threading.Thread(target=server.serve_forever, daemon=True).start()
    running = False
    try:
        while True:
            with lock:
                wanted = time.monotonic()-state['last_client'] < 10
            if not wanted:
                if running:
                    camera.stop()
                    flow.reset()
                    running = False
                    with lock:
                        state['jpeg'] = None
                time.sleep(.1)
                continue
            if not running:
                camera.start()
                running = True
            with camera.captured_request() as request:
                frame = request.make_array('main')
                metadata = request.get_metadata()
            capture_at = time.monotonic()
            sensor = metadata.get('SensorTimestamp')
            if sensor:
                age = (time.clock_gettime_ns(time.CLOCK_BOOTTIME)-sensor)/1e9
                if 0 <= age < 2:
                    capture_at -= age
            if args.rotate == 180:
                frame = cv2.rotate(frame, cv2.ROTATE_180)
            if args.flip_horizontal:
                frame = cv2.flip(frame, 1)
            if args.flip_vertical:
                frame = cv2.flip(frame, 0)
            tip = {'state': 'disabled'}
            if detector:
                rgb = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
                gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
                result = detector.detect_for_video(mp.Image(image_format=mp.ImageFormat.SRGB, data=rgb),
                                                   time.monotonic_ns()//1_000_000)
                hands = result.hand_landmarks
                tip = {'state': 'no_hand' if not hands else 'multiple_hands'}
                if len(hands) == 1:
                    gesture = distance_gesture(result.hand_world_landmarks[0]) if result.hand_world_landmarks else None
                    point = hands[0][8]
                    if gesture:
                        palm = [hands[0][i] for i in (0, 5, 9, 13, 17)]
                        x = sum(p.x for p in palm)/len(palm)
                        y = sum(p.y for p in palm)/len(palm)
                    else:
                        x, y = point.x, point.y
                    if 0 <= x <= 1 and 0 <= y <= 1:
                        pixel = [x*640-.5, y*480-.5]
                        joint = hands[0][7]
                        if gesture == 'fist' or not (0 <= point.x <= 1 and 0 <= point.y <= 1):
                            flow.reset()
                        else:
                            flow.confirm(gray, [point.x*640-.5, point.y*480-.5],
                                         [joint.x*640-.5, joint.y*480-.5], capture_at)
                        tip = {'state': 'found', 'pixel': pixel, 'source': 'landmark', 'gesture': gesture}
                    else:
                        flow.reset()
                        tip = {'state': 'no_hand'}
                elif not hands:
                    pixel = flow.track(gray, capture_at)
                    if pixel is not None:
                        tip = {'state': 'found', 'pixel': pixel, 'source': 'optical_flow'}
                else:
                    flow.reset()
            ok, jpeg = cv2.imencode('.jpg', frame, [cv2.IMWRITE_JPEG_QUALITY, 88])
            if ok:
                with lock:
                    state.update(jpeg=jpeg.tobytes(), id=state['id']+1,
                                 capture_at=capture_at, tip=tip,
                                 sensor_timestamp_ns=metadata.get('SensorTimestamp'),
                                 lens_position=metadata.get('LensPosition'))
    except KeyboardInterrupt:
        pass
    finally:
        server.shutdown()
        server.server_close()
        if running:
            camera.stop()
        camera.close()
        if detector:
            detector.close()


if __name__ == '__main__':
    main()
