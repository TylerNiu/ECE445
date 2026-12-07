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
from hand_target import HandLock, landmark_xy, palm_center, tracking_point, visible


def image_pixel(point):
    return [point[0]*640-.5, point[1]*480-.5]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--flip-vertical', action='store_true')
    parser.add_argument('--port', type=int, default=8765)
    parser.add_argument('--rotate', type=int, choices=(0, 180), default=180)
    parser.add_argument('--flip-horizontal', action='store_true',
                        help='Correct a left-to-right reflected camera feed before detection')
    models = parser.add_mutually_exclusive_group()
    models.add_argument('--hand-model', help='Enable index-tip detection using this HandLandmarker task')
    models.add_argument('--gesture-model', help='Enable index-tip and thumb gestures with this GestureRecognizer task')
    parser.add_argument('--brightness-gestures', action='store_true',
                        help='Use open palm and closed fist for lamp brightness instead of thumb distance gestures')
    args = parser.parse_args()
    if args.brightness_gestures and not args.gesture_model:
        parser.error('--brightness-gestures requires --gesture-model')
    detector = None
    flow = FingertipFlow()
    hand_lock = HandLock()
    if args.hand_model or args.gesture_model:
        import mediapipe as mp
        options = dict(base_options=mp.tasks.BaseOptions(model_asset_path=args.gesture_model or args.hand_model),
                       running_mode=mp.tasks.vision.RunningMode.VIDEO, num_hands=2,
                       min_hand_detection_confidence=.6, min_hand_presence_confidence=.6,
                       min_tracking_confidence=.6)
        if args.gesture_model:
            detector = mp.tasks.vision.GestureRecognizer.create_from_options(
                mp.tasks.vision.GestureRecognizerOptions(**options))
            detect = detector.recognize_for_video
        else:
            detector = mp.tasks.vision.HandLandmarker.create_from_options(
                mp.tasks.vision.HandLandmarkerOptions(**options))
            detect = detector.detect_for_video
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
                                   'distance_gestures': bool(args.gesture_model and not args.brightness_gestures),
                                   'thumb_distance_gestures': bool(args.gesture_model and not args.brightness_gestures),
                                   'brightness_gestures': args.brightness_gestures,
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
                result = detect(mp.Image(image_format=mp.ImageFormat.SRGB, data=rgb),
                                time.monotonic_ns()//1_000_000)
                hands = result.hand_landmarks
                handedness = [row[0].category_name if row else None for row in result.handedness]
                prior = hand_lock.track
                flow_pixel = None
                if not hands and prior is not None and flow.tip is not None:
                    old_tip = flow.tip.tolist()
                    flow_pixel = flow.track(gray, capture_at)
                    if flow_pixel is not None:
                        hand_lock.advance(((flow_pixel[0]-old_tip[0])/640,
                                           (flow_pixel[1]-old_tip[1])/480), capture_at)
                selected = hand_lock.select(hands, capture_at, handedness)
                if flow_pixel is None and prior is not None and capture_at-prior[4] > hand_lock.loss_seconds:
                    flow.reset()
                tip = {'state': 'no_hand'}
                if selected is not None:
                    hand = hands[selected]
                    categories = result.gestures if args.gesture_model else []
                    world = result.hand_world_landmarks
                    gesture = distance_gesture(world[selected] if selected < len(world) else [],
                                               categories[selected] if selected < len(categories) else (),
                                               brightness=args.brightness_gestures)
                    target, target_source = tracking_point(hand)
                    index = landmark_xy(hand[8])
                    joint = landmark_xy(hand[7])
                    index_pixel = image_pixel(index) if visible(index) else None
                    if target is not None:
                        pixel = image_pixel((palm_center(hand) or target) if gesture else target)
                        if index_pixel is not None and visible(joint) and gesture not in (
                                'thumb_up', 'thumb_down', 'closed_fist'):
                            flow.confirm(gray, index_pixel, image_pixel(joint), capture_at)
                        else:
                            flow.reset()
                        tip = {'state': 'found', 'pixel': pixel, 'source': 'landmark',
                               'index_pixel': index_pixel, 'tracking_pixel': image_pixel(target),
                               'tracking_source': target_source, 'gesture': gesture}
                    else:
                        flow.reset()
                elif flow_pixel is not None:
                    tip = {'state': 'found', 'pixel': flow_pixel, 'source': 'optical_flow'}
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
