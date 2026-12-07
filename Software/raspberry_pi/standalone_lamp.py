"""Send fresh Pi camera bearings and gestures to the standalone ESP32 lamp."""
import argparse
from binascii import crc_hqx
from collections import deque
import json
import math
from pathlib import Path
import signal
import threading
import time
from urllib.request import urlopen

import serial


def packet(message):
    data = message.encode('ascii')
    return data + f'*{crc_hqx(data, 0xffff):04X}\n'.encode('ascii')


def camera_ray(fit, pixel):
    width, height = fit['image_size']
    u, v = map(float, pixel)
    if not (-.5 <= u <= width-.5 and -.5 <= v <= height-.5):
        raise ValueError('Invalid fingertip pixel')
    components = [a*u+b*v+c for a, b, c in fit['pixel_to_head_ray']]
    length = math.hypot(*components)
    if not math.isfinite(length) or length < 1e-9 or components[0] <= 0:
        raise ValueError('Invalid calibrated camera ray')
    return [value/length for value in components]


def frame_pose(samples, capture_at):
    """Use timestamped, read-only ESP32 encoder feedback at image time."""
    if not samples:
        return None
    stamp, nearest = min(samples, key=lambda sample: abs(sample[0]-capture_at))
    if abs(stamp-capture_at) > .2:
        return None
    for (left_time, left), (right_time, right) in zip(samples, list(samples)[1:]):
        if left_time <= capture_at <= right_time and 0 < right_time-left_time <= .2:
            scale = (capture_at-left_time)/(right_time-left_time)
            return [round(a+scale*(b-a)) for a, b in zip(left, right)]
    return nearest


def frame_controls(fit, tip, sampled, *, observe=False):
    neutral_ray, neutral_pose = (0., 0., 0.), (0, 0, 0, 0)
    if tip.get('state') != 'found':
        return 0, neutral_ray, neutral_pose
    upstream = tip.get('gesture') if tip.get('source') == 'landmark' else None
    gesture = {'victory': 2, 'open_palm': 3, 'closed_fist': 4}.get(upstream, 0)
    if gesture == 2 or (sampled is None and not observe):
        return gesture, neutral_ray, neutral_pose
    # New streams provide an independent tracking point even during brightness gestures.
    pixel = tip.get('tracking_pixel', tip.get('index_pixel') if gesture else tip.get('pixel'))
    try:
        ray = camera_ray(fit, pixel)
    except (TypeError, ValueError):
        return gesture, neutral_ray, neutral_pose
    return gesture or 1, ray, sampled if sampled is not None else neutral_pose


class Link:
    def __init__(self, port):
        self.serial = serial.Serial(port, 115200, timeout=0, write_timeout=.2, exclusive=True)
        self.buffer = bytearray()
        self.poses = deque(maxlen=12)
        self.ready = self.armed = False
        self.home_set = False
        self.home_recovered = False
        self.home_wait = False
        self.last_goal_log = -math.inf

    def send(self, data):
        self.serial.write(packet(data))

    def read(self):
        self.buffer.extend(self.serial.read(4096))
        while b'\n' in self.buffer:
            raw, _, self.buffer = self.buffer.partition(b'\n')
            fields = raw.decode('ascii', 'replace').split()
            if len(fields) < 2 or fields[0] != 'LAMP2':
                continue
            event = fields[1]
            if event == 'POSE' and len(fields) == 8:
                try:
                    encoders = tuple(map(int, fields[2:6]))
                except ValueError:
                    continue
                if all(0 <= value < 4096 for value in encoders):
                    self.poses.append((time.monotonic(), encoders))
                continue
            if event in ('FAULT', 'ARM_REFUSED', 'HOME_REFUSED', 'TIMEOUT', 'HOLD_UNCONFIRMED'):
                raise RuntimeError('ESP32 ' + ' '.join(fields[1:]))
            self.ready |= event == 'READY'
            self.armed |= event == 'ARMED'
            self.home_set |= event == 'HOME_SET' and len(fields) == 6
            self.home_recovered |= event == 'HOME_RECOVERED'
            if event == 'HOME_WAIT':
                self.home_wait = True
                continue
            if event == 'GOAL':
                now = time.monotonic()
                if now-self.last_goal_log < 1.:
                    continue
                self.last_goal_log = now
            print(' '.join(fields), flush=True)
        if len(self.buffer) > 512:
            self.buffer.clear()

    def handshake(self, stop):
        deadline = time.monotonic()+5.
        while not self.ready and not stop.is_set() and time.monotonic() < deadline:
            self.send('HELLO')
            stop.wait(.25)
            self.read()
        if not self.ready:
            raise RuntimeError('No LAMP2 handshake. Check the port and flash standalone_lamp.')

    def capture_home(self, stop, *, realign=False, recover=False):
        print('Hold the arm still at straight-up HOME.', flush=True)
        deadline = time.monotonic()+8.
        command = 'RECOVER_HOME' if recover else 'REALIGN_HOME' if realign else 'SET_HOME'
        self.home_wait = True
        while not stop.is_set() and time.monotonic() < deadline:
            if self.home_wait:
                self.home_wait = False
                self.send(command)
            stop.wait(.15)
            self.read()
            if self.home_set or self.home_recovered:
                return
        if not stop.is_set():
            raise RuntimeError('HOME capture timed out waiting for steady servo feedback.')

    def close(self):
        try:
            self.send('STOP')
        finally:
            self.serial.close()


def latest_observation(url, fit):
    started = time.monotonic()
    with urlopen(url, timeout=.2) as response:
        status = json.load(response)
    now = time.monotonic()
    if not status.get('brightness_gestures'):
        raise RuntimeError('Camera stream must run with --brightness-gestures')
    if status['size'] != fit['image_size'] or str(status['rotation_deg']) != str(fit['camera']['X-Rotation-Deg']):
        raise RuntimeError('Camera resolution or orientation differs from calibration')
    age = status.get('frame_age_ms')
    if status['capture_state'] != 'ready' or age is None or not 0 <= age <= 220:
        return None
    return status['frame_id'], (started+now)/2-age/1000, status['index_fingertip']


def run(args, stop):
    fit = json.loads(args.calibration.read_text(encoding='utf-8'))
    if fit.get('kind') != 'head_ray_fit':
        raise ValueError('Use the fitted pixel-to-head-ray calibration')
    link = None if args.observe else Link(args.port)
    try:
        if link:
            link.handshake(stop)
            if args.realign_home or args.recover_home:
                link.capture_home(stop, realign=args.realign_home, recover=args.recover_home)
                return
            if args.set_home:
                link.capture_home(stop)
        last_frame, sequence, requested_arm = None, 0, False
        deadline = time.monotonic()+args.seconds if args.seconds else math.inf
        arm_deadline = time.monotonic()+8. if args.arm else math.inf
        while not stop.is_set() and time.monotonic() < deadline:
            if link:
                link.read()
                if args.arm and not link.armed and time.monotonic() >= arm_deadline:
                    raise RuntimeError('ESP32 did not arm. Check servo feedback and power.')
            try:
                observation = latest_observation(args.camera, fit)
            except (OSError, ValueError):
                stop.wait(.04)
                continue
            if observation is None or observation[0] == last_frame:
                stop.wait(.025)
                continue
            last_frame, captured_at, tip = observation
            sampled = frame_pose(link.poses, captured_at) if link else None
            gesture, ray, encoders = frame_controls(fit, tip, sampled, observe=args.observe)
            sequence += 1
            if not link:
                print(f'frame {last_frame} gesture {gesture} ray {ray}', flush=True)
                continue
            link.send(f'F {sequence} {gesture} ' +
                      ' '.join(f'{v:.7f}' for v in ray) + ' ' + ' '.join(map(str, encoders)))
            if args.arm and link.poses and not requested_arm:
                link.send('ARM')
                requested_arm = True
    finally:
        if link:
            link.close()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--port', help='Pi GPIO UART device (this lamp uses /dev/ttyAMA4)')
    parser.add_argument('--camera', default='http://127.0.0.1:8765/status')
    parser.add_argument('--calibration', required=True, type=Path)
    parser.add_argument('--observe', action='store_true', help='Inspect camera data without opening a serial port')
    parser.add_argument('--arm', action='store_true', help='Explicitly permit motor motion after the ESP32 checks')
    parser.add_argument('--set-home', action='store_true', help='Use the stationary straight-up pose as session HOME')
    service = parser.add_mutually_exclusive_group()
    service.add_argument('--realign-home', action='store_true', help='Recenter supported free servos at physical HOME and write their stored limits')
    service.add_argument('--recover-home', action='store_true', help='Restore servo registers from an interrupted realignment')
    parser.add_argument('--seconds', type=float, default=0., help='Stop after a finite time')
    args = parser.parse_args()
    if (args.realign_home or args.recover_home) and (not args.port or args.arm or args.set_home):
        parser.error('HOME service requires --port and cannot be combined with --arm or --set-home.')
    if args.observe == bool(args.port) or args.observe and (args.arm or args.set_home) or not math.isfinite(args.seconds) or args.seconds < 0:
        parser.error('Choose --port or --observe. Use --arm and --set-home only with --port. Duration must be nonnegative.')
    stop = threading.Event()
    for signum in (signal.SIGINT, signal.SIGTERM):
        signal.signal(signum, lambda *_: stop.set())
    try:
        run(args, stop)
    except (OSError, RuntimeError, ValueError) as exc:
        parser.exit(1, f'{exc}\n')


if __name__ == '__main__':
    main()
