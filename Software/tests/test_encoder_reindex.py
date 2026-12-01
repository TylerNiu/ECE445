import json
from pathlib import Path
import tempfile
import unittest

from lamp_kinematics.encoder_center import decode_offset, encode_offset, shifted_model, shift_id2_zero
from lamp_kinematics.direct_motion import HealthMonitor
from lamp_kinematics.model import Arm


class Servo:
    def __init__(self, arm, polarity=1, torque=0, reject_final=False):
        self.arm, self.polarity, self.torque = arm, polarity, torque
        self.offset, self.initial_offset, self.lock = 85, 85, 1
        self.initial_raw = 3934
        self.goal = self.initial_raw
        self.writes = []
        self.reject_final = reject_final
    def feedback(self, ident):
        raw = (self.initial_raw+self.polarity*(self.offset-self.initial_offset)) % 4096 if ident == 2 else self.arm.home[ident-1]
        return dict(raw=raw, load=0, temperature=30, voltage=12.2)
    def read(self, ident, address, count):
        assert ident == 2
        if address == 33: return b'\x00'
        if address == 40: return bytes((self.torque,))
        if address == 31: return encode_offset(self.offset).to_bytes(2, 'little')
        if address == 55: return bytes((self.lock,))
        if address == 42: return self.goal.to_bytes(2, 'little')
        raise AssertionError(address)
    def write(self, ident, address, values):
        assert ident == 2
        self.writes.append((ident, address, tuple(values)))
        if address == 40:
            if values[0] == 128:
                current = self.feedback(2)['raw']
                self.offset += self.polarity*((2048-current+2048) % 4096-2048)
            else:
                assert values[0] == 0
                self.torque = 0
        elif address == 55: self.lock = values[0]
        elif address == 31:
            assert self.lock == 0
            value = decode_offset(int.from_bytes(bytes(values), 'little'))
            if self.reject_final and value != self.initial_offset:
                self.reject_final = False
                raise IOError('injected write failure')
            self.offset = value
        else: raise AssertionError(address)
    def position(self, ident, raw, speed=10):
        assert ident == 2 and self.torque == 0
        self.writes.append((ident, 'current_goal', raw)); self.goal = raw
        self.torque = 1  # Observed firmware behavior: goals implicitly enable holding.


class EncoderReindexTests(unittest.TestCase):
    def setUp(self): self.arm = Arm.load()
    def run_shift(self, servo):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory)/'arm.json'; path.write_text(Path('config/arm.json').read_text())
            result = shift_id2_zero(servo, self.arm, HealthMonitor(), 3938, path, pause=lambda t: None)
            self.assertEqual(Arm.load(path), result[0])
            self.assertFalse((path.parent/'encoder-center-pending.json').exists())
            return result
    def test_documented_offset_encoding_roundtrips_full_range(self):
        for value in (-4095, -2048, -2047, -73, 0, 85, 2047, 2048, 4095):
            self.assertEqual(decode_offset(encode_offset(value)), value)
    def test_requested_zero_preserves_angles_home_and_bounds_for_both_offset_polarities(self):
        for polarity in (-1, 1):
            with self.subTest(polarity=polarity):
                servo = Servo(self.arm, polarity)
                before = [self.arm.home[0], servo.initial_raw, *self.arm.home[2:]]
                new, record = self.run_shift(servo)
                self.assertEqual(new.home[1], (self.arm.home[1]+158) % 4096)
                self.assertEqual(new.low[1], self.arm.low[1]+158)
                self.assertEqual(new.high[1], self.arm.high[1]+158)
                after = list(before); after[1] = servo.feedback(2)['raw']
                self.assertEqual(after[1], 4092)
                self.assertEqual(self.arm.raw_to_angles(before, False), new.raw_to_angles(after, False))
                self.assertEqual(new.raw_to_angles(new.home), (0, 0, 0, 0))
                self.assertTrue(all(w[0] == 2 for w in servo.writes))
                self.assertFalse(any(w[1] == 40 and w[2] == (1,) for w in servo.writes))
                self.assertEqual(servo.lock, 1)
                self.assertEqual(servo.torque, 0)
    def test_holding_joint_is_refused_without_hardware_writes(self):
        servo = Servo(self.arm, torque=1)
        with self.assertRaisesRegex(ValueError, 'FREE'):
            self.run_shift(servo)
        self.assertEqual(servo.writes, [])
    def test_failed_final_offset_restores_original_mapping_and_removes_pending_journal(self):
        servo = Servo(self.arm, reject_final=True)
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory)/'arm.json'; original = Path('config/arm.json').read_text(); path.write_text(original)
            with self.assertRaisesRegex(ValueError, 'original offset and mapping restored'):
                shift_id2_zero(servo, self.arm, HealthMonitor(), 3938, path, pause=lambda t: None)
            self.assertEqual(servo.offset, 85)
            self.assertEqual(servo.feedback(2)['raw'], 3934)
            self.assertEqual(path.read_text(), original)
            self.assertFalse((path.parent/'encoder-center-pending.json').exists())
