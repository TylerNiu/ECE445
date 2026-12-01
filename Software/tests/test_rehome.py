"""HOME correction preserves angle ranges, is selective, and backs up config."""
from dataclasses import replace
import json
from pathlib import Path
import tempfile
import unittest

from lamp_kinematics import Arm
from lamp_kinematics.rehome import firmware_home_limits, propose_home, save_home, sync_home_limits


class RehomeTests(unittest.TestCase):
    def setUp(self):
        self.arm = Arm.load()

    def test_reference_shift_preserves_joint_angles_and_limits(self):
        delta = (12, -20, 30, -8)
        raw = tuple(h+d for h, d in zip(self.arm.home, delta))
        new, details = propose_home(self.arm, raw)
        self.assertEqual(new.raw_to_angles(raw), self.arm.home_angles)
        self.assertEqual(new.low, tuple(lo+d for lo, d in zip(self.arm.low, delta)))
        self.assertEqual(new.high, tuple(hi+d for hi, d in zip(self.arm.high, delta)))
        self.assertEqual(new.continuous_to_angles(new.low), self.arm.continuous_to_angles(self.arm.low))
        self.assertEqual(new.continuous_to_angles(new.high), self.arm.continuous_to_angles(self.arm.high))
        self.assertEqual(new.signs, self.arm.signs)
        self.assertFalse(details['limits_clipped_at_encoder_boundary'])

    def test_only_selected_joint_is_changed(self):
        raw = tuple(h+30 for h in self.arm.home)
        new, _ = propose_home(self.arm, raw, (False, True, False, False))
        self.assertEqual(new.home, (self.arm.home[0], raw[1], self.arm.home[2], self.arm.home[3]))
        self.assertEqual(new.low[0], self.arm.low[0])

    def test_reference_shift_preserves_range_across_encoder_zero_without_clipping(self):
        raw = list(self.arm.home)
        raw[1] = 0
        new, details = propose_home(self.arm, raw)
        self.assertEqual(new.home[1], 0)
        self.assertEqual(new.low[1], self.arm.low[1]-self.arm.home[1])
        self.assertEqual(new.high[1], self.arm.high[1]-self.arm.home[1])
        self.assertFalse(details['limits_clipped_at_encoder_boundary'])
        self.assertEqual(new.raw_to_angles(raw), self.arm.home_angles)

    def test_invalid_capture_or_empty_selection_is_rejected(self):
        for raw, selected in (((0, 1, 2, 4096), (True,)*4),
                              (self.arm.home, (False,)*4), ((1, 2), (True,)*4)):
            with self.assertRaises(ValueError):
                propose_home(self.arm, raw, selected)

    def test_save_is_persistent_and_original_config_is_backed_up(self):
        source = Path(__file__).resolve().parents[1]/'config'/'arm.json'
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder)/'arm.json'
            original = source.read_text(encoding='utf-8')
            path.write_text(original, encoding='utf-8')
            raw = tuple(h+10 for h in self.arm.home)
            new, details = save_home(self.arm, raw, path=path)
            self.assertEqual(Arm.load(path), new)
            self.assertEqual(Path(details['backup']).read_text(encoding='utf-8'), original)
            data = json.loads(path.read_text())
            self.assertEqual(data['joint_home_angles_deg'], list(self.arm.home_angles))
            self.assertEqual(data['last_rehome']['new_home_raw'], list(raw))
            self.assertFalse(data['hardware_verified'])

    def test_external_calibration_change_cannot_be_overwritten(self):
        source = Path(__file__).resolve().parents[1]/'config'/'arm.json'
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder)/'arm.json'
            data = json.loads(source.read_text())
            data['shoulder_height_mm'] += 1
            text = json.dumps(data)
            path.write_text(text)
            with self.assertRaisesRegex(ValueError, 'changed externally'):
                save_home(self.arm, self.arm.home, path=path)
            self.assertEqual(path.read_text(), text)

    def test_firmware_range_uses_selected_home_and_rejects_wrap(self):
        arm = replace(self.arm, home=(2048, *self.arm.home[1:]),
                      low=(1024, *self.arm.low[1:]), high=(3072, *self.arm.high[1:]))
        raw = (2058, *arm.home[1:])
        selected = (True, False, False, False)
        candidate, _ = propose_home(arm, raw, selected)
        self.assertEqual(firmware_home_limits(candidate, selected), {1: (1034, 3082)})
        candidate, _ = propose_home(arm, (127, *raw[1:]), selected)
        with self.assertRaisesRegex(ValueError, 'across encoder zero'):
            firmware_home_limits(candidate, selected)

    def test_firmware_limits_are_written_and_rolled_back_if_home_save_fails(self):
        class Bus:
            def __init__(self):
                self.values = {9: bytes((0, 0, 255, 15)), 33: b'\x00',
                               40: b'\x00', 55: b'\x01'}
            def read(self, ident, register, count):
                return self.values[register]
            def write(self, ident, register, data):
                if register == 9:
                    assert self.values[55] == b'\x00'
                self.values[register] = bytes(data)

        bus = Bus()
        original = dict(bus.values)
        with tempfile.TemporaryDirectory() as folder:
            pending = Path(folder)/'pending.json'
            with self.assertRaisesRegex(OSError, 'save failed'):
                with sync_home_limits(bus, {1: (1024, 3072)}, pending):
                    self.assertEqual(bus.values[9], bytes((0, 4, 0, 12)))
                    self.assertEqual(bus.values[55], b'\x01')
                    self.assertTrue(pending.exists())
                    raise OSError('save failed')
            self.assertEqual(bus.values, original)
            self.assertFalse(pending.exists())


if __name__ == '__main__':
    unittest.main()
