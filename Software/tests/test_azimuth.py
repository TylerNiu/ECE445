import unittest

from lamp_kinematics.azimuth import camera_side_to_beam, beam_to_camera_side
from lamp_kinematics.model import Arm, wrapped
from lamp_kinematics.joint_limits import propose_limits
from lamp_kinematics.planning import plan_table_auto
from lamp_kinematics.safety import SafetyModel


class AzimuthConventionTests(unittest.TestCase):
    def test_camera_side_and_light_travel_are_opposite_vectors(self):
        for side, beam in ((0, -180), (90, -90), (180, 0), (-90, 90)):
            self.assertEqual(camera_side_to_beam(side), beam)
            self.assertEqual(wrapped(beam_to_camera_side(beam)-side), 0)

    def test_reported_negative_x_target_places_camera_on_requested_positive_x_side(self):
        arm = propose_limits(Arm.load(), [-90, -83.408203125, -83.671875, -92.021484375],
                             [90, 90, 87.890625, 93.603515625])
        point = (-199.78, 3.62)
        plan = plan_table_auto(arm, SafetyModel(arm), arm.home, point, 45,
                               camera_side_to_beam(0), independent=True)
        camera = plan['camera_position_mm']
        self.assertGreater(camera[0], point[0])
        self.assertLess(point[0]-camera[0], 0)  # Light travels toward -X.
        self.assertLess(abs(beam_to_camera_side(plan['beam_azimuth_deg'])), 2)
        self.assertLess(plan['rounded_spot_error_mm'], 1)
