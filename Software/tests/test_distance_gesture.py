import unittest
from types import SimpleNamespace

from raspberry_pi.distance_gesture import distance_gesture


def hand(extended):
    points = [SimpleNamespace(x=0., y=0., z=0.) for _ in range(21)]
    for i, base in enumerate((5, 9, 13, 17)):
        x = (i-1.5)*.02
        for joint, y in enumerate((.06, .09, .115, .135) if extended[i] else (.06, .09, .085, .064)):
            points[base+joint] = SimpleNamespace(x=x, y=y, z=0.)
    points[4].x = -.065
    points[4].y = .03
    return points


class DistanceGestureTests(unittest.TestCase):
    def test_open_palm_and_fist(self):
        self.assertEqual(distance_gesture(hand((True,)*4)), 'open_palm')
        self.assertEqual(distance_gesture(hand((False,)*4)), 'fist')

    def test_pointing_partial_pose_and_invalid_landmarks_are_neutral(self):
        self.assertIsNone(distance_gesture(hand((True, False, False, False))))
        self.assertIsNone(distance_gesture(hand((True, True, False, False))))
        self.assertIsNone(distance_gesture(hand((True,)*4)[:-1]))

    def test_spread_index_and_middle_fingers_make_v_sign(self):
        points = hand((True, True, False, False))
        points[8].x -= .012
        points[12].x += .012
        self.assertEqual(distance_gesture(points), 'victory')
