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
    def test_open_palm_and_fist_are_ignored(self):
        for name, straight in (('Open_Palm', True), ('Closed_Fist', False)):
            self.assertIsNone(distance_gesture(hand((straight,)*4),
                                              [SimpleNamespace(category_name=name, score=.99)]))

    def test_thumb_requires_high_classifier_confidence(self):
        for name in ('Thumb_Up', 'Thumb_Down'):
            for score in (.7, .9):
                category = SimpleNamespace(category_name=name, score=score)
                self.assertEqual(distance_gesture(hand((False,)*4), [category]),
                                 name.lower() if score > .85 else None)

    def test_standalone_gestures_send_brightness_class_and_ignore_thumbs(self):
        for name, expected in (('Open_Palm', 'open_palm'), ('Closed_Fist', 'closed_fist'),
                               ('Thumb_Up', None), ('Thumb_Down', None)):
            category = SimpleNamespace(category_name=name, score=.96)
            self.assertEqual(distance_gesture([], [category], brightness=True), expected)

    def test_pointing_partial_pose_and_invalid_landmarks_are_neutral(self):
        self.assertIsNone(distance_gesture(hand((True, False, False, False))))
        self.assertIsNone(distance_gesture(hand((True, True, False, False))))
        self.assertIsNone(distance_gesture(hand((True,)*4)[:-1]))

    def test_brightness_has_a_landmark_fallback_without_treating_pointing_as_a_fist(self):
        self.assertEqual(distance_gesture(hand((True,)*4), brightness=True), 'open_palm')
        self.assertEqual(distance_gesture(hand((False,)*4), brightness=True), 'closed_fist')
        self.assertIsNone(distance_gesture(hand((True, False, False, False)), brightness=True))
        thumbs_up = SimpleNamespace(category_name='Thumb_Up', score=.98)
        self.assertIsNone(distance_gesture(hand((False,)*4), [thumbs_up], brightness=True))
        partly_obscured = hand((True,)*4)
        partly_obscured[20].y = .10
        self.assertEqual(distance_gesture(partly_obscured, brightness=True), 'open_palm')
        self.assertIsNone(distance_gesture(hand((True, True, True, False)), brightness=True))
        palm = SimpleNamespace(category_name='Open_Palm', score=.74)
        self.assertEqual(distance_gesture([], [palm], brightness=True), 'open_palm')

    def test_spread_index_and_middle_fingers_make_v_sign(self):
        points = hand((True, True, False, False))
        points[8].x -= .012
        points[12].x += .012
        self.assertEqual(distance_gesture(points), 'victory')
