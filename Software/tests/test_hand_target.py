from types import SimpleNamespace

from raspberry_pi.hand_target import HandLock, tracking_point


def hand(x, size):
    return [SimpleNamespace(x=x+size*((i % 5)-2)/4,
                            y=.5+size*((i // 5)-2)/4)
            for i in range(21)]


def test_largest_hand_acquires_and_stays_selected_after_size_reverses():
    lock = HandLock()
    assert lock.select([hand(.3, .25), hand(.7, .12)], 1, ['Left', 'Right']) == 0
    assert lock.select([hand(.63, .30), hand(.35, .14)], 1.1, ['Right', 'Left']) == 1
    assert lock.select([hand(.63, .30)], 1.2, ['Right']) is None
    assert lock.select([hand(.63, .30)], 1.7, ['Right']) == 0


def test_visible_index_joint_and_palm_replace_out_of_frame_tip():
    points = hand(.4, .2)
    assert tracking_point(points)[1] == 'index_tip'
    points[8].x = 1.2
    assert tracking_point(points)[1] == 'index_joint'
    points[7].x = 1.2
    point, source = tracking_point(points)
    assert point is not None and source == 'palm'
