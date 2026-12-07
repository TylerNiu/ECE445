"""Keep the selected hand across frames using its palm position and scale."""
import math


PALM = (0, 5, 9, 13, 17)


def visible(point):
    return 0 <= point[0] <= 1 and 0 <= point[1] <= 1


def landmark_xy(point):
    return point.x, point.y


def palm_center(hand):
    points = [landmark_xy(hand[i]) for i in PALM if visible(landmark_xy(hand[i]))]
    if not points:
        return None
    return tuple(sum(p[axis] for p in points)/len(points) for axis in (0, 1))


def tracking_point(hand):
    for index, name in ((8, 'index_tip'), (7, 'index_joint')):
        point = landmark_xy(hand[index])
        if visible(point):
            return point, name
    return palm_center(hand), 'palm'


class HandLock:
    """Acquire the largest visible hand and keep it through brief detection gaps."""

    loss_seconds = .45

    def __init__(self):
        self.track = None

    def advance(self, delta, now):
        center, scale, label, velocity, _ = self.track
        self.track = tuple(p+d for p, d in zip(center, delta)), scale, label, velocity, now

    def select(self, hands, now, handedness=()):
        candidates = []
        for index, hand in enumerate(hands):
            center = palm_center(hand)
            if center is None:
                continue
            points = [landmark_xy(p) for p in hand if visible(landmark_xy(p))]
            xs, ys = zip(*points)
            area = (max(xs)-min(xs))*(max(ys)-min(ys))
            scale = max(.015, math.dist(landmark_xy(hand[5]), landmark_xy(hand[17])))
            label = handedness[index] if index < len(handedness) else None
            candidates.append((index, center, area, scale, label))

        previous = self.track
        velocity = (0., 0.)
        if previous and now-previous[4] <= self.loss_seconds:
            center, scale, label, old_velocity, stamp = previous
            dt = max(.001, now-stamp)
            predicted = tuple(p+v*min(dt, .25) for p, v in zip(center, old_velocity))
            nearby = [c for c in candidates
                      if (not label or not c[4] or c[4] == label)
                      and math.dist(c[1], predicted) <= max(.08, 1.3*max(scale, c[3]))+dt*.28]
            if not nearby:
                return None
            def match_score(candidate):
                _, position, _, candidate_scale, _ = candidate
                return (math.dist(position, predicted)/max(.05, scale)
                        + .55*abs(math.log(candidate_scale/scale)))
            chosen = min(nearby, key=match_score)
            velocity = tuple(.5*v+.5*max(-2., min(2., (q-p)/dt))
                             for p, q, v in zip(center, chosen[1], old_velocity))
        else:
            self.track = None
            previous = None
            if not candidates:
                return None
            chosen = max(candidates, key=lambda candidate: candidate[2])

        index, center, _, scale, label = chosen
        self.track = center, scale, label or (previous[2] if previous else None), velocity, now
        return index
