"""Track the last confirmed index finger while hand landmarks are unavailable."""
import cv2
import numpy as np


class FingertipFlow:
    def __init__(self):
        self.reset()

    def reset(self):
        self.previous = None
        self.points = None
        self.tip = None
        self.previous_at = None

    def confirm(self, gray, tip, joint, captured_at):
        self.tip = np.asarray(tip, dtype=np.float32)
        vector = np.asarray(joint, dtype=np.float32)-self.tip
        if not np.isfinite(vector).all() or np.linalg.norm(vector) < 6:
            self.reset()
            return
        # Seed below the tip, on the finger rather than outside its outline.
        self.points = (self.tip + np.array([[.2], [.45], [.7]], np.float32)*vector).reshape(-1, 1, 2)
        self.previous = gray
        self.previous_at = captured_at

    def track(self, gray, captured_at):
        if self.previous is None or not 0 < captured_at-self.previous_at <= .25:
            self.reset()
            return None
        next_points, forward, error = cv2.calcOpticalFlowPyrLK(
            self.previous, gray, self.points, None, winSize=(15, 15), maxLevel=2)
        if next_points is None or not np.isfinite(next_points).all():
            self.reset()
            return None
        back, backward, _ = cv2.calcOpticalFlowPyrLK(
            gray, self.previous, next_points, None, winSize=(15, 15), maxLevel=2)
        if back is None:
            self.reset()
            return None
        delta = (next_points-self.points).reshape(-1, 2)
        good = ((forward.ravel() == 1) & (backward.ravel() == 1) & (error.ravel() <= 18)
                & (np.linalg.norm((back-self.points).reshape(-1, 2), axis=1) <= 1.5)
                & (np.linalg.norm(delta, axis=1) <= 50))
        if good.sum() >= 2:
            shift = np.median(delta[good], axis=0)
            good &= np.linalg.norm(delta-shift, axis=1) <= 3
        if good.sum() < 2:
            self.reset()
            return None
        tip = self.tip + np.median(delta[good], axis=0)
        height, width = gray.shape
        if not (0 <= tip[0] < width-1 and 0 <= tip[1] < height-1):
            self.reset()
            return None
        self.tip, self.points = tip, next_points[good]
        self.previous, self.previous_at = gray, captured_at
        return tip.tolist()
