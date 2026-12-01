"""Check plotted geometry and a hidden Tk render without connecting hardware."""
import math
import tkinter as tk
import unittest

from lamp_kinematics import Arm
from lamp_kinematics.arm_view import ArmView, project


class ArmViewTests(unittest.TestCase):
    def setUp(self):
        self.arm = Arm.load()

    def test_joint_centers_preserve_link_lengths(self):
        for angles in ((0, 0, 0, 0), (20, 30, -40, 10), (-15, -20, 35, 5)):
            points = self.arm.joint_points(angles)
            self.assertEqual(len(points), 5)
            self.assertEqual(points[1], (0, 0, 100))
            for i, length in enumerate(self.arm.lengths, 1):
                self.assertAlmostEqual(math.dist(points[i], points[i+1]), length)
            self.assertEqual(points[-1], self.arm.forward(angles)["position_mm"])

    def test_side_and_top_projection_axes(self):
        side = project((100, 50, 25), -90, 0)
        top = project((100, 50, 25), -90, 90)
        for a, b in zip(side, (100, 25)):
            self.assertAlmostEqual(a, b)
        for a, b in zip(top, (100, 50)):
            self.assertAlmostEqual(a, b)

    def test_hidden_canvas_renders_feedback_goal_and_fault(self):
        root = tk.Tk()
        root.withdraw()
        try:
            view = ArmView(root, self.arm)
            view.pack()
            view.set_raw(self.arm.home)
            view.set_goal((2967, 850, 2075, 1340))
            view.set_view(-90, 0)
            view.mark_fault("Test stale data")
            root.update_idletasks()
            self.assertGreater(len(view.canvas.find_all()), 20)
            self.assertEqual(view.raw, self.arm.home)
            view.set_goal()
            self.assertIsNone(view.goal_raw)
        finally:
            root.destroy()

    def test_static_grid_is_reused_and_workspace_dots_are_optional_and_bounded(self):
        root = tk.Tk(); root.withdraw()
        try:
            view = ArmView(root, self.arm)
            view.pack()
            view.set_safety(None, [(i, i, 20) for i in range(450)])
            view.set_raw(self.arm.home)
            root.update_idletasks()
            grid = view.canvas.find_withtag('background')
            self.assertEqual(len(grid), 18)
            changed = list(self.arm.home); changed[1] += 1
            view.set_raw(changed)
            root.update_idletasks()
            self.assertEqual(grid, view.canvas.find_withtag('background'))
            items = view.canvas.find_all()
            view.draw(); root.update_idletasks()
            self.assertEqual(items, view.canvas.find_all())
            view.show_workspace.set(True)
            view.draw(); root.update_idletasks()
            self.assertEqual(len(view.canvas.find_withtag('background')), 18+150)
        finally:
            root.destroy()
