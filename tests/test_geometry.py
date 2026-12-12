import unittest

import numpy as np

from code_tools import cloud, image_editor, lift, robot


class GeometryTests(unittest.TestCase):
    def test_lift_and_project(self):
        rgb = np.zeros((24, 32, 3), np.uint8)
        depth = np.zeros((24, 32))
        depth[10, 20] = 2.
        depth[0, 0] = np.nan
        k = np.array([[20, 0, 10], [0, 10, 5], [0, 0, 1]])
        transform = np.eye(4)
        transform[:3, 3] = [1, 2, 3]
        view = rgb, depth, k, transform
        point = lift(view, (20, 10))
        np.testing.assert_allclose(point, [2, 3, 5])
        np.testing.assert_allclose(cloud(view), [point])
        for pixel in [(0, 0), (1, 1), (-1, 0)]:
            with self.assertRaises(ValueError):
                lift(view, pixel)
        image_editor.draw_point(point)
        self.assertEqual(image_editor.feedback(view).getpixel((20, 10)), (255, 255, 0))
        self.assertEqual(image_editor.feedback(view).getpixel((20, 10)), (0, 0, 0))

    def test_rotation_order_and_alignment(self):
        mat = robot.euler_to_rotation_matrix
        start, delta = [.8, .1, -.2], [.2, -.6, .1]
        np.testing.assert_allclose(mat(robot.rotate_by(start, delta)), mat(delta) @ mat(start))
        for b in [[-1, 0, 0], [1, 0, 0], [0, 1, 0]]:
            a = [1, 0, 0]
            np.testing.assert_allclose(mat(robot.measure_relative_rotation(a, b)) @ a, b, atol=1e-9)
        self.assertAlmostEqual(robot.measure_distance([0, 0, 0], [.03, .04, 0]), .05)
