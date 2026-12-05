#!/usr/bin/env python3
import numpy as np
import os
import rosunit
import unittest
from unittest.mock import patch

# from gradescope_utils.autograder_utils.decorators import weight

from hw5_pkg.pure_pursuit import pure_pursuit


class TestPurePursuit(unittest.TestCase):


    def setUp(self):
        pass

    #@weight(5)
    def test_curve_radius_straight_path(self):
        path = np.array([[1.0, 0.0], [2.0, 0.0]])

        pp = pure_pursuit(path)

        self.assertEqual(
            pp.compute_radius(),
            np.inf,
            msg="get_lookahead should return np.inf when the lookahead is directly in front.",
        )

    #@weight(5)
    def test_curve_radius_zig_zag(self):
        path = np.array([[0.1, 0.7], [2.0, 1.0], [5.0, -4.0], [10.0, -2.0]])
        pp = pure_pursuit(path)
        # Tolerance: equivalent formulas (e.g. norm**2 / (2*y)) differ in the last float bit.
        self.assertAlmostEqual(
            pp.compute_radius(), 0.35714285714285715, places=9, msg="Incorrect radius"
        )

    #@weight(10)
    def test_curve_radius_negative(self):
        path = np.array(
            [
                [0.1, -0.7],
                [2.0, -1.0],
            ]
        )
        pp = pure_pursuit(path)
        # Tolerance: equivalent formulas (e.g. norm**2 / (2*y)) differ in the last float bit.
        self.assertAlmostEqual(
            pp.compute_radius(), -0.35714285714285715, places=9, msg="Incorrect radius"
        )

    #@weight(5)
    def test_control_straight_and_curved_forward(self):
        # Supply radii to isolate Q1.2 from Q1.1 and exercise the finite branch.
        pp = pure_pursuit(np.array([[1., 0.], [2., 0.]]))
        for radius, expected in [(0.5, 1.0), (np.inf, 0.0)]:
            with self.subTest(radius=radius), patch.object(pp, 'compute_radius', return_value=radius):
                np.testing.assert_allclose(pp.get_control(), [0.5, expected])

    def test_control_signed_radius_and_speed(self):
        pp = pure_pursuit(np.array([[1., 0.], [2., 0.]]))
        for speed, radius, expected in [(0.5, -0.25, -2.), (0.2, 0.5, 0.4),
                                        (0.1, -0.5, -0.2)]:
            with self.subTest(speed=speed, radius=radius):
                pp.linear_vel = speed
                with patch.object(pp, 'compute_radius', return_value=radius):
                    np.testing.assert_allclose(pp.get_control(), [speed, expected])


if __name__ == "__main__":
    np.random.seed(111)
    rosunit.unitrun("hw5_pkg", "pure_pursuit_tests", TestPurePursuit)
