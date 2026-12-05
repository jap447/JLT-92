#!/usr/bin/env python3
"""Regression tests for the provided pure-pursuit wrapper (not rubric credit)."""
import numpy as np
import rosunit
import unittest
from unittest.mock import patch
from hw5_pkg.pure_pursuit import pure_pursuit


class TestPurePursuitRuntime(unittest.TestCase):
    def test_short_paths_keep_the_actual_endpoint(self):
        target = [0.14, 0.02]
        for points in ([target], [target, target], [[0.13, 0.01], target]):
            controller = pure_pursuit(np.array(points))
            np.testing.assert_allclose(controller.path[-1], target)
            self.assertGreater(controller.get_control(stop_at_endpoint=False)[0], 0)

    def test_turn_for_targets_behind(self):
        for y, direction in [(0.0, 1), (0.1, 1), (-0.1, -1)]:
            pp = pure_pursuit(np.array([[-0.3, y], [-1., y]]))
            v, omega = pp.get_control()
            self.assertEqual(v, 0.)
            self.assertGreater(direction * omega, 0.)
            self.assertLessEqual(abs(omega), pp.turn_around_speed)

    def test_turn_hysteresis_survives_path_updates(self):
        for sign in (1, -1):
            pp = pure_pursuit(np.array([[1., 0.], [2., 0.]]), align_on_start=True)
            for degrees, turning in [(60, True), (19, False), (89, False),
                                     (91, True), (90, True), (80, True),
                                     (21, True), (19, False)]:
                angle = sign * np.deg2rad(degrees)
                direction = np.array([np.cos(angle), np.sin(angle)])
                pp.set_path(np.array([0.3 * direction, direction]))
                v, omega = pp.get_control()
                self.assertEqual(v == 0, turning)
                if turning:
                    self.assertAlmostEqual(omega, sign * min(abs(angle), pp.turn_around_speed))

    def test_alignment_direction_survives_bearing_wrap(self):
        # Stay outside the 0.5 m near-goal exemption so alignment engages.
        # Crossing +/-pi must preserve the initially selected turn direction.
        for sign in (1, -1):
            with self.subTest(initial_turn=sign):
                pp = pure_pursuit(np.array([[-0.6, sign * 0.001]]))
                velocity, omega = pp.get_control()
                self.assertEqual(velocity, 0.)
                self.assertGreater(sign * omega, 0.)
                pp.set_path(np.array([[-0.6, -sign * 0.001]]))
                velocity, omega = pp.get_control()
                self.assertEqual(velocity, 0.)
                self.assertGreater(sign * omega, 0.)

    def test_fallback_stays_after_closest_index(self):
        pp = pure_pursuit(np.array([[1., 0.], [2., 0.]]))
        pp.path = np.array([[3., 0.], [2., 0.], [1., 0.]])
        np.testing.assert_array_equal(pp.get_lookahead(1), [1., 0.])

    def test_endpoint_stop_precedes_infinite_radius(self):
        pp = pure_pursuit(np.array([[-0.5, 0.], [0.05, 0.]]))
        self.assertEqual(pp.get_control(), (0., 0.))

    def test_folded_window_endpoint_is_not_mission_arrival(self):
        pp = pure_pursuit(np.array([[0.05, 0.02], [0.3, 0.12], [0.04, 0.03]]))
        self.assertEqual(pp.get_control(), (0., 0.))
        self.assertGreater(pp.get_control(stop_at_endpoint=False)[0], 0.)

    def test_invalid_radius_is_rejected(self):
        pp = pure_pursuit(np.array([[1., 0.], [2., 0.]]))
        for radius in (np.nan, 0.):
            with patch.object(pp, 'compute_radius', return_value=radius):
                with self.assertRaises(ValueError):
                    pp.get_control()


if __name__ == "__main__":
    rosunit.unitrun("hw5_pkg", "pure_pursuit_runtime", TestPurePursuitRuntime)
