#!/usr/bin/env python3
"""Q3.4 selection tests, runnable without ROS using unittest discovery."""
import threading
import unittest
from unittest.mock import Mock

import numpy as np

from hw5_pkg.mpc import ModelPredictiveController


class TestMPCControl(unittest.TestCase):
    def setUp(self):
        # Isolate Q3.4 from sampling, dynamics, and map setup (tested separately).
        self.controller = ModelPredictiveController.__new__(ModelPredictiveController)
        self.controller.K, self.controller.T = 3, 4
        self.controller.state_lock = threading.RLock()
        self.controller.sampled_controls = np.zeros((3, 3, 2))
        # Distinct time steps deliberately expose returning the wrong action.
        self.steering = np.array([
            [-0.3, -0.2, -0.1], [0.05, 0.1, 0.15], [0.2, 0.25, 0.3],
        ])
        self.controller.sampled_controls[:, :, 1] = self.steering
        self.pose = np.array([1., 2., 0.4])
        self.reference = np.array([3., 4., 0.7, 0.8])
        self.rollouts = np.arange(36, dtype=float).reshape(3, 4, 3)
        self.controller.get_rollout = Mock(return_value=self.rollouts)
        # Mock the two Q3.3 cost terms, not compute_rollout_cost, so students may
        # either call compute_rollout_cost or add the two terms themselves.
        self.controller.compute_distance_cost = Mock()
        self.controller.compute_collision_cost = Mock(return_value=np.zeros(3))

    def set_costs(self, costs):
        self.controller.compute_distance_cost.return_value = np.array(costs)

    def test_get_control_selects_minimum_cost_candidate(self):
        for costs, winner in [([2., 10., 7.], 0), ([10., 2., 7.], 1),
                              ([10., 7., 2.], 2)]:
            with self.subTest(winner=winner):
                self.set_costs(costs)
                control = self.controller.get_control(self.pose, self.reference, None)
                np.testing.assert_allclose(control, [0.8, self.steering[winner, 0]])

    def test_get_control_passes_current_inputs_to_rollout_and_cost(self):
        def rollout(pose, controls, dt=0.1):
            np.testing.assert_array_equal(pose, self.pose)
            np.testing.assert_array_equal(controls[:, :, 0], np.full((3, 3), 0.8))
            np.testing.assert_array_equal(controls[:, :, 1], self.steering)
            self.assertAlmostEqual(dt, 0.1, msg="MPC prediction step is 0.1 s")
            return self.rollouts

        def cost(rollouts, reference_xyt):
            np.testing.assert_array_equal(rollouts, self.rollouts)
            # Either [x, y, heading] or the full [x, y, heading, v] reference is fine.
            np.testing.assert_array_equal(np.asarray(reference_xyt)[:3], self.reference[:3])
            return np.array([10., 2., 7.])

        self.controller.get_rollout.side_effect = rollout
        self.controller.compute_distance_cost.side_effect = cost
        control = self.controller.get_control(self.pose, self.reference, None)
        self.controller.get_rollout.assert_called_once()
        self.controller.compute_distance_cost.assert_called_once()
        self.controller.compute_collision_cost.assert_called_once()
        np.testing.assert_allclose(control, [0.8, 0.05])

    def test_get_control_includes_collision_cost(self):
        self.set_costs([1., 5., 9.])
        self.controller.compute_collision_cost.return_value = np.array([100., 0., 0.])
        control = self.controller.get_control(self.pose, self.reference, None)
        np.testing.assert_allclose(control, [0.8, 0.05])

    def test_get_control_recomputes_for_new_reference(self):
        self.controller.compute_distance_cost.side_effect = [
            np.array([1., 5., 9.]), np.array([9., 5., 1.]),
        ]
        first = np.array(self.controller.get_control(self.pose, self.reference, None))
        reference = np.array([-1., 6., -0.2, 0.35])
        second = self.controller.get_control(self.pose, reference, None)
        np.testing.assert_allclose(first, [0.8, -0.3])
        np.testing.assert_allclose(second, [0.35, 0.2])
        self.assertEqual(self.controller.get_rollout.call_count, 2)
        self.assertEqual(self.controller.compute_distance_cost.call_count, 2)
        call = self.controller.compute_distance_cost.call_args
        passed = call.args[1] if len(call.args) > 1 else call.kwargs['reference_xyt']
        np.testing.assert_array_equal(np.asarray(passed)[:3], reference[:3])

    def test_get_control_ties_select_a_minimizing_first_action(self):
        # Either minimizer is valid; the assignment does not prescribe tie breaking.
        self.set_costs([9., 2., 2.])
        control = self.controller.get_control(self.pose, self.reference, None)
        self.assertEqual(np.asarray(control).shape, (2,))
        self.assertAlmostEqual(control[0], 0.8)
        self.assertTrue(any(np.isclose(control[1], angle) for angle in (0.05, 0.2)))


if __name__ == '__main__':
    unittest.main()
