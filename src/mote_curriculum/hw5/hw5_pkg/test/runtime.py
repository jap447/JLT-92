#!/usr/bin/env python3
"""Check that the physical-loop adapter uses the student implementations."""
import threading
import unittest
from contextlib import ExitStack
from types import SimpleNamespace
from unittest.mock import Mock, patch

import numpy as np
import rosunit
from nav_msgs.msg import Path

from hw5_pkg import arena_node
from hw5_pkg.arena_node import ArenaNode, ArenaMPC
from hw5_pkg.pid import PIDController
from hw5_pkg import pid
from hw5_pkg.mpc import ModelPredictiveController
from hw5_pkg.paths import generate, place


class RuntimeTests(unittest.TestCase):
    def test_initial_pose_does_not_move_fixed_line(self):
        node = self.node('mpc')
        node.shape = 'line'
        node.fixed_line = np.array([-1.1418639081504178, 0.853360279058458, 2.420029263148207])
        node.set_path = Mock()
        for x, y in [(0., 0.), (3., -2.)]:
            msg = SimpleNamespace(header=SimpleNamespace(frame_id='map', stamp=arena_node.rospy.Time(100)),
                pose=SimpleNamespace(pose=SimpleNamespace(position=SimpleNamespace(x=x, y=y),
                orientation=SimpleNamespace(x=0., y=0., z=0., w=1.))))
            with patch.object(arena_node.rospy, 'get_param', return_value={'length': 1.4}):
                node.on_initial(msg)
        first, second = [call.args[0] for call in node.set_path.call_args_list]
        np.testing.assert_allclose(first, second)
        np.testing.assert_allclose(first[0], node.fixed_line)

    def test_live_gains_update_controller_and_next_trial_parameters(self):
        node = self.node('pid')
        node.pid_gains_pub = Mock()
        node.controller.error_sum = 12.0
        with patch.object(arena_node.rospy, 'set_param') as save:
            node.on_pid_gains(SimpleNamespace(x=2., y=0.1, z=0.5))
            save.assert_called_once_with('~pid', dict(kp=2., ki=0.1, kd=0.5))
        self.assertEqual((node.controller.kp, node.controller.ki, node.controller.kd), (2., 0.1, 0.5))
        self.assertEqual(node.controller.error_sum, 0.)
        self.assertTrue(node.active)
        node.pid_gains_pub.publish.assert_called_once()

    def test_invalid_live_gains_leave_controller_unchanged(self):
        node = self.node('pid')
        node.pid_gains_pub = Mock()
        before = (node.controller.kp, node.controller.ki, node.controller.kd)
        with patch.object(arena_node.rospy, 'set_param') as save:
            for value in (-1., float('nan'), float('inf')):
                node.on_pid_gains(SimpleNamespace(x=value, y=0., z=0.))
            save.assert_not_called()
        self.assertEqual((node.controller.kp, node.controller.ki, node.controller.kd), before)
        node.pid_gains_pub.publish.assert_not_called()

    def test_live_mpc_params_set_k_t_preserve_cost_weights(self):
        node = self.node('mpc')
        node.mpc_params_pub = Mock()
        saved = dict(K=7, T=10, error_w=1., collision_w=100.)
        with patch.object(arena_node.rospy, 'get_param', return_value=dict(saved)), \
             patch.object(arena_node.rospy, 'set_param') as save:
            node.on_mpc_params(SimpleNamespace(x=11., y=20., z=5.))
            save.assert_called_once_with('~mpc', dict(K=11, T=20, error_w=1., collision_w=100.))
        self.assertEqual((node.controller.K, node.controller.T), (11, 20))
        self.assertEqual((node.controller.error_w, node.controller.collision_w), (1., 100.))

    def test_live_mpc_params_reject_invalid_k_t(self):
        node = self.node('mpc')
        node.mpc_params_pub = Mock()
        before = node.controller
        with patch.object(arena_node.rospy, 'set_param') as save:
            for value in (0., -1., 1.5, float('nan'), float('inf')):
                node.on_mpc_params(SimpleNamespace(x=value, y=20., z=0.))
                node.on_mpc_params(SimpleNamespace(x=11., y=value, z=0.))
            save.assert_not_called()
        self.assertIs(node.controller, before)

    def setUp(self):
        clock = patch.object(arena_node.rospy.Time, 'now', return_value=arena_node.rospy.Time(100))
        clock.start()
        self.addCleanup(clock.stop)

    def node(self, kind):
        # Construct just the control-loop state; no ROS publishers or timers.
        node = ArenaNode.__new__(ArenaNode)
        node.kind, node.active = kind, True
        node.fixed_line = None
        node.controller = None
        node.lock = threading.RLock()
        node.path = place(generate('track', length=1.5, radius=0.5, amplitude=0.15, cycles=1.5, spacing=0.025), [0., 0., 0.])
        node.cursor, node.lookahead = 0, 0.3
        node.speed, node.length, node.frequency = 0.15, 0.25, 20.
        node.max_alpha, node.max_angular = 0.6, 0.8
        node.free = np.ones((100, 100), dtype=bool)
        info = SimpleNamespace(resolution=0.1, origin=SimpleNamespace(
            position=SimpleNamespace(x=-5., y=-5.),
            orientation=SimpleNamespace(x=0., y=0., z=0., w=1.)))
        node.map = SimpleNamespace(info=info)
        node.pose = Mock(return_value=np.array([0., 0., 0.]))
        node.cmd, node.actual_pub, node.error_pub = Mock(), Mock(), Mock()
        node.cross_track_pub = Mock()
        node.trace = Path()
        base = dict(frequency=20., finish_threshold=0.1, exceed_threshold=1.,
                    distance_lookahead=0.3, min_speed=0.03)
        if kind == 'pid':
            node.controller = PIDController(**base, kp=0.5, ki=0., kd=0.2)
        elif kind == 'mpc':
            node.controller = ArenaMPC(**base, car_length=0.25, car_width=0.2,
                K=7, T=10, min_alpha=-0.6, max_alpha=0.6, error_w=1.,
                collision_w=100., kinematics_params={}, permissible_region=node.free,
                map_info=info)
        return node

    def test_pid_and_mpc_call_student_methods_on_circle(self):
        for kind in ('pid', 'mpc'):
            node = self.node(kind)
            controller = node.controller
            with patch.object(controller, 'get_reference_index', wraps=controller.get_reference_index) as reference, \
                 patch.object(controller, 'get_error', wraps=controller.get_error) as error, \
                 patch.object(controller, 'get_control', wraps=controller.get_control) as control:
                node.tick(None)
                reference.assert_called_once()
                error.assert_called_once()
                control.assert_called_once()
                self.assertLess(len(reference.call_args.args[1]), len(node.path)//2)
                self.assertTrue(node.active)
                self.assertGreater(node.cmd.publish.call_args.args[0].linear.x, 0.)

    def test_pid_tick_calls_coordinate_transform(self):
        node = self.node('pid')
        with patch.object(pid, 'compute_position_in_frame',
                          wraps=pid.compute_position_in_frame) as transform:
            node.tick(None)
        transform.assert_called_once()
        self.assertTrue(node.active)
        self.assertGreater(node.cmd.publish.call_args.args[0].linear.x, 0.)

    def test_mpc_tick_calls_sampling_rollout_and_both_costs(self):
        with patch.object(ModelPredictiveController, 'sample_controls', autospec=True,
                          side_effect=ModelPredictiveController.sample_controls) as sample:
            node = self.node('mpc')
        sample.assert_called_once_with(node.controller)
        with ExitStack() as stack:
            methods = [stack.enter_context(patch.object(
                node.controller, name, wraps=getattr(node.controller, name)))
                for name in ('get_rollout', 'compute_distance_cost',
                             'compute_collision_cost')]
            node.tick(None)
        for method in methods:
            method.assert_called_once()
        self.assertTrue(node.active)
        self.assertGreater(node.cmd.publish.call_args.args[0].linear.x, 0.)

    def test_pursuit_calls_student_radius_and_control(self):
        node = self.node('pure_pursuit')
        instances = []
        student_class = arena_node.pure_pursuit

        def student(path, **kwargs):
            instance = student_class(path, **kwargs)
            instance.compute_radius = Mock(wraps=instance.compute_radius)
            instance.get_control = Mock(wraps=instance.get_control)
            instances.append(instance)
            return instance

        with patch.object(arena_node, 'pure_pursuit', side_effect=student):
            node.tick(None)
        instances[0].get_control.assert_called_once()
        instances[0].compute_radius.assert_called_once()
        self.assertTrue(node.active)
        self.assertGreater(node.cmd.publish.call_args.args[0].linear.x, 0.)

    def test_pursuit_preserves_controller_between_ticks(self):
        node = self.node('pure_pursuit')
        node.tick(None)
        controller = node.controller
        self.assertIsNotNone(controller)
        with patch.object(controller, 'set_path', wraps=controller.set_path) as update:
            node.tick(None)
        self.assertIs(node.controller, controller)
        update.assert_called_once()

    def test_final_point_outside_then_inside_hw5_tolerance(self):
        node = self.node('pure_pursuit')
        node.path = np.array([[0.14, 0.02, 0.]])
        node.tick(None)
        self.assertTrue(node.active)
        self.assertGreater(node.cmd.publish.call_args.args[0].linear.x, 0.)
        node.pose.return_value = np.array([0.04, 0.02, 0.])
        node.tick(None)
        self.assertFalse(node.active)
        self.assertEqual(node.cmd.publish.call_args.args[0].linear.x, 0.)

    def test_terminal_extension_only_over_free_cells(self):
        node = self.node('pure_pursuit')
        node.path = np.array([[-1., 0., 0.], [0., 0., 0.]])
        node.cursor = 1
        node.extrapolation_distance = 0.2
        pose = np.array([-0.16, 0.02, 0.])
        targets = lambda: node.pursuit_targets(pose, node.path[1:])
        np.testing.assert_allclose(targets(), [[0.2, 0.]])
        node.free[:, 51:] = False
        self.assertLess(targets()[0, 0], 0.2)
        node.extrapolation_distance = 0.
        np.testing.assert_allclose(targets(), [[0., 0.]])

    def test_idle_does_not_override_teleop(self):
        node = self.node('pure_pursuit')
        node.active = False
        for _ in range(3):
            node.tick(None)
        node.cmd.publish.assert_not_called()
        node.pose.assert_not_called()

    def test_stop_sends_zero_then_leaves_teleop_alone(self):
        node = self.node('pure_pursuit')
        node.stop(None)
        for _ in range(3):
            node.tick(None)
        self.assertFalse(node.active)
        node.cmd.publish.assert_called_once()
        command = node.cmd.publish.call_args.args[0]
        self.assertEqual((command.linear.x, command.angular.z), (0., 0.))

    def test_localization_failure_stops_motion(self):
        node = self.node('pid')
        node.pose.side_effect = ValueError('Stale localization')
        node.tick(None)
        self.assertFalse(node.active)
        command = node.cmd.publish.call_args.args[0]
        self.assertEqual((command.linear.x, command.angular.z), (0., 0.))
        node.tick(None)
        node.cmd.publish.assert_called_once()

    def test_mpc_does_not_override_student_selected_control(self):
        node = self.node('mpc')
        with patch.object(node.controller, 'get_control', return_value=np.array([0.12, 0.2])) as control:
            node.tick(None)
        control.assert_called_once()
        command = node.cmd.publish.call_args.args[0]
        self.assertAlmostEqual(command.linear.x, 0.12)
        self.assertAlmostEqual(command.angular.z, 0.12*np.tan(0.2)/0.25)


if __name__ == '__main__':
    rosunit.unitrun('hw5_pkg', 'runtime', RuntimeTests)
