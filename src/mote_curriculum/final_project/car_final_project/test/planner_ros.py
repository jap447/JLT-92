#!/usr/bin/env python3
import unittest
from unittest.mock import Mock, patch

import numpy as np
import rospy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path

from car_final_project.planner_ros import PlannerROSWithControl
from car_final_project.poses import quaternion_to_angle


class TestSendPath(unittest.TestCase):
    def test_forwards_ordered_map_poses_and_speed(self):
        for configured_speed in (0.23, 0.37):
            with self.subTest(configured_speed=configured_speed):
                self.check_send_path(configured_speed)

    def check_send_path(self, configured_speed):
        states = np.array([[1.25, -2, 0.4], [-1, 3.5, -1.2], [0, 1, 2.1]])
        controller = Mock()

        def follow_path(path, desired_speed):
            return controller(path, desired_speed)

        def get_param(param_name, *args, **kwargs):
            # start_bot.launch loads speed in the security_bot node's private namespace.
            if param_name in ('~speed', '/security_bot/speed'):
                return configured_speed
            if args or 'default' in kwargs:
                return args[0] if args else kwargs['default']
            raise KeyError(param_name)

        with patch.object(rospy, 'get_param', side_effect=get_param), \
                patch.object(rospy, 'get_param_cached', side_effect=get_param), \
                patch.object(rospy.Time, 'now', return_value=rospy.Time(123)):
            planner = PlannerROSWithControl(follow_path)
            result = planner.send_path(states)

        controller.assert_called_once()
        path, speed = controller.call_args.args
        self.assertIs(result, controller.return_value)
        self.assertAlmostEqual(speed, configured_speed, delta=1e-6)
        self.assertIsInstance(path, Path)
        self.assertEqual(path.header.frame_id, 'map')
        self.assertEqual(len(path.poses), len(states))
        for stamped, (x, y, yaw) in zip(path.poses, states):
            self.assertIsInstance(stamped, PoseStamped)
            self.assertEqual(stamped.header.frame_id, 'map')
            self.assertAlmostEqual(stamped.pose.position.x, x, delta=1e-6)
            self.assertAlmostEqual(stamped.pose.position.y, y, delta=1e-6)
            error = quaternion_to_angle(stamped.pose.orientation) - yaw
            self.assertAlmostEqual(np.arctan2(np.sin(error), np.cos(error)), 0, delta=1e-6)


if __name__ == '__main__':
    unittest.main()
