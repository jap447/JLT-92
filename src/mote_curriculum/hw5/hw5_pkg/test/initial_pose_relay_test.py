#!/usr/bin/env python3
import time
import unittest

import rospy
import rostest
from geometry_msgs.msg import PoseWithCovarianceStamped


class InitialPoseRelayTest(unittest.TestCase):
    def test_late_subscriber_receives_map_pose(self):
        publisher = rospy.Publisher('/initialpose', PoseWithCovarianceStamped, queue_size=1)
        deadline = time.monotonic() + 5
        while publisher.get_num_connections() == 0 and time.monotonic() < deadline:
            rospy.sleep(0.05)
        self.assertGreater(publisher.get_num_connections(), 0)
        pose = PoseWithCovarianceStamped()
        pose.header.frame_id = 'map'
        pose.header.stamp = rospy.Time.now()
        pose.pose.pose.position.x = 1.25
        pose.pose.pose.orientation.w = 1
        publisher.publish(pose)
        topic = '/hw5_control/particle_filter_initialpose'
        for _ in range(2):
            received = rospy.wait_for_message(topic, PoseWithCovarianceStamped, timeout=5)
            self.assertEqual(received.header.stamp, pose.header.stamp)
            self.assertEqual(received.pose, pose.pose)


if __name__ == '__main__':
    rospy.init_node('initial_pose_relay_test')
    rostest.rosrun('hw5_pkg', 'initial_pose_relay_test', InitialPoseRelayTest)
