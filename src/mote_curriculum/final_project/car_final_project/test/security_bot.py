#!/usr/bin/env python
import numpy as np
import rospy
import unittest
from unittest.mock import patch

from car_final_project import poses as utils_cs
from geometry_msgs.msg import Pose, PoseStamped
from std_msgs.msg import Header

from car_final_project.security_bot import SecurityBot

class TestSurveillanceBot(unittest.TestCase):
    """
    Goal: test whether SecurityBot.is_goal_reached keeps the required tolerances.
    """

    def setUp(self):
        self.bot = SecurityBot.__new__(SecurityBot)
        self.bot.waypoint_tolerance = 0.15

    def visit(self, rooms):
        centers = {name: [i, 0] for i, name in enumerate("OABC")}
        with patch.object(rospy, 'get_param', side_effect=[0.12, centers]):
            bot = SecurityBot()
        for room in rooms:
            bot.room_check(np.array(centers[room]))
        return bot

    def test_intermediate_o_keeps_medicine_on_board(self):
        bot = self.visit("OCCOAA")
        self.assertEqual(bot.room_check_order, list("COA"))
        self.assertFalse(bot.finish(np.array(bot.room_centers["A"]), 50))
        self.assertEqual(bot.medicine, 40)

    def test_visits_capped_at_two(self):
        bot = self.visit("OABABABCO")
        self.assertEqual(bot.room_check_order, list("ABABCO"))
        self.assertEqual(bot.medicine, 95)
        self.assertEqual(bot.doctor_time, 150)

    def test_final_delivery_boundaries(self):
        for seconds, expected in [(90, True), (90.001, False)]:
            bot = self.visit("OCBAO")
            self.assertEqual(bot.finish(np.array([0.25, 0]), seconds), expected)
            self.assertEqual(bot.medicine, 0)
            self.assertEqual(bot.life, 150)
            self.assertEqual(bot.doctor_time, 150)

    def test_life_equal_to_doctor_arrival(self):
        bot = self.visit("OCACO")
        bot.doctor_time = bot.life + bot.medicine
        self.assertTrue(bot.finish(np.array(bot.room_centers["O"]), 89))

    def test_goalreached_samepose(self):
        # Set a fake robot position
        self.bot.current_car_pose = utils_cs.particle_to_pose([0,1,np.pi/2])
        # Set a fake robot goal
        self.bot.current_goal = utils_cs.particle_to_pose([0,1,np.pi/2])
        goal_reached = self.bot.is_goal_reached
        self.assertTrue(
            goal_reached,
            msg="If car pose is identical to goal, is_goal_reached should be true."
        )

    def test_goalreached_euclidean_boundary(self):
        self.bot.current_goal = utils_cs.particle_to_pose([-2, 1, 0])
        self.bot.current_car_pose = utils_cs.particle_to_pose([-1.75, 1.1875, 1])
        for tolerance, expected in [(0.3125, True), (0.30, False)]:
            with self.subTest(tolerance=tolerance):
                self.bot.waypoint_tolerance = tolerance
                self.assertEqual(self.bot.is_goal_reached, expected)
    
    def test_goalreached_diffxy(self):
        # Set a fake robot position
        self.bot.current_car_pose = utils_cs.particle_to_pose([0,1,np.pi/2])
        # Set a fake robot goal
        self.bot.current_goal = utils_cs.particle_to_pose([0.16,1,np.pi/2])
        goal_reached = self.bot.is_goal_reached
        self.assertFalse(
            goal_reached,
            msg="If car position is more than 0.15 away from goal position, is_goal_reached should be false."
        )
    
    def test_goalreached_difftheta(self):
        # Set a fake robot position
        self.bot.current_car_pose = utils_cs.particle_to_pose([0,1,0])
        # Set a fake robot goal
        self.bot.current_goal = utils_cs.particle_to_pose([0,1,1])
        goal_reached = self.bot.is_goal_reached
        self.assertTrue(
            goal_reached,
            msg="Waypoint arrival ignores the facing angle."
        )

if __name__ == "__main__":
    unittest.main()
