import numpy as np
import rospy
from car_final_project import poses as utils_cs


class SecurityBot:
    mission_deadline = 90

    def __init__(self):
        self.waypoint_tolerance = float(rospy.get_param('~waypoint_tolerance', 0.12))
        if not np.isfinite(self.waypoint_tolerance) or self.waypoint_tolerance <= 0:
            raise ValueError('waypoint_tolerance must be finite and positive')
        self.room_centers = rospy.get_param("~rooms")
        if set(self.room_centers) != set("ABCO") or any(
                np.shape(v) != (2,) or not np.isfinite(v).all() for v in self.room_centers.values()):
            raise ValueError("rooms must specify finite map [x,y] centers for A, B, C and O")
        self.current_goal = self.current_car_pose = None
        self.room_check_order = []
        self.life, self.medicine, self.doctor_time = 90, 0, 150

    def room_at(self, xy):
        return next((name for name, center in self.room_centers.items()
                     if np.linalg.norm(xy-center) <= 0.25), None)

    def room_check(self, xy):
        room = self.room_at(xy)
        if room is None or self.room_check_order.count(room) >= 2:
            return
        previous = self.room_check_order[-1] if self.room_check_order else "O"
        if room == previous:
            return
        self.room_check_order.append(room)
        if room in ("A", "B", "C"):
            self.medicine += {"A": 15, "B": 20, "C": 25}[room]

    def finish(self, xy, elapsed):
        if self.room_at(xy) != "O":
            return False
        self.life += self.medicine
        self.medicine = 0
        return self.life >= self.doctor_time and elapsed <= self.mission_deadline

    @property
    def is_goal_reached(self):
        """Check map-frame Euclidean distance to the recorded waypoint.        
        Use self.current_car_pose and self.current_goal to check if current goal
        has been reached. If the car position is within waypoint_tolerance, 
        return True.

        Returns:
            Bool (True): if goal reached, else False.
        """
        if self.current_goal is None:
            return False

        # QUESTION 1.1 BEGINS
        # Compute the Euclidean distance between the current pose and the goal.
        dx = self.current_car_pose.position.x - self.current_goal.position.x
        dy = self.current_car_pose.position.y - self.current_goal.position.y
        dist = np.linalg.norm([dx, dy])
        # QUESTION 1.1 ENDS
        return dist <= self.waypoint_tolerance
