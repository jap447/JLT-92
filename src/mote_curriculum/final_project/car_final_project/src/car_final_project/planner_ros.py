import rospy
import numpy as np
from nav_msgs.msg import Path
from std_msgs.msg import Header
from geometry_msgs.msg import PoseStamped
from hw5_pkg import map_geometry as geometry
from hw5_pkg.paths import densify
from planning.problems import R2Problem
from planning.roadmap import Roadmap
from planning.samplers import HaltonSampler
from planning.search import ASTARPlanner, RRTPlanner
from car_final_project import poses as utils


class PlannerROSWithControl:
    def __init__(self, controller):
        self.controller = controller

    def plan(self, start, goal, free, info, method):
        problem = R2Problem(free, check_resolution=0.5)
        a, b = geometry.world_to_map([start, goal], info)[:, :2]
        # if not problem.check_state_validity(np.array([a,b])).all():
        #     raise ValueError("Waypoint or robot is outside footprint-clear space")
        if method == "direct":
            if not problem.check_edge_validity(a, b):
                print("WARNING: Direct line crosses an obstacle")
            points = [a,b]
        elif method == "astar":
            rm = Roadmap(problem, HaltonSampler(problem.extents), 200, 0.65/info.resolution)
            first = rm.add_node(a, True)
            last = rm.add_node(b, False)
            indices, _ = ASTARPlanner(rm).Plan(first, last)
            points = rm.vertices[indices]
        elif method == "rrt":
            points = RRTPlanner(problem, free, bias=0.1, eta=1.0, max_iter=10000).Plan(a,b)
            if points is None or len(points) < 2:
                raise ValueError("HW4 RRT could not connect the waypoints")
        else:
            raise ValueError("planner must be direct, astar or rrt")
        return densify(geometry.map_to_world(points, info))

    def send_path(self, path_states):
        """Send a planned path to the controller."""
        # QUESTION 1.2 BEGINS
        # Send a map-frame nav_msgs/Path and speed to the controller.
        # Hint: you will need to get `speed` (which is a ros parameter)
        
        message = Path()
        message.header = Header()
        message.header.frame_id = 'map'
        message.header.stamp = rospy.Time.now()
        
        for state in path_states:
            pose = PoseStamped()
            pose.header = message.header
            pose.pose = utils.particle_to_pose(state)
            message.poses.append(pose)

        speed = rospy.get_param('~speed')
        
        return self.controller(message, speed)
        # QUESTION 1.2 ENDS
