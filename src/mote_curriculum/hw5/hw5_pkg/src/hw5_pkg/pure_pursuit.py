from __future__ import annotations

import numpy as np


class pure_pursuit:
    def __init__(self, path, align_on_start=False):
        self.set_path(path)
        self.lookahead = 0.3
        self.linear_vel = 0.5
        self.turn_around_speed = 3
        self.turning_in_place = align_on_start
        self.turn_direction = 0.0
        self.turn_exit_angle = np.deg2rad(20.0)

    def set_path(self, path):
        # path is list of points IN THE ROBOT'S BODY FRAME

        # Sample points every 10 cm along the path
        # This allows us to find the lookahead using a lookup instead of calculating circle / line intersections
        path = np.asarray(path, dtype=float)
        if path.ndim != 2 or path.shape[1] != 2 or not len(path):
            raise ValueError('Expected at least one XY target')
        distances = np.cumsum(np.linalg.norm(np.diff(path, axis=0), axis=1))
        if not len(distances) or distances[-1] == 0:
            self.path = path[-1:].copy()
            return
        total_distance = distances[-1]
        sample_distances = np.linspace(0, total_distance, max(2, int(total_distance / 0.1)))
        points_x = np.interp(sample_distances, np.insert(distances, 0, 0.0), path[:, 0])
        points_y = np.interp(sample_distances, np.insert(distances, 0, 0.0), path[:, 1])
        self.path = np.column_stack([points_x, points_y])

    def get_lookahead(self, closest_idx):
        # Find points that are self.lookahead away from the robot, then return the point furthest along the path
        ahead_of_closest = self.path[closest_idx:]
        candidates = np.argwhere(
            np.abs(np.abs(np.linalg.norm(ahead_of_closest, axis=1)) - self.lookahead)
            < 0.1
        )
        if len(candidates) == 0:
            return ahead_of_closest[
                np.argmin(
                    np.abs(np.linalg.norm(ahead_of_closest, axis=1) - self.lookahead)
                )
            ]

        return self.path[np.max(candidates) + closest_idx]

    def distance_to_path(self):
        return np.min(np.linalg.norm(self.path, axis=1))

    def compute_radius(self):
        """
        Compute the radius of curvature using geometric pure pursuit
        """

        closest_point_idx = np.argmin(np.linalg.norm(self.path, axis=1))
        lookahead_point = self.get_lookahead(closest_point_idx)

        # QUESTION 1.1 BEGINS
        # Compute the radius of curvature of the circle that passes through the lookahead point
        # and the origin (the robot's position).
        # hint: the lookahead point is in the robot's frame, so the robot is at (0, 0) and facing along the positive x-axis
        
        # TODO: Implement this part of the controller.
        radius = (lookahead_point[0] ** 2 + lookahead_point[1] ** 2) / (2 * lookahead_point[1])
        # QUESTION 1.1 ENDS

        return radius

    def get_control(self, stop_at_endpoint=True):
        """
        Compute a tuple (linear velocity, angular velocity) to send to the rover.
        """

        closest_point_idx = np.argmin(np.linalg.norm(self.path, axis=1))
        lookahead_point = self.get_lookahead(closest_point_idx)

        if stop_at_endpoint and np.linalg.norm(self.path[-1]) < 0.1:
            self.turning_in_place = False
            self.turn_direction = 0.0
            return (0.0, 0.0)

        if not np.isfinite(lookahead_point).all():
            raise ValueError('Non-finite pure-pursuit lookahead')
        heading_error = np.arctan2(lookahead_point[1], lookahead_point[0])
        # Re-enter alignment for a target behind us. Keep turning until within 20 degrees.
        # Check before radius handling: a point directly behind has infinite radius.
        if abs(heading_error) > np.pi / 2  and not (np.linalg.norm(self.path[-1]) < 0.5):
            self.turning_in_place = True
        elif abs(heading_error) <= self.turn_exit_angle:
            self.turning_in_place = False
            self.turn_direction = 0.0
        if self.turning_in_place:
            # Near +/-pi a small pose change can flip the bearing's sign.
            if not self.turn_direction or abs(heading_error) < np.deg2rad(165):
                self.turn_direction = np.sign(heading_error)
            # A 1/s proportional gain reduces rotation as alignment improves.
            omega = min(self.turn_around_speed, abs(heading_error))
            return (0.0, self.turn_direction * omega)

        radius = self.compute_radius()

        linear_vel = self.linear_vel

        if np.isnan(radius) or radius == 0:
            raise ValueError('Invalid pure-pursuit radius')
        if np.isinf(radius):
            return (linear_vel, 0.0)

        # QUESTION 1.2 BEGINS
        # While traveling forward at linear_vel, what angular velocity does the robot need
        # to achieve to follow a curve with radius "radius"?
        # Your answer should only be in terms of linear_vel and radius

        # TODO: Implement this part of the controller.
        angular_vel = linear_vel/radius
        # QUESTION 1.2 ENDS

        return (linear_vel, angular_vel)

