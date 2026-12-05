"""Provided deterministic bicycle model for the legacy steering-angle exercises.

Mote executes the equivalent differential-drive twist, omega = v*tan(alpha)/L.
The student MPC rollout calls this model; it does not implement a controller.
"""
import numpy as np


class KinematicCarMotionModel:
    def __init__(self, car_length, **noise_parameters):
        if car_length <= 0:
            raise ValueError("car_length must be positive")
        self.car_length = car_length

    def compute_changes(self, states, controls, dt):
        states, controls = np.asarray(states), np.asarray(controls)
        velocity, alpha = controls.T
        omega = velocity * np.tan(alpha) / self.car_length
        theta = states[:, 2]
        angle = omega * dt
        # sinc gives the exact constant-twist arc, including the straight limit.
        distance = velocity * dt * np.sinc(angle / (2 * np.pi))
        return np.column_stack((distance*np.cos(theta+angle/2), distance*np.sin(theta+angle/2), angle))
