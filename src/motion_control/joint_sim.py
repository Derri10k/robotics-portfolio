"""A simple physics model of the arm's joint motors.

Each joint is a spinning mass with friction:

    inertia * acceleration = torque - damping * velocity + load

Torque is what the controller commands. Inertia is how hard the joint is
to speed up, damping is friction that slows it down, and load is a steady
push from outside (like gravity pulling the arm down). This is enough
to see real control behaviour: lag, overshoot and wobble.
"""

import numpy as np


class JointMotorSim:
    def __init__(self, inertia, damping, initial_position, initial_velocity=None, load=0.0):
        self.inertia = np.asarray(inertia, dtype=float)
        self.damping = np.asarray(damping, dtype=float)
        self.load = np.asarray(load, dtype=float)
        self.position = np.array(initial_position, dtype=float)
        self.velocity = (
            np.zeros_like(self.position)
            if initial_velocity is None
            else np.array(initial_velocity, dtype=float)
        )
        if np.any(self.inertia <= 0):
            raise ValueError("Inertia must be positive")

    def step(self, torque, dt: float):
        """Advance the physics by dt seconds with the given torque on each joint."""
        torque = np.asarray(torque, dtype=float)
        acceleration = (torque - self.damping * self.velocity + self.load) / self.inertia
        # Semi-implicit Euler: update speed first, then position with the new speed.
        self.velocity = self.velocity + acceleration * dt
        self.position = self.position + self.velocity * dt
        return acceleration
