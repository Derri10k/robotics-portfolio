"""Trajectory planning: turning "go from A to B" into a smooth motion over time.

A trajectory tells you, at every moment t, three things for each joint:
  position (where it should be), velocity (how fast it moves) and
  acceleration (how quickly the speed changes).

We use a quintic (5th-order) polynomial. It starts and stops with zero
velocity AND zero acceleration, so the motion has no sudden jerks.
That is gentler on motors and easier for a controller to follow.
"""

from dataclasses import dataclass

import numpy as np


@dataclass(frozen=True)
class TrajectoryPoint:
    """The desired state of every joint at one moment in time."""

    time: float
    position: np.ndarray
    velocity: np.ndarray
    acceleration: np.ndarray


class QuinticTrajectory:
    """Smooth joint-space motion from start to goal in a fixed duration."""

    def __init__(self, start, goal, duration: float):
        if duration <= 0:
            raise ValueError("Duration must be positive")
        self.start = np.asarray(start, dtype=float)
        self.goal = np.asarray(goal, dtype=float)
        if self.start.shape != self.goal.shape:
            raise ValueError("Start and goal need the same number of joints")
        self.duration = float(duration)

    def sample(self, t: float) -> TrajectoryPoint:
        """Return the desired position, velocity and acceleration at time t.

        Before t=0 the arm waits at the start; after the end it holds the goal.
        """
        T = self.duration
        s = np.clip(t / T, 0.0, 1.0)  # progress from 0 to 1
        delta = self.goal - self.start

        # The quintic "progress" curve and its derivatives.
        shape = 10 * s**3 - 15 * s**4 + 6 * s**5
        shape_rate = (30 * s**2 - 60 * s**3 + 30 * s**4) / T
        shape_accel = (60 * s - 180 * s**2 + 120 * s**3) / T**2
        if t < 0 or t > T:
            shape_rate = 0.0
            shape_accel = 0.0

        return TrajectoryPoint(
            time=t,
            position=self.start + delta * shape,
            velocity=delta * shape_rate,
            acceleration=delta * shape_accel,
        )

    def sample_many(self, dt: float):
        """Sample the whole motion every dt seconds. Returns times and three arrays."""
        times = np.arange(0.0, self.duration + dt / 2, dt)
        points = [self.sample(t) for t in times]
        return (
            times,
            np.array([p.position for p in points]),
            np.array([p.velocity for p in points]),
            np.array([p.acceleration for p in points]),
        )

    def peak_velocity(self) -> np.ndarray:
        """Highest speed of each joint. For a quintic it happens halfway through."""
        return np.abs(self.goal - self.start) * 15 / (8 * self.duration)
