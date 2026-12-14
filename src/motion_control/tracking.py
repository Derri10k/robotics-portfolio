"""Run a controller against the simulated arm and record how well it tracks.

This is the main entry point other projects will use:
"follow this trajectory and tell me how it went".
"""

from dataclasses import dataclass

import numpy as np

from motion_control.joint_sim import JointMotorSim
from motion_control.pid import PIDController
from motion_control.trajectory import QuinticTrajectory


@dataclass
class TrackingResult:
    times: np.ndarray
    desired: np.ndarray  # shape (steps, joints)
    actual: np.ndarray
    torque: np.ndarray

    @property
    def error(self) -> np.ndarray:
        return self.desired - self.actual

    @property
    def max_error(self) -> np.ndarray:
        """Worst error of each joint during the run (radians)."""
        return np.abs(self.error).max(axis=0)

    @property
    def rms_error(self) -> np.ndarray:
        """Typical (root-mean-square) error of each joint during the run (radians)."""
        return np.sqrt(np.mean(self.error**2, axis=0))

    @property
    def final_error(self) -> np.ndarray:
        return np.abs(self.error[-1])


def track_trajectory(
    trajectory: QuinticTrajectory,
    controller: PIDController,
    sim: JointMotorSim,
    dt: float = 0.001,
    settle_time: float = 1.0,
) -> TrackingResult:
    """Follow the trajectory with the controller, then keep holding the goal for settle_time."""
    controller.reset()
    steps = int(round((trajectory.duration + settle_time) / dt)) + 1
    times = np.arange(steps) * dt
    desired, actual, torques = [], [], []

    for t in times:
        target = trajectory.sample(t)
        torque = controller.update(
            error=target.position - sim.position,
            error_rate=target.velocity - sim.velocity,
            dt=dt,
        )
        desired.append(target.position)
        actual.append(sim.position.copy())
        torques.append(torque)
        sim.step(torque, dt)

    return TrackingResult(times, np.array(desired), np.array(actual), np.array(torques))


def default_arm_sim(initial_position) -> JointMotorSim:
    """Motor model for our two-link arm.

    The shoulder is heavier than the elbow, and both feel a steady
    downward pull (a simple stand-in for gravity).
    """
    return JointMotorSim(
        inertia=[0.5, 0.2],
        damping=[0.1, 0.1],
        load=[-1.5, -0.5],
        initial_position=initial_position,
    )
