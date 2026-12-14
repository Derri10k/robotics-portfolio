"""Evaluation metrics: putting numbers on how good a controller is.

We measure a "step response": the joint is told to jump from one angle to
another instantly, and we watch how it gets there.

    rise time:          how long to get from 10% to 90% of the way (speed)
    overshoot:          how far it goes PAST the target, as a % of the move
    settling time:      when it finally stays within 2% of the target for good
    steady-state error: how far off it is at the very end
"""

from dataclasses import dataclass

import numpy as np

from motion_control.trajectory import TrajectoryPoint


class StepCommand:
    """Ask for the goal position instantly at t=0 (the harshest possible command).

    It has the same sample() method as QuinticTrajectory, so the tracking
    code can follow either one.
    """

    def __init__(self, start, goal, duration: float = 0.0):
        self.start = np.asarray(start, dtype=float)
        self.goal = np.asarray(goal, dtype=float)
        self.duration = duration

    def sample(self, t: float) -> TrajectoryPoint:
        zeros = np.zeros_like(self.goal)
        return TrajectoryPoint(time=t, position=self.goal.copy(), velocity=zeros, acceleration=zeros)


@dataclass(frozen=True)
class StepMetrics:
    rise_time: float  # seconds (nan if it never got to 90%)
    overshoot_percent: float
    settling_time: float  # seconds (nan if it never settled)
    steady_state_error: float  # radians

    def as_row(self) -> dict:
        return {
            "rise_time_s": self.rise_time,
            "overshoot_pct": self.overshoot_percent,
            "settling_time_s": self.settling_time,
            "steady_state_error_rad": self.steady_state_error,
        }


def step_metrics(times, response, start: float, goal: float, band: float = 0.02) -> StepMetrics:
    """Compute step-response metrics for ONE joint.

    times, response: 1-D arrays of time and the joint's actual position
    start, goal:     where the joint began and where it was told to go
    band:            settling tolerance as a fraction of the move (0.02 = 2%)
    """
    times = np.asarray(times, dtype=float)
    response = np.asarray(response, dtype=float)
    move = goal - start
    if move == 0:
        raise ValueError("Start and goal must differ to measure a step response")

    # Progress from 0 (at start) to 1 (at goal), whichever direction the move is.
    progress = (response - start) / move

    def first_time_reaching(level):
        hits = np.nonzero(progress >= level)[0]
        return times[hits[0]] if hits.size else np.nan

    rise_time = first_time_reaching(0.9) - first_time_reaching(0.1)
    overshoot = max(0.0, (progress.max() - 1.0) * 100)

    outside = np.nonzero(np.abs(progress - 1.0) > band)[0]
    if outside.size == 0:
        settling_time = 0.0
    elif outside[-1] == len(times) - 1:
        settling_time = np.nan  # still outside the band at the end
    else:
        settling_time = times[outside[-1] + 1]

    steady_state_error = abs(goal - response[-1])
    return StepMetrics(rise_time, overshoot, settling_time, steady_state_error)
