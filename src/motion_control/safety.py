"""Safety layer: check commands before the robot runs them, and watch the robot while it moves.

Two jobs, like a real robot's safety controller:

1. Command validation (before motion). A trajectory is rejected if any point
   has non-numbers (NaN), breaks a joint limit, moves a joint too fast or with
   too much acceleration, jumps suddenly between points, goes backwards in time,
   or would drive the tool below the table.

2. Runtime monitoring (during motion). The SafetyMonitor watches the live joint
   readings. If a joint goes too fast, the arm falls too far behind its plan
   (for example because it hit something), the sensor data stops arriving, or
   someone presses the emergency stop, it triggers a controlled safe stop and
   LATCHES: nothing moves again until a person resets it.

This file is pure Python (no ROS), so every rule is unit-tested.
"""

from dataclasses import dataclass, field
from enum import Enum

import numpy as np

from motion_control.serial_arm import SerialArm


@dataclass(frozen=True)
class SafetyLimits:
    lower: np.ndarray  # rad, per joint
    upper: np.ndarray  # rad, per joint
    max_velocity: np.ndarray  # rad/s, per joint
    max_acceleration: np.ndarray  # rad/s², per joint
    max_step: float = 0.2  # rad: biggest allowed jump between consecutive points
    min_tool_height: float = 0.05  # m: the tool must stay above the table
    max_tracking_error: float = np.radians(5.0)  # rad: further behind the plan than this = fault
    stale_timeout: float = 0.5  # s: no joint data for this long = fault
    stop_deceleration: float = 3.0  # rad/s²: how hard to brake in a safe stop


def default_limits() -> SafetyLimits:
    """Limits for the 6-DOF arm, tighter than the hardware limits on purpose ("soft limits")."""
    return SafetyLimits(
        lower=np.array([-np.pi, -np.pi, -2.6, -2 * np.pi, -2 * np.pi, -2 * np.pi]),
        upper=np.array([np.pi, 0.0, 2.6, 2 * np.pi, 2 * np.pi, 2 * np.pi]),
        max_velocity=np.full(6, 1.5),
        max_acceleration=np.full(6, 3.0),
    )


@dataclass(frozen=True)
class Violation:
    point: int  # index of the trajectory point (-1 = whole trajectory)
    rule: str
    detail: str


def validate_trajectory(arm: SerialArm, limits: SafetyLimits, times, positions, velocities=None, start=None):
    """Return a list of Violations. An empty list means the trajectory is safe to run.

    times:      (N,) seconds from the start, must be increasing
    positions:  (N, joints)
    velocities: (N, joints) or None
    start:      current joint positions (checked against the first point for a sudden jump)
    """
    violations = []
    times = np.asarray(times, dtype=float)
    positions = np.asarray(positions, dtype=float)
    if positions.ndim != 2 or positions.shape[1] != arm.num_joints or len(times) != len(positions):
        return [Violation(-1, "shape", f"expected {arm.num_joints} joints per point and one time per point")]
    if len(times) == 0:
        return [Violation(-1, "empty", "trajectory has no points")]

    vel = None if velocities is None or len(velocities) == 0 else np.asarray(velocities, dtype=float)
    if (
        not np.all(np.isfinite(positions))
        or not np.all(np.isfinite(times))
        or (vel is not None and not np.all(np.isfinite(vel)))
    ):
        bad = (
            int(np.nonzero(~np.isfinite(positions).all(axis=1))[0][0])
            if not np.all(np.isfinite(positions))
            else -1
        )
        return [Violation(bad, "not_a_number", "trajectory contains NaN or infinite values")]

    if times[0] < 0 or np.any(np.diff(times) <= 0):
        violations.append(Violation(-1, "time_order", "point times must start at >= 0 and strictly increase"))
        return violations

    for i, q in enumerate(positions):
        low = np.nonzero(q < limits.lower)[0]
        high = np.nonzero(q > limits.upper)[0]
        for j in low:
            violations.append(
                Violation(i, "joint_limit", f"joint{j + 1} = {q[j]:.3f} rad below {limits.lower[j]:.3f}")
            )
        for j in high:
            violations.append(
                Violation(i, "joint_limit", f"joint{j + 1} = {q[j]:.3f} rad above {limits.upper[j]:.3f}")
            )
        tool_z = arm.forward_kinematics(q)[2, 3]
        if tool_z < limits.min_tool_height:
            violations.append(
                Violation(i, "tool_height", f"tool at z = {tool_z:.3f} m, below {limits.min_tool_height} m")
            )

    # Speed: from the given velocities if present, and always from position changes between points.
    full_times = times if start is None else np.concatenate([[0.0], times]) if times[0] > 0 else times
    full_pos = positions if start is None or times[0] == 0 else np.vstack([start, positions])
    steps = np.diff(full_pos, axis=0)
    dts = np.diff(full_times)
    if len(steps):
        big = np.nonzero(np.abs(steps).max(axis=1) > limits.max_step)[0]
        for k in big:
            violations.append(
                Violation(int(k), "jump", f"joints move {np.abs(steps[k]).max():.3f} rad between two points")
            )
        implied = np.abs(steps) / dts[:, None]
        fast = np.nonzero((implied > limits.max_velocity * 1.05).any(axis=1))[0]
        for k in fast:
            violations.append(Violation(int(k), "velocity", f"implied speed {implied[k].max():.2f} rad/s"))
    if vel is not None:
        for i, v in enumerate(vel):
            if np.any(np.abs(v) > limits.max_velocity):
                violations.append(Violation(i, "velocity", f"commanded speed {np.abs(v).max():.2f} rad/s"))
        if len(vel) > 1:
            acc = np.abs(np.diff(vel, axis=0)) / np.diff(times)[:, None]
            for k in np.nonzero((acc > limits.max_acceleration * 1.05).any(axis=1))[0]:
                violations.append(
                    Violation(int(k), "acceleration", f"acceleration {acc[k].max():.2f} rad/s²")
                )
    return violations


def safe_stop_target(position, velocity, deceleration: float):
    """Where to stop, and how long it takes, when braking every joint at `deceleration` rad/s².

    Each joint coasts to a halt: distance = v² / (2a), time = |v| / a. All joints
    stop together at the slowest one's time, so the arm doesn't twist while braking.
    """
    position = np.asarray(position, dtype=float)
    velocity = np.nan_to_num(np.asarray(velocity, dtype=float))
    stop_time = max(float(np.abs(velocity).max()) / deceleration, 0.1)
    # Constant deceleration over stop_time: travel = v * T / 2
    return position + velocity * stop_time / 2, stop_time


class State(Enum):
    NORMAL = "NORMAL"
    STOPPED = "STOPPED"  # latched: needs a reset


@dataclass
class SafetyMonitor:
    limits: SafetyLimits
    state: State = State.NORMAL
    reason: str = ""
    last_update: float | None = None
    events: list = field(default_factory=list)

    def trigger(self, now: float, reason: str) -> bool:
        """Latch a stop. Returns True if this call caused the stop (it wasn't already stopped)."""
        if self.state is State.STOPPED:
            return False
        self.state, self.reason = State.STOPPED, reason
        self.events.append((now, reason))
        return True

    def reset(self, now: float) -> bool:
        if self.state is State.NORMAL:
            return True
        self.state, self.reason = State.NORMAL, ""
        self.last_update = None
        self.events.append((now, "reset"))
        return True

    def check(self, now: float, position, velocity, tracking_error=None) -> str | None:
        """Feed one set of live readings. Returns the fault reason if this reading caused a stop."""
        self.last_update = now
        if self.state is State.STOPPED:
            return None
        position = np.asarray(position, dtype=float)
        velocity = np.asarray(velocity, dtype=float)
        if not (np.all(np.isfinite(position)) and np.all(np.isfinite(velocity))):
            reason = "sensor fault: joint reading is NaN"
        elif np.any(np.abs(velocity) > self.limits.max_velocity * 1.2):
            j = int(np.argmax(np.abs(velocity) / self.limits.max_velocity))
            reason = f"over-speed: joint{j + 1} at {abs(velocity[j]):.2f} rad/s"
        elif tracking_error is not None and np.max(np.abs(tracking_error)) > self.limits.max_tracking_error:
            j = int(np.argmax(np.abs(tracking_error)))
            reason = (
                f"tracking error: joint{j + 1} is {np.degrees(abs(tracking_error[j])):.1f} deg off the plan"
            )
        else:
            return None
        self.trigger(now, reason)
        return reason

    def check_watchdog(self, now: float) -> str | None:
        """Call regularly. Stops the robot if joint readings have stopped arriving."""
        if self.state is State.STOPPED or self.last_update is None:
            return None
        if now - self.last_update > self.limits.stale_timeout:
            reason = f"watchdog: no joint data for {now - self.last_update:.2f} s"
            self.trigger(now, reason)
            return reason
        return None
