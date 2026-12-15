import numpy as np
import pytest

from motion_control.safety import (
    SafetyMonitor,
    State,
    default_limits,
    safe_stop_target,
    validate_trajectory,
)
from motion_control.serial_arm import six_dof_arm
from motion_control.trajectory import QuinticTrajectory

HOME = np.array([0.0, -np.pi / 2, np.pi / 2, -np.pi / 2, -np.pi / 2, 0.0])
GOAL = np.array([0.3, -1.2, 1.8, -2.0, -1.5708, 0.3])


@pytest.fixture
def arm():
    return six_dof_arm()


@pytest.fixture
def limits():
    return default_limits()


def sampled(start, goal, duration=2.5, dt=0.05):
    traj = QuinticTrajectory(start, goal, duration)
    times = np.arange(dt, duration + 1e-9, dt)
    pts = [traj.sample(t) for t in times]
    return times, np.array([p.position for p in pts]), np.array([p.velocity for p in pts])


def rules(violations):
    return {v.rule for v in violations}


def test_normal_trajectory_is_accepted(arm, limits):
    times, pos, vel = sampled(HOME, GOAL)
    assert validate_trajectory(arm, limits, times, pos, vel, start=HOME) == []


def test_joint_limit_is_rejected(arm, limits):
    goal = GOAL.copy()
    goal[1] = 0.3  # joint2 soft limit is 0
    times, pos, vel = sampled(HOME, goal, duration=4.0)
    assert "joint_limit" in rules(validate_trajectory(arm, limits, times, pos, vel, start=HOME))


def test_too_fast_is_rejected(arm, limits):
    times, pos, vel = sampled(HOME, GOAL, duration=0.5)
    found = rules(validate_trajectory(arm, limits, times, pos, vel, start=HOME))
    assert "velocity" in found
    assert "acceleration" in found


def test_nan_is_rejected(arm, limits):
    times, pos, vel = sampled(HOME, GOAL)
    pos[10, 2] = np.nan
    assert rules(validate_trajectory(arm, limits, times, pos, vel, start=HOME)) == {"not_a_number"}


def test_sudden_jump_is_rejected(arm, limits):
    times, pos, vel = sampled(HOME, GOAL)
    pos[20:] += 0.5
    assert "jump" in rules(validate_trajectory(arm, limits, times, pos, None, start=HOME))


def test_jump_from_current_position_is_rejected(arm, limits):
    times, pos, vel = sampled(HOME, GOAL)
    far_away = HOME + 1.0
    assert "jump" in rules(validate_trajectory(arm, limits, times, pos, vel, start=far_away))


def test_tool_below_table_is_rejected(arm, limits):
    low = HOME.copy()
    low[1] = -0.4  # shoulder tipped down: tool drops near the floor
    tool_z = arm.forward_kinematics(low)[2, 3]
    assert tool_z < limits.min_tool_height
    times, pos, vel = sampled(HOME, low, duration=4.0)
    assert "tool_height" in rules(validate_trajectory(arm, limits, times, pos, vel, start=HOME))


def test_time_must_increase(arm, limits):
    times, pos, vel = sampled(HOME, GOAL)
    times[5] = times[4]
    assert rules(validate_trajectory(arm, limits, times, pos, vel)) == {"time_order"}


def test_safe_stop_brakes_within_limits():
    position = np.zeros(6)
    velocity = np.array([1.2, -0.6, 0.0, 0.3, 0.0, 0.0])
    target, stop_time = safe_stop_target(position, velocity, deceleration=3.0)
    assert stop_time == pytest.approx(0.4)
    assert target[0] == pytest.approx(1.2 * 0.4 / 2)
    assert target[2] == 0.0


def test_monitor_stops_on_tracking_error_and_latches(limits):
    monitor = SafetyMonitor(limits)
    assert monitor.check(0.0, HOME, np.zeros(6), tracking_error=np.full(6, 0.01)) is None
    reason = monitor.check(0.1, HOME, np.zeros(6), tracking_error=np.array([0, 0.2, 0, 0, 0, 0]))
    assert "tracking error: joint2" in reason
    assert monitor.state is State.STOPPED
    # Latched: further readings don't clear it
    assert monitor.check(0.2, HOME, np.zeros(6), tracking_error=np.zeros(6)) is None
    assert monitor.state is State.STOPPED
    monitor.reset(0.3)
    assert monitor.state is State.NORMAL


def test_monitor_stops_on_over_speed(limits):
    monitor = SafetyMonitor(limits)
    reason = monitor.check(0.0, HOME, np.array([0, 0, 0, 2.5, 0, 0]))
    assert reason.startswith("over-speed: joint4")


def test_monitor_stops_on_nan_reading(limits):
    monitor = SafetyMonitor(limits)
    assert monitor.check(0.0, [np.nan] * 6, np.zeros(6)).startswith("sensor fault")


def test_watchdog_stops_when_data_goes_stale(limits):
    monitor = SafetyMonitor(limits)
    monitor.check(1.0, HOME, np.zeros(6))
    assert monitor.check_watchdog(1.3) is None
    assert monitor.check_watchdog(1.6).startswith("watchdog")
    assert monitor.state is State.STOPPED


def test_manual_trigger_is_reported_once(limits):
    monitor = SafetyMonitor(limits)
    assert monitor.trigger(0.0, "emergency stop button")
    assert not monitor.trigger(0.1, "emergency stop button")
    assert monitor.reason == "emergency stop button"
