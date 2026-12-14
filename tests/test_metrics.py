import numpy as np
import pytest

from motion_control.metrics import StepCommand, step_metrics
from motion_control.pid import PIDController
from motion_control.tracking import default_arm_sim, track_trajectory


def first_order_response(times, tau):
    """A textbook response with no overshoot: 1 - e^(-t/tau)."""
    return 1 - np.exp(-times / tau)


def test_first_order_textbook_values():
    times = np.linspace(0, 10, 100001)
    m = step_metrics(times, first_order_response(times, tau=1.0), start=0.0, goal=1.0)
    assert m.rise_time == pytest.approx(np.log(9), rel=1e-3)  # 2.197 s
    assert m.overshoot_percent == pytest.approx(0.0)
    assert m.settling_time == pytest.approx(-np.log(0.02), rel=1e-3)  # 3.912 s
    assert m.steady_state_error < 1e-3


def test_overshoot_is_measured():
    times = np.linspace(0, 5, 501)
    response = np.minimum(times, 1.0) * 1.0
    response[200:] = 1.0
    response[150] = 1.3  # a 30% spike past the goal
    m = step_metrics(times, response, start=0.0, goal=1.0)
    assert m.overshoot_percent == pytest.approx(30.0)


def test_works_for_downward_moves():
    times = np.linspace(0, 10, 10001)
    response = 2.0 - first_order_response(times, tau=0.5)  # from 2.0 down to 1.0
    m = step_metrics(times, response, start=2.0, goal=1.0)
    assert m.rise_time == pytest.approx(0.5 * np.log(9), rel=1e-2)
    assert m.overshoot_percent == pytest.approx(0.0)


def test_never_settling_gives_nan():
    times = np.linspace(0, 5, 501)
    response = 1.0 + 0.2 * np.sin(10 * times)  # keeps wobbling
    m = step_metrics(times, response, start=0.0, goal=1.0)
    assert np.isnan(m.settling_time)


def test_step_command_asks_for_goal_immediately():
    cmd = StepCommand([0.0, 0.0], [1.0, 2.0])
    assert cmd.sample(0.0).position == pytest.approx([1.0, 2.0])


def test_more_damping_means_less_overshoot():
    def overshoot(kd):
        cmd = StepCommand([0.0, 0.0], [1.0, 1.0])
        pid = PIDController(kp=60, ki=0, kd=kd, output_limit=50)
        result = track_trajectory(cmd, pid, default_arm_sim([0.0, 0.0]), settle_time=3.0)
        return step_metrics(result.times, result.actual[:, 0], 0.0, 1.0).overshoot_percent

    assert overshoot(kd=2) > overshoot(kd=6) > overshoot(kd=12)
