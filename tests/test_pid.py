import numpy as np
import pytest

from motion_control.joint_sim import JointMotorSim
from motion_control.pid import PIDController
from motion_control.tracking import default_arm_sim, track_trajectory
from motion_control.trajectory import QuinticTrajectory


def test_p_only_output_is_kp_times_error():
    pid = PIDController(kp=10.0, ki=0.0, kd=0.0)
    assert pid.update(error=0.3, error_rate=0.0, dt=0.01) == pytest.approx(3.0)


def test_integral_builds_up_over_time():
    pid = PIDController(kp=0.0, ki=2.0, kd=0.0)
    for _ in range(100):
        out = pid.update(error=0.5, error_rate=0.0, dt=0.01)
    assert out == pytest.approx(2.0 * 0.5 * 1.0)  # ki * error * total time


def test_derivative_opposes_fast_change():
    pid = PIDController(kp=0.0, ki=0.0, kd=4.0)
    assert pid.update(error=0.0, error_rate=-1.0, dt=0.01) == pytest.approx(-4.0)


def test_output_is_limited_and_integral_does_not_wind_up():
    pid = PIDController(kp=100.0, ki=50.0, kd=0.0, output_limit=5.0)
    for _ in range(1000):
        out = pid.update(error=1.0, error_rate=0.0, dt=0.01)
    assert out == pytest.approx(5.0)
    assert pid.integral == pytest.approx(0.0)


def test_reset_clears_integral():
    pid = PIDController(kp=0.0, ki=1.0, kd=0.0)
    pid.update(error=1.0, error_rate=0.0, dt=1.0)
    pid.reset()
    assert pid.update(error=0.0, error_rate=0.0, dt=1.0) == pytest.approx(0.0)


def test_motor_constant_torque_gives_expected_acceleration():
    sim = JointMotorSim(inertia=[2.0], damping=[0.0], initial_position=[0.0])
    for _ in range(1000):
        sim.step([4.0], dt=0.001)
    # a = torque / inertia = 2 rad/s², after 1 s: v = 2, x ≈ 1
    assert sim.velocity == pytest.approx([2.0], rel=1e-6)
    assert sim.position == pytest.approx([1.0], rel=1e-2)


def test_no_control_means_no_motion_without_load():
    traj = QuinticTrajectory([0.0, 0.0], [1.0, -1.0], duration=2.0)
    pid = PIDController(kp=0.0, ki=0.0, kd=0.0)
    sim = JointMotorSim(inertia=[0.5, 0.2], damping=[0.1, 0.1], initial_position=[0.0, 0.0])
    result = track_trajectory(traj, pid, sim)
    assert result.actual[-1] == pytest.approx([0.0, 0.0])


def test_pd_leaves_steady_error_under_load_but_pid_removes_it():
    traj = QuinticTrajectory([0.0, 0.0], [1.0, -1.0], duration=2.0)
    pd = track_trajectory(
        traj, PIDController(kp=60, ki=0, kd=8), default_arm_sim(traj.start), settle_time=3.0
    )
    pid = track_trajectory(
        traj, PIDController(kp=60, ki=100, kd=8), default_arm_sim(traj.start), settle_time=3.0
    )
    # PD settles where kp * error balances the load: 1.5 / 60 = 0.025 rad on the shoulder.
    assert pd.final_error[0] == pytest.approx(1.5 / 60, rel=0.05)
    assert np.all(pid.final_error < 0.002)


def test_tuned_pid_tracks_closely():
    traj = QuinticTrajectory([0.2, -1.1], [2.3, -1.4], duration=3.0)
    pid = PIDController(kp=60.0, ki=100.0, kd=8.0, output_limit=20.0)
    result = track_trajectory(traj, pid, default_arm_sim(traj.start))
    assert np.all(result.max_error < 0.05)
    assert np.all(result.final_error < 0.01)
