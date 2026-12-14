import numpy as np
import pytest

from motion_control.trajectory import QuinticTrajectory


@pytest.fixture
def traj():
    return QuinticTrajectory(start=[0.0, 1.0], goal=[1.5, -0.5], duration=2.0)


def test_starts_at_start_and_ends_at_goal(traj):
    assert traj.sample(0.0).position == pytest.approx([0.0, 1.0])
    assert traj.sample(2.0).position == pytest.approx([1.5, -0.5])


def test_starts_and_stops_gently(traj):
    for t in (0.0, 2.0):
        point = traj.sample(t)
        assert point.velocity == pytest.approx([0.0, 0.0], abs=1e-12)
        assert point.acceleration == pytest.approx([0.0, 0.0], abs=1e-12)


def test_holds_still_outside_the_time_window(traj):
    before, after = traj.sample(-1.0), traj.sample(5.0)
    assert before.position == pytest.approx([0.0, 1.0])
    assert after.position == pytest.approx([1.5, -0.5])
    assert after.velocity == pytest.approx([0.0, 0.0])


def test_halfway_in_time_is_halfway_in_position(traj):
    assert traj.sample(1.0).position == pytest.approx([0.75, 0.25])


def test_velocity_matches_change_in_position(traj):
    """Velocity should equal (position change) / (time change) over a tiny step."""
    h = 1e-6
    for t in np.linspace(0.1, 1.9, 10):
        numeric = (traj.sample(t + h).position - traj.sample(t - h).position) / (2 * h)
        assert traj.sample(t).velocity == pytest.approx(numeric, rel=1e-5, abs=1e-8)


def test_acceleration_matches_change_in_velocity(traj):
    h = 1e-6
    for t in np.linspace(0.1, 1.9, 10):
        numeric = (traj.sample(t + h).velocity - traj.sample(t - h).velocity) / (2 * h)
        assert traj.sample(t).acceleration == pytest.approx(numeric, rel=1e-4, abs=1e-6)


def test_peak_velocity_formula(traj):
    _, _, velocities, _ = traj.sample_many(dt=0.001)
    assert np.abs(velocities).max(axis=0) == pytest.approx(traj.peak_velocity(), rel=1e-4)


def test_never_overshoots(traj):
    _, positions, _, _ = traj.sample_many(dt=0.01)
    low = np.minimum(traj.start, traj.goal) - 1e-12
    high = np.maximum(traj.start, traj.goal) + 1e-12
    assert np.all(positions >= low) and np.all(positions <= high)


def test_bad_duration_is_rejected():
    with pytest.raises(ValueError):
        QuinticTrajectory([0.0], [1.0], duration=0.0)
