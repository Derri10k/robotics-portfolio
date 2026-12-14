import numpy as np
import pytest

from motion_control.numerical_ik import pose_error, solve_ik
from motion_control.serial_arm import DHJoint, SerialArm, six_dof_arm


@pytest.fixture
def arm():
    return six_dof_arm()


def test_zero_pose_matches_published_values(arm):
    """At all-zero angles this arm's tool is at (-0.8172, -0.2329, 0.0628)."""
    T = arm.forward_kinematics(np.zeros(6))
    assert T[:3, 3] == pytest.approx([-0.8172, -0.2329, 0.0628], abs=1e-4)


def test_rotation_part_is_a_valid_rotation(arm):
    R = arm.forward_kinematics([0.3, -1.1, 0.7, 2.0, -0.4, 1.3])[:3, :3]
    assert R @ R.T == pytest.approx(np.eye(3), abs=1e-12)
    assert np.linalg.det(R) == pytest.approx(1.0)


def test_simple_planar_arm_matches_2d_formula():
    """A 2-joint DH arm with no twist is the same as our 2D arm from step 1."""
    arm = SerialArm([DHJoint(d=0, a=1.0, alpha=0), DHJoint(d=0, a=0.7, alpha=0)])
    q1, q2 = 0.4, 0.9
    expected = [np.cos(q1) + 0.7 * np.cos(q1 + q2), np.sin(q1) + 0.7 * np.sin(q1 + q2), 0.0]
    assert arm.forward_kinematics([q1, q2])[:3, 3] == pytest.approx(expected)


def test_jacobian_matches_finite_differences(arm):
    """Each Jacobian column must equal how the pose actually changes when one joint moves a tiny bit."""
    q = np.array([0.3, -1.1, 0.7, 2.0, -0.4, 1.3])
    J = arm.jacobian(q)
    h = 1e-7
    for i in range(6):
        dq = np.zeros(6)
        dq[i] = h
        numeric = pose_error(arm.forward_kinematics(q), arm.forward_kinematics(q + dq)) / h
        assert J[:, i] == pytest.approx(numeric, abs=1e-5)


def test_pose_error_is_zero_for_same_pose(arm):
    T = arm.forward_kinematics([0.1, 0.2, 0.3, 0.4, 0.5, 0.6])
    assert pose_error(T, T) == pytest.approx(np.zeros(6))


def test_ik_round_trip_on_random_poses(arm):
    """Pick random joint angles, compute the pose, and check that IK finds a solution reaching it."""
    rng = np.random.default_rng(42)
    successes = 0
    for i in range(50):
        target = arm.forward_kinematics(rng.uniform(-np.pi, np.pi, 6))
        result = solve_ik(arm, target, seed=i)
        if result.success:
            successes += 1
            reached = arm.forward_kinematics(result.q)
            assert reached[:3, 3] == pytest.approx(target[:3, 3], abs=1e-4)
            assert arm.within_limits(result.q)
    assert successes >= 47  # at least 94%


def test_ik_warm_start_is_fast(arm):
    """Starting near the answer (as a real controller would) should converge in a few iterations."""
    q_true = np.array([0.5, -1.0, 1.2, -0.8, 0.6, 0.2])
    target = arm.forward_kinematics(q_true)
    result = solve_ik(arm, target, initial_guess=q_true + 0.05)
    assert result.success
    assert result.iterations < 20


def test_unreachable_target_fails_cleanly(arm):
    target = np.eye(4)
    target[:3, 3] = [3.0, 0.0, 0.0]  # way beyond the 0.85 m reach
    result = solve_ik(arm, target, restarts=2)
    assert not result.success
    assert result.position_error > 1.0
