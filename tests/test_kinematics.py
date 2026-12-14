import numpy as np
import pytest

from motion_control import PlanarArm, end_effector_position, forward_kinematics
from motion_control.robot_model import two_link_arm


def test_straight_arm_points_along_x():
    arm = two_link_arm()
    tip = end_effector_position(arm, [0.0, 0.0])
    assert tip == pytest.approx([1.7, 0.0])


def test_first_joint_at_90_degrees_points_up():
    arm = two_link_arm()
    tip = end_effector_position(arm, [np.pi / 2, 0.0])
    assert tip == pytest.approx([0.0, 1.7])


def test_elbow_bent_90_degrees():
    arm = two_link_arm()
    tip = end_effector_position(arm, [0.0, np.pi / 2])
    assert tip == pytest.approx([1.0, 0.7])


def test_returns_base_joints_and_tip():
    arm = two_link_arm()
    points = forward_kinematics(arm, [0.3, -0.5])
    assert points.shape == (3, 2)
    assert points[0] == pytest.approx([0.0, 0.0])


def test_links_keep_their_length():
    arm = two_link_arm()
    points = forward_kinematics(arm, [0.8, 1.9])
    segment_lengths = np.linalg.norm(np.diff(points, axis=0), axis=1)
    assert segment_lengths == pytest.approx(arm.link_lengths)


def test_tip_never_further_than_total_reach():
    arm = two_link_arm()
    rng = np.random.default_rng(seed=0)
    for _ in range(1000):
        q = rng.uniform(-np.pi, np.pi, size=2)
        distance = np.linalg.norm(end_effector_position(arm, q))
        assert distance <= sum(arm.link_lengths) + 1e-9


def test_wrong_number_of_angles_is_rejected():
    arm = two_link_arm()
    with pytest.raises(ValueError):
        forward_kinematics(arm, [0.1, 0.2, 0.3])


def test_bad_arm_is_rejected():
    with pytest.raises(ValueError):
        PlanarArm(link_lengths=(1.0, -0.5), joint_limits=((-1, 1), (-1, 1)))
