import numpy as np
import pytest

from motion_control import end_effector_position
from motion_control.inverse_kinematics import (
    UnreachableError,
    all_solutions_2link,
    inverse_kinematics_2link,
)
from motion_control.robot_model import two_link_arm


def test_round_trip_random_targets():
    """IK then FK must land back on the target, for both elbow choices."""
    arm = two_link_arm()
    rng = np.random.default_rng(seed=1)
    for _ in range(500):
        radius = rng.uniform(0.35, 1.65)
        angle = rng.uniform(-np.pi, np.pi)
        target = [radius * np.cos(angle), radius * np.sin(angle)]
        for elbow_up in (True, False):
            q = inverse_kinematics_2link(arm, target, elbow_up=elbow_up)
            assert end_effector_position(arm, q) == pytest.approx(target, abs=1e-9)


def test_known_answer():
    arm = two_link_arm()
    q = inverse_kinematics_2link(arm, [1.0, 0.7], elbow_up=False)
    assert q == pytest.approx([0.0, np.pi / 2])


def test_two_different_solutions():
    arm = two_link_arm()
    solutions = all_solutions_2link(arm, [1.2, 0.5])
    assert len(solutions) == 2
    assert not np.allclose(solutions[0], solutions[1])


def test_fully_stretched_has_one_solution():
    arm = two_link_arm()
    solutions = all_solutions_2link(arm, [1.7, 0.0])
    assert len(solutions) == 1


def test_too_far_is_rejected():
    arm = two_link_arm()
    with pytest.raises(UnreachableError):
        inverse_kinematics_2link(arm, [2.0, 0.0])


def test_too_close_is_rejected():
    arm = two_link_arm()
    with pytest.raises(UnreachableError):
        inverse_kinematics_2link(arm, [0.1, 0.0])
