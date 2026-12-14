"""Inverse kinematics: turning a target position into joint angles.

Forward kinematics answers "angles -> where is the tip?".
Inverse kinematics answers the opposite: "I want the tip HERE, which
angles get it there?"

For a two-link arm there is an exact answer from the law of cosines.
Most targets have TWO answers: elbow up and elbow down.
"""

import numpy as np

from motion_control.robot_model import PlanarArm


class UnreachableError(ValueError):
    """Raised when the target is outside what the arm can reach."""


def inverse_kinematics_2link(arm: PlanarArm, target, elbow_up: bool = True) -> np.ndarray:
    """Return joint angles [q1, q2] that put the tip of a 2-link arm at target (x, y).

    elbow_up picks which of the two solutions you get.
    Raises UnreachableError if the target is too far or too close,
    or if the solution breaks the joint limits.
    """
    if arm.num_joints != 2:
        raise ValueError("inverse_kinematics_2link only works for 2-link arms")

    x, y = np.asarray(target, dtype=float)
    l1, l2 = arm.link_lengths
    distance_sq = x**2 + y**2

    # Law of cosines: the elbow angle depends only on how far away the target is.
    cos_q2 = (distance_sq - l1**2 - l2**2) / (2 * l1 * l2)
    if cos_q2 < -1 - 1e-9 or cos_q2 > 1 + 1e-9:
        raise UnreachableError(
            f"Target ({x:.3f}, {y:.3f}) is out of reach "
            f"(reach is {abs(l1 - l2):.3f} to {l1 + l2:.3f} m from the base)"
        )
    cos_q2 = np.clip(cos_q2, -1.0, 1.0)

    q2 = np.arccos(cos_q2)  # 0..pi, a positive bend
    if elbow_up:
        q2 = -q2  # bend the other way

    # Shoulder angle: direction to the target, minus the extra angle the elbow adds.
    q1 = np.arctan2(y, x) - np.arctan2(l2 * np.sin(q2), l1 + l2 * np.cos(q2))
    q1 = (q1 + np.pi) % (2 * np.pi) - np.pi  # wrap into -pi..pi

    angles = np.array([q1, q2])
    if not arm.within_limits(angles):
        raise UnreachableError(f"Solution {angles} breaks the joint limits")
    return angles


def all_solutions_2link(arm: PlanarArm, target) -> list[np.ndarray]:
    """Return every valid solution (0, 1 or 2 of them), elbow up first."""
    solutions = []
    for elbow_up in (True, False):
        try:
            q = inverse_kinematics_2link(arm, target, elbow_up=elbow_up)
        except UnreachableError:
            continue
        if not any(np.allclose(q, s, atol=1e-6) for s in solutions):
            solutions.append(q)
    return solutions
