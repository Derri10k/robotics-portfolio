"""Kinematics: turning joint angles into positions in space.

Forward kinematics answers: "if the joints are at these angles,
where is each part of the arm?"
"""
import numpy as np

from motion_control.robot_model import PlanarArm


def forward_kinematics(arm: PlanarArm, joint_angles) -> np.ndarray:
    """Return the (x, y) position of the base, every joint, and the tip.

    The result has shape (num_joints + 1, 2). Row 0 is the base at (0, 0)
    and the last row is the end effector (the tip of the arm).

    Each joint angle is measured relative to the previous link, so the
    absolute direction of link i is the sum of angles 0..i.
    """
    q = np.asarray(joint_angles, dtype=float)
    if q.shape != (arm.num_joints,):
        raise ValueError(f"Expected {arm.num_joints} joint angles, got shape {q.shape}")

    absolute_angles = np.cumsum(q)
    lengths = np.asarray(arm.link_lengths)
    steps = np.column_stack(
        (lengths * np.cos(absolute_angles), lengths * np.sin(absolute_angles))
    )
    points = np.vstack((np.zeros(2), np.cumsum(steps, axis=0)))
    return points


def end_effector_position(arm: PlanarArm, joint_angles) -> np.ndarray:
    """Return just the (x, y) position of the tip of the arm."""
    return forward_kinematics(arm, joint_angles)[-1]
