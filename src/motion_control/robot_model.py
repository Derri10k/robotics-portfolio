"""Robot model: the fixed facts about the arm (link lengths and joint limits)."""

from dataclasses import dataclass

import numpy as np


@dataclass(frozen=True)
class PlanarArm:
    """A flat (2D) arm made of straight links joined by rotating joints.

    link_lengths: length of each link in metres, from the base outwards.
    joint_limits: (min, max) angle in radians for each joint.
    """

    link_lengths: tuple[float, ...]
    joint_limits: tuple[tuple[float, float], ...]

    def __post_init__(self):
        if len(self.link_lengths) != len(self.joint_limits):
            raise ValueError("Need exactly one joint limit per link")
        if any(length <= 0 for length in self.link_lengths):
            raise ValueError("Link lengths must be positive")
        for low, high in self.joint_limits:
            if low >= high:
                raise ValueError("Each joint limit must be (min, max) with min < max")

    @property
    def num_joints(self) -> int:
        return len(self.link_lengths)

    def within_limits(self, joint_angles) -> bool:
        """True if every joint angle is inside its allowed range."""
        q = np.asarray(joint_angles, dtype=float)
        if q.shape != (self.num_joints,):
            raise ValueError(f"Expected {self.num_joints} joint angles, got {q.shape}")
        return all(low <= angle <= high for angle, (low, high) in zip(q, self.joint_limits))


def two_link_arm() -> PlanarArm:
    """The arm we'll use for most experiments: two links, 1.0 m and 0.7 m."""
    return PlanarArm(
        link_lengths=(1.0, 0.7),
        joint_limits=((-np.pi, np.pi), (-np.pi, np.pi)),
    )
