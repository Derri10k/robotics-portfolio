"""A general serial robot arm in 3D, described with Denavit-Hartenberg (DH) parameters.

Industrial arms (the kind bolted to factory floors) are a chain of rotating
joints. DH parameters are the standard 4-numbers-per-joint way of writing down
how each joint is placed relative to the previous one:

    d      offset along the previous joint's axis
    a      length of the link (distance between joint axes)
    alpha  twist between this joint's axis and the next
    theta  the joint angle itself (this is what the motor changes)

From these we compute forward kinematics (joint angles -> full 3D pose of the
tool, position AND orientation) and the Jacobian (how the tool moves when
each joint moves a tiny bit), which numerical IK needs.
"""

from dataclasses import dataclass

import numpy as np


@dataclass(frozen=True)
class DHJoint:
    d: float
    a: float
    alpha: float
    lower: float = -2 * np.pi
    upper: float = 2 * np.pi


def dh_transform(d: float, a: float, alpha: float, theta: float) -> np.ndarray:
    """4x4 transform from one joint frame to the next (standard DH convention)."""
    ct, st = np.cos(theta), np.sin(theta)
    ca, sa = np.cos(alpha), np.sin(alpha)
    return np.array(
        [
            [ct, -st * ca, st * sa, a * ct],
            [st, ct * ca, -ct * sa, a * st],
            [0.0, sa, ca, d],
            [0.0, 0.0, 0.0, 1.0],
        ]
    )


class SerialArm:
    def __init__(self, joints: list[DHJoint], name: str = "arm"):
        if not joints:
            raise ValueError("An arm needs at least one joint")
        self.joints = tuple(joints)
        self.name = name
        self.lower = np.array([j.lower for j in joints])
        self.upper = np.array([j.upper for j in joints])

    @property
    def num_joints(self) -> int:
        return len(self.joints)

    def _check(self, q) -> np.ndarray:
        q = np.asarray(q, dtype=float)
        if q.shape != (self.num_joints,):
            raise ValueError(f"Expected {self.num_joints} joint angles, got shape {q.shape}")
        return q

    def within_limits(self, q) -> bool:
        q = self._check(q)
        return bool(np.all(q >= self.lower - 1e-12) and np.all(q <= self.upper + 1e-12))

    def frames(self, q) -> list[np.ndarray]:
        """4x4 pose of the base and of every joint frame, ending with the tool."""
        q = self._check(q)
        transforms = [np.eye(4)]
        for joint, theta in zip(self.joints, q):
            transforms.append(transforms[-1] @ dh_transform(joint.d, joint.a, joint.alpha, theta))
        return transforms

    def forward_kinematics(self, q) -> np.ndarray:
        """4x4 pose of the tool: rotation in the top-left 3x3, position in the last column."""
        return self.frames(q)[-1]

    def joint_positions(self, q) -> np.ndarray:
        """(num_joints + 1, 3) array of joint origins, for drawing the arm."""
        return np.array([T[:3, 3] for T in self.frames(q)])

    def jacobian(self, q) -> np.ndarray:
        """6 x N geometric Jacobian.

        Column i says how the tool moves (top 3 rows: linear velocity,
        bottom 3 rows: angular velocity) when joint i turns at 1 rad/s.
        """
        frames = self.frames(q)
        tool_position = frames[-1][:3, 3]
        J = np.zeros((6, self.num_joints))
        for i in range(self.num_joints):
            z = frames[i][:3, 2]  # axis joint i rotates about
            p = frames[i][:3, 3]
            J[:3, i] = np.cross(z, tool_position - p)
            J[3:, i] = z
        return J


def six_dof_arm() -> SerialArm:
    """A 6-joint arm with the dimensions of a common 5 kg-payload industrial cobot.

    Reach is about 0.85 m. Joint limits are +/- 2*pi like most cobots.
    """
    return SerialArm(
        [
            DHJoint(d=0.1625, a=0.0, alpha=np.pi / 2),
            DHJoint(d=0.0, a=-0.425, alpha=0.0),
            DHJoint(d=0.0, a=-0.3922, alpha=0.0),
            DHJoint(d=0.1333, a=0.0, alpha=np.pi / 2),
            DHJoint(d=0.0997, a=0.0, alpha=-np.pi / 2),
            DHJoint(d=0.0996, a=0.0, alpha=0.0),
        ],
        name="six_dof_cobot",
    )
