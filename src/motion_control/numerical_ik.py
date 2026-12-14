"""Numerical inverse kinematics for any serial arm.

For a 2-link arm we could solve IK with a formula. For a 6-joint arm in 3D
that gets very hard, so real robot software does it numerically:

    1. Guess some joint angles.
    2. Measure how far the tool is from the target (position AND orientation).
    3. Use the Jacobian to work out which small joint change reduces that gap.
    4. Repeat until the gap is tiny.

We use "damped least squares" (also called Levenberg-Marquardt). The damping
keeps the steps sensible near singularities: poses where the arm is stretched
out or folded and some directions become impossible to move in.
"""

from dataclasses import dataclass

import numpy as np

from motion_control.serial_arm import SerialArm


@dataclass(frozen=True)
class IKResult:
    success: bool
    q: np.ndarray
    iterations: int
    position_error: float  # metres
    orientation_error: float  # radians
    attempts: int


def pose_error(current: np.ndarray, target: np.ndarray) -> np.ndarray:
    """6-vector: position difference, then the rotation needed (axis * angle) to fix orientation."""
    dp = target[:3, 3] - current[:3, 3]
    R_err = target[:3, :3] @ current[:3, :3].T
    cos_angle = np.clip((np.trace(R_err) - 1) / 2, -1.0, 1.0)
    angle = np.arccos(cos_angle)
    if angle < 1e-9:
        dr = np.zeros(3)
    elif np.pi - angle < 1e-6:
        # 180-degree case: pick the axis from the largest diagonal entry
        k = int(np.argmax(np.diag(R_err)))
        axis = R_err[:, k] + np.eye(3)[:, k]
        dr = np.pi * axis / np.linalg.norm(axis)
    else:
        axis = np.array([R_err[2, 1] - R_err[1, 2], R_err[0, 2] - R_err[2, 0], R_err[1, 0] - R_err[0, 1]])
        dr = angle * axis / (2 * np.sin(angle))
    return np.concatenate([dp, dr])


def solve_ik(
    arm: SerialArm,
    target: np.ndarray,
    initial_guess=None,
    position_tolerance: float = 1e-4,
    orientation_tolerance: float = 1e-3,
    max_iterations: int = 200,
    damping: float = 0.05,
    restarts: int = 10,
    seed: int | None = 0,
) -> IKResult:
    """Find joint angles that put the tool at the 4x4 target pose.

    Tries the initial guess first, then random restarts if that gets stuck.
    """
    rng = np.random.default_rng(seed)
    best = None
    total_iterations = 0
    for attempt in range(restarts + 1):
        if attempt == 0 and initial_guess is not None:
            q = np.array(initial_guess, dtype=float)
        else:
            q = rng.uniform(np.maximum(arm.lower, -np.pi), np.minimum(arm.upper, np.pi))

        for _ in range(max_iterations):
            total_iterations += 1
            err = pose_error(arm.forward_kinematics(q), target)
            pos_err, rot_err = np.linalg.norm(err[:3]), np.linalg.norm(err[3:])
            if pos_err < position_tolerance and rot_err < orientation_tolerance:
                return IKResult(True, q, total_iterations, pos_err, rot_err, attempt + 1)
            J = arm.jacobian(q)
            # Damped least squares step: dq = J^T (J J^T + lambda^2 I)^-1 * error
            step = J.T @ np.linalg.solve(J @ J.T + damping**2 * np.eye(6), err)
            q = np.clip(q + step, arm.lower, arm.upper)

        if best is None or pos_err + rot_err < best.position_error + best.orientation_error:
            best = IKResult(False, q, total_iterations, pos_err, rot_err, attempt + 1)
    return best
