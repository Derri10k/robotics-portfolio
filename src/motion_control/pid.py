"""PID control: compare where a joint SHOULD be with where it IS, and push to fix it.

    error = desired position - actual position

    P (proportional): push harder the bigger the error is right now.
    I (integral):     push harder if the error has been there a long time
                      (fixes small errors that P alone leaves behind).
    D (derivative):   push against the error's rate of change, like a
                      shock absorber, so the joint doesn't wobble.

    torque = kp * error + ki * (sum of error over time) + kd * (rate of change of error)
"""
import numpy as np


class PIDController:
    """A PID controller for one or more joints at once (one value per joint)."""

    def __init__(self, kp, ki, kd, output_limit=None):
        self.kp = np.asarray(kp, dtype=float)
        self.ki = np.asarray(ki, dtype=float)
        self.kd = np.asarray(kd, dtype=float)
        self.output_limit = None if output_limit is None else np.asarray(output_limit, dtype=float)
        self.integral = 0.0

    def reset(self):
        """Forget the accumulated integral (use before starting a new motion)."""
        self.integral = 0.0

    def update(self, error, error_rate, dt: float) -> np.ndarray:
        """Return the torque command.

        error:      desired position - actual position
        error_rate: desired velocity - actual velocity (how fast the error changes)
        dt:         time since the last update, in seconds
        """
        error = np.asarray(error, dtype=float)
        error_rate = np.asarray(error_rate, dtype=float)

        new_integral = self.integral + error * dt
        output = self.kp * error + self.ki * new_integral + self.kd * error_rate

        if self.output_limit is not None:
            clipped = np.clip(output, -self.output_limit, self.output_limit)
            # Anti-windup: only keep integrating while the motor isn't maxed out.
            # Otherwise the integral grows huge and causes a big overshoot later.
            saturated = clipped != output
            self.integral = np.where(saturated, self.integral, new_integral)
            return clipped

        self.integral = new_integral
        return output
