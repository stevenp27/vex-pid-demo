"""
VEX PID Demo — discrete PID controller with anti-windup.
Tracks last P/I/D contributions for graphing.
"""

from .constants import INTEG_LIMIT, clamp


class PIDController:
    """Discrete PID with anti-windup. Tracks last P/I/D contributions for graphing."""

    def __init__(self) -> None:
        self.reset()

    def reset(self) -> None:
        self.integral   = 0.0
        self.prev_error = 0.0
        self.last_p     = 0.0
        self.last_i     = 0.0
        self.last_d     = 0.0

    def update(self, error: float, dt: float,
               kp: float, ki: float, kd: float) -> float:
        self.integral = clamp(self.integral + error * dt,
                              -INTEG_LIMIT, INTEG_LIMIT)
        deriv = (error - self.prev_error) / dt if dt > 1e-9 else 0.0
        self.prev_error = error
        self.last_p = kp * error
        self.last_i = ki * self.integral
        self.last_d = kd * deriv
        return self.last_p + self.last_i + self.last_d
