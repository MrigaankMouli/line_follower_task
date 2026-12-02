"""Steering control with proportional and derivative terms."""


class PIDController:
    """Turn toward a signed heading error, using one update per detected frame."""

    def __init__(self, kp: float, kd: float):
        self.kp = kp
        self.kd = kd
        self.last_error: float | None = None

    def reset(self) -> None:
        self.last_error = None

    def update(self, error: float) -> float:
        derivative = 0.0 if self.last_error is None else error - self.last_error
        self.last_error = error
        return self.kp * error + self.kd * derivative
