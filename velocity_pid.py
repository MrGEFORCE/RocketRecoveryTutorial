"""Vertical descent controller shared by KSP and the fixed-step model."""

from dataclasses import dataclass, field


@dataclass
class VelocityPID:
    kp: float = 0.01
    ki: float = 0.0
    kd: float = 0.03
    lower: float = 0.0
    upper: float = 0.8
    integral: float = field(default=0.0, init=False)

    def update(self, error, closing_speed, dt):
        """Pass target altitude minus altitude and negative vertical velocity."""
        if dt <= 0:
            raise ValueError("dt must be positive")
        integral = self.integral + error * self.ki * dt
        self.integral = min(self.upper, max(self.lower, integral))
        throttle = self.kp * error + self.integral + self.kd * closing_speed
        return min(self.upper, max(self.lower, throttle))
