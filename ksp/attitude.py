"""Quaternion guidance in KSP's local (up, north, east) surface frame."""

import numpy as np
from scipy.spatial.transform import Rotation
from simple_pid import PID

from . import terminal

UP = np.array([1., 0., 0.])
NOSE = np.array([0., 1., 0.])
# Body order is pitch, roll, yaw. Rates and errors are in radians.
ANGLE_GAIN = np.array([0.85, 0.60, 0.85])
RATE_LIMIT = np.radians([28., 15., 28.])
RATE_GAIN = np.array([3., 2., 3.])
# Terminal pitch/yaw gains. Roll remains on the same controller.
TERMINAL_ANGLE_GAIN = np.array([terminal.ANGLE_GAIN, ANGLE_GAIN[1], terminal.ANGLE_GAIN])
TERMINAL_RATE_LIMIT = np.radians([42., 15., 42.])
TERMINAL_RATE_GAIN = np.array([terminal.RATE_GAIN, RATE_GAIN[1], terminal.RATE_GAIN])
ROLL_KI = 0.20
ROLL_TRIM_LIMIT = 0.10


def target_direction(velocity, final, altitude=None, nose=UP):
    """Surface-relative speed, resolved in up/north/east axes."""
    if final:
        return terminal.direction(velocity, nose)
    velocity = np.asarray(velocity, dtype=float)
    speed = np.linalg.norm(velocity)
    if speed < 0.1:
        return UP.copy()
    return Rotation.from_rotvec([0, np.radians(-10), 0]).apply(-velocity / speed)


def swing(start, end, fallback):
    """Shortest arc between unit vectors, with a repeatable 180-degree axis."""
    axis = np.cross(start, end)
    sine = np.linalg.norm(axis)
    cosine = np.dot(start, end)
    if sine < 1e-8:
        return Rotation.identity() if cosine > 0 else Rotation.from_rotvec(np.pi * fallback)
    return Rotation.from_rotvec(axis * (np.arctan2(sine, cosine) / sine))


class AttitudeController:
    def __init__(self):
        self.target = None
        self.terminal_weight = 0.
        self._trim = PID(0, ROLL_KI, 0, sample_time=None,
                         output_limits=(-ROLL_TRIM_LIMIT, ROLL_TRIM_LIMIT))
        self.roll_trim = 0.

    def update(self, quaternion, angular_velocity, direction, dt, *, final_altitude=None):
        """Return signed KSP inputs, body error and body rate in pitch/roll/yaw order."""
        current = Rotation.from_quat(quaternion)  # kRPC and SciPy both use xyzw
        if self.target is None:
            self.target = current
        # Parallel transport the previous target's transverse axes. This keeps
        # a roll reference even when the nose is pointing straight up.
        turn = swing(self.target.apply(NOSE), direction, self.target.apply([1., 0., 0.]))
        self.target = turn * self.target

        inverse = current.inv()
        relative = inverse * self.target
        # Separate nose pointing from twist, so a roll error cannot steer the nose.
        pointing = swing(NOSE, relative.apply(NOSE), np.array([1., 0., 0.]))
        twist = pointing.inv() * relative
        error = pointing.as_rotvec()
        error[1] = twist.as_rotvec()[1]
        rate = inverse.apply(angular_velocity)
        # Engage damping before the nose is vertical, even with large drift.
        if final_altitude is not None:
            requested = terminal.attitude_weight(final_altitude)
            self.terminal_weight += min(max(requested - self.terminal_weight, 0.),
                                        np.clip(dt, 0., 0.1) / 0.4)
        else:
            self.terminal_weight = 0.
        w = self.terminal_weight
        angle_gain = ANGLE_GAIN + w * (TERMINAL_ANGLE_GAIN - ANGLE_GAIN)
        rate_limit = RATE_LIMIT + w * (TERMINAL_RATE_LIMIT - RATE_LIMIT)
        rate_gain = RATE_GAIN + w * (TERMINAL_RATE_GAIN - RATE_GAIN)
        desired = np.clip(angle_gain * error, -rate_limit, rate_limit)
        # kRPC 0.5.4 AttitudeController negates both mathematical angular rates
        # when mapping to FlightCtrlState. Damping stays active at zero error.
        command = rate_gain * (rate - desired)
        # Integrate only residual twist after the pointing maneuver settles.
        # A zero setpoint and positive measurement give the KSP input sign.
        if abs(error[1]) > np.radians(15) or pointing.magnitude() > np.radians(20):
            self._trim.reset()
            self.roll_trim = 0.
        elif (abs(error[1]) < np.radians(8) and abs(rate[1]) < np.radians(1)
              and pointing.magnitude() < np.radians(8) and 0 < dt <= 0.2):
            self.roll_trim = self._trim(error[1], dt=dt)
        command[1] += self.roll_trim
        command = np.clip(command, -1., 1.)
        return command, error, rate
