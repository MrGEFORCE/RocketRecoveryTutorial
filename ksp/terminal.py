"""Final approach laws in local up/north/east axes, shared with the 2D bench."""

import numpy as np

GATE = 1850.
BREAK_HEIGHT = 150.
SLOPE = .35
TOUCH_SPEED = 2.
LANDING_HEIGHT = 15.
DECEL = 40.
SPEED_GAIN = 1.5
LATERAL_SCALE = 8.
LEAD = .2
GIMBAL = .65
GIMBAL_HEIGHT = 400.
ANGLE_GAIN = 1.3
RATE_GAIN = 12.


def attitude_weight(h):
    return np.clip((450. - h) / 100., 0., 1.)


def profile(h, slope=SLOPE, knee=BREAK_HEIGHT):
    """Continuous descent speed reference and feedforward deceleration."""
    low = TOUCH_SPEED + slope * np.maximum(h - LANDING_HEIGHT, 0.)
    join = TOUCH_SPEED + slope * (knee - LANDING_HEIGHT)
    high = np.sqrt(join**2 + 2 * DECEL * np.maximum(h - knee, 0.))
    return np.where(h > knee, high, low), np.where(h > knee, DECEL, slope * low)


def speed_throttle(h, down, vertical, gravity, slope=SLOPE, knee=BREAK_HEIGHT):
    target, decel = profile(h, slope, knee)
    # Gravity compensation plus speed feedback. Taper feedforward at high
    # speed, where aerodynamic drag is still significant.
    demand = gravity + decel * np.clip(1.3 - down / 400., .55, 1.) + SPEED_GAIN * (down - target)
    return np.clip(demand / np.maximum(vertical, 1.), 0., .8)


def reserve(h, down, vertical, gravity):
    # Ramp protective braking in gradually instead of repeatedly switching
    # between zero and the full required deceleration at a hard threshold.
    required = (down**2 - 25.) / (2 * np.maximum(h - 14. - down*.25, .1))
    margin = np.maximum(.8 * vertical - gravity, .1)
    weight = np.clip((required / margin - .70) / .30, 0., 1.)
    floor = weight * (gravity + required) / np.maximum(vertical, 1.)
    return np.where((down > 5) & (vertical > 0), np.clip(floor, 0., .8), 0.)


def throttle_limit(h):
    return .8 - .45 * np.clip((h - 1550.) / (GATE - 1550.), 0., 1.)


def lateral_ratio(speed, down, nose_ratio, scale=LATERAL_SCALE, lead=LEAD):
    """Desired horizontal/vertical thrust ratio on one axis."""
    return -(1 + lead) * speed / (np.maximum(down, 0.) * .70 + scale) - lead * nose_ratio


def direction(velocity, nose):
    ratios = lateral_ratio(np.asarray(velocity[1:]), -velocity[0], nose[1:] / max(nose[0], .5))
    ratios /= max(1., np.linalg.norm(ratios) / np.tan(np.radians(48)))
    target = np.array([1., *ratios])
    return target / np.linalg.norm(target)
