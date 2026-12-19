"""Longitude correction for the saved eastbound B1040.7 Kerbin return."""

from math import acos, cos, degrees, exp, hypot, radians

PREVIOUS = -(36 + 1 / 60 + 59 / 3600)
TARGET = -39.10  # Independent west longitude, not tied to a marker vessel.
# 20261219T175840: raw prediction W36.90240, actual W37.56651.
# Interpolate the observed bias, but do not extrapolate it beyond this flight.
CAL_RAW = -36.90240464482577
CAL_ACTUAL = -37.56651
ALIGN_DEG = 6.
RESUME_DEG = 3.
WEST = (0., 0., -1.)
MIN_HEIGHT = 40_000
MAX_BURN = 12.


def longitude_distance(start, end, radius, latitude):
    delta = (end - start + 180) % 360 - 180
    return radians(delta) * radius * cos(radians(latitude))


def coast_distance(height, up, east, radius, gravity, rotation, acceleration):
    """Approximate eastward surface arc to 1 km, near the equator.

    Two-dimensional rotating Kerbin model. The exponential drag fit comes
    from simulations.air_resistance. Only differences between runs are used.
    """
    distance = 0.
    dt = 0.5
    for _ in range(1800):
        if height <= 1000:
            return distance
        r = radius + height
        speed = hypot(up, east)
        drag = 9.785e-4 * exp(-height / 5066.769) * speed
        if height < 26000 and speed > 1300:
            drag += .33 * acceleration / speed
        inertial = east + rotation * r
        radial = inertial**2 / r - gravity * (radius / r)**2 - drag * up
        tangent = -up * (east / r + 2 * rotation) - drag * east
        distance += dt * east * radius / r
        height += up * dt
        up += radial * dt
        east += tangent * dt
    return None


class KerbinCorrection:
    """One westward burn per run. Calibrate against the previous uncorrected save."""

    def __init__(self):
        self.done = False
        self.started = None
        self.bias = 0.
        self.remaining = None
        self.used = 0.

        self.paused = False
        self.report = dict(target_deg=TARGET, baseline_deg=PREVIOUS, pauses=0,
                           calibration_raw_deg=CAL_RAW, calibration_actual_deg=CAL_ACTUAL,
                           max_burn_s=MAX_BURN, reason="waiting", samples=[])

    def stop(self, reason, ut=None, longitude=None):
        self.done = True
        self.report["reason"] = reason
        if self.started is not None:
            self.report.update(cutoff_deg=longitude, cutoff_ut=ut, duration_s=ut-self.started,
                               delta_v_mps=self.used, remaining_east_m=self.remaining)

    def step(self, vessel, flight, height, velocity, nose, ut):
        if self.done:
            return None
        up, _, east = velocity
        angle = degrees(acos(max(-1., min(1., -float(nose[2])))))
        if self.started is None:
            if height < MIN_HEIGHT:
                return self.stop("altitude_limit")
            if east < 100:
                return self.stop("east_speed_limit")
            if up > 0:
                return None
            body = vessel.orbit.body
            if body.name != "Kerbin" or abs(flight.latitude) > 15:
                return self.stop("outside_scenario")
            self.radius = body.equatorial_radius
            self.latitude = flight.latitude
            self.gravity = body.surface_gravity
            self.rotation = body.rotational_speed
            if longitude_distance(flight.longitude, TARGET, self.radius, self.latitude) <= 0:
                return self.stop("past_target")
            if angle > ALIGN_DEG:
                return 0.

        longitude = flight.longitude
        mass = vessel.mass
        acceleration = vessel.available_thrust / mass
        if self.started is not None:
            self.used += max(0., ut - self.last_ut) * vessel.thrust / mass
        self.last_ut = ut
        if acceleration <= 0:
            return self.stop("no_thrust", ut, longitude)
        distance = coast_distance(height, up, east, self.radius, self.gravity,
                                  self.rotation, acceleration)
        if distance is None:
            return self.stop("prediction_failed", ut, longitude)
        if self.started is None:
            self.bias = longitude_distance(longitude, PREVIOUS, self.radius, self.latitude) - distance
            self.started = ut
            self.report.update(ignition_deg=longitude, ignition_ut=ut, reason="burning")
        arc = self.radius * cos(radians(self.latitude))
        raw = longitude + degrees((distance + self.bias) / arc)
        fraction = min(1., max(0., (PREVIOUS - raw) / (PREVIOUS - CAL_RAW)))
        predicted = raw + fraction * (CAL_ACTUAL - CAL_RAW)
        self.remaining = longitude_distance(TARGET, predicted, self.radius, self.latitude)
        if not self.paused and angle > ALIGN_DEG:
            self.paused = True
            self.report["pauses"] += 1
        elif self.paused and angle <= RESUME_DEG:
            self.paused = False
        self.report.update(raw_predicted_deg=raw, predicted_deg=predicted)
        self.report["samples"].append(dict(ut=ut, lon_deg=longitude, asl_m=height,
                                           east_mps=float(east), delta_v_mps=self.used,
                                           angle_deg=angle, paused=self.paused,
                                           raw_predicted_deg=raw, predicted_deg=predicted,
                                           remaining_east_m=self.remaining))
        if self.remaining <= 500:
            return self.stop("target_reached", ut, longitude)
        if height < MIN_HEIGHT:
            return self.stop("altitude_limit", ut, longitude)
        if east < 100:
            return self.stop("east_speed_limit", ut, longitude)
        if ut - self.started >= MAX_BURN:
            return self.stop("time_limit", ut, longitude)
        if self.paused:
            return 0.  # Remain in west-pointing attitude control until reacquired.
        # Reduce throttle near the target to avoid overshooting between RPC samples.
        return min(.33, max(.04, self.remaining / 30000.))


def braking_floor(altitude, descent, vertical_acceleration, gravity):
    """Minimum throttle when the original PID leaves too little stopping distance."""
    if descent <= 5 or vertical_acceleration <= 0:
        return 0.
    clearance = max(altitude - 14. - descent * .25, .1)
    required = (descent**2 - 5.**2) / (2 * clearance)
    if required < .7 * (.8 * vertical_acceleration - gravity):
        return 0.
    return min(.8, (gravity + required) / vertical_acceleration)
