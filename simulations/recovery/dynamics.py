"""Near-equatorial Kerbin model. SI units, down/east positive, nose tilt west positive."""

from dataclasses import dataclass
import numpy as np


@dataclass
class State:
    asl: np.ndarray
    distance: np.ndarray
    down: np.ndarray
    east: np.ndarray
    mass: np.ndarray
    tilt: np.ndarray


class Model:
    def __init__(self, f):
        self.f = f
        if not np.any(f.down > 0):
            raise ValueError("Not a descending flight.")
        self.gravity = f.meta["gravity_mps2"]
        self.spin = 2 * np.pi / 21549.425
        # Resolve measured net aerodynamic force along and across retrograde.
        # No separate drag/lift addition. Interpolate effective area vs speed.
        valid = (f.q_pa > 200) & (f.speed > 10) & (f.east > 0)
        if valid.sum() < 10:
            raise ValueError("Not enough aerodynamic data.")
        idx = np.flatnonzero(valid)
        idx = idx[np.argsort(f.speed[idx])]
        self.speeds = f.speed[idx]
        self.axial = ((f.aero_up_n * f.down - f.aero_east_n * f.east)[idx]
                      / (f.speed[idx] * f.q_pa[idx]))
        self.side = ((f.aero_up_n * f.east + f.aero_east_n * f.down)[idx]
                     / (f.speed[idx] * f.q_pa[idx]))
        self.offset = (np.arctan2(f.east, f.down) - f.tilt)[idx]
        self.heights = np.argsort(f.asl_m)
        self.terrain_idx = np.argsort(f.distance)
        # Approximate the empirical damping toward retrograde from the recorded
        # attitude rate. Fit only the portion before the 50 m/s reference step.
        diff = np.arctan2(f.east, f.down) - f.tilt
        fit = (f.east > 55) & (np.abs(diff) > np.radians(1))
        if fit.sum() < 10:
            raise ValueError("Cannot fit the pitch response on this trajectory.")
        gain = f.meta["attitude"]["ANGLE_GAIN"][2]
        rate = np.gradient(f.tilt, f.t)
        pull = (rate[fit] - gain * (f.target - f.tilt)[fit]) / diff[fit]
        self.pull = np.clip(np.median(pull / np.minimum(f.speed[fit] / 290, 1)), 0, 3)

    def initial(self, count):
        f = self.f
        return State(*(np.full(count, v, dtype=float) for v in
                       (f.asl_m[0], 0, f.down[0], f.east[0], f.mass_kg[0], f.tilt[0])))

    def agl(self, s):
        idx = self.terrain_idx
        return s.asl - np.interp(s.distance, self.f.distance[idx], self.f.terrain[idx])

    def at_height(self, asl, field):
        idx = self.heights
        return np.interp(asl, self.f.asl_m[idx], field[idx])

    def aero(self, s):
        speed = np.hypot(s.down, s.east)
        flow = np.arctan2(s.east, s.down)
        area = np.interp(speed, self.speeds, self.axial)
        normal = np.interp(speed, self.speeds, self.side)
        ref = np.interp(speed, self.speeds, self.offset)
        scale = np.clip((flow - s.tilt) / np.where(np.abs(ref) < .02, .02, ref), -2, 2)
        q = .5 * self.at_height(s.asl, self.f.density_kg_m3) * speed**2
        return (q * (area * np.cos(flow) + normal * scale * np.sin(flow)),
                q * (-area * np.sin(flow) + normal * scale * np.cos(flow)))

    def advance(self, s, dt, thrust, aero, flow_rate):
        up_force, east_force = aero
        r = self.f.radius + s.asl
        gravity = self.gravity * (self.f.radius / r)**2
        vertical = (thrust * np.cos(s.tilt) + up_force) / s.mass
        lateral = (-thrust * np.sin(s.tilt) + east_force) / s.mass
        dd = gravity - (s.east + self.spin * r)**2 / r - vertical
        de = s.down * (s.east / r + 2 * self.spin) + lateral
        s.down += dd * dt
        s.east += de * dt
        s.asl -= s.down * dt
        s.distance += s.east * dt * self.f.radius / r
        s.mass -= flow_rate * dt

    def replay(self, measured_forces=False):
        """Fixed measured attitude and thrust. Optionally replace modeled air forces."""
        f = self.f
        s = self.initial(1)
        rows = []
        for i, t in enumerate(f.t):
            rows.append((self.agl(s)[0], s.down[0], s.east[0], s.mass[0]))
            if i == len(f.t) - 1:
                break
            dt = f.t[i+1] - t
            s.tilt[:] = f.tilt[i]
            thrust = f.thrust_n[i+1]
            if measured_forces:
                aero = f.aero_up_n[i], f.aero_east_n[i]
                flow = (f.mass_kg[i] - f.mass_kg[i+1]) / dt
            else:
                aero = self.aero(s)
                flow = thrust / (9.80665 * f.isp_s[i])
            self.advance(s, dt, thrust, aero, flow)
        return np.array(rows)
