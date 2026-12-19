"""Offline-only control policies for a vectorized batch of Kerbin descents."""

from dataclasses import dataclass
from itertools import product
import numpy as np


@dataclass(frozen=True)
class Case:
    mode: str
    gate_m: float
    limit: float
    gain: float
    bias_deg: float


def cases():
    yield Case("legacy_asl", 1000, .8, .85, -10)
    for gate in range(850, 1301, 25):
        yield Case("legacy_agl", gate, .8, .85, -10)
        for cap, gain, bias in product((.8, .9), (.85, 1.3, 1.65), (-6, 0, 6, 12)):
            yield Case("profile", gate, cap, gain, bias)


def run(model, batch, dt=.02, delay=.06, aero_scale=1., response=1.):
    """Simulate through first 14 m crossing. A non-crossing is never a success."""
    n = len(batch)
    s = model.initial(n)
    gate, cap, gain, bias = np.array([(c.gate_m, c.limit, c.gain, c.bias_deg)
                                     for c in batch]).T
    asl = np.array([c.mode == "legacy_asl" for c in batch])
    profile = np.array([c.mode == "profile" for c in batch])
    final = np.zeros(n, bool)
    active = np.ones(n, bool)
    fast = np.zeros(n)
    first = np.full(n, np.nan)
    pending = np.zeros((round(delay/dt), n))
    tilt = s.tilt
    history = []
    f = model.f
    stop = f.meta["terminal"]["cutoff_agl_m"]
    dry = f.meta["dry_mass_kg"]
    results = [None] * n
    for tick in range(round(28 / dt)):
        h = model.agl(s)
        v, u = s.down, s.east
        reached = h <= stop
        exhausted = s.mass <= dry
        expired = tick == round(28 / dt) - 1
        ending = active & (reached | exhausted | expired)
        for i in np.flatnonzero(ending):
            results[i] = dict(
                outcome="dry" if exhausted[i] else "gate" if reached[i] else "timeout",
                ignition_agl_m=first[i], seconds=tick * dt, agl_m=h[i],
                down_mps=v[i], east_mps=u[i], tilt_deg=np.degrees(tilt[i]),
                fuel_kg=f.mass_kg[0] - s.mass[i], east_m=s.distance[i])
        active &= ~ending
        if active[0] or ending[0]:
            history.append([tick*dt, h[0], v[0], u[0], s.mass[0], np.degrees(tilt[0])])
        if not active.any():
            break

        final |= np.where(asl, s.asl, h) <= gate
        available = model.at_height(s.asl, f.available_n)
        gravity = model.gravity
        vertical = available * np.cos(tilt) / s.mass
        gap = np.maximum(h - stop, .1)
        # Existing velocity PID and emergency floor, evaluated in parallel.
        params = f.meta.get("throttle_pid", {"kp": .01, "kd": .03})
        pid = params["kp"] * (f.meta["terminal"].get("target_agl_m", 13.) - h) + params["kd"] * v
        required = (v*v - 25) / (2 * np.maximum(gap - v*.25, .1))
        guard = (v > 5) & (vertical > 0) & (required >= .7 * (.8*vertical - gravity))
        floor = np.where(guard, (gravity + required) / np.maximum(vertical, .01), 0.)
        legacy = np.maximum(pid, floor)
        # Experimental: track a constant-deceleration envelope, then taper the
        # target tilt as lateral speed falls. No changes to the live controller.
        decel = np.maximum(v*v - 3**2, 0) / (2 * np.maximum(gap - v*delay, .2))
        decel = np.where(v < 3, (v-3)*1.5, decel)
        up, east = model.aero(s)
        up *= aero_scale
        east *= aero_scale
        schedule = (gravity + decel - up/s.mass) / np.maximum(vertical, .1)
        cmd = np.where(final, np.clip(np.where(profile, schedule, legacy), 0, cap), 0.)
        if len(pending):
            slot = tick % len(pending)
            applied = pending[slot].copy()
            pending[slot] = cmd
        else:
            applied = cmd
        first = np.where(np.isnan(first) & (applied > .01), h, first)
        thrust = available * applied
        flow = thrust / (9.80665 * model.at_height(s.asl, f.isp_s))

        retro = np.arctan2(u, np.maximum(v, .01))
        low = np.clip((350 - h)/170, 0, 1)
        target = np.where(final & (np.abs(u) <= 50),
                          np.arctan2(u, np.maximum(v, 2 + 8*low)), retro - np.radians(10))
        # Fade lateral bias at low speed and aim upright over the last 60 m.
        approach = np.arctan2(u, np.maximum(v, 12)) + np.radians(bias)*np.clip(u/60, -1, 1)
        target = np.where(profile & final, approach * np.clip(gap/60, 0, 1), target)
        verticality = np.clip((25 - np.abs(np.degrees(target))) / 10, 0, 1)
        fast += np.clip(final * low * verticality - fast, 0, dt/.4)
        k = np.where(profile & final, gain, .85 + .8*fast)
        limit = np.radians(np.where(profile & final, 42, 28 + 14*fast))
        pull = model.pull * np.minimum(np.hypot(v, u) / 290, 1)
        rate = np.clip(k * (target - tilt) + pull * (retro - tilt), -limit, limit)
        step = dt * active
        model.advance(s, step, thrust, (up, east), flow)
        s.tilt += response * rate * step
    return results, np.array(history)
