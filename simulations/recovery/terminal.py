"""Second-order lateral response check for the latest landing controller."""

from pathlib import Path

import numpy as np
from ksp import terminal as law
from .dynamics import Model
from .telemetry import Flight, LOGS, OUTPUTS


def run(model, scale=law.LATERAL_SCALE, lead=law.LEAD, gain=law.ANGLE_GAIN, rate=law.RATE_GAIN,
        knee=law.BREAK_HEIGHT, slope=law.SLOPE, response=1., drag=1., gimbal=law.GIMBAL, delay=.06,
        legacy=False):
    dt = .02
    n = np.broadcast(scale, lead, gain, rate, knee, slope, response, drag, gimbal).size
    s = model.initial(n)
    f = model.f
    omega = np.full(n, (f.tilt[4]-f.tilt[0])/(f.t[4]-f.t[0]))
    pending = np.zeros((max(1, round(delay/dt)), n))
    commands = np.zeros_like(pending)
    active = np.ones(n, bool)
    history = []
    fast = np.zeros(n)
    final = np.zeros(n, bool)
    for tick in range(1500):
        h = model.agl(s)
        v, u, tilt = s.down, s.east, s.tilt
        engine = model.at_height(s.asl, f.available_n)
        vertical = engine * np.cos(tilt) / s.mass
        final |= h <= (1100 if legacy else law.GATE)
        req = (v*v - 25) / (2 * np.maximum(h-14-v*.25, .1))
        guard = (v > 5) & (req >= .7 * (.8*vertical-model.gravity))
        floor = np.where(guard, (model.gravity+req)/np.maximum(vertical,.1), 0.)
        retro = np.arctan2(u, np.maximum(v, .01))
        target = retro - np.radians(10)
        if legacy:
            pid = .01*(13-h)+.03*v
            target = np.where(final & (np.abs(u)<=50), np.arctan2(u, np.maximum(v, 10)),target)
            fast += np.clip(final*np.clip((350-h)/170,0,1)*np.clip((25-np.abs(np.degrees(target)))/10,0,1)-fast,0,dt/.4)
            k = .85+.8*fast
            d = 3.+2*fast
            g = .2
        else:
            floor = law.reserve(h,v,vertical,model.gravity)
            pid = law.speed_throttle(h,v,vertical,model.gravity,slope,knee)
            ratio = law.lateral_ratio(u,v,-np.tan(tilt),scale,lead)
            target = np.where(final, np.clip(np.arctan(-ratio), -np.radians(48),np.radians(48)),target)
            weight = law.attitude_weight(h)
            k = .85 + weight * (gain - .85)
            d = 3 + weight * (rate - 3)
            g = np.where(h<law.GIMBAL_HEIGHT,gimbal,.2)
        throttle = np.where(final, np.clip(np.maximum(pid, floor),0,.8 if legacy else law.throttle_limit(h)),0.)
        limit = np.radians(28 + 14 * (fast if legacy else weight))
        cmd = np.clip(d * (np.clip(k * (target - tilt), -limit, limit) - omega), -1, 1)
        slot = tick % len(pending)
        applied = pending[slot].copy()
        torque = commands[slot].copy()
        pending[slot] = throttle
        commands[slot] = cmd
        history.append(np.stack((h,v,u,np.degrees(tilt),np.degrees(omega),applied,
                                 s.mass-f.meta["dry_mass_kg"],np.degrees(target))))
        active &= (h>15) & (s.mass>f.meta["dry_mass_kg"])
        if not active.any():
            break
        speed = np.hypot(v,u)
        pressure = .5*model.at_height(s.asl,f.density_kg_m3)*speed**2
        up,east = model.aero(s)
        # Approximate weathercock moment, RCS + gimbal authority and rate damping.
        accel = (.03 + .43*applied*g/.2)*response
        weather = np.minimum(pressure / 20000.,1.)*3.8
        alpha = (accel+.006*pressure/1000.)*torque + weather*np.sin(retro-tilt) - .2*omega
        thrust = engine * applied
        step = dt*active
        model.advance(s,step,thrust,(up*drag,east*drag),thrust/(9.80665*model.at_height(s.asl,f.isp_s)))
        omega += alpha*step
        s.tilt += omega*step
    return np.array(history)

def compare(path):
    model = Model(Flight(path))
    out = OUTPUTS / model.f.path.stem
    out.mkdir(exist_ok=True, parents=True)
    print("Scenario     Time   Height    Down   East   Tilt    Mass above dry")
    for name, settings in [
        ("old", dict(legacy=True)),
        ("nominal", {}),
        ("slow", dict(response=.65, drag=.9, delay=.10)),
        ("fast", dict(response=1.5, drag=1.1, delay=.04)),
    ]:
        data = run(model, **settings)[:, :, 0]
        times = np.arange(len(data)) * .02
        np.savetxt(out / f"terminal_{name}.csv", np.column_stack((times, data)),
                   delimiter=",", fmt="%.6f",
                   header="time_s,agl_m,down_mps,east_mps,tilt_deg,rate_deg_s,throttle,above_dry_kg,target_deg",
                   comments="")
        for level in (100, 50, 30, 15):
            i = np.argmin(abs(data[:, 0] - level))
            print(f"{name:10s} {times[i]:6.2f}", *(f"{data[i,j]:7.2f}" for j in (0,1,2,3,6)))
        if data[-1,0] > 15 or data[-1,6] <= 0:
            print("Stopped early: time or mass limit.")
    print(out)


if __name__ == "__main__":
    import argparse

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("csv", type=Path, nargs="?")
    path = parser.parse_args().csv or max(LOGS.glob("recovery_*.csv"), default=None)
    if path is None:
        parser.error("Supply a recovery CSV with matching JSON.")
    compare(path)
