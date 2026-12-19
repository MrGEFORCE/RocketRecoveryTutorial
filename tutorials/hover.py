"""Altitude PID, gain sweeps and noise in one fixed-step model."""

import argparse

import matplotlib.pyplot as plt
import numpy as np
from simple_pid import PID


SWEEPS = {"kp": (0.02, 0.01), "ki": (0.01, 0.002), "kd": (0.1, 0.1)}


def simulate(kp=0.05, ki=0.0001, kd=0.2, *, flow=200, noise=False, seed=0,
             dt=0.05, steps=2000):
    pid = PID(kp, ki, kd, setpoint=1000, output_limits=(0, 1),
              differential_on_measurement=False, sample_time=None)
    rng = np.random.default_rng(seed)
    mass = 5001.0
    height = velocity = 0.0
    history = []
    for step in range(steps):
        throttle = pid(height, dt)
        force = 100_000 * throttle - mass * 9.82
        mass -= flow * throttle * dt
        if mass <= 0:
            break
        velocity += force / mass * dt
        height += velocity * dt
        if noise:
            height += rng.random() / 10
        history.append(((step + 1) * dt, height, velocity, throttle, mass))
    return np.asarray(history).reshape(-1, 5)


def cases(mode):
    if mode == "basic":
        yield "Basic", simulate(flow=20)
    elif mode == "noise":
        yield "Baseline", simulate()
        yield "Noise", simulate(noise=True)
    else:
        start, delta = SWEEPS[mode]
        for i in range(5):
            gain = start + i * delta
            yield f"{mode}={gain:g}", simulate(**{mode: gain})


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("mode", choices=["basic", "noise", *SWEEPS], nargs="?", default="basic")
    args = parser.parse_args()
    _, axes = plt.subplots(4, 1, sharex=True, figsize=(10, 8), layout="constrained")
    for name, data in cases(args.mode):
        for ax, values in zip(axes, data.T[1:]):
            ax.plot(data[:, 0], values, label=name)
    for ax, label in zip(axes, ["Height (m)", "Velocity (m/s)", "Throttle", "Mass (kg)"]):
        ax.set_ylabel(label)
    axes[0].legend()
    axes[-1].set_xlabel("Time (s)")
    plt.show()


if __name__ == "__main__":
    main()
