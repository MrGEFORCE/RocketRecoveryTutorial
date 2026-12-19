"""Two stages: center over the target, then descend to 100 m."""

import matplotlib.pyplot as plt
import numpy as np
from simple_pid import PID


def simulate(dt=0.02, max_steps=12000):
    position = np.array([200., 500., 0.])
    velocity = np.zeros(3)
    # The old integrator accumulated Ki * Kp * error. Preserve the effective gains.
    lateral = [PID(0.8, 0.0008, 2, output_limits=(-20, 20), sample_time=None)
               for _ in range(2)]
    altitude = PID(0.06, 0.0012, 0.08, setpoint=120, output_limits=(0, 1),
                   sample_time=None)
    trace = [position.copy()]
    transition = None
    for step in range(max_steps):
        if transition is None:
            if np.linalg.norm(position[:2]) <= 1 and np.linalg.norm(velocity[:2]) <= 0.1:
                transition = step
                altitude.setpoint = 100
                altitude.tunings = (0.5, 0, 2)
        elif abs(position[2] - 100) <= 1:
            return np.array(trace), transition

        thrust_acc = 100_000 / 5_000 * altitude(position[2], dt)
        direction = np.zeros(3)
        if transition is None:
            angles = [pid(position[i], dt) for i, pid in enumerate(lateral)]
            direction[:2] = np.sin(np.radians(angles))
        direction[2] = np.sqrt(1 - direction[:2] @ direction[:2])
        velocity += (direction * thrust_acc - [0, 0, 9.82]) * dt
        position += velocity * dt
        trace.append(position.copy())
    raise RuntimeError("Trajectory did not converge within max_steps")


def main():
    dt = 0.02
    trace, split = simulate(dt)
    print(f"Centered at {split * dt:.2f}s, finished at {(len(trace)-1) * dt:.2f}s")
    fig = plt.figure(figsize=(11, 5), layout="constrained")
    ax = fig.add_subplot(121, projection="3d")
    ax.plot(*trace.T)
    ax.set(xlabel="x (m)", ylabel="y (m)", zlabel="z (m)")
    altitude = fig.add_subplot(122)
    altitude.plot(np.arange(len(trace)) * dt, trace[:, 2])
    altitude.axvline(split * dt, linestyle="--", color="grey")
    altitude.set(xlabel="Time (s)", ylabel="Altitude (m)")
    plt.show()


if __name__ == "__main__":
    main()
