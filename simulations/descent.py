import numpy as np
import matplotlib.pyplot as plt
from velocity_pid import VelocityPID


def simulate():
    mass = 80e3  # 80t
    mass0 = mass
    mass_min = mass0 - 21.6e3
    g = 9.82
    v = -150
    h = 1000
    alpha = -0.3237e3 * 7
    dt = 0.05
    target = 0
    simu_limits = 2000
    max_thrust = 7e6
    controller = VelocityPID()
    times = 0

    h_array = np.ndarray([simu_limits], dtype=float)
    v_array = np.ndarray([simu_limits], dtype=float)
    ctrl_array = np.ndarray([simu_limits], dtype=float)

    while abs(target - h) > 0.2 and -v > 0.1:
        ctrl = controller.update(target - h, -v, dt)

        F = - mass * g + ctrl * max_thrust
        mass += alpha * ctrl * dt
        acc = F / mass
        v += acc * dt
        h += v * dt

        h_array[times] = h
        v_array[times] = v
        ctrl_array[times] = ctrl

        if mass < mass_min:
            print("fuel used up")
            break

        times += 1
        if times >= simu_limits:
            print("simulation steps exceed")
            break

        if h < 0:
            print("touch the ground, h:", h, " v:", v)
            break

    return dt, h_array[:times], v_array[:times], ctrl_array[:times], mass0 - mass


def main():
    dt, heights, velocities, controls, fuel = simulate()
    times = len(heights)
    print("simu steps:", times)
    print("time consume:", times * dt, "s")
    print("mass consume:", fuel / 1e3, "t")
    _, axes = plt.subplots(3, 1, sharex=True, layout="constrained")
    for ax, values, label in zip(axes, [heights, velocities, controls],
                                 ["Height (m)", "Velocity (m/s)", "Throttle"]):
        ax.plot(np.arange(1, times + 1) * dt, values)
        ax.set_ylabel(label)
    axes[-1].set_xlabel("Time (s)")
    plt.show()


if __name__ == "__main__":
    main()
