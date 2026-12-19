import numpy as np
import matplotlib.pyplot as plt


def drag_force(h, v, m):
    return 9.785e-4 * v ** 2 * m * np.exp(-h / 5066.769)


def simulate():
    h_vessel = 70000
    v_vertical = 0
    v_horizontal = 2100
    m_vessel = 130e3
    dt = 0.2
    g = 9.82
    t = 0

    t_list = []
    theta_list = []
    v_norm_list = []
    v_vertical_list = []
    v_horizontal_list = []
    f_list = []
    h_list = []
    g_list = []

    while True:
        theta = np.arctan2(v_vertical, v_horizontal)
        v_norm = np.sqrt(v_vertical ** 2 + v_horizontal ** 2)
        f = drag_force(h_vessel, v_norm, m_vessel)
        v_vertical = v_vertical + (g - f * np.sin(theta) / m_vessel) * dt
        v_horizontal = v_horizontal - f * np.cos(theta) / m_vessel * dt
        h_vessel = h_vessel - v_vertical * dt
        t += dt

        theta_list.append(theta * 180 / np.pi)
        v_norm_list.append(v_norm)
        f_list.append(f)
        h_list.append(h_vessel)
        v_horizontal_list.append(v_horizontal)
        v_vertical_list.append(v_vertical)
        t_list.append(t)
        g_list.append(f / m_vessel / g)

        if h_vessel < 0:
            break

    return tuple(map(np.asarray, (t_list, theta_list, v_norm_list, v_horizontal_list,
                                  v_vertical_list, h_list, f_list, g_list)))


def main():
    t_list, theta_list, v_norm_list, v_horizontal_list, v_vertical_list, h_list, f_list, g_list = simulate()
    plt.figure(0)
    plt.plot(t_list, theta_list)
    plt.title('theta')

    plt.figure(1)
    plt.plot(t_list, v_norm_list)
    plt.plot(t_list, v_horizontal_list)
    plt.plot(t_list, v_vertical_list)
    plt.legend(['v', 'v horizontal', 'v vertical'])

    plt.figure(2)
    plt.plot(t_list, h_list)
    plt.title('height')

    fig = plt.figure(3)
    ax = fig.add_subplot(1, 1, 1)
    h1 = ax.plot(t_list, f_list)
    ax.set_ylabel('f')
    ax.set_title("force and G force")

    ax2 = ax.twinx()
    h2, = ax2.plot(t_list, g_list)
    ax2.set_ylabel('G force')

    plt.show()


if __name__ == "__main__":
    main()
