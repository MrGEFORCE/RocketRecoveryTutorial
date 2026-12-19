import unittest

import numpy as np

from simulations import descent, landing_3d
from tutorials import hover
from velocity_pid import VelocityPID


class Models(unittest.TestCase):
    def test_descent(self):
        dt, heights, _, throttle, fuel = descent.simulate()
        self.assertEqual(dt * len(heights), 13.25)
        self.assertAlmostEqual(heights[-1], 0.03651922)
        self.assertAlmostEqual(fuel, 6840.20247745)
        self.assertTrue(np.all((0 <= throttle) & (throttle <= 0.8)))

    def test_velocity_feedback(self):
        pid = VelocityPID()
        self.assertAlmostEqual(pid.update(-10, 20, 0.05), 0.5)
        self.assertEqual(pid.update(-100, 0, 0.05), 0)
        self.assertEqual(pid.update(0, 100, 0.05), 0.8)

    def test_sweeps(self):
        for mode, height in [('kp', 1000.569301), ('ki', 1000.079923), ('kd', 1017.952141)]:
            with self.subTest(mode=mode):
                runs = list(hover.cases(mode))
                self.assertEqual(len(runs), 5)
                self.assertAlmostEqual(runs[-1][1][-1, 1], height, places=5)

    def test_mass_flow(self):
        self.assertEqual(hover.simulate(flow=20, steps=1)[0, -1], 5000)

    def test_noise(self):
        normal, noisy = list(hover.cases("noise"))
        np.testing.assert_array_equal(noisy[1], hover.simulate(noise=True))
        self.assertFalse(np.array_equal(normal[1], noisy[1]))

    def test_trajectory(self):
        trace, split = landing_3d.simulate()
        self.assertAlmostEqual(split * 0.02, 64.84)
        self.assertLessEqual(np.linalg.norm(trace[split, :2]), 1)
        self.assertLessEqual(abs(trace[-1, 2] - 100), 1)
        with self.assertRaises(RuntimeError):
            landing_3d.simulate(max_steps=1)

    def test_drag(self):
        from simulations.air_resistance import simulate
        time, _, _, _, _, height, _, _ = simulate()
        self.assertAlmostEqual(time[-1], 178.6)
        self.assertLess(height[-1], 0)
        self.assertGreaterEqual(height[-2], 0)
