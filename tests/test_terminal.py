import unittest

import numpy as np
from scipy.spatial.transform import Rotation
from ksp import terminal
from ksp.attitude import AttitudeController, NOSE, UP, target_direction


def reversal(altitude, accel, down):
    """At zero lateral speed, the nose still leans 12 degrees north.
    Fixed vertical speed, 9.82 m/s² thrust acceleration and independent axes.
    """
    ctrl = AttitudeController()
    dt = .02
    rotation = Rotation.from_euler("z", -78, degrees=True)
    omega = np.zeros(3)
    lateral = 0.
    speed, tilt = [], []
    for _ in range(round(6 / dt)):
        direction = target_direction((-down, lateral, 0.), True, altitude)
        u, _, _ = ctrl.update(rotation.as_quat(), rotation.apply(omega), direction, dt,
                              final_altitude=altitude)
        omega -= accel * u * dt
        rotation = rotation * Rotation.from_rotvec(omega * dt)
        north = rotation.apply(NOSE)[1]
        lateral += 9.82 * north * dt
        speed.append(lateral)
        tilt.append(north)
    return max(speed), min(speed), np.flatnonzero(np.array(tilt) < 0.)[0] * dt


class TerminalTests(unittest.TestCase):
    def test_lateral_reversal(self):
        for accel, down in [(1., 10.), (.3, 5.)]:
            with self.subTest(accel=accel, down=down):
                before = reversal(None, accel, down)
                after = reversal(100., accel, down)
                self.assertLess(after[0], before[0])
                self.assertLess(abs(after[1]), abs(before[1]))
                self.assertLess(after[2], before[2])

    def test_blend_and_roll(self):
        ctrl = AttitudeController()
        q = Rotation.from_euler("z", -90, degrees=True).as_quat()
        rate = np.array([.1, 0., 0.])

        def update(altitude, direction):
            return ctrl.update(q, rate, direction, .05, final_altitude=altitude)[0][1]

        up = np.array([1., 0., 0.])
        normal = update(460., up)
        self.assertEqual(ctrl.terminal_weight, 0.)
        update(350., NOSE)
        self.assertAlmostEqual(ctrl.terminal_weight, .125)
        for _ in range(8):
            self.assertAlmostEqual(update(100., up), normal)
        self.assertEqual(ctrl.terminal_weight, 1.)
        update(100., NOSE)
        self.assertEqual(ctrl.terminal_weight, 1.)
        update(None, up)
        self.assertEqual(ctrl.terminal_weight, 0.)

    def test_lateral_braking_both_axes(self):
        for axis in (1, 2):
            for sign in (-1, 1):
                velocity = np.array([-12., 0., 0.])
                velocity[axis] = sign
                target = terminal.direction(velocity, UP)
                self.assertLess(target[axis] * sign, 0)
                tilted = UP.copy()
                tilted[axis] = -sign * .3
                velocity[axis] = .1 * sign
                self.assertGreater(terminal.direction(velocity, tilted)[axis] * sign, 0)
        np.testing.assert_allclose(terminal.direction([-2., 0., 0.], UP), UP)

    def test_target_continuous_through_old_switch(self):
        a = terminal.direction([-60., 0., 49.999], UP)
        b = terminal.direction([-60., 0., 50.001], UP)
        self.assertLess(np.linalg.norm(a - b), .001)

    def test_vertical_profile(self):
        targets, _ = terminal.profile(np.array([1850., 1100., 150., 100., 50., 15.]))
        self.assertTrue(np.all(np.diff(targets) < 0))
        self.assertAlmostEqual(targets[-1], 2.)
        self.assertAlmostEqual(terminal.throttle_limit(1850.), .35)
        self.assertAlmostEqual(terminal.throttle_limit(1550.), .8)
        self.assertAlmostEqual(terminal.reserve(17., 30., 80., 9.81), .8)
        self.assertLess(terminal.speed_throttle(50, 12, 80, 9.81),
                        terminal.speed_throttle(50, 18, 80, 9.81))
