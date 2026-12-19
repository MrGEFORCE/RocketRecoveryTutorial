import io
import unittest
from unittest.mock import MagicMock, patch

import numpy as np
from scipy.spatial.transform import Rotation

from ksp.attitude import AttitudeController, NOSE, UP, target_direction
from ksp.recovery import Status, recover


class QuaternionRecovery(unittest.TestCase):
    def test_vertical_crossing(self):
        controller = AttitudeController()
        current = Rotation.from_euler("z", -90, degrees=True)
        for i, lateral in enumerate(np.linspace(-0.01, 0.01, 21)):
            direction = target_direction((-30, lateral, 0), True)
            _, error, _ = controller.update((-1)**i * current.as_quat(), np.zeros(3), direction, 0.05)
            self.assertLess(abs(error[1]), 1e-9)
            np.testing.assert_allclose(controller.target.apply(NOSE), direction, atol=1e-10)
            current = controller.target

    def test_short_roll_and_sign(self):
        controller = AttitudeController()
        base = Rotation.from_euler("z", -90, degrees=True)
        controller.update(base.as_quat(), np.zeros(3), UP, 0.05)
        tilted = base * Rotation.from_rotvec(NOSE * np.radians(350))
        for sign in (1, -1):
            u, err, _ = controller.update(sign * tilted.as_quat(), np.zeros(3), UP, 0.05)
            np.testing.assert_allclose(np.degrees(err), [0, 10, 0], atol=1e-10)
            self.assertLess(u[1], 0)

    def test_antipodal_and_stopped(self):
        for direction in (-NOSE, target_direction((0, 0, 0), True)):
            ctrl = AttitudeController()
            u, _, _ = ctrl.update([0, 0, 0, 1], np.zeros(3), direction, 0.05)
            np.testing.assert_allclose(ctrl.target.apply(NOSE), direction, atol=1e-9)
            self.assertTrue(np.all(np.abs(u) <= 1))

    def test_spin_damping_in_ideal_plant(self):
        # Ideal independent axes, 1 rad/s^2 at full command, no aerodynamics.
        ctrl = AttitudeController()
        rotation = Rotation.from_euler("z", -90, degrees=True)
        omega = np.array([0.15, 1., -0.2])
        dt = 0.05
        for _ in range(300):
            u, error, _ = ctrl.update(rotation.as_quat(), rotation.apply(omega), UP, dt)
            omega -= u * dt
            rotation = rotation * Rotation.from_rotvec(omega * dt)
        self.assertLess(np.linalg.norm(error), 0.001)
        self.assertLess(np.linalg.norm(omega), 0.001)

    def test_roll_trim_against_constant_torque(self):
        ctrl = AttitudeController()
        rotation = Rotation.identity()
        rate = 0.
        dt = .05
        for _ in range(400):
            command, error, _ = ctrl.update(rotation.as_quat(), NOSE * rate, NOSE, dt)
            rate += (.04 - command[1]) * dt
            rotation = rotation * Rotation.from_rotvec(NOSE * rate * dt)
        self.assertLess(abs(np.degrees(error[1])), .1)
        self.assertAlmostEqual(ctrl.roll_trim, .04, delta=.002)

    def test_trim_limit_and_reset(self):
        ctrl = AttitudeController()
        ctrl.update(Rotation.identity().as_quat(), np.zeros(3), NOSE, .05)
        q = Rotation.from_rotvec(NOSE * .1).as_quat()
        for _ in range(200):
            ctrl.update(q, np.zeros(3), NOSE, .05)
        self.assertAlmostEqual(ctrl.roll_trim, .1)
        ctrl.update(Rotation.from_rotvec(NOSE).as_quat(), np.zeros(3), NOSE, .05)
        self.assertEqual(ctrl.roll_trim, 0.)

    def test_pitch_yaw_overshoot(self):
        for axis in (0, 2):
            ctrl = AttitudeController()
            rotation = Rotation.from_rotvec(np.eye(3)[axis] * np.radians(25))
            omega = np.zeros(3)
            for _ in range(200):
                u, error, _ = ctrl.update(rotation.as_quat(), rotation.apply(omega), NOSE, .05)
                self.assertLess(np.degrees(error[axis]), .1)
                omega -= .05 * u
                rotation = rotation * Rotation.from_rotvec(.05 * omega)
            self.assertLess(np.linalg.norm(error), .001)

    def test_status_overwrite(self):
        with patch("sys.stdout", new_callable=io.StringIO) as out, \
                patch("ksp.recovery.time.perf_counter", side_effect=[0, .1, .25]), \
                patch("ksp.recovery.shutil.get_terminal_size", return_value=MagicMock(columns=70)):
            status = Status()
            for _ in range(3):
                status.update("FINAL", 100, .5, np.zeros(3), np.zeros(3), np.zeros(3))
            status.finish()
            text = out.getvalue()
            self.assertEqual(text.count("\r"), 2)
            self.assertEqual(text.count("\n"), 1)
            self.assertTrue(all(len(line) < 70 for line in text.rstrip().split("\r")))

    @patch("ksp.recovery.time.sleep", side_effect=KeyboardInterrupt)
    def test_interrupted_entry(self, sleep):
        space, vessel = MagicMock(), MagicMock()
        flight = vessel.flight.return_value
        flight.mean_altitude = flight.surface_altitude = 10000
        space.transform_direction.return_value = (-1500, 0, 0)
        vessel.rotation.return_value = (0, 0, 0, 1)
        vessel.angular_velocity.return_value = (0, 2, 0)
        with self.assertRaises(KeyboardInterrupt):
            recover(space, vessel)
        control = vessel.control
        self.assertEqual((control.pitch, control.roll, control.yaw, control.throttle), (0, 0, 0, 0))
