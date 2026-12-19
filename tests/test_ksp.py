import os
import unittest
from unittest.mock import MagicMock, patch

import numpy as np

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")


@patch("time.sleep")
@patch("krpc.connect")
class Flight(unittest.TestCase):
    def test_launch(self, connect, sleep):
        from ksp import launch
        conn = connect.return_value
        vessel = conn.space_center.active_vessel
        vessel.flight.return_value.speed = 1700
        streams = dict(time_to_apoapsis=20, mean_altitude=71000,
                       apoapsis_altitude=76000, available_thrust=10, mass=1)
        conn.add_stream.side_effect = lambda fn, obj, name: lambda: streams[name]
        launch.main()
        self.assertEqual(vessel.control.activate_next_stage.call_count, 2)
        self.assertEqual(vessel.control.throttle, 0)

    def test_recovery(self, connect, sleep):
        from ksp import recovery
        vessel = connect.return_value.space_center.active_vessel
        flight = vessel.flight.return_value
        vessel.parts.root.name = "SSME"
        flight.mean_altitude = 100
        flight.surface_altitude = 100
        flight.velocity = (0, 0, 10)
        flight.vertical_speed = -30
        flight.longitude = -38.
        vessel.mass = 80000.
        vessel.available_thrust = 7000000.
        vessel.thrust = 1000000.
        vessel.orbit.body.surface_gravity = 9.82
        connect.return_value.space_center.transform_direction.return_value = (-30, 0, 0)
        vessel.rotation.return_value = (0, 0, 0, 1)
        vessel.angular_velocity.return_value = (0, 0.2, 0)
        def descend(seconds):
            flight.surface_altitude = 13
            flight.vertical_speed = -3
        sleep.side_effect = descend
        recovery.main(log_dir=None)
        vessel.auto_pilot.engage.assert_not_called()
        vessel.control.set_action_group.assert_called_once_with(8, True)
        self.assertEqual(vessel.control.roll, 0.)
        self.assertAlmostEqual(vessel.parts.root.engine.gimbal_limit, .65)
        self.assertTrue(vessel.control.gear)
        self.assertEqual(vessel.control.throttle, 0)
        self.assertFalse(vessel.control.rcs)

    def test_pacifier(self, connect, sleep):
        from pacifier.widget import QApplication, Widget, heading_pid
        from pacifier.support import compute_error_vector
        app = QApplication.instance() or QApplication([])
        vessel = connect.return_value.space_center.active_vessel
        vessel.parts.engines = []
        vessel.parts.robotic_rotations = []
        for tag in ("lf", "rf", "lb", "rb"):
            engine, motor = MagicMock(), MagicMock()
            engine.part.tag = "e" + tag
            motor.part.tag = "r" + tag
            engine.part.position.return_value = (0, 0, 0)
            vessel.parts.engines.append(engine)
            vessel.parts.robotic_rotations.append(motor)
        flight = vessel.flight.return_value
        flight.roll = flight.pitch = flight.heading = 0
        flight.surface_altitude = 10
        window = Widget()
        self.addCleanup(window.close)
        window.btn_forward_press()
        window.tick()
        self.assertEqual(window.motor_lb.target_angle, -25)
        window.btn_back_press()
        window.tick()
        self.assertEqual(window.motor_lb.target_angle, 25)
        window.btn_back_release()
        window.tick()
        self.assertEqual(window.motor_lb.target_angle, 0)
        vessel.velocity.return_value = (0, 0, 0)
        vessel.rotation.return_value = (0, 0, 0, 1)
        window.btn_stop_vessel()
        window.tick()
        window.btn_start()
        self.assertTrue(window.timer.isActive())
        window.btn_stop()
        self.assertFalse(window.timer.isActive())
        for start, end, sign in [(359, 1, 1), (1, 359, -1)]:
            error = compute_error_vector(start, end)
            self.assertEqual(np.sign(heading_pid(1, 0, 0)(-error)), sign)
        self.assertIsNotNone(app)
