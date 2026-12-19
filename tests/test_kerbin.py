import math
import unittest
from types import SimpleNamespace
from unittest.mock import MagicMock, patch

from ksp.kerbin import (KerbinCorrection, PREVIOUS, TARGET, WEST,
                        braking_floor, longitude_distance)
from ksp.recovery import recover
from velocity_pid import VelocityPID


class KerbinTests(unittest.TestCase):
    def setUp(self):
        self.body = SimpleNamespace(name="Kerbin", equatorial_radius=600000.,
                                    surface_gravity=9.81, rotational_speed=.000291)
        self.vessel = SimpleNamespace(orbit=SimpleNamespace(body=self.body), mass=80000.,
                                      available_thrust=6000000., thrust=0.)
        self.flight = SimpleNamespace(latitude=0., longitude=-65.)
        self.ctrl = KerbinCorrection()

    def step(self, up=0., east=1600., ut=0., nose=WEST, height=75000.):
        return self.ctrl.step(self.vessel, self.flight, height, (up, 0., east), nose, ut)

    def test_longitude(self):
        self.assertAlmostEqual(TARGET, -39.10)
        self.assertAlmostEqual(longitude_distance(179, -179, 600000., 60), math.pi * 600000 / 180)

    def test_burn_and_stop(self):
        self.assertIsNone(self.step(up=10))
        self.assertEqual(self.step(nose=(1., 0., 0.)), 0.)
        self.assertEqual(self.step(), .33)
        self.assertAlmostEqual(self.ctrl.remaining, math.radians(39.1 + PREVIOUS) * 600000., places=2)
        self.assertIsNone(self.step(east=1520, ut=3))
        self.assertTrue(self.ctrl.done)
        self.assertIsNone(self.step(ut=4))

    def test_burn_continues_past_old_delta_v_cap(self):
        self.step()
        self.vessel.thrust = 2000000.
        self.assertEqual(self.step(ut=7), .33)
        self.assertAlmostEqual(self.ctrl.used, 175.)
        self.flight.longitude = -64.9
        self.assertIsNone(self.step(ut=12))
        self.assertEqual(self.ctrl.report["reason"], "time_limit")
        self.assertEqual(self.ctrl.report["cutoff_deg"], -64.9)
        self.assertEqual(self.ctrl.report["delta_v_mps"], 300.)
        self.assertAlmostEqual(self.ctrl.report["samples"][0]["predicted_deg"], PREVIOUS)

    def test_realign_and_resume(self):
        def nose(deg):
            return (math.sin(math.radians(deg)), 0., -math.cos(math.radians(deg)))

        self.assertEqual(self.step(), .33)
        self.assertEqual(self.step(ut=1.34, nose=nose(7)), 0.)
        self.assertFalse(self.ctrl.done)
        self.assertEqual(self.step(ut=2, nose=nose(5)), 0.)
        self.assertGreater(self.step(ut=3, nose=nose(2)), 0.)
        self.assertEqual(self.ctrl.report["pauses"], 1)
        self.assertEqual(self.ctrl.started, 0.)
        self.assertIsNone(self.step(ut=12, nose=nose(9)))
        self.assertEqual(self.ctrl.report["reason"], "time_limit")

    def test_previous_alignment_loss_sample(self):
        self.step()
        self.flight.longitude -= .86934908927  # Inject the measured change in raw predicted longitude.
        self.assertEqual(self.step(ut=1.34, nose=(1., 0., 0.)), 0.)
        self.assertAlmostEqual(self.ctrl.report["predicted_deg"], -37.56651)
        self.assertAlmostEqual(self.ctrl.remaining, 16058.67, places=1)

    def test_limits(self):
        self.assertEqual(self.step(), .33)
        self.assertIsNone(self.step(ut=12.1))
        self.ctrl = KerbinCorrection()
        self.assertIsNone(self.step(height=35000))
        self.ctrl = KerbinCorrection()
        self.assertIsNone(self.step(east=-100))
        self.ctrl = KerbinCorrection()
        self.flight.longitude = -36
        self.assertIsNone(self.step())

    def test_save_replay(self):
        # Independent small integration step during the powered interval.
        h, up, east, dt = 75000., 0., 1600., .05
        for tick in range(300):
            throttle = self.step(up, east, tick * dt, height=h)
            if throttle is None:
                break
            self.vessel.thrust = self.vessel.available_thrust * throttle
            radius = 600000 + h
            self.flight.longitude += math.degrees(east / radius * dt)
            h += up * dt
            up += ((east + .000291 * radius)**2 / radius - 9.81 * (600000/radius)**2) * dt
            east -= (up * (east/radius + 2 * .000291) + 75 * throttle) * dt
        self.assertTrue(self.ctrl.done)
        self.assertLess(abs(self.ctrl.remaining), 500)
        self.assertEqual(self.ctrl.report["reason"], "target_reached")

    def test_pid_and_reserve(self):
        self.assertAlmostEqual(VelocityPID().update(13 - 100, 40, .05), .33)
        self.assertEqual(braking_floor(100, 40, 75, 9.81), 0.)
        self.assertEqual(braking_floor(18, 30, 75, 9.81), .8)
        self.assertEqual(braking_floor(13, 3, 75, 9.81), 0.)

    @patch("ksp.recovery.time.sleep")
    def test_fast_at_cutoff(self, sleep):
        v, space = MagicMock(), MagicMock()
        flight = v.flight.return_value
        flight.surface_altitude = flight.mean_altitude = 13.9
        flight.vertical_speed = -28.
        flight.longitude = -38.
        v.orbit.body.surface_gravity = 9.81
        v.mass, v.available_thrust, v.thrust = 80000., 6000000., 0.
        space.transform_direction.return_value = (-28., 0., 0.)
        v.rotation.return_value = (0., 0., -2**-.5, 2**-.5)
        v.angular_velocity.return_value = (0., 0., 0.)

        def tick(_):
            self.assertEqual(v.control.throttle, .8)
            flight.vertical_speed = -4.

        sleep.side_effect = tick
        recover(space, v)
        sleep.assert_called_once()
        self.assertEqual(v.control.throttle, 0.)
