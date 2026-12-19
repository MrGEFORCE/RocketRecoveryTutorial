import csv
import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import MagicMock, patch

from ksp import recovery
from ksp.log_summary import summary
from ksp.telemetry import Recorder


class TelemetryTests(unittest.TestCase):
    def setUp(self):
        folder = TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.dir = Path(folder.name)
        self.conn = MagicMock()
        self.space = self.conn.space_center
        self.space.ut = 123.
        self.v = self.space.active_vessel
        self.v.name = "Test"
        self.v.dry_mass = 60000.
        self.v.mass = 80000.
        self.v.thrust = 4000000.
        self.v.available_thrust = 7000000.
        self.v.specific_impulse = 300.
        self.v.situation.name = "flying"
        body = self.v.orbit.body
        body.name = "Kerbin"
        body.equatorial_radius = 600000.
        body.surface_gravity = 9.82
        self.f = self.v.flight.return_value
        self.f.surface_altitude = 2001.
        self.f.mean_altitude = 2001.
        self.f.vertical_speed = -40.
        self.f.velocity = (-40., 0., 0.)
        self.f.longitude = -38.
        self.f.aerodynamic_force = (20000., 0., 0.)
        self.f.direction = (1., 0., 0.)
        self.f.rotation = self.v.rotation.return_value = (0., 0., -.707, .707)
        self.v.angular_velocity.return_value = (0., 0., 0.)
        self.space.transform_direction.return_value = self.f.velocity
        self.conn.add_stream.side_effect = self.subscribe

    @staticmethod
    def subscribe(fn, *args):
        stream = MagicMock()
        stream.side_effect = lambda: fn(*args)
        return stream

    def test_threshold_dedup_and_failure(self):
        log = Recorder(self.conn, self.v, self.dir)
        with self.assertRaisesRegex(RuntimeError, "destroyed"):
            with log:
                log._sample()
                self.f.surface_altitude = 2000.
                log._sample()
                log._sample()
                self.space.ut += .02
                self.f.surface_altitude = 14.
                self.f.aerodynamic_force = None
                log._sample()
                raise RuntimeError("destroyed")
        with log.path.open(newline="") as f:
            rows = list(csv.DictReader(f))
        self.assertEqual(len(rows), 2)
        self.assertEqual(rows[0]["aero_up_n"], "20000.0")
        self.assertEqual(rows[-1]["aero_up_n"], "")
        meta = json.loads(log.path.with_suffix(".json").read_text())
        self.assertEqual(meta["outcome"], "RuntimeError")
        self.assertEqual(meta["missing"]["aero_up_n"], 1)
        self.assertIn("-40.00 m/s", summary(log.path))

    def test_recovery_records_commands(self):
        self.f.mean_altitude = self.f.surface_altitude = 100.

        def tick(seconds):
            self.space.ut += .02
            self.conn.add_stream_update_callback.call_args.args[0]()
            self.f.surface_altitude = 13.
            self.f.vertical_speed = -2.

        with patch("krpc.connect", return_value=self.conn), patch("time.sleep", side_effect=tick):
            recovery.main(log_dir=self.dir)
        path, = self.dir.glob("*.csv")
        with path.open(newline="") as f:
            row, = csv.DictReader(f)
        self.assertGreater(float(row["throttle_cmd"]), .25)
        self.assertLess(float(row["throttle_cmd"]), .4)
        self.assertEqual(row["mass_kg"], "80000.0")
        self.assertEqual(row["target_up"], "1.0")
        self.assertIn("First terminal thrust: 100.0 m", summary(path))
        self.conn.remove_stream_update_callback.assert_called_once()

    def test_terminal_gate_uses_ground_clearance(self):
        # Terrain 153 m above sea level, as in the recorded Kerbin return.
        self.f.surface_altitude = 1851.
        self.f.mean_altitude = 2004.
        self.f.vertical_speed = -300.
        samples = iter([(1850., -370.), (13., -2.)])

        def tick(seconds):
            self.space.ut += seconds
            self.conn.add_stream_update_callback.call_args.args[0]()
            self.f.surface_altitude, self.f.vertical_speed = next(samples)
            self.f.mean_altitude = self.f.surface_altitude + 153.

        with patch("krpc.connect", return_value=self.conn), patch("time.sleep", side_effect=tick):
            recovery.main(log_dir=self.dir)
        path, = self.dir.glob("*.csv")
        with path.open(newline="") as f:
            before, at_gate = csv.DictReader(f)
        self.assertEqual(before["stage"], "ENTRY")
        self.assertEqual(before["pid_cmd"], "")
        self.assertNotEqual(at_gate["pid_cmd"], "")
        self.assertGreater(float(at_gate["throttle_cmd"]), 0.)
        terminal = json.loads(path.with_suffix(".json").read_text())["terminal"]
        self.assertEqual(terminal["final_agl_m"], 1850.)
        self.assertNotIn("final_asl_m", terminal)

    def test_unavailable_streams_do_not_abort(self):
        self.conn.add_stream.side_effect = RuntimeError("not connected")
        with Recorder(self.conn, self.v, self.dir) as log:
            self.assertFalse(log.active)
        self.assertFalse(log.path.exists())
