import csv
import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

import numpy as np

from simulations.recovery.dynamics import Model
from simulations.recovery.sweep import cases, run
from simulations.recovery.telemetry import Flight


class RecoverySimulation(unittest.TestCase):
    def setUp(self):
        folder = TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.path = Path(folder.name) / "test.csv"
        meta = dict(body="Kerbin", gravity_mps2=9.81, radius_m=600000., dry_mass_kg=60000.,
                    attitude={"ANGLE_GAIN": [.85, .6, .85]}, terminal={"cutoff_agl_m": 14, "target_agl_m": 13},
                    throttle_pid={"kp": .01, "kd": .03})
        self.path.with_suffix(".json").write_text(json.dumps(meta))
        # Synthetic input exercises units and gates without requiring player logs.
        self.rows = []
        for i in range(501):
            self.rows.append(dict(ut_s=i*.02, agl_m=2000-3.98*i, asl_m=2150-3.98*i,
                                  vertical_mps=-199., horizontal_mps=100., v_east_mps=100., lon_deg=.00019*i,
                                  lat_deg=0, mass_kg=80000., thrust_n=0., available_n=6500000.,
                                  isp_s=300., q_pa=24800.5, density_kg_m3=1.,
                                  aero_up_n=500000., aero_east_n=-250000.,
                                  nose_up=np.cos(.4), nose_east=-np.sin(.4),
                                  target_up=np.cos(.3), target_east=-np.sin(.3)))

    def load(self):
        with self.path.open("w", newline="") as out:
            writer = csv.DictWriter(out, fieldnames=self.rows[0].keys())
            writer.writeheader()
            writer.writerows(self.rows)
        return Flight(self.path)

    def test_units_and_aero(self):
        model = Model(self.load())
        s = model.initial(1)
        self.assertAlmostEqual(model.agl(s)[0], 2000)
        self.assertEqual(s.down[0], 199)
        up, east = model.aero(s)
        self.assertAlmostEqual(up[0], 500000.)
        self.assertAlmostEqual(east[0], -250000.)
        self.assertEqual(model.replay(True).shape, (501, 4))

    def test_invalid_time(self):
        self.rows[7]["ut_s"] = self.rows[6]["ut_s"]
        with self.assertRaisesRegex(ValueError, "time"):
            self.load()

    def test_missing_stream(self):
        self.rows[5]["aero_up_n"] = ""
        with self.assertRaisesRegex(ValueError, "aero_up_n"):
            self.load()

    def test_batch_isolation_and_altitude_reference(self):
        model = Model(self.load())
        model.f.down[0] = 350.  # Both gates require immediate braking at this speed.
        batch = [c for c in cases() if c.gate_m == 1000 and c.mode.startswith("legacy")]
        result, trace = run(model, batch)
        single, alone = run(model, batch[:1])
        self.assertEqual(result[0], single[0])
        np.testing.assert_allclose(trace, alone)
        self.assertLess(result[0]["ignition_agl_m"], result[1]["ignition_agl_m"])
        self.assertEqual(trace[-1, 0], result[0]["seconds"])
        self.assertTrue(np.all(np.diff(trace[:, 4]) <= 0))

    def test_reversal_keeps_direction(self):
        self.rows[-1]["v_east_mps"] = -100.
        self.assertEqual(self.load().east[-1], -100.)
