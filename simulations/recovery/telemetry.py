"""Read a matched recorder CSV and metadata file. No kRPC dependency."""

import csv
import json
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
LOGS = ROOT / "logs" / "recovery"
OUTPUTS = ROOT / "outputs" / "recovery"


class Flight:
    def __init__(self, path):
        self.path = Path(path)
        self.meta = json.loads(self.path.with_suffix(".json").read_text(encoding="utf8"))
        if self.meta["body"] != "Kerbin":
            raise ValueError("This model is calibrated for Kerbin only.")
        with self.path.open(encoding="utf-8-sig", newline="") as f:
            rows = list(csv.DictReader(f))
        fields = """ut_s agl_m asl_m vertical_mps horizontal_mps lon_deg lat_deg
                    mass_kg thrust_n available_n isp_s q_pa density_kg_m3 aero_up_n
                    aero_east_n nose_up nose_east target_up target_east"""
        if len(rows) < 20:
            raise ValueError("Need a complete descent log with at least 20 samples.")
        for name in fields.split():
            a = np.array([float(row.get(name) or "nan") for row in rows])
            if not np.isfinite(a).all():
                raise ValueError(f"Missing or invalid telemetry: {name}")
            setattr(self, name, a)
        self.t = self.ut_s - self.ut_s[0]
        dt = np.diff(self.t)
        if dt.min() <= 0 or dt.max() > .1:
            raise ValueError("Game time must increase without gaps over 0.1 s.")
        if np.any(self.mass_kg <= 0) or np.any(self.isp_s <= 0):
            raise ValueError("Mass and specific impulse must be positive.")
        self.down = -self.vertical_mps
        self.terrain = self.asl_m - self.agl_m
        self.radius = self.meta["radius_m"]
        self.distance = self.radius * np.cos(np.radians(self.lat_deg[0])) * (
            np.unwrap(np.radians(self.lon_deg)) - np.radians(self.lon_deg[0]))
        if self.distance[-1] < 100 or np.max(self.distance) - self.distance[-1] > 100:
            raise ValueError("Expected an eastbound approach with limited drift near touchdown.")
        north = self.radius * np.radians(self.lat_deg - self.lat_deg[0])
        if np.ptp(north) > .05 * self.distance[-1]:
            raise ValueError("Northward travel too large for the east/up model.")
        # horizontal_speed is a magnitude. Use the controller's east component
        # for the sign when the vehicle drifts back through zero.
        east = np.array([float(row.get("v_east_mps") or "nan") for row in rows])
        self.east = np.where(east < 0, -self.horizontal_mps, self.horizontal_mps)
        self.tilt = np.arctan2(-self.nose_east, self.nose_up)
        self.target = np.arctan2(-self.target_east, self.target_up)
        self.speed = np.hypot(self.down, self.east)
        if self.agl_m[-1] > 50 or self.agl_m[0] < 1200:
            raise ValueError("Expected a recording spanning at least 1200 m to 50 m AGL.")
