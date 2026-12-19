"""Inspect the latest recovery CSV without connecting to KSP."""

import argparse
import csv
import json
import math
from pathlib import Path

from .telemetry import LOG_DIR
from .kerbin import longitude_distance


def number(row, key):
    try:
        return float(row.get(key))
    except (TypeError, ValueError):
        return math.nan


def summary(path):
    with path.open(encoding="utf-8", newline="") as f:
        rows = [r for r in csv.DictReader(f)
                if math.isfinite(number(r, "ut_s")) and math.isfinite(number(r, "agl_m"))]
    lines = ([f"{len(rows)} samples, UT span {number(rows[-1], 'ut_s') - number(rows[0], 'ut_s'):.2f} s"]
             if rows else ["No recorded samples at or below 2000 m AGL."])
    meta_path = path.with_suffix(".json")
    if meta_path.exists():
        meta = json.loads(meta_path.read_text(encoding="utf-8"))
        lines.append(f"Outcome: {meta.get('outcome')}, dropped: {meta.get('dropped')}")
        burn = meta.get("correction")
        if burn:
            lines.append(f"Correction: {burn['reason']} | target {burn['target_deg']:.5f} deg")
            if "cutoff_deg" in burn:
                lines.append(f"Lon {burn['ignition_deg']:.5f} -> {burn['cutoff_deg']:.5f} deg, "
                             f"{burn['duration_s']:.2f} s, delta-v {burn['delta_v_mps']:.1f} m/s, "
                             f"predicted {burn['predicted_deg']:.5f} deg, "
                             f"east error {burn['remaining_east_m']:+.0f} m")
                if rows and burn.get("samples"):
                    radius = meta["radius_m"]
                    lat = number(rows[-1], "lat_deg")
                    baseline = burn["samples"][0]["predicted_deg"]
                    planned = longitude_distance(burn["target_deg"], baseline, radius, lat)
                    observed = longitude_distance(number(rows[-1], "lon_deg"), baseline, radius, lat)
                    lines.append(f"West shift vs baseline: requested {planned/1000:.2f} km, "
                                 f"last sample {observed/1000:.2f} km, "
                                 f"east error {(planned-observed)/1000:+.2f} km")
                if "pauses" in burn:
                    lines.append(f"Realignments: {burn['pauses']}, raw predicted longitude "
                                 f"{burn['raw_predicted_deg']:.5f} deg")
        for key in ("unavailable", "missing", "last_stream_error", "exception"):
            if meta.get(key):
                lines.append(f"{key}: {meta[key]}")
    if not rows:
        return "\n".join(lines)
    terminal = [r for r in rows if r.get("pid_cmd")]
    for label, field, threshold in (("First terminal command", "throttle_cmd", .01),
                                    ("First terminal thrust", "thrust_n", 1000),
                                    ("First guard intervention", "guard_floor", 0)):
        sample = next((r for r in terminal if number(r, field) > threshold and
                       (field != "guard_floor" or number(r, field) > number(r, "pid_cmd"))), None)
        lines.append(f"{label}: " + (f"{number(sample, 'agl_m'):.1f} m AGL" if sample else "not observed"))
    lines.append(f"Min AGL: {min(number(r, 'agl_m') for r in rows):.2f} m")
    last = next((r for r in reversed(rows) if math.isfinite(number(r, "vertical_mps"))), None)
    if last:
        lines.append(f"Last valid vertical speed: {number(last, 'vertical_mps'):+.2f} m/s "
                     f"at {number(last, 'agl_m'):.2f} m AGL (up positive)")
    lines.append("Last samples: UT(s) AGL(m) Vup(m/s) cmd thrust(kN) available(kN) aero_up(kN)")
    for r in rows[-8:]:
        lines.append(" ".join(f"{number(r, k) / scale:9.3f}" for k, scale in (
            ("ut_s", 1), ("agl_m", 1), ("vertical_mps", 1), ("throttle_cmd", 1),
            ("thrust_n", 1000), ("available_n", 1000), ("aero_up_n", 1000))))
    return "\n".join(lines)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("csv", type=Path, nargs="?")
    path = parser.parse_args().csv or max(LOG_DIR.glob("recovery_*.csv"), default=None)
    if path is None or not path.is_file():
        parser.error("No recovery CSV found. Run python -m ksp.recovery first.")
    print(path)
    print(summary(path))


if __name__ == "__main__":
    main()
