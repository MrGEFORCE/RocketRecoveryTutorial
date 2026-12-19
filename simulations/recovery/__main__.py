"""Replay a recovery recording and compare offline-only alternatives."""

import argparse
import csv
from dataclasses import asdict
import json
from pathlib import Path

import numpy as np

from .dynamics import Model
from .sweep import cases, run
from .telemetry import Flight, LOGS, OUTPUTS


SCENARIOS = {
    "nominal": dict(delay=.06, aero_scale=1., response=1.),
    "slow": dict(delay=.10, aero_scale=.9, response=.75),
    "fast": dict(delay=.04, aero_scale=1.1, response=1.25),
}


def write_csv(path, rows):
    with path.open("w", encoding="utf8", newline="") as out:
        writer = csv.DictWriter(out, fieldnames=rows[0].keys())
        writer.writeheader()
        writer.writerows(rows)


def plot(path, f, baseline, candidate, rows):
    from matplotlib.figure import Figure
    fig = Figure(figsize=(12, 8), dpi=150)
    axes = fig.subplots(2, 2).flat
    fig.subplots_adjust(left=.08, right=.96, bottom=.09, top=.82, hspace=.42, wspace=.24)
    fig.text(.08, .935, "Kerbin  /  Terminal descent", fontsize=20, weight="bold", color="#153954")
    fig.text(.08, .895, f"{f.path.stem}    |    2D model    |    14 m evaluation gate, not touchdown",
             fontsize=11, color="#476881")
    for i, (ax, values, title) in enumerate(zip(axes, [f.down, f.east, np.degrees(f.tilt)],
            ["Downward speed (m/s)", "Eastward speed (m/s)", "Tilt toward west (deg)"])):
        for trace, label, color in [(baseline, "Original ASL gate", "#cf6b31"),
                                    (candidate, "1100 m AGL gate", "#008574")]:
            ax.plot(trace[:, 0], trace[:, (2, 3, 5)[i]], label=label, color=color, lw=2)
        ax.plot(f.t, values, label="KSP recording", color="#163552", ls="--", lw=1.7)
        ax.set_title(title, loc="left", weight="bold")
        ax.set_xlabel("Game time from first sample (s)")
        if i == 0:
            ax.legend(frameon=False)
    ax = axes[3]
    for name, color in zip(SCENARIOS, ["#163552", "#cf6b31", "#008574"]):
        subset = [r for r in rows if r["mode"] == "legacy_agl" and r["scenario"] == name]
        ax.plot([r["gate_m"] for r in subset],
                [np.hypot(r["down_mps"], r["east_mps"]) if r["outcome"] == "gate"
                 else np.nan for r in subset], ".-", label=name, color=color)
    ax.set_yscale("log")
    ax.set_title("Speed at 14 m (m/s, log scale)", loc="left", weight="bold")
    ax.set_xlabel("Controller activation height AGL (m)")
    ax.legend(frameon=False)
    for ax in fig.axes:
        ax.grid(alpha=.19)
        ax.spines[["right", "top"]].set_visible(False)
    fig.savefig(path)


def analyze(path, root=OUTPUTS):
    f = Flight(path)
    model = Model(f)
    output = root / f.path.stem
    output.mkdir(exist_ok=True, parents=True)
    observed = np.column_stack((f.agl_m, f.down, f.east, f.mass_kg))
    data = {"t_s": f.t}
    metrics = dict(source=f.path.name, samples=len(f.t), pull=model.pull,
                   scenarios=SCENARIOS, rmse={})
    for mode, a in (("observed", observed), ("force", model.replay(True)),
                    ("aero", model.replay(False))):
        for j, key in enumerate(("agl_m", "down_mps", "east_mps", "mass_kg")):
            data[f"{mode}_{key}"] = a[:, j]
            if mode != "observed":
                metrics["rmse"][f"{mode}_{key}"] = float(np.sqrt(np.mean((observed[:, j]-a[:, j])**2)))
    np.savetxt(output / "replay.csv", np.column_stack(list(data.values())),
               delimiter=",", header=",".join(data), comments="", fmt="%.7f")
    batch = list(cases())
    rows = []
    for name, options in SCENARIOS.items():
        results, trace = run(model, batch, **options)
        rows.extend(dict(scenario=name, **asdict(case), **result)
                    for case, result in zip(batch, results))
        if name == "nominal":
            baseline = trace
    write_csv(output / "sweep.csv", rows)
    chosen = next(c for c in batch if c.mode == "legacy_agl" and c.gate_m == 1100)
    _, candidate = run(model, [chosen])
    for name, trace in [("original", baseline), ("agl1100", candidate)]:
        np.savetxt(output / f"{name}.csv", trace, delimiter=",", comments="", fmt="%.7f",
                   header="time_s,agl_m,down_mps,east_mps,mass_kg,tilt_deg")
    metrics["runs"] = len(rows)
    (output / "metrics.json").write_text(json.dumps(metrics, indent=2), encoding="utf8")
    plot(output / "comparison.png", f, baseline, candidate, rows)
    print(f"{len(rows)} cases saved to {output}")
    print("At 14 m AGL: down (m/s), east (m/s), tilt (deg)")
    for r in rows:
        if r["mode"] == "legacy_asl" or (r["mode"] == "legacy_agl" and r["gate_m"] in (1000, 1100)):
            print(r["scenario"], r["mode"], r["gate_m"], r["outcome"],
                  *(round(r[k], 2) for k in ("down_mps", "east_mps", "tilt_deg")))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("csv", nargs="?", type=Path)
    source = parser.parse_args().csv or max(LOGS.glob("recovery_*.csv"), default=None)
    if source is None:
        parser.error("No recording found. Supply a CSV with matching JSON.")
    try:
        analyze(source)
    except (OSError, ValueError, KeyError) as exc:
        parser.error(str(exc))


if __name__ == "__main__":
    main()
