"""Monte Carlo of the closed-loop approach with thrust errors (STATUS item 9).

Writes outputs/monte_carlo.csv and docs/figures/monte_carlo.png, and prints the success rate.
Run with one BLAS thread per worker:
    OMP_NUM_THREADS=1 PYTHONPATH=. .venv/bin/python scripts/monte_carlo.py --workers 6
"""
import argparse
import csv
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from rendezvous.closed_loop import fly
from rendezvous.config import load_scenario
from rendezvous.monte_carlo import CRITERIA, metrics, passes, wilson_interval

ROOT = Path(__file__).resolve().parents[1]
CSV = ROOT / "outputs" / "monte_carlo.csv"
FIGURE = ROOT / "docs" / "figures" / "monte_carlo.png"
LABELS = ("position error at standoff [m]", "arrival speed [m/s]",
          "furthest outside cone [m]", "delta-v [m/s]")


def one(seed: int) -> dict:
    cfg = load_scenario()
    try:
        flight = fly(cfg, seed, thrust_errors=True)
    except Exception as exc:  # a flight that dies is a failed run, and must be counted
        return {"seed": seed, **{name: np.nan for name in CRITERIA}, "abort": "", "error": repr(exc)}
    return {"seed": seed, **metrics(flight),
            "abort": "" if flight.abort_step is None else flight.abort_step, "error": ""}


def main() -> None:
    cfg = load_scenario()
    mc = cfg["monte_carlo"]
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--runs", type=int, default=mc["runs"])
    parser.add_argument("--workers", type=int, default=4)
    args = parser.parse_args()

    seeds = range(mc["first_seed"], mc["first_seed"] + args.runs)
    rows = []
    with ProcessPoolExecutor(args.workers) as pool:
        for row in pool.map(one, seeds):
            rows.append(row)
            print(f"\r{len(rows)}/{args.runs}", end="", flush=True)
    print()

    CSV.parent.mkdir(exist_ok=True)
    with CSV.open("w", newline="") as handle:
        writer = csv.DictWriter(handle, fieldnames=rows[0].keys())
        writer.writeheader()
        writer.writerows(rows)

    limits = mc["success"]
    ok = [passes(row, limits) for row in rows]
    successes = sum(all(o.values()) for o in ok)
    low, high = wilson_interval(successes, len(rows))
    print(f"success {successes}/{len(rows)} = {100 * successes / len(rows):.1f} % "
          f"(95 % interval {100 * low:.1f} to {100 * high:.1f} %)")
    for name, key in CRITERIA.items():
        values = np.array([row[name] for row in rows], dtype=float)
        print(f"  {name:<18} median {np.nanmedian(values):.4g}, 95th {np.nanpercentile(values, 95):.4g}, "
              f"max {np.nanmax(values):.4g}; limit {limits[key]:g}; failed {sum(not o[name] for o in ok)}")
    print(f"  flights that crashed: {sum(bool(r['error']) for r in rows)}, "
          f"abort flag raised: {sum(r['abort'] != '' for r in rows)}")

    fig, axes = plt.subplots(2, 2, figsize=(8, 6))
    for ax, (name, key), label in zip(axes.flat, CRITERIA.items(), LABELS):
        values = np.array([row[name] for row in rows], dtype=float)
        ax.hist(values[~np.isnan(values)], bins=30)
        ax.axvline(limits[key], color="k", ls="--", lw=1)
        ax.set_xlabel(label)
        ax.set_ylabel("runs")
    fig.suptitle(f"{successes}/{len(rows)} successful (dashed: limit)")
    fig.tight_layout()
    FIGURE.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(FIGURE, dpi=150)
    print(f"saved {CSV} and {FIGURE}")


if __name__ == "__main__":
    main()
