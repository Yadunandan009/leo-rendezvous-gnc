"""CW (linear) versus nonlinear two-body truth: where does the linear model stop being trustworthy?

STATUS item 4. For several separations d, the same 3-D initial relative state (scaled by d)
is propagated with cw.stm and with the inertial two-body truth model. Prints the error table
and saves docs/figures/cw_vs_truth.png.
"""
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from rendezvous.config import load_scenario, mean_motion, target_radius
from rendezvous.cw import stm
from rendezvous.truth import propagate_relative

SEPARATIONS_M = [100.0, 1e3, 5e3, 1e4, 1e5, 5e5]
ORBITS = 2
OUT = Path(__file__).resolve().parents[1] / "docs" / "figures" / "cw_vs_truth.png"

cfg = load_scenario()
mu, radius, n = cfg["constants"]["mu_m3_s2"], target_radius(cfg), mean_motion(cfg)
period = 2 * np.pi / n
times = np.linspace(0.0, ORBITS * period, 600)
limits = cfg["cw_validity"]

fig, ax = plt.subplots(figsize=(7, 4.5))
print(f"{'d [km]':>8} {'err @1 orbit [m]':>18} {'err/d @1 orbit':>16} {'err/d @2 orbits':>16}")
for d in SEPARATIONS_M:
    rel0 = d * np.array([0.1, -1.0, 0.2, 0.05 * n, -0.05 * n, 0.05 * n])
    truth = propagate_relative(rel0, times, mu, radius)
    cw = np.array([stm(n, t) @ rel0 for t in times])
    err = np.linalg.norm(truth[:, :3] - cw[:, :3], axis=1)
    i1 = np.searchsorted(times, period)
    print(f"{d / 1e3:>8.1f} {err[i1]:>18.4g} {err[i1] / d:>16.3g} {err[-1] / d:>16.3g}")
    ax.semilogy(times / period, np.maximum(err / d, 1e-12), label=f"d = {d / 1e3:g} km")

ax.axhline(0.01, color="k", ls=":", lw=1)
ax.text(0.02, 0.012, "1% of separation", fontsize=8)
ax.set_ylim(1e-6, 1e2)
ax.set_xlabel("time [orbits]")
ax.set_ylabel("|truth - CW| / separation")
ax.set_title("CW vs nonlinear two-body truth (400 km circular target)")
ax.legend(fontsize=8)
ax.grid(alpha=0.3)
fig.tight_layout()
OUT.parent.mkdir(parents=True, exist_ok=True)
fig.savefig(OUT, dpi=150)
print(f"\nWakker validity limit: |x|/r < {limits['max_abs_x_over_r']}, |y|/r < {limits['max_abs_y_over_r']}")
print(f"saved {OUT}")
