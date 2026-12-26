"""Closed loop (replan every step) against open loop (plan once), STATUS item 8.

Both start with the same dispersed truth, the same first estimate and the same sensors.
Prints a table over a few seeds and saves docs/figures/closed_loop.png for the first one.
"""
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from rendezvous.closed_loop import fly
from rendezvous.config import load_scenario

OUT = Path(__file__).resolve().parents[1] / "docs" / "figures" / "closed_loop.png"
SEEDS = 5

cfg = load_scenario()
horizon = cfg["terminal"]["horizon_s"]

shown = None
print(f"{'seed':>4} {'loop':>6} {'miss [m]':>9} {'speed [mm/s]':>13} {'delta-v [m/s]':>14} "
      f"{'outside cone [m]':>17} {'abort flag':>11}")
for seed in range(SEEDS):
    pair = fly(cfg, seed), fly(cfg, seed, replan=False)
    shown = shown or pair
    for name, f in zip(("closed", "open"), pair):
        print(f"{seed:>4} {name:>6} {f.end_miss:>9.2f} {f.end_speed * 1e3:>13.1f} {f.delta_v:>14.2f} "
              f"{f.cone_violation.max():>17.2f} {'no' if f.abort_step is None else 'step %d' % f.abort_step:>11}")

closed, open_loop = shown
goal = closed.goal
fig, (ax, ax_d) = plt.subplots(2, 1, figsize=(7, 7.5), height_ratios=[3, 2])
y_cone = np.array([closed.truth[:, 1].min(), 0.0])
half_width = -y_cone * np.tan(np.radians(closed.half_angle_deg))
ax.fill_between(y_cone, -half_width, half_width, color="0.9", label="approach cone")
for f, label, style in ((open_loop, "open loop", "--"), (closed, "closed loop", "-")):
    ax.plot(f.truth[:, 1], f.truth[:, 0], style, label=label)
    ax_d.semilogy(f.times / horizon, np.linalg.norm(f.truth[:, :3] - goal, axis=1), style, label=label)
ax.plot(0, 0, "k*", ms=10, label="target")
ax.plot(goal[1], goal[0], "kx", label="standoff, 10 m")
ax.set_xlabel("y, along-track [m]")
ax.set_ylabel("x, radial [m]")
ax.set_title("Guidance with the filter in the loop (truth trajectory)")
ax.legend(fontsize=8)
ax.grid(alpha=0.3)
ax_d.set_xlabel("time [orbits]")
ax_d.set_ylabel("distance to standoff [m]")
ax_d.grid(alpha=0.3)
ax_d.legend(fontsize=8)
fig.tight_layout()
OUT.parent.mkdir(parents=True, exist_ok=True)
fig.savefig(OUT, dpi=150)
print(f"saved {OUT}")
