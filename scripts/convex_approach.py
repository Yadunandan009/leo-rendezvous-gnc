"""Convex V-bar approach versus the two-impulse baseline (STATUS item 6).

Prints fuel against cone angle and the open-loop miss in the nonlinear truth model, and
saves docs/figures/convex_approach.png.
"""
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from rendezvous.config import load_scenario, mean_motion, target_radius
from rendezvous.cw import stm
from rendezvous.guidance import solve_approach
from rendezvous.truth import propagate_controlled
from rendezvous.two_impulse import two_impulse

OUT = Path(__file__).resolve().parents[1] / "docs" / "figures" / "convex_approach.png"

cfg = load_scenario()
mu, radius, n = cfg["constants"]["mu_m3_s2"], target_radius(cfg), mean_motion(cfg)
init, term = cfg["initial_relative"], cfg["terminal"]
state0 = np.array(init["position_m"] + init["velocity_m_s"], dtype=float)
horizon, steps = term["horizon_s"], term["steps"]
u_max = cfg["chaser"]["thrust_max_n"] / cfg["chaser"]["mass_kg"]
angle = term["cone_half_angle_deg"]

print(f"{'cone [deg]':>10} {'delta-v [m/s]':>14} {'open-loop miss [m]':>19}")
for a in (None, 30.0, 20.0, 15.0, 10.0, 5.0):
    plan = solve_approach(n, state0, horizon, steps, u_max, a)
    end = propagate_controlled(state0, plan.controls, plan.times[1], mu, radius)[-1]
    print(f"{'none' if a is None else a:>10} {plan.delta_v:>14.3f} {np.linalg.norm(end[:3]):>19.1f}")

dv0, dvf = two_impulse(n, state0, horizon)
baseline_dv = np.linalg.norm(dv0) + np.linalg.norm(dvf)
print(f"two-impulse baseline: {baseline_dv:.3f} m/s")

plan = solve_approach(n, state0, horizon, steps, u_max, angle)
after = state0 + np.concatenate((np.zeros(3), dv0))
base = np.array([stm(n, t) @ after for t in np.linspace(0, horizon, 500)])

fig, (ax, ax_u) = plt.subplots(2, 1, figsize=(7, 7), height_ratios=[2, 1])
y_cone = np.linspace(state0[1], 0.0, 2)
half_width = -y_cone * np.tan(np.radians(angle))
ax.fill_between(y_cone, -half_width, half_width, color="0.9", label=f"{angle:g} deg approach cone")
ax.plot(base[:, 1], base[:, 0], "--", label=f"two impulses, {baseline_dv:.2f} m/s")
ax.plot(plan.states[:, 1], plan.states[:, 0], label=f"convex with cone, {plan.delta_v:.2f} m/s")
ax.plot(0, 0, "k*", ms=10)
ax.set_xlabel("y, along-track [m]  (target at 0)")
ax.set_ylabel("x, radial [m]")
ax.set_title("V-bar approach from 5 km over one orbit (CW)")
ax.legend(fontsize=8)
ax.grid(alpha=0.3)

ax_u.step(plan.times[:-1] / horizon, np.linalg.norm(plan.controls, axis=1) * 1e3, where="post")
ax_u.set_xlabel("time [orbits]")
ax_u.set_ylabel("thrust accel [mm/s^2]")
ax_u.grid(alpha=0.3)
fig.tight_layout()
OUT.parent.mkdir(parents=True, exist_ok=True)
fig.savefig(OUT, dpi=150)
print(f"saved {OUT}")
