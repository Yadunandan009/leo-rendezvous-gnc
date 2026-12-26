"""EKF along the convex approach, flown open loop in the truth model (STATUS item 7).

The filter gets noisy range and bearing from the truth trajectory and knows the commanded
thrust. Prints error and consistency figures and saves docs/figures/ekf_errors.png.
"""
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from rendezvous.config import load_scenario, mean_motion, target_radius
from rendezvous.ekf import Ekf, run_filter
from rendezvous.guidance import solve_approach
from rendezvous.truth import propagate_controlled

OUT = Path(__file__).resolve().parents[1] / "docs" / "figures" / "ekf_errors.png"

cfg = load_scenario()
mu, radius, n = cfg["constants"]["mu_m3_s2"], target_radius(cfg), mean_motion(cfg)
init, term, sensors, filt = (cfg[k] for k in ("initial_relative", "terminal", "sensors", "filter"))
state0 = np.array(init["position_m"] + init["velocity_m_s"], dtype=float)
u_max = cfg["chaser"]["thrust_max_n"] / cfg["chaser"]["mass_kg"]

plan = solve_approach(n, state0, term["horizon_s"], term["steps"], u_max, term["cone_half_angle_deg"])
# Split each guidance step into filter steps, holding the thrust.
plan_dt = plan.times[1]
substeps = round(plan_dt * sensors["rate_hz"])
dt = plan_dt / substeps
controls = np.repeat(plan.controls, substeps, axis=0)
truth = propagate_controlled(state0, controls, dt, mu, radius)

angle_sigma = np.radians(sensors["bearing_sigma_deg"])
r = np.diag([sensors["range_sigma_m"], angle_sigma, angle_sigma]) ** 2
p0 = np.diag([filt["initial_pos_sigma_m"]] * 3 + [filt["initial_vel_sigma_m_s"]] * 3) ** 2
t = dt * np.arange(1, len(controls) + 1) / term["horizon_s"]
settled = t > 0.1

SEEDS = 10


def run(seed, accel_sigma, iterations):
    rng = np.random.default_rng(seed)
    x0 = state0 + np.sqrt(np.diag(p0)) * rng.standard_normal(6)
    return run_filter(Ekf(n, dt, x0, p0, r, accel_sigma, iterations), truth, controls, rng)


chosen = filt["accel_sigma_m_s2"], filt["iterations"]
cases = (("chosen settings", *chosen), ("plain EKF", chosen[0], 1), ("small process noise", 1e-5, chosen[1]))
print(f"after 0.1 orbit, {SEEDS} noise seeds")
for name, accel_sigma, iterations in cases:
    runs = [run(seed, accel_sigma, iterations) for seed in range(SEEDS)]
    err = np.array([e[settled] for e, _, _ in runs])
    sig = np.array([s[settled] for _, s, _ in runs])
    print(f"{name:>20}: RMS position {np.sqrt(np.mean(np.sum(err[..., :3] ** 2, axis=-1))):.2f} m, "
          f"velocity {np.sqrt(np.mean(np.sum(err[..., 3:] ** 2, axis=-1))) * 1e3:.2f} mm/s, "
          f"{100 * np.mean(np.abs(err) < 3 * sig):.1f} % inside 3 sigma, "
          f"mean NEES {np.mean([v[settled].mean() for _, _, v in runs]):.1f} (ideal 6)")

errors, sigmas, _ = run(0, *chosen)  # the run shown in the figure

fig, axes = plt.subplots(3, 1, figsize=(7, 7), sharex=True)
for i, (ax, name) in enumerate(zip(axes, ("x radial", "y along-track", "z cross-track"))):
    ax.plot(t, errors[:, i], lw=0.8, label="estimate - truth")
    ax.plot(t, 3 * sigmas[:, i], "k--", lw=0.8, label="+/- 3 sigma")
    ax.plot(t, -3 * sigmas[:, i], "k--", lw=0.8)
    lim = 4 * np.percentile(3 * sigmas[settled, i], 95)
    ax.set_ylim(-lim, lim)
    ax.set_ylabel(f"{name} [m]")
    ax.grid(alpha=0.3)
axes[0].set_title("EKF position error along the 15 deg approach")
axes[0].legend(fontsize=8)
axes[-1].set_xlabel("time [orbits]")
fig.tight_layout()
OUT.parent.mkdir(parents=True, exist_ok=True)
fig.savefig(OUT, dpi=150)
print(f"saved {OUT}")
