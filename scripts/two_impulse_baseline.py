"""Two-impulse baseline from the hold point: cost versus transfer time, and the miss
distance when the CW burns are flown in the nonlinear truth model (STATUS item 5).

Saves docs/figures/two_impulse_dv.png.
"""
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from rendezvous.config import load_scenario, mean_motion, target_radius
from rendezvous.truth import propagate_relative
from rendezvous.two_impulse import two_impulse

OUT = Path(__file__).resolve().parents[1] / "docs" / "figures" / "two_impulse_dv.png"

cfg = load_scenario()
mu, radius, n = cfg["constants"]["mu_m3_s2"], target_radius(cfg), mean_motion(cfg)
period = 2 * np.pi / n
init = cfg["initial_relative"]
state0 = np.array(init["position_m"] + init["velocity_m_s"], dtype=float)


def total_dv(tf):
    dv0, dvf = two_impulse(n, state0, tf)
    return np.linalg.norm(dv0) + np.linalg.norm(dvf)


print(f"{'tf [orbits]':>11} {'total dv [m/s]':>15} {'miss in truth [m]':>18}")
for frac in (0.25, 0.5, 1.0, 1.5):
    tf = frac * period
    dv0, _ = two_impulse(n, state0, tf)
    after_burn = state0 + np.concatenate((np.zeros(3), dv0))
    end = propagate_relative(after_burn, np.array([0.0, tf]), mu, radius)[-1]
    print(f"{frac:>11.2f} {total_dv(tf):>15.3f} {np.linalg.norm(end[:3]):>18.2f}")

fracs = np.linspace(0.2, 2.0, 721)
fig, ax = plt.subplots(figsize=(7, 4.5))
ax.semilogy(fracs, [total_dv(f * period) for f in fracs])
ax.set_ylim(0.1, 100)
ax.set_xlabel("transfer time [orbits]")
ax.set_ylabel("total delta-v [m/s]")
ax.set_title("Two-impulse transfer from the 5 km hold point (CW)")
ax.grid(alpha=0.3, which="both")
fig.tight_layout()
OUT.parent.mkdir(parents=True, exist_ok=True)
fig.savefig(OUT, dpi=150)
print(f"saved {OUT}")
