"""Animate one closed-loop flight in the target's frame. Saves docs/figures/approach.gif.

Three views of the same truth trajectory: the whole approach, the last 100 m, and speed against
the distance still to go, with the speed limit the guidance has to respect. The orange arrow is
the thrust acceleration on the chaser (the direction it is pushed, not the exhaust).

    PYTHONPATH=. .venv/bin/python scripts/animate_approach.py --seed 1000
"""
import argparse
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.animation import FuncAnimation, PillowWriter

from rendezvous.closed_loop import fly
from rendezvous.config import load_scenario

OUT = Path(__file__).resolve().parents[1] / "docs" / "figures" / "approach.gif"
SECONDS_PER_FRAME = 30.0
FPS = 15
FULL_ARROW = 0.005  # thrust acceleration (m/s^2) drawn at full arrow length


def side_view(ax, flight, ylim_m, xlim_m, title):
    """Axes showing along-track (horizontal) against radial (vertical), target at the origin."""
    tan = np.tan(np.radians(flight.half_angle_deg))
    far = ylim_m[0]
    ax.fill([0, far, far], [0, -far * tan, far * tan], color="tab:green", alpha=0.15,
            label=f"{flight.half_angle_deg:.0f} deg approach cone")
    ax.plot(0, 0, "k*", ms=13, label="target")
    ax.plot(flight.goal[1], flight.goal[0], "kx", ms=8, label="standoff, 10 m")
    ax.set(xlim=ylim_m, ylim=xlim_m, title=title, aspect="equal",
           xlabel="along-track [m]", ylabel="radial (up) [m]")
    trail, = ax.plot([], [], color="tab:blue", lw=1.5)
    dot, = ax.plot([], [], "o", color="tab:blue", ms=8, label="chaser")
    arrow = ax.quiver([0], [0], [0], [0], color="tab:orange", angles="xy", scale_units="xy",
                      scale=1, width=0.006, zorder=5)
    return trail, dot, arrow, 0.09 * (ylim_m[1] - ylim_m[0])


def animate(cfg, flight):
    y, x = flight.truth[:, 1], flight.truth[:, 0]
    speed = np.linalg.norm(flight.truth[:, 3:], axis=1)
    to_go = np.maximum(flight.goal[1] - y, 0.1)
    limit = cfg["closed_loop"]["speed_limit"]

    fig = plt.figure(figsize=(9, 7), dpi=90)
    grid = fig.add_gridspec(2, 2, height_ratios=(1.15, 1))
    views = [
        side_view(fig.add_subplot(grid[0, :]), flight, (-5300, 300), (-1400, 700),
                  "Whole approach"),
        side_view(fig.add_subplot(grid[1, 0]), flight, (-100, 8), (-32, 32), "Last 100 m"),
    ]
    fig.axes[0].legend(loc="lower right", fontsize=8)

    ax = fig.add_subplot(grid[1, 1])
    d = np.logspace(np.log10(0.1), np.log10(6000), 200)
    ax.loglog(d, limit["v0_m_s"] + limit["k_per_s"] * d, "--", color="tab:red", label="speed limit")
    ax.set(xlim=(6000, 0.1), ylim=(1e-3, 10), title="Braking",
           xlabel="distance still to go [m]", ylabel="speed [m/s]")
    ax.legend(loc="upper right", fontsize=8)
    speed_trail, = ax.plot([], [], color="tab:blue", lw=1.5)
    speed_dot, = ax.plot([], [], "o", color="tab:blue", ms=7)

    text = fig.suptitle("", family="monospace", fontsize=11)
    fig.tight_layout(rect=(0, 0, 1, 0.95))

    step = round(SECONDS_PER_FRAME / (flight.times[1] - flight.times[0]))
    frames = list(range(0, len(flight.times), step)) + [len(flight.times) - 1] * (2 * FPS)

    def draw(k):
        u = flight.controls[min(k, len(flight.controls) - 1)]
        push = np.array([u[1], u[0]])  # (horizontal, vertical)
        size = np.linalg.norm(push)
        for trail, dot, arrow, full in views:
            trail.set_data(y[:k + 1], x[:k + 1])
            dot.set_data([y[k]], [x[k]])
            arrow.set_offsets([[y[k], x[k]]])
            length = full * min(size / FULL_ARROW, 1.0)
            vector = push / size * length if size > 1e-5 else np.zeros(2)
            arrow.set_UVC([vector[0]], [vector[1]])
        speed_trail.set_data(to_go[:k + 1], speed[:k + 1])
        speed_dot.set_data([to_go[k]], [speed[k]])
        text.set_text(f"t = {flight.times[k] / 60:4.1f} min    behind = {-y[k]:6.0f} m    "
                      f"speed = {speed[k]:5.3f} m/s")

    return fig, FuncAnimation(fig, draw, frames=frames)


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--seed", type=int, default=1000)
    args = parser.parse_args()

    cfg = load_scenario()
    flight = fly(cfg, args.seed, thrust_errors=True)
    fig, animation = animate(cfg, flight)
    animation.save(OUT, writer=PillowWriter(fps=FPS))
    plt.close(fig)
    print(f"saved {OUT}")


if __name__ == "__main__":
    main()
