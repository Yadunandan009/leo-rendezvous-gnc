"""Guidance and EKF flying together against the truth model (STATUS item 8).

Every guidance step: replan from the current estimate over the time that is left, apply the
first thrust, fly the truth model, and filter the measurements taken on the way. The
approach ends at a standoff point; docking itself is not simulated.
"""
from dataclasses import dataclass

import numpy as np

from rendezvous.config import mean_motion, target_radius
from rendezvous.ekf import Ekf, measure
from rendezvous.guidance import solve_approach
from rendezvous.truth import propagate_controlled


@dataclass
class Flight:
    times: np.ndarray      # (M+1,) s, at the filter rate
    truth: np.ndarray      # (M+1, 6)
    estimate: np.ndarray   # (M+1, 6)
    controls: np.ndarray   # (M, 3) applied thrust acceleration, m/s^2
    goal: np.ndarray       # (3,) standoff point
    half_angle_deg: float
    abort_step: int | None  # first guidance step whose estimate was far outside the cone

    @property
    def delta_v(self) -> float:
        return float(np.linalg.norm(self.controls, axis=1).sum() * (self.times[1] - self.times[0]))

    @property
    def end_miss(self) -> float:
        return float(np.linalg.norm(self.truth[-1, :3] - self.goal))

    @property
    def end_speed(self) -> float:
        return float(np.linalg.norm(self.truth[-1, 3:]))

    @property
    def cone_violation(self) -> np.ndarray:
        """Distance of the true position outside the cone, m (0 inside), at every time."""
        x, y, z = self.truth[:, :3].T
        return np.maximum(np.hypot(x, z) + np.tan(np.radians(self.half_angle_deg)) * y, 0.0)


def fly(cfg: dict, seed: int, replan: bool = True) -> Flight:
    """One approach. replan=False plans once from the first estimate and flies it open loop."""
    mu, radius, n = cfg["constants"]["mu_m3_s2"], target_radius(cfg), mean_motion(cfg)
    init, term, sensors, filt, loop = (
        cfg[k] for k in ("initial_relative", "terminal", "sensors", "filter", "closed_loop"))
    u_max = cfg["chaser"]["thrust_max_n"] / cfg["chaser"]["mass_kg"]
    horizon, steps, angle = term["horizon_s"], term["steps"], term["cone_half_angle_deg"]
    goal = np.array(loop["standoff_m"], dtype=float)

    plan_dt = horizon / steps
    substeps = round(plan_dt * sensors["rate_hz"])
    dt = plan_dt / substeps

    angle_sigma = np.radians(sensors["bearing_sigma_deg"])
    r = np.diag([sensors["range_sigma_m"], angle_sigma, angle_sigma]) ** 2
    p0 = np.diag([filt["initial_pos_sigma_m"]] * 3 + [filt["initial_vel_sigma_m_s"]] * 3) ** 2
    rng = np.random.default_rng(seed)
    noise = np.sqrt(np.diag(r))

    # The chaser is not exactly where the plan says: disperse the truth, not the belief.
    nominal = np.array(init["position_m"] + init["velocity_m_s"], dtype=float)
    state = nominal + np.sqrt(np.diag(p0)) * rng.standard_normal(6)
    ekf = Ekf(n, dt, nominal, p0, r, filt["accel_sigma_m_s2"], filt["iterations"])
    ekf.update(measure(state) + noise * rng.standard_normal(3))

    truth, estimate, controls = [state], [ekf.x], []
    plan, abort_step = None, None
    for k in range(steps):
        outside = np.hypot(ekf.x[0], ekf.x[2]) + np.tan(np.radians(angle)) * ekf.x[1]
        if abort_step is None and outside > loop["abort_violation_m"]:
            abort_step = k  # flagged only: no abort manoeuvre is implemented
        if replan:
            plan = solve_approach(n, ekf.x, (steps - k) * plan_dt, steps - k, u_max, angle,
                                  goal=goal, soft=True)
            u = plan.controls[0]
        else:
            if plan is None:
                plan = solve_approach(n, ekf.x, horizon, steps, u_max, angle, goal=goal, soft=True)
            u = plan.controls[k]

        segment = propagate_controlled(state, np.tile(u, (substeps, 1)), dt, mu, radius)[1:]
        for state in segment:
            ekf.predict(u)
            ekf.update(measure(state) + noise * rng.standard_normal(3))
            truth.append(state)
            estimate.append(ekf.x)
            controls.append(u)

    return Flight(dt * np.arange(len(truth)), np.array(truth), np.array(estimate),
                  np.array(controls), goal, angle, abort_step)
