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
from rendezvous.truth import propagate_burn


@dataclass
class Flight:
    times: np.ndarray      # (M+1,) s, at the filter rate
    truth: np.ndarray      # (M+1, 6)
    estimate: np.ndarray   # (M+1, 6)
    controls: np.ndarray   # (M, 3) thrust acceleration actually applied, m/s^2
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


def apply_thrust_error(u: np.ndarray, scale: float, tilt: float, azimuth: float) -> np.ndarray:
    """What the thruster really does when commanded u.

    scale: fractional magnitude error. tilt: angle off the commanded direction [rad].
    azimuth: which way it tilts, measured around the command [rad].
    """
    size = np.linalg.norm(u)
    if size == 0.0:
        return np.array(u, dtype=float)
    axis = u / size
    reference = np.array([0.0, 0.0, 1.0] if abs(axis[2]) < 0.9 else [1.0, 0.0, 0.0])
    e1 = np.cross(axis, reference)
    e1 /= np.linalg.norm(e1)
    e2 = np.cross(axis, e1)
    direction = np.cos(tilt) * axis + np.sin(tilt) * (np.cos(azimuth) * e1 + np.sin(azimuth) * e2)
    return (1.0 + scale) * size * direction


def fly(cfg: dict, seed: int, replan: bool = True, thrust_errors: bool = False) -> Flight:
    """One approach. replan=False plans once from the first estimate and flies it open loop.

    With thrust_errors, one scale error and one misalignment are drawn per flight and held for
    all of it (cfg["monte_carlo"]). The filter only ever sees the commanded thrust.
    """
    mu, radius, n = cfg["constants"]["mu_m3_s2"], target_radius(cfg), mean_motion(cfg)
    init, term, sensors, filt, loop = (
        cfg[k] for k in ("initial_relative", "terminal", "sensors", "filter", "closed_loop"))
    u_max = cfg["chaser"]["thrust_max_n"] / cfg["chaser"]["mass_kg"]
    horizon, steps, angle = term["horizon_s"], term["steps"], term["cone_half_angle_deg"]
    goal = np.array(loop["standoff_m"], dtype=float)
    limit = loop.get("speed_limit")
    if limit is not None:
        limit = limit["v0_m_s"], limit["k_per_s"]

    plan_dt = horizon / steps
    substeps = round(plan_dt * sensors["rate_hz"])
    dt = plan_dt / substeps

    angle_sigma = np.radians(sensors["bearing_sigma_deg"])
    r = np.diag([sensors["range_sigma_m"], angle_sigma, angle_sigma]) ** 2
    p0 = np.diag([filt["initial_pos_sigma_m"]] * 3 + [filt["initial_vel_sigma_m_s"]] * 3) ** 2
    rng = np.random.default_rng(seed)
    noise = np.sqrt(np.diag(r))
    scale, tilt, azimuth = 0.0, 0.0, 0.0
    if thrust_errors:
        mc = cfg["monte_carlo"]
        thrust_rng = np.random.default_rng([seed, 1])  # leaves the other draws unchanged
        scale = mc["thrust_scale_sigma"] * thrust_rng.standard_normal()
        tilt = np.radians(mc["thrust_pointing_sigma_deg"]) * abs(thrust_rng.standard_normal())
        azimuth = thrust_rng.uniform(0.0, 2.0 * np.pi)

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
            # Aim to arrive early, then keep replanning a short horizon to hold position.
            ahead = max(steps - loop.get("arrive_early_steps", 0) - k, loop.get("hold_horizon_steps", 1))
            plan = solve_approach(n, ekf.x, ahead * plan_dt, ahead, u_max, angle,
                                  goal=goal, soft=True,
                                  speed_limit=limit)
            u = plan.controls[0]
        else:
            if plan is None:
                plan = solve_approach(n, ekf.x, horizon, steps, u_max, angle, goal=goal, soft=True,
                                  speed_limit=limit)
            u = plan.controls[k]

        applied = apply_thrust_error(u, scale, tilt, azimuth)
        for state in propagate_burn(state, applied, dt, substeps, mu, radius):
            ekf.predict(u)
            ekf.update(measure(state) + noise * rng.standard_normal(3))
            truth.append(state)
            estimate.append(ekf.x)
            controls.append(applied)

    return Flight(dt * np.arange(len(truth)), np.array(truth), np.array(estimate),
                  np.array(controls), goal, angle, abort_step)
