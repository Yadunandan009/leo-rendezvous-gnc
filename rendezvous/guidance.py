"""Fuel-optimal V-bar approach as a second-order cone program.

    minimise    sum_k |u_k| dt
    subject to  s_{k+1} = Phi(dt) s_k + Bd(dt) u_k       (CW, thrust held over each step)
                |u_k| <= u_max
                sqrt(x_k^2 + z_k^2) <= -y_k tan(theta)   (cone behind the target)
                s_0 = current state, s_N = 0

u is a thrust acceleration [m/s^2] in the target frame. The cost assumes one thruster that
can point anywhere; fixed thrusters on three axes would use the 1-norm instead. Mass is
held constant (the propellant used is under 0.5 % of it, even with a 5 deg cone).
Formulation: docs/derivations/convex_formulation.md.
"""
from dataclasses import dataclass

import cvxpy as cp
import numpy as np

from rendezvous.cw import stm


def input_matrix(n: float, dt: float) -> np.ndarray:
    """6x3 Bd: effect of an acceleration held constant over dt.

    Bd = integral over [0, dt] of the velocity columns of Phi.
    """
    nt = n * dt
    s, c = np.sin(nt), np.cos(nt)
    position = np.array([
        [(1 - c) / n**2,      2 * (nt - s) / n**2,                0],
        [2 * (s - nt) / n**2, (4 * (1 - c) - 1.5 * nt**2) / n**2, 0],
        [0,                   0,                                  (1 - c) / n**2],
    ])
    velocity = stm(n, dt)[:3, 3:]  # integral of Phi_vv = Phi_rv
    return np.vstack((position, velocity))


@dataclass
class Plan:
    times: np.ndarray     # (N+1,) s
    states: np.ndarray    # (N+1, 6)
    controls: np.ndarray  # (N, 3) m/s^2

    @property
    def delta_v(self) -> float:
        return float(np.linalg.norm(self.controls, axis=1).sum() * (self.times[1] - self.times[0]))


def solve_approach(n: float, state0: np.ndarray, horizon: float, steps: int,
                   u_max: float, half_angle_deg: float | None) -> Plan:
    """Solve the approach problem. half_angle_deg=None removes the cone.

    Raises ValueError if no trajectory satisfies the constraints.
    """
    dt = horizon / steps
    # Solve in scaled units so that every variable is of order one.
    length = max(np.linalg.norm(state0[:3]), 1.0)
    s_scale = length * np.array([1, 1, 1, n, n, n])
    u_scale = length * n**2
    a = stm(n, dt) * s_scale[None, :] / s_scale[:, None]
    b = input_matrix(n, dt) * u_scale / s_scale[:, None]

    s = cp.Variable((steps + 1, 6))
    u = cp.Variable((steps, 3))
    constraints = [
        s[0] == state0 / s_scale,
        s[steps] == 0,
        s[1:] == s[:-1] @ a.T + u @ b.T,
        cp.norm(u, 2, axis=1) <= u_max / u_scale,
    ]
    if half_angle_deg is not None:
        constraints.append(
            cp.norm(s[:, [0, 2]], 2, axis=1) <= -np.tan(np.radians(half_angle_deg)) * s[:, 1])

    problem = cp.Problem(cp.Minimize(cp.sum(cp.norm(u, 2, axis=1))), constraints)
    problem.solve(solver=cp.CLARABEL)
    if problem.status != cp.OPTIMAL:
        raise ValueError(f"no feasible approach (solver status: {problem.status})")
    return Plan(np.linspace(0.0, horizon, steps + 1), s.value * s_scale, u.value * u_scale)
