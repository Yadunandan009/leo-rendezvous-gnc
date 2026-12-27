"""Fuel-optimal V-bar approach as a second-order cone program.

    minimise    sum_k |u_k| dt
    subject to  s_{k+1} = Phi(dt) s_k + Bd(dt) u_k       (CW, thrust held over each step)
                |u_k| <= u_max
                sqrt(x_k^2 + z_k^2) <= -y_k tan(theta)   (cone behind the target)
                |v_k| <= v0 + k (y_goal - y_k)           (optional speed limit)
                s_0 = current state, s_N = goal (at rest)

The speed limit uses the distance still to go along the approach axis, not the straight-line
distance: |v| <= v0 + k |p - goal| would not be convex.

The cone's tip is at the target, whatever the goal. With soft=True the cone and the end
condition may be broken at a large linear cost, so that a solution always exists: needed
when replanning from a noisy estimate, which can lie outside the cone or too late to stop.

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
    cone_slack: float = 0.0  # largest planned distance outside the cone after the start, m
    end_miss: float = 0.0    # planned distance from the goal at the last step, m

    @property
    def delta_v(self) -> float:
        return float(np.linalg.norm(self.controls, axis=1).sum() * (self.times[1] - self.times[0]))


SLACK_WEIGHT = 1e3  # large enough that slack stays zero whenever the hard problem is solvable


def solve_approach(n: float, state0: np.ndarray, horizon: float, steps: int,
                   u_max: float, half_angle_deg: float | None,
                   goal: np.ndarray = (0.0, 0.0, 0.0), soft: bool = False,
                   speed_limit: tuple[float, float] | None = None) -> Plan:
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
    end = np.concatenate((goal, np.zeros(3))) / s_scale
    constraints = [
        s[0] == state0 / s_scale,
        s[1:] == s[:-1] @ a.T + u @ b.T,
        cp.norm(u, 2, axis=1) <= u_max / u_scale,
    ]
    cost = cp.sum(cp.norm(u, 2, axis=1))

    cone_slack = None
    if half_angle_deg is not None:
        outside = (cp.norm(s[:, [0, 2]], 2, axis=1)
                   + np.tan(np.radians(half_angle_deg)) * s[:, 1])
        if soft:
            # s[0] is given, so only later steps can be steered back inside.
            cone_slack = cp.Variable(steps, nonneg=True)
            constraints.append(outside[1:] <= cone_slack)
            cost += SLACK_WEIGHT * cp.sum(cone_slack)
        else:
            constraints.append(outside <= 0)

    if speed_limit is not None:
        v0, k = speed_limit
        to_go = goal[1] - length * s[:, 1]                  # metres along the axis
        excess = cp.norm(s[:, 3:], 2, axis=1) - (v0 + k * to_go) / (length * n)
        if soft:
            over = cp.Variable(steps, nonneg=True)          # s[0] is given
            constraints.append(excess[1:] <= over)
            cost += SLACK_WEIGHT * cp.sum(over)
        else:
            constraints.append(excess <= 0)

    if soft:
        cost += SLACK_WEIGHT * cp.norm(s[steps] - end, 2)
    else:
        constraints.append(s[steps] == end)

    problem = cp.Problem(cp.Minimize(cost), constraints)
    problem.solve(solver=cp.CLARABEL)
    accepted = (cp.OPTIMAL, cp.OPTIMAL_INACCURATE) if soft else (cp.OPTIMAL,)
    if problem.status not in accepted:
        raise ValueError(f"no feasible approach (solver status: {problem.status})")

    states = s.value * s_scale
    slack = 0.0 if cone_slack is None else max(float(cone_slack.value.max()), 0.0) * length
    return Plan(np.linspace(0.0, horizon, steps + 1), states, u.value * u_scale,
                cone_slack=slack,
                end_miss=float(np.linalg.norm(states[-1, :3] - np.asarray(goal))))
