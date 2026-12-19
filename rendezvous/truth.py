"""Nonlinear two-body truth model.

Target and chaser are each propagated as a point mass about Earth in an inertial
frame (no perturbations), then expressed in the target-centred rotating frame used by
cw.py: x radial outward, y along-track, z cross-track, origin at the target.
Inertial state order: (rx, ry, rz, vx, vy, vz). Relative state order: (x, y, z, xdot, ydot, zdot),
with velocities taken in the rotating frame, so they are directly comparable to cw.stm.
"""
import numpy as np
from scipy.integrate import solve_ivp

RTOL = 1e-12
ATOL = 1e-9


def circular_target(mu: float, radius: float) -> np.ndarray:
    return np.array([radius, 0.0, 0.0, 0.0, np.sqrt(mu / radius), 0.0])


def propagate(state0: np.ndarray, times: np.ndarray, mu: float) -> np.ndarray:
    """Inertial two-body propagation. Returns an (len(times), 6) array."""

    def rhs(_, s):
        r = s[:3]
        return np.concatenate((s[3:], -mu * r / np.linalg.norm(r) ** 3))

    sol = solve_ivp(rhs, (times[0], times[-1]), state0, t_eval=times,
                    method="DOP853", rtol=RTOL, atol=ATOL)
    if not sol.success:
        raise RuntimeError(sol.message)
    return sol.y.T


def _target_frame(target: np.ndarray):
    """Rotation (inertial -> target frame) and frame angular rate, in target-frame axes."""
    r, v = target[:3], target[3:]
    h = np.cross(r, v)
    x = r / np.linalg.norm(r)
    z = h / np.linalg.norm(h)
    rot = np.vstack((x, np.cross(z, x), z))
    omega = np.array([0.0, 0.0, np.linalg.norm(h) / (r @ r)])
    return rot, omega


def inertial_to_relative(target: np.ndarray, chaser: np.ndarray) -> np.ndarray:
    rot, omega = _target_frame(target)
    rho = rot @ (chaser[:3] - target[:3])
    rho_dot = rot @ (chaser[3:] - target[3:]) - np.cross(omega, rho)
    return np.concatenate((rho, rho_dot))


def relative_to_inertial(target: np.ndarray, rel: np.ndarray) -> np.ndarray:
    rot, omega = _target_frame(target)
    rho, rho_dot = rel[:3], rel[3:]
    r = target[:3] + rot.T @ rho
    v = target[3:] + rot.T @ (rho_dot + np.cross(omega, rho))
    return np.concatenate((r, v))


def propagate_relative(rel0: np.ndarray, times: np.ndarray, mu: float, radius: float) -> np.ndarray:
    """Truth relative trajectory for a chaser starting at rel0 about a circular target."""
    target0 = circular_target(mu, radius)
    chaser0 = relative_to_inertial(target0, rel0)
    target = propagate(target0, times, mu)
    chaser = propagate(chaser0, times, mu)
    return np.array([inertial_to_relative(t, c) for t, c in zip(target, chaser)])
