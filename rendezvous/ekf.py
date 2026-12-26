"""Relative-state EKF on range and bearing.

State (x, y, z, xdot, ydot, zdot) of the chaser in the target frame. The prediction is the
linear CW model, so only the measurement is linearised. Measurement:

    range      r     = sqrt(x^2 + y^2 + z^2)
    azimuth    alpha = atan2(y, x)            in the x-y plane, from the radial axis
    elevation  beta  = atan2(z, rho)          rho = sqrt(x^2 + y^2)

These are the angles of the chaser's position seen from the target. A sensor on the chaser
looks the opposite way, which carries the same information when attitude is known.
Derivation: docs/derivations/ekf.md.
"""
import numpy as np

from rendezvous.cw import stm
from rendezvous.guidance import input_matrix

MIN_RHO_M = 1e-6  # the angles are undefined on the z axis and at the target


def measure(state: np.ndarray) -> np.ndarray:
    """h(s): [range m, azimuth rad, elevation rad]."""
    x, y, z = state[:3]
    rho = np.hypot(x, y)
    return np.array([np.hypot(rho, z), np.arctan2(y, x), np.arctan2(z, rho)])


def jacobian(state: np.ndarray) -> np.ndarray:
    """H = dh/ds, 3x6. The velocity columns are zero."""
    x, y, z = state[:3]
    rho = np.hypot(x, y)
    if rho < MIN_RHO_M:
        raise ValueError("bearing is undefined: chaser is on the z axis or at the target")
    r = np.hypot(rho, z)
    h = np.zeros((3, 6))
    h[0, :3] = x / r, y / r, z / r
    h[1, :3] = -y / rho**2, x / rho**2, 0.0
    h[2, :3] = -x * z / (r**2 * rho), -y * z / (r**2 * rho), rho / r**2
    return h


def residual(measured: np.ndarray, predicted: np.ndarray) -> np.ndarray:
    """measured - predicted, with the angle differences wrapped to [-pi, pi)."""
    d = measured - predicted
    d[1:] = (d[1:] + np.pi) % (2 * np.pi) - np.pi
    return d


class Ekf:
    """Estimate x and covariance P, advanced in fixed steps of dt."""

    def __init__(self, n: float, dt: float, x0: np.ndarray, p0: np.ndarray,
                 r: np.ndarray, accel_sigma: float, iterations: int = 5):
        self.iterations = iterations  # measurement relinearisations; 1 is the plain EKF
        self.x = np.array(x0, dtype=float)
        self.p = np.array(p0, dtype=float)
        self.r = r
        self.phi = stm(n, dt)
        self.bd = input_matrix(n, dt)
        # Process noise: an unknown acceleration, constant over each step, covering what
        # CW leaves out.
        self.q = accel_sigma**2 * self.bd @ self.bd.T

    def predict(self, u: np.ndarray) -> None:
        self.x = self.phi @ self.x + self.bd @ u
        self.p = self.phi @ self.p @ self.phi.T + self.q

    def update(self, z: np.ndarray) -> np.ndarray:
        """Fuse one measurement. Returns the innovation before the update.

        Iterated EKF: h is relinearised at each new estimate. A precise range with a large
        position uncertainty needs this, because the range sphere is visibly curved over
        that uncertainty and a single linearisation leaves the filter overconfident.
        """
        predicted = self.x
        innovation = residual(z, measure(predicted))
        x = predicted
        for _ in range(self.iterations):
            h = jacobian(x)
            s = h @ self.p @ h.T + self.r
            k = np.linalg.solve(s, h @ self.p).T  # P H' S^-1
            x = predicted + k @ (residual(z, measure(x)) - h @ (predicted - x))
        self.x = x
        # Joseph form keeps P symmetric and positive under round-off.
        a = np.eye(6) - k @ h
        self.p = a @ self.p @ a.T + k @ self.r @ k.T
        return innovation


def run_filter(ekf: Ekf, truth: np.ndarray, controls: np.ndarray, rng: np.random.Generator):
    """Run ekf against a truth trajectory with simulated noisy measurements.

    truth: (N+1, 6) states at the filter step times; controls: (N, 3) applied between them.
    Returns (errors, sigmas, nees) for steps 1..N, errors being estimate - truth.
    """
    noise_sigma = np.sqrt(np.diag(ekf.r))
    errors, sigmas, nees = [], [], []
    for true_state, u in zip(truth[1:], controls):
        ekf.predict(u)
        ekf.update(measure(true_state) + noise_sigma * rng.standard_normal(3))
        e = ekf.x - true_state
        errors.append(e)
        sigmas.append(np.sqrt(np.diag(ekf.p)))
        nees.append(e @ np.linalg.solve(ekf.p, e))
    return np.array(errors), np.array(sigmas), np.array(nees)
