"""Checks for the relative-state EKF (STATUS item 7)."""
import numpy as np
import pytest

from rendezvous.config import load_scenario, mean_motion, target_radius
from rendezvous.cw import stm
from rendezvous.ekf import Ekf, jacobian, measure, residual, run_filter
from rendezvous.truth import propagate_relative

CFG = load_scenario()
MU = CFG["constants"]["mu_m3_s2"]
A = target_radius(CFG)
N = mean_motion(CFG)
SENSORS = CFG["sensors"]
R = np.diag([SENSORS["range_sigma_m"], np.radians(SENSORS["bearing_sigma_deg"]),
             np.radians(SENSORS["bearing_sigma_deg"])]) ** 2
P0 = np.diag([100.0] * 3 + [0.1] * 3) ** 2
STATE0 = np.array([0.0, -5000.0, 200.0, 0.0, 0.0, 0.0])


@pytest.mark.parametrize("state", [
    [300.0, -4000.0, 150.0, 0.1, 0.2, 0.3],
    [-50.0, -20.0, -30.0, 0.0, 0.0, 0.0],
    [0.0, -5000.0, 0.0, 0.0, 0.0, 0.0],
    [-1000.0, 5.0, 10.0, 0.0, 0.0, 0.0],
])
def test_jacobian_matches_finite_differences(state):
    state = np.array(state)
    numeric = np.column_stack([
        residual(measure(state + step), measure(state - step)) / (2 * step.sum())
        for step in 1e-4 * np.eye(6)])
    np.testing.assert_allclose(jacobian(state), numeric, rtol=1e-6, atol=1e-9)


def test_bearing_is_undefined_at_the_target():
    with pytest.raises(ValueError):
        jacobian(np.zeros(6))


def test_angle_residual_wraps():
    d = residual(np.array([10.0, np.pi - 0.01, 0.0]), np.array([10.0, -np.pi + 0.01, 0.0]))
    np.testing.assert_allclose(d, [0.0, -0.02, 0.0], atol=1e-12)


def _simulate(seed, truth_model, steps=600, dt=1.0,
              accel_sigma=CFG["filter"]["accel_sigma_m_s2"], iterations=5):
    rng = np.random.default_rng(seed)
    times = dt * np.arange(steps + 1)
    if truth_model == "cw":
        truth = np.array([stm(N, t) @ STATE0 for t in times])
    else:
        truth = propagate_relative(STATE0, times, MU, A)
    x0 = STATE0 + np.sqrt(np.diag(P0)) * rng.standard_normal(6)
    ekf = Ekf(N, dt, x0, P0, R, accel_sigma, iterations)
    return run_filter(ekf, truth, np.zeros((steps, 3)), rng)


def test_converges_against_the_nonlinear_truth():
    errors, sigmas, _ = _simulate(1, "two-body")
    late = errors[-100:]
    assert np.linalg.norm(late[:, :3], axis=1).max() < 10.0
    assert np.linalg.norm(late[:, 3:], axis=1).max() < 0.05
    assert (np.abs(late) < 4 * sigmas[-100:]).all()


def test_velocity_is_estimated_although_never_measured():
    errors, sigmas, _ = _simulate(2, "two-body")
    assert (sigmas[-1, 3:] < 0.1 * sigmas[0, 3:]).all()
    assert np.linalg.norm(errors[-1, 3:]) < 0.05


def _final_nees(iterations):
    return np.mean([_simulate(seed, "cw", steps=300, accel_sigma=0.0, iterations=iterations)[2][-1]
                    for seed in range(60)])


def test_covariance_is_consistent_when_the_model_is_exact():
    # NEES = e' P^-1 e averages to the state size (6) for a consistent filter.
    assert 5.0 < _final_nees(iterations=5) < 7.0


def test_plain_ekf_is_overconfident_here():
    # The reason for iterating: one linearisation of a precise range is not enough.
    assert _final_nees(iterations=1) > 20.0
