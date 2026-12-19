"""Checks for the nonlinear truth model and its agreement with CW at small separation."""
import numpy as np
import pytest

from rendezvous.config import load_scenario, mean_motion, target_radius
from rendezvous.cw import stm
from rendezvous.truth import (
    circular_target,
    inertial_to_relative,
    propagate,
    propagate_relative,
    relative_to_inertial,
)

CFG = load_scenario()
MU = CFG["constants"]["mu_m3_s2"]
A = target_radius(CFG)
N = mean_motion(CFG)
PERIOD = 2 * np.pi / N
TIMES = np.linspace(0.0, PERIOD, 200)


def _shape(d: float) -> np.ndarray:
    """A 3-D initial relative state whose size scales with d [m]."""
    return d * np.array([0.1, -1.0, 0.2, 0.05 * N, -0.05 * N, 0.05 * N])


def _cw_error(d: float) -> float:
    """Largest position difference between truth and CW over one orbit [m]."""
    rel0 = _shape(d)
    truth = propagate_relative(rel0, TIMES, MU, A)
    cw = np.array([stm(N, t) @ rel0 for t in TIMES])
    return float(np.abs(truth[:, :3] - cw[:, :3]).max())


def test_circular_target_closes_after_one_period():
    s0 = circular_target(MU, A)
    s1 = propagate(s0, np.array([0.0, PERIOD]), MU)[-1]
    np.testing.assert_allclose(s1[:3], s0[:3], rtol=0, atol=1e-3)
    np.testing.assert_allclose(s1[3:], s0[3:], rtol=0, atol=1e-6)


def test_frame_round_trip():
    rng = np.random.default_rng(0)
    target = circular_target(MU, A)
    rel = rng.normal(size=6) * [1e3, 1e3, 1e3, 1.0, 1.0, 1.0]
    back = inertial_to_relative(target, relative_to_inertial(target, rel))
    np.testing.assert_allclose(back, rel, rtol=1e-9, atol=1e-6)


def test_zero_relative_state_stays_zero():
    traj = propagate_relative(np.zeros(6), TIMES, MU, A)
    np.testing.assert_allclose(traj, 0.0, atol=1e-5)


def test_agrees_with_cw_at_small_separation():
    assert _cw_error(10.0) < 1e-2


def test_cw_error_is_second_order_in_separation():
    # Linearisation drops terms of order (separation)^2, so doubling the separation
    # should about quadruple the error. This is a check on the CW derivation itself.
    ratio = _cw_error(200.0) / _cw_error(100.0)
    assert ratio == pytest.approx(4.0, rel=0.15)
