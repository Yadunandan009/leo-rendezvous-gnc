"""Checks for thrust errors and Monte Carlo scoring (STATUS item 9)."""
import numpy as np
import pytest

from rendezvous.closed_loop import apply_thrust_error
from rendezvous.config import load_scenario, target_radius
from rendezvous.monte_carlo import CRITERIA, passes, wilson_interval
from rendezvous.truth import propagate_burn, propagate_controlled

CFG = load_scenario()
MU = CFG["constants"]["mu_m3_s2"]
A = target_radius(CFG)


@pytest.mark.parametrize("u", [[1e-3, -2e-3, 5e-4], [0.0, 0.0, 3e-3], [-4e-3, 0.0, 0.0]])
@pytest.mark.parametrize("azimuth", [0.0, 2.0, 5.0])
def test_thrust_error_has_the_requested_size_and_angle(u, azimuth):
    u = np.array(u)
    out = apply_thrust_error(u, 0.02, np.radians(1.0), azimuth)
    assert np.linalg.norm(out) == pytest.approx(1.02 * np.linalg.norm(u))
    cos = out @ u / (np.linalg.norm(out) * np.linalg.norm(u))
    assert np.degrees(np.arccos(cos)) == pytest.approx(1.0, abs=1e-5)


def test_no_thrust_stays_no_thrust():
    np.testing.assert_array_equal(apply_thrust_error(np.zeros(3), 0.02, 0.1, 1.0), np.zeros(3))


def test_one_integration_per_burn_matches_step_by_step():
    state = np.array([300.0, -2000.0, 50.0, 0.1, 0.2, -0.1])
    u = np.array([1e-3, -5e-4, 2e-4])
    stepped = propagate_controlled(state, np.tile(u, (20, 1)), 1.0, MU, A)[1:]
    np.testing.assert_allclose(propagate_burn(state, u, 1.0, 20, MU, A), stepped, atol=1e-6)


def test_every_criterion_has_a_limit_and_nan_fails():
    limits = CFG["monte_carlo"]["success"]
    assert set(CRITERIA.values()) == set(limits)
    at_limit = {name: limits[key] for name, key in CRITERIA.items()}
    assert all(passes(at_limit, limits).values())
    assert not any(passes({name: np.nan for name in CRITERIA}, limits).values())


def test_wilson_interval():
    low, high = wilson_interval(190, 200)
    assert low == pytest.approx(0.910, abs=1e-3)
    assert high == pytest.approx(0.973, abs=1e-3)
    assert wilson_interval(200, 200)[1] == 1.0
