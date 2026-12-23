"""Checks for the convex approach guidance (STATUS item 6)."""
import numpy as np
import pytest
from scipy.integrate import quad_vec

from rendezvous.config import load_scenario, mean_motion, target_radius
from rendezvous.cw import stm
from rendezvous.guidance import input_matrix, solve_approach
from rendezvous.truth import propagate_controlled, propagate_relative

CFG = load_scenario()
MU = CFG["constants"]["mu_m3_s2"]
A = target_radius(CFG)
N = mean_motion(CFG)
PERIOD = 2 * np.pi / N
STATE0 = np.array([0.0, -5000.0, 0.0, 0.0, 0.0, 0.0])
U_MAX = CFG["chaser"]["thrust_max_n"] / CFG["chaser"]["mass_kg"]
STEPS = 100


def _solve(angle, horizon=PERIOD):
    return solve_approach(N, STATE0, horizon, STEPS, U_MAX, angle)


@pytest.mark.parametrize("dt", [1.0, 55.0, 600.0, 0.8 * PERIOD])
def test_input_matrix_is_the_integral_of_the_velocity_columns(dt):
    numeric = quad_vec(lambda t: stm(N, t)[:, 3:], 0.0, dt, epsabs=1e-11, epsrel=1e-11)[0]
    np.testing.assert_allclose(input_matrix(N, dt), numeric, rtol=1e-8, atol=1e-8)


def test_input_matrix_small_step_is_plain_kinematics():
    dt = 0.01
    expected = np.vstack((0.5 * dt**2 * np.eye(3), dt * np.eye(3)))
    # atol leaves room for the Coriolis cross terms, of order n dt^2.
    np.testing.assert_allclose(input_matrix(N, dt), expected, rtol=1e-3, atol=2 * N * dt**2)


@pytest.mark.parametrize("angle", [None, 15.0])
def test_plan_satisfies_the_constraints(angle):
    plan = _solve(angle)
    phi, bd = stm(N, plan.times[1]), input_matrix(N, plan.times[1])
    predicted = plan.states[:-1] @ phi.T + plan.controls @ bd.T
    np.testing.assert_allclose(plan.states[1:], predicted, atol=1e-3)
    np.testing.assert_allclose(plan.states[0], STATE0, atol=1e-3)
    np.testing.assert_allclose(plan.states[-1], 0.0, atol=1e-3)
    assert np.linalg.norm(plan.controls, axis=1).max() <= U_MAX * (1 + 1e-6)
    if angle is not None:
        x, y, z = plan.states[:, 0], plan.states[:, 1], plan.states[:, 2]
        assert (np.hypot(x, z) <= -y * np.tan(np.radians(angle)) + 1e-2).all()


def test_without_cone_it_is_no_worse_than_two_impulses():
    # Two impulses cost n|y0|/(3 pi) over one orbit (Wakker 15.26); allow for finite burns.
    assert _solve(None).delta_v <= 1.01 * N * 5000.0 / (3 * np.pi)


def test_tighter_cone_costs_more_fuel():
    free, wide, narrow = (_solve(a).delta_v for a in (None, 30.0, 10.0))
    assert free <= wide + 1e-6
    assert wide < narrow


def test_impossible_horizon_is_reported():
    # 0.05 m/s^2 for 100 s cannot cover 5 km and stop.
    with pytest.raises(ValueError):
        _solve(15.0, horizon=100.0)


def test_controlled_truth_without_thrust_matches_free_flight():
    traj = propagate_controlled(STATE0, np.zeros((5, 3)), 100.0, MU, A)
    free = propagate_relative(STATE0, np.linspace(0.0, 500.0, 6), MU, A)
    np.testing.assert_allclose(traj, free, atol=1e-5)


def test_input_matrix_agrees_with_nonlinear_truth_near_the_target():
    # Independent of the CW algebra: fly a thrust sequence close to the target in the truth model.
    state = np.array([1.0, -10.0, 2.0, 0.0, 0.0, 0.0])
    controls = np.array([[2e-5, 1e-5, -1e-5], [-1e-5, 2e-5, 1e-5], [0.0, -2e-5, 0.0]])
    dt = 200.0
    truth = propagate_controlled(state, controls, dt, MU, A)
    for u in controls:
        state = stm(N, dt) @ state + input_matrix(N, dt) @ u
    np.testing.assert_allclose(truth[-1, :3], state[:3], atol=1e-3)
