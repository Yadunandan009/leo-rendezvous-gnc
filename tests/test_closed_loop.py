"""Checks for soft-constrained guidance and the closed loop (STATUS item 8)."""
import numpy as np
import pytest

from rendezvous.closed_loop import fly
from rendezvous.config import load_scenario, mean_motion
from rendezvous.cw import stm
from rendezvous.guidance import solve_approach

CFG = load_scenario()
N = mean_motion(CFG)
PERIOD = 2 * np.pi / N
GOAL = np.array([0.0, -10.0, 0.0])


@pytest.fixture(scope="module")
def flights():
    return fly(CFG, seed=1), fly(CFG, seed=1, replan=False)


def test_soft_problem_equals_hard_problem_when_that_is_solvable():
    s0 = np.array([0.0, -5000.0, 0.0, 0.0, 0.0, 0.0])
    hard = solve_approach(N, s0, PERIOD, 100, 0.05, 15.0, goal=GOAL)
    soft = solve_approach(N, s0, PERIOD, 100, 0.05, 15.0, goal=GOAL, soft=True)
    assert soft.delta_v == pytest.approx(hard.delta_v, rel=1e-3)
    assert soft.cone_slack < 1e-2
    assert soft.end_miss < 1e-2


def test_start_outside_the_cone_needs_slack_and_comes_back():
    s0 = np.array([500.0, -1000.0, 0.0, 0.0, 0.0, 0.0])  # 500 m off axis, cone allows 268 m
    with pytest.raises(ValueError):
        solve_approach(N, s0, PERIOD / 2, 50, 0.05, 15.0, goal=GOAL)
    plan = solve_approach(N, s0, PERIOD / 2, 50, 0.05, 15.0, goal=GOAL, soft=True)
    x, y, z = plan.states[10:, :3].T
    assert (np.hypot(x, z) <= -y * np.tan(np.radians(15.0)) + 0.1).all()
    assert plan.end_miss < 0.1


def test_one_remaining_step_still_returns_a_thrust():
    s0 = np.array([0.0, -20.0, 0.0, 0.0, 0.05, 0.0])
    plan = solve_approach(N, s0, 55.54, 1, 0.05, 15.0, goal=GOAL, soft=True)
    assert np.linalg.norm(plan.controls[0]) <= 0.05 * (1 + 1e-6)


def test_a_burn_straight_back_along_v_bar_returns_past_the_target():
    # Why the abort manoeuvre cannot simply be "thrust away": lowering the orbit
    # makes the chaser drift forward.
    state = np.array([0.0, -10.0, 0.0, 0.0, -0.05, 0.0])
    assert (stm(N, 0.1 * PERIOD) @ state)[1] < -10.0  # moves away at first
    assert (stm(N, PERIOD) @ state)[1] > 500.0        # then ends far in front


def test_closed_loop_reaches_the_standoff(flights):
    closed, _ = flights
    assert closed.end_miss < 2.0
    assert closed.end_speed < CFG["terminal"]["speed_max_m_s"]
    assert np.linalg.norm(closed.controls, axis=1).max() <= 0.05 * (1 + 1e-6)


def test_closing_the_loop_beats_open_loop(flights):
    closed, open_loop = flights
    assert closed.end_miss < 0.1 * open_loop.end_miss


def test_speed_limit_holds_and_shrinks_the_last_burn():
    s0 = np.array([0.0, -5000.0, 0.0, 0.0, 0.0, 0.0])
    free = solve_approach(N, s0, PERIOD, 100, 0.05, 15.0, goal=GOAL)
    slow = solve_approach(N, s0, PERIOD, 100, 0.05, 15.0, goal=GOAL, speed_limit=(0.02, 0.002))
    speed = np.linalg.norm(slow.states[:, 3:], axis=1)
    assert (speed <= 0.02 + 0.002 * (GOAL[1] - slow.states[:, 1]) + 1e-4).all()
    dt = PERIOD / 100
    assert np.linalg.norm(free.controls[-1]) * dt > 0.3
    assert np.linalg.norm(slow.controls[-1]) * dt < 0.03
