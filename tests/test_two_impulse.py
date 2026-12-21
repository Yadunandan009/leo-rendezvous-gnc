"""Checks for the two-impulse baseline (STATUS item 5).

Expected burns are from Wakker, Fundamentals of Astrodynamics, sec. 15.3: transfers from
a hold point on the along-track axis. Singular transfer times are from sec. 15.2.
"""
import numpy as np
import pytest
from scipy.optimize import brentq

from rendezvous.config import load_scenario, mean_motion
from rendezvous.cw import stm
from rendezvous.two_impulse import two_impulse

N = mean_motion(load_scenario())
PERIOD = 2 * np.pi / N
Y0 = -5000.0  # hold point 5 km behind the target
HOLD = np.array([0.0, Y0, 0.0, 0.0, 0.0, 0.0])


@pytest.mark.parametrize("frac", [0.2, 0.5, 0.8, 1.2, 1.7])
def test_arrives_and_stops_under_cw(frac):
    state0 = np.array([300.0, -4000.0, 150.0, 0.2, -0.1, 0.05])
    goal = np.array([0.0, -200.0, 0.0])
    tf = frac * PERIOD + 1.0  # offset keeps tf away from the exact singular times
    dv0, dvf = two_impulse(N, state0, tf, goal)
    after_burn = state0 + np.concatenate((np.zeros(3), dv0))
    arrival = stm(N, tf) @ after_burn
    np.testing.assert_allclose(arrival[:3], goal, atol=1e-6)
    np.testing.assert_allclose(arrival[3:] + dvf, 0.0, atol=1e-9)


def test_radial_transfer_half_orbit():
    # Wakker 15.16-15.18: both burns radial, each n|y0|/4.
    dv0, dvf = two_impulse(N, HOLD, PERIOD / 2)
    np.testing.assert_allclose(dv0, [N * Y0 / 4, 0, 0], atol=1e-9)
    assert np.linalg.norm(dv0) + np.linalg.norm(dvf) == pytest.approx(N * abs(Y0) / 2)


def test_along_track_transfer_one_orbit():
    # Wakker 15.24-15.26: first burn along-track, away from the target, n|y0|/(6 pi).
    dv0, dvf = two_impulse(N, HOLD, PERIOD)
    np.testing.assert_allclose(dv0, [0, N * Y0 / (6 * np.pi), 0], atol=1e-9)
    assert np.linalg.norm(dv0) + np.linalg.norm(dvf) == pytest.approx(N * abs(Y0) / (3 * np.pi))


def test_full_orbit_with_radial_offset_is_unreachable():
    state0 = np.array([100.0, Y0, 0.0, 0.0, 0.0, 0.0])
    with pytest.raises(ValueError):
        two_impulse(N, state0, PERIOD)


def test_rejects_non_positive_time():
    with pytest.raises(ValueError):
        two_impulse(N, HOLD, 0.0)


def test_first_in_plane_singular_time():
    # Wakker 15.2: the in-plane determinant 8(1 - cos x) - 3x sin x first vanishes
    # after x = 2 pi at x = nt = 2.813 pi.
    def det(x):
        return 8 * (1 - np.cos(x)) - 3 * x * np.sin(x)

    root = brentq(det, 2 * np.pi + 0.1, 3.5 * np.pi)
    assert root / np.pi == pytest.approx(2.813, abs=1e-3)
    rv = stm(N, root / N)[:2, 3:5]
    assert abs(np.linalg.det(rv)) * N**2 < 1e-9
    assert abs(det(4.4934)) > 1.0  # 4.4934 is the root of tan x = x, not of this equation
