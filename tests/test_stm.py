"""Checks for the CW state-transition matrix (STATUS item 3).

Interface under test: rendezvous.cw.stm(n, t) -> 6x6 ndarray, state order
(x, y, z, xdot, ydot, zdot), x radial out, y along-track, z cross-track.

Expected values for the impulse cases are from Wakker, Fundamentals of
Astrodynamics, sec. 9.4: motion of a satellite after an impulsive shot,
relative to where it would have been without the shot.
"""
from pathlib import Path

import numpy as np
import pytest
import yaml

from rendezvous.cw import stm

CONFIG = Path(__file__).resolve().parents[1] / "configs" / "scenario.yaml"


def _mean_motion() -> float:
    cfg = yaml.safe_load(CONFIG.read_text())
    a = cfg["constants"]["earth_radius_m"] + cfg["target"]["altitude_m"]
    return float(np.sqrt(cfg["constants"]["mu_m3_s2"] / a**3))


N = _mean_motion()
PERIOD = 2 * np.pi / N
DV = 0.5  # m/s, the value used in Wakker's figures
TIMES = np.array([0.1, 0.25, 0.5, 0.75, 1.0, 1.7, 2.0]) * PERIOD
TOL = dict(rtol=1e-9, atol=1e-6)


def _propagate(state0, t):
    return stm(N, t) @ np.asarray(state0, dtype=float)


def test_shape():
    assert stm(N, 100.0).shape == (6, 6)


def test_identity_at_zero_time():
    np.testing.assert_allclose(stm(N, 0.0), np.eye(6), atol=1e-12)


@pytest.mark.parametrize("t1,t2", [(100.0, 250.0), (0.3 * PERIOD, 0.9 * PERIOD)])
def test_chaining(t1, t2):
    np.testing.assert_allclose(stm(N, t1 + t2), stm(N, t2) @ stm(N, t1), rtol=1e-9, atol=1e-9)


@pytest.mark.parametrize("t", TIMES)
def test_tangential_impulse(t):
    # Along-track shot: x = 2dV/n (1 - cos nt), y = -dV/n (3nt - 4 sin nt), z = 0.
    s = _propagate([0, 0, 0, 0, DV, 0], t)
    nt = N * t
    expected_xy = [2 * DV / N * (1 - np.cos(nt)), -DV / N * (3 * nt - 4 * np.sin(nt))]
    np.testing.assert_allclose(s[:2], expected_xy, **TOL)
    assert s[2] == pytest.approx(0.0, abs=1e-9)


def test_tangential_impulse_leaves_offset_after_one_orbit():
    # Wakker p.216: after one revolution y = -6 pi dV / n.
    s = _propagate([0, 0, 0, 0, DV, 0], PERIOD)
    assert s[1] == pytest.approx(-6 * np.pi * DV / N, rel=1e-9)
    assert s[0] == pytest.approx(0.0, abs=1e-6)


@pytest.mark.parametrize("t", TIMES)
def test_radial_impulse(t):
    # Radial shot: x = dV/n sin nt, y = -2dV/n (1 - cos nt), z = 0.
    s = _propagate([0, 0, 0, DV, 0, 0], t)
    nt = N * t
    expected_xy = [DV / N * np.sin(nt), -2 * DV / N * (1 - np.cos(nt))]
    np.testing.assert_allclose(s[:2], expected_xy, **TOL)


def test_radial_impulse_is_periodic():
    # No drift: the whole state returns after one orbit.
    s0 = np.array([0, 0, 0, DV, 0, 0], dtype=float)
    np.testing.assert_allclose(_propagate(s0, PERIOD), s0, rtol=1e-9, atol=1e-6)


@pytest.mark.parametrize("t", TIMES)
def test_cross_track_impulse(t):
    # Cross-track shot: z = dV/n sin nt, no x or y motion.
    s = _propagate([0, 0, 0, 0, 0, DV], t)
    np.testing.assert_allclose(s[:3], [0.0, 0.0, DV / N * np.sin(N * t)], **TOL)


def test_cross_track_decoupled_from_in_plane():
    s = _propagate([100.0, -2000.0, 0.0, 0.1, -0.3, 0.0], 0.37 * PERIOD)
    assert s[2] == pytest.approx(0.0, abs=1e-9)
    assert s[5] == pytest.approx(0.0, abs=1e-12)
