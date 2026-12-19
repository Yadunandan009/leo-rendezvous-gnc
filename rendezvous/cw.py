"""Clohessy-Wiltshire relative dynamics about a target on a circular orbit.

Frame: origin at the target, x radial outward, y along-track, z cross-track.
State order: (x, y, z, xdot, ydot, zdot). Derivation: docs/derivations/.
"""
import numpy as np


def stm(n: float, t: float) -> np.ndarray:
    """State-transition matrix Phi(t), so that s(t) = Phi(t) @ s(0).

    n: target mean motion [rad/s], t: elapsed time [s].
    """
    nt = n * t
    s, c = np.sin(nt), np.cos(nt)
    return np.array([
        [4 - 3 * c,        0, 0,      s / n,            2 / n * (1 - c),       0],
        [6 * (s - nt),     1, 0,      2 / n * (c - 1),  (4 * s - 3 * nt) / n,  0],
        [0,                0, c,      0,                0,                     s / n],
        [3 * n * s,        0, 0,      c,                2 * s,                 0],
        [6 * n * (c - 1),  0, 0,      -2 * s,           4 * c - 3,             0],
        [0,                0, -n * s, 0,                0,                     c],
    ])
