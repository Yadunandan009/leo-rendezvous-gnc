"""Two-impulse transfer under CW dynamics, the baseline for the convex guidance.

With Phi(tf) split into 3x3 blocks [[rr, rv], [vr, vv]], the velocity needed just after
the first burn solves  rv @ v0_plus = target - rr @ r0.  The second burn cancels the
arrival velocity.
"""
import numpy as np

from rendezvous.cw import stm

RCOND = 1e-9       # singular values of rv below this fraction of the largest count as zero
MISS_TOL_M = 1e-6  # residual above this means the target cannot be reached at this tf


def two_impulse(n: float, state0: np.ndarray, tf: float, target_pos=(0.0, 0.0, 0.0)):
    """Burns that take state0 to target_pos at time tf and stop there.

    Returns (dv0, dvf) [m/s]: dv0 is applied at t = 0, dvf at t = tf.
    Raises ValueError if no velocity at t = 0 reaches target_pos at tf.
    """
    if tf <= 0:
        raise ValueError("tf must be positive")
    phi = stm(n, tf)
    rr, rv, vr, vv = phi[:3, :3], phi[:3, 3:], phi[3:, :3], phi[3:, 3:]
    r0, v0 = state0[:3], state0[3:]

    rhs = np.asarray(target_pos) - rr @ r0
    # Least squares, not solve(): rv can be singular while the target is still reachable.
    v0_plus = np.linalg.lstsq(rv, rhs, rcond=RCOND)[0]
    if np.linalg.norm(rv @ v0_plus - rhs) > MISS_TOL_M:
        raise ValueError(f"target not reachable with two impulses at tf = {tf:.1f} s")

    vf_minus = vr @ r0 + vv @ v0_plus
    return v0_plus - v0, -vf_minus
