# Closing the loop

## Replanning

Every guidance step (55.5 s) the cone program is solved again from the EKF estimate over the
time that is left, and only the first thrust is applied (model predictive control with a
shrinking horizon).

## When there is no feasible solution

A noisy estimate can lie outside the cone, and with one step left no single burn can fix
both position and velocity. The cone and the end condition are therefore soft, with a large
**linear** penalty:

    minimise  sum |u_k| + W ( sum eps_k + |s_N - s_goal| )
    with      sqrt(x_k^2 + z_k^2) <= -y_k tan(theta) + eps_k,   eps_k >= 0

A linear (not squared) penalty is exact: while the hard problem is solvable, the slack stays
zero and the answer is the same.

If the estimate is further outside the cone than a threshold, an abort flag is raised.

## Speed limit and early arrival

Added after the first Monte Carlo, where braking was left to one last burn:

    |v_k| <= v0 + k (y_goal - y_k),    v0 = 0.02 m/s, k = 0.006 1/s

The distance is measured along the approach axis. Using |p - goal| would make the
constraint non-convex. It is soft during replanning, like the cone.

The plan aims to arrive 10 steps early. After that each replan uses a 5-step horizon, so
later errors can still be corrected.

## Where it ends

At a standoff point 10 m behind the target. At the target the bearings are undefined, and
docking sensors are not modelled.

## Open: the abort manoeuvre

Thrusting straight back along V-bar is **not** safe. A velocity change -v along y gives

    y(t) = y0 - (v/n) (4 sin nt - 3 nt)

which ends each orbit 6 pi v / n further forward: lowering the orbit makes the chaser drift
towards and past the target. A passively safe abort still has to be designed.
