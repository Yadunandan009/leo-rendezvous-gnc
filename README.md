# LEO rendezvous guidance, navigation and control

A chaser spacecraft approaches a target in a 400 km circular orbit, starting from a hold
point 5 km behind it. The approach is planned with convex optimisation on linearised
relative dynamics and checked against a nonlinear two-body truth model.

**Main result so far:** keeping the chaser inside a 15° approach cone costs **3.49 m/s of
delta-v, about six times** the 0.60 m/s of the one-orbit two-burn transfer. The two-burn
path is cheap but unsafe: it drops 1 km below the target and passes 127 m beyond it.

![Convex approach inside the cone versus the two-impulse baseline](docs/figures/convex_approach.png)

## Status

| Part | State |
|---|---|
| Clohessy-Wiltshire state-transition matrix | done |
| Nonlinear two-body truth model | done |
| Two-impulse baseline | done |
| Convex guidance with thrust limit and approach cone | done, open loop |
| Relative navigation filter (EKF on range and bearing) | done |
| Closed loop, replanning from the filter | done |
| Monte Carlo | next |

[STATUS.md](STATUS.md) has the full checklist.

## Results

### How far can the linear model be trusted?

Guidance uses the Clohessy-Wiltshire (CW) equations. Compared with the two-body truth
after one orbit:

| Separation | Position error |
|---|---|
| 1 km | 3.3 m |
| 5 km | 83 m |
| 10 km | 331 m |
| 100 km | 33.7 km |

At small separations, doubling the separation multiplies the error by 4.00, as expected
when the neglected terms are second order.

![CW error against the truth model](docs/figures/cw_vs_truth.png)

### Two-burn baseline

| Transfer time (orbits) | Delta-v (m/s) | Miss in truth model, open loop (m) |
|---|---|---|
| 0.25 | 7.70 | 4.9 |
| 0.5 | 2.83 | 29 |
| 1.0 | 0.60 | 70 |
| 1.5 | 2.83 | 82 |

The cost grows without bound near 1.406 orbits, where the targeting matrix is singular.

![Two-impulse delta-v against transfer time](docs/figures/two_impulse_dv.png)

### Convex guidance

A second-order cone program over one orbit, 100 steps: minimise delta-v subject to the
dynamics, a thrust limit and the approach cone
([formulation](docs/derivations/convex_formulation.md)).

| Cone half-angle | Delta-v (m/s) |
|---|---|
| none | 0.60 |
| 30° | 1.69 |
| 15° | 3.49 |
| 10° | 5.02 |
| 5° | 7.70 |

With no cone the solver reproduces the two-burn cost, which is a check on the solver setup.

### Navigation filter

An EKF estimates the relative state from noisy range and two bearing angles, at 1 Hz along
the 15° approach flown in the truth model ([formulation](docs/derivations/ekf.md)). After
the first 0.1 orbit, over ten noise seeds:

| Filter | RMS position (m) | RMS velocity (mm/s) | Mean NEES (ideal 6) |
|---|---|---|---|
| iterated EKF (used) | 0.48 | 1.7 | 3.5 |
| plain EKF | 0.73 | 2.9 | 4.9 |
| iterated, process noise ten times smaller | 0.34 | 1.5 | 67 |

The last row has the smallest error and is the worst filter: NEES compares the error with
the uncertainty the filter claims, and 67 means it badly understates it. A precise range
with a large initial uncertainty also defeats a single linearisation, which is why the
update iterates.

![EKF position error with 3 sigma bounds](docs/figures/ekf_errors.png)

### Closed loop

The guidance replans every 55 s from the filter's estimate and stops at a standoff 10 m
behind the target ([formulation](docs/derivations/closed_loop.md)). The open-loop case
plans once from the first estimate, when position is known to 100 m and velocity to
0.1 m/s. Five seeds:

| | Closed loop | Open loop |
|---|---|---|
| Miss at the standoff | 0.05 to 0.12 m | 548 to 2808 m |
| Arrival speed | below 1 mm/s | 65 to 326 mm/s |
| Delta-v | 3.5 to 4.2 m/s | 3.4 to 4.1 m/s |
| Furthest outside the cone | 1.3 m | 1061 m |

![Closed-loop and open-loop approaches](docs/figures/closed_loop.png)

A noisy estimate can fall outside the cone, where the hard problem has no solution, so the
cone and end condition are soft with a large linear penalty.

## Limitations

- The closed loop has been run on five seeds only; there is no Monte Carlo yet.
- Thrust is applied exactly as commanded and known exactly to the filter. The sensors have
  no bias, dropouts or outliers.
- The abort case is only flagged. A passively safe abort manoeuvre is not designed.
- Docking is not simulated: the approach ends at the standoff.
- No J2, drag or other perturbations.
- Attitude is assumed perfect, and the thruster can point anywhere. Mass is constant.
- The cone is enforced at the 100 guidance time points only, not in between.
- Chaser mass, thrust and sensor noise are placeholders, tagged ASSUMED in
  [configs/scenario.yaml](configs/scenario.yaml).

## Run it

```bash
python3 -m venv .venv
.venv/bin/pip install -r requirements.txt
.venv/bin/python -m pytest
PYTHONPATH=. .venv/bin/python scripts/cw_vs_truth.py
PYTHONPATH=. .venv/bin/python scripts/two_impulse_baseline.py
PYTHONPATH=. .venv/bin/python scripts/convex_approach.py
PYTHONPATH=. .venv/bin/python scripts/ekf_run.py
PYTHONPATH=. .venv/bin/python scripts/closed_loop_run.py
```

| Path | Contents |
|---|---|
| `rendezvous/cw.py` | State-transition matrix |
| `rendezvous/truth.py` | Nonlinear two-body model and frame conversions |
| `rendezvous/two_impulse.py` | Two-burn transfer |
| `rendezvous/guidance.py` | Convex guidance |
| `rendezvous/ekf.py` | Iterated EKF on range and bearing |
| `rendezvous/closed_loop.py` | Guidance and filter flying against the truth model |
| `tests/` | Checks against published values and independent numerical methods |

## How this was built

I derived the CW equations and the state-transition matrix by hand. The code was written
with Claude Code, an AI assistant, and is checked by the tests. Working rules are in
[CLAUDE.md](CLAUDE.md).

## Reference

Wakker, *Fundamentals of Astrodynamics* (TU Delft, open access), ch. 9 (relative motion)
and ch. 15 (rendezvous). Frame: x radial outward, y along-track, z cross-track.
