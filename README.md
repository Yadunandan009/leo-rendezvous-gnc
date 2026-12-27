# LEO rendezvous guidance, navigation and control

A chaser spacecraft approaches a target in a 400 km circular orbit, starting from a hold
point 5 km behind it. The approach is planned with convex optimisation on linearised
relative dynamics and checked against a nonlinear two-body truth model.

**Main result so far:** keeping the chaser inside a 15° approach cone costs **3.49 m/s of
delta-v, about six times** the 0.60 m/s of the one-orbit two-burn transfer. The two-burn
path is cheap but unsafe: it drops 1 km below the target and passes 127 m beyond it.

![One closed-loop flight: the whole approach, the last 100 m, and speed against the speed limit](docs/figures/approach.gif)

One closed-loop flight with thrust errors (`scripts/animate_approach.py`), seen in the target's
frame. The orange arrow is the thrust on the chaser. It coasts, rides the lower edge of the cone,
then brakes along the speed limit over the last 120 m.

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
| Monte Carlo with thrust errors | done: 33 % pass at first, 90 % after a speed limit and earlier arrival |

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
behind the target ([formulation](docs/derivations/closed_loop.md)). Here thrust is applied
exactly as commanded. The open-loop case
plans once from the first estimate, when position is known to 100 m and velocity to
0.1 m/s. Five seeds:

| | Closed loop | Open loop |
|---|---|---|
| Miss at the standoff | 0.01 to 0.06 m | 550 to 2806 m |
| Arrival speed | below 1 mm/s | 65 to 327 mm/s |
| Delta-v | 4.4 to 5.2 m/s | 3.7 to 4.4 m/s |
| Furthest outside the cone | 1.3 m | 1062 m |

These use the speed limit added after the Monte Carlo below.

![Closed-loop and open-loop approaches](docs/figures/closed_loop.png)

A noisy estimate can fall outside the cone, where the hard problem has no solution, so the
cone and end condition are soft with a large linear penalty.

### Monte Carlo

200 flights with initial-state errors, sensor noise and a thrust error held through each
flight (1 sigma: 2 % in size, 1 degree in direction). The filter sees only the commanded
thrust. The success limits were committed before the run.

| | First version | With speed limit | Same, 200 unused seeds |
|---|---|---|---|
| **Flights passing** | **65 of 200 (33 %)** | **179 of 200 (90 %)** | **183 of 200 (92 %)** |
| 95 % interval | 26 to 39 % | 85 to 93 % | 87 to 95 % |
| Failing position (limit 0.30 m) | 135 | 0 | 0 |
| Failing speed (limit 10 mm/s) | 88 | 0 | 0 |
| Failing cone (limit 3 m) | 0 | 0 | 0 |
| Failing delta-v (limit 5 m/s) | 0 | 21 | 17 |
| Median delta-v (m/s) | 3.69 | 4.64 | 4.64 |

**Why the first version failed.** It minimised fuel with no limit on approach speed, so it
braked in one 55 s burn of about 0.42 m/s at the very end, with nothing after it to correct
an error. The size of a flight's thrust error correlated 0.99 with its arrival speed and
0.97 with its position error.

**The fix.** Speed is limited to 0.02 m/s + 0.006/s times the distance left along the approach
axis, which keeps the problem convex. The plan also aims to arrive 9 minutes early and then
holds. These numbers were tuned on separate seeds (2000 to 2039). The fix was designed after
seeing the first result, so the last column is the cleaner test.

**The price is fuel.** The remaining failures are all over the delta-v limit.

**Safety is better, not solved.** Engines switched off at any point in the second half of the
approach, three flights each, then one orbit of drift. The first version could pass 4.3 m from
the target's centre with 50 s of warning. With the speed limit the same kind of failure
leaves about 4 minutes and 5.4 m; a failure during the final hold can still drift to 0.7 m
one orbit later. A passively safe approach is not designed.

![Monte Carlo results with the speed limit](docs/figures/monte_carlo.png)

The [first version's results](docs/figures/monte_carlo_original.png) are reproduced by the
`--original` flag.

## Limitations

- The approach is not passively safe: a thruster failure can still bring the chaser onto the
  target (see Monte Carlo).
- About one flight in ten uses more than the fuel limit.
- Thrust error is a constant scale and misalignment per flight; no noise from burn to burn.
  The sensors have no bias, dropouts or outliers.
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
OMP_NUM_THREADS=1 PYTHONPATH=. .venv/bin/python scripts/monte_carlo.py --workers 6
PYTHONPATH=. .venv/bin/python scripts/animate_approach.py --seed 1000
PYTHONPATH=. .venv/bin/python scripts/vizard_export.py --seed 1000
```

The last command saves one flight to `outputs/` for playback in
Vizard, Basilisk's viewer. Vizard only draws the trajectory: the physics is the project's own
truth model, and attitude is not simulated.

| Path | Contents |
|---|---|
| `rendezvous/cw.py` | State-transition matrix |
| `rendezvous/truth.py` | Nonlinear two-body model and frame conversions |
| `rendezvous/two_impulse.py` | Two-burn transfer |
| `rendezvous/guidance.py` | Convex guidance |
| `rendezvous/ekf.py` | Iterated EKF on range and bearing |
| `rendezvous/closed_loop.py` | Guidance and filter flying against the truth model |
| `rendezvous/monte_carlo.py` | Success criteria and scoring |
| `tests/` | Checks against published values and independent numerical methods |

## How this was built

I derived the CW equations and the state-transition matrix by hand. The code was written
with Claude Code, an AI assistant, and is checked by the tests. Working rules are in
[CLAUDE.md](CLAUDE.md).

## Reference

Wakker, *Fundamentals of Astrodynamics* (TU Delft, open access), ch. 9 (relative motion)
and ch. 15 (rendezvous). Frame: x radial outward, y along-track, z cross-track.
