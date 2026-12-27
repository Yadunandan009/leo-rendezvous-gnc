# Status / Action Items

Living checklist. Check items off as they are done and commit the change.
🔴 = core algorithm work: derive it on paper first, Claude reviews, then the code is
written from your derivation (see `CLAUDE.md`).

## Phase 1a: LEO rendezvous (3-DOF relative translation)

- [x] 0. Scenario defined (`configs/scenario.yaml`)
- [x] 1 🔴 CW equations derived on paper (typed summary `docs/derivations/cw.md` still to write)
- [x] 2 🔴 State-transition matrix written and derived (typed summary `docs/derivations/stm.md` still to write)
- [x] 3 🔴 STM implemented and passes the three impulse tests (tangential, radial, cross-track; Wakker 9.4)
- [x] 4 🔴 Nonlinear two-body truth propagator; plot CW vs truth divergence vs initial range
- [x] 5 🔴 Baseline: two-impulse transfer from the hold point (Wakker 15.2 and 15.3)
- [x] 6 🔴 Convex guidance: formulation on paper first (`docs/derivations/convex_formulation.md`), then cvxpy
- [x] 7 🔴 Relative-state EKF on range and bearing
- [x] 8 Closed loop: guidance + EKF against truth, one nominal run
- [x] 9 Monte Carlo (about 200 runs), success rate and fuel plots
- [x] 10 Vizard animation of the closed-loop run (`scripts/vizard_export.py`; replaces the Basilisk truth cross-check, cut)
- [ ] 11 Write-up: README with the figures and honest limitations

The truth model is plain scipy. It is checked by its own tests, so Basilisk is used only
for visualisation.

## Later phases (only after 1a works)

- [ ] 1b Powered-descent landing, reusing the solver (a nonzero `thrust_min_n` is where lossless convexification matters)
- [ ] 1c Attitude / ADCS sub-phase (rigid-body attitude, estimator, pointing controller)

## Parallel track (not blocked by the code)

- [ ] Shortlist of GNC engineers at the target companies; first outreach messages drafted
- [ ] Resume points that cite the AUV navigation work

## Next up

Monte Carlo done: 65/200, then 179/200 with a speed limit and early arrival (183/200 on unused
seeds). Next: push, then resume, LinkedIn, outreach and interview prep.
Also open: a passively safe abort manoeuvre (`docs/derivations/closed_loop.md`).
