# Status / Action Items

Living checklist. Check items off as they are done and commit the change.
🔴 = core algorithm work you write yourself (see `CLAUDE.md`). Claude reviews after an
attempt and does not author it. Derive on paper in `docs/derivations/` first.

## Phase 1a: LEO rendezvous (3-DOF relative translation)

- [ ] 0. Scenario defined (`configs/scenario.yaml`; the TBD fields are yours to choose)
- [ ] 1 🔴 CW equations derived on paper (`docs/derivations/cw.md`)
- [ ] 2 🔴 State-transition matrix written and derived (`docs/derivations/stm.md`)
- [ ] 3 🔴 STM implemented and passes the three impulse tests (tangential, radial, cross-track; Wakker 9.4)
- [ ] 4 🔴 Nonlinear two-body truth propagator; plot CW vs truth divergence vs initial range
- [ ] 5 🔴 Baseline: two-impulse transfer from the hold point (Wakker 15.2 and 15.3)
- [ ] 6 🔴 Convex guidance: formulation on paper first (`docs/derivations/convex_formulation.md`), then cvxpy
- [ ] 7 🔴 Relative-state EKF on range and bearing
- [ ] 8 Closed loop: guidance + EKF against truth, one nominal run
- [ ] 9 Monte Carlo (about 200 runs), success rate and fuel plots
- [ ] 10 Basilisk cross-check of the truth model (decide: needed, or cut)
- [ ] 11 Write-up: README with the figures and honest limitations

Decision pending: truth model starts in plain scipy (fast, fully in your control); the
Basilisk cross-check is item 10. Change this if you want Basilisk as truth from day one.

## Later phases (only after 1a works)

- [ ] 1b Powered-descent landing, reusing the solver (a nonzero `thrust_min_n` is where lossless convexification matters)
- [ ] 1c Attitude / ADCS sub-phase (rigid-body attitude, estimator, pointing controller)

## Parallel track (not blocked by the code)

- [ ] Shortlist of GNC engineers at the target companies; first outreach messages drafted
- [ ] Resume points that cite the AUV navigation work

## Next up

Item 1: derive CW on paper (frame, transport theorem, gravity linearization, final
equations), then bring it for review.
