# leo-rendezvous-gnc

Guidance, navigation and control for a LEO rendezvous: a chaser approaches a target in a
circular orbit, planned with convex optimization and estimated with a relative-state
Kalman filter, evaluated by Monte Carlo against a nonlinear truth model.

Status: early. See [STATUS.md](STATUS.md) for what is done and what is next.

## Phases

| Phase | Scope |
|---|---|
| 1a | LEO rendezvous, 3-DOF relative translation. CW dynamics for the controller, nonlinear two-body truth, convex guidance with a thrust bound and approach cone, EKF on range and bearing, Monte Carlo. Attitude is assumed perfect, and the results say so. |
| 1b | Powered-descent landing, reusing the same solver. A nonzero minimum thrust is where lossless convexification earns its place. |
| 1c | Attitude / ADCS sub-phase. |

1b and 1c start only after 1a works.

## How this repo is written

Core algorithms (dynamics, guidance, estimator) are derived and written by the repo
owner, with derivations kept on paper-first in [docs/derivations/](docs/derivations/).
Config, tooling and docs are scaffolded with Claude Code. Rules are in
[CLAUDE.md](CLAUDE.md). Every parameter in
[configs/scenario.yaml](configs/scenario.yaml) is tagged PHYSICAL, CHOSEN or ASSUMED.

## Setup

```bash
python3 -m venv .venv
.venv/bin/pip install -r requirements.txt
.venv/bin/python scripts/check_env.py
```

## Reference

Wakker, *Fundamentals of Astrodynamics* (TU Delft, open access), ch. 9 (relative motion)
and ch. 15 (rendezvous). Conventions here follow that book.
