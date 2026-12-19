# CLAUDE.md

Guidance for Claude Code in this repo. Read before touching anything.

## What this is

LEO rendezvous GNC portfolio project. Flagship scenario is a chaser approaching a
target in circular LEO (3-DOF relative translation). Planned follow-ons reuse the same
convex solver. Phase labels and rationale: see README.md and STATUS.md.

Not related to `~/ros2_ws` (underwater robotics) or `~/magnetorquer-detumble`
(hardware B-dot). Do not mix code, claims or directories across those projects.

## Collaboration mode (the user's explicit rule for spacecraft work)

- 🟢 **Do freely:** concept explanations, reviewing a derivation the user already wrote,
  unit/convention checks, explaining errors, suggesting test cases, spotting
  inconsistencies, Socratic questions.
- 🟡 **Only after the user shows an attempt:** debugging, numerical methods, solver
  design. Ask "what have you tried?" first if there is no attempt.
- 🔴 **Do not write outright:** the CW derivation and state-transition matrix, the
  nonlinear truth propagator, the convex guidance formulation and solver code, the
  relative-state EKF and its measurement model, thrust/actuator models, any
  control law. If asked to implement one, ask for the user's derivation or attempt
  first. Review it instead of replacing it.
- Plumbing, config, plotting scaffolds, test harnesses, docs and git setup: do directly.

Paper-first: before a 🔴 module, the user writes what is being computed, the equations
and rough pseudocode in `docs/derivations/`, even if wrong. No code on first ask when
the user says they are trying to learn something. The closed-book reproduction test is
the user's own check that it sank in.

**Update 2026-12-20 (the user's request, time is short):** Claude now writes the code
from the user's finished derivations and explains it. The rule that stays: the user
derives every formulation on paper first (`docs/derivations/`) and Claude reviews it, and
code for a module is written only after its derivation exists. Before interviews the user
does closed-book reproductions of: the CW derivation, what the STM is and why chaining
holds, the convex formulation, and the EKF measurement model.

## Conventions

- SI units throughout (m, s, kg, rad). Convert at the edges only.
- Relative frame (matches Wakker, Fundamentals of Astrodynamics, ch. 9 and 15):
  x radial outward, y along-track, z cross-track, origin at the target.
  Basilisk's Hill frame and most US R-bar references differ; check before mixing.
- Every number in `configs/scenario.yaml` is tagged PHYSICAL, CHOSEN or ASSUMED.
  Do not present an ASSUMED value as a result.

## Scope guards

Depth over breadth. Cut, in this order, if behind: J2, Vizard, sensitivity study,
Monte Carlo size. Keep: CW derivation, convex solver, EKF. Not in scope: PINN/ONNX
gravity models, custom Basilisk C++ modules, cloning the Arenas-Uribe landing repo
(reading only; CBF-QP is a stretch goal).

Lossless convexification uses `||u|| <= Gamma` with `T_min <= Gamma <= T_max`. The
keep-out sphere is nonconvex, so use an approach cone instead.

## Git

The user makes their own commits and pushes (it is practice for them). Give commands;
do not commit or push. Never add `Co-Authored-By:` or any attribution trailer to
commit messages or PR descriptions.

## Environment

Own venv at `.venv` (do not install into `~/venv-ardupilot`, that is the ros2_ws
environment). Basilisk comes from the `bsk` pip wheel, pinned in requirements.txt.
Disk is tight (about 5 GB free as of 2026-12-01): no source builds of Basilisk.
