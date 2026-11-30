# Derivations (paper-first)

Write these yourself before the matching code exists. Wrong is fine. Bring them for
review before comparing against the book. Plain markdown, photos of handwriting, or
LaTeX all work.

## cw.md
- Frame definition (which way x, y, z point) and the target's angular rate n
- The transport-theorem step giving relative acceleration in the rotating frame, with the
  Coriolis and centrifugal terms visible
- The linearization of the gravity difference (the only source of the 3n^2 term)
- The three final equations

## stm.md
- State vector ordering
- The 6x6 matrix, derived either by solving the ODEs or via the matrix exponential
- The identities it must satisfy (identity at zero time, chaining, inverse)
- Expected outcome of the three impulse tests, written before you run them

## convex_formulation.md
- Decision variables, dynamics constraints (discretised with the STM), thrust bound,
  approach cone, terminal conditions, cost
- Which constraints are convex and why; what lossless convexification changes for 1b
