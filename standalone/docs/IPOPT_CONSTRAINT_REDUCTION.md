# IPOPT constraint cleanup

Every IPOPT phase (`fixed_phase`, `numerics/worker.cpp`) reduces duplicate and weaker rows and lets CasADi extract
simple bounds. The search still chooses all inputs, contacts and constraints before solving. Request contents,
ownership metadata, hashes, resume contexts and the parent validator are unaffected.

## Numerical rows

[`reduce_walls`](../native/cpp/include/pkc/numerics/constraints.hpp) builds a worker-local row list without mutating
the request:

- For absolute X/Z inequalities on the same state, retain the largest GE bound and smallest LE bound separately.
- For other constraints, remove only exact duplicates of the expression/comparison/RHS. Diagnostic names and ownership metadata do not distinguish numerical expressions; the complete originals remain in the request.
- Preserve different states, axes, relative operations, RHS values and equalities. Inconsistent bounds are not replaced with a feasible one. No coordinate rounding occurs.
- Facing bounds wrap at 180 degrees. Different facing RHS values are **not** reduced by scalar bound ordering. Relative/cross-axis rows likewise retain distinct restrictions.

`phase.wallReduction` records `original`, `retained`, `representatives` (original row indices), and `sourceIndices`
(the original indices covered by each retained row). `result.problem.constraints` reports the original request count.
The row reduction is numerical assembly, not candidate pruning or a new equivalence rule.

## Bound extraction and monitor correctness

`fixed_phase` sets `detect_simple_bounds`. The [CasADi API](https://web.casadi.org/api/html/d4/d89/group__nlpsol.html)
describes extraction of single-variable constraint entries into variable bounds. This does not relax the model or
change inertia, motion equations, contacts, facing choices or tolerances.

The returned `g` vector no longer matches the original bounds after extraction, so `Monitor` evaluates a saved CasADi
function of the **unextracted assembled constraint expressions at x**, on iteration callbacks and on the final
result.

Phases report `simpleBoundExtraction: true` and `constraintRowsBeforeExtraction`, the number of assembled
motion/guard/wall scalar rows **after row reduction but before extraction**; it is not the backend's remaining
general-constraint count. A successful local solve is still not a global optimality or infeasibility certificate.

## Tests and measurements

[`constraints_test.cpp`](../native/cpp/tests/numerics/constraints_test.cpp) covers source mapping, contradictory
bounds/equalities, angular/relative distinctions, exact float values, input immutability and translated random
trajectories with known feasible controls. [`worker_test.cpp`](../native/cpp/tests/numerics/worker_test.cpp) covers a
misleading supplied constraint vector, nonlinear expression checks, mixed extracted/non-simple rows, final-point
preservation with iteration reporting disabled, and feasibility early stopping; returned candidates are checked
against the full original request.

On an archived 67-input NLP, both changes together cut wall rows from 278 to 91 and IPOPT iterations from 17 to 11
([probe](../research/last-jump-runs/row-benchmark/production_bounds_probe.py),
[results](../research/last-jump-runs/row-benchmark/production-bounds-results.json)).
