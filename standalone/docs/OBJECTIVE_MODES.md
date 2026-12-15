# Objective modes and early stopping

How each numerical request's objective and stopping are set. Objective selection and early stopping are separate
settings. The [execution reference](ANCHOR_SEARCH_EXECUTION_REFERENCE.md) shows which generated decisions reach
numerical preparation.

## Contract

| Purpose | `objectiveMode` | `stopOnFeasible` | Result / worker behavior |
| --- | --- | --- | --- |
| Selected internal completed decision | `configured` | `false` | Exact-node guided optimization of the program's decision objective from the original state, preserving earlier free facings; pending end-anchor predicate is absent. Climbs every side family; the best is the branch's [intermediate choice](design/AVOIDANCE_PASSAGES.md#side-families-in-search-branches) (every row its repair chose), the other choices are held alternatives. |
| Required-anchor arrival | `configured` | `false` | Optimize the onward E→N direction over the alternatives the switch-tick climb visits, rank them, keep the best and queue up to two close alternatives beside it, with physical validation. |
| Final physical landing | `configured` | `false` | Optimize the task objective for candidate T. Outer ranking minimizes actual T, then optimizes the objective at equal T. |
| Optional constant-zero control | `constant_zero` | `true` | `min 0` under the same fixed movement/contact constraints. Not used by the anchor search. |

`solve_numerical(request, seconds, stop_on_feasible, ...)` (`numerics/solver.hpp`) overrides the stopping flag; it
does not change `objectiveMode`. The model accepts only `configured` (the default) or `constant_zero`, and constant
zero requires early stopping.

The constant-zero NLP is `min 0` subject to the original fixed movement, rows and contacts, with no slack, regularizer
or softened constraint. Its reported configured objective is a measurement of the witness, not an optimized value.
Normal momentum is kept with no horizontal inertia threshold (vertical movement keeps 0.005). Every descendant re-solves earlier facings from the original
initial state; no position/velocity/yaw seam is frozen.

With early stopping, a valid seed can return without improvement and without starting a worker, so the solver-call
count can exceed worker launches. Neither early stopping nor a feasible numerical verdict replaces vertical/event and
supplied-scene acceptance.

## Outcomes

Only the exact queried model can receive an infeasible verdict; a failed child never invalidates an unqueried
ancestor. Repair exhaustion and unfinished construction stay distinct from infeasibility. Objective, stopping and
ranking intent, node-versus-anchor scope and the assembly policy are part of repair compatibility.

Benchmarks of directional early stopping against pure feasibility are in
[the Real11 intermediate benchmark](../research/last-jump-runs/row-benchmark/REAL11_INTERMEDIATE_BENCHMARK.md).
