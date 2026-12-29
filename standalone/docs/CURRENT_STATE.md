# Current standalone state

What the solver does on the fork's `main` and what is being worked on. Standing user decisions are in
[decisions](DECISIONS_AND_PLANS.md); work not being done now is in the [deferred-work register](DEFERRED_WORK.md).

## The solver

The solver is C++ under `native/cpp` ([architecture](ARCHITECTURE.md)); `pkc_solve` runs a case
([runbook](RUNBOOK.md)) and the GoogleTest suite runs under `ctest` ([testing](TESTING.md)). Search is JVM-free:
coefficients come from tables generated from the Java movement compiler, and the scene and footprint checks are the
solver's own.

- Search: a depth-first search over decision nodes along a guide plan of automatically found
  [encounter groups](design/ANCHOR_POLICY_DECISIONS.md#o8--encounter-groups); each frame examines its whole queue,
  then chooses by ticks and objective ([execution reference](ANCHOR_SEARCH_EXECUTION_REFERENCE.md)).
- A second search, `pkc_solve --search backward`: rows of moves from the goal back, by the fewest ticks they could have, until
  they meet those from the start ([backward search](design/BACKWARD_SEARCH.md)). Never both in one run.
- Generation: every move is one choice from the ground to its landing, taken from its launch's
  [transfer table](design/OBSTACLE_RELEVANCE.md#selected-shared-interface); each rectangle and edge it can use is its
  own program. Programs with the same inputs and landing are siblings, whatever they launched from: they are solved
  together and only the competitive ones expanded
  ([O13](design/ANCHOR_POLICY_DECISIONS.md#o13--only-competitive-siblings-are-expanded)), and a solved landing that a
  faster one on the same face can match is dropped
  ([O14](design/ANCHOR_POLICY_DECISIONS.md#o14--a-landing-a-faster-one-beats-is-dropped)).
  [Avoidance passages](design/AVOIDANCE_PASSAGES.md) are added once a solve hits a face, in that solve's repair tree.
- Numerics: each node solve is the [disk relaxation](reference/NUMERICAL_SOLVER.md#disk-relaxation) on our tick solver; an
  alarmed candidate goes through the [post-alarm pipeline](reference/NUMERICAL_SOLVER.md#post-alarm-pipeline)
  (case setting `post_alarm`: `pipeline`, the default, or `ipopt`), and every chosen witness is re-solved at full
  strength before the search commits to it
  ([frame-end re-solves](ANCHOR_SEARCH_EXECUTION_REFERENCE.md#numerical-backend-and-frame-end-re-solves)). Unknown
  outcomes count as infeasible and are never retried.
- Node objective and candidate comparison: [search objective](design/SEARCH_OBJECTIVE.md),
  [time-progress frontier](design/TIME_PROGRESS_FRONTIER.md).
- Output: a solve report ([results and debugging](RESULTS_AND_DEBUGGING.md)), checkpoints for resume
  ([checkpoint storage](CHECKPOINT_STORAGE.md)) and, with `--records`, the per-candidate
  [search records](design/SEARCH_RECORDS.md).
- Cases: the Real11 cases under `cases/real11/` ([Real11 guide](REAL11_GUIDE.md)), and two
  stretches of the full Linkcraft II map that no solve finishes yet ([Linkcraft II cases](../cases/linkcraft2/README.md)).

## Active work

- Learned search research: a learned per-frame move proposal model built from search records; branch
  `research/learned-search`, code under `research/learned-search`.
- Minimum held ticks, branch `research/min-held-ticks`: how few ticks to stay on a face before leaving it. Next are the
  heuristics, starting with a natural fit for every move (today only hops back onto the launch face are measured, O11).
  Two earlier versions are kept as references: the held-strat prototype (`pkc/frame/held_strats.hpp`; its
  `frame_facts probe` no longer builds) and the search's ladder (deferred S23, local branch
  `archive/min-held-ticks-ladder`), for backward momentum.

## Focus areas and where to read

**Improving the avoidance generator**
1. [Avoidance passages](design/AVOIDANCE_PASSAGES.md): the contract implemented by
   `constraints/encounters` and `constraints/variants`.
2. [Generation relevance](../research/design-plans/GENERATION_RELEVANCE_PLAN.md) (dated plan record): one shared eligibility
   gate; required versus unwanted interactions; screen the whole proposal before truncation.
3. [Obstacle relevance](design/OBSTACLE_RELEVANCE.md): interval and disk-relaxation reachability screens.
4. [Obstacles and blockages](design/OBSTACLES_AND_BLOCKAGES.md): Y-X-Z overlap, blockage
   timing templates, wall-hit sprint loss, run-off sources.
5. [Generic route discovery research](../research/literature/GENERIC_ROUTE_DISCOVERY_RESEARCH.md),
   sections 6.2 to 6.4 (when side or corner avoidance matters), 7.2 and 7.3 (required
   versus unwanted, exact merging) and 8.3 (generate before products).
6. [Pruning research](../research/literature/PRUNING_RESEARCH.md): "fixed support constraints already
   exist; avoid assembly over-enumerates B2", "systematic obstacle relevance" and the
   "Real11 full candidate audit" (canonicalize per obstacle before products).
7. [Spatial route research](../research/literature/SPATIAL_ROUTE_RESEARCH.md): a chosen free cuboid
   replaces the six-way avoid disjunction with linear bounds.

**Reducing DFS states**
1. [Anchor execution reference](ANCHOR_SEARCH_EXECUTION_REFERENCE.md): the combination
   catalogue and every dispatch and pruning boundary.
2. [Anchor policy decisions](design/ANCHOR_POLICY_DECISIONS.md): hard transfer, cadence,
   finish bound, protections.
3. [Hard-jump comparison and reachability record](../research/design-plans/HARD_JUMP_TICK_PRUNING_AND_REACHABILITY_PLAN.md) (dated plan record):
   the canonical comparison rule, `InteractionGate` semantics, duration certificate.
4. [Branch scheduling](../research/design-plans/BRANCH_SCHEDULING_INVESTIGATION.md) (deferred, S1): when work runs
   and when it is excluded.
5. [Pruning backlog](../research/design-plans/PRUNING_IMPROVEMENTS_BACKLOG.md#automatic-grouping-joint-constraint-solving) (dated):
   every interaction type reads one [shared scene geometry](design/SCENE_SURFACES.md)
   (`spatial/surfaces`); grouping itself is to be re-planned on it. Commitment
   and cadence stay deferred. Other pruning gaps stay in the backlog.
6. [Pruning research](../research/literature/PRUNING_RESEARCH.md): "why one best arrival fails",
   "how branch and bound could help", "candidate pruning and reuse mechanisms" and
   "schedule-gated comparison, run/jump protection and exact processing order".
7. [Search objective](design/SEARCH_OBJECTIVE.md) and [time-progress labels](design/TIME_PROGRESS_FRONTIER.md).

**Improving performance**
1. [Performance](PERFORMANCE.md): controls, hotspots, owners and invariants.
2. [IPOPT row reduction](reference/NUMERICAL_SOLVER.md#numerical-row-reduction-and-bound-extraction), [objective modes](OBJECTIVE_MODES.md)
   and [checkpoint storage](CHECKPOINT_STORAGE.md).
3. [Stratfinder investigation](../research/literature/STRATFINDER_INVESTIGATION.md): coefficient caching
   and early prefix rejection.
