# Numerical solver: the relaxed pipeline and the IPOPT final solve

## Contract

- Every solve the search runs is the relaxed pipeline: the disk relaxation (`|a| <= magnitude`, convex) on the tick solver
  and, for an alarmed point, the post-alarm pipeline, which reaches full strength on the same solver. A relaxed
  infeasible verdict excludes the full request. `backend: tick_solver` names this pipeline and `tickSolves` counts its
  solves.
- IPOPT, the worker on the full model and a local optimizer, is the final solve: it polishes a chosen witness's
  frame-end re-solve, answers requests the disk relaxation cannot express (inertia thresholds or patterns, ladder ticks,
  rows other than X/Z), answers alarmed points instead of the pipeline when the case sets `post_alarm: ipopt`, and backs
  the `pkc_ipopt` command.
- The parent validator replays every returned witness in scalar arithmetic; returned positions and success flags are
  never trusted.
- No relaxed request stays undecided: what the tick solver can't decide, which has under 1e-7 blocks of room, is infeasible.
- A relaxed point is alarmed when a jump tick leaves more than 10% of its acceleration unused; alarmed points are
  answered at full strength (post-alarm pipeline, or IPOPT under `post_alarm: ipopt`).
- Neither backend certifies global optimality or infeasibility.

The numerical solver, anchor orchestration and local replay share one implementation; see [architecture](../ARCHITECTURE.md).
`numerics/` provides a C++ API (`solve_numerical` in `numerics/solver.hpp`) for fixed-input horizontal trajectories,
independent of Minecraft. Implementation findings, validation results and archived research provenance are summarized in
[MOVEMENT_PORT.md](MOVEMENT_PORT.md).

Requests, worker phases and solve diagnostics share `ObjectiveMode` (`configured` or `constant_zero`). A candidate's
optional `CandidateModel::relaxed_disk` marks a control-vector witness; an ordinary witness replays its facings.

## Disk relaxation

`numerics/disk` solves the convex relaxation of a threshold-0 request: each tick's acceleration
`|a[t]| == magnitude[t]` becomes `|a[t]| <= magnitude[t] + 1e-9`. Every other row is the worker's: exact dynamics, a
fixed start and X/Z walls. Requests with an inertia threshold, ladder ticks, an inertia pattern or non-X/Z rows have no
spec.

`disk_solve` answers the interaction gate's program screens and every relaxed request on the [tick solver](#tick-solver).
`Solved` gives a relaxed point; `PrimalInfeasible` excludes the full request (the disk contains the circle), and so does
`Undecided`. It does not support a start given as ranges, rows linking two ticks, or an objective that is
`MOTION` or before the last tick, and throws `std::invalid_argument` naming the shape. Nothing is cached: a candidate's node
solve solves again what its screen solved.

`disk_decide` solves a spec with Clarabel (Clarabel.cpp 0.11.1, built in; nothing installs at run time). No search solve
calls it: the tests check the tick solver against it. It also takes the shapes above: interval starts, contact resets
with the `kSolverMargin` reach row, and two-state rows. Equalities go in Clarabel's zero cone and each tick's disk in a 3-dimensional second-order cone.
Settings are QDLDL, one thread, 200 iterations, a 0.1 s cap, `1e-9` feasibility/gap tolerances (`1e-8` infeasibility)
and iterative refinement off (same verdicts, faster solves:
[evidence](../../research/clarabel-refinement/README.md)); a run that ends `MaxIterations` or `MaxTime` is solved once
more with 500 iterations and a 0.5 s cap (`retried: true`). A
[work-only run](../RUNBOOK.md#current-physical-anchor-solve-profile-and-resume) lifts both time caps and keeps both
iteration limits. `Solved`/`AlmostSolved` with a finite point are feasible; every other status, a limit hit on the retry
too, is infeasible, so Clarabel never leaves a request undecided.

`validate_controls` (`validation/numerical.hpp`)
replays the returned acceleration vectors through the same scalar checks as
`validate` (which converts facings to full-strength vectors first) and also
rejects a vector outside its disk by more than `kReplayTolerance`. `deficits` reports each
tick's relative acceleration shortfall.

`relaxed_dispatch` in `solve` mode has the numerical solve's result
shape and is what the anchor search hands `find_route`. A feasible relaxed point
that passes `validate_controls` returns `status: feasible` with the candidate
(`model: relaxed_disk`, `controls`, derived facings as a seed), `backend:
tick_solver`, `termination: disk_finished` and `workerLaunched: false`; an infeasible
request returns `unknown` with the relaxed solve's status in `workerStatus`, and so does
a relaxed point the validator rejects (`termination: disk_rejected`; the replay
only fails a solved point by numerical error). IPOPT answers, with
`backend: ipopt` and `fallback: unsupported`, only requests with no spec. Every relaxed result lists its
alarm ticks in `disk.alarmTicks`: jump ticks (`vertical.jumpVelocity`;
`alarm_ticks`; a request without that schedule never alarms) with a relative
acceleration shortfall above 10%. `solve` mode never confirms; the post-alarm
pipeline or the repair loop's confirmation walk answers alarmed candidates. `confirmed`
mode confirms a relaxed optimum of an optimization request (`stopOnFeasible` false)
that alarms. A jump input always
applies its whole sprint-jump push, so a relaxed optimum that brakes it can be
impossible at full strength.
IPOPT re-solves the same request once and its result replaces the relaxed one.
Every tick is seeded with its disk direction turned by `kSeedTilt` (`1e-4` rad,
`ipopt_seed`), as a frame-end re-solve without a full-strength answer is; the request's fallback facing stays. The
turn breaks mirror symmetry: on a symmetric request the disk relaxation returns the
symmetric optimum, whose short-tick direction lies exactly between the two
full-strength completions, and IPOPT started on that line stops at a local
infeasibility. The seed is an assumption resting on a measurement
([seed benchmark](../../research/disk-relaxation/README.md#confirmation-seed)):
of the single-attempt seeds tried it had no false infeasibilities and the fewest
worse optima at the same cost; revisit it if confirmations start rejecting
feasible requests. The result carries `confirmation`: the shortfall peak and
tick, both objectives, `gap = sense*(disk - ipopt)` and `material` (`gap > 1e-4`).
A gap describes only its own request. Decided
confirmations are cached per run in the interaction gate's cache by problem
fingerprint. The dispatch lives in `numerics/disk.hpp` and the pipeline in `numerics/post_alarm.hpp`; its IPOPT
solves run through `solve_numerical` (`numerics/solver.hpp`: the worker protocol, deadline, cancellation and
validation). A leg solve reports each request, before and after it is answered, to a request observer, through which
the resume tests record them. Search's use of it is in the
[execution reference](../ANCHOR_SEARCH_EXECUTION_REFERENCE.md#numerical-backend-and-frame-end-re-solves).
`post_alarm: pipeline` (default `PostAlarm::pipeline`) answers the alarm with the post-alarm pipeline below;
`post_alarm: ipopt` (`PostAlarm::ipopt`) makes that IPOPT call instead.

### Tick solver

`solve_ticks` (`numerics/tick_solver.hpp`) solves the disk relaxation tick by tick: position limits per tick, one push disk
per tick, and an optional goal on the last position plus `coast` times the last velocity. Both methods below are
interior-point methods (NT scaling, Mehrotra's corrector). Each tick only touches the next one, so one backward and one
forward pass over the ticks replace the general matrix factorization.

The [post-alarm pipeline](#post-alarm-pipeline) adds three things to a problem: a pull on each push (`pull`, counted with the
goal), a least push along a direction on some ticks (`cuts`, at most one per tick), and a least goal value (`level`).

A planned wall hit is a **stop** (`stops`, at most one per tick and axis): the tick ends on the wall's plane and carries no
speed on along that axis. It starts in front of the wall, and without the wall it would have gone at least `kSolverMargin` past
it (`past`), and at most `most` if that is set, as Clarabel's reach rows have it. Behind a stop its axis starts over from a known place at rest, so both passes only
forget what they hold for that axis there. What the ticks before it still have to do is reach the wall.

- **With a goal or a pull** (node and repair solves, the pipeline's push steps): Clarabel's method, a homogeneous
  self-dual one.
- **Without** (screens, the pipeline's starting points and sector check): it asks for the most room `r` that every limit
  can keep at once, at most 0.05, as [upstream's plan search](../../research/upstream-plan-search/README.md) does. Any pushes inside the disks are a valid start, with a
  negative `r` if needed. It stops as soon as the sign of the best `r` is known: a point keeps every limit, or the weights
  prove that none can. Its point is only the first one that fits, not the one with the most room.

The answers:

- **Feasible:** a point that breaks no limit or disk by more than 1e-9. With a goal it stops once weak duality proves the value
  within `gap_wanted` (1e-6) of the best; if rounding stalls it first, it returns the point with the smallest proven gap (`gap`).
- **Infeasible:** only with a proof. The answer lists the limits and weights whose sum no pushes inside the disks can meet,
  so a caller can recompute it. Any weights that do are a proof, so one problem's may do for another: `proves_impossible` asks that
  in one pass over the ticks. Its yes is sure, its no says nothing.
- **Undecided:** neither. With a goal, after 60 rounds and a second solve with every linear solve refined; without one, once
  rounding ends the progress. It happens only to problems that become impossible when every limit and disk tightens by 1e-7
  blocks (and, with a goal, to some that fix a position exactly).
- It reads no clock, so an answer never depends on the machine's load.

`tests/numerics/tick_solver_test.cpp` checks each yes by replaying it, each no by recomputing its proof, and both against
Clarabel on random problems, most of them near the edge of impossible.

### Post-alarm pipeline

`post_alarm_run` (`numerics/post_alarm.hpp`) answers an alarmed request with the [tick solver](#tick-solver) alone; it never
calls IPOPT. Every constant was measured on 371 study and 482 Real11 alarmed
requests, on Clarabel ([evidence](../../research/post-alarm/README.md)). The first acceptable
answer ends the search; later steps run only without one.

1. Setup: the request's own disk solve gives the bound (its objective) and the disk
   point; one more solve gives the start, the first point found that fits (no
   objective). A tick whose push there is zero has no direction, as when its limits
   balance; it gets a push of 1e-3 of its magnitude on both axes. Push problems use
   the exact disk `|a| <= magnitude`. The deadline is checked before every solve and
   never cuts one short.
2. Push: up to `PUSH_CAP` (10) solves that maximize `w*objective + sum_t y_t.a_t`, to
   a gap of 1e-10, `y` beginning at the start, except the ticks
   `warmYaw` covers, which start at full strength along those facings. A repair
   walk's confirmation passes its branch's own relaxed point's facings, every tick;
   a frame-end re-solve passes its repair branch's seed (the repair incumbent's
   facings once one is accepted, else the hit's; the fixed first branch the
   witness route's `warmYaw`). `w` starts at
   0.3; after a full-strength step that follows another, `w` grows by 1.2 (to
   1e3) and `y` moves on with momentum 0.5; a short step after one halves `w` and
   returns `y` to the last full-strength point. A point is accepted only at full
   strength: every tick's shortfall below 1e-6 and `validate` passing at the
   point's facings, so every answer is a physical candidate.
   The push stops within `G` (1e-2) of its bound, after a gain below `G/10` over
   3 steps, or at the cap.
3. An accepted answer more than `G` below the bound gets up to 3 objective-cut
   probes: the row objective >= answer + 1e-2 (MAX; <= answer - 1e-2 for MIN)
   on a fresh problem, a 5-step decaying push (step 6) from its own start,
   and the next probe only after a better answer.
4. Without an answer: the sector check (7 solves) branches on the worst tick's
   direction, 4 quadrants and then halves, each sector relaxed to its chord; all
   sectors infeasible is a certificate (`quadrant_infeasible`).
5. Reversal race: the candidates are the jump ticks within 6 of an alarm tick and
   the disk point's most short tick of any kind (at least 1e-3 short). Each gets
   the cut `n.a_t >= 0.5 m_t` against the disk point's direction; feasible cut
   problems are screened with 5 push steps in order of their bound, stopping once
   the answer is at least the next candidate's bound. Only when no screen answers
   does the best-bound candidate's push go on, to 30 steps in all. A race answer
   gets the probes of step 3, which are not held by the cut.
6. Decaying push: the plain push again from step 1's start, up to `DECAY_CAP`
   (30) steps, with `w` halved after every step short of full strength until the
   first full-strength one (at a fixed 0.3 the objective can hold ticks short
   indefinitely). Its answer gets no probes.

The result has `solve`'s shape with `backend` `tick_solver`: `feasible` with the
accepted candidate, `unknown` (`quadrant_infeasible`, `post_alarm_none`,
`time_limit`) or `cancelled`; `termination` names the step that answered
(`post_alarm_push`, `_probe`, `_race`, `_decay`). `confirmation` keeps the IPOPT
confirmation's fields (`ipoptObjective` is the answer's objective, `ipoptCalls`
is 0) and adds `method`, `pushSteps`, `probes`,
`reversalTick`, `raced`, `quadrant` and `tickSolves`. Answers, certificates
and `post_alarm_none` are cached like confirmations; a cache hit reports 0 solves.
The problem field `warmYaw` is a hint: validated by `prepare`, left out of
`fingerprint`, and read only by the pipeline.

### Frame-end re-solves

`relaxed_dispatch` in `full_strength` mode answers a request at full strength for the
search's [frame-end re-solve](../ANCHOR_SEARCH_EXECUTION_REFERENCE.md#numerical-backend-and-frame-end-re-solves)
of a chosen witness, alarmed or not ([evidence](../../research/post-alarm/README.md#full-strength-acceptance-and-frame-end-re-solves)).
After the request's disk solve (an unsupported request goes to IPOPT, and an
infeasible or validator-rejected point is `unknown` as in `solve`):

1. The answer is the disk point itself when every tick is under 1e-6 short and
   `validate` passes at its facings, else the post-alarm pipeline's answer on it.
   A sector certificate (`quadrant_infeasible`) ends the request with no IPOPT call.
2. With an answer, one IPOPT polish starts from the answer's exact facings with no
   `fallbackYaw`, and the better of the two is kept. The `ipopt_seed` turn is left
   out: it moves validated full-strength points out of IPOPT's tolerance, and
   IPOPT then reports them infeasible.
3. Without one, IPOPT starts from the disk facings turned by `ipopt_seed`, keeping
   the request's `fallbackYaw`.

The result has `solve`'s shape: `backend` is `ipopt` when IPOPT's point is kept,
else `tick_solver` (with `workerLaunched` when the polish ran). `frameEnd` records
`method` (`direct`, the pipeline's method, or `none`), `pushObjective`,
`ipoptObjective`, `ipoptCalls`, `tickSolves` and `cached`. Answers,
certificates and IPOPT's `worker_finished` verdicts are cached per run under the
problem fingerprint; a cache hit reports 0 calls and 0 solves.

### Full-strength proof

`prove_full_strength` (`numerics/full_strength_proof.hpp`) says whether a problem can be met with every tick's push at full
strength, whatever its objective, with the [tick solver](#tick-solver) alone. The [backward search](../design/BACKWARD_SEARCH.md#the-search)
asks it about a whole route before the [full-strength solve](#frame-end-re-solves), which it still runs when the proof is undecided.
It also asks about some of a route's moves, as bare ticks: each with its full push, or 0 where any push will do, as for the ticks in
front that stand for every way to arrive. There a possible answer ends with step 3's first line, all ticks within 1e-5 of full, and an
impossible one names the ticks that were over 0.1% short after step 2 of the whole problem, for the search's
[weaker presses](../design/BACKWARD_SEARCH.md#weaker-presses).

1. Solve the problem without its objective. Infeasible: nothing in this part of the directions, on to the next part.
   Undecided: the whole answer is `undecided`.
2. Solve again with each push pulled outward along itself. Without this most ticks stay short that needn't, and many problems
   end undecided.
3. No tick more than 1e-5 short: up to 10 more pulls bring the pushes to within 1e-8 of full, and `validate` at their facings
   decides between `possible`, with that path, and `undecided`. The path is any one, not the best for the objective.
4. Otherwise split the direction of the tick that is shortest, first into quarters around its push, later into halves. Each
   part asks for at least the push that its two ends' chord leaves along its middle, which every full push within it has. So
   the parts together hold every full-strength path. Go on with the deepest part, then the least short one.
5. No part left: `impossible`, a proof. More than `kFullStrengthParts` parts: `undecided`.

The [sector check](#post-alarm-pipeline) splits the same way, but has no pull, stops after 7 solves and counts a part it
couldn't decide as impossible. Neither knows the game's small-speed rule, like every problem with threshold 0.

## Problem format, version 1

Ticks are zero-based. Positions and stored velocities have `n+1` states, and yaw/input arrays have `n` entries. Position at state `t` precedes input `t`; that input produces state `t+1`. `base` is in radians; `yaw` and all facing constraints are in absolute degrees.

```json
{
  "version": 1,
  "ticks": 2,
  "position": [0.0, 0.0],
  "velocity": [0.0, 0.0],
  "magnitude": [0.1, 0.1],
  "friction": [0.91, 0.91],
  "base": [1.5707963267948966, 1.5707963267948966],
  "yaw": [-90.0, -90.0],
  "threshold": 0.005,
  "walls": [{"mode": "X", "t1": 2, "cmp": "GE", "rhs": 0.28}],
  "contacts": [],
  "objective": {"axis": "X", "sense": "MAX", "tick": 2},
  "seconds": 5,
  "stopOnFeasible": false
}
```

`seconds` is the request's wall limit (default 10). `null` is none: a
[work-only run](../RUNBOOK.md#current-physical-anchor-solve-profile-and-resume) sends it, since JSON has no
infinity. IPOPT then gets no `max_wall_time` and stops on `maxIterations`, and every continuation phase runs with
an unlimited budget. The worker diagnostics' `callOptions.seconds` is null for such a request too.

For each axis, the model zeroes an incoming component only if its absolute value is below `threshold`. It adds the fixed-magnitude control vector `magnitude[t] * (cos(base[t] + radians(yaw[t])), sin(base[t] + radians(yaw[t])))`, applies an optional ladder component cap, clips prescribed wall contacts and advances position. Normal collision velocity is reset; surviving components are multiplied by `friction[t]` to store the next velocity. IPOPT optimizes X/Z states and facings. Optional scalar Y replay validates the prescribed vertical schedule.

The `walls` field contains all scalar constraints. Modes `X`, `Z` and `F` evaluate a single state/input or combine `t1` and optional `t2` with `op: PLUS` or `MINUS`. Comparisons are `GE`, `LE` or `EQ`. Facing residuals wrap to (-180,180]. `DXZ` evaluates `abs(dx) - abs(dz)` and `DZX` reverses the axes, using the two referenced position states. Bounds/equality corridors from a TAS are compiled before export; a direct `EQ` row is checked as an equality at the solver tolerance.

The objective selects X or Z with `MAX`/`MIN`. Optional `customYaw` projects onto `(-sin(yaw), cos(yaw))`. `type: MOTION` requires a custom yaw and a positive tick; it projects that tick's displacement instead of position. `type: COAST` requires a custom yaw and a `coast` factor `A >= 0`; it projects the coast point `position + A * velocity` at the tick (the stored velocity, after friction), where the player would end up drifting with no input over ticks whose friction products sum to `A`; a route's guide objective asks for it with a `coast` factor beside its `customYaw` (`plan_problem`). Every objective is linear in the states, so the disk relaxation and every post-alarm step take it unchanged. `smoothLambda` must be zero. Optional `maxIterations` defaults to 10000. Optional `fallbackYaw` contains `n` facings for an alternative automatic-inertia initialization. Like `yaw`, it is excluded from the physical problem hash. Explicit inertia patterns and threshold-zero requests retain their single-phase solve.

A contact is `{"state": 356, "axis": 0, "plane": 700.4250000119209, "direction": -1}`. Axes 0/1 mean X/Z; direction +1 approaches an upper plane, -1 a lower plane. The proposed move must reach the plane from the allowed side, after which normal position is anchored and stored normal velocity is zero. Tangential motion continues. The NLP requires the move to cross the plane by `SOLVER_MARGIN` (1e-4, `schema`), so rounding never leaves a planned contact short. Independent replay refuses to reset a component for any missed plane, including a shortfall below the positional tolerance. The optional exporter infers this schedule from recorded collisions and zero normal velocities, including history before the selected start. An unresolvable direction causes an export error.

Optional `inertiaPattern` has two entries per input tick: `0` requires zeroing, `1` positive survival, `-1` negative survival, and `2` leaves the branch unrestricted. It requires a positive threshold. With no explicit pattern, the worker solves unrestricted carry, then inferred zero events, then complete fixed patterns, with bounded refresh attempts. Independent replay always applies the automatic threshold and checks any explicitly requested branches. Positional feasibility tolerance is `REPLAY_TOLERANCE` (1e-4, `schema`); branch mismatches and missed wall hits are rejected separately.

## C++ API

`prepare_problem` (`numerics/model.hpp`) checks a request's JSON, fills its defaults and returns the typed `Problem`
every numerical stage reads. It discards external `source` metadata; provenance is absent from typed problems,
worker messages and result summaries. Other unknown keys and malformed requests throw `std::invalid_argument`
before any process starts. `solve_numerical(problem, seconds, stop_on_feasible,
worker, cancelled, on_incumbent)` (`numerics/solver.hpp`) runs one solve in a worker process at path `worker`, which
receives the problem's JSON. `cancelled` is polled for cancellation (empty never cancels) and
`on_incumbent(candidate)` receives each valid objective improvement, so a caller can save incumbents while a solve
continues; keep it short. The typed `NumericalResult` encodes the result the CLI writes. `validate(problem, yaw)`
(`validation/numerical.hpp`) replays facings independently. Caller orchestration chooses input patterns, stores
multiple candidates and splices selected spans.

`attach_capture(request, capture, start)` (`io/capture.hpp`) attaches a ladder capture as `--ladder-capture` does and
returns the prepared problem without changing either input.

## Validation and limits

Optional local Java replay supports exact movement arithmetic with declared contacts or discovery against a supplied static collision scene, neighboring-angle repair and `SaveIO` TAS export. It requires no running Minecraft client. See [REPLAY.md](REPLAY.md) for scene format, commands, regression evidence and supported mechanics. Continuous acceptance and local replay acceptance remain separate results.

See [MOVEMENT_PORT.md](MOVEMENT_PORT.md) for the current limitations and coefficient compilation workflow. The numerical fixtures keep their original sprint assumptions; recompile them with the mod input state before using them for Minecraft replay. Local collision discovery covers the supported 1.8.9 static-block/ladder profile, not every Minecraft mechanic or a complete real11 world snapshot.

The parent validator uses standard-library scalar arithmetic in world coordinates. It reconstructs the path from returned facings, including actual automatic inertia and conditional wall clipping, and checks every requested row. The CasADi worker uses separate sparse state variables and relative positions. Returned positions or success flags are not trusted for acceptance.

These are local optimizations and prescribed-contact continuous trajectories. They are not global optimality or infeasibility certificates, general collision detection, or byte-exact Minecraft validation. Small authored constraints can disagree with the continuous coefficients: the original full real11 route has a recorded mismatch near states 651/652. The solver keeps its tolerances and reports the failed search. Prefer the intended shorter spans and validate realized game behavior separately.

## Prescribed ladders and vertical replay

Optional `ladderTicks` contains `n+1` booleans, one for each state. On input tick `t`, each horizontal component after inertia and acceleration is clamped independently to `[-(double) 0.15F, (double) 0.15F]` before wall reach and friction. The final flag is needed to construct final climb carry.

Optional `ladderPattern` contains `n` pairs: `-1` selects negative saturation, `0` the free interval and `1` positive saturation. Non-ladder entries must be zero. Explicit branches remain fixed. Otherwise each phase infers branches from its seed and tries bounded neighboring cap regimes, including adjacent branches at an active boundary. The scalar validator always applies the actual clamp.

Optional `vertical` uses the Minecraft 1.8.9 profile:

```json
{
  "profile": "minecraft-1.8.9",
  "position": 5.0,
  "velocity": -0.0784000015258789,
  "onGround": true,
  "previousHorizontalCollision": false,
  "threshold": 0.005,
  "jumpVelocity": [null, 0.41999998688697815],
  "sneak": [false, false],
  "contacts": [{"state": 1, "plane": 5.0, "direction": -1}]
}
```

`jumpVelocity` and `sneak` have one entry per input. A non-null jump impulse requires the prior grounded state. Vertical inertia has its own threshold, independent of horizontal `--threshold 0`. Replay applies the downward ladder cap, sneak holding, gravity 0.08 and float 0.98 drag. Climb carry is `(0.2 - 0.08) * (double) 0.98F`.

Vertical contacts specify the player's feet Y at the resulting state. Direction `-1` is a floor and `1` a ceiling. A floor with `step: true` declares a step up to float 0.6 blocks, including a step during a grounded jump or an airborne landing. These are prescribed events, without supporting geometry checks. Optional `referencePosition` and `referenceVelocity` have `n+1` entries and become hard acceptance rows at the replay tolerance. Capture attachment supplies both.

Ladder ticks stay fixed when the path changes. Climb-proven cells infer a schedule for a captured route; they are not a complete world map. General geometry discovery and validation against ladder hitboxes remain future orchestration work.

## IPOPT worker: the final solve

`pkc_ipopt` solves one fixed numerical problem with the IPOPT worker `pkc_numerics_worker`, which links casadi's C++
library with its IPOPT plugin (pinned 3.8.1); the search calls the same worker for the frame-end polish. An optional
headless Java exporter reads ordinary captured TAS files using the repository's existing physics compiler; the mod's
engine, UI and save format are unchanged.

### Setup and first solve

Build as in the [runbook](../RUNBOOK.md#build), then:

```sh
build/native/cpp/pkc_ipopt \
  --input tests/fixtures/numerics/real11-400.json.gz \
  --seconds 10 --output /tmp/real11-result.json
```

The copied real11 fixtures contain 200 and 400 ticks, every facing row in their selected spans, prescribed wall contacts, and per-axis inertia. Their acceleration coefficients use the captured Force 45 / Derive policies. The fixture source and SHA-256 are recorded inside each request.

`pkc_ipopt` runs the worker from its own directory. Nothing installs or downloads at run time.

### Command-line options and results

`--feasibility-only` stops at the first independently validated feasible candidate. Otherwise the worker optimizes the objective and the parent retains the best valid candidate it sees. `--seconds` bounds worker startup, model construction and optimization together. A successful local optimization can finish earlier. `--initial-solution previous-result.json` takes that result's facings as a warm start and preserves the request's original facings as a fallback for automatic inertia continuation. Both use the same total time limit. `--threshold 0` disables inertia zeroing; `--no-recorded-walls` removes prescribed contacts. These options change the requested model explicitly.

The parent validates the initial facings before launching the worker and retains them if feasible. Feasibility-only mode can therefore return an already valid seed without starting IPOPT. An invalid seed remains an initial guess. During optimization, the worker also keeps the best automatically replayed path, uses its actual inertia pattern for polishing, and retains the best nominally feasible phase iterate instead of a failed final iterate. With a distinct fallback, the warm attempt receives 40% of the remaining worker budget and the fallback can use the rest. A successfully polished incumbent is not polished again unless the best path changes.

Continuation and phase callbacks pass typed facings, branch patterns and candidates. JSON is parsed at the worker
request boundary and encoded when sending candidates and phase diagnostics; phase and seed choices are enums.
Scene objectives, numerical objectives, disk objectives and candidate ranking share the `ObjectiveSense` enum;
its I/O names remain `MAX` and `MIN`. Numerical and disk objectives also share `NumericalObjectiveKind` for
`POSITION` and `MOTION`.
Constraint rows and disk rows share `Comparison` and `RowOperation`, encoded as `EQ`/`GE`/`LE` and `MINUS`/`PLUS`.
Their enum order preserves the lexical ordering used by sorted row keys; route rows use `RouteRowPhase` for
`departure`/`run`.

`--ladder-capture /path/to/captured-tas.json` attaches prescribed ladder ticks and vertical references from a
Minecraft 1.8.x debug capture. It identifies climb states by stored upward velocity and horizontal collision,
then includes other recorded states in those climb-proven cells and authored LADDER overrides. `--capture-start`
overrides the zero-based capture start; otherwise the original request's `source.startTick` is used, defaulting
to zero. The importer resolves this before preparing the typed problem. Initial horizontal position and
velocity must match the capture. Jump inputs are treated as taps; held-jump cooldown is outside this interface.

```sh
build/native/cpp/pkc_ipopt \
  --input tests/fixtures/numerics/real11-400.json.gz \
  --ladder-capture /path/to/real/11.json \
  --seconds 10 --output /tmp/real11-ladders-result.json
```

The copied `real11-200-ladders.json.gz` and `real11-400-ladders.json.gz` fixtures already contain this schedule and can be passed directly to `--input`. The original fixtures retain their original physics.

The result file is written atomically. Standard output contains one short JSON status, and the exit code is:

| Code | Status | Meaning |
| --- | --- | --- |
| 0 | `feasible` | The independent replay validated a candidate. |
| 2 | `unknown` | No validated feasible candidate was found. This is not an infeasibility proof. |
| 3 | `error` | Invalid input, missing runtime, worker failure or invalid protocol. |
| 130 | `cancelled` | Cancellation discarded the in-flight result. |

The file includes `candidate.yaw`, world-coordinate `candidate.positions`, stored `candidate.velocity`, objective, violation, first-feasible and total timings, termination reason, worker status, phase iterations and rejected-candidate diagnostics. Each phase identifies its `kind` (`carry`, `zero_events`, `fixed_pattern` or `incumbent_polish`) and attempt `seed` (`initial` or `fallback`). A timeout retains a validated incumbent. IPOPT success without a valid candidate yields `unknown`. If a worker errors, an already validated seed or candidate can still yield `feasible`, with the error retained in diagnostics. `workerStatus` describes the last completed phase; `feasible` does not certify objective optimality. SIGINT/SIGTERM cancel the command. A failed fixed-pattern solve is also only a failed local search for the broader problem.

With ladder/vertical fields, the candidate also includes inferred `ladderPattern`, `horizontalCollision`, `y`, `vy`, `onGround`, `verticalFailures` and the final vertical `resume` state. Phases record `capAttempt` and `ladderSaturated`. Initial vertical velocity is already stored carry. A completed horizontal collision, together with ladder occupancy at the next state, establishes that next state's climb velocity; the upward movement happens on the following tick. Preserve the stored velocities and previous collision flag when splicing.

### Export a new captured TAS

From the repository root, with the usual JDK 21 Gradle configuration:

```sh
./gradlew -I standalone/native/gradle/export.gradle :core:exportStandaloneIpopt \
  -PipoptCapture=/absolute/path/to/captured-tas.json \
  -PipoptTicks=200 -PipoptOutput=/tmp/problem.json

build/native/cpp/pkc_ipopt \
  --input /tmp/problem.json --seconds 5 --output /tmp/result.json
```

The exporter accepts JSON or gzipped JSON with an angle-solver seed. It compiles the core and test fixture reader without running tests or launching Minecraft. Optional properties are `ipoptStart` (zero-based), `ipoptInputs` (`KEEP` or `FORCE_45`), and `ipoptSprint` (`DERIVE`, `ALWAYS`, or `NEVER`). Input and sprint settings, including per-tick overrides, otherwise come from the captured TAS. A changed start requires a recorded state at that tick.

If the checkout pins another machine's Gradle Java home, add `-Dorg.gradle.java.home=/absolute/path/to/jdk21` to the Gradle command.

All positional rows in the span are hard constraints, including a legal-mode goal wall. Start position and stored velocity are fixed to the captured state. Start-position bounds absorbed by the native compiler are restored when they add a restriction. An initial no-turn row is restored around the fixed start facing. Facing equalities use the typed target's normal 1e-4 equality corridor, without sine-table-cell widening. Relative references outside the span and displacement constraints on its initial state are rejected explicitly. Facing on the final state belongs to the next input and lies outside this span's facing domain. Smooth lambda must be zero.

The exporter selects the game's per-axis inertia threshold when supported. For a game model with combined horizontal inertia, it exports `threshold: 0` and records `perAxisInertiaSupported: false`; the standalone model then carries all velocity normally. The solver does not implement combined inertia or game arithmetic.

### Numerical row reduction and bound extraction

Every IPOPT phase (`fixed_phase`, `numerics/worker.cpp`) reduces duplicate and weaker rows and lets CasADi extract
simple bounds. The search still chooses all inputs, contacts and constraints before solving. Request contents,
ownership metadata, hashes, resume contexts and the parent validator are unaffected.

#### Numerical rows

[`reduce_walls`](../../native/cpp/include/pkc/numerics/constraints.hpp) builds a worker-local row list without mutating
the request:

- For absolute X/Z inequalities on the same state, retain the largest GE bound and smallest LE bound separately.
- For other constraints, remove only exact duplicates of the expression/comparison/RHS. Diagnostic names and ownership metadata do not distinguish numerical expressions; the complete originals remain in the request.
- Preserve different states, axes, relative operations, RHS values and equalities. Inconsistent bounds are not replaced with a feasible one. No coordinate rounding occurs.
- Facing bounds wrap at 180 degrees. Different facing RHS values are **not** reduced by scalar bound ordering. Relative/cross-axis rows likewise retain distinct restrictions.

`phase.wallReduction` records `original`, `retained`, `representatives` (original row indices), and `sourceIndices`
(the original indices covered by each retained row). `result.problem.constraints` reports the original request count.
The row reduction is numerical assembly, not candidate pruning or a new equivalence rule.

#### Bound extraction and monitor correctness

`fixed_phase` sets `detect_simple_bounds`. The [CasADi API](https://web.casadi.org/api/html/d4/d89/group__nlpsol.html)
describes extraction of single-variable constraint entries into variable bounds. This does not relax the model or
change inertia, motion equations, contacts, facing choices or tolerances.

The returned `g` vector no longer matches the original bounds after extraction, so `Monitor` evaluates a saved CasADi
function of the **unextracted assembled constraint expressions at x**, on iteration callbacks and on the final
result.

Phases report `simpleBoundExtraction: true` and `constraintRowsBeforeExtraction`, the number of assembled
motion/guard/wall scalar rows **after row reduction but before extraction**; it is not the backend's remaining
general-constraint count. A successful local solve is still not a global optimality or infeasibility certificate.

#### Tests and measurements

[`constraints_test.cpp`](../../native/cpp/tests/numerics/constraints_test.cpp) covers source mapping, contradictory
bounds/equalities, angular/relative distinctions, exact float values, input immutability and translated random
trajectories with known feasible controls. [`worker_test.cpp`](../../native/cpp/tests/numerics/worker_test.cpp) covers a
misleading supplied constraint vector, nonlinear expression checks, mixed extracted/non-simple rows, final-point
preservation with iteration reporting disabled, and feasibility early stopping; returned candidates are checked
against the full original request.

On an archived 67-input NLP, both changes together cut wall rows from 278 to 91 and IPOPT iterations from 17 to 11
([probe](../../research/last-jump-runs/row-benchmark/production_bounds_probe.py),
[results](../../research/last-jump-runs/row-benchmark/production-bounds-results.json)).

### Pure feasibility

Early stopping and objective choice are independent. `--feasibility-only` and request `stopOnFeasible: true` retain the configured directional objective by default. Explicit request `objectiveMode: constant_zero` selects pure feasibility and requires feasible stopping. Default `objectiveMode: configured` does not imply optimization continued past the first feasible point. Every original constraint/contact is still checked; `candidate.objective` remains its measured value. An already valid seed can return before worker startup. [Integration and compatibility](../ARCHITECTURE.md), [mode benchmarks](../OBJECTIVE_MODES.md).

## Tests

The numerical tests are in `native/cpp/tests/numerics/` and `native/cpp/tests/tools/ipopt_test.cpp`; the real-worker
tests need `pkc_numerics_worker` ([testing](../TESTING.md)).

The integration tests cover a known optimum, contradictory constraints reported as unknown, both real11 spans with all facing rows and contacts, warm-start objective recovery, a cap-regime optimization with an analytic optimum, and ladder/Y capture attachment through the CLI. Ladder fixtures must match every recorded Y position and stored vertical velocity. The reduced `real11-ladder-evidence.json.gz` reproduces the inferred first-400-tick schedule without depending on an external capture file.

Other tests cover independent replay, missed and wrong-side contacts, fixed patterns, relative/angular rows, malformed candidates, cancellation, timeout, seed retention, recovery after a failed phase, fallback exploration, rejected fake success, atomic CLI output, ladder timing, vertical contacts/steps and state handoff. The warm-facing fixture contains copied facings from the separately archived 400-tick diagnostic results.
