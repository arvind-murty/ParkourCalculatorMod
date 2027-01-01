# Results, terminology and debugging

For current physical-anchor search use the [execution reference](ANCHOR_SEARCH_EXECUTION_REFERENCE.md). It separates a consumed proposal, admitted program, constraint variant, evaluation, solver wrapper and worker launch; these counters must not be interchanged. A strict finish-bound exclusion is different from a landing dropped for a faster one, a resource cap, an analytical absence proof, exact operational oracle rejection or suspended work.

Current saved evidence: `DFS.transferTimeBounds`, `timeBoundExclusions`, `landings` (every one expanded) and the final frame's `finishReserves`; each frame's `droppedNodes` and its records' `droppedBy`; `interactionGate.metrics`; and the profiled arms' `requests.json` invocation fingerprints/stop/worker status/owning routes and `summary.json` `stop` report ([solve reports](#solve-reports)). Use [matched results](../research/hard-jump-comparisons/README.md) for source provenance. A common-case rejection before side fan-out creates no side programs/workers.

Start with [architecture](ARCHITECTURE.md) for call flow, [runbook](RUNBOOK.md) for execution, and [Real11 guide](REAL11_GUIDE.md) for the existing corpus. Do not launch a new long solve just to answer a question already logged.

## Vocabulary and units of work

| Term | Meaning |
| --- | --- |
| Corridor | The adapter view a solve runs under, part of its identity: a stage's request and guide, or the whole search's (`EventCorridor`, `search/anchors/adapter.hpp`). No intrinsic tick cost or fixed dynamic state. |
| Prefix inputs | Number and identities of already modeled **input ticks**, not estimated arrival at a common spatial goal. |
| Program | Concrete discrete movement/input/contact history, scalar vertical trace, constraints and provenance; horizontal facings are still variables. |
| Duration | A profile's `duration`: its number of input ticks, run ticks included. |
| Airtime | A jump's jump input plus its air inputs through the landing: 12 for a flat jump, 3 under a ceiling 2 blocks above the feet, 2 for a slab boost, and for a grind or corner jump cancel 2 onto a face at the take-off height under its jump tick, or the jump input plus the fall onto a lower one. A run-off's is its walk-off input plus its air inputs through the landing. A request's per-leg `route['airtimes']` keeps that name. |
| Passage description | The phase cover chosen for one box encounter within a landing segment (`constraints/encounters`) and the clearance rows it implies. Many descriptions can yield one effective row set. |
| Constraint variant | One concrete hard row/contact alternative for a fixed program. A schedule can require many such trials. |
| Branch | One handled constraint alternative. It may be screened or stopped before worker dispatch. |
| Solver wrapper / worker launch | The numerical driver may return a validated feasible seed without IPOPT in early-stop mode. A worker launch starts a subprocess numerical solve. One worker can have multiple internal phases/iterations/callbacks. |
| Relaxed candidate / frame-end re-solve | Automatic discovery answers numerical requests with the disk relaxation (no worker); its candidates carry `model: relaxed_disk`. Before the search commits to a chosen relaxed witness, a frame-end re-solve replaces it with a full-strength physical one. |
| Repair search/state | Inner fixed-program enumeration/refinement and its resumable queues/logs. It is not an IPOPT mixed-integer mechanism. |
| Spatial probe | Auxiliary arrival solve used to compare alternatives at a common spatial goal; does not by itself establish a complete route. |
| Accepted prefix | Numerically and physically accepted for its recorded horizon. Not a complete terminal incumbent. |
| Unknown / suspended / exhausted | No accepted witness yet / unfinished saved work / declared domain drained. None alone certifies physical impossibility. |

## Result layers

1. **Numerical:** IPOPT/parent scalar validation satisfies the fixed continuous request. Read `status`, `termination`, `best` or `candidate`, violations, worker phase diagnostics. Worker “feasible” is not global optimality or scene discovery.
2. **Vertical/event:** Selected run/jump/landing/stepping/ceiling schedule agrees with scalar motion, impulses and ground timing.
3. **Scene:** Swept Y→X→Z collision/body checks agree with the scene's faces.
4. **Corridor:** The accepted physical trajectory also meets the selected broad route/projection/signature. A corridor rejection can be physically valid on a different signature; inspect rather than label IPOPT infeasible.
5. **Executable replay/export:** Float yaw, input/sprint/cooldown, sine-table and finite-scene replay plus JSON round trip pass the replay report. Actual-world mod validation remains separate.

Inspect `solveIdentity` and `candidateFilter.corridorAudit`. Every solve models the whole scene and the whole program. A skipped check is neither PASS nor FAIL.

## Report layout and safe inspection

A finished report holds `result` and `validation` (the independent replays of the incumbent). `result` carries `status` (`feasible`, `cancelled` or `unknown`), `termination` (with `message` naming the budget when a component's own time budget ended the search), `best`, `work`, the scene's face table in `faces` (each face's `name`, `id`, `axis` (0 X, 1 Y, 2 Z), `sign`, `plane`, `cover`, `regions` and `closed` cover edges; [scene surfaces](design/SCENE_SURFACES.md#faces)) and the continuation in `result.searchState`; a progress save may not yet contain a final `result`. Inner `repairState` has `attemptLog`, `contactLog` (each entry's `termination` is its route search's; `reason` says why the repair set a solved branch aside: a candidate filter, a vertical schedule mismatch, or a hit on a face that is a new hit point (`repair_hit`) or one the branch already enumerates (`enumerated_obstacle_hit`)), constraint generation and pending/inFlight/completed/unresolved state. The solve entry (`native/cpp/src/search/application.cpp`) assembles the report; read it for the exact schema.

Read large files selectively:

```sh
build/native/cpp/pkc_report runs/real11-cold-new.json.gz --output runs/real11-cold-new.json
python3 - <<'PY'
import json
report = json.load(open('runs/real11-cold-new.json'))
r = report.get('result', report)
print('keys:', sorted(r))
print('status:', r.get('status'), 'termination:', r.get('termination'))
print('work:', r.get('work'))
s = r.get('searchState', report.get('searchState', {}))
print('continuation keys:', sorted(s))
PY
```

For automatic discovery, `best` is the incumbent, always a physical
frame-end answer, also when the run is cancelled; `null` when no finish was
confirmed. Each chosen record's `frameEnd` holds its re-solve's status and
attempts, and the DFS transitions log `frame_end_confirmed` and
`frame_end_rejected`. In `work`, `workerLaunches` and
`feasibleSeedReturns` count interim IPOPT only; `conicCandidates`,
`relaxedFallbacks` (and `relaxedFallback:unsupported`) describe relaxed requests,
`confirmations`, `confirmationIpoptCalls` and `confirmationTickSolves` the
answers to alarms, and `frameEnds`, `frameEndRejections` and
`frameEndIpoptCalls` the frame-end re-solves. The solve report labels each
request's status with its solver and adds a `Frame-end re-solves` row.

Do not dump complete multi-MB reports to the conversation. Use tables/counters and link exact provenance. Resume snapshots repeat history; count identity deltas, not list lengths summed across files. Logs do not always align one-to-one: the saved Real11 corpus has two missing post-validation records with ambiguous possible branch placements. Preserve that ambiguity.

## Solve reports

A profiled run (commands in the [runbook](RUNBOOK.md#run-a-solve-and-report-it))
writes these files to its output directory:

| File | Contents |
| --- | --- |
| `report.md` | The readable report: outcome, why the search stopped, every block's collision boxes (X, Y and Z bounds), the route tree, one section per partial route, and each frame's search tree. |
| `routes.json` | The same per-route trace as data. |
| `nodes.json` | Each frame's search tree as data. |
| `summary.json` | Best route, timings, work counters, replay verdicts and the `stop` report. |
| `requests.json` | Every solver request with its fingerprint, status, IPOPT status, wall seconds and `owners`; a relaxed request also has its `backend` and its alarm `confirmation` or `frameEnd` record. |
| `report.json.gz` | The full saved search state; read it with `pkc_report` (paired `.store.sqlite3`). |
| `provenance.json`, `profile.json`, `bookkeeping.json` | Source revision and hashes, fixture, interpreter; timing buckets. |

`report.md` names routes by what they do, never by hash: route `F.N` is route N of
frame F, grouped under its movement (jump ticks, the faces it starts on, lands on
and runs across, ceiling hits, wall touches and named cases), and each route lists
the obstacles it passes with the sides taken (for example `B6+B7 Z-: Z- then X-`; an obstacle is a
face the route hits, named by its blocks and side, a top face by its blocks alone, and a corner side reads `X+Z+`).
Each partial route in `report.md` and `routes.json` has:

- its parent route, the constraint rows inherited from the parent's solved route
  (what `retain_prefix` copies) and whether its starting facings were seeded from it;
- the choices the movement generators ruled out by reachability before building them
  (the `InteractionGate` exclusions, tagged with the frame and the generator's face and
  contact kind): the choice, the player-centre area checked, the ticks, the check, how
  often it was ruled out and the first reason; a frame whose generators built nothing
  still gets this section;
- the avoidance alternative accepted for it. Routes from one movement program share
  a single repair run, kept on the first route of that program;
- on that route: every prepared obstacle encounter (possible phases, already-clear
  phases, the sides ruled out at each phase, vertical-clear phases);
  the decisions to make (the sides to keep around each obstacle in reach, and which
  rectangle of a contacted face of several rectangles to touch or land on); every option rejected
  before solving, with its decision, rows, the check
  (interval, travel-distance, single-row or linear-relaxation reachability) and
  where it failed; duplicate and dominated options; every alternative sent to the
  solver with its outcome, its solves (request number, status, IPOPT status, seconds)
  and scene validation (a route whose solve left a clip to the next movement says
  "Deferred to the next movement: <face> at tick N phase P (its switch window runs past the program's end, after
  <face>)" under its
  table); an alternative without a solution is `infeasible (<check>)`
  when the pre-solve check on its compiled problem proved every attempt infeasible,
  `infeasible (IPOPT local)` when IPOPT reported local infeasibility for every solve
  (the search counts both as infeasible and never retries them), `infeasible (disk relaxation)`
  when every solve was a relaxed one, `rejected (IPOPT <statuses>)` for other IPOPT
  outcomes, and otherwise the alternative's own status; the movement's total solver seconds; a families table (the
  alternatives that differ only in when they switch obstacle sides, each switch
  named by its input, with the switches the climb solved, the best one and how many
  were never solved); the kept alternative; and the unresolved or pending alternatives.

Every frame whose frontier solved decision nodes, finished or not, also gets a search
tree. Node `F.N` is the Nth node frame F solved; a node built from a held take-off
reserve or alternative sits under the node that held it. The tree opens with the frame's
counts: nodes by outcome, prefixes generated, ruled out by the screens, rejected by
the search policy (when generated or when taken from the queue), expanded and left
unexpanded. An outline follows, nesting each node under its parent with its inputs and
its own movement in words: run ticks on a face, jumps, walk-offs, the obstacle sides it
keeps to (`keeps to the Z+ side of B6 Z+, then the X+ side of B6 Z+`; a side bounded on two
axes names both, `the X+ side of B6 Z+ and the Z+ side of B6 Z+`, the corner space
past them), ceiling hits, grinds with the side of the block they enter from, step cases,
and landings. A landing input ends an airtime, so the ground inputs after it
are run ticks. A node can start on a landing input, after a two-tick jump. Each node then
gets a section with its outcome, the same repair detail as a route (obstacle checks,
rejected options, every alternative solved with its requests, families, kept choice) and
what its expansion generated: the nodes it led to, the children still queued unsolved, its
children pruned when generated, grouped by reason (the screens' reachability,
disk-relaxation and bound proofs, and the search policy's rejections), and its
faster take-off candidates by landing face (each kept one with its run ticks, landing, its face's bound and
children; the others grouped as not reached below the bound, and jumps back onto the launch face held because they
do not fit it, with their
room and natural jump), and its held side variants, named by each judged crossing (each
reserved behind a forward node whose side rows were slack, and restored once that node's
branch died, or promoted because every forward was tight or failed; one whose forward is
not solved yet is left out). The frame start's own expansion comes first.

A request's `owners` are the routes whose repair log holds its problem hash; an
empty list means no saved route kept that solve. The `stop` report lists suspended
frames with their unresolved and pending alternatives, the routes closed because
every alternative is infeasible, and the owners of every request without a solution
(its routes, or the search-tree nodes whose alternatives sent it).
The `Disk-relaxation pre-checks` line under it counts the run's disk-relaxation screens
(`interactionGate.relaxation.screen`, also `summary.json` `relaxationChecks`, which also
holds the `candidate` counts): solved and infeasible. The trace is a pure
function of the saved search state, so regenerating it never changes a run.

### Backward reports

A [backward solve](design/BACKWARD_SEARCH.md) (`--search backward`) has no tree of partial routes. Its report holds the answer
where a forward one does (`best`, `task`, `faces`, `work`, `termination`), a null `searchState`, and `backwardSearch`: the
answer's moves (`route`), each anchor's earliest tick, the whole routes left open, the counts of what was tried, also by face,
the [repairs that ended undecided](design/BACKWARD_SEARCH.md#repairing-a-list) (`undecidedRepairs`), the dearest first, and the
seconds. The seconds, `solves`, `work` and `undecidedRepairs` include what went into
[faces on the way](design/BACKWARD_SEARCH.md#faces-on-the-way), the other counts don't. `termination` is `first_feasible` with a route, `search_exhausted` with nothing left, or what stopped it.

`tools.profiling.run` and `tools.profiling.trace` write for it (`tools/profiling/backward.py`):

| File | Contents |
| --- | --- |
| `report.md` | One page: the outcome and what keeps it from being a proof, the route move by move with its anchors' earliest ticks, the faces it is kept off, the whole routes not settled, what was tried by face, the repairs without an answer, and the blocks. |
| `routes.json` | The answer's moves and every tick of it, and the open routes. The facings are the solver's own, not exact enough to play. |
| `summary.json` | As for a forward solve, with `backwardSearch`'s counts. |

There is no `nodes.json`, and the report can't be resumed.

## Failure investigation workflow

1. Fix the claim and context: cold discovery, seeded control, prefix, terminal objective or actual replay? Record fixture revision, allowed choices and source hash.
2. Trace one candidate from generator choice → append → profile/schedule → compiled coefficients → exact rows/contact alternatives → screen → dispatched request → scalar result → physical/corridor checks → retention/child program → final/resume state.
3. If no numerical request occurred, inspect source cursor, deadlines, duplicate counters and pre-dispatch proof. Raising IPOPT time cannot fix symbolic starvation.
4. If the worker succeeded but the candidate was rejected, identify the exact check, phase and residual.
5. For a suspicious block/tick, ask the **shared interaction query** with the actual compiled context. Inspect swept Y extent, X/Z envelopes and selected contacts. Endpoint height or a soft guide is not a reachability proof. Impossible required contact rejects the proposal; impossible unwanted contact creates no avoidance.
6. For repeated work, compare physical/context keys and exact effective rows; distinguish raw descriptions, unique models, dispatched calls and worker callbacks. Never infer that many duplicate descriptions mean every numerical call was duplicated.
7. For pruning, distinguish a dropped landing or arrival from a strict optimistic-finish exclusion: its `dropped` record ([search records](design/SEARCH_RECORDS.md)) names the faster landing that beat it, or the dropped one it waited on.
8. Add a minimal generic regression and a fixture-specific one. Then run only the checks needed to validate the hypothesis, before broadening.

## Profiling and evidence

Use the existing `generation_diagnostic`, `audit_generation`, `CountingCompiler` and `SearchWork` counters; [performance](PERFORMANCE.md) owns profiling and timings. Keep BLAS/OpenMP threads bounded, record overlapping jobs, and do not benchmark compiler rebuilds concurrent with solves.

Preserve plain/gzip JSON, exact constraints, source hashes, command/settings, wall and worker time, and any replay checks. Gzip evidence should use deterministic `mtime=0`; JSON must reject NaN/Infinity. Never round coordinates before re-evaluating a tight constraint. New outputs belong in new paths, with a manifest when archived. Historical source hashes are not updated just because explanatory documentation changes.


## DFS reports

`result.searchState` contains `stack`, archived `frames`, `suspended`, ordered `transitions`, `initialRoots`, cumulative calls and the incumbent. Frames name their shared spatial goal and retain parents, a symbolic generator/cursor, unscored `ready` programs, scored `records` and `inFlight`. A frame may be archived, but has only one execution owner among active/suspended/refinement queues.

Record `arrival` is a validated goal time. `value` is that program's local objective, not an arrival lower bound. `child` is the actual committed discrete program. A parent's current best child can improve during refinement; the descended frame's saved `parents` is the authoritative program used for that descent. `variantOf` records inherit numerical provenance but do not own additional worker calls; don't sum their copied logs again.

Per-worker diagnostics retain `request`, `problemHash` and `callOptions` (whose `seconds` is null in a work-only run, which has no wall limit), with exact magnitude/friction/base arrays, fixed constraints, contact schedule and initial state. Completed inner branches and contact-validation entries carry a shared `branch` key; `validationStatus` distinguishes accepted, rejected, no candidate and not-run validation. A stopped validation is not an IPOPT failure.
