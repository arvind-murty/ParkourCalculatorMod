# Search records

## Contract

- Records are opt-in (`--records`) and never change the search: a work-only run's report is identical with them on
  and off, apart from wall-time fields.
- Every proposal the search checks gets one `candidate` event; later changes are `fate` events keyed by the candidate
  id (`program_key`); a candidate's final fate is its last event.
- Record values are the search's own, taken where it computed them; nothing is screened or solved for a record.
  Research reads quantities from records and reports instead of recomputing them.
- Only some fates are physics verdicts; the rest are the search's pruning ([physics and policy
  fates](#physics-and-policy-fates)).
- `tools.profiling.records` checks a run's records against its report ([checker](#checker)).
- `--debug` (with `--records`) adds [debug events](#debug-events) between them; the other records stay byte-identical
  and the report unchanged.

## Overview

An opt-in stream of what the anchor search did with every candidate it checked: `pkc_solve --records PATH` (or
`tools.profiling.run --records`, which writes `records.jsonl` in the run directory). It exists so the learned search
can label each generated move by its real fate; the saved state keeps programs only for kept nodes and arrivals.
Writing the records never changes the search: with them on and off a work-only run's report is identical apart from
wall-time fields. The writer is `io/search_records`; the events are built where the search already computed their
values (`search/node`, `search/frontier`, `search/dfs_search`), and nothing is screened or solved for them.

`search/events.hpp` owns the typed candidate/fate payloads and the shared lifecycle enum. Expansion and take-off
rules are distinct variant alternatives; their source labels are derived by the writer. Frontier hooks carry these
records, and `SearchRecords::write` encodes them. Saved DFS transitions share their semantic fields with fate events,
so mirroring a transition does not serialize and strip a temporary JSON object. Optional fields preserve omission;
nullable fields preserve explicit nulls, including candidate ids for proposals that built no program.

## Format

One canonical JSON object per line (`canonical_json`), streamed as the search runs, no timestamps. The first line is
`{"event": "header", "version": 1, "implementation": "native", "case": <digest of the case>, "workOnly": ...}`; a
`--resume` run appends `{"event": "resume"}` and continues (work an interruption undid may repeat, so compare
uninterrupted runs). Every other event has `event`, `frame` and `candidate`, the candidate id: the program key
(`program_key`, a digest of the whole program but the fields it leaves out, among them the repair state), the id the search's reserves and exclusions use. A candidate's
final fate is its last event.

### `candidate`: one per checked proposal, in check order

| Field | Meaning |
| --- | --- |
| `candidate` | The checked program's candidate id (also its exclusions' id); null for a proposal that built no program. |
| `sibling` | The checked program's sibling key (`sibling_key`): equal for candidates with the same inputs from tick 0, landing face and end height, whatever they launched from; null exactly when `candidate` is. |
| `parentNode`, `parentTicks` | The decision node and duration of the program the move is composed onto: the expanded program, or for a faster take-off its run-tick base. `frameStart` at a frame's root. |
| `node` | The child's decision node once linked, else null. |
| `source`, `rule` | `expansion` with `{type, ordinal}`, or `faster_takeoffs` with `{role, k[, entry]}`: `role` `base` (a run-tick base whose newest run tick switched rectangle, the only bases checked), or `move` (a transfer, `entry` its landing face's key); `k` counts the run ticks before the checked choice. |
| `movement` | `{type, cases, ticks, runTicks, jump, support, target, sides}` of the appended choice; `sides` its side variant's judged crossings' sides in the move's order (empty when untagged). |
| `moveKey` | `move_key(parent, program)` (`program.hpp`): the text the learned search's dataset matches moves by. |
| `label` | The checked program's queue-priority counts (`comparison_label` from the frame's span start, as `DfsSearch::priority`): `{T, start, J, R, A, tickCost, mode}`, `T` the program's ticks and `J`/`R`/`A` its jump, run and air ticks from `start`. Absent without a program. |
| `backwardRules` | With a landing rule not `off` ([O10's landing rules](ANCHOR_POLICY_DECISIONS.md#landing-rules-anchorsearchbackwardrules)): a list of `{closer, arrivesAway}`: for a ceiling hit, grind or corner jump cancel the region at its start first, then the region the move ends in (a landing's rectangle, a stepping case's position after), each value the rule's measure in blocks (absent for a rule that is off or a region out of reach). Absent otherwise. |
| `backward` | A backward variant's verdict ([O10](ANCHOR_POLICY_DECISIONS.md#o10--backward-moves-at-ordinary-decisions-are-held-in-reserve)): `{reason, side, need, margin, measures}`, `reason` one of `closer`, `arrives_away` (`need` and `margin` the rule's), `side_behind` ([O12](ANCHOR_POLICY_DECISIONS.md#o12--other-sides-of-a-stepping-move-wait-for-the-forward-side)), `entry_against_guide` (O12 with no side faced). Absent otherwise. |
| `fate` | See below. `proof` holds the screen's or filter's proof, `reserve` the candidate id of a program the check reserved, `fit` a held same-face hop's natural fit (`q`, `g`, `room`, `travel`, `fits`, and `via`, where the room's path meets a ceiling it runs through), and `ceilingFit` a ceiling hit's held hop's fit to its ceiling (the same fields, none when its hit binds at the decision). |

Fates at generation: `invalid` (`proof.reason` `no_program` or `entry_impossible`), `duplicate` (already queued),
`screened` (by the screen), `policy_rejected`, `queued`,
`held_same_face` (a jump back onto its launch face that does not naturally fit, O11),
`held_backward` (a backward variant, O10: held unscreened; when it comes back it is `released`, and the take
screens it, a failure recorded as `screened`), `held_side` (a non-forward side variant) and `run_base`.

### `fate`: a later change, keyed by candidate id

The frontier's events carry the program's `node`:

| Fate | When |
| --- | --- |
| `emitted` | A complete program leaves the frontier for scoring. |
| `policy_rejected_at_take` | The program filter refused it when taken from the queue, or before its expansion (`proof`). |
| `node_solved` | Its decision check ran: `status` as the frontier sees it, `query` the solve's own verdict (an unknown stays distinct from an infeasible), `alternatives` its runner-ups `{candidate, node}`, solved with it and expanded with its sibling group, with no `node_solved` of their own; a fresh solve adds `solvedObjective` (`{axis, sense, customYaw, coast}`: the guide objective, or the scene's in the final frame) and, when feasible, `objective`, the kept witness's value. |
| `sibling_ranked` | Its sibling group was ranked ([O13](ANCHOR_POLICY_DECISIONS.md#o13--only-competitive-siblings-are-expanded)): `guide` the face of its guide, `guideDistance` its distance to it in blocks, `kept` whether it is expanded or held, and for a duplicate `sameEnd`, the node of the expanded sibling it ends like. Written for every solution of a group with two or more. `candidate` is the solved program's own id and `source` the id it was taken under, since a held one is later `released`, and expanded, under its own. Of a frame's sibling arrivals only the held ones get one, with `kept` and `sameEnd` alone. |
| `dropped` | It left the search for good ([O14](ANCHOR_POLICY_DECISIONS.md#o14--a-landing-a-faster-one-beats-is-dropped)): a faster landing beat it, `beatenBy` (`{frame, node}`), or it waited on a dropped one, `waitedOn` (its node). A dropped solution of a ranked group has its `sibling_ranked` before it, with `kept` false. A take-off reserve made after the drop has its `dropped` right after its `runs_reserved`. |
| `expanded` | Its children are being generated. |
| `released` | A held alternative went back into the queue. |
| `side_settled` | A held side variant joined its forwards' sibling group or was queued (`queued`), or was held behind slack forwards (`held`), its `outcome`. |
| `runs_reserved` | A take-off reserve of `decision` was held (a copy of the solved decision, so a new id). |

The node-solve and expansion events use the id the program had when taken, before the node solve kept
its repair's rows. The DFS mirrors every transition that names a candidate (`dispatch`, `scored`,
`candidate_exclusion`, `restore_run`, `queued_alternative` (a leg's alternative queued beside it, `source` the leg), `frame_end_rejected`, `frame_end_confirmed`, `choose`,
`incumbent`) with the transition's fields, plus `frame_root` for each frame's initial programs, `arrival_seen` for an
emitted duplicate, `reserve_retired` (with the bound's proof at a restore, without one
when a validated finish retires it) and `descendant_failed`. A scored arrival's
DFS record id is a score key: those events name the program's candidate id and keep the record id as `record`.
Filter refusals carry the filter's actual proof (time bound, `global_single_jump_latch`, `frame_best_reached`,
`held_hop_limit`, `initial_jump_inputs`, `stage_policy`), where the
saved exclusion only says `search_policy`.

## Quantities for research

What the search already keeps in the report is not repeated in the records; join on the ids. `frames[]` below holds the
closed frames; a run stopped early keeps its open ones in `stack`, `suspended` or `goalQueue` beside it:

| Quantity | Where |
| --- | --- |
| A solved node's decision point, velocity, point tick and source (the kept witness's last tick) | report `result.searchState.dfs.frames[]` by `id` (`frame`), then `generation.continuation.nodes[node].program`: `decisionPoint`, `decisionVelocity`, `decisionPointTick`, `decisionPointSource`, and `deferredSide` (the side face whose hit the witness deferred); `node` from `node_solved` |
| A node solve's objective and kept value | `node_solved` `solvedObjective` and `objective` |
| A candidate's comparison counts | `candidate` `label` |
| A frame's anchor span | report `result.searchState.dfs.frames[]` by `id` (`frame`): `semanticCursor` `{anchorIndex, groupEnd, spanStart}` |
| The guide plan | report `result.anchorSearch.guidePlan` (one per solve; its `id` is the plan's digest) |
| A scored arrival's objective value | report frame `records[]` by `id` (the event's `record`, else `candidate`): `witness.candidate.objective` |

## Physics and policy fates

Only some fates say something about the move itself. A screen whose proof is the relaxed solve
(`disk_control_relaxation_infeasible`), an `invalid` proposal and a node solve's
verdict are physics. Policy rejections, the latch, the reserves, holds never released, time-bound
exclusions, drops and programs never expanded reflect the search's own pruning; the screen runs the time bound, latch
and frame-best reserve before its physics checks, so a `screened` fate is classified by its `proof`.
A restored backward variant's `screened` event has none: read it from the frame's saved `exclusions` by candidate id.

## Record-to-counter map

Per frame, against the saved generation continuation:

| Counter | Records |
| --- | --- |
| `generated` | `candidate` events with `source: expansion`, every fate. |
| `screened` | `candidate` events with fate `screened`, both sources, plus `screened` fate events (restored backward variants). |
| `policyRejections` | `candidate` events `policy_rejected` plus `policy_rejected_at_take` events. |
| `expanded` | `expanded` events. |
| `emitted` | `emitted` events. |
| `exclusions` (length) | The `screened` count plus the `policy_rejected` candidates. |

`generated` does not count faster take-off candidates, while the accepted (`seen`) and excluded programs include them, so
accepted plus excluded can exceed `generated`. A run-tick base never enters the accepted programs, and enters the
excluded ones only when it was checked (its newest run tick switched rectangle) and failed. A restored take-off
reserve makes its bases again, so a checked base's event and exclusion are recorded again by each search that reaches
it.

## Debug events

`pkc_solve --records PATH --debug` (or `tools.profiling.run --debug`) also writes what each repair saw and decided,
for investigations: the saved state keeps only the log of a feasible node's repair and no rejected confirmation's point, so
these are otherwise lost. A debug run's report also keeps each feasible node's `repairState.context`,
`acceptedResult` and `acceptedVariants` (whole routes and plans); a plain run drops them, since nothing solves the node
again. Nothing else changes: the search, the rest of the report and the other records are identical
(`SolveToolTests.DebugEventsOnlyAddRecords`). Diagnostics an investigation needs go here, not into temporary prints.

Each is `{"event": "debug", "kind": K, "frame": F, "node": <decision node id, null for a leg solve>, "candidate":
<the program's candidate id>, "solve": "node" | "leg", ...}`. The search sets the sink (`DebugSink`,
`pkc/debug.hpp`) on a node or leg solve's `EvaluateHooks`; the repair loop (`search/repair`) and its constraint
generators (`constraints/encounters`) emit, building fields only when it is set. Rows use the row encoding (`mode`,
`cmp`, `rhs`, `t1`, `name`); a trajectory is `ticks`, `jumps` and `grounded` (tick lists), `contacts` ([state, face,
axis, direction]), `objective`, `positions` ([x, z] per state) and `y` (the vertical schedule's, per state).

| Kind | Where | Fields |
|---|---|---|
| `solve` | each repair branch's relaxed solve | `branch`, `rows` (the branch's), `inherited` (the route's `avoidance:` rows), `family`/`switches`/`origin` for a generated branch; `status`, `termination`, `outcome`: `accepted`, `hit` (`hit`: the stretch's begin, face, tick and position; `repeat` when the path already had it), `rejected` (`reason`) or `none` (`proven`, `oracleRejected`); `sceneCheck`; the trajectory, `slack` (the switches whose hit-face rows it left slack) and `alarmTicks` |
| `confirmation` | each post-alarm confirmation of the walk | the branch fields, `relaxedObjective`, `alarmTicks`, `status`, `termination`, `outcome`: `confirmed`, `hit`, `rejected` or `no_point`; the audit's fields and the confirmed solve's trajectory |
| `climb` | each step of a family's switch climb that visits timings, and when it becomes done | `family`, `source` (hit point), `forward`, `members` (`switches`, `status`, `objective`, `slack`), `best`, `visit`, `skipped` back steps (`switch`, `reason`: `forward` or `slack`), `done` |
| `reopen` | each corner a later hit asked for again | `hitPoint` (the corner's), `family`, `switches`, `switch` (the index asked for), `added` (the rows each asking branch adds), `reserves` (the held earlier ticks solved, in order: `switches`, its own `rank`, `competes`, with the added rows `path` and `tight`), `opened` (`switches`) |
| `walk` | each confirmation walk | `order` (the branch fields, `objective`, `alarmed`, `confirmed`: objective, null for no point, absent while unconfirmed), `examined`, `stop` (`limit`, `not_competitive`, `no_budget`, `end`), `incumbent` |
| `decision` | each decision point with a hit point to expand or drop | `top` (the top clean points' `rank`), `candidates` and `dropped` (`hitPoint`, `origin`, `hit`, `rank`), `next` |
| `encounter` | each encounter's options, when built | `faces`, `hitTick`, `hitPosition`, `stretch`, `window`, `start`, `forward`, a side face's `run` (stay back's first and last move, each `3 * tick + phase`; absent without one), `stayBackStop` (`phase`, `reason`: `past` or `no_own_side`), a re-hit's `rehit` (`onto`: the kept corner's turned-onto face, `held`: its last state on that side), a turned-onto face's `turnedOnto` (`corner`: the kept corner's face, `held`: its last state on this face's side), `options` in pop order (`kind`: `stay_back`, `corner`, `beside`, `extend` (a re-hit's one option), `none`; a corner's opening of the face, `direction` -1 past its low end, 1 past its high end or 0 through the gap numbered `ordinal`; `tick`, `start`, `cost`, `rows`), `cornersRuledOut` by reachability (`tick`, `direction`, `ordinal`, `rows`) |
| `option` | each encounter option popped | `faces`, `rows`, `fate` (`offered`, `duplicate`, `ruled_out`) |

`python -B -m tools.profiling.debug RECORDS.jsonl [--frame N] [--node PREFIX] [--candidate PREFIX] [--kind K ...]
[--face NAME] [--tick N] [--states LO:HI]` prints them for reading: the program as runs and jumps, rows to 4
decimals with each row's slack, clips by face, tick and phase, and x, z, y per state around a hit.

## Checker

`python -B -m tools.profiling.records RECORDS.jsonl REPORT.json.gz` checks every frame of a run: the counter map, that
every fate event's candidate was introduced by an event (a checked candidate, a reserve, a frame root, a node solve's
alternative, a ranked sibling, a held take-off search or a leg's queued alternative), and that each frame on the best route chose an
emitted arrival whose decision nodes were all queued, every node above it expanded, from an expanded frame root.
