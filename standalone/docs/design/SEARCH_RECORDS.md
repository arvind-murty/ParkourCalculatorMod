# Search records

## Contract

- Records are opt-in (`--records`) and never change the search: a work-only run's report is identical with them on
  and off, apart from wall-time fields.
- Every proposal the search checks gets one `candidate` event; later changes are `fate` events keyed by the candidate
  id (`candidate_key`); a candidate's final fate is its last event.
- Record values are the search's own, taken where it computed them; nothing is screened or solved for a record.
  Research reads quantities from records and reports instead of recomputing them.
- Only some fates are physics verdicts; the rest are the search's pruning ([physics and policy
  fates](#physics-and-policy-fates)).
- `tools.profiling.records` checks a run's records against its report ([checker](#checker)).

## Overview

An opt-in stream of what the anchor search did with every candidate it checked: `pkc_solve --records PATH` (or
`tools.profiling.run --records`, which writes `records.jsonl` in the run directory). It exists so the learned search
can label each generated move by its real fate; the saved state keeps programs only for kept nodes and arrivals.
Writing the records never changes the search: with them on and off a work-only run's report is identical apart from
wall-time fields. The writer is `io/search_records`; the events are built where the search already computed their
values (`search/node`, `search/frontier`, `search/dfs_search`), and nothing is screened or solved for them.

`search/events.hpp` owns the typed candidate/fate payloads and the shared lifecycle enum. Expansion and minimum-run
rules are distinct variant alternatives; their source labels are derived by the writer. Frontier hooks carry these
records, and `SearchRecords::write` encodes them. Saved DFS transitions share their semantic fields with fate events,
so mirroring a transition does not serialize and strip a temporary JSON object. Optional fields preserve omission;
nullable fields preserve explicit nulls, including candidate ids for proposals that built no program.

## Format

One canonical JSON object per line (`canonical_json`), streamed as the search runs, no timestamps. The first line is
`{"event": "header", "version": 1, "implementation": "native", "case": <digest of the case>, "workOnly": ...}`; a
`--resume` run appends `{"event": "resume"}` and continues (work an interruption undid may repeat, so compare
uninterrupted runs). Every other event has `event`, `frame` and `candidate`, the candidate id: the search key
without `repairState` (`candidate_key`, a digest), the id the search's reserves and time-bound exclusions use. A candidate's
final fate is its last event.

### `candidate`: one per checked proposal, in check order

| Field | Meaning |
| --- | --- |
| `candidate`, `physicsId` | The checked program's candidate id and physics-key digest (the screen exclusions' id); null for a proposal that built no program. |
| `parentNode`, `parentTicks` | The decision node and duration of the program the move is composed onto: the expanded program, or for a minimum-run move its run-tick base. `frameStart` at a frame's root. |
| `node` | The child's decision node once linked, else null. |
| `source`, `rule` | `expansion` with `{type, ordinal}`, or `minimum_runs` with `{role, level[, entry]}`: `role` `base` (a run-tick base), `move` (an entry's move, `entry` its key) or `scan` (a scanned landing); `level` counts the run-tick bases below it. |
| `movement` | `{type, cases, ticks, runTicks, jump, support, target, side}` of the appended choice. |
| `moveKey` | `move_key(parent, program)` (`program.hpp`): the text the learned search's dataset matches moves by. `fullMoveKey` is the whole choice's key when the checked program is its projection onto a goal landing. |
| `label` | The checked program's queue-priority counts (`comparison_label` from the frame's span start, as `DfsSearch::priority`): `{T, start, J, R, A, tickCost, mode}`, `T` the program's ticks and `J`/`R`/`A` its jump, run and air ticks from `start`. Absent without a program. |
| `fate` | See below. `proof` holds the screen's or filter's proof, `reserve` the candidate id of a program the check reserved (the projected arrival may differ from the candidate), `unusedExtensionProof` the full choice's screen proof when only its projection passed, `fit` a held same-face hop's fit. |

Fates at generation: `invalid` (`proof.reason` `no_program` or `entry_impossible`), `duplicate` (already queued),
`screened`, `policy_rejected`, `queued`, `held_same_face` (a jump back onto its launch face that does not fit, O11),
`held_side` (a non-forward side variant) and `run_base`.

### `fate`: a later change, keyed by candidate id

The frontier's events carry the program's `node`:

| Fate | When |
| --- | --- |
| `emitted` | A complete program leaves the frontier for scoring. |
| `policy_rejected_at_take` | The program filter refused it when taken from the queue (`proof`). |
| `limit_drop` | Taken at the input or interaction limit (`limit`). |
| `node_solved` | Its decision check ran: `status` as the frontier sees it, `query` the solve's own verdict (an unknown stays distinct from an infeasible), `alternatives` the other branch programs `{candidate, node}`, the siblings queued at once first, then the held ones; a fresh solve adds `solvedObjective` (`{axis, sense, customYaw, coast}`: the guide objective, or the scene's in the final frame) and, when feasible, `objective`, the kept witness's value. |
| `expanded` | Its children are being generated. |
| `released` | A held alternative went back into the queue. |
| `side_settled` | A held side variant was queued or held behind slack forwards (`outcome`). |
| `runs_reserved` | A minimum-run reserve of `decision` was held (a copy of the solved decision, so a new id). |

The node-solve and expansion events use the id the program had when taken, before the node solve kept
its repair's rows. The DFS mirrors every transition that names a candidate (`dispatch`, `scored`,
`candidate_exclusion`, `restore_run`, `restore_alternative`, `frame_end_rejected`, `frame_end_confirmed`, `choose`,
`incumbent`) with the transition's fields, plus `frame_root` for each frame's initial programs, `arrival_seen` for an
emitted duplicate, `preparation_deferral` at refinement, `reserve_retired` (with the bound's proof at a restore, without one
when a validated finish retires it) and `descendant_failed`. A scored arrival's
DFS record id is a score key: those events name the program's candidate id and keep the record id as `record`.
Filter refusals carry the filter's actual proof (time bound, `global_single_jump_latch`, `frame_best_reached`,
`higher_ticks_without_structural_advantage`, `accepted_program`, `initial_jump_inputs`, `stage_policy`), where the
saved exclusion only says `search_policy`.

## Quantities for research

What the search already keeps in the report is not repeated in the records; join on the ids:

| Quantity | Where |
| --- | --- |
| A solved node's decision point, velocity, point tick and source (the kept witness's last tick) | report `result.searchState.dfs.frames[]` by `id` (`frame`), then `generation.continuation.nodes[node].program`: `decisionPoint`, `decisionVelocity`, `decisionPointTick`, `decisionPointSource`; `node` from `node_solved` |
| A node solve's objective and kept value | `node_solved` `solvedObjective` and `objective` |
| A candidate's comparison counts | `candidate` `label` |
| A frame's anchor span | report `result.searchState.dfs.frames[]` by `id` (`frame`): `semanticCursor` `{anchorIndex, groupEnd, spanStart}` |
| The guide plan | report `result.anchorSearch.guidePlan` (one per solve; its `id` is the plan's digest) |
| A scored arrival's objective value | report frame `records[]` by `id` (the event's `record`, else `candidate`): `witness.candidate.objective` |

## Physics and policy fates

Only some fates say something about the move itself. A screen whose proof is reachability or a relaxed solve
(`required_interaction_unreachable`, `disk_control_relaxation_infeasible`), an `invalid` proposal and a node solve's
verdict are physics. Policy rejections, the latch, the reserves, holds never released, limit drops, time-bound
exclusions and programs never expanded reflect the search's own pruning; the screen runs the time bound, latch,
frame-best reserve and priority guard before its physics checks, so a `screened` fate is classified by its `proof`.

## Record-to-counter map

Per frame, against the saved generation continuation:

| Counter | Records |
| --- | --- |
| `generated` | `candidate` events with `source: expansion`, every fate. |
| `screened` | `candidate` events with fate `screened`, both sources. |
| `policyRejections` | `candidate` events `policy_rejected` plus `policy_rejected_at_take` events. |
| `expanded` | `expanded` events. |
| `emitted` | `emitted` events. |
| `exclusions` (length) | `screened` plus `policy_rejected` candidates plus those with `unusedExtensionProof`. |

`generated` does not count minimum-run candidates, while the accepted (`seen`) and excluded programs include them, so
accepted plus excluded can exceed `generated`; run-tick bases enter neither.

## Checker

`python -B -m tools.profiling.records RECORDS.jsonl REPORT.json.gz` checks every frame of a run: the counter map, that
every fate event's candidate was introduced by an event (a checked candidate, a reserve, a frame root, a node solve's
alternative, a held minimum-run search or a restored fallback), and that each frame on the best route chose an
emitted arrival whose decision nodes were all queued, every node above it expanded, from an expanded frame root.
