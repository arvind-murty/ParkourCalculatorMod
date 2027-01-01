# Performance: measurements, hotspots and invariants

Where solver time goes, which cost levers are in place, and the contracts any speedup must preserve. Measurements
are timed observations of recorded controls, not optimality certificates.

## Measuring

**Record and compare instructions, never CPU or wall time.** The machine is shared, and seconds follow its load: the same
solver on the same course took 49 to 62 CPU seconds in one afternoon, with instructions within 0.6%. Run the old and the new
`pkc_solve` on the same input under `/usr/bin/time -l` and compare "instructions retired"; one run each is enough. The count is
of one process: IPOPT runs in its own, so also compare the numbers of solves. For the case files the old numbers are in the
[ledger](#instructions-per-solve).

Run a cold solve from `standalone/` into a fresh output directory:

```sh
python -B -m tools.profiling.run \
  --input cases/real11/physical-anchors.json --output runs/<new-name> --seconds 300
```

The run records source revision, fixture, the `pkc_solve` binary's hash, wall and CPU time and peak memory, and
writes the per-route report described in [solve reports](RESULTS_AND_DEBUGGING.md#solve-reports). The report's work
counters (solver calls, expanded prefixes, gate metrics) are the solver's own. For time inside the solver, profile
`pkc_solve` with a sampling profiler (Instruments, `sample`); `--save-progress` adds the durable saves to what is
timed. Compare changes on fixed work (`--max-solver-calls`, or a `work_only` case) with matching transitions, not on
deadline-bound runs.

## Instructions per solve

The ledger: every case file solved by the backward search, `pkc_solve` as it is on an Apple M1 Pro. After a change to the solver,
build it and compare:

```sh
python -m tools.profiling.instructions            # each case without anchors, against the ledger
python -m tools.profiling.instructions --anchors  # the cases that have some, with them: when the change touches anchors
```

Each takes about 6 minutes. While working, name a few: `cases/linkcraft2/*-to-*.json cases/real11/*-anchors.json` take a minute
without anchors, most of it the whole map. The solver is deterministic: ticks, solves and the route repeat exactly, so any
difference there is the change's doing. The system's count of its instructions doesn't quite repeat: by 0.2% mostly, by up to 1%
on a busy machine. Say in the pull request why a number changed by more. When it stays, add `--record` and commit the new rows
with it. `Solver` is the commit it was built from, with a `+` when its sources had changed since.

| Case | Anchors | Ticks | Solves | Billion instructions | Solver |
| --- | --- | --- | --- | --- | --- |
| `linkcraft2/209-to-280.json` | none | 71 | 256 | 1.706 | 41994e847 |
| `linkcraft2/209-to-280.json` | its own | 71 | 268 | 2.424 | 41994e847 |
| `linkcraft2/449-to-534.json` | none | 82 | 6,971 | 12.372 | 41994e847 |
| `linkcraft2/449-to-534.json` | its own | 82 | 6,972 | 12.938 | 41994e847 |
| `linkcraft2/706-to-792.json` | none | 86 | 4,306 | 4.984 | 41994e847 |
| `linkcraft2/706-to-792.json` | its own | 86 | 1,439 | 2.575 | 41994e847 |
| `linkcraft2/joined/449+706+449.json` | none | 218 | 215,078 | 344.028 | 41994e847 |
| `linkcraft2/joined/449+706+449.json` | its own | 218 | 234,899 | 485.542 | 41994e847 |
| `linkcraft2/joined/449+706.json` | none | 154 | 85,424 | 109.327 | 41994e847 |
| `linkcraft2/joined/449+706.json` | its own | 154 | 71,320 | 120.645 | 41994e847 |
| `linkcraft2/joined/706+449+209.json` | none | 238 | 169,475 | 351.519 | 41994e847 |
| `linkcraft2/joined/706+449+209.json` | its own | 238 | 140,998 | 424.085 | 41994e847 |
| `linkcraft2/joined/706+449.json` | none | 159 | 52,531 | 72.822 | 41994e847 |
| `linkcraft2/joined/706+449.json` | its own | 159 | 50,663 | 89.320 | 41994e847 |
| `linkcraft2/joined/b22+706+449.json` | none | 245 | 312,792 | 726.418 | 41994e847 |
| `linkcraft2/joined/b22+706+449.json` | its own | 245 | 305,815 | 1300.283 | 41994e847 |
| `linkcraft2/joined/ladder+706.json` | none | 214 | 116,328 | 226.688 | 41994e847 |
| `linkcraft2/joined/ladder+706.json` | its own | 214 | 83,139 | 484.552 | 41994e847 |
| `linkcraft2/map-to-b22.json` | none | 97 | 92,550 | 598.697 | 41994e847 |
| `linkcraft2/to-first-ladder.json` | none | 128 | 35,840 | 75.635 | 41994e847 |
| `real11/extended-anchors.json` | none | 97 | 13,638 | 22.618 | 41994e847 |
| `real11/extended-anchors.json` | its own | 97 | 14,122 | 40.021 | 41994e847 |
| `real11/physical-anchors.json` | none | 63 | 38 | 0.212 | 41994e847 |
| `real11/physical-anchors.json` | its own | 63 | 38 | 0.214 | 41994e847 |

## Current measurements

The forward search on an Apple M1 Pro, one save at the end included:

| Run | Result |
| --- | --- |
| `cases/real11/physical-anchors.json` | T64, objective -1093.2383028783547, 24 solver calls, 8 of them frame-end solves; 0.5 s, 0.25 s of it CPU |
| `cases/real11/extended-anchors.json`, `--max-solver-calls 300` | 2.3 s CPU, peak memory footprint 0.25 GB |
| `cases/real11/extended-anchors.json`, `--max-solver-calls 3261` | No finish; 35 s CPU; peak memory footprint 2.6 GB |

Where the time goes in the 300-call run (shares overlap):

| Part | Share |
| --- | --- |
| Everything but the save | 69% |
| - screening candidate programs (`NodeSearch::screen`), all callers | 28% |
| - faster take-offs (`faster_takeoffs`), their screens included | 26% |
| - the tick solver, all callers | 22% |
| The one save at the end (`SearchSaver::finish`) | 31% |
| Writing JSON text, for saves and identities (`dumps`) | 7% |
| SHA-256 | 3% |

The save is 24% of the 3,261-call run. `--save-progress` costs far more, because every full save converts the whole
search state again: 100 solver calls take 5.3 s of CPU with it and 0.4 s without.

A short run hides costs that grow with the queue, so profile a long one too. In the search of the 3,261-call run
(shares overlap):

| Part | Share |
| --- | --- |
| Screening candidate programs (`NodeSearch::screen`), all callers | 44% |
| The tick solver, all callers | 33% |
| Faster take-offs (`faster_takeoffs`), their screens included | 27% |
| Decision checks (`evaluate_node`) | 19% |
| Program keys (`program_keys`, `program_physics_key`) | 8% |
| Problem hashes (`fingerprint`) | 2% |
| Keys still built as JSON (`digest`) | 2% |
| Queueing programs and choosing the next ones (`Frontier::enqueue`, `Frontier::take_group`) | under 1% |
| Bringing held-back moves back (`Reserves::restore`) | under 0.1% |

A take-off search generates only the moves at the total it is trying, and each run count's generation context is built
once per search. All expansions together build 71,441 programs and check 56,930. The queue reaches few of them: 8% of the
checked programs rank at or before the last one it takes in this run. Ceiling moves are 34,475 of the programs, since
every landing of every ceiling hit is a move of its own.

What each check on the way to a queued program costs and rules out, in the same run (timers around each check; a check
is asked only about what the ones above it let through):

| Check | Asked | Ruled out | Mean time |
| --- | --- | --- | --- |
| A move's rows in reach (`rows_reachable`), its flight envelopes included | 360,030 | 13% | 7.5 µs |
| A move's rows together (`rows_together`) | 119,890 | 26% | 4.5 µs |
| A corner's crossing in reach (`corner_crossing_reachable`) | 41,676 | 0 | 1.3 µs |
| Time bound, latch, frame best and slower-run bounds | 56,930 | 0 | 0.2 µs |
| Vertical schedule (`prepared`, which the relaxed solve reads) | 56,930 | 0 | 37 µs |
| Relaxed solve (`relaxation`) | 56,930 | 41% | 157 µs |
| Anchor order and first-jump cap (`refusal`) | 33,432 | 9% | 10 µs |
| Already generated (`program_keys`) | 35,246 | 0 | 12 µs |
| A hop's natural fit (`measure_jump`) | 1,540 | 82% held | 30 µs |

The run finds no route, so the bounds that need a finish never rule anything out there.

## Memory of the backward search

It keeps nearly all it works out to the end, so what it keeps for each move, or each tick of one, decides its size on a large map.
Keep one list for all that have the same, as `WallHits::hits_of` does: a copy of the walls for each move and tick took 30 GB on the
whole map, where this table is from (`linkcraft2/map-to-b22.json` without anchors, 251,368 moves, peak memory footprint 2.7 GB):

| Kept | Memory in use |
| --- | --- |
| Moves with planned wall hits and weaker presses, each with a whole record of its own (`MovementChoice`) | 1.60 GB |
| The records of the other moves | 0.52 GB |
| Limits, pushes and names of all moves | 0.21 GB |
| Walls by the heights of a tick | 0.15 GB |
| Answers about wall hits | 0.15 GB |
| Everything else | 0.20 GB |

## Cost levers in place

- In-process movement compiler: coefficient, scene and footprint checks run without a JVM
  ([evidence](../research/jvm-free-bridge/README.md)).
- Program screens, relaxed node and repair solves and the post-alarm pipeline run on the
  [tick solver](reference/NUMERICAL_SOLVER.md#tick-solver), whose passes over the ticks replace a general matrix
  factorization.
- SHA-256 uses the CPU's own instructions on arm64 and portable code elsewhere, with the same digests (`sha256.cpp`).
- IPOPT row reduction ([constraint reduction](reference/NUMERICAL_SOLVER.md#numerical-row-reduction-and-bound-extraction)).
- Content-addressed manifest plus SQLite checkpoints ([checkpoint storage](CHECKPOINT_STORAGE.md)); progress is saved
  during a run only with `--save-progress`. The final save writes the search state a piece at a time, so its cost in
  memory does not grow with the search. Without `--save-progress` it leaves out the programs still to be tried
  ([what a report keeps](CHECKPOINT_STORAGE.md#what-is-stored)); the 3,261-call run's store is 87 MB.
- Shared interaction screens before any solve: interval and disk-relaxation reachability
  ([obstacle relevance](design/OBSTACLE_RELEVANCE.md)), and accumulated passage rows screened before each extension
  ([avoidance passages](design/AVOIDANCE_PASSAGES.md)). A program's creation screen builds no reach
  envelopes, since its relaxed solve rejects all they would; its node solve builds them. The scene's face table (`Scene::geometry`, built once with
  each top's reachable faces and step neighbours) removes faces out of one flight's reach, and tops out of one step's,
  before generation.
- Children extend their parent: an append without ladder involvement traces only its new ticks and copies the
  rest of the parent's history, and program identity is a per-state chain a child resumes from its parent
  ([parent-linked programs](../research/parent-linked-programs/README.md)).
- Saved state holds what something reads: a solved node keeps its repair's log and not its routes and plans (a
  `--debug` run keeps both), a result holds its route's profile once, and a program keeps two values of its last tick
  instead of its trace and no movement units.
- Waiting programs sit in a map sorted by priority key (`ProgramQueue` in `search/frontier`). A program is keyed once,
  when it is queued, so taking the next one does not grow with the queue. Equal keys keep the order they were added,
  so no program identity is hashed: every tied program is expanded eventually.
- Held-back moves are looked at only when a decision node they wait on dies, which counts of live work per node tell
  (`search/reserves`). The check runs before every program taken from the queue, so its cost must not grow with the
  queue.
- The keys of every program generated so far (`Frontier::seen_`) grow with the search, so generation reads that set by
  reference and keeps a batch's own keys beside it (`expand_type`). A generated child's key is computed once, by its
  check, and passed to whatever links, queues or records it.
- Program keys, problem hashes and the coefficient cache's keys hash the typed fields' bytes (`KeyBytes`), with no JSON
  in between.
- A digest is built only where something reads it: a program check's interaction proof has no id (a transfer bound,
  which cites its proofs, asks `interaction_proof_id`), and visits on one tick are ordered by face name.
- Bounded caches: interaction gate 512 entries (`kGateCacheSize`), variant preparation 256 and analysis 128
  (`constraints/variants`).

## Owners to inspect

| File | What to look at without changing behavior |
| --- | --- |
| `canonical`, `search/identity` | `digest` (owned by `canonical`; a replacement must keep its exact bytes, since search order breaks ties on it), `solve_identity`: repeated canonical serialization. |
| `program`, `gate` | `program_key` (the shared, variant and repair chains plus the walked program fields), hashed again by the search's later steps; `compile_program`: repeated work on immutable content. Both keys resume the parent's per-state chains. |
| `reachability/service`, `search/application_internal.hpp` | `Gate::prepare` key construction (scene and program physics key), which costs even on a cache hit. |
| `search/engine` | `evaluate_prepared`: coefficients, replay, solve identity, variants, validation. |
| `constraints/variants` | Repeated canonical row sets and cursor records. |
| `search/repair` | `snapshot`, `publish`, `save_branch`: repeated copying of unchanged results. |
| `search/dfs` | `retain_prefix` copies; sharing must not let siblings mutate each other. |
| `io/search_checkpoint`, `io/checkpoint_store` | Full saves re-encode and hash the whole state, including unchanged frames; repair patches; content addressing. |

## Cache and identity invariants

1. Canonical identity outputs stay identical for unchanged semantics: no rounding,
   coordinate normalization, dropped ownership fields or constant-ID shortcuts. A
   pure cache or copy optimization needs no physical or search policy bump.
2. Physical keys exclude descriptive metadata and key only solver caches and the solve identity; the program key
   (`program_key`) is the whole program in three parts with the rows' owners and corner turns,
   never the repair state or warm yaw. Keep the contracts distinct.
3. Solve identity covers initial state, the scene's geometry, input policy, program,
   objective and coefficients, plus the caller's solve intent, node query and
   assembly context. Different `stopOnFeasible` or oracle behavior never share an
   exact repair result.
4. Reachability proofs are scoped to role, windows, phases, rows and contact
   context. A conditioned row set cannot poison the
   unconditioned analysis.
5. Never cache a mutable object by identity across mutations or saves, unless it is behind
   a freeze boundary: a built program's content (profile, last tick, ladder events and their
   elements) never changes, so a child can copy or share it. A value cached on a program and
   derived from its content (`children_chain`) is cleared wherever a copy changes that content
   (`retain_prefix`). A timeout during construction commits no partial result and consumes no
   raw ordinal.
6. Caller mutations must not alter cached canonical values. Performance caches are
   disposable: rebuild them on external resume and never serialize them per node.
7. Ordering and exclusion verdicts are not physical facts; the incumbent, the latches and the
   expanded landings change independently of the model.

## Snapshot, resume and ownership invariants

- A published snapshot keeps its value at publication; returning the live repair
  state or a shallow copy is not sufficient.
- Live aliases of the active program and its node entry receive the same repair
  publication; external decode yields independent mutable copies.
- Queue order, cursors, in-flight work, pending work, accepted
  variants, logs and numerical accounting are retained. Never improve timing by
  deleting evidence or work.
- Completed exact requests never rerun after resume; interrupted work stays
  recoverable; a deadline or cancellation resets the in-progress work.
- A solve cut off by cancellation resumes before any other work in its frame
  (`refine` in `search/dfs_search`), so a cancelled and continued search sends the same
  requests as an uninterrupted one even when sibling branches are runnable.
- Durable repair updates patch the frozen dispatch root, every active alias and
  cumulative calls. Store contents commit before root publication; manifest and
  SQLite companions stay paired.
- Stable ordinals and ownership survive serialization.

## Related reading

- [Branch scheduling](../research/design-plans/BRANCH_SCHEDULING_INVESTIGATION.md): where earlier T64
  discovery is lost to DFS order, and the overhead and risk list for a scheduler.
- [Anchor execution reference](ANCHOR_SEARCH_EXECUTION_REFERENCE.md): which work
  reaches which solver and where pruning happens.
- [Pruning research](../research/literature/PRUNING_RESEARCH.md): root causes of earlier
  starvation and the anatomy of numerical requests.
- [Stratfinder investigation](../research/literature/STRATFINDER_INVESTIGATION.md): coefficient
  caching and filters that pruned nothing.
