# Performance: measurements, hotspots and invariants

Where solver time goes, which cost levers are in place, and the contracts any speedup must preserve. Measurements
are timed observations of recorded controls, not optimality certificates.

## Measuring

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

## Current measurements

The C++ solver, measured when PR #12's behavior was ported to it
([evidence](../research/native-core/README.md#mains-pr-12-in-the-native-core-2026-11-23)):

| Control | Result |
| --- | --- |
| `cases/real11/physical-anchors.json` | T64, objective -1093.2383028783543, 47 requests, 8 frame-end solves, 8/8 replays, 1.48 s |
| Short control | 1.55 s and 1.53 s search time; 2.48 s and 2.54 s with durable checkpoints |
| Fixed work | 12.23 s and 12.42 s search time; 16.55 s and 16.15 s with durable checkpoints |
| Real11 extended, stopped after 2,048 expansions | 3,261 solver calls, no finish, 21 s with the save at the end, of which the search is 16 s; peak memory footprint 1.1 GB, nearly all of it the search's own |

Where the CPU time goes in the first 300 solver calls of `cases/real11/extended-anchors.json` on an Apple M1 Pro (2.2 s;
shares overlap):

| Part | Share |
| --- | --- |
| Everything but the save | 81% |
| - screening candidate programs (`NodeSearch::screen`) | 31% |
| - the tick solver, all callers | 27% |
| The one save at the end (`SearchSaver::finish`) | 19% |
| Writing JSON text, for saves and identities (`dumps`) | 6% |
| SHA-256 | 5% |

The save is 24% of the 2,048-expansion run above. With `--save-progress` the same 300 calls take 182 s of CPU: every full save converts the whole search state again.

A short run hides costs that grow with the queue, so profile a long one too. In the search of the 2,048-expansion run
above (shares overlap):

| Part | Share |
| --- | --- |
| Screening candidate programs (`NodeSearch::screen`) | 35% |
| Decision checks (`evaluate_node`) | 36% |
| The tick solver, all callers | 41% |
| Problem hashes (`fingerprint`) | 3% |
| Keys still built as JSON (`digest`) | 2% |
| Program keys (`program_key`, `program_physics_key`) | 5% |
| Queueing programs and choosing the next one (`Frontier::enqueue`, `Frontier::take`) | under 1% |
| Bringing held-back moves back (`Reserves::restore`) | under 0.1% |

What each check on the way to a queued program costs and rules out, in the same run (timers around each check; a check
is asked only about what the ones above it let through):

| Check | Asked | Ruled out | Mean time |
| --- | --- | --- | --- |
| Face table, tops (`candidate_faces`) | 361,584 faces | 68% | 0.05 µs |
| Face table, ceilings (`candidate_option`) | 139,536 faces | 87% | 0.1 µs |
| A move's rows in reach (`rows_reachable`), its flight envelopes included | 238,459 | 42% | 5.1 µs |
| A move's rows together (`rows_together`) | 53,334 | 27% | 3.7 µs |
| A walk-off's side in reach (`walk_off`) | 4,602 | 17% | 3.4 µs |
| A corner's crossing in reach (`corner_crossing_reachable`) | 15,441 | 0 | 1.3 µs |
| Time bound, latch, frame best and slower-run bounds | 29,142 | 0 | 0.3 µs |
| Dead prefix (`prefix_viability`) | 29,142 | 0 | 2.3 µs |
| Vertical schedule (`prepared`, which the relaxed solve reads) | 29,142 | 0 | 42 µs |
| Relaxed solve (`relaxation`) | 29,050 | 29% | 147 µs |
| Anchor order and first-jump cap (`refusal`) | 20,798 | 4% | 9 µs |
| Already generated (`program_key`) | 22,566 | 0 | 9 µs |

The run finds no route, so the bounds that need a finish never rule anything out there.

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
  ([what a report keeps](CHECKPOINT_STORAGE.md#what-is-stored)): on the 2,048-expansion run, 4 s less and a 67 MB
  store instead of 152 MB.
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
7. Ordering and deferral verdicts are not physical facts; incumbent, latch and peer
   revisions change independently of the model.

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
