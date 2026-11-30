# Route event evaluation (deprecated)

A version 1 block route could carry three kinds of selected events that the route level itself evaluated: wall hits
(`hitEvents`), ladder events (`ladderEvents`) and authored passages (`passages`). No production solve reached that
evaluation: the anchor search refuses requests with `maxWallHits`, prepares scenes with `maxWallHits=0` and refuses
ladder scenes (`src/parkour_solver/search/engine.py:273-277`, `native/cpp/src/search/application.cpp:1200-1206`).
It was deleted from both languages on 2026-11-28. Ladders and intentional wall hits
will be designed fresh for the C++ search ([M2, M6](../DEFERRED_WORK.md#explicit-deferrals-and-preserved-solver-follow-ups));
this note records the old design as inspiration, not as a port target.

`prepare_route` and `schedule` (for a saved route that skipped preparation) refuse non-empty `passages`, `hitEvents`
and `ladderEvents`, and `compile_program` and the gate's preparation refuse ladder programs, all with "... is not
supported (deprecated; see docs/design/ROUTE_EVENT_EVALUATION.md)" (`NotImplementedError` in Python; `Unsupported` in
C++, which the binding raises as `NativeUnsupported`). The repair's passage Y check and passage branch key keep the
same refusal for saved branch state (`native/cpp/src/search/repair.cpp`). Guards that sat behind these entry points
(`find_route`'s, both DFS checks of a prepared route, the binding's wall-hit repair argument) could no longer fire and
were removed. The deleted `outside` helper also took the `outside` assertions of the kept expanded-box test
(`ObstacleGeometryTests.BodyClearanceUsesTheHeadAndTheActualBottom` in `native/cpp/tests/scene/normalize_test.cpp`).

## What it was

Every line below cites the last tree that held the code, `32656160` (paths under `standalone/`).

- **Wall hits.** A hit named a leg, an input offset, an axis, a sign, the expanded plane, the solid's box and optional
  avoid offsets. `compile_hits` turned it into keep-outside rows on the avoided states, a contact at the hit state,
  two finite tangent rows and a reverse row two states later (`src/parkour_solver/constraints/hit_events.py:64-95`;
  validation `:9-38`). The repair generated hits with `wall_hit_options`: side planes of every solid the Y profile
  overlaps, ranked by the source and target gaps a stored speed bound can close, capped at 24
  (`hit_events.py:108-140`, `src/parkour_solver/search/repair.py:116-117`), offered at the parent's score plus 10
  (`repair.py:607-615`). `hit_seed` steered the yaw toward a point just past the plane (`hit_events.py:148-178`).
- **Ladder events.** An event carried a ladder schedule, its column, wall and entry and exit faces.
  `compile_ladder_events` emitted the schedule's rows, the ladder and Sneak masks of the numerical model and the climb
  contacts, plus run-inside rows for an entry at state 0 (`src/parkour_solver/movement/ladder/events.py:57-88`;
  ladder checks of `validate_ladder_events` `:6-25`). `find_route` seeded such routes with `ladder_waypoints` and
  `waypoint_seed` and fell back to facing the wall (`src/parkour_solver/search/ordered_route.py:172-204`,
  `src/parkour_solver/numerics/builders.py:7-73`).
- **Passages.** An authored passage was a chain of blockage faces with integer gates between them.
  `compile_passages` emitted keep-outside rows per face interval and `passage_timing` failures when the gates did not
  fit the leg (`src/parkour_solver/constraints/avoidance.py:137-157`, `src/parkour_solver/scene/route.py:287-289`,
  `:348`), `find_route` blocked those allocations (`ordered_route.py:150-151`), `passage_seed` seeded them
  (`src/parkour_solver/search/ranking.py:28-71`) and the repair rejected a solve whose Y missed a vertical face
  (`avoidance.py:160-168`, `repair.py:342-343`).
- **Dispatch.** Under the native core, the DFS handed a prepared route with hits or ladder events to Python's
  `evaluate_program` through two hooks (`native/cpp/src/search/dfs.cpp:179-195`,
  `native/cpp/src/search/dfs_search.cpp:761-766`, `src/parkour_solver/search/dfs.py:1089-1117`); the native solve
  entry stubbed both with `Unsupported` (`native/cpp/src/search/application.cpp:746-752`).

## Where it lived

| Commit | Date | What |
| --- | --- | --- |
| `1fa14721` | 2026-10-26 | Height-pruned cross and wide neo passages |
| `375eefaf` | 2026-10-27 | One-tick side-wall reversals (wall hits) |
| `d6ee0a44`, `1563177f`, `46f0f529` | 2026-10-27 | Ladder schedules across support routes, their generation and ranking |
| `6fd1131b`, `a8b659c7` | 2026-10-29 | Movement units, airborne ladder exits, ladder episodes |
| `27144db0` | 2026-10-30 | Arbitrary mixed movement programs |
| `5e36f490` | 2026-10-31 | The anchor search excludes wall hits and ladder scenes |
| `e266785c` | 2026-11-16 | Geometry-driven passages replace production passages |
| `2bd61951` | 2026-11-21 | The ladder block search is removed |
| `28e9460b`, `a5cbd4f0` | 2026-11-22 | Native ladder routes and ladder appends |
| `4df8943c` | 2026-11-23 | Native solve entry, stubbing the two Python hooks |
| `a0e9a83c`, `c8f7f632` | 2026-11-24 | Native ladder schedules, contacts, choices, episodes and transfers |

The deletion commits on branch `tests/cpp-N1`: `2ecafc69` drops the DFS hooks (last tree with them: `648db0d7`),
`ca384e29` and `ba432a41` delete the native compilation (last tree: `2ecafc69`), `d4e2d5d0` the Python evaluation
(last tree: `ba432a41`). Deleted tests: C++ `HitEventTests.RelativeHitAndAllAvoidanceRowsFollowInsertedRuns`,
`ClimbableContractTests.LadderEventsRetimeKeysHitsMembershipAndYTogether` and seven `DISABLED_` ladder route solves
(`LadderRegionTests.AirborneTransferPreservesYAndHasOnlyOneLaunch`,
`LadderCompositionIntegrationTests.DirectAirborneTransferSolvesWithoutAFictitiousLanding`,
`LongLadderChainTests.FreshSolvesStartInsideFirstLadderWithoutTurningBackToItsCentre`,
`MovementCompositionTests.UnitsRetimeTogetherWithRunsHitsAndSneak`,
`MovementCompositionTests.LegacySavedRouteWithoutUnitsReconstructsTheSameProgram`,
`MovementCompositionIntegrationTests.FiveAirborneLaddersAndBottomExitSolveFromEpisodeContracts`,
`LadderCeilingNumericalTests.FreshJointSolvesForClimbingAndEachEndpointStopCombination`); Python `test_hit_events`
(both tests), `test_generic_composition` (two airborne-ladder solves), `test_movement_contacts` (the mixed
approach-ladder-air solve), `test_obstacles` (the corner-probe blockage orders) and the Python twins of the seven
disabled tests.

Kept on purpose: the repair's branch `passages` and `hits` fields and the `branch_key` format, which saved
checkpoints store (`src/parkour_solver/search/repair_state.py:52`, `native/cpp/src/search/repair.cpp:1813`); the
plan's empty `passageFailures` and the attempts' zero `wallHitGeneration`, which the expected-output fixtures record
(`tests/fixtures/expected/programs.json.gz`, `gate.json.gz`); the integer-gate branch of `gate_timeline`, which the
saved composition and interleaved-blockage evidence reads (`src/parkour_solver/constraints/avoidance.py:44-73`,
`native/cpp/tests/movement/ladder/episodes_test.cpp`, `native/cpp/tests/validation/numerical_test.cpp`); and ladder
composition and ladder physics in both languages ([movement units](MOVEMENT_UNITS.md)).

## Evidence to start from

- [One-tick contacts](../../research/one-tick-contacts/README.md): the geometry-only wall reversal found a 12-input
  route with one generated X hit in about 6.96 s cold (`README.md:3`).
- [Ladder search](../../research/ladder-search/README.md): five geometry-only ladder fixtures with saved, revalidated
  witnesses (`README.md:3`, `:17`).
- [Contact combinations](../../research/contact-combinations/README.md): saved ladder, ceiling, transfer and blockage
  contracts, which the kept saved-evidence tests replay.

## Lessons

- Integer gates were only labels: production passages carry exact phase spans and are never rebuilt from gates
  (`src/parkour_solver/constraints/encounters.py:249-251`).
- Ladder routes needed bespoke seeds (waypoints and a wall-facing fallback, above), and narrow climbing skeletons
  returned unknown at full solve ([movement units](MOVEMENT_UNITS.md), line 60).
- Bounded generation is no proof of optimality or infeasibility ([movement units](MOVEMENT_UNITS.md), line 49).
- The typed native `Profile` cannot carry a composed profile's `movementUnits`, so the native ladder route tests never
  ran (`648db0d7:standalone/native/cpp/tests/support/ladder.hpp:19-21`).
- Repeated ladder-ceiling regeneration was already broken: its test fails in Python
  (Python `test_ladder_composition`, since retired; C++ `DISABLED_` twin in
  `native/cpp/tests/movement/ladder/episodes_test.cpp`).
- Route events sat beside the generator and encounter design production converged on, with their own seeds, rows and
  repair branches, so none of it was exercised by the search.

## What a C++ reimplementation needs

- Ladders: M6's list in the [deferred-work register](../DEFERRED_WORK.md#explicit-deferrals-and-preserved-solver-follow-ups).
- Wall hits: M2's search-domain definition and coverage tests, in the same register.
- Then remove the guards above and the search's `maxWallHits` and ladder-scene refusals.
