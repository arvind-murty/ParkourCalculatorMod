# Tests and fixtures

The solver's tests are C++ (`native/cpp/tests/`, GoogleTest fetched at configure time, one `pkc_tests` binary).
Every build tree builds them (`-DPKC_BUILD_TESTS=OFF` skips them); run `ctest` in the release, sanitize (UBSan) and
address (ASan) trees ([runbook](RUNBOOK.md#build)). The IPOPT tests need `pkc_numerics_worker`, which the build makes
whenever it has casadi; without it they fail rather than skip.

## When to run what

- **Each change:** the focused tests for the touched area (table below, `ctest -R <pattern>` or
  `pkc_tests --gtest_filter=<pattern>`) in the release tree; C++ changes add the sanitize tree.
- **Milestones:** the whole suite in all three trees, once when a feature is complete (before its commit) and before
  every push.

## Choose tests by contract

| Area changed | Focused tests under `native/cpp/tests/` |
| --- | --- |
| Avoidance passages and encounters | `constraints/encounters_test.cpp` and `constraints/variants_test.cpp` |
| Planar covers | `spatial/regions_test.cpp` |
| Nearest points and sets of covers | `spatial/cells_test.cpp` |
| Schedule composition/full original state | `movement/ladder/transfers_test.cpp`, `movement/units_test.cpp`, `movement/unit_generation_test.cpp` and `movement/normal_test.cpp`, `scene/static_collision_test.cpp` |
| Reachability/retention/persistent generation | `integration/orchestrator_continuation_test.cpp`, `reachability/screen_test.cpp` and `search/ordered_route_test.cpp` |
| Inner/terminal repair continuation, the repair tree (`RepairTreeTests`) | `search/repair_test.cpp`; its reserve holders in `search/dfs_test.cpp` |
| The [backward search](design/BACKWARD_SEARCH.md) | `search/backward/`, on courses of two to six faces (`support/backward.hpp`, whose `every_move` lists a whole course): the map of places against the moves (`place_map_test.cpp`), what each limit lists against every route within it (`limits_test.cpp`), the ticks found on the way to a goal against searches to each face alone (`search_test.cpp`), the wall hits that make a failing run work against each asked by itself (`wall_hits_test.cpp`); as a case's search `search/application_test.cpp` (`BackwardSolveTests`); on whole courses `integration/backward_courses_test.cpp`, and [many more](#many-courses) after a change to what it lists, repairs, rules out or skips; its report page: `python -B -m unittest tools.tests.test_backward` |
| Landings/run-off/normal obstacles | `constraints/contacts_test.cpp`, `scene/route_test.cpp`, `scene/normalize_test.cpp` |
| Unplanned contacts: the replay or the take-off check finds a contact the program does not plan and the repair tree avoids it | `search/application_test.cpp` (`UnplannedContactTests`); the take-off check: `search/repair_test.cpp` (`TakeoffCeilingTests`); a take-off's repair ways and the sort toward a case's position after: `constraints/encounters_test.cpp` (`EncounterTests`); grounded moves held over their top, so no unplanned walk-off: `movement/generation_test.cpp` (`GroundedStateTests`) |
| Stepping, ceilings, combinations | `movement/cases_test.cpp`, `movement/generation_test.cpp`, `movement/contact_combinations_test.cpp` and `scene/route_test.cpp` |
| The transfer table and generation from the ground: every generated move's entry and rows, the stored ticks against the approach (a ceiling hit's, grind's and cancel's against its own trace), a whole land ending for every start kind, each side tag against the helpers that write its way in, every move's kind 1 and kind 2 judgements against the helpers (`EveryMovesJudgementsAreItsHelpersCombined`); each whole ceiling hit, grind and cancel equal to its start then its ending built apart, and every choice from the ground grounded within its approach; the targets without the rows equal to the table's | `movement/transfer_table_test.cpp` (`TransferTableTests`), `movement/transfer_targets_test.cpp`, `movement/cases_test.cpp` (`SideVariantTests`), `movement/generation_test.cpp` (`GenerationTests.EachWholeMoveIsItsStartThenItsEnding`, `GenerationTests.EveryChoiceFromTheGroundEndsGroundedWithinItsApproach`) |
| Full acceptance | `search/ordered_route_test.cpp` |
| Movement compiler: coefficients, scene checks, footprints | `bridge/java_bridge_test.cpp` (against the Java compiler's replies) |
| Executables | `tools/solve_test.cpp`, `tools/ipopt_test.cpp`, `tools/report_test.cpp` |
| Sibling groups: what is taken together, solve and expansion order, stopping and arrivals in the middle of a group, the guide distance, the cut, held siblings' return and drop, live counts; launches at two heights whose next landings are siblings | `search/frontier_test.cpp` (`SiblingGroupTests`), `search/reserves_test.cpp`, `search/node_test.cpp` (`SiblingTests`) |
| Checkpoints and resume | `io/store_test.cpp`, `io/search_checkpoint_test.cpp` |
| Program and sibling keys: what is in each key, siblings of every variant kind, program keys against content and from tick 0; the bytes they hash | `key_bytes_test.cpp`, `program_test.cpp` (`ProgramKeyTests`, `ParentExtensionTests`), `movement/cases_test.cpp` (`SiblingKeyTests`), `movement/generation_test.cpp` (`WalkOffSideTests`, `OpenCeilingTests`), `constraints/contacts_test.cpp` (`ExposedTopTests`), `search/dfs_test.cpp` (`DecisionCheckQueuesItsOtherTopPointAsASibling`), `search/node_test.cpp` (`SiblingTests`); helpers `support/search.hpp` (`key_disagreements`) |
| Search records | `search/node_test.cpp` (`SearchRecordsTests`), `program_test.cpp` (`MoveKeyTests`); on real runs, `tools.profiling.records` ([search records](design/SEARCH_RECORDS.md#checker)) |
| Debug events | `tools/solve_test.cpp` (`DebugEventsOnlyAddRecords`), `search/repair_test.cpp` (`DebugEventsDescribeTheTreeAndChangeNothing`, `AConfirmationThatClipsAFaceOpensItsNode`), `constraints/encounters_test.cpp` (`TheEncounterDebugEventListsItsOptions`); the reader: `python -B -m unittest tools.tests.test_debug` |
| Existing ladders (movement level; the search-level tests wait for M6) | `scene/ladders_test.cpp`, `movement/ladder/*_test.cpp`, `movement/contacts_test.cpp` |

The numerics tests (`numerics/`: `model_test.cpp` for scalar equations, constraints, ladder and movement models, `constraints_test.cpp`, `continuation_test.cpp` for incumbents and inertia phases, `disk_test.cpp`, `post_alarm_test.cpp`, `full_strength_proof_test.cpp`, real-worker `solver_test.cpp`, `worker_test.cpp`; `io/capture_test.cpp`), including the worker lifecycle, independent validation and failure handling. Reuse these instead of creating a second acceptance oracle.

Useful existing contracts in `integration/orchestrator_continuation_test.cpp`: all swept acceleration directions remain in the envelope; required and unwanted interactions share one query; selected clips preserve feasible controls; interrupted generation and screens resume without losing a choice.

## Many courses

`build/native/cpp/tests/pkc_backward_courses` runs the [backward search](design/BACKWARD_SEARCH.md) on whole courses, one line a
course, and exits with 1 when one is wrong. A change to what the search lists, repairs, rules out or skips can lose a route
without failing a unit test: run a set after it.

| Set | Processor time | When |
| --- | --- | --- |
| `BackwardCoursesTests` in the suite | about 10 seconds | with the suite |
| `pkc_backward_courses quick` | about a minute and a half | after such a change |
| `pkc_backward_courses full` | about 25 minutes | before such a change is merged or pushed |
| either with `--anchors` | about the same | as well, when the change touches anchors |

**Without anchors is what counts** (owner, 2026-12-30): anchors aren't of much use, so the sets and checks leave out those of
their courses, and a change is judged by that. With `--anchors` the route has to visit them. Run that version too when a change
touches how anchors are chosen, visited or used to limit a route (`search/anchors/`, and what the backward search does with them).

A set runs all four checks, which can also be run alone on any course (`pkc_backward_courses` without arguments prints how):

| Check | What it compares | What it can't see |
| --- | --- | --- |
| `played` | The search with a player who presses random keys, through the solver's own simulation (`support/random_player.hpp`). A play faster than the search's route is a route the search lost | Courses too long for random keys |
| `plain` | The search with itself without solving to faces on the way, and remembering of each failure only the very list that failed | What both leave out: a move never listed, a path the repair drops |
| `repair` | The repair with clear paths found from random other ones: a list that has one can't always hit, and past every hit one of the ways offered has to fit it (`ListRepair::observe_ways`), even when another way gives an answer | Anything outside the repair, and corners as rare as those `search/backward/list_repair_test.cpp` builds |
| `ticks` | Nothing: the ticks as `pkc_solve` finds them, real full strength and final replay included. For comparing two versions line by line, and with the [ticks known from elsewhere](../cases/linkcraft2/README.md) | |

- **`plain SEEDS... --no-wall-hits`** does the same check without [planned wall hits](design/BACKWARD_SEARCH.md#planned-wall-hits) in
  both searches, in about a sixth of the work. A set has both, the one without on more courses. `plain` never presses [weaker
  keys](design/BACKWARD_SEARCH.md#weaker-presses): that is checked so by the suite alone, on scenes made for it
  (`BackwardCoursesTests.SoItDoesWithWeakerPresses`): on none of seeds 0 to 59 and 100000 to 100059 does a route fail only at the game's full strength.
- **Limits count solves, never seconds,** so a busy machine changes how long a run takes and not what it says. A course that
  ends `out of solves` says nothing; one that begins or stops doing so shows a change in cost.
- **Random courses** (`support/random_courses.hpp`) are named by their seed, and a seed's course never changes. From 100000 on
  they have ceilings.
- **`plain` puts a relaxed solve in place of the one at full strength,** with less push on every fifth seed so that some whole
  routes fail. `played` has the proof at full strength, as weaker presses need it.
- **Speed:** compare instructions, not seconds, with the [ledger](PERFORMANCE.md#instructions-per-solve).

## Writing tests

- **Build the course that trips the rule.** Say what would go wrong, read the rule's condition in the code, build two or three
  faces that meet it, and show that the test reaches the rule. Then change one number at a time, on both sides of the condition.
  Random courses come after that, for what nobody thought of: most never reach the rule in question. The
  [trip-the-bug](../.agents/skills/trip-the-bug/SKILL.md) skill goes through it step by step.
- One test file per source unit, at the unit's path: `src/search/comparison.cpp` is tested by
  `tests/search/comparison_test.cpp`.
- `test::json_eq` compares JSON values (1 equals 1.0, object keys unordered) and names the first differing path;
  `test::identical` also keeps int and float apart and compares floats bit for bit. `test::json` writes a literal as
  JSON, keeping ints and floats apart; `test::fixture` reads `tests/fixtures/`, `test::expected` an expected-output
  fixture.
- A builder starts as a helper in its test file and moves to `native/cpp/tests/support/` once two files share it.
- Random property checks draw from `test::Random`, a seeded Mersenne Twister with its own `random`, `uniform`,
  `randint`, `randrange`, `choice`, `shuffle` and `sample`; call it in a fixed order, never inside one function
  call's arguments (their order is unspecified). The standard library's distributions differ between libc++ and
  libstdc++: do not use them.
- An executable runs through `test::run(program, arguments, timeout)`.
- A DFS test that stubs a leg, frame-end or decision-check solve sets `DfsHooks::solve_override` (`NodeHooks::solve_override`
  when it calls `evaluate_node` directly), which runs after the real gate preparation; only faked programs (a faked
  generator's, `DfsHooks::frame_source`, or a direct check's) get a faked preparation (`search/dfs_test.cpp`).
- Where a test needs a partial program that the strict converters (`program_from_value`) reject, build the typed
  value with only the fields the contract reads (`search/bounds/remaining_test.cpp`).
- A failing test means the code is wrong until shown otherwise: fix the code, not the expectation.

## Expected-output fixtures

`tests/fixtures/expected/<name>.json.gz` hold outputs of whole units. A test reads one with `test::expected(name)` and
compares with `test::identical` (int and float distinct, floats bit for bit, the first differing path named).

- Reference outputs, checked by live tests: `canonical` (Python's JSON text, float text and SHA-256, which the identity
  encoder reproduces), `coefficients` and `movement-compiler` (the Java movement compiler's replies), `envelopes` and
  `ipopt` (outputs of the retired Python solver, which the C++ port matched; the `ipopt` test leaves out their problem
  hashes, which Python took of the problem's JSON). They come from an independent
  implementation and are never regenerated from native output.
- Stale parity snapshots: `gate`, `programs`, `solve` and `transfers` checked the C++ port against Python; regenerated,
  they would only record the solver's own output. Their tests are disabled (`DISABLED_`, commented "Stale") and the
  files are not maintained: no test may start reading them, and a change never updates them.
- New tests check properties of data the test produces (a solve whose route validates, a resumed run that reaches the
  uninterrupted run's best, a state or program that round-trips), never a recorded copy of the solver's own output.
- Format: gzipped JSON. A non-finite float is written as `{"$float": "inf"}` (`"-inf"`, `"nan"`).
- Fuzz inputs come from `test::SplitMix`, so only outputs are stored.
- `movement-compiler` holds every message the solver sends the Java movement compiler, with Java's reply, once per
  canonical request; Java is the reference for movement coefficients. An error matches on its text after Java's
  `java.lang.IllegalArgumentException: ` prefix. Rows where the native compiler refuses differently carry its refusal
  as `nativeError`: legacy probes whose forward lies outside the accepted domain (Java answers; marked
  `outOfDomainForward`, counted in `outOfDomainForwards`) and two invalid requests Java rejects at a later check.
  `tests/bridge/java_bridge_test.cpp` checks the native counterpart of each message kind: coefficient requests against
  `compile_coefficients`, `sceneCheck` against `check_scene`, `footprints` and `standingFootprints` against
  `route_footprints` (the reply's `geometryModel` is a constant label); an error row requires `std::invalid_argument`
  with that text. The scene check runs on the request's face table (solid i named `s<i>`), each recorded contact
  naming the face its boxes lie on: verdicts, reasons, ticks, mismatch flags and errors match exactly, positions and
  errors within 1e-9, and each clip's face holds Java's clip box. A coefficient row (here and in `coefficients`)
  holds the request as `CoefficientRequest` encodes it, with only `previousHorizontalCollision` kept from Java's
  vertical record, and Java's reply without the vertical record Java echoed back.

Parenthesize a gtest macro argument that holds a top-level comma, such as a braced list:
`EXPECT_EQ((std::set<std::string>{"a", "b"}), x)`, or hoist it into a named variable. Unparenthesized, the
preprocessor splits it into extra arguments, and Apple clang 15's error recovery then grows without bound (47 GB seen,
which froze the machine).

Hold a `Value` in a local before taking `items()` or `fields()` of it: a reference into a temporary dangles (ASan
reports it as a heap use after free).

## Non-Real11 regression families

Use fixture paths under [tests/fixtures/movement](../tests/fixtures/movement). Examples:

- `obstacle-cross-neo.json`, `obstacle-wide-neo.json`, `obstacle-interleaved.json`, `obstacle-under-ceiling.json`, `contact-wide-neo.json`: signed faces, interacting obstacles, Y clearance and passage order.
- `ceiling-bonk.json`, `appended-air-ceiling.json`, `final-air-ceiling.json`, `generic-repeat-ceiling.json`, `generic-grind-blip.json` and [stepping fixtures](../tests/fixtures/movement/stepping): ceiling regeneration, step/corner/blip variants and phase-changing events.
- [side-variants fixtures](../tests/fixtures/movement/side-variants): steps and slab boosts onto a block with a forward side and others held behind it (O12). Each `sideVariant` names the leg, the forward, reserved and normally queued sides, an optional decision point and per-case overrides, and for `corridor-diagonal` the measured start whose forward row is slack after 3 run ticks and tight after 6.
- Existing ladder families remain compatibility coverage, not the target for new movement expansion. Fixes must not remove their current behavior incidentally.

The [research](../research) directories hold fixture-specific runbooks and results, rendered trajectories, archived
reports and diagnostic scripts. They are dated evidence, not unit-test inputs.

## DFS and interaction coverage

A change to the search, generation or screens keeps these covered:

1. Two children of one decision with different partial lengths, measured at one spatial goal; the earlier actual arrival completes before the root's other child is continued; tie rules and fallback preserved.
2. Suspend during scoring, generation, numerical dispatch and backtracking; resume without repeating completed exact work, losing unknown siblings or replacing an incumbent with a partial.
3. A future late winner, coupled nearby decisions, differing schedules, position/velocity tradeoffs and heuristic exclusion continuation audit.
4. Impossible block/tick interactions disappear from **every** builder/check before product generation. Required contacts remain. Unknown eligibility preserves choices. Generic above-block and phase-specific counterexamples.
5. Full-proposal screening, owned approach prerequisites and no orphan rows. Normal, stepping and ceiling coverage, translated/reflected cases.
6. Equivalent face/gate descriptions dedup before expensive refinement, while distinct physics/future capabilities remain distinct. No speedup claim without fixed work/counters.

## Reporting results

Known disabled test: `LadderRegionTests.DISABLED_RepeatedLadderCeilingEventsRegenerateTheCompleteSchedule`
(`movement/ladder/episodes_test.cpp`); the repeated ladder-ceiling regeneration it checks does not work, and ladders
are outside the search (deferred M6). Report it explicitly if encountered; do not casually fix an unrelated ladder
mechanism during non-ladder work. The other disabled tests are the stale parity snapshots above and two of the learned
search's guide points (`TightGuidePointTests`, `ContactGuideTests` in `frame/guide_points_test.cpp`).

For new runs record source revision plus dirty diff, compiler and build tree, command,
[instructions](PERFORMANCE.md#measuring) when speed matters, counts/failures, full acceptance tier and limits. Increasing budgets is useful for accuracy, but is not a substitute
for explaining an exclusion or generation defect. Unknown outcomes remain in the audit. Documentation changes need
local navigation/inventory validation, not solver reruns.

## Anchor DFS and finite terminal task

`search/anchors/policy_test.cpp`, `search/frontier_test.cpp`, `search/node_test.cpp`, `search/repair_test.cpp`, `search/application_test.cpp`, `search/dfs_test.cpp` and `search/feasibility_test.cpp` (C++) cover backward finite guides, axis/diagonal binary boundaries, local requested-impulse counts, explicit caps, exact-node versus ancestor outcomes, physical repair exhaustion, current-owner hops, departure exclusions, selected-descent feasibility, source-owned suspension/resume, global hard latches across incoming histories, source-hop chains after backtracking and resume, run restoration, logging parity, cold physical landing, launch-face hop fit through the state its landing rows bind in the prepared plan, and the complete forward moves from one grounded program and after each allowed number of plain runs, checked against direct generation and the preparation limits, with their natural fits compared exactly against `natural_fit` on the regions and states their own rows bind, each within every row at its tick (a flight case's lower landing held by its own side rows, a corner's area along its Z edge's run, another case's rows on the same tick) and within the program's own envelopes, read only from the analyses the screen left in the gate's cache (gate counters before and after; a fresh gate is an error), and by the gate's own compiled coefficients (`reachability/service_test.cpp`, `ProposalAnalysisTests`: one compile per request, shared with `analyzed`, whose model the node and leg solves' own preparations reproduce).

`search/reserves_test.cpp` covers when held-back moves return: which reserves come back when a decision node dies, in what order, and seeded random searches compared at every restore with a reference that walks up from every live program, including each node's count of live work.

## Avoidance alternatives

The focused suite is `constraints/variants_test.cpp`. It covers distinct option keys, interrupted analysis and every budget boundary resuming the same unfinished alternatives, more than 128 alternatives under only the global call budget, proofs that stay or become invalid as bounds, context and probes change, interrupted phase-cover preparation, and explicit rejection of old or changed saved state. Pair it with `search/dfs_test.cpp`, `integration/orchestrator_continuation_test.cpp` and `search/repair_test.cpp`.
