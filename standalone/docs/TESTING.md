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
| Cells and route regions | `spatial/cells_test.cpp`, `spatial/regions_test.cpp` |
| Schedule composition/full original state | `movement/ladder/transfers_test.cpp`, `movement/units_test.cpp`, `movement/unit_generation_test.cpp` and `movement/normal_test.cpp`, `scene/static_collision_test.cpp` |
| Reachability/scope/retention/persistent generation | `integration/orchestrator_continuation_test.cpp`, `reachability/screen_test.cpp` and `search/ordered_route_test.cpp` |
| Inner/terminal repair continuation | `search/repair_test.cpp` |
| Landings/run-off/normal obstacles | `constraints/contacts_test.cpp`, `scene/route_test.cpp`, `scene/normalize_test.cpp`, `validation/numerical_test.cpp` |
| Stepping, ceilings, combinations | `movement/cases_test.cpp`, `movement/generation_test.cpp`, `movement/contact_combinations_test.cpp` and `scene/route_test.cpp` |
| Full acceptance | `search/ordered_route_test.cpp` and `validation/numerical_test.cpp` |
| Movement compiler: coefficients, scene checks, footprints | `bridge/java_bridge_test.cpp` (against the Java compiler's replies) |
| Executables | `tools/solve_test.cpp`, `tools/ipopt_test.cpp`, `tools/report_test.cpp` |
| Search records | `search/node_test.cpp` (`SearchRecordsTests`), `program_test.cpp` (`MoveKeyTests`); on real runs, `tools.profiling.records` ([search records](design/SEARCH_RECORDS.md#checker)) |
| Existing ladders (movement level; the search-level tests wait for M6) | `scene/ladders_test.cpp`, `movement/ladder/*_test.cpp`, `movement/contacts_test.cpp` |

The numerics tests (`numerics/`: `model_test.cpp` for scalar equations, constraints, ladder and movement models, `constraints_test.cpp`, `continuation_test.cpp` for incumbents and inertia phases, `disk_test.cpp`, `post_alarm_test.cpp`, real-worker `solver_test.cpp`; `io/capture_test.cpp`), including the worker lifecycle, independent validation and failure handling. Reuse these instead of creating a second acceptance oracle.

Useful existing contracts in `integration/orchestrator_continuation_test.cpp`: all swept acceleration directions remain in the envelope; required and unwanted interactions share one query; selected clips preserve feasible controls; complete scope cannot omit blocks; fall rejection needs required future contact; interrupted generation and screens resume without losing a choice.

## Writing tests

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

`tests/fixtures/expected/<name>.json.gz` hold the expected outputs of whole units: `canonical`, `coefficients`,
`envelopes`, `gate`, `ipopt`, `programs`, `solve`, `transfers`, and `movement-compiler`. A test reads one with
`test::expected(name)` and compares with `test::identical` (int and float distinct, floats bit for bit, the first
differing path named). A change that alters an expected output updates the fixture in the same commit.

- Format: gzipped canonical JSON. A non-finite float is written as `{"$float": "inf"}` (`"-inf"`, `"nan"`). A solve
  report field over 64 KB of JSON (the search state, the attempts) is stored as `{"$digest": ...}`, its SHA-256 over
  canonical JSON, so a mismatch still names the field.
- Fuzz inputs come from `test::SplitMix`, so only outputs are stored.
- `movement-compiler` holds every message the solver sends the Java movement compiler, with Java's reply, once per
  canonical request; Java is the reference for movement coefficients. An error matches on its text after Java's
  `java.lang.IllegalArgumentException: ` prefix. Rows where the native compiler refuses differently carry its refusal
  as `nativeError`: legacy probes whose forward lies outside the accepted domain (Java answers; marked
  `outOfDomainForward`, counted in `outOfDomainForwards`) and two invalid requests Java rejects at a later check.
  `tests/bridge/java_bridge_test.cpp` checks the native counterpart of each message kind: coefficient requests against
  `compile_coefficients`, `sceneCheck` against `check_scene`, `footprints` and `standingFootprints` against
  `route_footprints` (the reply's `geometryModel` is a constant label); an error row requires `std::invalid_argument`
  with that text. A coefficient row (here and in `coefficients`) holds the request as `CoefficientRequest` encodes it,
  with only `previousHorizontalCollision` kept from Java's vertical record, and Java's reply without the vertical
  record Java echoed back.

Parenthesize a gtest macro argument that holds a top-level comma, such as a braced list:
`EXPECT_EQ((std::set<std::string>{"a", "b"}), x)`, or hoist it into a named variable. Unparenthesized, the
preprocessor splits it into extra arguments, and Apple clang 15's error recovery then grows without bound (47 GB seen,
which froze the machine).

Hold a `Value` in a local before taking `items()` or `fields()` of it: a reference into a temporary dangles (ASan
reports it as a heap use after free).

## Non-Real11 regression families

Use fixture paths under [tests/fixtures/movement](../tests/fixtures/movement). Examples:

- `blocks-flat-two-jumps.json`, `two-jumps.json`, `turning-two-jumps.json`, `blocks-route-choice.json`: composition, turns, alternate route and common-goal comparisons.
- `blocks-required-run.json`, `one-required-run-tick.json`, `blocks-momentum-choice.json`: grounded run requirements, timing/state tradeoffs and preserved momentum.
- `blocks-runoff.json`, `blocks-jump-runoff.json`, `blocks-lower-target.json`: run-off, lower goals and airborne continuation.
- `obstacle-cross-neo.json`, `obstacle-wide-neo.json`, `obstacle-interleaved.json`, `obstacle-under-ceiling.json`, `contact-wide-neo.json`: signed faces, interacting obstacles, Y clearance and passage order.
- `ceiling-bonk.json`, `appended-air-ceiling.json`, `final-air-ceiling.json`, `generic-repeat-ceiling.json`, `generic-grind-blip.json` and [stepping fixtures](../tests/fixtures/movement/stepping): ceiling regeneration, step/corner/blip variants and phase-changing events.
- [side-variants fixtures](../tests/fixtures/movement/side-variants): steps and slab boosts onto a block with a forward side and others held behind it (O12). Each `sideVariant` names the leg, the forward, reserved and normally queued sides, an optional decision point and per-case overrides, and for `corridor-diagonal` the measured start whose forward row is slack after 3 run ticks and tight after 5.
- Existing ladder families remain compatibility coverage, not the target for new movement expansion. Fixes must not remove their current behavior incidentally.

The [experiments](../research) directories contain fixture-specific runbooks/results, rendered trajectories, archived reports and diagnostic scripts. These are evidence, not all unit-test inputs. In particular the old 200/400-input IPOPT Real11 captures are different from the seven-box/state64 autonomous opening.
## DFS/interaction acceptance coverage

Follow the detailed acceptance section in the current plan. At minimum:

1. Two siblings with different partial lengths, measured at one spatial goal; earlier actual arrival completes before the root sibling is continued; tie rules and fallback preserved.
2. Suspend during scoring, generation, numerical dispatch and backtracking; resume without repeating completed exact work, losing unknown siblings or replacing an incumbent with a partial.
3. A future late winner, coupled nearby decisions, differing schedules, position/velocity tradeoffs and heuristic exclusion continuation audit.
4. Impossible block/tick interactions disappear from **every** builder/check before product generation. Required contacts remain. Unknown eligibility preserves choices. Generic above-block and phase-specific counterexamples.
5. Full-proposal screening before truncation, owned approach prerequisites and no orphan rows. Normal, stepping and ceiling coverage, translated/reflected cases.
6. Equivalent face/gate descriptions dedup before expensive refinement, while distinct physics/future capabilities remain distinct. No speedup claim without fixed work/counters.
7. Cold Real11 `[0,8]` order/coverage, no P04/P05 orphan aliases, reduced irrelevant P06/P07 descriptions, and complete independent validation. Fixed reference remains separately labelled.
## Reporting results

Known disabled test: `LadderRegionTests.DISABLED_RepeatedLadderCeilingEventsRegenerateTheCompleteSchedule`
(`movement/ladder/episodes_test.cpp`); the repeated ladder-ceiling regeneration it checks does not work, and ladders
are outside the search (deferred M6). Report it explicitly if encountered; do not casually fix an unrelated ladder
mechanism during non-ladder work.

For new runs record source revision plus dirty diff, compiler and build tree, command, wall time,
counts/failures, full acceptance tier and limits. Increasing budgets is useful for accuracy, but is not a substitute
for explaining an exclusion or generation defect. Unknown outcomes remain in the audit. Documentation changes need
local navigation/inventory validation, not solver reruns.

## Anchor DFS and finite terminal task

Hard-transfer policy2 adds source-hop chains after learning/backtracking/resume, noninitial source boundaries, owner aliases, same-input source/target contact, explicit caps and the actual Real11 initial0 prefix. [Corrected-source evidence](../research/anchor-transfer-preparation/README.md) records535 native passes and source-stable cold controls. Setup impulses remain in J, while only the transfer is restricted to one jump. The normal0/8 cold run's remaining branch-service limit is recorded separately from eligibility.

`search/anchors/policy_test.cpp`, `search/frontier_test.cpp`, `search/node_test.cpp`, `search/repair_test.cpp`, `search/application_test.cpp`, `search/dfs_test.cpp` and `search/feasibility_test.cpp` (C++) cover backward finite guides, axis/diagonal binary boundaries, local requested-impulse counts, explicit caps, exact-node versus ancestor outcomes, physical repair exhaustion, current-owner hops, departure exclusions, selected-descent feasibility, source-owned suspension/resume, global hard latches across incoming histories, run restoration, logging parity and native cold physical landing. Updated event/semantic integration assertions use physical-task schema8. The finite landing clock is bound before an unused suffix; owned future rows are removed through the existing truncation path.

Run the [new native driver and matched finite-task measurement](../research/anchor-feasibility/README.md) to a fresh directory. Their source-specific manifests and replay scope supersede older virtual-task timing as evidence for this feature.

## Generic event discovery

The focused suites are `spatial/event_routes_test.cpp` and `constraints/variants_test.cpp`. They cover raw incidence/contact provenance, immutable content-checked snapshots, airborne attachment, conservative role/window proofs, interrupted preparation/closure/witness work, cyclic revisits and latent branches, finite local anchors and checked shortcuts, dynamic next goals, atomic pending-child ownership, explicit schema/settings rejection, and absence of inherited raw-cell filters. Pair them with `search/dfs_test.cpp`, `integration/orchestrator_continuation_test.cpp` and `search/repair_test.cpp`; supplied schema1/2 and archived cell-walk controls remain regression evidence.
