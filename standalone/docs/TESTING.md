# Tests and fixtures

## Current gate

`tools/native_gate.py` (commands in the [runbook](RUNBOOK.md)) on the work-only witness replay: **627 tests, no
failures, errors or skips** in Python mode, and the same with `PKC_NATIVE_CORE` set, source unchanged during both runs
([Python mode](../research/native-core/2026-11-24-work-only/gate-python-mode-replay-report.json),
[native mode](../research/native-core/2026-11-24-work-only/gate-native-mode-replay-report.json)).
Wall-time-bound tests can still fail under heavier load ([deferred P17](DEFERRED_WORK.md)).
The gate fails on any skip, so it needs `PKC_IPOPT_PYTHON` for the IPOPT tests,
`PKC_RUN_TICKS_COMPILER` for the Java differential tests and the `numerics` and `reachability` extras
(CasADi, SciPy, Clarabel) for the numerical and disk-relaxation tests.
Earlier gates saw single load-sensitive failures that passed on rerun; treat a repeat as real. The gate keeps its declared module scope:
dedicated ladder, climbable, vine and movement-entry modules are excluded, generic
mixed-ladder controls and all numerical modules are included.

Avoidance controls (`native/cpp/tests/constraints/encounters_test.cpp` and the updated
variant, option-key and movement tests) cover finite entry geometry, conditional
clear-side bridges, joint propagation, exact timing siblings and cursor and source
persistence without the removed 32/128 limits.

## Gate history

| Source | Tests | Evidence |
| --- | ---: | --- |
| Native movement generation and the ladder layer, both modes | 627 | [Python mode](../research/native-core/2026-11-24-movement/gate-python-mode-report.json), [native mode](../research/native-core/2026-11-24-movement/gate-native-mode-report.json) |
| `pkc_ipopt` and the native capture attachment, both modes | 627 | [Python mode](../research/native-core/2026-11-24-ipopt/gate-python-mode-report.json), [native mode](../research/native-core/2026-11-24-ipopt/gate-native-mode-report.json) |
| Work-only witness replay budgets, both modes | 627 | [Python mode](../research/native-core/2026-11-24-work-only/gate-python-mode-replay-report.json), [native mode](../research/native-core/2026-11-24-work-only/gate-native-mode-replay-report.json) |
| `pkc_solve --resume` and the native report reader, both modes | 626 | [Python mode](../research/native-core/2026-11-24-resume/gate-python-mode-report.json), [native mode](../research/native-core/2026-11-24-resume/gate-native-mode-report.json) |
| Work-only mode (case setting `work_only`), both modes | 626 | [Python mode](../research/native-core/2026-11-24-work-only/gate-python-mode-report.json), [native mode](../research/native-core/2026-11-24-work-only/gate-native-mode-report.json) |
| Native checkpoint saver and native solve entry, both modes | 621 | [Python mode](../research/native-core/2026-11-23-entry/gate-python-mode-report.json), [native mode](../research/native-core/2026-11-23-entry/gate-native-mode-report.json) |
| Native port of PR #12 on the native branch, both modes | 621 | [Python mode](../research/native-core/2026-11-23-pr12/gate-python-mode-report.json), [native mode](../research/native-core/2026-11-23-pr12/gate-native-mode-report.json) |
| `b502cf66` native anchor adapter, setup builders and report encoding, both modes | 610 | [Python mode](../research/native-core/2026-11-23-gate/python-mode-report.json), [native mode](../research/native-core/2026-11-23-gate/native-mode-report.json) |
| `c8a9f22c` + frames finish their queue before choosing, unknown outcomes infeasible | 618 | [report](../research/post-alarm/native-gate-c8a9f22c/report.json) |
| `d56467cd` + refinement off, `disk_rejected`, Clarabel-only post-alarm pipeline (default) with full-strength acceptance, frame-end re-solves in place of the finalization | 616 | [report](../research/post-alarm/native-gate/report.json) |
| `89e8dba0` + settled-stretch repair, solver margin and replay tolerance 1e-4, Clarabel verdicts, no pre-solve screen | 593 | [report](../research/encounter-groups/native-gate-settled-repair/report.json) |
| `513f249f` + no backward moves at ordinary decisions (O10 for every generated move) | 594 | [report](../research/encounter-groups/native-gate-no-backward-moves/report.json) |
| `73d4489a` + merged faces in visits, launch tables and generation | 590 | [report](../research/stale-code-removal/native-gate-merged-faces/report.json) |
| `3e4f71d6` stale-code removal: legacy searches, face catalog, ported tests | 580 | [report](../research/stale-code-removal/native-gate/report.json) |
| `23db5983` + blip departed-owner fix, run-off-side fixture removed | 581 | [report](../research/stale-code-removal/native-gate-blip-fix/report.json) |
| `b58e2132` follow-ups rebased onto `1013e7ea`, launch face from the visited owner | 842 | [report](../research/encounter-groups/native-gate-rebased-on-pr7/report.json) |
| `4c9c6ba4` + O11 on merged launch faces | 839 | [report](../research/encounter-groups/native-gate-same-face-fit/report.json) |
| `c4e2f70a` + same-block jumps must fit their block (O11) | 838 | [report](../research/encounter-groups/native-gate-same-block-fit/report.json) |
| `c4e2f70a` backward ceiling hits and grinds filtered (O10), B13a/B13b | 836 | [report](../research/encounter-groups/native-gate-backward-filter/report.json) |
| `002b2a4e` + search tree in the solve report | 835 | [report](../research/encounter-groups/native-gate-node-report/report.json) |
| `9ab3ec9c` + profile `airtime` renamed `duration` | 833 | [report](../research/encounter-groups/native-gate-profile-duration/report.json) |
| `ea972fb8` + two-tick jumps count toward N | 833 | [report](../research/encounter-groups/native-gate-p16-two-tick-jumps/report.json) |
| `f7c41c13` + bonk landings in minimum-run timing | 832 | [report](../research/encounter-groups/native-gate-p16-bonk-landings/report.json) |
| `d9e1ec9c` + walk-off follow-ups | 829 | [report](../research/encounter-groups/native-gate-walkoff-followups/report.json) |
| `6b11a815` + the repair loop publishes progress only to a saver | 830 | [report](../research/checkpoint-cost/native-gate-repair-snapshots/report.json) |
| `75a0f4c6` + program identity as a per-state chain, equal-priority programs in list order | 830 | [report](../research/parent-linked-programs/native-gate-phaseB/report.json) |
| `996c1a44` + children trace only their new ticks and share the parent's content | 830 | [report](../research/parent-linked-programs/native-gate/report.json) |
| `05a1f9e9` + solve CLI saves in-run progress only with `--save-progress` | 829 | [report](../research/checkpoint-cost/native-gate-save-flag/report.json) |
| `fb055163` + full saves collect alias paths in their encoding walk | 829 | [report](../research/checkpoint-cost/native-gate/report.json) |
| `d9e1ec9c` + analyses keyed by their preparation, travel check of new states against new and the last 10 parent states | 828 | [report](../research/prefix-reuse-keys/native-gate-window/report.json) |
| `d9e1ec9c` + norm-check reuse across children, analyses keyed by their preparation | 828 | [report](../research/prefix-reuse-keys/native-gate-main/report.json) |
| `fb50d8f8` + run-tick rework, walk-off faces (1 load-sensitive failure, P17) | 827 | [report](../research/encounter-groups/native-gate-runticks/report.json) |
| `fb50d8f8` + norm-check reuse across children, analyses keyed by their preparation | 817 | [report](../research/prefix-reuse-keys/native-gate/report.json) |
| `c2b2a3d2` phase 4: confirmation walk, decision objectives, shared creation request, conflict-driven avoidance | 816 | [report](../research/encounter-groups/native-gate-phase4/report.json) |
| `55bc1b10` + obstacle test on per-phase sides: settled rows, climbed node families, group growth, reachable members | 750 | [report](../research/encounter-groups/native-gate-phase2/report.json) |
| `76dc45dc` + resume order: encounter groups, block-table kinds, side families | 742 | [report](../research/encounter-groups/native-gate/report.json) |
| `ea33c191` + no lineage promotion (its test removed) | 778 | [report](../research/disk-relaxation/2026-11-19/native-report-ea33c191.json) |
| `9ca57442` + relaxed scenario and cancel/resume tests, cancellation fix, import cleanup | 783 | [report](../research/disk-relaxation/2026-11-19/native-report-9ca57442.json) |
| `61e59e29` + feasibility policy renamed to `numerical_oracle` | 783 | [report](../research/disk-relaxation/2026-11-19/native-report-61e59e29.json) |
| `944bfe54` + alarm only on jump ticks more than 10% short | 782 | [report](../research/disk-relaxation/2026-11-19/native-report-944bfe54.json) |
| `2f9eef00` + jump/thin-ledge alarm ticks, symmetry-broken confirmation seed | 779 | [report](../research/disk-relaxation/2026-11-19/native-report-2f9eef00.json) |
| `5edfc66a` + zero-cost retry of undecided disk specs | 776 | not archived |
| `a5f42e35` disk relaxation, alarm confirmation, one IPOPT finalization | 775 | [report](../research/disk-relaxation/2026-11-19/native-report.json) |
| `88c462e3` + JVM-free bridge, archived fixed-clock settings, corridor queue policy | 744 | [summary](../research/jvm-free-bridge/README.md#test-gates) |
| `861390e1` + JVM-free bridge | 742 | [summary](../research/jvm-free-bridge/README.md#test-gates) |
| `0ee47d9d` + corridor queue uses the shared constraint policy | 728 | not archived |
| `3f869392` + shared approach cache, travel pairs to the last constrained state | 728 | not archived |
| `db7f8f61` + block table for avoidance | 727 | not archived |
| `1df37d63` + block table prefilter | 724 | not archived |
| `cfc2a3ec` + unused `fair_parents` option removed | 719 | not archived |
| `7bf91bbb` + unused fair-parent generator removed | 719 | not archived |
| `4b16b0e6` + a missing generator gate is an error | 720 | not archived |
| `78ac35df` + one reachability approach per prefix and start | 719 | not archived |
| `d945ec52` + LP retry, native-status proofs, objective and counts | 718 | not archived |
| `44e24348` + one travel recurrence and motion bound | 713 | not archived |
| `c6d69997` + spatial goal probe removed | 712 | not archived |
| `e7756dce` + no feet interaction with a departed block | 714 | not archived |
| `7fa7adce` + generator reachability rejections in the solve report | 711 | not archived |
| `1ea2bb1f` + pre-solve proofs complete alternatives | 710 | not archived |
| `ff4bc6b3` + per-rectangle reachability of tops and undersides | 708 | not archived |
| `8505b18c` + exposed step, corner and grind geometry | 707 | not archived |
| `d44bab94` + exposed landing regions and floor checks | 705 | not archived |
| `20e58192` + contact regions on merged faces | 702 | not archived |
| `a14f271a` + shared scene geometry | 692 | not archived |
| `2ef4d01e` + face and footprint modules | 686 | not archived |
| `6b964cb0` + switch climb | 659 | [report](../research/switch-climb/2026-11-17/native-report.json) |
| `b2977e0f` + obstacle clusters | 646 | [report](../research/obstacle-clusters/2026-11-17/native-report.json) |
| `7e4d85d4` merge of `main` into the PR | 641 | not archived |
| `e266785c` geometry passages | 640 | [report](../research/geometry-passages/2026-11-16/native-report.json) |
| `4ace2b8a` longer Real11 correction | 611 | [summary](../research/real11-long-solve/native-gate-summary.json) |
| `9c79e741` layout refactor | 610 | [report](validation/layout-final/report.json) |
| `dd738c98` hard-jump comparisons | 600 | [report](../research/hard-jump-comparisons/2026-11-11/native-gate/report.json) |
| 2026-11-10 solver integration | 571 | [report](../research/anchor-runtime-profile/integrated-2026-11-10/native-final/report.json) |

Each count is for its own source and module scope; counts are not comparable across
scope changes.

## Anchor DFS and finite terminal task

Hard-transfer policy2 adds source-hop chains after learning/backtracking/resume, noninitial source boundaries, owner aliases, same-input source/target contact, explicit caps and the actual Real11 initial0 prefix. [Corrected-source evidence](../research/anchor-transfer-preparation/README.md) records535 native passes and source-stable cold controls. Setup impulses remain in J, while only the transfer is restricted to one jump. The normal0/8 cold run's remaining branch-service limit is recorded separately from eligibility.

`search/anchors/policy_test.cpp`, `search/frontier_test.cpp`, `search/node_test.cpp`, `search/repair_test.cpp`, `search/application_test.cpp`, `search/dfs_test.cpp` and `search/feasibility_test.cpp` (C++) cover backward finite guides, axis/diagonal binary boundaries, local requested-impulse counts, explicit caps, exact-node versus ancestor outcomes, physical repair exhaustion, current-owner hops, departure exclusions, selected-descent feasibility, source-owned suspension/resume, global hard latches across incoming histories, run restoration, logging parity and native cold physical landing. Updated event/semantic integration assertions use physical-task schema8. The finite landing clock is bound before an unused suffix; owned future rows are removed through the existing truncation path.

Run the [new native driver and matched finite-task measurement](../research/anchor-feasibility/README.md) to a fresh directory. Their source-specific manifests and replay scope supersede older virtual-task timing as evidence for this feature.

[Runbook](RUNBOOK.md) supplies commands/environment. [File index](FILE_INDEX.md) lists every tracked test and fixture; [function index](FUNCTION_INDEX.md) indexes production definitions. Tests use `unittest`; many require explicit compiler/worker environment variables. Always report skips. No new test runner or formatting tool is required.

## When to run what

Every standalone workstream verifies in two tiers:

- **Each change:** only what the change can affect: the focused modules for the touched
  area (table below) and the test modules that import the touched files. Native core
  changes add the release build, that unit's corpus replay, `ctest` and the
  unit's live `tools.native_cpp verify-*` check on the release build; C++ changes add
  the UBSan build.
- **Milestones:** the full gate (rerun with `PKC_NATIVE_CORE` when native units are
  involved), live checks on both builds and any equal-work timing, once when a feature
  or migration step is complete (before its commit) and before every push.

## Choose tests by contract

| Area changed | Focused modules under `tests/` |
| --- | --- |
| Avoidance passages and encounters | `constraints/encounters_test.cpp` and `constraints/variants_test.cpp` (C++) |
| Cells and route regions | `spatial/cells_test.cpp`, `spatial/regions_test.cpp` (C++) |
| Schedule composition/full original state | `movement/ladder/transfers_test.cpp` (C++), `movement/units_test.cpp`, `movement/unit_generation_test.cpp` and `movement/normal_test.cpp` (C++), `scene/static_collision_test.cpp` (C++) |
| Reachability/scope/retention/persistent generation | `integration/orchestrator_continuation_test.cpp`, `reachability/screen_test.cpp` and `search/ordered_route_test.cpp` (C++) |
| Inner/terminal repair continuation | `search/repair_test.cpp` (C++) |
| Landings/run-off/normal obstacles | `constraints/contacts_test.cpp` (C++), `scene/route_test.cpp` (C++), `scene/normalize_test.cpp` (C++), `validation/numerical_test.cpp` (C++) |
| Stepping, ceilings, combinations | `movement/cases_test.cpp` (C++), `movement/generation_test.cpp` (C++), `movement/contact_combinations_test.cpp` and `scene/route_test.cpp` (C++) |
| Full acceptance | `search/ordered_route_test.cpp` and `validation/numerical_test.cpp` (C++) |
| Movement bridge: coefficients, scene checks, footprints, selection | `bridge/java_bridge_test.cpp` (C++, recorded Java replies), `test_python_compiler` (bridge selection; the coefficient-table check needs `PKC_RUN_TICKS_COMPILER`), `test_package_layout` |
| Existing ladders (movement level; the search-level tests wait for M6) | `scene/ladders_test.cpp`, `movement/ladder/*_test.cpp`, `movement/contacts_test.cpp` (C++) |
| C++ migration: native core, parity harness, pruning pilot | `ctest` (the parity checks against the [golden files](#golden-files)), `test_profiling`; rerun the gate modules with `PKC_NATIVE_CORE=build/native/cpp` to exercise the switched units; pilot: `tools.profiling.cpp_pruning tests --test-modules <modules>` |

The numerics tests are C++ (`native/cpp/tests/numerics/`: `model_test.cpp` for scalar equations, constraints, ladder and movement models, `constraints_test.cpp`, `continuation_test.cpp` for incumbents and inertia phases, `disk_test.cpp`, `post_alarm_test.cpp`, real-worker `solver_test.cpp`; `io/capture_test.cpp`), including the worker lifecycle, independent validation and failure handling `test_solver` covered. Reuse these instead of creating a second acceptance oracle.

Useful existing contracts in `integration/orchestrator_continuation_test.cpp` (C++): all swept acceleration directions remain in the envelope; required and unwanted interactions share one query; selected clips preserve feasible controls; complete scope cannot omit blocks; fall rejection needs required future contact; interrupted generation and screens resume without losing a choice.

## C++ tests

The solver's tests are moving from Python to C++ (`native/cpp/tests/`, GoogleTest fetched at configure time like
Clarabel.cpp, one `pkc_tests` binary). Every `tools.native_cpp build` variant builds them (`-DPKC_BUILD_TESTS=OFF`
skips them); run `ctest` in the release, `sanitize` (UBSan) and `address` (ASan) builds ([runbook](RUNBOOK.md)).

Porting a Python test file:

- One C++ file per source unit, at the unit's path: `src/search/comparison.cpp` is tested by
  `tests/search/comparison_test.cpp`. Python files that test one unit share its file. The suite is the Python class,
  the test the method without `test_`, in CamelCase.
- Port each test and each assertion one to one. `test::py_eq` is `assertEqual` (Python `==`: 1 equals 1.0, dict keys
  unordered; it names the first differing path). `py_truthy` is `assertTrue`, `ValueError` is `std::invalid_argument`,
  `TimeoutError` is `Timeout`. `test::json` writes a Python literal as JSON, keeping ints and floats apart;
  `test::fixture` reads `tests/fixtures/`.
- A `tests/support/` builder becomes a helper in the test file, named after the Python one. It moves to
  `native/cpp/tests/support/` once two files share it.
- Random property checks draw from `test::PyRandom` seeded like the Python test. It reproduces CPython's `random`
  (seeding, `random`, `uniform`, `randint`, `randrange`, `choice`, `shuffle`, `sample`), so the C++ test checks the
  samples the Python test checked; call it in the Python's order, never inside one function call's arguments (their
  order is unspecified). The standard library's distributions differ between libc++ and libstdc++: do not use them.
- A Python `subprocess.run(..., timeout=...)` becomes `test::run(program, arguments, timeout)`.
- A DFS test that stubs a leg, frame-end or decision-check solve sets `DfsHooks::solve_override` (`NodeHooks::solve_override`
  when it calls `evaluate_node` directly), which runs after the real gate preparation; only faked programs (a faked
  generator's, `DfsHooks::frame_source`, or a direct check's) get a faked preparation (`search/dfs_test.cpp`).
- Where the Python test passes a partial dict that the strict converters (`program_from_value`) reject, build the
  typed value with only the fields the contract reads (`search/bounds/remaining_test.cpp`).
- A test of a Python-only function with no native counterpart is not ported; list it for a decision (drop it, or port
  the function).
- A C++ failure where the Python test passes is a native divergence. Fix the native code to match Python, the oracle,
  in its own commit, or ask when the contract is unclear. Never change the expectation.
- Delete the Python file in the same commit, drop its module from `tools/native-suite.json` and mark its
  `tools/layout-migration.json` row `retired` (the layout check fails on a missing file).

### Golden files

Where a Python test compared the native core with the Python implementation (the former `test_native_core`), the C++ test
compares it with the Python oracle's recorded output instead. `python -m tools.goldens [SET ...]` runs both on the same
inputs, fails on the first difference and only then writes `tests/golden/native_core/<set>.json.gz`.

- Format: canonical JSON with `sourceRevision`, `recorder` and `golden`. A non-finite float is written as
  `{"$float": "inf"}` (`"-inf"`, `"nan"`).
- Fuzz inputs come from `splitmix`, which the C++ tests reimplement (`test::SplitMix`), so only outputs are stored.
- A solve report keeps every result field up to 64 KB of JSON; a larger field (the search state, the attempts) is
  stored as `{"$digest": ...}`, so a mismatch still names the field and a re-record stays small.
- C++ tests read a set with `test::golden("native_core/<set>")` and compare with `test::identical` (the canonical JSON
  the Python tests compared: int and float distinct, floats bit for bit).
- An intended native change that alters a set means re-recording it. While Python exists, the recorder still checks
  both implementations.
- The `java` set (`tests/golden/java/bridge.json.gz`) holds every message a gate run sends the Java bridge, with Java's
  reply, once per canonical request. It needs `PKC_RUN_TICKS_COMPILER`, runs the `tools/native-suite.json` modules in
  Python mode and checks each reply against the Python bridge and the native core before writing; an error matches
  on its text after Java's `java.lang.IllegalArgumentException: ` prefix. Rows where Java differs carry the refusal
  the other two share as `nativeError`: the table generator's legacy probes whose forward lies outside the bridge's
  accepted domain (Java answers; marked `outOfDomainForward`, counted in `outOfDomainForwards`) and the two invalid
  requests Java rejects at a later check (`JAVA_ONLY_ERRORS` in `tools/goldens.py`).
  `tests/bridge/java_bridge_test.cpp` checks the native counterpart of each message kind: coefficient requests against
  `compile_coefficients`, `sceneCheck` against `check_scene`, `footprints` and `standingFootprints` against
  `route_footprints` (the reply's `geometryModel` is a constant bridge label); an error row requires
  `std::invalid_argument` with that text.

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

## Recorded baseline and honest reporting

[Orchestrator results](../research/orchestrator-fixes/README.md) records: final focused numerical gate 94 passes; wider numerical src/parkour_solver discovery 450 tests, 449 passes and one baseline failure (~742s); fast discovery 451 tests with 89 skips and the same failure; IPOPT 54 tests with nine skips and executed tests passing. The broad numerical process preceded the final queue-copy regression; the focused gate covered that addition. These numbers describe the pre-DFS source; current validation is recorded in the DFS experiment results.

Known baseline: `LadderRegionTests.DISABLED_RepeatedLadderCeilingEventsRegenerateTheCompleteSchedule` (`movement/ladder/episodes_test.cpp`, C++), disabled because its Python original already failed, reproduced unchanged on clean `3082f8fc`. Report it explicitly if encountered. Do not suppress it or casually fix an unrelated ladder mechanism during the non-ladder work.

For new runs record source revision plus dirty diff, Python/runtime/compiler context, command, wall time, counts/skips/failures, full acceptance tier and limits. Increasing budgets is useful for accuracy, but is not a substitute for explaining an exclusion or generation defect. Unknown outcomes remain in the audit. Documentation changes need local navigation/inventory validation, not solver reruns.


DFS acceptance at `498c054c`: [results and logs](../research/dfs-interactions/README.md) record368/368 selected non-ladder numerical autonomy tests,54/54 IPOPT tests and25/25 post-logging repair/terminal tests passing. The previous broader466-test process exposed two grind/blip regressions, corrected by retaining named-probe uncertainty; both pass in the final non-ladder gate. The pre-existing ladder baseline remains. Current cold/resume reports reconcile14 worker calls, zero repeated completed requests and all independent witness replays. The final affected-scope pass intentionally excludes dedicated ladder/climbable/vine tests and is not an all-suite green claim.

## Generic event discovery

The new focused suites are `spatial/event_routes_test.cpp` and `constraints/variants_test.cpp` (C++, the latter from `test_interaction_normalization`). `test_event_routes` tested the generic event discovery the anchor adapter superseded and was dropped with deferred item N2; `test_guide_progress` and `test_event_search` tested the superseded event-guide adapter and were dropped with the Python suite's retirement (the one anchor test among them moved to `search/dfs_test.cpp`). They cover raw incidence/contact provenance, immutable content-checked snapshots, airborne attachment, conservative role/window proofs, interrupted preparation/closure/witness work, cyclic revisits and latent branches, finite local anchors and checked shortcuts, dynamic next goals, atomic pending-child ownership, explicit schema/settings rejection, and absence of inherited raw-cell filters. Pair them with `test_depth_first`, `integration/orchestrator_continuation_test.cpp` (C++), `search/repair_test.cpp` (C++) and `test_semantic_search`; supplied schema1/2 and archived cell-walk controls remain regression evidence.

[Event implementation evidence](../research/event-route-discovery/README.md) records the source-specific new native gate. `native_gate.py` uses the exact earlier47-module scope plus the five new suites, recording test/source hashes and exclusions. Run it only to a new report location when preserving an earlier result. Coverage has three fields: raw geometry admits the realized trace, semantic projection is represented, and useful compatible guides were materialized unseeded. None substitutes for cold discovery or native replay.

Final event-discovery source `08b00185`: [447 selected native tests](../research/event-route-discovery/native-forward-service-2026-11-03.json), zero failures/errors/skips,239.7s and sourceUnchanged=true. Final-source generic/control replays7/7; stored-Real11 automatic24/24 and supplied95/95 independent replays pass. [Manifest](../research/event-route-discovery/acceptance-manifest-2026-11-03.json) verifies matching runtime hashes and unchanged historical evidence. This does not include dedicated ladder modules or establish executable-angle/actual-world acceptance.
