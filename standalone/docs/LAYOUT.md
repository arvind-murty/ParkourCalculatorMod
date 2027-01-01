# Standalone ownership and source layout

| Root | Contents and dependency direction |
| --- | --- |
| `native/cpp/` | The solver (CMake, C++17). `include/pkc/` holds the public headers and `src/` their implementation, one directory per responsibility (below). It builds the `pkc_core` library and the executables `pkc_solve` (one task's anchor search, its report a checkpoint store), `pkc_ipopt` (one fixed numerical problem), `pkc_report` (a saved report as JSON) and `pkc_numerics_worker` (the IPOPT worker, linked against casadi's C++ library). `third_party/clarabel/Cargo.lock` pins Clarabel's crates. |
| `native/cpp/tests/` | The GoogleTest suite, one test file per source unit under the same path, plus `support/` builders. `ctest` runs it ([testing](TESTING.md)). `pkc_backward_courses` is a program apart from it, for [more courses](TESTING.md#many-courses) than it has time for. |
| `tests/fixtures/` | The test data the C++ suite reads: scenes, saved candidates and requests, and whole-unit [expected outputs](TESTING.md#expected-output-fixtures). |
| `cases/` | Curated runnable user tasks. Real11 physical anchors are a maintained derived input; its README records domain/configuration changes. |
| `native/java/`, `native/gradle/` | The Java movement compiler adapters and their Gradle build/export/replay tasks. They reuse the mod's physics. The solver needs none of them at run time: they generate `native/cpp/src/coefficient_tables.inc`, are the reference for movement coefficients, and own executable replay/export. |
| `tools/` | Developer scripts in Python: `profiling/run.py`, `profiling/trace.py`, `profiling/backward.py`, `profiling/records.py` and `profiling/debug.py` (run `pkc_solve`, trace a finished solve, report a backward one, check its search records, read its debug events), the documentation index and link check, the evidence-preservation check, the build wrapper `native_cpp.py`, the geometry bounds report (deferred item T1), and `git-hooks/`, the [pre-push check](AGENT_SETUP.md#branches-and-worktrees) of the changelog. Tools talk to the solver through its executables and files only. |
| `docs/` | The current solver only: contracts, commands and status, with no history. `docs/design/` holds the design contracts, `docs/reference/` the detailed reusable references. |
| `research/` | Dated evidence: experiment drivers and results, immutable evidence bundles, plan records (`design-plans/`), literature write-ups (`literature/`) and design records of removed code. |
| `build/native/` | Ignored build trees (`cpp`, `cpp-sanitize`, `cpp-address`) and machine-specific compiler configuration. |
| `runs/` | Ignored local runs. |

Source directories follow responsibilities: `scene` (geometry, normalization, objectives, routes and schedules,
scene checks, ladder columns), `movement` (contact events, units, ladders, generators, vertical traces and the transfer table), `spatial`
(the face table, reach tables, planar covers, box helpers, passages), `constraints` (encounters, avoidance alternatives, contacts),
`reachability` (the interaction gate, screens), `heuristics` (the search's pure
heading judges: backward moves, the launch-face fit, the forward side; where a stepping case puts the player; and
the natural-fit test), `numerics` (request checks, the disk relaxation and
its solvers, the continuation, the relaxed dispatch and the IPOPT driver), `search` (the anchor DFS, its frontier, node
solves, repair loop, comparison, goals, bounds and anchor policy, and the solve entry `search/application.hpp`),
`validation` (numerical and vertical replays), `io` (the checkpoint store, its object encoding and the search saver),
`frame` (for the learned search: the guide points a solved witness binds, how moves are named and which face a program stands on, and the held strats a frame tries before a hard jump) and `observability`. Root files hold the shared pieces: the JSON value and canonical form, typed programs
(`program.hpp`), vertical physics, interval envelopes, the coefficient compiler, the gate's model preparation and
the work budget. Shared helpers have one
implementation. [Code map](CODE_MAP.md) lists each file.

## Entry points

`pkc_solve --input CASE.json --output REPORT.json.gz [--resume REPORT] [--save-progress] [--seconds S]
[--max-solver-calls N] [--records RECORDS.jsonl [--debug]] [--search forward|backward]` runs a task; `pkc_ipopt` solves one fixed numerical problem. Both find the IPOPT worker beside
themselves. See the [runbook](RUNBOOK.md) for inputs, resume and the sanitizer builds. Nothing depends on the
working directory; tasks and outputs are explicit paths.

## Boundary rules

1. Search composes movement, spatial, constraint, reachability and numerical services; only `search/`,
   `observability/` and the executables include search headers. The IPOPT worker is a separate process that the
   numerical driver talks to over a JSON-lines protocol on its stdin and stdout.
2. The solver never locates Real11 or a benchmark itself; tasks are passed in.
3. Compatibility code is a supported older strategy or format, kept tested and using the shared physical, model and
   policy helpers.
4. Historical evidence stays immutable: keep manifest and SQLite pairs together and never rewrite recorded paths,
   hashes or results to look current.

## Evidence and reproduction

[tools/layout-migration.json](../tools/layout-migration.json) maps the original evidence paths to their destinations
and stores their original SHA-256 values; `python -m tools.validate_layout` checks the protected files' hashes. The
[extraction catalog](../tools/layout-extractions.json) records later symbol owners.

Frozen scripts and readmes describe their recorded revision. Reproduce them in a separate checkout at that revision;
their relative and source paths are historical. The [research guide](../research/README.md) and runbook provide
maintained replacements. A report manifest and its `.store.sqlite3` companion must move together; `pkc_report`
reads them. Do not rewrite old provenance to resemble the current checkout.

Regenerate navigation with `python -m tools.docs_index` from `standalone/`.
