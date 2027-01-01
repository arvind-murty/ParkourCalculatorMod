# Standalone runbook

Use the session's physical checkout. From `standalone/`, `pwd -P` and
`git rev-parse --show-toplevel` identify it; do not change checkout based on an old
handoff path. Java build/export commands below explicitly run from the repository root.

## Build

The solver builds with CMake 3.18+, a C++17 compiler, cargo, SQLite and zlib. The first configure fetches
Clarabel.cpp v0.11.1 (the crates pinned by `native/cpp/third_party/clarabel/Cargo.lock`), GoogleTest v1.15.2 and,
on macOS arm64, casadi 3.8.1 for the IPOPT worker; elsewhere pass `-DPKC_CASADI_ROOT=<casadi directory>` (the one
holding `cmake/casadi-config.cmake`). Three build trees are in use: release, undefined-behavior sanitizer (trap
mode, `-DPKC_SANITIZE=ON`) and AddressSanitizer:

```sh
cmake -S native/cpp -B build/native/cpp
cmake -S native/cpp -B build/native/cpp-sanitize -DPKC_SANITIZE=ON
cmake -S native/cpp -B build/native/cpp-address -DCMAKE_BUILD_TYPE=Debug \
  -DCMAKE_CXX_FLAGS='-fsanitize=address -fno-omit-frame-pointer' -DCMAKE_EXE_LINKER_FLAGS=-fsanitize=address
cmake --build build/native/cpp -j2
```

`python -m tools.native_cpp build [--variant sanitize|address] [--output DIR]` configures and builds one of them
and records the build's provenance. Each build tree holds `pkc_solve`, `pkc_ipopt`, `pkc_report` and
`pkc_numerics_worker`; the first two run the worker from their own directory.

## Probes: an experiment against the solver

`tools/probe.py` runs C++ of your own against the solver, and beside it against a solver with some sources changed, without
touching the tree:

```sh
python -m tools.probe start NAME [--change src/FILE.cpp]...
python -m tools.probe run NAME [--test tests/FILE_test.cpp]... [--reach src/FILE.cpp:FIRST-LAST] [--seconds 30] [-- ARGUMENT...]
```

`start` makes `build/probes/NAME`, with a copy to edit of each source named; write `probe.cpp` there, a GoogleTest file or one
with its own `main`. `run` brings the release build's solver up to date with the tree, compiles the probe (and the existing
tests named with `--test`) with the test binary's flags, and runs it as `as-is` and, with copies, as `changed`. Each one's whole
output goes to a file of its own there, and `changes.diff` holds what the copies change. `--reach` shows how often each of those
lines, and each side of their conditions, ran in `as-is`. Headers can't be changed this way: the whole library is compiled
with them. Delete the folder when done.

## Java movement compiler, only for table regeneration and replay/export

From the repository root, build the standalone compiler adapters using current
checked-in core/Forge sources. This does not launch Minecraft or run mod tests:

```sh
./gradlew --configure-on-demand \
  -Dorg.gradle.java.home=/Library/Java/JavaVirtualMachines/jdk-21.jdk/Contents/Home \
  -I standalone/native/gradle/compiler.gradle -I standalone/native/gradle/export.gradle \
  :core:prepareRunTicksCompiler :core:compileStandaloneIpoptExport
```

The JDK path is machine-specific. Outputs live under `standalone/build/native/`;
`compiler.json` embeds a machine-specific classpath and is ignored. The compiler
sources and the table generator live under `native/java/`; [mod references](MOD_REFERENCES.md) identifies reused APIs.

After changing a Java source listed at the top of
[the generated coefficient tables](../native/cpp/src/coefficient_tables.inc), regenerate them from the repository
root with `generateCoefficientTables` (`native/java/autonomy/GenerateCoefficientTables.java`) and rebuild.
`--check` fails when the checked-in file differs, including a listed source's SHA-256; `--output PATH` writes or
checks another path. The generator runs the compiler under the Gradle JVM, so byte identity assumes the same JDK as
`compiler.json`:

```sh
./gradlew --configure-on-demand --max-workers=2 \
  -Dorg.gradle.java.home=/Library/Java/JavaVirtualMachines/jdk-21.jdk/Contents/Home \
  -I standalone/native/gradle/compiler.gradle :core:generateCoefficientTables [--args='--check']
```

## Tests and layout checks

Run the suite in each build tree ([testing](TESTING.md)):

```sh
ctest --test-dir build/native/cpp --output-on-failure  # likewise build/native/cpp-sanitize, build/native/cpp-address
python -m tools.validate_layout
python -m tools.check_docs
```

A new program field fails the typed conversion by name, so add it to
`native/cpp/include/pkc/program.hpp` in the same change.

## Run a solve and report it

Run a solve into a new directory. `tools.profiling.run` launches `pkc_solve`, records provenance and resource use,
and writes `report.md` (the readable per-route report) next to `routes.json`, `nodes.json`, `summary.json` and the
saved `report.json.gz`:

```sh
python -B -m tools.profiling.run \
  --input cases/real11/physical-anchors.json --output runs/<new-name> --seconds 300
```

Regenerate `report.md`, `routes.json` and `nodes.json` for a finished run, or write them for any saved report:

```sh
python -B -m tools.profiling.trace runs/<run-name>
python -B -m tools.profiling.trace /path/to/report.json.gz --output /path/to/dir
```

Add `--search backward` to solve from the goal back ([backward search](design/BACKWARD_SEARCH.md)); it takes `--seconds` and
`--max-solver-calls` but none of the options below.

Add `--records` to also write the [search records](design/SEARCH_RECORDS.md) of every checked candidate to
`records.jsonl`, and check them against the run with `python -B -m tools.profiling.records RUN/records.jsonl
RUN/report.json.gz`. Add `--debug` for the [debug events](design/SEARCH_RECORDS.md#debug-events) too (every repair
solve's trajectory, clips, climbs, walks, decisions and encounter options; p3a1/i78 writes 10.4 MB of records
instead of 4.0 MB), and read
them with `python -B -m tools.profiling.debug RUN/records.jsonl --node <prefix> --kind solve confirmation`.

`pkc_solve` itself reads a case file and writes a checkpoint report; `--resume` continues one saved with
`--save-progress`. `--seconds` and `--max-solver-calls` override the case's settings (a `work_only` case ignores `--seconds` as it
ignores its own `seconds`). `pkc_report` prints a saved report as JSON.

```sh
build/native/cpp/pkc_solve --input cases/real11/physical-anchors.json --output /path/to/report.json.gz \
  [--resume /path/to/earlier.json.gz] [--save-progress] [--seconds S] [--max-solver-calls N] \
  [--records /path/to/records.jsonl [--debug]]
build/native/cpp/pkc_solve --search backward --input CASE.json --output /path/to/report.json.gz [--seconds S] [--max-solver-calls N] \
  [--no-wall-hits] [--no-weaker-presses]  # docs/design/BACKWARD_SEARCH.md#planned-wall-hits and #weaker-presses
build/native/cpp/pkc_report /path/to/report.json.gz [--output /path/to/report.json]
```

A trace has no request numbers or IPOPT statuses per request. [Results and debugging](RESULTS_AND_DEBUGGING.md#solve-reports)
explains every output. `runs/` is ignored by git; copy evidence worth keeping
into `research/` with its provenance.

## Current physical-anchor solve, profile and resume

[Execution reference](ANCHOR_SEARCH_EXECUTION_REFERENCE.md) describes current
combinations, pruning, bounds and dispatch. The curated Real11 case declares
finite physical B7 and anchors, with initial preparation selected by the orchestrator
without a first-jump whitelist; its origins and domain change are in
[cases/real11](../cases/real11/README.md). Run from `standalone/`:

```sh
build/native/cpp/pkc_solve \
  --input cases/real11/physical-anchors.json --output runs/real11-new.json.gz --save-progress
build/native/cpp/pkc_solve \
  --input cases/real11/physical-anchors.json --resume runs/real11-new.json.gz \
  --output runs/real11-resumed-new.json.gz
python -B -m tools.profiling.run \
  --input cases/real11/physical-anchors.json --output runs/real11-profile-new --seconds 300
```

`pkc_solve` always saves the final report. Only a run with `--save-progress`, which also saves during the run, can be
resumed; it makes a long solve many times slower ([performance](PERFORMANCE.md#current-measurements)). No archived facings or trajectories are
seeded into a cold run.

`seconds` limits the whole session and `candidate_seconds` each numerical request. `max_solver_calls`
(`--max-solver-calls`) also stops the session after that many solver calls; without it a run has no such limit. The case
setting `post_alarm`
(`pipeline`, the default, or `ipopt`) chooses how alarmed relaxed optima are
answered ([post-alarm pipeline](reference/NUMERICAL_SOLVER.md#post-alarm-pipeline));
it is part of the run identity.

The case setting `work_only` (default `false`) makes a run's outcome independent of machine load: with
`true`, `seconds` and `candidate_seconds` are still checked but set no deadline, and every time limit under them
is lifted: the IPOPT wall limit (the request then carries
`"seconds": null`), the post-alarm pipeline's deadline, the frame-end re-solve's 600 s and the witness replay's 5 s
compile and scene-check budgets. The work limits stay:
`max_solver_calls` when given, the tick solver's 60 rounds and IPOPT's
`maxIterations`, so a run takes as long as they allow; cancel it to stop it sooner. Timing fields still report
wall time, so compare outcomes without them. The mode is process-wide while a run executes, because the frame-end
re-solve and the witness replay read it where they set their limits; it is not part of the run identity, so
a checkpoint resumes in either mode. Retired settings (`kRetiredSettings` in
`native/cpp/src/search/application.cpp`, such as `max_candidates`) and request fields (`kRetired` and `kRetiredSearch` in
`native/cpp/src/scene/normalize.cpp`, such as `maxPrefixes`) are dropped, so older case files still load. Changing
budgets does not change physical model identities or invalidate compatible checkpoints; it can change work reached
before timeout.

Avoidance uses the same global budgets; it has no local repair or passage caps
([avoidance contract](design/AVOIDANCE_PASSAGES.md)).

`--resume` restores saved search state only when its exact context matches.
Solver policy changes require their usual compatibility checks. Each re-solve
starts at the original state with earlier facings free. Inspect `resume` metadata
before claiming exact continuation. Cancellation preserves partial work; timeouts
and caps do not certify infeasibility or optimality.

Reports can be shared-store manifests with paired `.store.sqlite3` files. Keep
both together and read them with `pkc_report`.

Do not treat raw gzip JSON as a fully expanded shared-store report. Write new
experiments to fresh output paths; preserve dated evidence and source hashes.

## Fixed movement prefix with free continuous facings

A case's `settings.initial_programs` starts movement generation after a supplied original-state program. The [longer Real11 experiment](../research/real11-long-solve/README.md)
uses a validated initial-0 root through B5@55. The next unmet anchors are B7/B20,
then terminal B22. Its first55 input/contact decisions are fixed; all facings
remain variables in each original-state continuous solve. Warm yaw values are
initial guesses, not equalities. Preserve actual physical rows and phase/clock
metadata, strip stale node/repair/comparison state, and validate the root against
the new full scene. This is a seeded new task, not an exact old-task resume.

`pkc_solve` and `tools.profiling.run` can consume that experiment fixture, with the usual matching-context resume. A different geometry/task/root requires a new search context.

## Fixed numerical problem and replay/export

This optimizes facings for a captured fixed-input problem:

```sh
build/native/cpp/pkc_ipopt --input tests/fixtures/numerics/real11-200.json.gz \
  --seconds 10 --output runs/fixed-ipopt-new.json
```

See the [numerical reference](reference/NUMERICAL_SOLVER.md) for formats, options, capture export and exit codes.
Captured fixtures keep their original inertia/contact settings; decision search uses the vertical threshold 0.005 and no horizontal one.

The [replay contract](reference/REPLAY.md) supplies the full Gradle command and
TAS/export validation. The adapter is `standalone/native/gradle/export.gradle`. Use the validated problem/result, effective
input template and supplied scene. A current validated replay report establishes
local replay acceptance. Scene/numerical validity does not establish undeclared
actual-world geometry validity.

## Research evidence

[research/README.md](../research/README.md) explains the preserved bundles. Their scripts and READMEs keep the
commands of their recorded revision; reproduce them in a checkout at that revision. Use the tools above for the
current code.
