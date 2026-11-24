# Learned search: map generation

C++ tools that generate solvable parkour maps as standalone cases, as training data for a
learned search policy. Built on the native core (`native/cpp`), whose CMake project it
includes, so `pkc_core` compiles with its own flags.

`make_case` writes a case in the `cases/real11/physical-anchors.json` format. A case's
geometry, endpoints, anchors, initial state, objective, movement types, time and solver-call
budget come from the caller; every other field is Real11's, so generated maps solve under the
same policy. Numbers keep their int or float kind (`pkc::Num`), because request digests
distinguish `1` from `1.0`.

## Infinite Parkour tier

`ip_generate --seed N --out DIR --standalone DIR --python PATH` builds one full-block course.
Hops follow IP-Reborn at `32de1930` (`src/main/resources/generation.yml`, distance weights
{1: 10, 2: 55, 3: 34, 4: 1}, height weights {+1: 20, 0: 65, -1: 10, -2: 5};
`generator/ParkourGenerator.selectNext` and `JumpOffsetGenerator`: an upward hop shortens its
distance by its height, sideways offset from the per-(height, distance) table with normal weights,
sd 1). Our additions: block lengths 1 to 5 along the heading (run-up), a 90 degree turn with
probability 0.1, and a headroom collision check. Course length is drawn from 3 to 10 blocks.

Each hop is accepted when the anchored solve of the course so far (every block between start and
the new block anchored, 30 s, normal movement only) finds a route that passes its replay; a hop is
redrawn up to 8 times, then the course ends. Solves run as `tools.profiling.run` subprocesses with the
native core. Per seed the output holds `map.json` (anchored), `map-open.json` (no anchors),
`proposals.jsonl` (every draw and its solve outcome) and `solves/`. A seed regenerates the same
bytes as long as each solve's outcome does.

`ip_batch.sh OUT FIRST LAST [JOBS] [ORACLE_SECONDS]` generates a seed range in parallel, runs the
unanchored oracle on every `map-open.json` one at a time, and writes `report.md` with
`ip_report.py`.

### Results: seeds 1 to 50

[results/ip-seeds-1-50.md](results/ip-seeds-1-50.md), generated 2026-11-23 at `1b964199` plus the
uncommitted generator (native core, 3 parallel jobs; oracle 30 s, one at a time). All 50 maps
complete (3 to 10 blocks); all 293 proposed hops were accepted on their first solve, no collisions,
so this tier is easy for the solver. A second generation of all 50 seeds gave identical
`map.json`, `map-open.json` and `proposals.jsonl` bytes. Unanchored oracle: 47 `exhausted`,
3 `deadline`; 44 found a route (30 with the witness's ticks, 11 with fewer ticks than the anchored witness, 3
slower: seeds 4, 28, 43); 6 found none although the anchored witness exists, 4 of them
`exhausted` (seeds 1, 38, 39, 42) and 2 at the deadline (44, 50). On seed 1 every one of the 136
solved nodes lands on B1 or B2 (repeated hops along B2 up to depth 16, 16
`mandatory_contacts_after_horizon` prunes) and none reaches B3. So an unanchored `exhausted` run
is not evidence that no route exists.

## Build and test

From `standalone/`, with the environment from the [runbook](../../docs/RUNBOOK.md) (the native
core's configure needs its Python, pybind11, casadi and cargo):

```sh
cmake -S research/learned-search -B build/learned-search -DPython_EXECUTABLE="$PWD/../.venv-guidance/bin/python"
cmake --build build/learned-search -j 6
ctest --test-dir build/learned-search --output-on-failure
```

`make_case_test` rebuilds Real11 and every file in `calibration/` and compares them with the
files field for field (provenance excluded). `ip_generator_test` checks hop placement, the
collision check and seed repeatability.

## Calibration cases

`calibration/straight{2,4,6,8}-{anchored,open}.json`: straight +Z courses of full 1x1x1
blocks with gaps alternating 2 and 3, start on `b1`, landing on the last block. "anchored"
declares every block between start and goal; "open" declares none. On 2026-11-23 at
`5cb0d44f` (Python mode, `tools.profiling.run`, 60 s and 300 s) every case ended `exhausted`
with replays passing; anchored and open found the same ticks with the same solver calls (12,
36, 60 and 84 ticks; 1, 3, 6 and 9 calls), the slowest search took 2.41 s. Real11
`physical-anchors.json` with and without its anchors also matched: 64 ticks, 39 calls.
