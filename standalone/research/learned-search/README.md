# Learned search: map generation

C++ tools that generate solvable parkour maps as standalone cases, as training data for a
learned search policy. Built on the native core (`native/cpp`), whose CMake project it
includes, so `pkc_core` compiles with its own flags.

`make_case` writes a case in the `cases/real11/physical-anchors.json` format. A case's
geometry, endpoints, anchors, initial state, objective, movement types, time and solver-call
budget come from the caller; every other field is Real11's, so generated maps solve under the
same policy. Numbers keep their int or float kind (`pkc::Num`), because request digests
distinguish `1` from `1.0`.

## Build and test

From `standalone/`, with the environment from the [runbook](../../docs/RUNBOOK.md) (the native
core's configure needs its Python, pybind11, casadi and cargo):

```sh
cmake -S research/learned-search -B build/learned-search -DPython_EXECUTABLE="$PWD/../.venv-guidance/bin/python"
cmake --build build/learned-search --target make_case_test -j 6
ctest --test-dir build/learned-search --output-on-failure
```

`make_case_test` rebuilds Real11 and every file in `calibration/` and compares them with the
files field for field (provenance excluded).

## Calibration cases

`calibration/straight{2,4,6,8}-{anchored,open}.json`: straight +Z courses of full 1x1x1
blocks with gaps alternating 2 and 3, start on `b1`, landing on the last block. "anchored"
declares every block between start and goal; "open" declares none. On 2026-11-23 at
`5cb0d44f` (Python mode, `tools.profiling.run`, 60 s and 300 s) every case ended `exhausted`
with replays passing; anchored and open found the same ticks with the same solver calls (12,
36, 60 and 84 ticks; 1, 3, 6 and 9 calls), the slowest search took 2.41 s. Real11
`physical-anchors.json` with and without its anchors also matched: 64 ticks, 39 calls.
