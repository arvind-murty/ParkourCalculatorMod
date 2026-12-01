# Standalone parkour solver

The solver is C++ under [`native/cpp`](native/cpp): the core library, the `pkc_solve`, `pkc_ipopt` and
`pkc_report` executables, the IPOPT worker and the GoogleTest suite. Tests' fixtures, research, the Java movement compiler
adapters and developer tools have separate roots. The [layout guide](docs/LAYOUT.md) explains ownership.

From `standalone/`, build and test (CMake 3.18+, a C++17 compiler, cargo for Clarabel, SQLite and zlib; on macOS
arm64 CMake fetches casadi, elsewhere set `PKC_CASADI_ROOT`):

```sh
cmake -S native/cpp -B build/native/cpp
cmake --build build/native/cpp -j2
ctest --test-dir build/native/cpp
build/native/cpp/pkc_solve --input cases/real11/physical-anchors.json --output /path/to/report.json.gz
```

The [runbook](docs/RUNBOOK.md) covers the sanitizer builds, resuming, replay and export. The Java movement compiler
is the reference for movement coefficients and owns replay/export.

| Need | Read |
| --- | --- |
| Current search behavior, status and focus areas | [Current state](docs/CURRENT_STATE.md) |
| Where solver time goes | [Performance](docs/PERFORMANCE.md) |
| Generated combinations, pruning and solver dispatch | [Execution reference](docs/ANCHOR_SEARCH_EXECUTION_REFERENCE.md) |
| Real11 evidence and questions | [Real11 guide](docs/REAL11_GUIDE.md) |
| Module ownership and execution | [Architecture](docs/ARCHITECTURE.md), [code map](docs/CODE_MAP.md) |
| Test, solve, resume, replay/export | [Runbook](docs/RUNBOOK.md), [testing](docs/TESTING.md) |
| Plans, deferred work and preserved research | [Decisions](docs/DECISIONS_AND_PLANS.md), [deferred-work register](docs/DEFERRED_WORK.md), [documentation index](docs/DOC_INDEX.md), [research guide](research/README.md) |

Detailed contracts are in the
[numerical reference](docs/reference/NUMERICAL_SOLVER.md),
[mod references](docs/MOD_REFERENCES.md) and
[replay reference](docs/reference/REPLAY.md). Start agent work at [AGENTS.md](AGENTS.md).
