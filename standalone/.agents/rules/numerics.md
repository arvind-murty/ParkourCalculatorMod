---
trigger: model_decision
description: "Numerical solver and scalar replay contracts; read before working in native/cpp/src/numerics/, native/cpp/include/pkc/numerics/, native/cpp/src/validation/, or native/cpp/include/pkc/validation/."
---
Numerical solver contracts: `docs/reference/NUMERICAL_SOLVER.md#contract`. Read it before changing a solve.

- The Clarabel disk relaxation (`|a| <= magnitude`) is a relaxation: its infeasible verdict excludes the full
  request, but a relaxed point is not a full-strength witness. A jump tick more than 10% short alarms the point.
- Clarabel never leaves a request undecided: `Solved`/`AlmostSolved` is feasible, a limit is retried once, everything
  else is infeasible.
- The parent validator replays every returned witness; never trust returned positions or success flags.
- The objective type defaults to `POSITION`: solves maximize position, not speed
  (`docs/design/SEARCH_OBJECTIVE.md#contract`).
- One solver margin and one replay tolerance, both 1e-4 (`kSolverMargin`, `kReplayTolerance` in
  `native/cpp/src/schema.hpp`), with no per-scene knob.
- IPOPT is a local optimizer: neither backend certifies global optimality or infeasibility.
