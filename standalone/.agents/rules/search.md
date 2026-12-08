---
trigger: model_decision
description: "Anchor DFS, candidate comparison, objective, and re-solve contracts; read before working in native/cpp/src/search/ or native/cpp/include/pkc/search/."
---
Search code contracts. Read the linked section before changing or reasoning about the behavior.

- Owning docs per directory: the code-to-doc table in `AGENTS.md`.
- Every node and leg solve maximizes **position** along a guide direction at the program's last tick; no solve
  optimizes speed, and a witness's velocity is the kept witness's, not an optimized speed: `docs/design/SEARCH_OBJECTIVE.md#contract`.
- Candidates are compared by ticks, then jump and run (air in a turnaround) counts, then the objective; there is no
  position, velocity or speed guard: `docs/design/TIME_PROGRESS_FRONTIER.md#contract`.
- `decisionPoint`/`decisionVelocity` are a validated witness's state at `decisionPointTick`, not the decision
  objective's aim point: `docs/design/ANCHOR_POLICY_DECISIONS.md#decision-point-and-velocity`.
- An infeasible verdict rejects only the exact solved node; unknown outcomes are infeasible and never retried; a
  deadline or cancellation resets the in-progress work: `docs/DECISIONS_AND_PLANS.md`.
- Every chosen witness is re-solved at full strength before the search commits to it; incumbents are only those
  answers: `docs/ANCHOR_SEARCH_EXECUTION_REFERENCE.md#contract`.
- Search records never change the search, and their values come from where the search computed them:
  `docs/design/SEARCH_RECORDS.md#contract`.
