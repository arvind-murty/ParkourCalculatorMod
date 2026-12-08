---
trigger: model_decision
description: "Rules for reading search outputs and treating research/ as dated evidence; read before working in research/ or tools/profiling/."
---
Research and profiling code reads the search; it never re-derives it.

- Read every quantity the search produces from its outputs: the report (`pkc_report`, `docs/RESULTS_AND_DEBUGGING.md`)
  and the `--records` stream (`docs/design/SEARCH_RECORDS.md`). Never recompute targets, generated moves, fates,
  objectives or speeds with your own approximation.
- Before building on a search concept, read its contract and cite it: node objective
  (`docs/design/SEARCH_OBJECTIVE.md#contract`), decision point and velocity
  (`docs/design/ANCHOR_POLICY_DECISIONS.md#decision-point-and-velocity`), candidate comparison
  (`docs/design/TIME_PROGRESS_FRONTIER.md#contract`), guide plan (`searchState.guidePlan` of the case's own run).
- A node witness's velocity (`decisionVelocity`) is the velocity of the witness the search keeps: read it from the
  search's outputs. It is not the program's fastest possible speed (no solve optimizes speed), and the search has no
  speed-based retention.
- Check a new quantity on one case against the search's recorded value before running full jobs.
- Files under `research/` are dated evidence: their commands and paths refer to their recorded revision, and they are
  never the current contract. Write new runs to new output paths.
