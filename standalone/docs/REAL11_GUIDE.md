# Real11 guide

Real11 is the Linkcraft course the solver is benchmarked on. Its cases live in [`cases/real11/`](../cases/real11/README.md),
which also records their provenance and domain changes.

## Cases

| Case | Task |
| --- | --- |
| [`physical-anchors.json`](../cases/real11/physical-anchors.json) | Anchors B2/B3/B4/B5, then land on the finite B7 `[729,0,-1095,730,7,-1093]`: fewest ticks, then maximum Z. Guide point `(729.5,7,-1093)`, not a center cap. No first-jump whitelist. Normal, stepping and ceiling movement. |
| [`extended-anchors.json`](../cases/real11/extended-anchors.json) | The longer course: anchors B2/B3/B4/B5/B7/B20, terminal B22, with unit B6 and B7 ([extended geometry](REAL11_EXTENDED_GEOMETRY.md)). |
| [`extended-geometry.json`](../cases/real11/extended-geometry.json) | Geometry only, not a runnable task. |

The task rules (required anchors, no virtual or X<729.7 rows) are in [decisions](DECISIONS_AND_PLANS.md); current
solve times are in [performance](PERFORMANCE.md#current-measurements). Both cases still carry retired settings
(`beam_width`, `spatial_*`, `score_*`), which the solve entry drops.

## Answering a question about a Real11 solve

Run the solve or regenerate its report with the [solve report commands](RUNBOOK.md#run-a-solve-and-report-it) and
answer from the report ([results and debugging](RESULTS_AND_DEBUGGING.md)). A timed control does not establish global
minimum T or Z, or executable replay in the real world.

Dated Real11 evidence (earlier tasks, candidate audits, call ledgers, the question-to-evidence map) is in the
[evidence guide](../research/real11-evidence/EVIDENCE_GUIDE.md).
