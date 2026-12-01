# Search records: acceptance

Evidence from 2026-11-30 for the [search records](../../../docs/design/SEARCH_RECORDS.md), source revision `a69d2325`
(branch `feat/search-records` on `9d801aea`), release build, every case in work-only mode (`settings.work_only: true`
on copies of the cases).

Cases: the eight calibration cases `straight{2,4,6,8}-{anchored,open}` (copied from the learned-search branch's
`research/learned-search/calibration/`), `cases/real11/physical-anchors.json` and the same with
`anchorSearch.anchors: []`. `acceptance.sh CASES_DIR OUT_DIR` runs each with and without `--records`, compares the two
`pkc_report` outputs with `compare.py` (every differing path except wall-time fields) and runs
`python -B -m tools.profiling.records` on the records. `acceptance-summary.txt` is its output: on every case the
reports are identical apart from wall-time fields and the checker passes every frame (`checks/`).

`checks/real11-extended-anchors-64-calls.txt` is the checker on `cases/real11/extended-anchors.json` (work-only,
`--max-solver-calls 64`, 9 s; records on and off identical as well), the one case whose frame 3 screens, rejects and
holds. Its frame 3 splits the gap between `generated` and accepted plus excluded exactly:

| Records (frame 3) | Count | Counter |
| --- | --- | --- |
| main-expansion candidates: 139 queued, 12 held same-face, 293 screened, 12 policy-rejected | 456 | `generated` 456 |
| accepted: 151 from the main expansion, 16 queued and 4 held side variants from the minimum-run search | 171 | `seen` 171 |
| screened 293 + 61 (minimum runs), policy-rejected 12 | 366 | `exclusions` 366 |
| minimum-run run-tick bases (in neither) | 41 | |

Accepted plus excluded is 537, which exceeds `generated` by the 81 minimum-run candidates (61 screened, 16 queued,
4 held) that `generated` does not count.

The full work-only run of the same case (`checks/real11-extended-anchors.txt`, 1,024 solver calls, ending at
`numerical_call_limit`: 151 s with records, 149 s without) gives identical reports with records on and off and passes
the checker on every frame. Its frame 3, the handoff's count case (the 2026-11-24 timed run at an older revision
reported `generated` 3,183 there), splits the same way:

| Records (frame 3) | Count | Counter |
| --- | --- | --- |
| main-expansion candidates: 1,836 queued, 145 held same-face, 18 held side variants, 2,363 screened, 79 policy-rejected | 4,441 | `generated` 4,441 |
| accepted: 1,999 from the main expansion, 260 queued and 40 held side variants from the minimum-run search | 2,299 | `seen` 2,299 |
| screened 2,363 + 712 (minimum runs), policy-rejected 79 | 3,154 | `exclusions` 3,154 |
| minimum-run run-tick bases (in neither) | 230 | |

Accepted plus excluded is 5,453, which exceeds `generated` by the 1,012 minimum-run candidates `generated` does not
count. The frame solved 393 nodes and expanded 344; 1,717 programs were still pending when the call limit ended it.

Tests at `a69d2325`: `ctest` 680/680 in the release, UBSan and ASan trees. One UBSan suite run failed
`SteppingNumericalTests.FreshOriginalStateSolvesForEveryCase` once under `-j2`; it passed three runs alone and the
whole UBSan suite again.
