# Load-sensitive tests (register item P17)

Which C++ tests let wall time decide their outcome, and whether the work-only test convention
([testing](../../docs/TESTING.md#writing-tests)) removes that. Measured 2026-11-30 on macOS arm64 (8 cores, shared with
other agents' builds).

## Builds

- **Baseline:** `pkc_tests` of the release tree at `9d801aea` (origin/main), placed at
  `build/native/cpp/tests/pkc_tests.baseline` so that it finds the IPOPT worker at `../pkc_numerics_worker`. A copy
  elsewhere skips every worker test ("No pkc_numerics_worker"), so its passes prove nothing.
- **Fixed:** the release tree of the commit that adds this directory (test changes only; the solver library and worker
  are the baseline's).

## Method

Ordinary load did not reproduce the failure: on the baseline, 1 of 13 parallel `ctest -j3` runs (load 6 to 9) failed
`SteppingNumericalTests.FreshOriginalStateSolvesForEveryCase` and `...ZFacingCornerControlsDoNotInheritXFacingVerticalCancellation`
together, and the other 12 passed. Both took about 1 s longer than alone, one 1 s request budget. A machine stall does
reproduce it: [stall.py](stall.py) runs one test and pauses it and its child processes (SIGSTOP) for `STALL` seconds
after every `RUN` seconds of running. [stall_sweep.sh](stall_sweep.sh) runs every enabled test that way, 16 at a time,
with `RUN` 0.03. Limits: a grandchild (the IPOPT worker that `pkc_solve` starts) keeps running; a stall only trips
budgets shorter than it.

```sh
STALL=3.5 research/load-sensitive-tests/stall_sweep.sh build/native/cpp/tests/pkc_tests OUTDIR 16 [TESTLIST]
```

## Results

| Run | Tests | Baseline failures | Fixed failures |
| --- | --- | --- | --- |
| Stall 1.5 s, the two stepping tests, 2 runs each | 2 | 4 of 4 runs, `time_limit` | 0 of 4 |
| Stall 1.5 s, [converted suites](results/converted-suites.txt) | 91 | [5](results/sweep-baseline-failed.txt) | |
| Stall 3.5 s, converted suites | 91 | [10](results/sweep35-baseline-failed.txt) | |
| Stall 3.5 s, whole suite | 678 | [8](results/sweep35-baseline-full-failed.txt) | [2](results/sweep35-final-failed.txt) (first commit) |
| Stall 3.5 s, whole suite, after the follow-ups below | 678 | | 0 |

The union of the baseline lists is 11 tests; 10 of them pass in the fixed build's whole-suite run. Which tests a stall
trips varies between runs (it depends on whether a pause lands inside a request), so the lists differ:
`ResumeMatchesTheExpectedReport`, timed in both builds, failed only in the fixed build's run.

The two the first commit left were `SolveToolTests.ReportsMatchTheExpectedReports`, whose timed half compared a timed
Real11 report (`candidate_seconds` 2) bit for bit with the `solve` expected-output fixture (its work-only half passed
every stalled run), and `SolveToolTests.ResumeMatchesTheExpectedReport`, whose both sessions were timed. Both now run
work-only and keep their exact report checks. The recorded `timed` entry was identical to `workOnly` and the work-only
resumed report is identical to the recorded `resumed` entry (wall-clock fields are not compared), so the fixture only
loses its `timed` entry. Under 3.5 s stalls each passed 2 of 2 runs (34 to 45 stalls a run).

The next whole-suite run at 3.5 s failed `RepairResumeTests.InterruptedWalkResumesWithoutRepeatingASolve`: the repair
harness bounds faked solves by a 1 s run deadline, and a stall fired it before the call budget that the test interrupts
on. The harnesses over faked solves (repair, variants, frontier and DFS trees) no longer set a wall deadline; it then
passed 3 of 3 stalled runs.

## Validation scope

`ctest` on each commit: 678 of 678 in the release, UBSan and ASan trees, no sanitizer report.
