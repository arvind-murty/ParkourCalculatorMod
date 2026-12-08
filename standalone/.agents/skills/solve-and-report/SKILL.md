---
name: solve-and-report
description: >-
  Run standalone parkour solves, regenerate trace reports, and safely inspect
  huge solve artifacts without dumping multi-MB files. Use when asked to run
  pkc_solve, debug a Real11 or fixture solve, or answer questions about a run.
---

# Solve and Report Workflow

Follow [the runbook](../../../docs/RUNBOOK.md#run-a-solve-and-report-it) and
[results and debugging](../../../docs/RESULTS_AND_DEBUGGING.md#report-layout-and-safe-inspection)
from `standalone/`.

## 1. Run or Regenerate Reports

- **Cold profiled run into a fresh `runs/` directory** (writes `report.md`, `routes.json`, `nodes.json`, `summary.json`, `report.json.gz`):
  ```sh
  python -B -m tools.profiling.run \
    --input cases/real11/physical-anchors.json --output runs/<new-name> --seconds 300
  ```
- **Regenerate report files for an existing run or `.json.gz` report:**
  ```sh
  python -B -m tools.profiling.trace runs/<run-name>
  python -B -m tools.profiling.trace /path/to/report.json.gz --output /path/to/dir
  ```
- **Check `--records` against a saved report:**
  ```sh
  python -B -m tools.profiling.records RUN/records.jsonl RUN/report.json.gz
  ```

## 2. Inspect Outputs Safely

- **Never** print `report.md`, `report.json.gz`, `nodes.json`, `requests.json`, or fixture JSON whole.
- Grep `report.md` for the specific frame/route (`F.N`), block, or line in question.
- Keep `report.json.gz` paired with its `.store.sqlite3` file and export with `build/native/cpp/pkc_report`, then extract only needed fields with a short Python script.
- Answer solve questions with the report's **absolute path** and a concise summary distinguishing numerical feasibility, scene validation, and executable replay (a timeout or cap is never an infeasibility certificate).
