Evidence from 2026-12-01, source `research/learned-search` after `fd614723` (the commit adding this file):
`natural_jumps.py collect` and `summarize` over the 467 exhausted oracle runs of
[hold-model-baseline.md](hold-model-baseline.md) (`runs/learned-search/labels-records`). Outputs in
`runs/learned-search/natural/all/` (gitignored): one `<set>/<run>.jsonl` per run, `progress.log`, `summary.txt`.

# Natural jumps of the offered moves

On the routes of the 467 runs, the taken jump's natural jump fits its own landing region at 3,633 of 4,008 jump
states (91%). Where other jumps the search's screen passes were offered (3,335 states, 5,555 other jumps), half of
those others fit (2,785). Among the offered jumps that fit as well as the taken one does, the taken jump lands nearest
the anchor guide point at 3,219 of 3,335 states (97%), and only 121 of 2,907 such peers land nearer. At 1,909 of the
4,372 states where the route runs a tick (44%), some offered jump already fits.

## Method

- **States:** `frame_facts natural` walks every feasible anchor arrival from its frame's start, as `frame_facts moves`
  does, and writes one line per arrival and decision state: 30,801 states, none unmatched. The summary keeps the
  arrivals on each run's route (`labels.used_records`): 8,380 states, 4,008 where the route jumps and 4,372 where it
  runs a tick.
- **Natural jump:** `pkc::frame::natural_jump` from the arrival's solved state at that tick (the witness's position
  and velocity), one heading held through the move's ticks with the coefficients of the gate's analysis of the move's
  program, under the move's own single-tick X and Z rows (its landing and contact regions). It takes the allowed
  heading whose landing lies nearest the target.
- **Target:** the frame's anchor guide point (the guide's `target`, the point the search aims its node objective at),
  fixed before any move is chosen, so no score carries the choice. The plan's target, the first guide point after
  the jump's own landing, comes from the chosen sequence and was not used here.
- **Offered jumps:** jump moves the search's screen passes (`check_program` gives no reason).
- **Ranks:** the taken jump against the other offered jumps that fit exactly when it does; ties count as best.

## Results

| score (lower is better) | taken best | peers beating the taken jump |
| --- | --- | --- |
| distance to the anchor guide point | 3,219 / 3,335 (97%) | 121 / 2,907 (4%) |
| turn the rows force on the heading | 3,254 / 3,335 (98%) | 83 / 2,907 (3%) |
| miss of the move's own rows | 3,093 / 3,335 (93%) | 265 / 2,907 (9%) |
| airtime | 2,893 / 3,335 (87%) | 472 / 2,907 (16%) |

- 673 jump states offer no other jump the screen passes.
- The taken jump does not fit at 375 states (9%); those were not read individually.
- Run-tick states where a jump already fits (1,909) are where the route runs although a natural jump fits; whether
  the run buys speed for a later jump or the anchor target misleads there was not read.
