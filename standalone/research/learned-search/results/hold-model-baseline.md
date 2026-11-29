Evidence from 2026-11-28: `labels.py`, `features.py` and `train.py` at this commit over the exhausted oracle runs
listed below; outputs in `runs/learned-search/labels/` (gitignored): `counts.log`, `train.log`,
`train-results.json`, `concentration.log`.

# Baseline hold model: offline replay

A LightGBM model scores each solved candidate (node or anchor arrival) by its chance of being `useful`. Replayed
offline, holding the low-scoring ones saves 25.6% of node solves with no frame taking a different arrival. Holding by
ticks rank alone saves 22.9%, so the model's edge over that rule is small.

## Data

Every oracle run that ended `exhausted` with a route: 467 runs, 3,061 frames, 13,114 rows (9,132 nodes, 3,982
arrivals), 5,691 of them `useful`.

| Set | Runs | Frames | Nodes | Arrivals | Useful nodes | Useful arrivals |
|---|---|---|---|---|---|---|
| IP tier, automatic anchors | 50 | 480 | 280 | 618 | 193 | 522 |
| P2 seeds 1-50 | 38 | 221 | 469 | 266 | 157 | 224 |
| P2 seeds 51-100 | 30 | 111 | 393 | 166 | 96 | 113 |
| P3 archive, 120 iterations | 70 | 465 | 1,515 | 643 | 347 | 481 |
| P3 archive, 400 iterations | 266 | 1,731 | 6,360 | 2,217 | 1,663 | 1,797 |
| P3 random baselines (two batches) | 13 | 53 | 115 | 72 | 45 | 53 |

## Method

- **Features** are recorded solver values only. The horizontal state is the parent's solved decision point and
  move, because the hold decision comes before the candidate's own solve. The candidate adds only what its program
  fixes beforehand: ticks, jumps, ground ticks, units and cases, its vertical profile, and the minimum-run key.
- **Folds** leave one map family out (IP, P2, P3 archive, random baselines). Each family is scored by a model
  trained on the other three.
- **Replay** per frame: hold the topmost rows scored below a threshold.
  - A held row saves its subtree's node solves, infeasible ones included.
  - A frame whose chosen arrival is held takes its earliest remaining one.
  - A frame left with no feasible arrival fails: its holds come back and it saves nothing.
- **Threshold:** for each family, the one that saves the most on the other three families with no frame changed.

## Results

Node solves saved, each family at the threshold chosen on the others:

| Score | IP (937) | P2 (1,546) | P3 (15,727) | Random (262) | Total (18,472) | Frames failed |
|---|---|---|---|---|---|---|
| Model | 2 | 543 | 4,103 | 77 | 4,725 (25.6%) | 278 |
| Ticks rank (later end in the frame held first) | 0 | 347 | 3,860 | 32 | 4,239 (22.9%) | 66 |
| Hand score (jumps per tick, minus detour) | 2 | 17 | 13 | 9 | 41 (0.2%) | 199 |

No frame took a different arrival and no route arrival was held, for any score.

**Upper bound.** With the threshold tuned on the scored rows themselves, the model saves 6,590 (35.7%) and ticks rank
4,633 (25.1%). Allowing 1% or 5% of frames to change adds almost nothing: holding more fails frames instead.

**Spread.** Savings come from 175 of the 467 runs; the 10 largest give 27% of them. Of the rows held, 4,719 are
nodes and 519 are arrivals that were not useful; 87 nodes and 32 arrivals were useful, but never a frame's chosen
arrival.

**What the model uses** (gain): ticks since the frame start far ahead, then depth, anchors left, kind (node or
arrival) and the minimum-run key. Its holds are mostly same-face hops (1,963), unkeyed candidates (1,551) and ceiling
hops (1,434).

## Bare-bones lookahead (graph features)

The natural-jump chain carries hand-set preferences and physics shortcuts, so instead of adding its outputs, a
bare-bones lookahead was tested. It comes from the automatic-anchor jump graph (a sound over-approximation of reach),
from the candidate's support block to the frame's anchor:
- the fewest jumps;
- the fewest air ticks, using each edge's shortest airtime;
- the block's out-degree;
- whether the candidate is airborne.

These are bounds; they hold no route, ranking or momentum model.

| Model | Nested total | IP | P2 | P3 | Random | Tuned, all |
|---|---|---|---|---|---|---|
| Without graph features | 4,725 | 2 | 543 | 4,103 | 77 | 6,590 |
| With graph features | 3,779 | 0 | 518 | 3,194 | 67 | 6,519 |

With thresholds tuned per family, the graph features change savings by at most 80 solves in any family (with against
without: IP 33 against 27 of 937, P2 603 against 613 of 1,546, P3 5,900 against 5,980 of 15,727, random 84 against 91
of 262). The nested drop comes from the P3 threshold, which is picked on the
other, much smaller families: 0.653 with the graph and 0.58 without, against P3's own best of 0.079 and 0.156.
`graphJumps` ranks fourth by gain and mostly stands in for node against arrival, which the model already had (every
arrival is 0 jumps from its anchor).

So the lookahead adds nothing measurable here. One caveat: the labels and the replay are per frame, while a lookahead's
value is in what happens after the anchor, which a frame-local label cannot reward.

Six archive runs made before the reach became momentum-aware (`fd5cdd19`) were anchored with one more block than the
current graph finds; every frame goal is still a graph node, so their features are unaffected.

## Limits

- Only solved candidates are rows. Candidates whose solve was infeasible, and screened ones, keep no program in the
  saved state, so what holding them would save is not measured.
- The turnaround flag (`decisionTurnaround` on the parent) is never set in these runs, so the rule "never hold in a
  turnaround" is not exercised.
- The count-rule baseline is not implemented.
- The replay measures frames. A different arrival changes the frames below it, which only the real search shows.
- The hand score's weights are mine, not a rule from the solver.
