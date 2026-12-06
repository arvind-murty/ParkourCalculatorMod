Evidence from 2026-11-29: `time_profile.py` over the 467 exhausted oracle runs of
[hold-model-baseline.md](hold-model-baseline.md), and `sample_profile.py` on six of them rerun at this commit;
outputs in `runs/learned-search/labels/` (gitignored): `time/`, `time-summary.log`, `time-fit.log`, `time-checks.log`,
`node-tail.log`, `expensive-nodes.log`, `sampled/` (`table-*.log`, raw `sample.txt` per run).

# Where the search time goes

Generation is 77% of search time on the generated maps; node solves, which the hold model counted, are 31%. A held
node saves about 181 ms per solved node in its subtree (123 ms of enumeration and screens plus a 58 ms solve) and
32 ms per infeasible solve, so later replays count seconds with these weights. Within node solves the cost is
concentrated: 1% of nodes take 38% of node time, and the costliest are `same_face` minimum-run nodes that were not
useful. In native code, hashing and memory management are 53% of the sampled search time and the numerical solvers
14%.

## Method

- **Stage seconds from saved timers** (all 467 runs, no rerun). The DFS stamps every transition with its elapsed
  search seconds; the interval before a transition belongs to the step it ends (generation before
  `generated_batch`, the arrival solve after a `dispatch`, the full-strength re-solve before `frame_end_*`). Each
  node solve records its own elapsed time around preparation and the solve (`native/cpp/src/search/dfs.cpp`), so
  generation minus node solves is enumeration plus screens. The relaxation-infeasible solves (6,869) record no
  node time and fall into enumeration plus screens.
- **Native stacks** (six runs: per family the runs at 50% and 90% of the family's cumulative search time). The
  search loop is native (`DfsSearch::run`), so the stock profiler modes attribute almost nothing (IP seed 1: 0.01 s
  of 1.33 s). Each run was repeated uninstrumented with macOS `sample` reading its stacks every millisecond. Every
  rerun reproduced its original exactly (ticks, objective, expansions, solver calls); wall time changed by -19% to
  +9% (P2 seed 78: 29.72 s to 24.07 s).

## Stage shares (saved timers)

| Family | Runs | Search | Generation: node solves | Generation: enumeration and screens | Arrival solves | Frame-end re-solves | Other |
|---|---|---|---|---|---|---|---|
| IP | 50 | 110.9 s | 12.1% | 36.8% | 10.3% | 36.3% | 4.5% |
| P2 | 68 | 270.5 s | 40.6% | 36.1% | 7.7% | 11.7% | 3.9% |
| P3 archive | 336 | 2,076.5 s | 30.3% | 48.1% | 8.3% | 10.8% | 2.4% |
| Random | 13 | 29.3 s | 26.6% | 42.4% | 8.6% | 19.3% | 3.0% |
| All | 467 | 2,487.2 s | 30.6% | 46.2% | 8.4% | 12.1% | 2.7% |

In IP the frame-end re-solve is a third of the time: the process waits on the IPOPT worker (969 frame-end requests
took 61.7 s in the 131 runs that kept `requests.json`, against 10.0 s for 4,212 relaxed requests).

## Cost per candidate

A least-squares fit (non-negative) of each frame's enumeration-and-screen seconds on its counts, over 3,188 frames
(R² 0.953):

| Per | Cost | Total |
|---|---|---|
| Solved node (one expansion) | 123.3 ms | 1,125.8 s (83.5%) |
| Infeasible solve | 31.5 ms | 216.3 s (16.1%) |
| Screened candidate | 0.0 ms | 0 |
| Frame | 1.7 ms | 5.4 s |

Screens cost time (22% of the sampled search), but they come with expansions, so the fit gives them no marginal
cost. With the node's own solve (58.4 ms on average), a solved node costs about 181 ms, an infeasible solve 32 ms and
an arrival solve 52 ms (208.2 s over 3,982 arrivals). The baseline replay weighted an infeasible solve like a node.

**Concentration.** 10% of frames hold 73% of the enumeration-and-screen time.

## Node solve tail

| Nodes | Share of node time | Share of search |
|---|---|---|
| Top 0.1% (13) | 17.5% | 5.4% |
| Top 1% (130) | 37.7% | 11.5% |
| Top 10% (1,303) | 58.2% | 17.8% |

The median node solve takes 28.0 ms, p90 76.2 ms, the largest 18.53 s. 91 nodes over 1 s hold 258.7 s (10.4% of all
search time): 22 not useful (151.7 s), 40 useful (64.9 s), 29 without a label row (42.1 s). The twelve largest are all `same_face` minimum-run nodes, none useful; the top three (17.5 to 18.5 s) are
archive maps i33, i98 and i112 of the 120-iteration archive. In i112 the node's time is constraint-variant enumeration
(`ConstraintVariants::option`, `encounter_option`, `rows_entailed`: 13,016 of 21,718 search samples).

## Native stacks (six runs, 74,431 search samples)

A sample's purpose is the highest-priority step on its stack (frame end, arrival, node solve, screen, enumeration);
its kind is the innermost recognized frame.

| Purpose | Share | | Kind | Share |
|---|---|---|---|---|
| Node solve | 41.0% | | Hashing (`sha256`, `digest`, canonical JSON) | 27.1% |
| Screen | 21.7% | | Memory (allocation, `shared_ptr`) | 25.9% |
| Enumeration | 15.1% | | Other native | 23.8% |
| Frame end | 10.0% | | Numerical (Clarabel, disk problem) | 13.9% |
| Arrival | 9.1% | | IPOPT worker wait | 7.5% |
| Other DFS | 3.0% | | Python hooks | 1.8% |

Per run (`sampled/table-ip.log`, `table-p2p3.log`): node solves 5.0% to 78.2% (i112), screens 9.3% to 30.7%,
enumeration 6.3% to 21.5%, frame end 2.6% to 39.5%.

## What this decides

- **Unit:** seconds, from the weights above (181 ms per solved node in a held subtree, 32 ms per infeasible solve,
  52 ms per arrival). Node solves alone undercount: they leave out the 46% spent enumerating and screening around
  them.
- **Lever:** holding subtrees stays first, because what a hold saves is its subtree's generation, 77% of the time.
  The tail adds a second target: predicting the expensive `same_face` nodes before their solve. Skipping solves
  predicted infeasible can save at most their 216 s (8.7% of search), and skipping screens saves nothing measurable.
- **Not model levers:** the frame-end re-solve (a user rule: every chosen arrival is re-solved at full strength), and
  native hashing and allocation (53% of sampled search time), which is solver work (register entry S22).

## Limits

- Stage seconds are wall time on a shared machine; the six reruns moved by -19% to +9%.
- The fit's weights come from collinear counts (screens accompany expansions); they are averages, not marginal costs
  of one candidate.
- The sampled runs are six; their purpose shares vary widely (i112 is one 18 s node).
