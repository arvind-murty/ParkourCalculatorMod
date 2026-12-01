Evidence from 2026-11-30: `move_ranker.py` over the per-move dataset of the 467 exhausted oracle runs
(`moves_dataset.py collect`, `frame_facts moves`). Outputs in `runs/learned-search/` (gitignored):
`move-ranker-c.{log,json}` on `moves/` and `move-ranker-a.{log,json}` on `moves-flags/`.

# Per-move ranker, first result

At each decision state on the way to a feasible anchor arrival, the candidates are the moves the search's sound
screen allows (median 3 per state, at most 11). A candidate is positive when an arrival took it toward a useful
arrival. Of the 13,909 states, 10,678 have a positive and more than one candidate.

Two labellings of the other candidates:
- **(c)** every other allowed move is a negative;
- **(a)** only the other allowed moves the search's own generation offers there are negatives (O10's forward filter
  along the frame's guide leg from the departure face's centre, every move that does not jump first counted as
  offered by the minimum-run rule); the rest are left out of the loss. The rebuilt offer covers 14,739 of the 14,788
  taken moves (99.7%) and 22,548 of the 29,399 others.

Scores: the generators' order, most progress toward the frame's guide point first (ties: fewer ticks), and LightGBM
lambdarank on the move's facts with one map family held out per fold. Metrics rank every allowed candidate,
unlabelled ones included.

| Order | Top-1 (c) | Top-1 (a) | Recall at 2 (a) | MRR (a) |
|---|---|---|---|---|
| Generators' order | 0.126 | 0.126 | 0.624 | 0.491 |
| Most progress | 0.801 | 0.801 | 0.965 | 0.894 |
| Model | 0.849 | 0.845 | 0.985 | 0.919 |

Top-1 of the model against most progress, labelling (a):

| Split | States | Most progress | Model |
|---|---|---|---|
| Run-tick positive | 5,637 | 0.873 | 0.922 |
| Jump positive | 5,243 | 0.732 | 0.768 |
| Family ip | 1,678 | 0.940 | 0.909 |
| Family p2 | 1,252 | 0.766 | 0.868 |
| Family p3 (archive) | 7,520 | 0.777 | 0.824 |
| Family random | 228 | 0.737 | 0.899 |

## Reading

- The model beats the better baseline overall (0.845 against 0.801) and on three of four held-out families, but
  loses on ip (0.909 against 0.940): the kill test passes, narrowly.
- Restricting negatives to the search's own offer changes almost nothing (0.849 against 0.845).
- The saved exclusions give no physics fate to any allowed move nobody took (1 of 29,399 matches): allowed moves
  pass the same physics screen, so only node solves would label them, which only per-candidate records give.
- These maps are easy (few allowed moves per state, no turnarounds); the result says little about frames like
  Real11's b19 + b20.

## Next

The oracle is rerun with per-candidate records (draft PR 15), and positives, negatives and facts are rebuilt from
that rerun, with only physics fates labelling a move.
