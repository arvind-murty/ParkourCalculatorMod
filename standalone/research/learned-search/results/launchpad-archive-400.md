# Launchpad archive: 400 iterations from seeds 1 to 50

Generated 2026-11-24 by `archive_run --seeds runs/learned-search/p2-batch1 --iterations 400 --seed 2` at `e58e6111` (native core, one solve at a time, witness and oracle 30 s each), 05:15:04 to 06:56:37 PST. Random baseline: `launchpad_generate` seeds 101 to 118 one at a time for the same wall time (06:57 to 08:39 PST), each with its auto-anchored oracle.

## Children

361 children.

| mutation | outcome | children |
|---|---|---|
| add_decoy | collision | 2 |
| add_decoy | distractor_slows_witness | 2 |
| add_decoy | dominated | 12 |
| add_decoy | inserted | 14 |
| add_decoy | unverified | 3 |
| add_parallel | collision | 9 |
| add_parallel | distractor_slows_witness | 10 |
| add_parallel | dominated | 14 |
| add_parallel | inserted | 5 |
| add_parallel | unverified | 4 |
| add_shortcut | collision | 11 |
| add_shortcut | distractor_slows_witness | 1 |
| add_shortcut | dominated | 21 |
| add_shortcut | inserted | 8 |
| add_shortcut | unverified | 4 |
| jitter | dominated | 110 |
| jitter | inserted | 31 |
| jitter | unsolved | 7 |
| jitter | unverified | 17 |
| remove_distractor | dominated | 13 |
| remove_distractor | inserted | 3 |
| swap | dominated | 20 |
| swap | inserted | 15 |
| swap | unsolved | 14 |
| swap | unverified | 11 |

## Against random generation at equal wall time

```
seed maps: 50 (38 solved), 23 cells, median elite fitness 39
MAP-Elites: 26 cells, median elite fitness 214.0
random, 18 fresh maps: 24 cells, median elite fitness 42.5
cells in both: 23; MAP-Elites higher in 18, equal in 4, lower in 1
```

## Cells

| cell | fitness (solver calls) | witness ticks | source |
|---|---|---|---|
| 1 techniques, 3-4 landings, 0 turns | 4 | 10 | seed34 |
| 2 techniques, 3-4 landings, 0 turns | 261 | 97 | i132 |
| 2 techniques, 3-4 landings, 1 turns | 49 | 93 | seed49 |
| 2 techniques, 3-4 landings, 2+ turns | 251 | 74 | seed10 |
| 2 techniques, 5-6 landings, 0 turns | 23 | 134 | i266 |
| 2 techniques, 5-6 landings, 2+ turns | 9 | 123 | seed14 |
| 3 techniques, 3-4 landings, 0 turns | 150 | 90 | i223 |
| 3 techniques, 3-4 landings, 1 turns | 582 | 90 | i392 |
| 3 techniques, 5-6 landings, 0 turns | 444 | 100 | i376 |
| 3 techniques, 5-6 landings, 1 turns | 361 | 110 | i345 |
| 3 techniques, 5-6 landings, 2+ turns | 12 | 137 | seed12 |
| 3 techniques, 7-8 landings, 0 turns | 368 | 158 | i362 |
| 4 techniques, 3-4 landings, 1 turns | 198 | 132 | i247 |
| 4 techniques, 5-6 landings, 0 turns | 301 | 168 | i372 |
| 4 techniques, 5-6 landings, 1 turns | 114 | 168 | i262 |
| 4 techniques, 7-8 landings, 0 turns | 331 | 153 | i365 |
| 4 techniques, 7-8 landings, 1 turns | 56 | 165 | i311 |
| 4 techniques, 7-8 landings, 2+ turns | 218 | 168 | i364 |
| 5 techniques, 5-6 landings, 0 turns | 365 | 117 | i323 |
| 5 techniques, 5-6 landings, 1 turns | 66 | 144 | i233 |
| 5 techniques, 7-8 landings, 0 turns | 55 | 168 | i299 |
| 5 techniques, 7-8 landings, 1 turns | 221 | 141 | i302 |
| 5 techniques, 7-8 landings, 2+ turns | 101 | 128 | i279 |
| 6 techniques, 5-6 landings, 0 turns | 246 | 126 | i399 |
| 6 techniques, 7-8 landings, 1 turns | 246 | 135 | i215 |
| 6 techniques, 7-8 landings, 2+ turns | 210 | 129 | i318 |

26 cells; median fitness 214 (seed maps 32.5 over 38 solved); unsolved pool 30
