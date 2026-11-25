Generated 2026-11-24 by `launchpad_batch.sh` at `bbf54818` plus the uncommitted Launchpad generator (native core, 3 parallel generators, oracle 30 s one at a time, auto anchors at margin 0.25). Seeds 6, 17 and 26 (one head hitter each, gaps 5.19 to 5.25) were out of reach for the flat-momentum graph, so no oracle ran in this batch; their rows show the re-run on 2026-11-24 with the momentum-aware graph (anchor b2, oracle at the 30 s deadline with the witness's 35 ticks).

# Launchpad tier batch: seeds 1 to 50

50 seeds: complete 37, ended_early 6, too_short 7

## Hops per template

| template | proposed | placed | redrawn | technique unused | placed by fallback | probes | probe deadlines | solver errors | non-monotone |
|---|---|---|---|---|---|---|---|---|---|
| head_hitter | 31 | 25 | 5 | 1 | 4 | 154 | 96 | 0 | 0 |
| jump | 88 | 69 | 19 | 0 | 0 | 409 | 31 | 0 | 0 |
| momentum | 44 | 36 | 8 | 0 | 0 | 207 | 15 | 0 | 0 |
| neo | 52 | 48 | 4 | 0 | 0 | 268 | 62 | 0 | 0 |
| slab | 34 | 30 | 4 | 0 | 0 | 175 | 7 | 0 | 0 |
| stepping | 45 | 4 | 3 | 38 | 0 | 45 | 3 | 0 | 0 |
| turnaround | 41 | 27 | 14 | 0 | 0 | 162 | 6 | 0 | 0 |

## Auto-anchored oracle

| map | status | hops | templates | witness ticks | auto anchors | termination | ticks | ticks - witness | solverCalls | searchSeconds |
|---|---|---|---|---|---|---|---|---|---|---|
| seed1 | complete | 6 | slab head_hitter neo head_hitter neo jump | 140 | b2 b3 b5 b7 b8 b10 b12 | exhausted | 140 | 0 | 49 | 2.71 |
| seed2 | complete | 6 | slab momentum slab slab neo turnaround | 168 | b2 b3 b4 b5 b6 | exhausted | 175 | 7 | 34 | 3.58 |
| seed3 | complete | 3 | slab jump turnaround | 70 | b2 | exhausted | 61 | -9 | 9 | 0.67 |
| seed4 | ended_early | 3 | turnaround head_hitter head_hitter | 83 | b3 b5 b6 | deadline | 83 | 0 | 271 | 30.99 |
| seed5 | too_short | 1 | stepping | 10 | - | exhausted | 10 | 0 | 4 | 0.15 |
| seed6 | too_short | 1 | head_hitter | 35 | b2 | deadline | 35 | 0 | 257 | 30.39 |
| seed7 | too_short | 2 | jump head_hitter | 65 | b2 b3 | deadline | 65 | 0 | 418 | 30.68 |
| seed8 | complete | 6 | neo neo momentum momentum head_hitter head_hitter | 162 | b3 b5 b6 b7 b8 b9 b10 b12 b13 | deadline | 162 | 0 | 231 | 30.65 |
| seed9 | too_short | 1 | stepping | 10 | - | exhausted | 10 | 0 | 4 | 0.16 |
| seed10 | complete | 3 | slab turnaround turnaround | 74 | b3 | exhausted | 94 | 20 | 251 | 23.53 |
| seed11 | complete | 4 | momentum neo neo momentum | 100 | b2 b3 b5 b7 b8 | exhausted | 100 | 0 | 35 | 2.12 |
| seed12 | complete | 6 | turnaround momentum momentum turnaround jump turnaround | 137 | b3 b4 | exhausted | 69 | -68 | 12 | 0.75 |
| seed13 | ended_early | 4 | momentum momentum momentum head_hitter | 137 | b2 b3 b4 b5 b6 b7 b8 | deadline | 137 | 0 | 247 | 30.65 |
| seed14 | complete | 5 | jump turnaround turnaround jump turnaround | 123 | b2 | exhausted | 72 | -51 | 9 | 0.53 |
| seed15 | complete | 6 | stepping neo jump momentum jump jump | 116 | b4 b5 b6 b7 b8 | deadline | - | - | 925 | 30.44 |
| seed16 | complete | 5 | jump slab jump slab jump | 134 | b2 b3 b4 b5 | exhausted | 134 | 0 | 15 | 1.63 |
| seed17 | too_short | 1 | head_hitter | 35 | b2 | deadline | 35 | 0 | 257 | 30.42 |
| seed18 | complete | 3 | slab jump jump | 55 | b2 b3 | exhausted | 55 | 0 | 4 | 0.35 |
| seed19 | complete | 7 | jump turnaround jump turnaround slab head_hitter momentum | 191 | b7 b9 b10 | deadline | - | - | 295 | 30.39 |
| seed20 | complete | 4 | jump jump momentum momentum | 121 | b2 b3 b4 b5 b6 | exhausted | 121 | 0 | 15 | 1.46 |
| seed21 | complete | 3 | turnaround jump jump | 47 | b2 b3 | exhausted | 47 | 0 | 3 | 0.33 |
| seed22 | complete | 7 | turnaround momentum slab slab jump jump turnaround | 144 | b3 b4 b5 b6 b7 | exhausted | 140 | -4 | 18 | 1.93 |
| seed23 | complete | 8 | neo neo jump neo head_hitter neo jump jump | 158 | b3 b5 b6 b8 b9 b11 b13 b14 | exhausted | 158 | 0 | 126 | 5.15 |
| seed24 | complete | 7 | slab neo neo turnaround neo neo jump | 131 | - | deadline | - | - | 586 | 30.31 |
| seed25 | complete | 6 | jump jump jump slab turnaround jump | 118 | b2 b3 | exhausted | 118 | 0 | 9 | 1.26 |
| seed26 | too_short | 1 | head_hitter | 35 | b2 | deadline | 35 | 0 | 255 | 30.39 |
| seed27 | complete | 6 | slab jump head_hitter neo momentum head_hitter | 157 | b2 b3 b4 b6 b8 b9 b10 b11 | exhausted | 157 | 0 | 50 | 3.36 |
| seed28 | complete | 6 | slab neo head_hitter momentum neo momentum | 166 | b2 b4 b5 b7 b8 b9 b11 b12 | exhausted | 166 | 0 | 51 | 2.86 |
| seed29 | complete | 7 | slab jump momentum jump neo jump head_hitter | 162 | b2 b3 b4 b5 b6 b8 b9 b10 | exhausted | 162 | 0 | 31 | 2.94 |
| seed30 | complete | 6 | slab turnaround momentum neo jump jump | 137 | b5 b7 b8 | exhausted | 112 | -25 | 49 | 4.15 |
| seed31 | complete | 8 | slab neo head_hitter momentum jump jump jump jump | 169 | b2 b4 b5 b7 b8 b9 b10 b11 b12 | exhausted | 169 | 0 | 39 | 2.64 |
| seed32 | complete | 8 | neo slab neo slab neo jump head_hitter slab | 189 | b3 b4 b6 b7 b9 b10 b11 b13 | exhausted | 189 | 0 | 118 | 9.39 |
| seed33 | complete | 4 | jump slab turnaround neo | 104 | b2 | exhausted | 104 | 0 | 37 | 1.82 |
| seed34 | too_short | 1 | stepping | 10 | - | exhausted | 10 | 0 | 4 | 0.15 |
| seed35 | complete | 4 | neo momentum jump neo | 91 | b3 b4 b5 b6 | exhausted | 91 | 0 | 25 | 0.92 |
| seed36 | ended_early | 7 | momentum momentum slab head_hitter neo turnaround jump | 196 | b2 b3 b4 b5 b6 b7 | exhausted | 134 | -62 | 76 | 6.27 |
| seed37 | ended_early | 4 | slab jump turnaround head_hitter | 104 | - | exhausted | 105 | 1 | 43 | 1.78 |
| seed38 | ended_early | 4 | jump momentum momentum head_hitter | 117 | b2 b3 b4 b5 b6 b7 | deadline | 117 | 0 | 237 | 30.6 |
| seed39 | complete | 7 | turnaround momentum neo jump slab neo jump | 126 | b3 b4 b6 b7 b8 b10 | exhausted | 129 | 3 | 24 | 1.72 |
| seed40 | complete | 4 | turnaround neo head_hitter neo | 94 | b2 b4 b5 b7 | exhausted | 94 | 0 | 208 | 13.3 |
| seed41 | complete | 3 | neo neo slab | 97 | b3 b5 | exhausted | 97 | 0 | 43 | 2.68 |
| seed42 | complete | 7 | jump jump momentum jump neo jump jump | 148 | b2 b3 b4 b5 b6 b8 b9 | exhausted | 148 | 0 | 20 | 1.93 |
| seed43 | complete | 7 | neo jump jump momentum jump neo jump | 143 | b3 b4 b5 b6 b7 b8 b10 | exhausted | 143 | 0 | 49 | 3.89 |
| seed44 | ended_early | 4 | neo momentum momentum head_hitter | 132 | b3 b4 b5 b6 b7 b8 | deadline | 132 | 0 | 215 | 30.49 |
| seed45 | complete | 8 | turnaround jump momentum slab neo jump jump neo | 142 | b2 b3 b4 b5 b6 b8 b9 b10 | exhausted | 142 | 0 | 24 | 2.03 |
| seed46 | complete | 7 | jump jump neo jump slab neo turnaround | 162 | b2 b3 b5 b6 b7 | exhausted | 162 | 0 | 28 | 2.44 |
| seed47 | complete | 5 | momentum jump jump neo jump | 113 | b2 b3 b4 b5 b7 | exhausted | 113 | 0 | 36 | 2.25 |
| seed48 | complete | 3 | slab jump neo | 65 | b2 b3 | exhausted | 65 | 0 | 10 | 0.49 |
| seed49 | complete | 3 | momentum momentum turnaround | 93 | b2 b3 b4 | exhausted | 105 | 12 | 49 | 3.66 |
| seed50 | complete | 7 | neo neo jump head_hitter momentum jump neo | 152 | b3 b5 b6 b7 b9 b10 b11 b12 | exhausted | 152 | 0 | 202 | 14.49 |
