Generated 2026-11-25 by `launchpad_generate` (seeds 51 to 100, 3 parallel generators, `maxInputs` 400) at `612a0157`, then auto anchors (momentum-aware, `fd5cdd19`, margin 0.25) and the 30 s oracle one map at a time, native core. The machine crashed during generation; seeds 95, 97 and 98 were regenerated from scratch. Seed 78 hop 4 is the one non-monotone bisection: 3.6875 failed by deadline, 3.75 passed, so a deadline probe is not a proof.

# Launchpad tier batch: seeds 51 to 100

50 seeds: complete 25, ended_early 14, too_short 11

## Hops per template

| template | proposed | placed | redrawn | technique unused | placed by fallback | probes | probe deadlines | solver errors | non-monotone |
|---|---|---|---|---|---|---|---|---|---|
| head_hitter | 49 | 29 | 20 | 0 | 11 | 186 | 125 | 0 | 0 |
| jump | 97 | 61 | 36 | 0 | 0 | 379 | 71 | 0 | 1 |
| momentum | 42 | 18 | 22 | 2 | 0 | 131 | 41 | 0 | 0 |
| neo | 35 | 31 | 4 | 0 | 0 | 175 | 57 | 0 | 0 |
| slab | 38 | 24 | 14 | 0 | 0 | 149 | 31 | 0 | 0 |
| stepping | 44 | 11 | 4 | 29 | 0 | 44 | 7 | 0 | 0 |
| turnaround | 42 | 31 | 11 | 0 | 0 | 187 | 27 | 0 | 0 |

## Auto-anchored oracle

| map | status | hops | templates | witness ticks | auto anchors | termination | ticks | ticks - witness | solverCalls | searchSeconds |
|---|---|---|---|---|---|---|---|---|---|---|
| seed51 | complete | 5 | momentum slab jump turnaround neo | 108 | b2 b3 | exhausted | 69 | -39 | 15 | 1.04 |
| seed52 | ended_early | 5 | jump jump turnaround neo head_hitter | 114 | b2 b7 | deadline | - | - | 293 | 30.49 |
| seed53 | ended_early | 4 | jump slab jump head_hitter | 97 | b2 b3 b4 b5 | deadline | 97 | 0 | 194 | 30.45 |
| seed54 | ended_early | 3 | momentum turnaround slab | 87 | b2 | exhausted | 86 | -1 | 31 | 1.87 |
| seed55 | complete | 5 | jump slab turnaround turnaround jump | 81 | b2 | exhausted | 61 | -20 | 9 | 0.52 |
| seed56 | complete | 6 | slab neo jump jump momentum jump | 137 | b2 b4 b5 b6 b7 b8 | exhausted | 137 | 0 | 20 | 1.89 |
| seed57 | too_short | 2 | head_hitter neo | 50 | b2 b4 | exhausted | 50 | 0 | 479 | 26.09 |
| seed58 | too_short | 1 | head_hitter | 35 | b2 | deadline | 35 | 0 | 297 | 30.39 |
| seed59 | ended_early | 5 | neo slab jump jump head_hitter | 101 | b3 b4 b5 b6 b7 | deadline | 101 | 0 | 239 | 30.71 |
| seed60 | ended_early | 6 | jump jump turnaround jump head_hitter head_hitter | 147 | b8 b9 | deadline | 70 | -77 | 363 | 30.93 |
| seed61 | complete | 4 | jump momentum neo neo | 86 | b2 b3 b4 b6 | exhausted | 86 | 0 | 24 | 0.92 |
| seed62 | complete | 4 | slab head_hitter jump head_hitter | 113 | b2 b3 b5 b6 b7 | deadline | 113 | 0 | 209 | 30.44 |
| seed63 | too_short | 2 | momentum head_hitter | 67 | b2 b3 b4 | deadline | 67 | 0 | 357 | 30.5 |
| seed64 | ended_early | 3 | jump turnaround head_hitter | 80 | b4 | deadline | 80 | 0 | 265 | 30.38 |
| seed65 | complete | 4 | slab head_hitter jump momentum | 99 | b2 b3 b5 b6 b7 | exhausted | 99 | 0 | 232 | 23.11 |
| seed66 | complete | 4 | slab slab jump slab | 100 | b2 b3 b4 | exhausted | 100 | 0 | 14 | 1.04 |
| seed67 | too_short | 1 | stepping | 10 | - | exhausted | 10 | 0 | 4 | 0.15 |
| seed68 | too_short | 1 | stepping | 10 | - | exhausted | 10 | 0 | 4 | 0.15 |
| seed69 | complete | 4 | momentum turnaround neo neo | 87 | - | exhausted | 18 | -69 | 1 | 0.09 |
| seed70 | complete | 5 | jump momentum neo turnaround slab | 127 | b2 b3 | exhausted | 69 | -58 | 5 | 0.5 |
| seed71 | complete | 7 | head_hitter momentum jump jump slab jump turnaround | 193 | b2 b4 b5 b6 b7 b8 b9 | exhausted | 193 | 0 | 373 | 26.09 |
| seed72 | too_short | 1 | stepping | 10 | - | exhausted | 10 | 0 | 4 | 0.14 |
| seed73 | complete | 7 | neo slab jump momentum jump neo jump | 150 | b3 b4 b5 b6 b7 b8 b10 | exhausted | 150 | 0 | 59 | 4.6 |
| seed74 | complete | 4 | jump momentum jump momentum | 124 | b2 b3 b4 b5 b6 | exhausted | 124 | 0 | 16 | 1.43 |
| seed75 | ended_early | 4 | jump jump jump head_hitter | 99 | b2 b3 b4 b5 | deadline | 99 | 0 | 190 | 30.48 |
| seed76 | ended_early | 5 | turnaround momentum head_hitter jump head_hitter | 128 | b3 b4 b5 b7 b8 b9 | deadline | 128 | 0 | 248 | 30.9 |
| seed77 | too_short | 1 | head_hitter | 38 | b2 | exhausted | 38 | 0 | 118 | 1.85 |
| seed78 | complete | 5 | neo neo head_hitter jump neo | 107 | b3 b5 b6 b8 b9 | exhausted | 107 | 0 | 310 | 29.72 |
| seed79 | complete | 6 | slab turnaround head_hitter jump slab turnaround | 177 | b4 b6 b7 | deadline | - | - | 253 | 31.12 |
| seed80 | too_short | 1 | stepping | 10 | - | exhausted | 10 | 0 | 4 | 1.66 |
| seed81 | ended_early | 3 | jump turnaround head_hitter | 89 | - | exhausted | 37 | -52 | 19 | 1.13 |
| seed82 | complete | 3 | stepping neo jump | 46 | b4 | deadline | - | - | 887 | 30.51 |
| seed83 | complete | 3 | turnaround jump jump | 52 | b2 b3 | exhausted | 52 | 0 | 3 | 0.39 |
| seed84 | ended_early | 6 | turnaround head_hitter head_hitter jump jump neo | 117 | b3 b5 b6 b8 b9 b10 | deadline | 117 | 0 | 522 | 30.94 |
| seed85 | complete | 5 | stepping neo turnaround slab jump | 77 | b6 | exhausted | 55 | -22 | 123 | 5.08 |
| seed86 | complete | 7 | stepping neo jump jump turnaround neo jump | 99 | - | exhausted | 22 | -77 | 29 | 0.71 |
| seed87 | too_short | 1 | stepping | 10 | - | exhausted | 10 | 0 | 4 | 0.15 |
| seed88 | complete | 4 | jump jump turnaround turnaround | 72 | b2 b4 | deadline | - | - | 293 | 30.37 |
| seed89 | ended_early | 5 | slab slab neo jump head_hitter | 136 | b2 b3 b5 b6 b7 | deadline | 136 | 0 | 198 | 30.47 |
| seed90 | ended_early | 7 | turnaround head_hitter neo jump turnaround turnaround turnaround | 113 | b3 b5 b7 b9 | exhausted | 81 | -32 | 72 | 4.54 |
| seed91 | complete | 8 | momentum momentum neo slab turnaround momentum neo turnaround | 175 | b2 b3 | deadline | - | - | 213 | 30.31 |
| seed92 | complete | 6 | turnaround neo jump neo jump jump | 96 | b2 b4 b5 b7 b8 | exhausted | 96 | 0 | 21 | 1.1 |
| seed93 | ended_early | 3 | slab turnaround head_hitter | 87 | b4 | deadline | 87 | 0 | 228 | 30.58 |
| seed94 | ended_early | 7 | jump momentum momentum jump turnaround turnaround head_hitter | 204 | b2 b3 b4 b5 b6 b8 b10 | deadline | - | - | 220 | 30.34 |
| seed95 | complete | 8 | head_hitter neo turnaround neo slab jump jump head_hitter | 154 | b13 | exhausted | - | - | 65 | 14.58 |
| seed96 | too_short | 1 | stepping | 10 | - | exhausted | 10 | 0 | 4 | 0.18 |
| seed97 | complete | 4 | stepping neo jump head_hitter | 76 | b4 b5 b6 | deadline | - | - | 921 | 30.45 |
| seed98 | too_short | 2 | stepping neo | 22 | - | exhausted | 22 | 0 | 81 | 1.49 |
| seed99 | complete | 4 | jump jump slab neo | 108 | b2 b3 b4 | exhausted | 108 | 0 | 22 | 1.08 |
| seed100 | complete | 3 | jump slab jump | 51 | b2 b3 | exhausted | 51 | 0 | 4 | 0.35 |
