# Launchpad archive: 120 iterations from seeds 1 to 50

Generated 2026-11-24 by `archive_run --seeds runs/learned-search/p2-batch1 --iterations 120 --seed 1` at `f854824c` plus the uncommitted P3 code (native core, one solve at a time, witness and oracle 30 s each), 04:12:01 to 04:41:39 PST. Random baseline: `launchpad_generate` seeds 51 to 55 one at a time for the same wall time (seed 51 crashed on the route-matching bug fixed in `619b1f0c`).

## Children

99 children (iterations that drew a removal with no distractor, or a jitter with no dial, made none).

| mutation | outcome | children |
|---|---|---|
| add_decoy | collision | 1 |
| add_decoy | distractor_slows_witness | 2 |
| add_decoy | dominated | 1 |
| add_decoy | inserted | 3 |
| add_decoy | unsolved | 1 |
| add_parallel | collision | 3 |
| add_parallel | distractor_slows_witness | 1 |
| add_parallel | inserted | 2 |
| add_parallel | unverified | 1 |
| add_shortcut | collision | 3 |
| add_shortcut | dominated | 5 |
| add_shortcut | inserted | 1 |
| add_shortcut | unverified | 2 |
| jitter | dominated | 39 |
| jitter | inserted | 6 |
| jitter | unsolved | 3 |
| jitter | unverified | 9 |
| remove_distractor | dominated | 1 |
| swap | dominated | 4 |
| swap | inserted | 8 |
| swap | unsolved | 1 |
| swap | unverified | 2 |

## Against random generation at equal wall time

```
seed maps: 50 (38 solved), 23 cells, median elite fitness 39
MAP-Elites: 24 cells, median elite fitness 60.0
random, 4 fresh maps: 23 cells, median elite fitness 43
cells in both: 23; MAP-Elites higher in 14, equal in 8, lower in 1
```

## Real maps in the same cells

Real11 `physical-anchors.json`, classified by hand from its solved route at `3162b2d9` (64 ticks, 39 solver calls,
`runs/learned-search/rel-parity/real11-anchored-native`): a hop on B1 (momentum), plain jumps to B2, B3, B4, a jump to
B5 kept to the Z- side of the B6 pillar (neo), then B7; 5 route landings, no turnaround. Cell "3 techniques, 5-6
landings, 0 turns", whose elite (i28) has fitness 38. The extended Real11 case has no finished solve to classify, and
no other real map is in the repository as a case.

## Cells

| cell | fitness (solver calls) | witness ticks | source |
|---|---|---|---|
| 1 techniques, 3-4 landings, 0 turns | 116 | 60 | i85 |
| 2 techniques, 3-4 landings, 0 turns | 171 | 72 | i89 |
| 2 techniques, 3-4 landings, 1 turns | 50 | 94 | i18 |
| 2 techniques, 3-4 landings, 2+ turns | 251 | 74 | seed10 |
| 2 techniques, 5-6 landings, 0 turns | 15 | 134 | seed16 |
| 2 techniques, 5-6 landings, 2+ turns | 104 | 130 | i90 |
| 3 techniques, 3-4 landings, 0 turns | 25 | 91 | seed35 |
| 3 techniques, 3-4 landings, 1 turns | 208 | 94 | seed40 |
| 3 techniques, 5-6 landings, 0 turns | 38 | 114 | i28 |
| 3 techniques, 5-6 landings, 1 turns | 15 | 118 | i115 |
| 3 techniques, 5-6 landings, 2+ turns | 14 | 137 | i30 |
| 3 techniques, 7-8 landings, 0 turns | 315 | 158 | i33 |
| 4 techniques, 3-4 landings, 1 turns | 245 | 87 | i86 |
| 4 techniques, 5-6 landings, 0 turns | 260 | 166 | i26 |
| 4 techniques, 5-6 landings, 1 turns | 34 | 168 | seed2 |
| 4 techniques, 5-6 landings, 2+ turns | 53 | 113 | i114 |
| 4 techniques, 7-8 landings, 0 turns | 273 | 133 | i5 |
| 4 techniques, 7-8 landings, 1 turns | 41 | 167 | i50 |
| 4 techniques, 7-8 landings, 2+ turns | 18 | 144 | seed22 |
| 5 techniques, 5-6 landings, 0 turns | 50 | 157 | seed27 |
| 5 techniques, 5-6 landings, 1 turns | 67 | 137 | i10 |
| 5 techniques, 7-8 landings, 0 turns | 357 | 138 | i78 |
| 5 techniques, 7-8 landings, 1 turns | 24 | 126 | seed39 |
| 6 techniques, 7-8 landings, 1 turns | 76 | 196 | seed36 |

24 cells; median fitness 60 (seed maps 32.5 over 38 solved); unsolved pool 14
