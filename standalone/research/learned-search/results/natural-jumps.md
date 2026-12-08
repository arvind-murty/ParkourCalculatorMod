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

## The two groups, read (2026-12-02)

Scripts and outputs in `runs/learned-search/natural/groups/` (gitignored): `groups.py` (one row per state of each
group, `groups.jsonl`), `circle.py` (landing circles from the witnesses), `fates.py` (`fates.txt`). Search-record
fates come from `frame_facts moves` with each run's `records.jsonl` (`runs/learned-search/natural/fates/`, 467 runs,
none unmatched), joined by frame, tick and record; move lists match move for move.

**Taken jumps that do not fit (375): braking jumps.** None has any allowed held heading (turn 0 at all 375), so the
target plays no part. Rebuilding each jump's coast point c and full-speed radius B from the witness (friction from
|v_{k+1}| / |d_k|, input size |d_k - v_k|), the solved landing lies at |L - c| / B of median 0.71 (deciles 0.37 to
0.98, max 0.999), against 0.95 or more for 90% of the 3,633 fitting taken jumps: the solve lands inside the circle by
turning mid-air (its air inputs keep full size; heading spread median 22 degrees, a fifth above 180). 351 are hops
back onto the launch face (288 after a move onto that face, 63 at tick 0 onto the start block), the jumps O11 holds;
24 are short jumps at speed onto another face (a frame's first jump or the jump after a hop). All 375 were solved
feasible by the search.

**Run-tick states where an offered jump fits (1,909).**

- 1,505 offer no fitting jump except hops back onto the face being run on. The search never checked 1,309 of the
  1,660 such hops (it generates run ticks only as O9's minimum runs, not jumps at every run tick); it held 249 under
  O11 and expanded 85.
- 404 offer a fitting jump onto another face. 359 of them are followed in the same arrival by a route jump that also
  fits; at 241 that later jump lands nearer the anchor guide point than every jump fitting now.
- Of the other 118: 104 are one launchpad layout (sets p2a, p2b, p3a2, p3b2: start b1, goal slab b2, objective max Z)
  where `jump 10t onto b2` fits from tick 1 but the route runs to tick 8 and slab-boosts. These states are in the run's
  last frame, whose last jump keeps the search's own objective rather than the anchor guide point. The search never
  checked those jumps (107 offers). 14 have an anchor guide point 6 to 7 blocks ahead, where the fitting and the later
  landings are about as far from it (6.6 against 7.0).
- Route jumps preceded by a run tick (1,120): at 1,100 (98%) the same landing did not fit at the tick before. Of the
  19 where the same move fit a tick earlier, 16 are 2-tick jumps onto air; one fails to fit at its own tick.

### Braking jumps by overshoot

`braking.py`, `braking_turn.py` and `braking_summary.txt` in the same directory. Overshoot: how far past its landing
region a full-speed jump held in one direction lands (the natural jump's miss), and where the solve lands as a share
of the full-speed reach beyond the no-input drift (|L - c| / B).

- Size: 88 land at 0.9 or more of full speed (overshoot deciles start at 0.15 blocks), 287 below.
- Where they are: every one lands on a 1x1 block (312) or the 1x3 start block (63).
- Turnarounds: at 115 the next block the route lands on lies more than 90 degrees off the take-off velocity (77 of
  the 88 small ones). 65 start from standing on the start block. 180 have the next block ahead (within 90 degrees),
  every one with a gap of 3.44 to 4.69 blocks to it: hops on a 1x1 block to get a run-up before a long jump. 7 have
  no later block on the route.
- Options: 255 are the only jump the screen passes at their state; at 100 other jumps are offered and none fits (the
  taken jump overshoots least at 86); at 20 another offered jump fits, and at all 20 the taken jump lands nearer the
  anchor guide point than every fitting one.
- The search's own turnaround flag does not mark these: in p2a seed10 every observed decision has `isTurnaround`
  false, since its guide has no turn boundaries.

### Why the route keeps running when a hop would land, and how the search took the braking jumps

`hop_aim.txt`, `braking_events.py`, `runup_check.py` (`runup_check.txt`) in the same directory.

- **Ticks where the route keeps running although a hop back onto the same block would land (1,505):** at 1,451 the route later jumps onto
  another block in the same arrival, and at 1,436 of those (99%) that jump lands nearer the anchor guide point than
  the hop available now (by 1.68 to 6.29 blocks, deciles). At the other 15 the route next jumps onto a block farther
  from a guide point 8 to 13 blocks away. 54 have no later route jump in the arrival.
- **Held hops:** 287 of the 375 braking jumps were held back by O11 (no same-face fit) and released later. At 135 every
  run-then-jump the search built on the same node was physically impossible or solved infeasible; at 150 it built run
  ticks 1 to 11 on the block but no jump after them landed anywhere; at 1 a run-then-jump solved feasible.
- **Standing hops on the start block (65):** queued, not held. Rebuilding O11's own test (room along the guide leg's
  heading against 0.7 of the full-speed jump) passes for 63: room 2.8 blocks for a 2.9 block jump. The other 2 are jumps
  onto b2 at tick 0, not hops.
- **Miss is the aimed jump's:** with no allowed heading, `natural_jump` keeps the heading toward the target and reports
  that jump's miss, as the natural jump is defined (aimed at the guide point; fit measures its miss). O11's same-face
  test instead holds the guide leg's 22.5 degree class heading and cuts at 0.7 of the reach.

## Rerun with the aimed fit (2026-12-02)

Source `659eae9d`: the natural jump keeps its heading at the target and fit is the share of the line from the start
to the landing before it leaves the landing region (1 when it lands, 0 when the line never reaches the region).
Same runs, states and target (the frame's anchor guide point). Outputs in `runs/learned-search/natural/fit/`
(`summary.txt`, `detail.txt` from `detail.py`); 467 runs, none unmatched.

- **Taken jumps (4,008):** 2,604 land (fit 1), 226 overshoot to a fit of 0.7 to 1, 249 below 0.7, and 929 score 0.
  Of those 929, 514 miss their region by less than 0.25 blocks, 96 by 0.25 to 1, 319 by 1 or more. Fit 0 covers both
  a jump falling short and one passing beside the region, however close; those 514 were not read individually.
- **Rank by fit:** where other jumps were offered (3,335 states), the taken jump's fit is at least every other
  offered jump's at 3,191 (96%).
- **Other offered jumps that land:** 76 of 5,555 (2,785 when the rows could turn the heading).
- **Run ticks where an offered jump lands (fit 1):** 222 of 4,372 (1,909 before).
- **p3a1 i11-oracle:** the hops on b1 at ticks 0 to 3 score 0.42, 0.31, 0.21 and 0.10. The b1 -> b4 jump at tick 4
  scores 0 (aimed at b5's point it lands below b4; b4 is a turnaround). The b4 -> b5 jump at tick 53 scores 0 while
  falling 0.06 short.

## Rerun with fit as a weighting (2026-12-02)

Source `e19bfa61`: fit is 1 less the landing's distance from its region over its distance from the start (floored at
0), whichever side it misses on; the section above scored any jump whose line never reached its region 0. The
summary ranks the taken jump against every other offered jump by each score on its own. Same runs, states and target
(the frame's anchor guide point). Outputs in `runs/learned-search/natural/fit2/` (`summary.txt`); 467 runs, none
unmatched.

- **Taken jumps' fit (4,008):** 2,604 at 1, 635 from 0.9 to 1, 229 from 0.7 to 0.9, 185 from 0.4 to 0.7, 355 below
  0.4. The ones below 0.4 were not read individually.
- **Ranks where other jumps were offered (3,335 states, 5,555 other jumps), each score alone:**

| score | taken best (ties count) | other jumps beating the taken one |
| --- | --- | --- |
| fit | 3,208 (96%) | 135 |
| distance to the anchor guide point | 2,675 (80%) | 1,045 |
| airtime | 2,710 (81%) | 821 |

- **Run ticks (4,102 with an offered jump and a later route jump in the same arrival):** at 3,695 (90%), the jump the
  route takes next fits at least as well as every jump offered at that tick.
- **p3a1 i11-oracle:** the b1 hops at ticks 0 to 3 score 0.43, 0.36, 0.30, 0.23; the b1 -> b4 jump at tick 4 scores
  0.19 (aimed at b5's point; b4 is a turnaround); the b4 -> b5 jump at tick 53, 0.06 short, scores 0.98.

### The 355 taken jumps with fit below 0.4

`low_fit.py` (`low_fit.jsonl`, `low_fit.txt`) in `runs/learned-search/natural/fit2/`. Every one lands on a block the
frame's anchor guide point does not point at: the angle between the aim at that point and the take-off-to-landing
line is 30 degrees or more for 347 (90 or more for 195), and none of the 148 jumps onto another block lands on the
frame's anchor.

- 207 are hops back onto their launch block: 178 have more hops on that block after them, 29 are the last before the
  route leaves it (turnarounds and run-ups; 134 of them were braking jumps in the earlier reading).
- 75 are jumps onto a block the route then hops on: the jump into a turnaround or run-up.
- 73 are jumps onto a block the route leaves directly, on frames whose anchor is several blocks on, around a turn
  (p3a2 i36-oracle frame 0 heads for b7 around a U-turn; b3 -> b4 at tick 62 scores 0.38, then b4 -> b5, b5 -> b7
  score 1).

## Rerun aimed at the route's contact guide points (2026-12-03)

Source: `frame_facts natural` with a second natural jump per offered jump (`contact`), aimed at the arrival's first
contact guide point after the jump's own landing (`contact_guides` on the arrival's rebuilt route; the anchor guide
point when none follows), fit as in the section above. Outputs in `runs/learned-search/natural/contact/`
(`summary-natural.txt`, `summary-contact.txt`, `low_fit.txt`); 467 runs, none unmatched, every arrival rebuilt.
The guide points come from the route's own block sequence, so this tests the natural jump given the blocks, not the
choice of blocks.

| (4,008 taken jumps; 3,335 states with other offered jumps) | anchor guide point | contact guide point |
| --- | --- | --- |
| taken fit 1 | 2,604 | 2,697 |
| taken fit 0.9 to 1 | 635 | 745 |
| taken fit below 0.4 | 355 | 103 |
| taken jump's fit best of the offered (ties count) | 3,208 | 3,287 |
| other jumps whose fit beats the taken one | 135 | 49 |
| taken jump lands nearest its target | 2,675 | 2,829 |
| run ticks where the next route jump fits at least as well as every jump offered (of 4,102) | 3,695 | 4,023 |

- 2,217 of the taken jumps are the last jump of their arrival, with no contact guide point after their landing in
  that arrival, so they still aim at the anchor guide point; 1,767 aim at a landing edge, 24 at a ceiling.
- Of the 103 below 0.4, 94 are hops back onto the launch block (turnarounds and run-ups, which need the momentum
  point) and 9 jumps onto a block the route leaves next.
- With the contact target, jumps at one state aim at different points (each at the point after its own landing), so
  the distance row compares distances to different targets.
- This run's target pick was wrong for jumps followed by run ticks: the route has one contact guide point per tick on
  a block, starting the state before the landing, so "the first guide point after the landing tick" was the landing
  block's own next tick. The next section fixes it and supersedes these numbers.

## Rerun aimed at the route's own contact guide points (2026-12-05)

Source: `frame_facts natural REPORT OUT FINAL...` after `c1740078` plus the S0 change of the commit adding this
section. The contact guide points are the route's own on the chain of each final arrival (back frame by frame to the
first frame), so a jump that ends its arrival aims where the route goes next; the target is the first guide point
that starts a new stay (consecutive ticks on one surface) at or after the landing, so a jump never aims at the block
it lands on. Outputs in `runs/learned-search/natural/route-guides/` (`summary-contact.txt`, `summary-natural.txt`;
`changed.py`/`changed.txt` compare the taken jumps with the previous section's, `beyond.py`/`beyond.txt` check the
fallback); 467 runs, none unmatched, every arrival rebuilt. The anchor-aimed numbers are identical to before.

| (4,008 taken jumps; 3,335 states with other offered jumps) | arrival's guide points (previous section) | route's guide points |
| --- | --- | --- |
| taken fit 1 | 2,697 | 2,746 |
| taken fit 0.9 to 1 | 745 | 568 |
| taken fit 0.7 to 0.9 | 272 | 300 |
| taken fit 0.4 to 0.7 | 191 | 251 |
| taken fit below 0.4 | 103 | 143 |
| taken jump's fit best of the offered (ties count) | 3,287 | 3,269 |
| other jumps whose fit beats the taken one | 49 | 67 |
| taken jump lands nearest its target | 2,829 | 2,416 |
| run ticks where the next route jump fits at least as well as every jump offered (of 4,102) | 4,023 | 3,962 |

- Targets: 3,448 taken jumps aim at a landing (support) point, 135 at a ceiling, 425 past the last guide point; every
  one of the 425 is its route's last jump (`beyond.txt`: 0 runs with another). In 45 runs the last jump still has a
  later target, the landing of a run off its block (ip seed1: a 7-tick run off b6 onto b7).
- 1,994 taken jumps changed target: 1,762 had aimed past their arrival (the anchor guide point) and now aim at the
  route's next landing (1,651) or ceiling (111); 232 had aimed at their own landing block. Fit rose for 374, fell
  for 288.
- 40 taken jumps fell below 0.4, all jumps onto an intermediate block where the route turns: aimed straight at the
  next block, the jump misses the block it must land on (p2a seed25 tick 74: onto b5 in +z while the next block lies
  in -x, fit 0.964 -> 0). Turning toward the landing block is what the sweep offers.
- On i11 (p3a1 i11-oracle) the tick-53 jump onto b5 now aims at b7's landing point (-4.6875, -9.7374), b5 -> b7 at
  b8's, b7 -> b8 at b9's, and only the last jump past them.

## The sweep on the route's offered jumps (2026-12-05)

Source: `frame_facts natural REPORT OUT FINAL...` at `5006a892` (the sweep, `pkc::frame::sweep`, on every offered
jump of the route's records, each heading checked by `check_geometry`), and `natural_jumps.py sweep` of the commit
adding this section against the step-1 tight points (`runs/learned-search/step1/rerun-tight/`). Outputs in
`runs/learned-search/natural/sweep/` (gitignored; the 3.8 GB of per-run outputs were deleted, rerun `run_one.sh` to
regenerate them; kept: `summary-sweep.txt`; `misses.py`/`misses.txt` and
`low_fit.py`/`low_fit.txt` read the cases below; `first/` is the run before `touched`, at `426f9b37`). 467 runs, none
unmatched; 29 minutes at 3 in parallel, 0.8 to 31.6 MB per run. Every number below is over the 4,008 taken route
jumps.

The aimed jump hits something at 575 of them. Their sweeps hold 890 obstacle stops, 651 landing stops and 2,100
best-fit stops (sides that never land fully).

1. **Obstacle corners.** 280 route jumps pass an obstacle corner the solve holds tight between the previous landing
   and their own. At 243 the aimed jump hits something; at 229 an obstacle stop names that exact corner (186 as its
   corner, 43 more among the corners its path touches), and all 229 on the side the solve turned to. The 14 others
   name the other end of the same face: 13 tight a tick before the jump (the run-up rounds the corner on the ground,
   so at take-off it is behind the player; 9 are one layout, the jump at tick 40 with the corner at tick 39), and p3a2
   i224 at the far end during the jump. At the 37 where the aimed jump hits nothing, the solve passes a corner the
   straight natural jump does not need (p2a seed2 tick 127 lands clear at fit 1).
2. **Landings.** 1,120 aimed jumps are clear but do not fit. 638 have a landing stop, 571 on the side the solve
   turned to. The stop lands at the region's edge, a median 0.30 from the solve's landing (deciles 0.03, 0.24, 0.27,
   0.28, 0.29, 0.30, 0.32, 0.36, 0.44, 1.01, 3.08), after a median turn of 9.4 degrees (deciles 0.6, 1.3, 1.9, 4.4,
   6.9, 9.4, 13.8, 23.8, 31.3, 48.1, 86.9). Of the 482 without one, no heading within 90 degrees lands: 260 still
   reach fit 0.9 (the jump carries too far whichever way it turns, a braking jump; ip seed34 tick 14: aimed 0.985,
   best 0.991), 221 stay below (turnaround and run-up hops, which need the momentum point), 1 is a slab boost.
3. **Fit.** Of the 143 taken jumps whose aimed fit is below 0.4, 53 have an option with fit 1 (43 a landing stop:
   p2a seed25 tick 74, fit 0 aimed, lands turned 73.8 degrees right) and 7 one of 0.9 to 1.
4. **Ranking** (3,335 states with other offered jumps; each jump by its best option, highest fit then smallest turn,
   against the same with aimed options only): the taken jump is best by fit at 3,266 (aimed only 3,269), by distance
   at 2,410 (2,416), by airtime at 2,710 (2,710), and by turn at 2,894 (every aimed option has turn 0). Options raise
   the other jumps' fit as much as the taken one's, so fit alone ranks the same; the turn each needs is the new fact
   that separates them, which is the model's to weigh.

## The route solved one jump at a time (2026-12-05)

Source: `frame_facts loop REPORT OUT 60 FINAL...` at `325b8e91` (each route state's start from its own solve of the
route's program up to it, COAST objective toward the next contact guide point; moves scored as above from that start;
each jump also aimed at the momentum point of the held strat the route enters next), and `natural_jumps.py loop` at
`41c33f4a` against the sweep above (`runs/learned-search/natural/sweep/`, witness starts; rerunning it needs the sweep's per-run
outputs regenerated first). Outputs in
`runs/learned-search/natural/loop/` (gitignored, 187 MB gzipped; `summary-loop.txt`, `in_strat.py`/`in_strat.txt`;
smoke checks in `smoke/`). 467 runs, none unmatched, no chain without guides; 24 minutes at 3 in parallel.

1. **Solves.** 8,300 route states: 467 start at the initial state, 1,776 at the parent record's witness (a frame's
   first state), 6,134 are solved: 6,106 feasible, 26 exhausted and 2 suspended (those 28 have no start and are not
   scored). Solve seconds: median 0.016, deciles 0.001, 0.002, 0.004, 0.007, 0.011, 0.016, 0.022, 0.029, 0.041,
   0.082, 60.2. On the smoke (p3a1 i11-oracle, p2a seed10) every solved value equals the validator's coast projection
   of its own start exactly. How far the search's finished witness started each state from the loop's start
   (`shift`, position): deciles 0, 0, 0, 0.009, 0.055, 0.116, 0.216, 0.408, 0.803, 1.6, 5.18; velocity median 0.007,
   max 0.487.
2. **Ranking from the loop's starts** (3,308 route jumps with other offered jumps, the same states from the witness
   starts in parentheses): the taken jump is best by fit at 3,147 (3,239), by distance at 2,143 (2,400), by turn at
   2,578 (2,881) and by airtime at 2,689 (2,689); aimed options only, by fit at 3,197 (3,242). The witness start is
   where the route's own solve put the player for the jump it took, so it favours that jump; from a start that does
   not know the jump, the taken one is still best by fit at 95%.
3. **Momentum points.** 1,448 taken jumps land into a held strat that holds moves. By the best option, the momentum
   point fits as well as the contact point at 1,079, better at 183, worse at 186; fit 1 toward the contact point at
   1,191, toward the momentum point at 1,118 (aimed only: 999 and 666). The sweep's 221 low-fit jumps (no landing stop,
   best fit below 0.9 from the witness start) are mostly not jumps into a strat: 154 are hops inside a run-up whose
   next strat starts later, so the momentum point is the next run-up on another block (16 of them reach fit 0.9
   toward it, 45 toward the contact point from the loop's start), 54 have no strat after them, and 13 land into one
   (12 fit 0.9 either way). Of the 143 with aimed fit below 0.4, 49 land into a strat (all 49 reach fit 0.9 toward
   the momentum point by some option, 46 toward the contact point), 60 are inside one, 34 have none after them.
   Read (best option fits, contact against momentum): p2a seed10 tick 22 (a hop on b2 before the leaving jump at 46;
   its momentum target is b3's run-up start at tick 58: 0.654 against 0.537) and seed14 tick 21 (jump onto b2, the
   next run-up on b3: 0.713 against 0.515); p2a seed16 ticks 68 and 80 (jumps onto b4 ahead of the b5 run-up: 0.571
   and 1.0 against 0.435 and 0.679); p2a seed2 tick 61 (0.884 against 0.641); p2a seed30 tick 17 (1.0 against 0.329:
   the jump's own next contact fits); p2a seed25 tick 74 (jump onto b5 before 3 run ticks there: 0.931 against 1.0);
   p2a seed40 tick 24, p2b seed56 tick 51 and ip seed46 tick 50 (0.924, 0.641, 0.999 against 0.926, 0.686, 1.0).
   The hops inside a run-up are the held
   strat's own moves, which step 5's held ladder finds by solving; aiming them at the next run-up does not help.
   The momentum point helps the jump into a run-up where it changes the target; at most states the run-up starts
   near the contact point already.
4. **i11 tick 68** (the plan's smoke check, not met): the obstacle stop of the b5 -> b7 jump names b6's far corner
   (-3.8875, -6.05) instead of (-3.8875, -4.45). The loop's start is 0.006 off b6's x+ face (the witness's 0.0001), so
   the near corner, tight at tick 67 in the solve, is behind the player at take-off; the same as the 13 "a tick before
   the jump" cases of the sweep above.
