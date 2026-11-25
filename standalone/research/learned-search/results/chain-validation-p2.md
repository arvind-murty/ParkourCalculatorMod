Generated 2026-11-25 by `chain_eval.py` with `guide_points` (natural-jump chain) over the Launchpad batches in
`runs/learned-search/p2-batch1` and `p2-batch2`: every map whose 30 s auto-anchored oracle exhausted with a route
(68 of 100; 32 skipped: deadline or no route). Raw rows: `runs/learned-search/chain-eval/p2-forced.json` and
`p2-free.json`; the summary below is `chain_eval.py --summarize`.

# Natural-jump chain against the oracle on P2 maps

For each span between automatic anchors (start, anchors, goal), the solver's block sequence is the touches of the
oracle's best route (landings plus stepping cases). Two modes:

- **Forced:** each span starts where the solver lands on its first block, with that landing tick's move (from the
  oracle's report). This checks the chain's physics: ticks and landing points, given the real entry state.
- **Free:** each span starts anywhere on its first block, heading along the guide path, at the chain's end speed of
  the span before. The free heading hands turns over for free, so forced is the trustworthy mode for turning spans.

Spans whose solver route turns more than 110 degrees (the generator's turnaround threshold) are counted apart: 4 of
298.

## Forced (294 spans turning at most 110 degrees)

| measure | result |
|---|---|
| solver's sequence reached by the chain | 276 / 294 |
| rank 1 among enumerated routes (spans with more than one route) | 23 / 25 |
| top 5 | 25 / 25 |
| chain ticks equal to the solver's | 175 / 276 |
| chain faster | 17 (11 openings from rest, 9 to 15 ticks; 6 by 1 tick) |
| chain slower | 84 (37 by 1 tick, 27 by 2 to 8, 20 by 10 to 14) |
| end landing within 0.25 of the solver's, along the solver's last jump | 229 / 276 (median 0.076) |
| end landing within 0.25, straight-line distance | 80 / 276 (median 0.583) |

The straight-line distance is large because either side of a straight path is the same landing for progress, and
the chain breaks such ties to the low edge while the solver often hugs the high one.

## Free (294 spans)

| measure | result |
|---|---|
| solver's sequence reached | 286 / 294 |
| rank 1 among enumerated routes | 18 / 25 |
| top 5 | 25 / 25 |
| chain ticks equal / faster / slower | 32 / 201 / 53 |

Free starts are optimistic by construction (any point of the first block, heading along the path).

## What the disagreements were, and what changed

Each of these was found by reading a span where the chain disagreed with the solver, with the solver's tick-by-tick
positions from its report:

- **Ceilings cut a jump only on the ticks the head is under them.** The chain had used the lowest ceiling over the
  box spanning both tops, which made seed 1's 4.75-block gap from under a ceiling unreachable.
- **Run ticks follow Minecraft's order.** The landing tick moves at the air's friction, so the first ground tick
  carries 0.91 of the landing move and later ones 0.546; a sprint 45 ground tick adds 0.13 (the solver's moves show
  0.1298 to 0.1300), not the 0.1274 of sprint without strafe. The jump tick's boost is the sprint jump's 0.3274 (the
  solver's moves show 0.3265 to 0.327). Run-ups are tried before every jump and hop, aimed at the landing or, when
  the line is blocked, at an obstacle corner (the solver runs out beside a wall before jumping past it).
- **Landing speed depends on how the jump was shortened.** The disc's free part is split into the jump tick's boost
  and the air ticks' sprint (their displacement and landing velocity shares come from the same closed forms). The air
  sprint is aimed to leave the most speed along the direction of progress, and the launch speed is chosen in the
  reachable range for the same reason. This reproduces seed 3's opening: a hop back to z 0.07 that lands moving
  forward, a hop to the block's edge, then the jump (the solver: z 0.05, then the edge).
- **Landing grids include both edges** (the x+ edge beside a wall was unreachable), obstacles allow 0.001 of float
  noise (the solver passes a wall 0.00024 inside its widened edge), and the reach allows 0.001 (the solver jumps at
  the closed form's exact maximum).

## Open

- **Openings from rest, 9 to 15 ticks faster than the oracle (11 maps).** On seed 1 the chain finds a 25-tick opening
  (one run tick, a hop to b1's edge with the boost turned about 37 degrees, then the jump) against the oracle's 36
  (hop back, hop forward, jump). An exact horizontal simulation with every tick's facing optimized (Minecraft's tick
  order, sideways drift included) lands it at z 7.631, 0.056 past b2's edge, at x 1.015 inside b2's width
  (`runs/learned-search/chain-eval/opening/opening2d.py`). So the oracle's 36 is not the fastest opening on seed 1:
  why its exhausted search did not find this one is not traced. The other ten maps are not checked one by one.
- **Unreached, 18 spans.** Momentum spans (three hops on a 1x1 block then a jump, 6 maps), head hitters (a 6-tick
  ceiling hop then a jump, 4), openings with three or four hops from rest (3), and turning spans of 96 to 104
  degrees (5). The momentum and head-hitter hops sit at the closed form's exact reach (the generator places hops at
  the limit by bisection); there the boost / air split's landing speed is about 0.005 short of the solver's
  per-tick control (seed 2: 0.214 against 0.2195), which leaves the next jump about 0.014 short.
- **Turnarounds.** 3 of the 4 spans over 110 degrees are unreached. Real11 b20 to b22: from b20's edge with at least
  0.36 speed toward b22 the chain lands it in 9 ticks, passing beside b21; it cannot build that speed on b20's
  2-block runway under the b16 / b17 ceilings, and routes revisiting b19 do not reach either.
