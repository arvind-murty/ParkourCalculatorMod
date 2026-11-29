Evidence from 2026-11-28: the oracle run in `runs/learned-search/p2-batch1/seed10/oracle` (its `report.md`, the
guide plan in `report.json.gz`, `interactionGate.exclusions`), and the chain plan checked with the solver's own
numerics (`runs/learned-search/chain-eval/investigate/solver_replay.py`, gitignored).

# P2 seed 10: the backward-move rule drops the direct jump to B3

The solver's backward-move rule (O10 in `docs/design/ANCHOR_POLICY_DECISIONS.md`) removes the fastest way from B2 to
B3. The oracle has to hop twice more on B2 and lands B3 at tick 57. The chain's plan lands it at tick 41, and that
plan exists in the solver's own numerics.

## Geometry

Player-centre areas are the block tops widened by the player's half width (0.3).

| Block | Role | Top (y) | Block x | Block z | Player-centre area |
|---|---|---|---|---|---|
| B1 | start | 1 | 0 to 1 | 0 to 3 | x -0.3 to 1.3, z -0.3 to 3.3 |
| B2 | on the route, not an anchor | 1.5 | 0 to 1 | 6.8125 to 7.8125 | x -0.3 to 1.3, z 6.5125 to 8.1125 |
| B3 | automatic anchor | 1.5 | 5.0625 to 6.0625 | 4.8125 to 5.8125 | x 4.7625 to 6.3625, z 4.5125 to 6.1125 |
| B4 | goal | 1.5 | 10.375 to 11.375 | 6.8125 to 7.8125 | |

The route goes up the z axis from B1 to B2, then turns to x+ for B3. B2 sits beyond B3 in z: every point of B3's
area is at least 0.4 lower in z than every point of B2's area.

## Anchor, guide point, direction of progress and target

These are four different things. In this map they disagree.

- **Anchor:** a block every route must land on. The automatic anchors here are B3 and the goal B4, and the search
  runs frame by frame: frame 0 is "reach B3 from the start".
- **Guide point:** one point per anchor, chained back from the goal. Each is the point of its anchor's landing area
  nearest the next guide point (`build_guides`, `src/parkour_solver/spatial/anchor_guides.py`). The start's is the
  initial position.
  - Here the points are (0.5, 0.5), then B3's x+/z+ corner (6.363, 6.113), which is nearest B4's point, then
    (10.875, 7.812).
- **Direction of progress (the guide leg):** the segment from one guide point to the next, reduced to a direction
  class (`leg_class`).
  - Within 22.5° of an axis, the class allows forward and both sideways moves.
  - Otherwise it is the quadrant's diagonal and allows only its two forward axes.
  - Every decision in the frame uses the same leg, wherever the player is.
  - Frame 0's leg runs from (0.5, 0.5) to (6.363, 6.113) at 43.8°: a diagonal, so the allowed moves are X+ and Z+.
    Z- is disallowed.
- **Target:** what one move lands on. From B1 that is B2; from B2 it is B3.

**Why only X+ (and Z+) when B3 lies on z-:** the class comes from the anchor leg, start to B3's corner. From the
start, B3 lies up and to the right. The rule never asks where B3 lies from the player's current position. Once the
player is on B2, which overshoots B3's z range, the next target lies in Z-, a direction this leg disallows.

## What the oracle tries

Frame 0, from the report:
- A hop on B1, then the jump to B2 (lands t21).
- From there, every landing on B3 is checked against the backward rule.
  - The rule measures from the decision's own solved point (`behind_decision`,
    `src/parkour_solver/reachability/service.py`).
  - It drops a landing area when reaching it needs more than 0.3 blocks of travel in a disallowed direction.
- The run-tick scan from B2 then finds nothing to keep ("no run count below the bound passed the screens").
- The oracle hops back on B2 to z 8.11 (lands t33), hops forward to B2's z- edge (lands t45), and jumps to B3
  (lands t57 at x 4.92, z 5.13).

## What the 0.3 margin prunes

2,392 exclusions with reason `behind_decision_point`. All are in frame 0, all are B3 landings (plain and lower), all
on the Z- side.
- Their need runs from 0.301 to 0.677 blocks.
- They cover every landing tick from 33 to 199.

Measured from any point on B2's area, B3 needs at least 0.4 of Z- travel, so a B3 landing can only pass from a
decision whose solved point has already moved past B2's z- edge. Inferred from the logged needs: the jump that passed
came from such a point, and the oracle's two extra hops are what put it there.

## The fastest plan found

The natural-jump chain's plan, with ticks counted from the start:
1. A hop on B1 to z 3.05 (lands t11).
2. A run tick, then the jump to B2 (lands t22 at x -0.05, z 6.513).
3. 7 run ticks on B2, then a jump to B3's x- edge (lands t41 at x 4.763, z 6.112).

That is 16 ticks before the oracle's t57.
- The solver's numerics confirm the plan exists in the horizontal plane: the last jump can land 0.165 past B3's x-
  edge, so it clears that edge with 0.165 to spare.
- The vertical timing is the chain's, which matches the oracle's on flat and +0.5 jumps.
- This is the fastest plan found, not a proven optimum.

The jump from B2 to B3 moves 4.4 in x and -0.4 in z. It is the 7-run-tick jump to the next anchor that the
minimum-run scan would generate, and the backward rule removes it from every decision on B2.

## Fix options

In the deferred-work register as S16:
1. Allow every direction in which the target itself lies (its area relative to the decision point).
2. Measure the leg per decision, from the decision point to the target's guide point.
3. Use finer guide points, so the leg follows the route's bends (P14).
