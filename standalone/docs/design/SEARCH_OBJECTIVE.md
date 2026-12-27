# Search order and node objectives

## Contract

- A complete route ranks by total ticks, then by the task's objective: `(ticks, -value)` for MAX, `(ticks, value)` for
  MIN. Every frame chooses its arrival the same way: fewest ticks, then best objective. At an anchor that objective is
  the stage's onward objective (`onward_objective`) scored on each arrival's own witness path, since each arrival
  solves its own direction (`DfsSearch::witness_rank`); nothing is re-solved for it. Solved siblings inside a frame
  rank by their distance to the next guide, not by an objective
  ([O13](ANCHOR_POLICY_DECISIONS.md#o13--only-competitive-siblings-are-expanded)). Run count only
  breaks a tie between finishes equal in both (the queue's priority key).
- Every node solve maximizes **position** along one horizontal direction one free tick past the program's last tick.
  That tick moves by the last tick's stored velocity plus a push its free facing makes constant, so the objective is
  the last tick's coast point, position plus velocity: `{axis: "X", sense: "MAX", customYaw, coast: 1}`
  (`direction_objective`, `coasting` in `search/anchors/policy.cpp`), its tick set to the program's ticks
  (`numerics/builders.cpp`, `numerics/disk.cpp`), type `COAST` (the types are in the
  [numerical solver reference](../reference/NUMERICAL_SOLVER.md)). Where a landing caps the last tick's position, the
  free tick still ranks the speed the program lands with. Only the sibling ranking (O13) also uses the free tick: programs, rows and witnesses
  end at the last tick, and every reader of the witness reads it there. A program on the goal (every anchor reached,
  standing on the goal face) keeps position at its last tick, which a route ranks on. The witness's velocity is the
  kept witness's, not the program's fastest speed or its position/velocity trade-off
  ([time-progress frontier](TIME_PROGRESS_FRONTIER.md#contract)).
- The direction depends on the node. A decision check, and an anchor arrival, aim from the program's end toward the
  next required anchor's guide set, an edge or a point (`AnchorScene::program_aim`). The end set is the guide set
  of the contact or face the program ends on (`AnchorScene::end_set`): the part of that contact's region nearest the
  target, each region rectangle clipped to the program's reach at that tick (`contact_set`). A stepping case ends on a
  face by the same rule, over the rectangles its own rows hold it over: the higher top, or a corner blip's or
  corner blip-up's lower face; an anchor is never placed in a corner's open region. Nothing falls back to an unclipped set; the
  clip accepts what the envelopes accept (an interval inverted by at most `kIntervalTolerance`), so a reach that does
  not contradict always leaves part of the program's rectangle. Before any landing the end set is the scene's initial
  point, the player's exact start, which reach doesn't bound. A program whose envelopes contradict builds no objective: they stop at the
  contradiction, and the screen's relaxed solve rejects it. Its point nearest the program's decision point is the end
  point. When that point is inside the anchor's turnaround the end set is placed again
  toward the anchor after it, and aims there. The aim runs from the end point to the target's point nearest it, a
  nearest pair of the two sets: across lined-up edges, their normal. When the end point is on the target the
  objective aims onward from the target (`onward_objective`). The final leg uses the task's objective. All live in
  `search/anchors/policy.cpp`; the node solve builds its objective from the gate's cached preparation and analysis. A
  child's creation screen has no objective: it only asks whether any controls meet the program's rows.
- The task's objective is `{"axis": "X"|"Z", "sense": "MAX"|"MIN"}`, default MAX X (`scene/objectives.cpp`), at the
  route's actual final tick.
- The search proves neither minimum ticks nor objective optimality: `minimumTicksProven` and
  `objectiveOptimalityProven` are always false in its report.

## Ranking

```text
total ticks = sum(selected transition durations) + sum(inserted run inputs)
rank for MAX = (total ticks, -objective value)
rank for MIN = (total ticks,  objective value)
```

A five-input route with one run tick beats a nine-input route with none. At equal elapsed time, a better objective
wins regardless of how flight and ground inputs are distributed. The objective tick comes from each candidate's own
length; it is never copied from a route with a different schedule.

A strict optimistic full-finish bound excludes a prefix whose completion bound exceeds the incumbent's ticks; a
prefix bounded at the incumbent's ticks stays eligible for objective improvement, but one already at the ticks of the final
frame's best scored finish waits in reserve until that finish fails its frame-end re-solve
([decisions](../DECISIONS_AND_PLANS.md), [execution reference](../ANCHOR_SEARCH_EXECUTION_REFERENCE.md)).

## Speed is not optimized

A node solve scores velocity only through its free tick past the end, along its aim. Two search decisions read the
witness's velocity: the launch-face fit
([O11](ANCHOR_POLICY_DECISIONS.md#o11--jumps-back-onto-the-launch-face-must-fit-it)) and the sibling ranking
([O13](ANCHOR_POLICY_DECISIONS.md#o13--only-competitive-siblings-are-expanded)). A second solve maximizing route-directed velocity while
bounding the position loss would expose a program's own position/velocity trade-off; it is not implemented. What a
landing's path could do at another landing's spot, speed included, is asked by solving it again there
([O14](ANCHOR_POLICY_DECISIONS.md#o14--a-landing-a-faster-one-beats-is-dropped)).

## Normal edge behavior

Minecraft checks support before the tick's horizontal movement. That movement can carry the player beyond the edge
while leaving the next input grounded and eligible to jump. This is ordinary movement and has no separate transition
name. Run-off means leaving the block without jumping and then falling.

The remaining-time bound's `movementAfterSupportCheck` covers the possible difference between the supporting position
and the later jump position (`search/bounds/remaining.cpp`). It only makes the bound conservative: it does not append
an input, invent displacement or change the forward model.
