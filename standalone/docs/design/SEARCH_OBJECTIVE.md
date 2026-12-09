# Search order and node objectives

## Contract

- A complete route ranks by total ticks, then by the task's objective: `(ticks, -value)` for MAX, `(ticks, value)` for
  MIN. Every frame chooses its arrival the same way: fewest ticks, then best objective. At an anchor that objective is
  the stage's onward objective (`onward_objective`) scored on each arrival's own witness path, since each arrival
  solves its own direction (`DfsSearch::witness_rank`); nothing is re-solved for it. Run count is accounting, not a
  ranking key.
- Every node solve maximizes **position** along one horizontal direction at the program's last tick. The objective is
  `{axis: "X", sense: "MAX", customYaw}` (`direction_objective`), its tick set to the program's ticks
  (`search/engine.cpp`, `numerics/disk.cpp`), its type `POSITION` by default (`numerics/model.cpp`; the types are
  in the [numerical solver reference](../reference/NUMERICAL_SOLVER.md)). It does not
  optimize speed: the witness's velocity is the kept witness's, not the program's fastest speed or its position/velocity
  trade-off
  ([time-progress frontier](TIME_PROGRESS_FRONTIER.md#contract)).
- The direction depends on the node. A decision check, and an anchor arrival, aim from the program's end point toward
  the next required anchor's guide point (`AnchorScene::program_objective`). The end point is the guide point of the
  contact the program ends on (`AnchorScene::end_point`): the point of that contact's region nearest the target, each
  region rectangle clipped to the program's reach at that tick (`contact_point`). When that point is inside the
  anchor's turnaround it is placed again toward the anchor after it, and aims there; when it is the target itself the
  objective aims onward from the target (`onward_objective`). The final leg uses the task's objective. All live in
  `search/anchors/policy.cpp`; the child screen and the node solve build the same objective from the gate's cached
  preparation and analysis, so the node solve reuses the screen's decided relaxation.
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
prefix bounded at the incumbent's ticks stays eligible for objective improvement
([decisions](../DECISIONS_AND_PLANS.md), [execution reference](../ANCHOR_SEARCH_EXECUTION_REFERENCE.md)).

## Speed is not optimized

No node solve optimizes velocity; the one search decision that reads the witness's velocity is the launch-face fit
([O11](ANCHOR_POLICY_DECISIONS.md#o11--jumps-back-onto-the-launch-face-must-fit-it)). A second solve maximizing route-directed velocity while
bounding the position loss would expose a program's own position/velocity trade-off; it is not implemented, and
position/velocity retention is deferred (S14 in the [deferred-work register](../DEFERRED_WORK.md)).

## Normal edge behavior

Minecraft checks support before the tick's horizontal movement. That movement can carry the player beyond the edge
while leaving the next input grounded and eligible to jump. This is ordinary movement and has no separate transition
name. Run-off means leaving the block without jumping and then falling.

The remaining-time bound's `movementAfterSupportCheck` covers the possible difference between the supporting position
and the later jump position (`search/bounds/remaining.cpp`). It only makes the bound conservative: it does not append
an input, invent displacement or change the forward model.
