# Comparing candidates: ticks, inputs and progress

How the search orders and protects intermediate candidates, and what a node witness's position and velocity mean.
The node objective itself is in [search objective](SEARCH_OBJECTIVE.md).

## Contract

- Intermediate candidates are ordered by `(T, -J, tickCost, id)` (`priority_key` in `search/comparison.cpp`): fewest
  elapsed ticks, then most jump inputs, then fewest run inputs (fewest air inputs in a turnaround). Processing
  priority never authorizes pruning on its own.
- A slower compatible candidate is protected from deferral when it has more jump inputs or fewer run inputs (fewer air
  inputs in a turnaround) than its peer (`count_protections`). Raw extra air or run inputs are no protection.
- The search compares position and velocity in two places only. A sibling group's solutions share one schedule and are
  ranked by where they end ([O13](ANCHOR_POLICY_DECISIONS.md#o13--only-competitive-siblings-are-expanded)). Across
  schedules no two witnesses are compared: a slower landing is dropped when a faster path, solved again, can end on its
  spot at least as fast ([O14](ANCHOR_POLICY_DECISIONS.md#o14--a-landing-a-faster-one-beats-is-dropped)).
- Arrivals that tie on ticks are chosen by the node objective, which is position along the guide direction at the last
  tick.
- A node witness's velocity (`decisionVelocity`) is the velocity of the one witness the search keeps, from that
  position-maximizing solve (position one free tick past the end, [search objective](SEARCH_OBJECTIVE.md#contract)).
  It is not the program's fastest possible speed or its position/velocity trade-off.
- Absolute-tick position and velocity are not comparable across different ground, air and jump schedules, and equal
  counts do not establish equal schedules.
- A missing count is null, never zero: a label counts inputs only when the profile covers the interval.

## Definitions

For a compared interval of a program (`comparison_label`):

```text
schedule  = per input: J (grounded jump), R (grounded, no jump) or A (airborne)
J, R, A   = the counts of each
T         = the interval's end tick
tickCost  = A in a turnaround, else R
priority  = (T, -J, tickCost, id)
protect(c, peer) = J(c) > J(peer) OR tickCost(c) < tickCost(peer)
```

Jump count means actual takeoff inputs, not all airborne inputs or ignored mid-air jump presses. Run count includes
grounded non-jump inputs already in the composed profile.

## Comparing position and velocity correctly

Any further comparison of two witnesses' positions or velocities must follow these rules (the design record and Real11 measurements
are in [research](../../research/time-progress-labels/DESIGN_RECORD.md)):

- Measure position and velocity of one state from one accepted witness; never combine the best position of one solve
  with the best velocity of another.
- Project on a shared route direction d chosen before comparing: forward position `s = d·(p − a)` and forward velocity
  `u = d·v` for an anchor a; keep lateral components too. Speed `|v|` alone cannot tell forward momentum from sideways
  or backward movement.
- Compare at a common clock only for identical ground/air/jump schedules; across schedules compare at a shared map
  event (same block or portal and contact phase), keeping elapsed time in the label.
- Unknown measurements never count as bad ones.

A retention rule on these values (the protections the removed common-clock search used) is deferred work, not current
behavior ([deferred-work register](../DEFERRED_WORK.md)).
