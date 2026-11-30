Evidence from 2026-11-29: `tight_points.py collect` and `summarize` over the 467 exhausted oracle runs of
[hold-model-baseline.md](hold-model-baseline.md), plus two scripts over the same outputs. Outputs in
`runs/learned-search/` (gitignored): `tight/`, `tight-collect.log`, `tight-summary.log`, `takeoff-distances.log`,
`takeoff-by-held.log`, `takeoff-vs-landing.log`.

# Guide points read off solves

Every feasible record's problem can be rebuilt from its witness: replaying the witness facings reproduces the
witness positions exactly for 3,898 of 3,910 records. On those problems, 96% of the tight X and Z rows map to a block
face or an obstacle cluster. Of 4,525 jumps past an obstacle cluster, 2,572 pass a tight corner. Outside
turnarounds the forward edge of the take-off block binds at 5,504 of 16,431 take-offs onto another block (33%).

## Method

- **Rebuild:** `frame_facts tight` rebuilds each record's problem with `witness_problem`, the problem the independent
  replay builds, and replays the witness facings on it (`validate`).
- **Tight rows:** a row is tight when its slack is at most 1e-3, with the slack from the validator's own residual
  (`wall_slacks`).
- **Mapping:** `pkc::frame::tight_guide_points` maps a tight row in one of two ways.
  - A **support** row bounds a scheduled ground contact's region at that tick. The route's `contactEvents` give the
    tick, region and boxes.
  - An **obstacle** row lies on a face of a cluster of touching solids. Its guide points are the cluster's tight
    corners: the ends of the face that the player is at or past, or reaches before the next tick. Which tick
    doesn't matter, only which jump passes the corner. A face pressed only along its middle gives none (user,
    2026-11-29: corners only, whichever are tight).
- **Take-offs:** a take-off is the last ground contact tick before an airborne tick. Its forward edge is the region
  bound on the major axis of the displacement to the next ground contact.

## Reproduction and mapping

| Scope | Records | Reproduced exactly | Guide points | Support | Obstacle | Unmapped |
|---|---|---|---|---|---|---|
| All | 3,910 | 3,898 | 42,957 | 32,932 | 8,458 | 1,567 |
| Chosen arrival per frame | 2,836 | 2,827 | 30,374 | 23,722 | 6,195 | 457 |

The 12 records that do not reproduce are in p2a seed 36 and in archive maps i109, i111, i90, i168, i17, i195, i208,
i246, i300, i4 and i79. They have not been examined yet.

The solved problems name their rows `contact:region` (the region rows of a program's contact events),
`landing:<i>` and `initial:<i>` (route-level supports, and copies inside a leg's profile, where the index refers to
the sub-program), and `avoidance` (no block). `walk_off:<i>` and `contact_enter:<i>` exist only at route level and do
not appear in these encounter-group frames. So the mapping uses ticks, regions and faces, not names.

## Obstacle corners

Grouped by the jump that passes them (the flight ending at the next ground contact) and the cluster, there are 4,525
obstacle passes:

| Tight corners | All passes | Chosen arrivals' passes |
|---|---|---|
| 0 (face pressed only along its middle) | 1,953 | 1,224 |
| 1 | 2,510 | 1,727 |
| 2 (the path hugs the whole face) | 62 | 35 |

The zero-corner passes sampled by hand bind one tick mid-flight, beside the side face of a neighbouring block.

## Take-offs and the forward edge

The user's ruling (2026-11-29): the forward edge as the tight point for the tick before the jump applies in
turnarounds. Outside them, the anchor and obstacle guide points are generally fine. These runs have no turnarounds,
so the counts below describe ordinary jumps and test nothing about turnarounds.

| Take-offs | Count | Forward edge tight | Within 0.05 | Median distance |
|---|---|---|---|---|
| All | 25,767 | 5,504 | 7,197 | 1.517 |
| Onto another block | 16,431 | 5,504 | 7,193 | 0.154 |
| Back onto the same block (hops) | 9,336 | 0 | 4 | 3.253 |

At the tick before the take-off no forward edge is tight (0 of 9,319).

By ticks held on the take-off block (consecutive ground contacts on it before the take-off), onto another block:

| Held | Take-offs | Forward edge tight | Within 0.05 |
|---|---|---|---|
| 0 | 10,355 | 3,686 (36%) | 4,491 (43%) |
| 1 | 1,297 | 550 (42%) | 749 (58%) |
| 2 to 3 | 1,889 | 263 (14%) | 514 (27%) |
| 4 or more | 2,890 | 1,005 (35%) | 1,439 (50%) |

Of the take-offs more than 0.3 from the forward edge, 5,595 lead into jumps of more than 3 air ticks and 1,195 have
the other axis's edge tight. In the ten sampled by hand, the take-off sits a full block length (1.6) from the forward
edge: the route lands at the back of the block and jumps on the landing tick, so it never reaches the forward edge.

## Not yet done

- The Real11 b20 to b22 check (zero-held corner, slide along b20's x- edge, b19's z+ edge), a turnaround.
- Reading 10 chosen frames by hand against the user's guide points.
- The 12 records that do not reproduce.
