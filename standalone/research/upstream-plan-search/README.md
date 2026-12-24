# How upstream's plan search works, and how it compares with ours

Written 2026-12-24. Upstream is Leg0shii/ParkourCalculatorMod at `fb57a23e4` (`feature/route-n2-small`); ours is at
`a7f244f6d`. Upstream has more than one search; this covers the **plan search**, the one closest to ours. Class names in brackets are
in upstream's `core/src/main/java/de/legoshi/parkourcalc/core/routesearch`.

**How to trust this.** "Measured" means we ran it. "Upstream says" is their claim. Everything else is from reading the code,
and its constants change often.

## Contents
1. The idea in one page
2. The maps: which positions are possible
3. Listing routes
4. The guessed path
5. The relaxed check
6. The second check, which tries sides
7. The exact solve
8. Queue, lengths and learning
9. Worked example: A to B around C, in both solvers
10. Comparison with ours
11. What we measured
12. What we concluded

## 1. The idea in one page

Upstream fixes the **total number of ticks** and asks whether any route takes exactly that long. It starts with the shortest
length that might work and also opens longer ones.

1. **Map.** Merge block tops into faces and mark where the player's body fits, in 0.1-block cells.
2. **Flood forward** from the start: where can the player be at each tick?
3. **Flood backward** from the goal: from where can the goal still be reached in exactly n ticks?
4. **List** complete routes that fit both: which face, landing tick, leaving tick, and how it leaves.
5. **Guess a path** for each route through the stored cells.
6. **Relaxed check.** Let each tick push in any direction up to full strength, and measure how far the route misses its limits.
7. **Exact solve.** Turn good candidates into real facings on simulated movement.
8. **Replay** on their copy of the game's movement. Only this counts as success.

A found route drops every length that isn't shorter.

## 2. The maps

**Faces** (`PlanMap`, `PlanSurface`). Rectangles are already grown by the player's half-width. Tops of equal height that touch
within a player's width are one face. "Perches" are extra standing places in mid-air beside a block, where the game can leave
the player after a step.

**Heights are exact.** Vertical motion doesn't depend on facing, so the height at each tick of a jump is known for each way of
leaving and each ceiling hit. Only x and z are uncertain.

**Forward flood** (`PlanForward`, `PlanReach`). For each tick and face it stores:
- a set of cells;
- one top speed, used in every direction;
- an x and z range for position and for speed (`PlanDrift`), which keeps momentum;
- a rounding remainder, so rounding doesn't build up.

One tick of flight:
1. Grow the set by a circle of radius `speed + push`. The next speed is that distance times drag.
2. **Remove cells where the body would be inside a block** at that tick's height. A cell counts as free unless it is wholly
   blocked. This is why the set flows around both sides of an obstacle.
3. Cut to the x and z position ranges.
4. Rising: branch for each ceiling that could be hit. Falling: branch for each face whose height is crossed under some cell.

Routes that reach the same face on the same tick are merged: the cells are joined, with the higher top speed and the widest
ranges. So the set mixes positions and speeds that may not occur together.

**Backward flood** (`PlanBackward`). `layer(n)` holds, per face, the cells from which the goal is reachable in exactly n ticks.
- n = 0 is the goal's cells. Each next layer adds one tick of standing, a step, or the take-off of a flight that lands in a
  layer already known. Blocked cells are removed here too.
- It assumes top speed throughout and doesn't know the arriving speed.
- It depends only on ticks *left*, so one table serves every length.

**Joining them** (`PlanSift`, `PlanAlive`). For length T, a state at tick t must lie in `layer(T - t)`. This shows which
(tick, face) pairs are alive and when leaving is useful. Without it, every extra run tick, hop or detour would survive to the end.

**Is it exact?** No. It is built to be too generous, but it can lose a route (section 11).

## 3. Listing routes

`PlanTree.descend` walks depth first. On each face, at each tick, it tries leaving, then staying one more tick.

| Way of leaving | Rule |
|---|---|
| Jump | from any standing cell |
| Walk off | only from cells off the solid support |
| Step | onto a face at most 0.6 higher, or slightly lower, in one tick |
| Step while falling | lands on a lower top and rises onto one beside it, at most 0.6 above the feet |
| Jump onto a top 0.42 to 0.6 higher | its own two-tick move, optionally followed by a step |

- A landing keeps only cells inside the backward layer for the ticks left. If none remain, the branch ends.
- Every surviving leave tick is its own route. **There is no "best" way from A to B**: the shortest total that works wins.
- Which side of an obstacle the route passes is **not** part of it.
- A start that led nowhere is remembered and skipped if met again.
- Waiting on the goal is allowed. So length 18 also lists "land at 17 and wait a tick".
- Limits: 3,000 plans and 400,000 work per list, growing each round. If a list is cut, face orders are ranked and up to 16 get
  lists of their own (`PlanOrderTree`, `mostOrders`).

## 4. The guessed path

The relaxed check needs a rough path, mainly to decide which side of each obstacle to use (`PlanDraft.place`, `trail`).

**First guess: walk backward from the goal.**
1. Start at the centre of the goal at the last tick.
2. Go back one tick and take the cell of that tick's set **nearest to the point just chosen**.
3. Repeat to tick 0.

It avoids obstacles because their cells are missing. **It picks a side by itself:** behind an obstacle, the set only has cells
near the ends the flood came around, and the nearest one wins. It knows positions only, so it may need impossible turns.

**Other guesses**, tried if the first still misses:
- evenly paced: spreads each jump evenly over its ticks, then snaps to allowed cells;
- one per rectangle of a face made of several.

If two neighbouring points are more than 0.75 apart, that stretch is rebuilt with steps of at most 0.55 (`joined`).

**From guess to a first path.** The two checks do this differently:

| | Relaxed check (`PlanRelax.along`) | Second check (`PlanWholeSolver.toward`) |
|---|---|---|
| Method | finds pushes that follow the guess's positions as closely as possible, with a cost for large pushes | faces from the guess at tick t toward the guess at tick t + 3 |
| Strength | cut to the player's real strength | full strength |

The result lags behind the guess, because the player has momentum. The first obstacle sides are read from **this path**, not from
the guess.

## 5. The relaxed check

`PlanRelax`, called through `WindowDescent.relaxOnce` and `PlanSolver.screen`.

**Unknowns:** one x/z push per tick, at most that tick's strength. Our Clarabel problem uses the same relaxation.

**What it minimises:**

`sum of (how far each limit is broken)² + 36 × sum of (push above strength)² + pull × sum of (push - guess's push)²`

- Limits: be on the face at take-off and landing, be under a planned ceiling, be on the chosen side of each obstacle, and finish
  on the goal.
- **No goal to maximise.** It asks "how far short is this?", not "how far can it get?".
- The **pull** compares pushes, not positions. It goes down in stages (3, 1, 0.3, 0.1, 0.03, 0.01, 0.001, then to 0.00001) and is
  left out of the reported miss. It picks one path when many fit, and keeps the solve steady.

**The miss** is the square root of the summed violations. 0.05 is roughly "5 cm short", but not an exact distance.

**Obstacle sides** (`WindowRows.addBox`). For each tick where the body overlaps an obstacle's height:
- outside the obstacle, it uses the side the path is on;
- inside it, it uses the nearest way out;
- x moves before z in the game, so near a corner it may also need z to be clear one tick earlier.

After each solve the sides are read again from the new path, up to 16 times. So the tick where the corner is passed isn't chosen.
It is simply **where the limits change** from "in front" to "beside", and it can slide between solves.

**The solver.** Newton's method with a line search. A tick only affects the next one, so each step is one pass backward and one
forward over the ticks, with no matrix to factor.

**It can prove "impossible".** The remaining violations act as weights that show no push could meet the limits (`prove`). The
proof only covers the current sides and speeds. Most refusals use the thresholds below, not the proof.

| Miss | What happens |
|---|---|
| under 0.01 | exact solve at once |
| 0.01 to 0.15 | waits for an exact solve, nearest first |
| 0.15 or more | refused, after some retries |

## 6. The second check, which tries sides

`PlanCorners` with `PlanWholeSolver`. Every route that starts on the ground and reaches the normal check is queued for it. It has
a limited share of the work, so some never get a turn. This is the part **closest to our repair tree**.

1. Solve without obstacle limits, starting from the guess's facings and weakly pulled toward them.
2. Find the tick where the path is **deepest inside** an obstacle.
3. Make one copy per side for that tick, skipping sides that can't be reached by then. The nearest way out goes first.
4. Solve the copies, and repeat on the best one.
5. Drop a copy once its miss reaches 0.001. More limits can't make it fit better.

It stops at the first copy with no overlap and sends it to the exact solve. If none are left, the route is refused. The limit is
200 solves per round.

## 7. The exact solve

`WindowDescent`. It changes only the **facings**. The jump tick, landing tick and keys come from the route, though retries may
weaken the push on some ticks.

1. Turn each relaxed push into a facing. A push below full strength is turned alternately left and right, so the extra cancels out.
2. Simulate with the real movement formulas. Obstacles are not solid here, only limits, and the planned take-offs and landings are
   assumed to happen.
3. Measure every broken limit, with obstacle sides read again from this path.
4. Work out one change to **all** facings together (damped Newton), and keep it only if the total violation drops. Up to 40 rounds.
5. Stop early if a straight-line estimate shows these limits can't be met.
6. Near misses get repairs: turn one tick, small random changes, the other side of the 0.005 speed cutoff, touching a wall on
   purpose, and rounding facings to the game's sine table. Misses under 0.01 also get a search for the most room (`PlanEdge`).
7. Replay with solid blocks.

"Solved" means the replay landed. **A failure proves nothing**; it is a local method. Upstream says about 95% of routes that land do
so from the first start.

## 8. Queue, lengths and learning

- Shorter lengths go first, but several are open at once. The usual range is 24 ticks past the first possible length. The cap is
  110 by default.
- **Dead ends** (`PlanDeadEnds`): when 8 routes with the same opening miss by 0.3 or more, that opening is skipped.
- **Timings** (`PlanTimings`): if 8 screens of one face order in a row don't improve and the nearest misses by over 0.06, its other
  timings wait.
- **Stretching** (`PlanLeaps`): the 3 nearest misses are retried with one more tick per jump.
- It can say "shortest for the known moves" when nothing is left. That is careful testing, not a proof.

## 9. Worked example: A to B around C

Player's centre, faces grown by the half-width. Start at (0.5, 1.5), standing still. A flat jump takes 12 ticks.

- A: x -0.3 to 2.3, z 0.7 to 3.3. B: x 4.7 to 6.3, z 0.7 to 2.3, same height.
- C: a pillar too tall to jump, x 2.7 to 4.3, z 0.7 to 2.3, straight in the way.

**Both solvers find 17 ticks without C and 18 with it.** (Measured.)

**Upstream**

| Step | Length 17 | Length 18 |
|---|---|---|
| Routes listed | jump after 5 run ticks | jump after 5 and wait on B; jump after 6 |
| Relaxed check | misses by 0.015, kept | jump after 6: miss 0 |
| Exact solve | fails after 53 tries, 0.024 short | lands with no adjustment |
| Second check | refused, every side tried | not needed |

Final limits for C at length 18: `x ≤ 2.7` for ticks 6 to 8, `z ≥ 2.3` for ticks 8 to 15, `x ≥ 4.3` at tick 16.

Second check, run directly on the route that jumps after 6:

| Solve | Result |
|---|---|
| No limits for C | fits, but is 0.097 inside C at tick 9 |
| Tick 9 on the -x side | fits, but is then 0.087 inside at tick 10 |
| Tick 9 on the +z side | fits with no overlap, so it stops |

The -z side was never tried. The path ends at x = 5.19.

**Ours**
1. Solve 17 with no obstacle: the straight path hits C's -x face in the move from tick 8 to 9.
2. Try each corner: be at `x ≤ 2.7` and past one end of the face at tick k. Reach allows k = 8 or 9, on both sides. All four are
   infeasible.
3. Solve 18 and hit the same face. Now k = 8, 9 or 10. Ticks 8 and 9 work on both sides, and 10 on neither.
4. Keep the furthest: tick 9, x = 5.256. 12 solver calls in all, plus the final checks.

Upstream's path ends at x = 5.135 in the normal search, because it stops at the first path that fits.

## 10. Comparison with ours

| | Upstream | Ours |
|---|---|---|
| Search | complete routes of a fixed length, shortest first | anchor by anchor, solving after every decision |
| Prunes with | position and exact ticks left | reach ranges, a yes/no screen, then a solve of the route so far |
| Reach | cells shared by all routes, blocks removed, keeps momentum | one box per tick for one route, ignores blocks, forgets momentum |
| Relaxed solve | any path that fits, reports a miss | the furthest path, feasible or not |
| Obstacles | all nearby ones from the start; side read from a path | added after a hit; each corner and tick is its own branch |
| Obstacle limits | on every tick beside it | only at the corner tick; later hits are repaired separately |
| Real facings | Newton on simulated movement | more relaxed solves that push toward full strength |
| When a complete route fails | knows how far it missed | not needed: earlier decisions were already solved |

## 11. What we measured

**The maps can lose a route, rarely.** 20,000 random real paths of at most 30 ticks, in random stone and slab scenes: 2 were lost,
both with the player standing in mid-air. One followed a step that seems to clip a block's corner. The other had a side hit and
wasn't traced. Grid rounding could lose one in theory; we didn't see it. The relaxed check scored 5 of them 0.15 or worse.

**The relaxed solver is fast.** 600 made-up jump chains, median time per solve, the solver only:

| Ticks | Upstream | Our Clarabel solve, with setup |
|---|---|---|
| 24 | 0.002 ms | 0.44 ms |
| 48 | 0.007 ms | 0.68 ms |
| 96 | 0.016 ms | 1.34 ms |

- Its proof was right on all 600: it proved all 252 impossible chains and none of the 348 possible ones.
- 138 of the 252 impossible ones missed by less than 0.15, so upstream would pass them on to the exact solve.
- Upstream's whole check, with obstacles and retries, took about 0.06 ms on 21 to 30 tick routes that pass and 0.6 ms on ones it
  refuses.
- In a separate study, on 3,106 problems from our own search, its method gave 64 wrong "yes" answers. A solver of Clarabel's kind
  using the same two passes had none, and was 7 times faster than Clarabel. That study's logs aren't in this directory.

**The guess was good in small scenes.** 90 routes around one pillar, each with 3 starting points. The default landed whenever any
of them did. On 2 routes another starting point failed where the default landed.

**Real11 extended: upstream doesn't finish it.** (A separate run with 4 threads; its logs aren't in this directory.)
- It reaches b7 at tick 63 in under a second. Our only recorded point is 64, which isn't an optimum.
- It finds nothing for b20 in 60 s, or for b22 in 300 s. A b20 route does exist: 79 ticks.
- Cause: its maps say b20 could be reached by tick 64, 15 ticks too early. It spends its time on face orders that skip b7, and the
  right order ranks below the 16 it tries. With 64 orders it finds b20 at tick 80.

**Cells don't catch programs that die in our repair.** Real11 extended, 300 solver calls, 198 solved programs. 22 died in repair,
using 44 relaxed solves. A rough cell check with blocked cells removed, run on each program's fixed ticks, refused **none** of the 22
and none of the 176 good ones. Starting from the solved position and speed at the jump that hits caught 1. A control with a fake
wall refused 190 of the 198. These programs die narrowly, because of speed and direction, which cells don't link to position. The
rough check left out the landing rules of grinds, slab boosts and corner cases.

## 12. What we concluded

None of this is approved work.

**Worth investigating**
- Keep momentum in our envelopes. `tick_movement` in `native/cpp/src/envelopes.cpp` adds 0 to every tick's speed range, so over one
  12-tick jump started at 0.30 speed we allow 1.48 blocks more travel backward than upstream does.
- A solver that uses the two passes over the ticks, instead of Clarabel.
- The backward map as a stronger finish bound. Measure first: upstream's maps were 15 ticks too generous at b20.
- Their exact facing solve as a quick first try for our full-strength step, falling back to today's method.
- A test that plays random legal moves and checks that our screens never refuse them. We used upstream's version of this test.

**Not worth taking**
- **Guessed paths to choose sides or drop programs.** They prove nothing, and our repair tree finds better paths.
- **The miss as a signal.** Upstream needs it because it only checks complete routes. We solve after every decision and want a
  strict yes/no screen.
- **A cell check before repair.** See the measurement above.
- **Fixed-length search.** It would be a redesign, and it is what goes wrong at b20.

## Evidence

| Path | What |
|---|---|
| `example/abc.json`, `example/ab.json` | the scene of section 9 for `pkc_solve`, with and without C |
| `example/ours-debug.txt` | our solve, step by step |
| `example/upstream-length-17.txt`, `example/upstream-length-18.txt` | upstream's maps, guesses, relaxed passes and exact solve |
| `example/upstream-second-check.txt` | every branch of the second check |
| `example/guess-grid.txt` | the 90 routes with 3 guesses each |
| `bench/RelaxBench.java`, `bench/clara.cpp`, `bench/solver-compare.txt` | the 600 chains in both solvers, and the timings |
| `bench/OracleBench.java`, `bench/oracle.txt` | the 20,000 random paths |
| `bench/screen-times.txt` | timing of upstream's whole relaxed check |
| `repair-deaths/` | repair deaths on Real11 extended, the cell check, its variants and the fake-wall control |

The Java drivers compile inside upstream's `routesearch` package at `fb57a23e4`. The upstream traces came from temporary prints added
to its classes, which aren't kept here.
