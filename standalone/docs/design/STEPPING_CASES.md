# Stepping terminology and cases

## Contract

- The stepping type generates normal step, step over, slab/stair boost, blip, blip-up, corner jump cancel, corner blip and corner
  blip-up; the ceiling type generates ceiling hits and grind. No other step branch is a movement type.
- Case geometry follows the exposed scene surfaces: sides only where exposed at the feet height, corners only at
  convex corners, regions on merged top faces.
- A normal step, slab boost or corner jump cancel takes off outside every ceiling leaving less than 1.8 of room over
  the higher top: generation builds no rows for it; the repair's take-off check finds such a ceiling over a solved
  take-off and the repair takes the take-off out from under it.
- No stepping case touches a merged top face the route has already left; grinds and ceiling hits may.

The user's definitions of the stepping vocabulary and cases. The named cases are the movement types; Minecraft's internal step branches are not enumerated as separate types.

## Tick terminology

This section is the reference for movement timing. Read it before reasoning about when a jump, landing or step happens, and write the case out tick by tick in these terms: each position state, its label, its feet height, and the input that moves it.

- **Ticks are position states.** Input t moves the player from state t to state t+1.
- **Phases:** each input moves Y first, from its start state's X/Z, then X, then Z, clipping at the nearest face each time (`scene/static_collision`, the envelopes' Y, X and Z phases). A landing's downward Y move is therefore decided at the start state's X/Z: horizontal movement in the same input comes after it.
- **Landing tick L:** the last air position tick before the lower block's landing/contact would resolve. The player is over the face at L.
- **Grounded tick G:** the following position tick, G = L + 1: the input from L moves Y down from L's X/Z onto the face. A stepping case can change the resulting height on G.
- **Jump tick J:** the position tick after applying the jump impulse. Usually feet Y is about 0.42 above the jumping block; step/ceiling cases can change that result.
- **Jump input:** the input applying the impulse. With the existing pre-input indexing, input t produces position state t+1, so J = t+1.
- **J can be L.** When a case cancels or spends the jump's rise at J and J is over a face at that height, J is the landing tick and J + 1 the grounded tick: two-input airtime.
  - A slab boost's J is over the higher top at its height, so the one air input after it lands. On that landing tick the player can step up again, a blip-family ending: up a stair of two half blocks in two ticks.
  - A grind's or corner jump cancel's J keeps the take-off height. It lands on the next input only where a face at that height lies under J: under the underside for a grind, past the corner for a corner jump cancel. Nowhere else can that face be reached, since the next input's Y move starts at J's X/Z and the feet are below that height after it. Otherwise J is an ordinary mid-air state, and the fall that follows is a separate landing.
- **What movement is legal** comes from the code, never from a recollection of Minecraft: the movement simulation (`replay`, `movement/normal`; `trace_ladder_schedule`, `vertical`), each case's validity conditions (`vertical_step`, `vertical`), the case rows the generators build (`movement/generation`, `movement/cases`), and the collision replay (`scene/static_collision`). Each vertical path is simulated once: a free jump or fall from rest at a height by `SceneGeometry::free_trace` (which the face table, the transfer table and the approach read), and each whole move by the transfer table from rest on the launch's feet (`FlightEnding::trace`, `GroundMove::trace`, `TransferTable::run_tick`), which every variant of the move shares; generation never simulates a move, and a decision not at rest on its launch is an error (`require_rest`).

The position label does not change the input's movement constants. The input producing a normal jump tick begins grounded; the input producing a blip grounded tick begins airborne.

"Hit" names obstacle hits only: wall collisions (`hit`/`hitInputs` masks, especially on ladders), ceiling hits and the repair tree's hits. The tick after a landing is the grounded tick, and the case events' timing key for it is `grounded` (a normal step's event still writes `hit`).

Terms that differ in code:

- Internal `JumpPhysicsInputs.jumpTick` names an impulse-applying input, not the user's resulting jump position tick. Preserve its API meaning and translate explicitly.
- Internal route event `landing` commonly denotes the resolved contact/end state G; the standard pre-landing support check is on L. Use explicit L/G names.
- Blip and blip-up differ by the landing/higher-height relation and hit result.
- **Grind** means the specified ceiling jump-cancel variant. One occurrence is sufficient; the code does not require repetition.
- Jump cancel remains an umbrella description, not a synonym for only slab boost or only grind. The mirrored external reference uses broader wording; the definitions here are authoritative.

## Accepted cases

Let a be the lower block's height, b the higher block's height, yL the landing-tick feet height, and yFreeG the next feet height from ordinary air Y movement without a Y obstacle. The lower block's usual landing-tick X/Z constraint remains present where landing is required.

### Normal stepping

Grounded movement rises by at most 0.6. All inputs in this movement are run inputs; there is no invented air tick or jump impulse. Use the appropriate before/after block constraints. The take-off is outside every low ceiling (below), by the repair.

What the move ends on makes it this step, not the side it meets: with no floor under the feet the tick's Y phase drops them by 0.0784 first, and a lower block's side in front of the top starts the same step onto it. The same holds for a slab boost.

**A step onto a top as high as the feet** (`GroundKind::level_step`, the same case with no rise) crosses a gap in two
ticks: a run tick carries the player off the launch face, still grounded, and on the next one the Y phase drops the feet
just below the target's top, so its side is met and the step ends on the top at the old height. The state before the step
is over neither face. Over the target already, the move is a walk-off that lands on its first input instead; over the
launch, the player only walks on. A ceiling never stops it, as nothing rises. Between two rectangles of one face, over a
notch or gap of it, the same step is a run tick, not a move to another face.

**A step over a slightly lower top** (`step_over`): the same move onto a top lower than the feet by less than the drop of
the tick off the edge (0.0784, `kRestFall`). The side is still met, and the step comes back down to where it rose from:
the player ends grounded at the old height, over the lower top with nothing under the feet, a pretend face as after a
blip-up. They leave it on the next input, by a jump from that height or a walk-off that lands on the lower top at once.
Lower than that drop, the feet pass over the top's edge and the move is a walk-off.

### Slab boost / stair boost

A stair boost and a slab boost are the same move: one case, `slab_boost`, whatever the higher block is. Every rule that
names a slab boost covers stair boosts.

The position before the jump tick is on the lower level. The jump tick is on the higher level, with the specified rise approximately 0.42 through 0.6. The jump impulse and usual jump horizontal movement apply, while stepping changes the Y outcome: the feet end the jump tick at the higher top's height with no rise left. One air input follows the jump and lands on the higher top, the ordinary two-input airtime: the slab boost's move is both inputs, ending grounded on that top. Its landing tick (the tick before the ground) is the jump tick, where the case's own rows already hold the player over the top, so the landing adds no reach check or rectangle choice of its own. A flight that would leave the top on that air input is not a slab boost.

**Take-off ceilings (normal step, slab boost, corner jump cancel).** Minecraft's step rises from the take-off box, so a ceiling above it that leaves less than 1.8 of room over the higher top (expanded underside below b) stops the rise short. A slab boost or corner jump cancel is then a normal jump in front of a wall, with that ceiling handled as an ordinary ceiling hit. The take-off of these cases must be outside every such ceiling. Generation builds no rows for it (a ceiling covers only some arrivals' take-offs, so its rows would make the case's variants depend on the arrival): after a solve, the repair's take-off check (`takeoff_ceiling`, `search/repair`) finds an underside over the solved take-off point between the take-off feet and the higher top's plane, and the repair leaves that ceiling by its ways off at the take-off, sorted toward the position after (the higher top's rectangle; a corner jump cancel's region past the corner) ([avoidance passages](AVOIDANCE_PASSAGES.md#stay-back-or-go-past)). Grind already enters from outside its ceiling.

### Blip

The higher block is a standard wall on L, and the player keeps clear of its exposed sides there. A wall hit is not part of a blip: a hit followed by a blip is modelled as a hit, then a blip, which only the backward search [plans](BACKWARD_SEARCH.md#planned-wall-hits).

The ordinary air schedule lands on the lower level, and the resulting grounded tick steps to the higher level. Require 0 <= b-yL <= 0.6. The landing tick satisfies the lower landing constraint; the grounded tick additionally satisfies the higher block's X/Z condition and yG=b. The movement producing G is still air movement. Normal grounded movement/jumping follows from the higher level.

### Blip-up

Require yL>b and yFreeG<a, so the lower landing actually happens on this input rather than leaving another air tick. The grounded tick moves into the higher-block region but retains the landing-tick height: yG=yL>b. It is grounded for subsequent movement despite being above the higher surface.

The blip-up case ends at that grounded state. A jump taken from it starts at the elevated height; its resulting position is the next jump tick. With no jump, use the normal run-off continuation: one ground-regime input, then air as needed until another vertical landing/step. Do not extend a special blip-up mode across that continuation or invent a support at yG.

That grounded state is a pretend face: the higher top's face at yG, with nothing under the feet (no terminal support). The next flight launches from it and its reach is measured from yG ([obstacle relevance](OBSTACLE_RELEVANCE.md)). It holds no runs: the player leaves it on the next input by a jump, a walk-off (the ground-regime input above, which already falls) or a ground step, so the take-off search offers it only those, with no run ticks before them.

### Grind

The tick before the jump tick is outside a low ceiling; the jump tick is under it. The available head clearance is less than the nominal 0.42 jump rise. This stepping/ceiling combination cancels the rise entirely, so the jump tick has the same feet Y as the preceding tick, followed by one air input and ordinary continuation. With a flat floor that following input lands, giving the same two-input cycle as a stair boost. Different floor geometry can produce a longer ordinary continuation.

This differs from an ordinary ceiling hit: a ceiling hit can leave a positive rise up to the ceiling, and can occur while already under it or later in the jump. The grind's specified entry geometry and zero-rise result must be retained.

### Corner jump cancel

This is an X-facing corner avoidance case. The obstacle is about 0.42-0.6 above the lower level. The position before J is in front of the obstacle's X face; J clears its Z edge. Upward velocity is cancelled as in a grind, with the usual subsequent gravity/carry. It needs nothing under J: generation builds it whole, the cancel then its ending, as one move from the ground. Where a face at the take-off height continues past the corner under J, that landing's landing tick is J, the same two-input airtime as a grind or stair boost; onto a lower face it is a jump whose airtime adds the fall onto it. Use the successive-state timing of a Z-facing blockage: outside the first face before J and outside the Z edge on J, rather than requiring both clearances at the same state.

It is an avoidance case, not a planned retained X wall hit. Preserve ordinary jump horizontal movement unless another actual contact says otherwise. X-facing describes the geometry, not a camera-facing pin. The Z-facing counterpart is an ordinary jump.

The supported movement family cannot pass straight through the minimum two-pixel obstruction in one input: that would require about 0.725 displacement including the player's width. Generate diagonal corner clearance instead.

### Corner blip and corner blip-up

These are the landing analogues of corner jump cancel: a blip and a blip-up at a convex corner of the higher block. They are X-facing and use the same Z-blockage-style successive-state conditions, anchored on L and G rather than before-J and J. Keep the ordinary lower landing condition on L. G crosses the obstacle's X face plane and clears its Z edge.

- **Corner blip:** 0 <= b-yL <= 0.6, as for a blip.
- **Corner blip-up:** yL>b and yFreeG<a, as for a blip-up.

Both retain yG=yL and become grounded, because G is outside the higher block's footprint: Minecraft's step path rises from yL, moves X then Z, and descends by the same rise onto nothing. Use blip-up air movement and the same elevated-jump or normal run-off continuation. G is a pretend face as a blip-up's is, on the lower face (one tick past the landing on it, whose step neighbours hold the higher top). The Z-facing counterpart lands normally on the lower level, since X moves first and escapes the edge before Z is blocked (checked on `scene/static_collision`).

### Walking past a low corner

No case: a run tick past a convex corner of a block at most 0.6 above the feet, with room above it to step up, stays on
the lower floor at full speed. That holds whichever side it meets first. Z-facing, the X move clears the edge before
the Z move. X-facing, the X move meets the side, the step rises, moves X then Z, and comes back down onto the floor it
rose from. So for a walk both sides are Z-facing blockages: only where the tick ends counts. For a jump the X-facing
one is a corner jump cancel and the Z-facing one an ordinary jump. The collision replay takes such a tick for one on
the floor like any other (`forget_walked_past`, `scene/static_collision`).

Room to step up means no underside between the feet and the block's top anywhere over the rectangle from the tick's start to
its end: over the start, over the way, or over the block alone (`SceneGeometry::lowest_over`). With one there the
block is a wall: the X side stops the player unless they are past its end in z before the tick starts.

A run tick that ends over a low block is an unplanned step, so the repair goes round the block. With room to step up its
way past an X side holds the player beyond the end only where the tick ends, else where it starts too (`walks_past`,
`constraints/encounters`).

## Supported family

The catalogue contains normal stepping, the step over a slightly lower top, slab/stair boost, blip, blip-up, corner jump cancel, corner blip, corner blip-up and grind, plus ordinary ceiling-hit cases handled by ceiling logic.

A partial-rise jump cancel (1 -> 1.25) is not supported: a synthetic collision probe did not establish a realizable route with the game's block geometry and this movement policy. For the ordinary lower obstacle case, the nominal jump clears an obstacle below its jump rise. Do not add a partial-rise type.

Probe boxes/displacements are low-level collision inputs, not evidence for an arbitrary block shape, a straight-through route or a new supported type. The example with lower floor 1, obstacle top 1.5 and yL=1.2 is the corner blip, not ordinary blip-up.

## Ceiling classification

The normal-air `ceiling` type generates ordinary ceiling hits and grind. The stepping type generates normal step, step over, slab/stair boost, blip, blip-up and the three corner cases. A blip-family ending belongs to its start's type: ceiling after a ceiling hit or grind, stepping after a jump, corner jump cancel, walk-off or slab boost. Grind and corner jump cancel share cancelled-jump Y/control primitives while retaining different geometry.

Inside a ladder, `ladder_ceiling` is local handling within ladder climbing, with the shared primitive helpers. Do not turn a ladder-owned input into a normal ceiling unit. Normal air before, between and after ladders can use the ceiling type. Keep the actual pre/post occupancy masks at entry/exit boundaries and preserve inherited ladder-local contact combinations.

Repeated steps, axis directions, multiple boxes and compatible contact combinations are variations/compositions. Exact resolver branches and equality bookkeeping are not extra named movement types. Reuse the common continuous model, event constraints and existing acceptance helpers rather than reproduce the Minecraft step algorithm in orchestration.

## Where a case puts the player

A case has a landing, the lower face it touches down on during its input L, and a position after, at the state
after its input, where its own rows hold the player. A normal step's or blip-family case's program ends there; a slab
boost goes on one air tick and lands on the top (an ordinary landing, not the case's) or takes a blip-family ending
from that landing, and a grind or corner jump
cancel goes on to its landing or blip-family ending. The position after is never called a
landing. `stepping` (`heuristics/stepping`) gives both per case event:

| Case | Landing | Position after |
| --- | --- | --- |
| normal step, step over, slab boost | none | on or over the top stepped onto (`case:region`) |
| blip, blip-up | the lower face, input L | on or over the higher top (`case:region`) |
| corner blip, corner blip-up | the lower face, input L | past the higher face's corner (`case:cross_x`, the Z edge's `case:outside` and its tangent `case:finite` rows) |
| corner jump cancel | none | past the higher face's corner |
| grind | none | under the underside (`case:finite`) |

A position reads every row that holds the player at its tick (`tick_rows`: each horizontal row of that state alone,
whatever its name). Rows carry no owning move, and overlapping moves are not restricted (user), so another case's rows
on the same tick narrow it too. The position after's rows are `after_rows`, `tick_rows` at its state: past a corner
its crossing, its Z edge's outside and that edge's tangent rows, so the area is beside the Z edge along its run and
open only on its far Z side. A flight case's rows at L are `landing_rows`, `tick_rows` there: its `case:lower_landing`
rows over the lower face and its own (a blip's `blip:wall_avoid` side, a blip-up's `blip_up:outside` side, a corner
case's X edge `case:outside` and tangent `case:finite` rows, in front of the X face within its Z run).
`case_regions` is the rectangle those rows bound (a move's position after and lower landing are each one rectangle of
its face, its own program), none when they leave none. `rows_region` is the region rows bound (given a reach box, its open sides closed by it; `closed_region`
closes an already computed region the same way). A ground case's position before its input is its band: the input
moves at most one jump tick (`kJumpTick`, 0.7), so it lies within that of the position after on every side, cut by
every row at the input (its entry rows) and by the reach; the launch support binds a state earlier, so its face does
not cut it. A natural fit reads a ground case's band and a corner's position after on the owning
choice's own rows within every row at that tick and within the program's own envelopes there (its screened analysis),
every side
([natural fit of prepared moves](../ANCHOR_SEARCH_EXECUTION_REFERENCE.md#natural-fit-of-prepared-moves)).
`region_rows` and `kLandingRows` name a top's, an underside's and a lower landing's rows for the transfer
table, which writes them. Each reader picks the position it needs: move generation's reach checks (a top's or underside's
reachable rectangle at the position after's state, `after_rectangle`, or `corner_after` past a corner, in
`movement/cases`; the lower face at L, the
landing tick generation itself sets), the repair tree's standings and switch window (where the
case starts and its position after, [avoidance passages](AVOIDANCE_PASSAGES.md#stay-back-or-go-past)), the
anchor policy's visits (the landing, then the higher top when the position after is on or over it), feet touches and
the objective's end set (the face's rectangles those rows bound: the higher top, or a corner blip's or corner blip-up's
lower face; [anchor policy](ANCHOR_POLICY_DECISIONS.md)), goal reach (a normal step or blip at the top's height, or any
case ending on a pretend face above it: `goal_arrival` and the frame solve's final `landing_satisfied`, `search/goals`) and a run-off's first
landing ([obstacle relevance](OBSTACLE_RELEVANCE.md)).

## Implementation

An expansion calls `generate_choices` for each of its movement types (normal, stepping, ceiling), each reading the
launch's transfer table; ordinary jumps are kept beside the cases. Ground steps (normal step, slab/stair
boost, corner jump cancel) take the higher top from the launch face's step neighbours; air steps (blip, blip-up,
corner blip, corner blip-up) take the lower face from the launch face's `landing` set (`walk_off` after a walk-off) and the higher top from the lower
face's step neighbours ([obstacle relevance](OBSTACLE_RELEVANCE.md)). The cases' height tests below stay exact.

| Type | Named case | Input producing the named state | Result |
| --- | --- | --- | --- |
| stepping | normal_step | Ground/run | One-input rise of 0 (from over neither face) through 0.6, grounded |
| stepping | step_over | Ground/run | From over neither face, onto a top lower by less than 0.0784: stays at the take-off height, grounded without a fabricated support |
| stepping | slab_boost | Ground/jump | Rise above jump impulse through 0.6, not grounded; the one air input after it lands on the higher top, grounded |
| stepping | blip | Air into G | G at higher top, grounded |
| stepping | blip_up | Air into G | G retains yL, grounded without a fabricated support |
| stepping | corner_jump_cancel | Ground/jump into J | X-facing approach, next-state Z escape, zero rise, airborne |
| stepping | corner_blip | Air into G | X-facing L/G corner escape, yL at most 0.6 below the higher top, retained yL, grounded |
| stepping | corner_blip_up | Air into G | X-facing L/G corner escape, yL above the higher top, retained yL, grounded |
| ceiling | ceiling_hit | Normal upward air, or initial jump | Actual underside plane and zero vertical carry before gravity/drag |
| ceiling | grind | Ground/jump into J | Outside before J, under low ceiling on J, zero rise; ordinary air follows |

Owners: `movement/cases` builds the case rows (`entries`, `corner_rows`, `rectangle_rows`) and their reach checks;
the transfer table (`movement/transfer_table`) writes every case's rows from a grounded state, once per launch, with
the same helpers; `movement/generation` proposes the table's support, corner, ceiling and grind cases, from grounded
states only. A grind, a corner jump cancel and a ceiling hit are each built whole
from the ground, the case or contact then its landing or blip-family ending in one choice (the table's ending), so
their J is never a move's end: a grind's or cancel's start variant is taken by its ending's landing group (the drop
rule), its crossing then judged by the side rule with the ending's, and the move held as a backward variant when its
start or its end is ([O10](ANCHOR_POLICY_DECISIONS.md#o10--backward-moves-at-ordinary-decisions-are-held-in-reserve));
`movement/contact_profiles` holds shared underside and
sequence helpers.

Case geometry follows the exposed scene surfaces (`movement/cases`): approach,
outside and wall options exist only on a side face exposed at the feet height (a side
flush against a neighbour yields none; feet exactly on a flush neighbour's top touch
the face above it), corner cases only at convex corners whose two side faces are both
exposed at the corner (a flush seam is not a corner), and target, lower and higher
regions are merged top faces ([scene surfaces](SCENE_SURFACES.md)), keeping only the
rectangles the approach can reach at that state. Sides and corners are the face's edges
and their side faces ([edges, sides and walls](SCENE_SURFACES.md#edges-sides-and-walls)). A side entry (a step's,
slab boost's, blip's, blip-up's or grind's) comes in by a way off the face (`ways_off`, open at the face's plane) into
one rectangle of it: the way must share with the rectangle an edge whose side is exposed at the feet, and that edge is
the side entered, its row first. The edge and the rectangle are chosen together: a way and a rectangle that share no
edge are no entry. A notch is one way of two rows, entered over the edge its rectangle borders; an edge closed at the
face's plane is no way. Every row sits kSolverMargin past its line, and corner tangent rows run along the
edges (a neighbour's cut shortens them). An event names its face (`face`; a flight case its
lower landing's `lowerFace`), which the scene check replays against
([collision on faces](SCENE_SURFACES.md#collision-on-faces)); a choice that repeats another's
rows is dropped. Grind uses each low merged
underside, entered from outside by its ways the same way, one entry per way and rectangle. Generation checks
each option's rows against the approach reach, state by state, under the case's own role
(`rows_reachable`, `movement/cases`; a face's region rectangles go through the same check). Rows
that bound no region at a state fail it outright (`rows_bound_regions`, which the transfer table
also uses to pair a start's variants with an ending's): a blip or corner blip side whose entry
rows lie off its lower landing's face at the landing state is no move. Each reachable lower rectangle is
its own flight program, and each option is checked with that rectangle's rows at L; an option
that fails is no move there. The built move's states must then reach together (`choice_reachable`,
[obstacle relevance](OBSTACLE_RELEVANCE.md)): an edge or position after out of reach of a lower
rectangle, or of a walk-off's side, with the move's own push, is no move. A state's distance from the states before the
move is left to the program check's relaxed solve, which rejects such a move before it is queued. A
corner case also checks its crossing (`corner_crossing_reachable`): in its first tick's X phase
the player is at the next state's x and still at the first state's z, over the face. Its rows put
it off the face at both states, so only that check meets the crossing and its travel distance.
Exposure never rejects a step trigger. A stepping tick's envelope phases move at the height where the case stops
the move ([obstacle relevance](OBSTACLE_RELEVANCE.md#procedure)), and the avoidance tree reads that tick like any other
([stay back or go past](AVOIDANCE_PASSAGES.md#stay-back-or-go-past)).

Every stepping case's sides of one move (same faces and shared rows; a corner case's corners)
are judged by the side rule, on the row of the edge each entry crosses (a grind's, corner jump cancel's or slab
boost's whole move with a blip-family ending crosses two, each judged against its own face, the move forward only when both are): a side
whose entry row the decision point already satisfies (within 0.001) is forward, the sides adjacent to it wait for it
in the frontier, and the side opposite it is a backward variant (at a turnaround it waits like the others); a side the decision's witness hit and deferred is
the one faced; with no side faced (a grind under its ceiling), the heading decides
([O12](ANCHOR_POLICY_DECISIONS.md#o12--other-sides-of-a-stepping-move-wait-for-the-forward-side)).

On L a blip's higher block is an ordinary finite obstacle: one outside-face alternative per
way into the rectangle it blips onto (`blip:wall_avoid`). Blip-up also
requires being outside the higher block on L, otherwise the Y-first resolver lands on it.
Corner cases share X-approach and next-state Z-escape constraints.

In the anchor search no stepping case touches a merged top face the route has already
left: the target, higher, corner and lower blocks of the seven stepping cases all go through
the context's `feetAllowed` predicate (on the face's name) before any reachability
query, and the emitted-program audit rejects a case event whose `face` or `lowerFace` is a
departed face. These touches never count as visits, and a touch that matches a visit at the
same tick is not a return: a blip landing on a lower face and stepping onto another in one
input visits both. Grind and ceiling hits are not at the feet and may touch a
departed block.

