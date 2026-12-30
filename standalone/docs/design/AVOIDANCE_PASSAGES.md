# Geometry-driven avoidance passages

The avoidance generator assigns meaningful collision-phase covers within selected
landing segments, one hit face at a time: every solve repairs the faces its branches
hit in a repair tree (below), with the same implementation for every caller.
See [measurements and validation](../../research/geometry-passages/README.md) and the
[discussion with concrete B6 examples](../../research/early-passage-screen/B6_QUESTIONS_AND_ANSWERS.md).

## Contract

- One encounter per hit face per landing segment, built from the face alone (its plane and cover; never its
  blocks). At each move its sides are built around the part of the face at the player's height that the player can
  reach then: the face's own side, past each end of that part and in each gap between its pieces (for a top or
  underside, the free rectangles around it). Gaps narrower than 0.012 are dropped.
- A side's rows are named `avoidance:<face>`, the hit face they avoid, so a reader takes the obstacle from the row.
  The name is not part of a row's identity: rows with the same bound are one row.
- A face gets passages only once a solve hits it (a hit is keyed `[stretch, face]`); faces no solve touches are
  ignored. The hit makes the branch a hit point, which the solve may expand into a repair node avoiding that face
  on top of the branch's rows.
- Each encounter's options are staying back (the face's own side on every move of the hit's jump and the switch
  window where the player can reach the face; going over or under it is staying back) or going past it at one corner
  (one position in front of the face and in one of its openings; nothing before or after). Every option competes on
  the same terms.
- One builder serves every solve; later domains are conditioned on actual earlier rows.
- No local avoidance, repair or switch-count caps; global budgets keep unfinished work lazy.
- Each side family's switch timings are climbed on optimized solves and a family keeps its 3 best; the repair keeps
  its top 3 points (same ticks, objective within 0.3 blocks of the best) and drops what cannot join them. A decision
  check keeps the best point's rows and adds the other top points to its sibling group.

## Movement, geometry and the passage domain

Generate landing, stepping and intended ceiling contacts before avoidance. Their
selected Y history and finite contact regions determine what needs avoiding.
An airborne ceiling query does not begin a new landing segment. A later selected
landing can introduce another encounter with the same obstacle.

Each hit face receives a cover for its potentially interacting phases in its
segment. The item is the face (`faces`, named `owner`) from the scene face table
(`spatial/surfaces`); its geometry is the face's plane and cover rectangles, never
the blocks that made it. At each move (tick phase) the face's pieces at the player's
height (a side face's cover rectangles whose height overlaps the move's; a top or
underside only during a Y move that crosses its plane) are clipped to the move's
reachable x/z range, and those the envelope can reach (a closed
`interaction_reachability` query flat at the face's plane) carry the move's sides
(`face_sides`): the face's own side (its outward half-plane, H), a side past each
end of those pieces along the face's horizontal tangent, and one in each gap
between them (for a top or underside, every maximal free rectangle around them).
Gaps narrower than 0.012 are numerical artifacts and are dropped (see
[decisions](../DECISIONS_AND_PLANS.md)). A move where no piece is reachable is
covered; one where none is at the player's height is clear. Another block the
face does not cover is not avoided until a solve hits one of its own faces.

Sides of different moves whose regions nest describe one place (`same`), for
example the end of a merged face that moves when the player rises above one of
its blocks. All requirements share the original motion model.

### Stay back or go past

A face can only be crossed by a move along its own axis A (X for an X face, Z for a
Z face, Y for a top or underside). The options (`build_options`):

- **Stay back** (side faces): one option, H's rows (both ends of each move,
  `phase_states`) on every move of the hit's run where the player can reach the face;
  a move whose side the rows so far already prove needs none. The hit's run (`run`) is
  the unbroken sequence of scanned moves (the hit's stretch and the switch window, in
  order) at the face's height that holds the hit's A move, from its first move that
  can reach the face. Moves outside it need none: around it the player is wholly above
  or below the face, and going over or under the face is staying back, so being past
  the plane in another run is no reason to drop it. A move that cannot reach the face
  at its own height needs none either, whatever part of the face is beside it elsewhere.
  A move of the run wholly behind the face and beside it, even partly (`pastAt`,
  `behind_face`: past the plane, and overlapping along the face a piece at the move's
  height), or one where H's row is ruled out (each row bounds its own state, so the
  player must be past) or H is not offered while nothing is proved, leaves no stay back:
  within the run any way past is a corner. A move past the plane but wholly beyond the
  face's ends is not beside it and drops nothing. A stepping case's move is read like any
  other: the envelopes move it at the case's own start and end heights, and it carries
  rows and can drop stay back.
- **Go past one corner** at tick k: where tick k's A move starts, the player is both
  in front of the face (H) and in one of its openings (an edge side E: past an end, or
  in a gap between its walls). The openings (`openings`, `spatial/surfaces`) are the
  whole face's at the height of that move, not those of the part the move can reach, and
  overshooting an end is fine. An end where another block hides the rest of the face is
  closed and no opening; a gap is closed only when both its walls are, since one open
  wall leaves room beside it. The corner moves (`prepare_encounter`) are the
  window's A moves that can cross the face's plane while the face is at the player's
  height, each with every opening there: also one the player was already beside on the
  move before, since that does not keep them beside it on this one.
  H's and E's bounds hold on
  that one position only (a bound on coordinate c holds at the smallest state of
  `phase_states(k, A, c)`); nothing before or after it is constrained. For an X face
  both are at state k; for a Z face H's z is at k and E's x at k+1, since x moves
  first. So is E's z for an X face when tick k is a run tick that
  [walks past a low corner](STEPPING_CASES.md#walking-past-a-low-corner) (`held_states`).
  H at k is where tick k-1's A move ended: made with the face at the player's height, it
  stayed in front, or it went through the opening and that is an earlier corner. Made above or below the
  face it could cross the plane anywhere and has no corner of its own, so tick k's corner then holds E's
  bounds alone (user, 2026-12-28), and has no hit rows. A Z face's player still short of the
  end at k comes down on the block's top, a hit of its own. At tick 0 and at a missing floor's
  edge H is always held. A corner family is one opening, named by its place on the face wherever the hit
  is: past the low end (`direction` -1), past the high end (1) or a gap (0, numbered by
  `ordinal`). At each tick it sits in that opening at the
  height of that tick's A move, so an end that moves as the player rises over one of
  a merged face's blocks stays one family. A gap keeps its number while it and one gap
  of the tick before overlap along the face and neither overlaps another; a merge or a
  split makes new gaps (`GapNumbers`). A corner is built where its
  own rows are reachable (`interaction_reachability`), whether or not H's rows hold for
  the whole move. A corner past one part's end while under or over another part is
  built without checking that part: a hit on it is repaired like any hit.
- **A top or underside** (no H): beside it at the Y move of the hit's tick, whether
  or not the scan meets the face there (a take-off ceiling over a corner jump cancel
  lies above its case tick's Y range); only when the envelope proves that move
  settled, the first Y move crossing it that it does not settle. It leaves by its
  ways off at its plane (`ways_off`: a walled part of an edge is no way, a notch is
  one) in the leave sets (`leave_sets`, as the run-off walk-off) toward the first
  place after the hit where the program holds the player (`sort_region`): a landing
  contact's rectangle, or a stepping case's position after at the state after its
  input, its higher top's rectangle or, for a corner case, the region past the
  corner its rows bound, closed by the reach (the switch window's position after; a
  corner blip's upper region, not its lower landing; a grind ends under its ceiling
  and is passed over); none, and every way is one set. One option per way, a row per
  bound. A way whose rows are ruled out is blocked, and the next set is tried only
  when the first has none.

**Take-off ceilings.** A normal step, slab boost or corner jump cancel rises from its
take-off box, so a ceiling leaving less than a player's height over the higher top
stops it ([stepping cases](STEPPING_CASES.md)). The replay catches that step but blames
another face (the take-off top, the step's side) or a rise's swept box, so after the
replay the repair runs the take-off check (`takeoff_ceiling`, `RepairLoop::scene_check`):
for each such case event, in order, an underside whose plane lies from the take-off feet
up to below the step face's plane and whose cover holds the solved take-off point
(`overlaps`) is the hit, at the case's input (`SceneCheckReason::takeoff_ceiling`). It
replaces the replay's result unless the replay failed at an earlier tick, and its ways
off are placed at the take-off and sorted toward the step's top, or the region past a
corner jump cancel's corner, as above. The whole-route validation keeps the plain replay.

**Kept corners.** A corner on face G that the path keeps rounds an edge of G at each bound
of its opening, one past an end and two in a gap, where a face F turns off G facing into
the opening (`TurnedSide{G, F}`, below). The path's rows are the program's
kept rows (`VariantProfile::position_constraints`, earlier frames' repairs), the solve's
repair rows (`VariantInputs::route`) and the node's (`fixed`); a row holds a side's bound
when its axis and comparison match and its rhs is within `kEdgeTolerance` of the plane.
- **A re-hit**: G hit again before such an edge (the hit not past F's plane), on either
  side of a gap, by a move that
  reads F's axis at a state N after the last row of G's corner on F's side (s_E < N: the
  crossing slipped later). The one option holds
  F's side on every state s_E+1..N; no stay back, no corners. With several such corners,
  the latest s_E. A hit beyond the edge is a fresh hit, and so is one at a height where G
  has no opening on that edge (the feet now below the low wall under the gap): in line
  with it the player would only meet G again.
- **A hit on F**: every option (each corner member and stay back) also holds F's own side
  H from s_E+1 up to its own first H row, at both ends of each A move made with F at the
  player's height (s_E: the last row of G's corner on H, the latest over such corners).
  No corner family goes back round G (an opening on G's own side). A corner member's
  extra rows count toward its reachability and cost, not its hit rows.

**Landing blocks.** The program stands on a face at each landing or step contact (the
state after its input, on the contact's regions) and at each stepping case that ends
on a face (normal step, blip and blip-up on the higher top at the hit, slab boost at
the jump, its air tick then landing on that top, corner blip and corner blip-up on the lower landing; a corner jump cancel or
grind stands on no face of its own) (`standings`, reading
[where a case puts the player](STEPPING_CASES.md#where-a-case-puts-the-player)). A standing's rectangle is the one the
program's rows hold there (`contact_rectangle`, `named_rectangle`); before any standing, the start face's rectangle
holding the reference path's position, else the nearest (`holding`). The reference
path (`VariantInputs::reference`) is, at a solve's root, the program run at its seed facings
(the parent's solved facings on its committed ticks, then a straight heading), and in a
repair node the solved path of the branch whose hit it repairs. It lies
beyond a side face when wholly behind its plane, an edge on the plane included, or wholly
past an end of the face along it, where the face is the cover rectangles at the feet
height of the standing itself, not of the hit (`span_at`; an end included): a landing past
a wall's end is reached round that end. A block that hides the face at that height is
solid there, so a closed end never puts a standing past it. It lies before the face when
wholly in front of the plane and not past an end.

**The switch window** decides where corners sit (`switch_window`; a top or underside's
is the hit's stretch). A stretch is one jump (`landing_segments`): from the first grounded
tick on the face it leaves, landed or stepped onto, its run ticks there included (a step
over a notch of that face is one), through its own landing tick. At a landing ending the hit's stretch (the standing at the
stretch's end): its rectangle beyond the face, the hit's stretch, corners starting at
the hit tick and climbing both ways; in front of it (before), the next stretch, starting
at the landing tick (z-facing) or the one after it (x-facing) and climbing forward only;
straddling the plane, the hit's stretch and the next one, from the hit tick both ways.
With nothing standing at the stretch's end, or the next stretch past the horizon, it is
the hit's stretch alone.

At a [stepping case](STEPPING_CASES.md#where-a-case-puts-the-player) with input L
ending the hit's stretch `[c, L + 1)` (a normal step or a flight case: blip, blip-up,
corner blip and corner blip-up; a
slab boost's, corner jump cancel's or grind's move goes on to its landing, which ends its stretch, so its hit
is judged as that landing's),
or a normal step ending the next
stretch when the hit is in the stretch before it, the case is judged by two regions:
where it starts (a flight case's lower face at L; a ground case's launch face, the last
face stood on by L, else the scene's start face, `VariantInputs::start_face`) and its
position after at L + 1 (the higher top; the corner its rows bound,
`rows_region` over `after_rows`, a side no row bounds closed by the reach at L + 1: past a
corner only its far Z side). Both beyond the
face: this jump, the jump before and the stepping move (a flight case's own stretch; a
ground case's stretch and the one before it, the jump that landed on its launch face),
from the hit both ways. Both before it: the next jump, the stepping move and the jump
after it (from L for a flight case, whose input holds no corner, from c for a ground
case, to the end of the stretch after L + 1), climbing forward only. Else both jumps,
from the hit both ways. A family with no corner at its start starts at its first later
corner and climbs forward only; with none later, at its latest earlier one, climbing
back. Window moves outside the stretch are prepared along the
face's axis only; stay back holds them as well as the hit's stretch.

A second corner (going on round the block) is never part of an option: a solve that
then runs into another face of the block hits that face, which gets its own repair
node. Options are built once per encounter. Each family's start comes first, then the
existing priority (the hitting solve's squared violation of the rows), fewer sides, a
later corner; one with the same effective rows as an earlier one is dropped
(`duplicateOptions`). A corner option carries its family key, switch
tick, climb mode and the hit face's rows at its switch tick (`EncounterOption`), which
the variant's `family`, `switches`, `forward` and `hitRows` carry to the repair's climb.

A face across Y (a top or underside) has no stay back. The `stayBack` metric counts
stay-back options; `waysPast` counts corners and a top's or underside's sides. The
`encounter` [debug event](SEARCH_RECORDS.md#debug-events) lists the options built, the
corners reachability ruled out, why stay back was not built (`stayBackStop`), and a
re-hit's (`rehit`) or a turned-onto face's (`turnedOnto`) kept corner. A corner's option
records the faces it turns onto (`turned`, `turned_faces`: at each edge it rounds, the
touching face facing into the opening on that edge's plane at the player's height in the
corner's move; none where nothing faces that way): the branch meta joins them
along the repair path, the kept point carries them (`RouteBest::turned`),
`commit_arrival` adds them to the program's (`Program::turned`, copied into every
child; a frame end, whose re-solve keeps the witness's rows on a fixed branch, takes
them from the witness), each solve starts from the program's (`VariantInputs::turned`)
and a repair node adds its path's. Every choice among
accepted points (`point_less`) is by `candidate_rank`.

Infer entry/exit regions from finite support geometry. Ordinary landing overlap
precedes that input's horizontal motion, so its next-state envelope may extend
beyond the support. Keep those two meanings separate. For B6 from B5, geometry
supplies Z− entry; a genuinely ambiguous source can admit both X-first and Z-first.
This metadata adds no position or facing pin. Destination geometry and existing
requirements decide whether another exit face is needed.

A segment wholly over or under the face emits no horizontal rows. Mixed
horizontal/vertical and interleaved obstacles use the same representation, one
encounter per hit face.

### Missing floor

A top that is no plain rectangle leaves parts of the box around it without floor. A program held to one of the top's
rectangles never meets them, and every program the search generates is. One held to the whole box can ask its repair to
treat them as hits (`RepairOptions::missing_floor`; only the [backward search](BACKWARD_SEARCH.md#repairing-a-list) does, and
brings its own ways past it). Only the detection is special, the repair is a wall's:

- Floor is needed where a grounded tick starts, since its Y move comes first. `missing_floor` (`search/repair`) finds the
  first landing, run tick or step that stands over a missing part. It counts when it comes before the replay's own hit.
  A step that would end there meets nothing to step onto, so the replay fails a tick earlier, on the step's own tick and
  without a face, or for a blip on the lower top; that failure counts as the missing floor. Only where the step ends counts,
  whichever way its edge faces. A step that ends the program is held to its floor too: the hit is on the program's last tick.
- Each edge of the top beside a missing part is a wall just above and below the top's height
  (`SceneGeometry::missing_floor`), so only feet on the top meet it: a jump passes over it. An end with no floor beyond
  is closed. The hit is on the edge crossed by the tick before.
- Nobody runs into such an edge, so both axes use a Z face's corner (`held_states`): stay back holds the start of every
  grounded tick, never the state the player jumps from, and going past at tick k is in front of the edge at state k and past
  its end at k + 1. The switch window is the ticks on the ground around the hit, and each meets the edge where it starts,
  even when it ends past the edge's end.
- A player who lands on a missing part, or starts there, hits that part's own top: one way off per side.

`VariantInputs::open_start` is for the backward search too: a program that may start anywhere its reach holds gets one more
option per wall hit, already behind the wall from the stretch's first tick through the hit.

## Exact phase rows and conditional traversal

`phase_states` (`constraints/avoidance`) owns the ordinary Y/X/Z state-coordinate handoffs:

| Sweep | X coordinates | Z coordinates |
| --- | --- | --- |
| Y at input t | t | t |
| X at input t | t and t+1 | t |
| Z at input t | t+1 | t and t+1 |

`constraints/encounters` asks `interaction_reachability` about each of the face's
pieces at the player's height at potential moves. A move where no piece is reachable
is covered by the sides that already hold there. Otherwise each side's own check
excludes a side the approach cannot reach then; it builds side requirements only
there (one row per side bound and phase state), and preserves known vertical-clear
windows, where the face is not at the player's height. Entry and exit faces use the
same pieces. A known entry remains geometry metadata when its inequalities are
already entailed.

`ConstraintVariants` operates as follows:

1. Prepare the selected movement, required finite contacts and baseline
   conservative analysis through the existing compiler/reachability service.
2. Select the next unresolved item by prerequisite ownership, earliest possible
   interaction and domain tightness, with deterministic ties. This is traversal
   priority; it does not impose a physical order or declare separated times independent.
3. Select a concrete face cover with actual switch times. Rank by the reference
   path but retain other legitimate sides and timings lazily.
4. Add its canonical rows and call `condition_envelopes`. Use the returned
   tightened bounds before preparing downstream choices. It reuses existing
   interval/travel propagation and optional relaxed-linear exclusion.
5. Backtrack on a proved exclusion. Retain unknowns. A failed timing or local NLP
   attempt is not a universal side incompatibility. A later C can invalidate A+B
   even when every pair passes.
6. Dispatch only a complete joint alternative to the existing numerical solver,
   support checks and shared scene replay. Every solve still starts at
   the original state with earlier facings free.

No unresolved-range propagation is required. For example, B6 gate61's exact rows
are conditioned separately from the saved gate62 sibling. Neither branch borrows
the other's bounds. Analysis/preparation caches are disposable accelerators and
are keyed by the exact base context and effective accumulated requirements.

Canonicalization includes remaining items and continuation capabilities. Once an
encounter is assigned, nominal switch counts do not create another branch. An
option is never dropped because a weaker one was returned: options leave moves
free, so a weaker option's solution can run into the face where a stricter one's
would not. Guide preferences and timeouts never establish exclusions.

## Contact rectangles

A finite contact on a face of several rectangles (a merged ceiling, a top split by a
taller neighbour) is one program per rectangle, made by generation before any solve: the face's `regions`, its
largest rectangles (they may overlap; [scene surfaces](SCENE_SURFACES.md)), each reachable at the contact tick
(`reachable_rectangle`, `movement/cases`) and no [duplicate](OBSTACLE_RELEVANCE.md#overlapping-rectangles), with its
four rows in the program's profile at that tick. The repair never chooses a rectangle: its items are hit faces only,
and it reads the program's rectangle from its rows (`contact_rectangle`, `movement/contact_combinations`) where it
needs where the player stands.

Encounter preparation likewise batches active-member checks and then candidate
face-row checks within each phase. Full proofs, exclusion order and the existing
phase-level budget checks are preserved; conditioning between decisions still
rebuilds the bounds before downstream batches.

## Run-off walk-off sides

Generation makes a run-off once per reachable way off its launch face, of the first landing group that has one, from the
rectangle the player stands in or one that tick can cross into, that way's rows (one per bound, named `walk_off:<face>`) in the program's profile
([obstacle relevance](OBSTACLE_RELEVANCE.md#run-off-walk-off-faces)). `ConstraintVariants`
has no walk-off item: the rows are the route's rows like any other.

Nothing else avoids a contact before a solve. A contact the program does not plan (an
earlier floor, an unplanned step, a ceiling or a side face) is found only by the scene
replay of a solved point, and repaired as a hit face below.

## The repair tree

Every solve (decision check, anchor leg, final frame, frame-end re-solve) runs the
same repair loop (`search/repair` `RepairLoop`), a depth-first tree of generators.
The root is the caller's generator (`search/engine`) with no hit face, so its
one variant adds no rows (generation already chose the rectangles). A first solve therefore runs without avoidance rows. A frame-end re-solve
(`RepairOptions::fixed_branch`) starts at the chosen witness's own branch route
instead and never draws the root's variants, which the witness already chose among;
its generator, built over the witness's route, only builds its hit nodes.

When an accepted point's scene replay meets a face (a relaxed point's, or an alarmed
point's confirmed answer in the
[confirmation walk](../ANCHOR_SEARCH_EXECUTION_REFERENCE.md)), the scene check reports that
face (the hit face), the clip's direction, where the clipped move stopped and the
lowest cover rectangle holding that point
([collision on faces](SCENE_SURFACES.md#collision-on-faces)). The stretch is the one whose
encounter sweeps the colliding movement (its movements run from its begin to one
before its end), so a movement into a landing belongs to the stretch before the
landing, whose rows reach the landing state. The hit (`Obstacle`) is its stretch
begin, face, tick and the point where the clipped move stopped; its key in a branch's
path adds the index of the face's cover rectangle holding that point (the lowest on a
shared edge), `[begin, face, tick, rectangle]`. Every clip makes the branch a **hit
point** (`repair_hit`), a face the path already repaired included: an option holds one
position, so the player can meet the face again, and that meeting gets its own repair.
The same key again in one path means the repair did not move the hit. When the path keeps
a corner of that face that can still be held on through the hit's move
(`ConstraintVariants::extends_corner`, [a re-hit](#stay-back-or-go-past)), it is repaired so:
a corner on an earlier tick, a run tick's say, can be one the path already met. Otherwise,
and once the corner is held that far, it is pruned
(termination `enumerated_obstacle_hit`) and logged in the repair state's `repeatedHits`
(face, tick, rectangle, path, branch) and the `repeatedHits` metric, a sentinel for
investigation. Going on round a block's second corner is a hit on its next face. The
switch climb ranks a hit point by its own objective, as a clean one.

The backward search gives the loop its own ways past a hit (`RepairOptions::ways_past`,
[repairing a list](BACKWARD_SEARCH.md#repairing-a-list)). Nothing is ranked or dropped there, and the same key again is a new hit
point while it has such ways: they pass one block of a joined face, and the path can meet another. No other solve sets it.

### Deferred clips

A solve that a later movement follows (every node and leg solve but the route's final
arrival: `RepairOptions::defer_last_movement`, set from the solve policy's purpose)
leaves some clips to the next movement (`RepairLoop::scene_check`): it reads the clip's
[switch window](#stay-back-or-go-past) (`switch_window`, on the solve's path and the
program's reach, which every repair node's own reach lies inside, so a node never wants a
window deferral let through). A side-face clip waits when its window's last jump
is past the program's end (`SwitchWindow::past_end`): the window wants the jump after
the hit's (in front of the face, or both) and the program ends before it. A landing behind the face, or
a stepping case with both its regions behind it, gives this jump and is repaired now (the
target landing is a good guide). At most one stepping move and one jump wait. A top or underside clip never waits: it is repaired in the solve that
meets it, sorted toward the program's own next standing (user, 2026-12-23). A solve with no generator (a test seam) defers nothing. A deferred
check is feasible and keeps the clip with `deferred` naming the last face the program
stands on at or before the end of the hit's jump (`SwitchWindow::after`); the replay
stopped at the clip, so the next frame, which re-solves the program from t0, checks the
rest and repairs the clip knowing where the route goes on. A kept witness's deferred
side-face clip becomes its decision's `deferredSide` (`commit_arrival`): stepping onto that
side's top faces that side ([O12](ANCHOR_POLICY_DECISIONS.md#o12--other-sides-of-a-stepping-move-wait-for-the-forward-side)),
since the unclipped decision point can stand past it. The report shows it under its
route ("Deferred to the next movement: ... (its switch window runs past the program's
end, after <face>)").

Expanding a hit point runs a **repair node**: `ConstraintVariants::child(hit, rows)`,
the root's inputs measured against the hit point's own solved path (`HitPoint::positions`),
building only that face's item, on top of the point's rows (the repair
rows chosen on the path; `VariantInputs::fixed`).
Its variants keep those rows and add the face's; its families are keyed
with the node and climb like the root's. A further hit below opens a node below it,
so a hit on a stretch a parent already passed is repaired the same way.

Once nothing is left to pull (queue empty, root exhausted, no node running, so every
family is settled) a **decision point** chooses what to expand (user, 2026-12-07). The
**top points** are the usable clean points of the families' kept timings, ordered by
`candidate_rank`: the best and up to 2 more (`kKept` 3 in all) with
its ticks and an objective within `kCompetitiveGap` 0.3. Every unexpanded hit point of a
kept timing is a candidate unless it ranks below the third top point or more than 0.3
below the best; such a hit point, or one of a timing its family dropped, is dropped
(`dropped`). A hit point's objective is that of a solve that ignored the face it hit,
and its descendants only add rows, so a dropped hit point cannot produce a clean point
among the top points. The decision point expands a candidate competing with the best
point overall (clean or candidate: within 0.3 with its ticks, or better), from the most
recently expanded node first, best first; one node runs at a time, and the loop ends
when no candidate is left. Without a clean point every hit point is a candidate, so
expansion goes on until a subtree yields one or none is left.

Before the loop ends, a corner a later hit needs sooner is **re-opened**
(`RepairLoop::reopen`; user, 2026-12-27). The climb leaves the ticks before the earliest one it solved
untried, as the player isn't tight in front of the hit face there or it ranks below the best:
rounding the corner sooner can't help that path. It
can help once a later hit adds its rows, as the player stays in front of the first face through
the corner's tick. So that timing keeps the switch (`RepairMember::untried`), and it's
asked for again when either

- no branch round the corner is clean, whatever its timing, and one of the ways past a hit below it that have no
  path (`HitPoint::blocked`: solved without one, or ruled out by the node's reach) works against the corner
  (`opposes_corner`): it asks the player beyond the hit face, or further past the corner's end
  than the corner does; or
- a top clean point below it is tight at the corner.

The most recently expanded corner is asked first. Its held earlier ticks are solved nearest
first, by themselves while they could still be among the top points (`contends`, the decision point's rule: a timing is
ranked before its later hits add rows, so only a clean point rules it out, never a better timing that failed; without a
clean point none is), then with the asking ways' rows
on, at their ticks or up to as many ticks sooner as the corner is. Those with a path are
queued as any climbed timing is, with their own rows only, up to the first that isn't tight,
where the climb now ends. These solves see no scene check. A timing none of whose branches
is clean or was dropped has `failed` and leaves its place among its family's best 3. A frame-end re-solve
re-opens nothing.

Faces no solve touches never get items: the optimum without them bounds every variant, so they can be
ignored safely. Partial combinations are screened by intervals only, because every
branch is solved and the solve is the relaxation check. Up-front enumeration of every
obstacle was slower for equal best relaxed objectives
([evidence](../../research/encounter-groups/README.md)).

## Budgets, continuation and compatibility

Avoidance/repair runs until completion, the session's global time/call limit or
cancellation. There are no local 32-attempt, 128-option or derived timing-queue
limits, periodic slices or branch rotation. Per-request numerical timeouts and
unrelated movement/wall-hit domain settings keep their separate meanings.

The frontier saves a selected option before interruptible analysis, publishes a
complete expansion atomically and retains untried siblings. The repair tree's hit
points and running node (with its generator cursor) survive JSON/checkpoint
persistence (repair state version 9: `hitPoints` with their solved paths, `node`,
`expansionDue`, which a corner still to re-open sets too); ephemeral
infinity-containing envelopes are rebuilt. A running node or a due expansion counts
as pending in outcome classification.
Completed exact requests are not dispatched again unless explicitly retrying
unresolved work under its own contract.

## Choosing among alternatives

Each emitted variant carries a `family`, a digest of every chosen item with its
side keys or, for a corner, its family key, `switches`, the input of every side
change in item order, and `forward`. Variants of one family differ only in when they
switch. In rank mode with `climb_families` (decision checks, anchor legs and the last
leg) `solve_contact_branches` solves a family's first arrival (its start), then the
held variants one switch input away from its best point (only the later one for a
`forward` family, or for a switch whose hit-face rows the best point's solve keeps more
than `kSideSlack` (1e-3) from binding: that switch does not bind, so an earlier one
cannot do better, unless a later hit asks for one: [re-opening](#the-repair-tree)), until neither neighbour improves; a family without a feasible
point visits its next held point in arrival order, and an unknown outcome counts as
infeasible; a hit point ranks by its objective. Variants never visited are counted as
`heldUnsolved`. A family of a repair node is keyed with that node and climbs
separately. A family keeps its 3 best solved timings, hit or clean (`kKept`); a point
of any other timing is dropped, so the
[repair tree](#the-repair-tree), the confirmation walk and the node's other top points
see only kept timings. Every family is climbed and the best accepted alternative (by
`candidate_rank`) is kept; an anchor leg queues the other top points beside it as a decision check does
([side families](#side-families-in-search-branches)). On the relaxed backend these are relaxed points; an alarmed one
is answered at full strength
([numerical backend](../ANCHOR_SEARCH_EXECUTION_REFERENCE.md#numerical-backend-and-frame-end-re-solves)), and a point
rejected there is never queued. The family state and held variants persist in the repair snapshot, so a resumed climb
solves nothing twice.

The DFS context fingerprints the constraint generation and repair policies, so a generator cursor saved under
another policy is refused. Within a run a saved cursor resumes only in the solve that saved it (the same
`solveIdentity`); any other solve starts its generator over. The scene fields `maxContactBranches`, `maxPassageCandidates`, `maxBlockagesPerObstacle`,
`maxHorizontalBlockagesPerObstacle` and `maxVerticalBlockagesPerObstacle` limit nothing; scene normalization
(`scene/normalize`) strips them.

## Side families in search branches

Terms: a **commit** keeps a decision for the rest of the solve
and is walked back only through the candidates queued beside it and, on infeasibility, the reserves (group-end
arrivals, `commit_arrival`, `search/dfs`). An **intermediate choice** is a branch decision inside an
[encounter group](ANCHOR_POLICY_DECISIONS.md#o8--encounter-groups) that sibling
branches can still replace; decision checks make intermediate choices.

Inside a group, movement and avoidance are decided together: a feasible decision
check climbs every side family's switch timings at the node objective, keeps the
best point as the branch's intermediate choice, and adds the other top points to its sibling group.
`ConstraintVariants` `branch_choice` defines what an accepted variant chooses:

- a face item chooses its side family `{faces, begin, end, sides}` (the same side keys the climb's `family` uses); a
  repair node's variant carries its path's choices before its own.

Each variant carries `branchChoices` (those choices, canonically sorted) and
`branchKey`. The decision check (`search/dfs` node evaluation) keeps every row
the witness's repair chose (its avoidance rows) as retained
position constraints, as a group-end arrival does
(`commit_arrival`). `append_choice` copies the rows into every child. A
later solve's scene validation still covers the earlier stretches: a re-solve can drift
into a face no kept row covers, and that face gets a repair node on its stretch like any
other hit (`obstacle_key`).
The other top points stand beside the winner (`search/repair` `node_alternatives`,
user 2026-12-07): the accepted points of the families' kept timings over the whole
repair tree, whatever their branch choices, ordered by `candidate_rank`; the best and
up to 2 more with its ticks and an objective within `kQueuedGap` (0.3, at most the repair's `kCompetitiveGap`: the
repair confirms and keeps nothing farther behind), without the winner, are the node's `siblings`, and every other
clean point is dropped. An anchor leg queues the same points (`DfsSearch::score`), each a frame record of its own
(`variant_record`) that the frame takes in its finish order once the original's subtree is done. Each becomes
a solved program built like the winner (its own
rows) with its own `decisionNode` and the winner's `decisionParent`; one
that equals an earlier program is dropped. The frontier expands them with the node's
[sibling group](../ANCHOR_SEARCH_EXECUTION_REFERENCE.md#sibling-groups), solved already, and keeps them per node in its
continuation (`alternatives`, already restored, with `decisionParents`). Siblings are stored in the node cache entry, so a resume
that re-evaluates the in-flight node does not lose them. A check interrupted mid-climb (cancelled, out of
time or calls) has a best but has not decided the node: it is `suspended`, and the
resume continues the same climb before the node's choice is used.

## Diagnostics and measurements

Generated descriptions carry `owner` (the face's name), side dicts as `faces` (`key`,
`bounds`, `region`, and `axis` `X`/`Z`, `XZ` for a corner or slot or `Y` for a
vertical-clear pseudo-side), `phaseSpans` with side keys and `switchPhases` (program
phases). A corner option's two sides share its one phase, the face's side first, so
its family is [H, E] and its corner tick the switch. Integer gates are convenient labels. These new
phase covers are never fed to the authored full-leg passage compiler: actual rows
are in the route constraints. `best.passages`, timeline and descriptive counts
also expose the selected covers. Authored route passages are refused
([route event evaluation](ROUTE_EVENT_EVALUATION.md)).
A repair branch key is the digest of its distinct, sorted (t1, mode, cmp, rhs) rows only; selected encounter passages
remain separate typed records. Obsolete authored-route passage/hit fields and their constant diagnostic counts are not stored.

The `ConstraintVariants` state's `metrics` record actual phase checks/exclusions,
options built (`optionsBuilt`), taken (`optionLeaves`), ruled out when taken
(`optionsRuledOut`) and duplicate (`duplicateOptions`), and analysis cache work.
The state also lists what those counts summarize: `encounterLog` holds each
prepared encounter's sides, possible, covered and vertical-clear phases and the
sides its reachability screen excluded at each phase; `droppedOptions` holds each duplicate
and each ruled-out option with its rows; a `screenExclusions` entry for a rejected option
names the item it assigned, the option rows and the passage.
Timings distinguish preparation, generation and conditional analysis; inclusive
times overlap. `avoidanceMetrics` combines the root's, the finished nodes' and the
running node's metrics, and counts the tree: `hitPoints`, `repairNodes` (expanded hit
points), `droppedHits` (dropped unexpanded), `repeatedHits` (pruned repeats of a path's
hit), `heldUnsolved`, and once a corner was asked for again `reopenedTimings` and `reopenSolves`.
`tools.profiling` records conditional propagation/relaxation screen calls, copies/persistence,
solver wrappers/workers and instrumentation overhead. Do not exhaust a lazy
catalogue just to count its hypothetical size.

Compare fixed inputs by path coverage, then matched physical scenes, movement
families and global budgets by numerical outcome and independent replay. The
“wide” fixture permits an edge landing that stays beside the wall; a strict
wide control needs a destination requiring the return face. Interleaving means
overlapping requirements, not a prescribed number of switch markers. Pre-check
success, numerical feasibility, supplied-scene replay and actual-world executable
replay remain different claims.

## Deferred boundary

Solving at every meaningful decision, anchor comparisons and inter-movement retention stay as they are.
[Automatic grouping](../../research/design-plans/PRUNING_IMPROVEMENTS_BACKLOG.md#automatic-grouping-joint-constraint-solving)
means solving coupled constraints together; this generator already does so for
one fixed program.
[Commitment](../../research/design-plans/PRUNING_IMPROVEMENTS_BACKLOG.md#commitment-deferred) is deferred (G2).
The generator makes no global optimality or arbitrary-world completeness claim.
