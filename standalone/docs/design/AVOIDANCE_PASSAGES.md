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
- Each encounter's options are staying back (the face's own side on every move where the face is at the player's
  height) or going past it at one corner (one position in front of the face and past one of its ends; nothing before
  or after) or over or under it; the landing blocks around the hit decide which half is favoured, and the other
  half's points are reserved.
- One builder serves every solve; later domains are conditioned on actual earlier rows.
- No local avoidance, repair or switch-count caps; global budgets keep unfinished work lazy.
- Each side family's switch timings are climbed on optimized solves and a family keeps its 3 best; the repair keeps
  its top 3 points (same ticks, objective within 0.3 blocks of the best) and drops what cannot join them. A decision
  check keeps the best point's rows and queues the other top points beside it; reserves come back only after those
  branches died.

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
face does not cover is not avoided until a solve hits one of its own faces: an end
that another block clips is still an end, and going past it into that block is a
later hit.

Sides of different moves whose regions nest describe one place (`same`), for
example the end of a merged face that moves when the player rises above one of
its blocks. All requirements share the original motion model.

### Stay back or go past

A face can only be crossed by a move along its own axis A (X for an X face, Z for a
Z face, Y for a top or underside). The options (`build_options`):

- **Stay back** (side faces): H's rows on every move where the face is at the
  player's height (both ends of each move, `phase_states`); a move whose side the
  rows so far already prove needs none. A move where H is not offered and nothing is
  proved, or where H's rows are ruled out, leaves no stay back.
- **Go past one corner** at tick k: where tick k's A move starts, the player is both
  in front of the face (H) and past one of its ends or in a gap (an edge side E: a
  side touching H's half-plane without lying inside it). The ends are the face's real
  ends at that height (the sides of its whole cover there, not of the part the move can
  reach), and overshooting them is fine. The corner moves (`prepare_encounter`) are the
  window's A moves that can cross the face's plane while the face is at the player's
  height; an end is not offered on a move whose previous A move is already wholly past
  it (a corner there is staying back). H's and E's bounds hold on
  that one position only (a bound on coordinate c holds at the smallest state of
  `phase_states(k, A, c)`); nothing before or after it is constrained. For an X face
  both are at state k; for a Z face H's z is at k and E's x at k+1, since x moves
  first. A corner family is one direction along the face from the hit (u_h, the hit
  position on the face's horizontal tangent) and one opening in that direction: the
  nearest to u_h, the next, and so on. At each tick it sits past that opening at the
  height of that tick's A move, so an end that moves as the player rises over one of
  a merged face's blocks stays one family. An opening containing u_h belongs to no
  direction (over or under covers it). A corner is built where its own rows are
  reachable (`interaction_reachability`), whether or not H's rows hold for the whole
  move.
- **Go over or under** the hit part (the face's cover at u_h, the vertical run holding
  the hit height): H's bound where the A move starts, from the first tick after the
  hit whose A move has the hit part below or above the player (by its closed or open
  height edges), on while it stays so. A family climbed forward only.
- **A top or underside** (no H): beside it at the Y move that hit it (else the first
  Y move crossing it that the envelope does not settle), leaving by the walk-off's
  faces of its cover's bounding box toward the landing ending the hit's jump
  (`leave_sets`, shared with the walk-off): one row past an edge per option. A face
  whose row is ruled out is blocked, and the next set is tried.

**Landing blocks.** The program stands on a face at each landing or step contact (the
state after its input, on the contact's regions) and at each stepping case that ends
on a face (normal step, blip and blip-up on the higher top at the hit, slab boost at
the jump, corner blip and corner blip-up on the lower landing; a corner jump cancel or
grind stands on no face of its own) (`standings`). A standing's rectangle is the region
holding the reference solve's position there, else the nearest (`targeted`). It lies
beyond a side face when wholly behind its plane, an edge on the plane included.

**The switch window** decides where corners and over/under sit, from the landing ending
the hit's stretch (`landing_side`, the standing at the stretch's end): its rectangle
beyond the face, the hit's stretch, corners starting at the hit tick and climbing both
ways; in front of it (before), the next stretch, starting at the landing tick (z-facing)
or the one after it (x-facing) and climbing forward only; otherwise (straddling, or no
landing ends the stretch) the generator's whole horizon from the hit tick, both ways.
A family with no corner at its start starts at its first later corner and climbs
forward only. Window moves outside the stretch are prepared for corners only.

A second corner (going on round the block) is never part of an option: a solve that
then runs into another face of the block hits that face, which gets its own repair
node. Options are built once per encounter. Each family's start comes first, then the
existing priority (the hitting solve's squared violation of the rows), fewer sides, a
later corner; one with the same effective rows as an earlier one is dropped
(`duplicateOptions`). A corner or over/under option carries its family key, switch
tick, climb mode and the hit face's rows at its switch tick (`EncounterOption`), which
the variant's `family`, `switches`, `forward` and `hitRows` carry to the repair's climb.

Stay back is the stay-back half unless a clear move follows its last row (the face
is gone past over or under it); every other option goes past. A face across Y (a top
or underside) has no stay back. Each returned option is tagged with its half
(`stayBack` and `waysPast` metrics). The favoured half comes from landing blocks
(`stay_back`): a block favours go past when it lies beyond the face, else stay back.
A hit before the landing ending its stretch goes past when that landing is beyond.
Otherwise (that landing in front of the face, a hit after it, which a side face's
X or Z move always is at the landing's tick, or a stretch no landing ends) the next
landing block decides: the program's first later standing on another face than its
latest one by the stretch's end (every run tick lands, on the same face), else the
first of the solve's next anchors (`Route::next_anchors`: the faces of the anchor the
solve heads for and the one after it, `next_anchors`; decision checks take the anchor
from `decision_index`, anchor legs the frame's landing) it does not stand on, beyond
when all its regions are. With neither (past the goal), the anchor guide point
decides, else the objective's direction: stay back when it lies on the face's outward
side. The `encounter` [debug event](SEARCH_RECORDS.md#debug-events) names the rule that decided (`favouredBy`) with
the options built and the corners reachability ruled out. Going past a face never carries `reserve` when an earlier corner turned onto
it, in this solve or any before it: a corner's option records the side it turns onto
(`turned`), the branch meta joins them along the repair path, the kept point carries
them (`RouteBest::turned`), `commit_arrival` adds them to the program's
(`Program::turned`, copied into every child), each solve starts from the program's
(`VariantInputs::turned`, `RepairOptions::turned`) and a repair node adds its path's,
and the generator matches a face to a bound by axis, outward direction and plane. A variant with any choice in
the other half carries `reserve`; its accepted point is `reserved`, and every
choice among accepted points (`point_less`) takes favoured points first, then
`candidate_rank`, so reserved points are held by the same holders as other close
alternatives and come back only after the favoured ones died.

Infer entry/exit regions from finite support geometry. Ordinary landing overlap
precedes that input's horizontal motion, so its next-state envelope may extend
beyond the support. Keep those two meanings separate. For B6 from B5, geometry
supplies Z− entry; a genuinely ambiguous source can admit both X-first and Z-first.
This metadata adds no position or facing pin. Destination geometry and existing
requirements decide whether another exit face is needed.

A wholly over/under-clear segment emits no horizontal rows. Mixed
horizontal/vertical and interleaved obstacles use the same representation, one
encounter per hit face.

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
already entailed. Named step/grind probe uncertainty is preserved; endpoint Y is not
a probe model.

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
   support/contact checks and shared scene replay. Every solve still starts at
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

## Contact regions

A finite contact on a face of several rectangles (a merged ceiling, a top split by a
taller neighbour) is one generator choice with a `regionChoices` entry in its
profile. Inside the DFS the generator first drops every rectangle the shared
`InteractionGate` approach envelope cannot reach at the contact tick
(`reachable_option`, `movement/generation`); a choice left with one rectangle has no
entry, and one left with none is not generated. The root generator adds one `contact_region` item per entry up to
the generator's horizon (`through`, the program's ticks) and walks it first.
Each rectangle is its own family, so the switch climb never mixes them, and a
rectangle is screened jointly with every later item. A repair node keeps the rectangle
its path chose: it starts from the path's rows (`VariantInputs::fixed`) and builds only
its hit face's item.

Independent rectangles are screened as an ordered batch against one approach.
Encounter preparation likewise batches active-member checks and then candidate
face-row checks within each phase. Full proofs, exclusion order and the existing
phase-level budget checks are preserved; conditioning between decisions still
rebuilds the bounds before downstream batches.

## Run-off walk-off items

A run-off's creation screen chooses which side of its launch face it leaves by and
carries that choice on the program (`walkOffs` `{offset, face, options}`, [obstacle
relevance](OBSTACLE_RELEVANCE.md#run-off-walk-off-faces)). The node solve does not treat
leaving the launch face as a generic floor check: `search/engine` drops the floor checks
on the selection's face at its tick, and `ConstraintVariants` adds one `walk_off` item
per selection before `through`, with one option per carried side. One
side is a fixed row in effect; a diagonal tie's two sides branch.

Floor checks (`constraints/contacts` `floor_checks`) are per top face: an
`earlier_floor` check when a descending move crosses the face's plane unplanned, an
`unplanned_stair` check when input 0 could step onto it, one `{offset, face, region,
reason}` per cover rectangle. The root keeps every check; its rows (`avoid_contact_rows`) are named
`<reason>:<face>`. These items never join the hit faces or the switch
climb, and choose their exact rows (`kind='walk_off'`).

## The repair tree

Every solve (decision check, anchor leg, final frame, finalization re-solve) runs the
same repair loop (`search/repair` `RepairLoop`), a depth-first tree of generators.
The root is the caller's generator (`search/engine`) with no hit face, so contact
checks, contact regions and walk-off choices are enumerated up front but faces are
not; a finalization re-solve has no generator and its root is its fixed branch. A
first solve therefore runs without avoidance rows.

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
Only the same key again in one path (the repair did not move the hit) is pruned
(termination `enumerated_obstacle_hit`) and logged in the repair state's `repeatedHits`
(face, tick, rectangle, path, branch) and the `repeatedHits` metric, a sentinel for
investigation. Going on round a block's second corner is a hit on its next face. The
switch climb ranks a hit point by its own objective, as a clean one.

### Deferred clips

A solve that a later movement follows (every node and leg solve but the route's final
arrival: `RepairOptions::defer_last_movement`, set from the solve policy's purpose)
leaves some clips to the next movement (`RepairLoop::scene_check`). `program_ending`
(`constraints/encounters.cpp`) finds the program's final contact, the latest state it
stands on a face: a landing or step contact's state after its input, or a
[stepping case](STEPPING_CASES.md)'s own face (the higher top a normal step, slab boost,
blip or blip-up ends on; the lower landing of a corner blip or corner blip-up, which
end beside the higher face; a corner jump cancel or grind stands on no face of its own,
so the landing it launched from stays final). The last movement is the stretch whose
move reaches that state (from the previous cut), plus any inputs after it; the ending
rectangle is that face's region holding the position there, else the nearest. `deferred_clip` defers a clip only in that last movement: on a side face when
the rectangle is not wholly behind the face (an edge on the plane counts as behind), on
a top or underside unless a plane separates its outline from the rectangle with the
movement's start on the outline's side. A deferred check is feasible and keeps the clip
with `deferred` naming the final contact's face; the replay stopped at the clip, so the
next frame, which re-solves the program from t0, checks the rest and repairs the clip
knowing where the route goes on. The report shows it under its route ("Deferred to the
next movement: ...").

Expanding a hit point runs a **repair node**: `ConstraintVariants::child(hit, rows)`,
the root's inputs, building only that face's item, on top of the point's rows (which hold
every rectangle, walk-off and contact check chosen on the path; `VariantInputs::fixed`; a finalization node rebuilds its inputs from the clipped plan,
`for_plan`). Its variants keep those rows and add the face's; its families are keyed
with the node and climb like the root's. A further hit below opens a node below it,
so a hit on a stretch a parent already passed is repaired the same way.

Once nothing is left to pull (queue empty, root exhausted, no node running, so every
family is settled) a **decision point** chooses what to expand (user, 2026-12-07). The
**top points** are the usable clean points of the families' kept timings, ordered
favoured first, then `candidate_rank`: the best and up to 2 more (`kKept` 3 in all) with
its ticks and an objective within `kFallbackGap` 0.3. Every unexpanded hit point of a
kept timing is a candidate unless it ranks below the third top point or more than 0.3
below the best; such a hit point, or one of a timing its family dropped, is dropped
(`dropped`). A hit point's objective is that of a solve that ignored the face it hit,
and its descendants only add rows, so a dropped hit point cannot produce a clean point
among the top points. The decision point expands a candidate competing with the best
point overall (clean or candidate: within 0.3 with its ticks, or better), from the most
recently expanded node first, best first; one node runs at a time, and the loop ends
when no candidate is left. Without a clean point every hit point is a candidate, so
expansion goes on until a subtree yields one or none is left.

A hit point of the half the guide did not favour is never dropped: when it is not a
candidate it waits as one of the solve's reserves (`hitPoints` neither expanded nor
`dropped`). Reserves come back only
after everything chosen died ([execution reference](../ANCHOR_SEARCH_EXECUTION_REFERENCE.md#repair-reserves)):
`released_reserves` clears the state's clean points and sets `expansionDue`, so the
resumed solve, which repeats no request, expands the best of them. Faces no solve
touches never get items: the optimum without them bounds every variant, so they can be
ignored safely. Partial combinations are screened by intervals only, because every
branch is solved and the solve is the relaxation check. Up-front enumeration of every
obstacle was slower for equal best relaxed objectives
([evidence](../../research/encounter-groups/README.md)).

## Unknown probes and shared collision repair

Named step/grind phases come from both the profile and shared model metadata.
Their internal Y probes remain uncertain. Keep the selected prerequisites and
let the existing named-case scene replay judge them; rejected uncertain repair
work remains unresolved rather than acquiring an absence certificate.

Without an initial generator (the frame-end re-solve of a fixed branch), a repair
node's generator comes from `for_plan`: bounds from the real compiler and the
selected vertical schedule of the clipped plan, the branch's rows fixed, the hit face
its one item, and screens refined by the disk relaxation (`VariantInputs::refine`).
It uses the same phase builder; its rows carry program ticks. There is no second
bounded permutation implementation. Earlier facings remain adjustable; shared scene
validation still judges the result.

## Budgets, continuation and compatibility

Avoidance/repair runs until completion, the session's global time/call limit or
cancellation. There are no local 32-attempt, 128-option or derived timing-queue
limits, periodic slices or branch rotation. Per-request numerical timeouts and
unrelated movement/wall-hit domain settings keep their separate meanings.

The frontier saves a selected option before interruptible analysis, publishes a
complete expansion atomically and retains untried siblings. The repair tree's hit
points and running node (with its generator cursor) survive JSON/checkpoint
persistence (repair state version 4: `hitPoints`, `node`, `expansionDue`); ephemeral
infinity-containing envelopes are rebuilt. A running node or a due expansion counts
as pending in outcome classification.
Completed exact requests are not dispatched again unless explicitly retrying
unresolved work under its own contract.

## Choosing among alternatives

Each emitted variant carries a `family`, a digest of every chosen item with its
side keys or, for a corner or over/under, its family key (or the effective key of a
non-passage option such as a landing rectangle), `switches`, the input of every side
change in item order, and `forward`. Variants of one family differ only in when they
switch. In rank mode with `climb_families` (anchor legs and the last leg of the anchor
search) `solve_contact_branches` solves a family's first arrival (its start), then the
held variants one switch input away from its best point (only the later one for a
`forward` family, or for a switch whose hit-face rows the best point's solve keeps more
than `kSideSlack` (1e-3) from binding: that switch does not bind, so an earlier one
cannot do better), until neither neighbour improves; a family without a feasible
point visits its next held point in arrival order, and an unknown outcome counts as
infeasible; a hit point ranks by its objective. Variants never visited are counted as
`heldUnsolved`. A family of a repair node is keyed with that node and climbs
separately. A family keeps its 3 best solved timings, hit or clean (`kKept`); a point
of any other timing is dropped (a reserved hit point waits as a reserve), so the
[repair tree](#the-repair-tree), the confirmation walk and the node's other top points
see only kept timings. Every family is climbed, the best accepted alternative (favoured first,
then `candidate_rank`) is kept, and
up to `kFallbackLimit` (2) others with the same ticks and an objective within
`kFallbackGap` (0.3 blocks) are saved as `fallbackVariants` for the DFS to restore
if a later leg fails. On the relaxed backend these are relaxed points; an alarmed one is answered at full
strength ([numerical backend](../ANCHOR_SEARCH_EXECUTION_REFERENCE.md#numerical-backend-and-frame-end-re-solves)),
and a point rejected there is never saved as a fallback. The family state and held variants persist in the repair
snapshot, so a resumed climb solves nothing twice.

The DFS context fingerprints the constraint generation and repair policies, so a generator cursor saved under
another policy is refused. The scene fields `maxContactBranches`, `maxPassageCandidates`, `maxBlockagesPerObstacle`,
`maxHorizontalBlockagesPerObstacle` and `maxVerticalBlockagesPerObstacle` limit nothing; scene normalization
(`scene/normalize`) strips them.

## Side families in search branches

Terms: a **commit** keeps a decision for the rest of the solve
and is walked back only on infeasibility, through fallbacks (group-end arrivals,
`commit_arrival`, `search/dfs`). An **intermediate choice** is a branch decision inside an
[encounter group](ANCHOR_POLICY_DECISIONS.md#o8--encounter-groups) that sibling
branches can still replace; decision checks make intermediate choices.

Inside a group, movement and avoidance are decided together: a feasible decision
check climbs every side family's switch timings at the node objective, keeps the
best point as the branch's intermediate choice, and queues the other top points beside it.
`ConstraintVariants` `branch_choice` defines what an accepted variant chooses:

- a face item chooses its side family `{kind: face, faces, begin, end, sides}` (the same side keys the climb's `family` uses); a repair node's variant
  carries its path's choices before its own;
- a `contact_region` item chooses its exact rows (`kind='region'`, `face`,
  `offset`); a contact check chooses its exact rows (`kind='contact'`, identified by
  `face` and `offset`), and so does a walk-off item (`kind='walk_off'`, `face`, `offset`).

Each variant carries `branchChoices` (those choices, canonically sorted) and
`branchKey`. The decision check (`search/dfs` node evaluation) keeps every row
the witness's repair chose (avoidance, contact-region, contact-check and
contact-repair rows) as retained position constraints, as a group-end arrival does
(`commit_arrival`), and drops the `regionChoices` up to the node, whose rows are now
kept. A node ending mid-air keeps the rows of the jump it ends in too: a clip on that
jump on a face past its ending rectangle was deferred without a row
([deferred clips](#deferred-clips)), and one in front of the target
landing was repaired toward it. `append_choice` copies the rows into every child. A
later solve's scene validation still covers the earlier stretches: a re-solve can drift
into a face no kept row covers, and that face gets a repair node on its stretch like any
other hit (`obstacle_key`).
The other top points are queued beside the winner (`search/repair` `node_alternatives`,
user 2026-12-07): the accepted points of the families' kept timings over the whole
repair tree, whatever their branch choices, ordered favoured first, then by
`candidate_rank`; the best and up to 2 more with its ticks and an objective within
`kFallbackGap` (0.3), without the winner, are the node's `siblings`, and every other
clean point is dropped. When the top points are favoured, the reserved half's own top
points are held (`alternatives`), and the solve's reserved hit points wait after them
as one more held program ([repair reserves](../ANCHOR_SEARCH_EXECUTION_REFERENCE.md#repair-reserves)). Each becomes a solved program built like the winner (its own
rows) with its own `decisionNode` and the winner's `decisionParent`; one
that equals an earlier program is dropped. The frontier keeps them per node in its
continuation (`alternatives`, with `decisionParents`): the siblings go into the queue
at once, as restored, and it queues the next held one only
when the branch died: no live program (queued, in flight, expanding, or waiting
in the frame for a group-end solve) descends from the node or from an alternative
already restored for it, its siblings included (`restore_alternatives`, `search/frontier`, checked before every
take, before the frontier reports exhaustion, and by the DFS once the frame's
source is exhausted). A node with a validated group-end arrival below it
(`succeededNodes`) restores nothing; group-end fallbacks recover from later
failures there. Siblings and held alternatives are stored in the node cache entry, so a resume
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
option with its rows; a `screenExclusions` entry for a rejected option
names the item it assigned, the option rows and the passage.
Timings distinguish preparation, generation and conditional analysis; inclusive
times overlap. `avoidanceMetrics` combines the root's, the finished nodes' and the
running node's metrics, and counts the tree: `hitPoints`, `repairNodes` (expanded hit
points), `droppedHits` (dropped unexpanded), `reservedHits` (neither expanded nor dropped), `repeatedHits` (pruned repeats of a path's
hit), `heldUnsolved`, `reservedAccepted` and
`reservedChosen` (accepted and chosen points of a reserved half).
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
