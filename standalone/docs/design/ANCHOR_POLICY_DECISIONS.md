# Anchor search decisions: DFS, binary turns and observability

The policies of the anchor DFS, O1 to O14. The [execution reference](../ANCHOR_SEARCH_EXECUTION_REFERENCE.md) is the
combination, pruning and dispatch table, and [decisions](../DECISIONS_AND_PLANS.md) holds the one-line rulings these
sections expand. Feasibility scheduling is in [O4](#o4--exact-dfs-node-feasibility-and-solve-cadence); visit scope is
in [O6](#o6--revisit-generation-deferred-same-block-jumps-required), with the deferred revisit design in its own
plan.

## Contract

- A hard transfer between anchors is one jump after any number of setup hops on the source; a validated one-jump
  transfer latches the anchor pair for the whole solve. Hard transfers are assumed never to step (O1).
- J, R and A count jump, run and air inputs local to the current required-anchor span (O2).
- An infeasible node solve rejects only that node and its descendants, never an untested ancestor (O4).
- Each decision is either a turnaround or ordinary, by one approach edge plus a 0.3-block margin at a >110° guide
  turn; the label picks the ordering key (O5, O7).
- Inter-block returns are not generated; repeated jumps on the current face are (O6).
- An encounter group is one frame; arrivals are compared only at its end (O8).
- An ordinary decision queues jump-now children and faster take-offs (O9), and holds in reserve backward moves (O10),
  launch-face jumps that do not fit (O11) and a stepping move's other sides, behind its forward side (O12).
- Siblings are solved together; those within 0.3 blocks of the best are expanded, the others held behind them (O13).
- Every node and leg solve optimizes its objective ([search objective](SEARCH_OBJECTIVE.md#contract)).

## O1 — Hard-jump status is a solve-wide latch

A hard jump has one transfer jump between S and E. It can have any allowed number of setup jumps that land back on S before that transfer. This applies to every starting anchor, including the implicit opening support.

A validated one-transfer S→E witness latches the ordered pair globally for the solve, across changed incoming histories/backtracking. Preparatory S→S hops remain legal after the latch. Ordinary runs and setup jumps remain subject to the original domain, and all requested grounded impulses still count in J for ordering. No initial-span exception is needed.

The transfer starts after the last completed source contact before the target arrival. Earlier impulses are preparation; the final transfer has exactly one requested grounded impulse. An unfinished prefix can be preparing or in flight without already committing to target versus source landing. A source contact in the target-arrival input belongs to that same physical transfer case rather than resetting preparation. Aliased patches use physical owners.

Examples after a latch:

```text
S → S → S → E    allowed: setup hops on S, one transfer to E
S → air → S → E allowed when the final S→E transfer jumps
S → C → E        outside the hard transfer domain: intermediate support C
S → S → E        excluded if the final transfer is only a run-off, without a jump
```

Initial-0 Real11 jumps at0 back onto B1@12 and at12 to B2@21. The first is preparation; the second is the hard transfer. A latch learned from jump8→B2@17 must preserve that initial-0 program. Preparatory hops on later anchors receive exactly the same treatment.

Global latches survive certifier abandonment. A slower arrival is kept unless a faster path can land where it does, at
least as fast ([O14](#o14--a-landing-a-faster-one-beats-is-dropped)); how many jumps or run ticks it has does not
matter. Earlier preparation histories/actual programs are not
merged. Optional inter-block revisits remain deferred; same-source setup does not consume the required-anchor cursor.

**Declared assumption:** hard transfers between anchors never involve
stepping; only ceilings can shorten the ordinary-flight bound. Completed stepped
transfers cannot learn/satisfy a latch. Closed or pending source-local preparation
is not blanket-rejected. Unknown shortening ceilings contribute zero to the bound.

The hard-jump and comparison policies are part of the search's checkpoint context, so a checkpoint saved under another policy is refused. Latch/arrival records expose preparation impulses, transfer impulses and the source-contact boundary. No movement physics or continuous objective equation changes.

## O2 — Requested grounded impulses are the jump count

Absolute T; J/R/A local to the current required-anchor span; J counts requested grounded jump impulses. Named jump cancels keep the horizontal jump impulse while losing the vertical effect, so they count as J.

```text
J = count(grounded[t] and jump[t])
R = count(grounded[t] and not jump[t])
A = count(not grounded[t])
span_ticks = J + R + A
```

There is no separate effective-launch ranking metric. Preserve the named case's existing compiled horizontal/vertical behavior and independent validation. An ordinary jump with false support assumptions remains invalid; the named cancellation is an explicitly modeled outcome rather than evidence of such a mismatch. [Counter](../../native/cpp/include/pkc/search/comparison.hpp) (`comparison_label`), [named vertical validation](../../native/cpp/include/pkc/vertical.hpp), [case regressions](../../native/cpp/tests/movement/cases_test.cpp).

Same-block hops do not reset the span start. Only a required-anchor advancement does. Whole inputs retain their existing phase/counting convention, including landing then horizontal run-off during that input.

## O3 — Finite extended B7, backward guides and onward objectives

### Real11 task

The task lands on the finite B7: minimum landing time, then MAXZ at that landing time. Its box in
[the case](../../cases/real11/physical-anchors.json) is:

```text
B7: [729, 0, -1095, 730, 7, -1093]
     xmin ymin zmin xmax ymax zmax
```

The terminal anchor guide is the goal face's whole player-space far edge along the objective, here +Z: the cover boxes
that reach the cover bounding box's far side, each flattened onto it (`terminal_set`):

```text
G_finish = x 728.7..730.3 at (y 7, z -1092.7)  # the block edge -1093 plus the half-width
```

The objective has no X preference, so the guide keeps every X along the edge instead of picking one. The terminal guide
point, which turn boundaries and reports read, is the cover point nearest that edge's middle (on a rectangular face,
its midpoint; on a notched face, still on the face): `q_finish = (729.5, 7, -1092.7)`. Actual finite support still
imposes horizontal landing bounds; the task has no X<729.7 inequality or virtual height goal.

Support allows player-body overlap, so the player-space edge is the legal player-centre bound, subject to the solver clearance on the face's regions. Do not add a new centre cap at the guide point or remove normal overhang support merely to make the picture and optimum coincide.

### Guide recursion and objective

Anchor guides are inferred backward from this finite edge. Each anchor's guide set is the part of its face's cover
nearest the next guide set (player space, from the scene's face table; `nearest_set`, `spatial/cells`): per cover box and axis, the
box's overlap with the next set, else its end nearest it. Lined-up faces keep an edge; a face off to the side
collapses it to a point, and every earlier guide is then a point. Ties between disjoint pieces stay in the set. The
start's guide is the original initial position. The guide points (`GuidePlan::points`) are the same chain from the
terminal point, each the cover point nearest the next; turn boundaries (O5) and reports read them. Do not average
disconnected covers into blocked space.

The stage's onward direction at arrival E runs along a nearest pair of E's guide set and the next one, N's: from E's
set point nearest E's guide point, so a stage has one direction.

```text
p_E = nearest(G_E, q_E);  p_N = nearest(G_N, p_E)
d = normalize_xz(p_N - p_E)
objective_E = maximize(d.x * X[T_E] + d.z * Z[T_E])
```

Across lined-up edges d is their normal: the axis of the course.

`onward_objective` (`search/anchors/policy.cpp`) builds it as a POSITION objective with `customYaw`. It ranks a frame's
arrivals at equal ticks, scored on each arrival's own witness path (`DfsSearch::witness_rank`), and it is the aim of a
program whose end point is its target (below). Physical landing constraints remain independent. No waypoint equality,
progress-based pruning, slack work or constant FEASIBILITY objective is introduced.

A decision check and an anchor arrival optimize the program's
own objective (`AnchorScene::program_aim`). It aims from the program's end set toward the next required
anchor's guide set. The end set (`AnchorScene::end_set`) is the guide set of the contact the program ends on, placed
toward that target by the rule the anchor guides use (`contact_set`): the part of the contact's rectangle (its
program's rows there) nearest the target, first clipped to the program's reach at the contact's tick. That contact is
its last landing contact (every program ends grounded). A stepping case is placed
by the same rule on the face it puts the player on, over the rectangle every row at that tick holds
(`case_set` over `after_rows` or `landing_rows`; [stepping cases](STEPPING_CASES.md#where-a-case-puts-the-player)): a
case visiting its higher top uses that top at the state after its input, a corner blip or corner blip-up its lower
face at its landing input, in front of the X face where its own rows hold it (an anchor is a face, never the corner's
open region). A terminal support always repeats the last visit's face: every choice that names one lands or
steps onto it at its own tick. No set falls back to an unclipped one. The clip accepts a reach interval inverted by up
to the envelopes' own tolerance (`kIntervalTolerance`), so a program whose envelopes don't contradict always keeps
part of its rectangle: an empty set is an error (an event without rectangle rows).
Before any landing the end set is the scene's initial point, unclipped (the player's
exact start). An end edge's tie is broken at the decision point the program carries (below): the end set's
point nearest it is the end point. When the end point is inside the target anchor's turnaround boundary, the end set is
placed again toward the anchor after it, and the objective aims there. The aim runs from the end point to the target
set's point nearest it: a nearest pair of the two sets, so across lined-up edges it is their normal wherever the end
point lies along them. When the end point is on the target the objective aims onward from it (`onward_objective`);
with no guide past the target that is the scene objective. Landing on a group's last anchor across its whole cover
therefore aims like that group's end. Every program objective but one on the goal (every anchor reached, standing on
the goal face) also scores one free tick past the program's end, coast factor 1
([search objective](SEARCH_OBJECTIVE.md#contract)).

Node and leg solves optimize their objective (`stopOnFeasible` false); they keep scene/anchor acceptance, repair,
feasible-yaw seeds and original-state re-solves. The final landing optimizes the task objective (MAXZ).

## O4 — Exact DFS node feasibility and solve cadence

### Rejection rule

There is no separate ancestor-testing or prefix-check subsystem. We choose **when to run the normal continuous solver on the exact current DFS node**. That model contains the node's full fixed history from the original initial state through this node and nothing later. Earlier facings remain free. It contains all required past contacts/anchors and the selected physical alternatives, without adding a future end-anchor condition at this node's clock.

- If that exact node's designated solve is infeasible (an unknown outcome counts as infeasible), reject that node and its descendants and backtrack.
- If a descendant is infeasible, do not mark any untested ancestor infeasible. Return to its parent and try another child.
- A failed longer end-anchor program says nothing negative about a shorter ancestor unless the solver actually solved that shorter node's own model.
- If one physical alternative fails, only that alternative fails; unresolved sibling alternatives remain.
- If all represented children are exhausted, DFS may backtrack from the exhausted parent. That is search exhaustion, not a new continuous-infeasibility result for the parent.

Example: P has children P+A and P+B. Solving P+A and finding it infeasible rejects P+A. P and P+B remain eligible. Only solving P itself, with neither A nor B in the model, can give an infeasible result for P. Parent links store ordinary DFS ancestry; there is no attempt to infer a failed ancestor from the failed child.

A completed designated no-solution attempt is an operational rejection under the user's solver-accuracy assumption. Record the actual status. Cancellation, unstarted work, errors and incomplete model construction do not pretend to be a completed node solve. Cache results by exact node/model so a checked node is not redundantly solved after resume. Do not put changing repair progress into its semantic physical identity.

### Implemented default: solve each completed movement decision

The default performs a guided feasibility solve after every **completed meaningful movement decision**, always at required anchors and the finish. This is a clear initial baseline: an impossible selected jump/contact is rejected before extending it, and rejection has an unambiguous exact-node owner.

A decision level here means a completed jump/landing or selected physical contact/case choice. It does **not** mean a simulation input or a raw one-input run-tick construction node. Consecutive ordinary ground-run inputs are preparation of a run-length choice and are included in the next completed movement decision's model. A run input stays on its named face; a one-input walk-off onto another face (a flat crossing, shallow drop or step-up) is a completed landing decision. A longer run (R2 to R3) is not a decision and gets no solve. If a whole run-duration action is exposed as a meaningful decision in a different generator, count that action once, not once per input.

For example, run3→jump→land on the same block is one completed movement decision including its run preparation. A second setup jump is another level. Required anchor arrival is always solved even if it occurs before the next scheduled level. Existing [`append_choice`](../../native/cpp/include/pkc/program.hpp), [`generate_choices`](../../native/cpp/include/pkc/movement/generation.hpp) boundaries provide the underlying actual choices; distinguish raw construction steps from this solve cadence explicitly.

Each feasible node retains the rows its repair chose (its route's own constraints: the exact avoidance/contact rows) ([side families](AVOIDANCE_PASSAGES.md#side-families-in-search-branches)), plus a yaw seed; no fixed X/Z/velocity seam is created. `evaluate_node` calls `commit_arrival`, whose `retain_prefix` preserves those rows before the next movement extension, as repair rows (`ConstraintRow::part`; a row the program already has keeps its own part). Every other row (support regions, contact regions) is compiled again from the program itself, so it is never kept twice. Later node/anchor solves still optimize all earlier facings jointly from the original state, within the retained constraints. This does not introduce optional-support **comparison goals**: actual time comparisons/promotion remain at required anchors/final task. An internal feasible node is not a new required anchor. The solve's other top points become solved siblings beside its best (O13).

The interval is a setting (`anchorSearch.solveEveryDecisionLevels`, default 1); measuring 2 or 4 is deferred (S5 in the
[deferred-work register](../DEFERRED_WORK.md)). Required anchors and the final task are always solved.

### Full-finish pruning and lazy checks

One validated full incumbent bounds new/selected candidates. Compute optimistic
finish `T+max(H,V)` from phase-correct landing-state covers and applicable latched
ceiling-aware flight minima. Exclude only if strictly later than the incumbent. Equality remains eligible,
including unfinished work; a separately justified positive remaining bound can
then exclude it. Guide distances are estimates, not these pruning enclosures.
Incumbent updates do not rescan
queued bounds. A different earlier history is a different candidate. In the final frame a program already at or past
the ticks of the frame's best scored finish is held as a reserve (`frame_best_reached`), equal ticks included, until that
finish fails its frame-end re-solve ([execution reference](../ANCHOR_SEARCH_EXECUTION_REFERENCE.md)).

## O5 — Preliminary binary turnaround heuristic and observability

Each decision is either turnaround or ordinary. Classify its current decision point against the preprocessed approach-facing edge plus margin, then select the corresponding existing heuristic. Do not split a decision into input contributions, aggregate different mode costs or introduce a third membership class. It is a preliminary heuristic, observable and tunable (S6).

### One approach edge, including an imaginary diagonal edge

Detect guide turns >110°. For E between S/N, construct one horizontal normal pointing away from their approach side:

```text
u_S = normalize_xz(q_E - q_S)
u_N = normalize_xz(q_E - q_N)
n = normalize(u_S + u_N)  # approach bisector; away from S/N
c = min(dot(n, v) for v in player_space_footprint(E))  # the corners of E's face cover bounding box
m = 0.3  # initial spatial margin; configurable and logged
is_turnaround = dot(n, decision_point_xz) >= c - m
```

The line n·p=c is E's approach-facing support edge. If the approach is diagonal, it is the imaginary diagonal edge supporting the footprint on that side. Move it toward S/N by m. At an axis-aligned reversal with E's block starting at X=10 (its face at X=9.7), the boundary is X=9.4. For a diagonal normal `(1,1)/sqrt(2)` and a face footprint `[9.7,12.3]×[9.7,12.3]`, the boundary is X+Z=19.4−0.3sqrt(2). The footprint is player space; the margin is a separate heuristic (`turnaround.spatialMargin`), not the player's half-width and not a new collision clearance.

The one-edge/bisector construction gives a deterministic binary answer for every finite decision point; equality belongs to turnaround. A zero horizontal guide leg cannot define the110° cue, so no turn boundary is registered for that triple; the decision uses ordinary behavior unless another applicable boundary contains it. Do not add an undefined/possible membership label.

Use only the relevant route neighborhood `(S,E,N)` for a boundary; a past turn's unbounded half-space must not change heuristics in unrelated later spans. Multiple applicable boundaries still produce one boolean (inside any), with matched boundary IDs recorded.

### Decision location and heuristic selection

The classifier uses the actual current DFS decision location: original initial X/Z at the root, then the current node's validated witness position. That point is a reference for choosing a heuristic, not a fixed continuous endpoint. Children still re-solve all earlier facings from the original state.

Choose one mode for the decision and use it for ordering that decision's alternatives:

```text
if is_turnaround:
    key = (absolute_T, -span_J, span_A, stable_id)
else:
    key = (absolute_T, -span_J, span_R, stable_id)
```

All J/R/A counts remain local to the current required-anchor span. There is no R_outside+A_inside score. A jump/compound choice crossing the boundary is not partitioned; the next decision is classified again at its own current point. Pending symbolic construction work uses the owning decision's already selected mode rather than inventing an uncomputed landing location. Actual node solves/anchor comparisons retain their existing scopes.

Solving every decision supplies a validated node point before its next movement decision. Do not substitute reachability-envelope membership or branch the heuristic into several possibilities.

In turnaround mode, use T/−J/A. Outside, use T/−J/R. The key orders the queue and never drops anything. Global hard topology stays single-jump wherever already latched. Do not split one run of ticks into differently ranked pieces.

The margin is 0.3 blocks. Any change must remain a documented binary rule.

### Decision point and velocity

A program's `decisionPoint` and `decisionVelocity` are the position and stored velocity of a validated witness at its
`decisionPointTick`, with `decisionPointSource` saying which witness:

| Source | Set by | Witness and tick |
| --- | --- | --- |
| `original_initial` | the first frame's roots (`DfsSearch::generate`, `search/dfs_search.cpp`; later frames' roots keep their arrival's point) | the task's initial state, tick 0 |
| `validated_node` | a decision check, for its best point and each other top point it keeps (`search/dfs.cpp`) | that point's own witness, its last tick |
| `validated_anchor` | a scored arrival (`DfsSearch::score`), a leg's queued alternative (`variant_record`) or a frame-end answer (`frame_end`), all in `search/dfs_search.cpp` | that solve's witness, at the arrival tick |

The witness's scene check can defer a side-face clip to the next movement
([deferred clips](AVOIDANCE_PASSAGES.md#deferred-clips)); the replay stopped there but the decision point is the
unclipped end state, which can stand past the side. `commit_arrival` (`search/dfs.cpp`), which every validated source above calls,
records that side face as `deferredSide`, and O12 reads it.

Children inherit their decision's annotations (`search/node.cpp`). The turnaround classifier (O5), the
landing rules (O10) and the side rule (O12) read the point; the launch-face fit (O11) and the sibling ranking (O13) read
both. The velocity is the kept witness's, from a
solve that scores speed only through its free tick past the end, not an optimized speed
([search objective](SEARCH_OBJECTIVE.md#contract)).

The decision objective (`AnchorScene::program_aim`) reads `decisionPoint` only to break an end edge's tie: before
a node's own solve that is its parent's point.

### Observability of this preliminary rule

`observe` (`observability/turns`) keeps one compact record per decision whose mode is selected:

| Field | Purpose |
| --- | --- |
| Decision/node/parent IDs, anchor span, decision depth and absolute input/state | Identify the exact choice and its owner. |
| Decision X/Z and position source | Reproduce which point was classified; distinguish original state, validated witness and any later batching reference. |
| Boundary/guide IDs, source S/E/N, edge normal/c, margin/value units and policy version | Reconstruct the axis/imaginary-diagonal edge without copying geometry into every row. |
| Signed edge distance n·p−c and signed margin-boundary distance n·p−(c−m) | Explain how close the decision is to changing its binary label. |
| isTurnaround, selected heuristic and actual priority tuple with T/J/R/A | Verify the label selects precisely one agreed rule. |
| Hard-latch state | Tell whether the anchor pair was already limited to one jump. |
| Feasibility/selection outcome and solver/worker timing references | Relate heuristic choices to search behavior and cost. |

Later full-history solves can move the earlier decision location. `replay` records its replayed position and distances and
whether the same boundary rule would flip the label: a diagnostic, never a third mode or a constraint, and the decision
keeps its label.

The report's `observations` (`turns_summary`, `search/application`) give per span the counts of both labels, selections,
replay flips, raw and shifted edge distances, solve outcomes, solver seconds and calls; the report also counts
`finishReserves` and `finishRestorations` (the final frame's `frame_best_reached` reserves, O4). `anchorSearch.observability` turns the records off without changing the search.

## O6 — Revisit generation deferred; same-block jumps required

Inter-block revisits are not generated. Preserve their design for later in [REVISIT_DISCOVERY_DEFERRED_PLAN.md](../../research/design-plans/REVISIT_DISCOVERY_DEFERRED_PLAN.md). That document records complexity, lazy repetition-family generation, future milestones/tests and resumption requirements; it is not current implementation work.

Multiple jumps on the current block remain supported:

```text
A → A → A → B       allowed: setup jumps on A, then forward
A → air → A → B    allowed: local hop, no other support visited
A → C → B          allowed if C is a permitted new optional support
A → C → A → B      not generated now: inter-block return
A → B → C → B      not generated now: inter-block return
```

Use stable physical support provenance: a visit names the merged top face its landing contact stands on, or a named case's higher top when its position after is on or over it (normal step, slab boost, blip, blip-up, airborne or above the top included), read from the event's `face` (a flight case's landing too, [`heuristics/stepping`](STEPPING_CASES.md#where-a-case-puts-the-player); `AnchorScene::visits`, `search/anchors/policy`): its name in the scene's face table ([scene surfaces](SCENE_SURFACES.md#faces)): its blocks' ids joined, so a block whose top touches no coplanar neighbour is named by its id, and run ticks across a flush seam stay on one face. Anchors, the start and the goal are declared as blocks and searched as their blocks' top faces (`SceneGeometry::block_top`; `anchor_settings` resolves the anchors): such a face may be merged with neighbours and is assumed never split, and different anchors are assumed to be on different faces. Ignore transient air; compress consecutive same-face occurrences only for eligibility. Keep every jump event, input count, physical patch/case and actual program in the solver model.
Track departed faces: the current face remains eligible for repeated local jumps; after another face is visited, the departed face is ineligible for every interaction at the feet (landings, lower landings and the blocks a stepping case steps onto, over or around), while ceiling hits, grinds and wall contacts with it stay allowed. Apply this before expensive contact generation (the `feet_allowed` context predicate) and audit emitted programs as well. Initialize from the original support and reconstruct the same state on resume; supplied roots violating this selected domain must be identified explicitly. Do not use a visited set that rejects the second landing on the **current** face. A feet touch that is itself a visit at that tick is that arrival, not a return: a blip that lands on a lower face and steps onto another in one input visits both.

A required-anchor cursor advances only on its next actual required contact, never from a same-block setup hop. Optional supports are not globally disabled. Required order remains enforced; do not enter a later required anchor prematurely if that would require a currently unsupported return to fulfill the required sequence.

Global hard latches intentionally restrict the transfer to one jump. Same-block setup preparation remains available on the departure anchor in both latched and unlatched spans, including recovery. Do not accidentally remove all same-block hops from the generator while enforcing no inter-block returns. At an ordinary decision, a setup jump that does not naturally fit its merged launch face is held as a reserve, not dropped ([O11](#o11--jumps-back-onto-the-launch-face-must-fit-it)).

Current tests must assert both sides: several legal same-block jumps are generated/validated, while A→C→A is excluded as deferred feature scope. Logical DFS backtracking is allowed and is not a physical revisit. No revisit-pair source/family cursor is implemented now; positive-duration horizon and ordinary source limits still bound local chains.

## O7 — Turnaround heuristic means momentum ordering

One turnaround decision uses `(T,-J,A,id)`. At equal T/J, fewer A
favors R.

Global hard topology and regional mode are independent: a latched span still has
one actual transfer after allowed source setup hops.

## O8 — Encounter groups

Consecutive anchor pairs whose encounters are
near each other form one group. `encounter_groups(names, geometry)`
(`search/anchors/policy`, stored in the guide plan's `groups`) starts at a pair's
end face and grows over faces of any direction whose cover touches a member face's
in player space (`Face::touching`). A face joins
when some landing face of the chain can hit it (`reach` in its
[face table](OBSTACLE_RELEVANCE.md)), and every member extends the chain; the kinds
only label members: top faces a landing face can land on (`landing`) become
landings, the rest are hit/ceiling obstacles. The group then runs through the last
later anchor face among its landings, and the next group starts at the following pair. Real11: B4 → B7
is one group (B5, B6, B7); in the extended task B4 → B22 is one group (anchors
B5, B7, B20, B22), reached through B6, which is only hit, and B8, both of which B22 touches.

A frame searches one group (cursor `anchorIndex` … `groupEnd`). Anchors inside it
stay required and ordered (`audit`); a group-end arrival must have visited them
all, and feet stay forbidden on anchors after the group's end block. Arrivals
are chosen only at the group's end; before it solved siblings are ranked (O13) and landings a faster one beats dropped
(O14). Inside a group the hard latch is per pair:
a validated group-end arrival latches every pair whose transfer is one jump
(`AnchorScene::transfer_structure` with `until_arrival` ignores the later pairs' history),
and every latched pair the program has entered is enforced.

## O9 — Faster take-offs

The **take-off search** decides how long the player stays on a face before the move that leaves it. Its rule is the
user's principle: "per-landing face (with pretend faces treated similarly: as distinct) minimum total-tick transfer".
From a decision on face L, every other landing face M gets its fewest-total transfer (run ticks on L, then a
departure and its landing), with every transfer tied at that total. A run tick (a grounded tick without a jump)
leaves the player on L, so outside turnarounds it is generated only inside such a transfer.

An **ordinary decision** P is a grounded program whose last decision is not a
turnaround (`decisionTurnaround`). Its expansion generates jump-now children only
(`run_tick_choices` false in the generator context: no run tick, walk-off or
`normal_step`). `faster_takeoffs`
(`search/node`, from `search/frontier`) then adds the transfers with run ticks, bounded by time:

- **Landing faces** (`face_key` of `AnchorScene::takeoff_launch`): a supported face by name; a pretend face (a
  retained height with nothing under the feet, over a blip-up's higher top or a corner blip's or corner blip-up's lower
  face) by name and height, so two pretend
  faces of one top at different heights are two faces, and a pretend face of L's own top is not L. The frame's goal
  (an anchor or the final goal) is one face at every height: ending on a pretend face above it arrives on it (user,
  2026-12-27), so such a landing sets its N and its transfers are the goal's.
- **Airtime** counts the jump input and the air inputs after it through the
  landing input: 12 for a flat jump, 3 for a jump under a ceiling 2 blocks above
  the feet, 2 for a slab boost, and for a grind or corner jump cancel 2 onto a face
  at the take-off height under its jump tick (under the underside, past the corner)
  or the jump input plus the fall onto a lower one. A walk-off's counts its
  walk-off input and the air inputs after it through the landing input. (The comparison counts' A is different:
  air inputs only, with the jump input counted in J; a profile's `duration` counts
  all of its inputs, run ticks included.) Every move from the ground is built whole, so a child's landing is its end.
- **N_M** is the fastest landing on M among P's queued jump-now children (`ExpansionLanding`): a jump, ceiling hit,
  grind, corner jump cancel, slab boost or blip family move at P's next input. A held child (O10, O11) sets none, and
  a landing on L bounds nothing. A face no jump-now reaches has no N and is bounded by the run cap alone. "N is a
  heuristic for how many run ticks we tolerate": a transfer onto M is built only below N_M (a tie adds run ticks
  for no time), and one face's N never bounds another face.
- **Candidates** come from `faster_takeoff_entries` (`search/node`) without building anything: the gate's transfer
  table (`movement/transfer_table`, built once per launch face from vertical replays) gives every start's endings of
  every kind (land and the blip family) and the ground moves onto each face other than L, with their airtimes A, one
  entry per (face, start class, A). A land ending's generator is its start's; a blip family ending's is ceiling
  after a ceiling hit or grind and stepping after any other start; a ground move's stepping. The table
  keeps an airborne or slab boost entry only where the face table's formula reaches its face at the entry's own airtime,
  and a ceiling's or grind's underside at its hit (`within_reach`, [obstacle relevance](OBSTACLE_RELEVANCE.md)): still a lower bound, since it
  ignores where the decision's player can be, so an entry can name a landing no built move makes; the round only
  tries it. Run counts by start class (`takeoff_runs`):
  1. **Jumping** (a jump, ceiling hit, grind, corner jump cancel or slab boost): k = 1 to `max_takeoff_run_ticks()` =
     11 run ticks (a flat jump lasts 12 ticks), on top of the time bound; k = 0 is the
     expansion's own jump-now.
  2. **Walk-off** (a fall, a one-input crossing or step-up onto another face, or a step onto a face as high as the
     launch: up to 9 run ticks on the launch, one that leaves it, and the step): k = 0 to 10, its walk-off input
     (grounded, so it moves as a run tick, but its Y phase already falls) being the eleventh grounded input at most.
     Built only onto a face a jump-now proposal lands on, before its screens (user: "walk-offs onto faces no jump-now
     reaches should not be built simply due to reachability"). A step over a slightly lower face ends on a pretend
     face at the launch's height, which no jump lands on, so there the jump must land on the face under it. It must
     leave its launch rectangle: see walk-off ways below.
  3. **Walking step-up**: its step input is the first input of its airtime of 1 (the transfer table's normal step),
     so k = 0 or 1 for a rise above 0.42; more run-up than that is a slab boost. A lower rise has no slab boost, so
     k = 0 to 10 as for a walk-off, onto any face (user, 2026-12-26).

  The launch is P's terminal support at P's height, or the pretend face P ends on after a blip-up, corner blip,
  corner blip-up or step over, which holds no runs: from it only walk-offs and step-ups at k = 0, on the next input (user: "we
  need to jump or walk-off immediately"), the jump-now being the expansion's own.
- **The round.** Every pair (total = k + A, M, k) within the cap, in (total, M, k) order. For each M not yet kept,
  while the total is below N_M, the pair's transfers are built (P's children after k plain run ticks that land on M
  at that total, of a start class that allows k; generation makes only those) and checked; the first total whose
  transfers pass the frontier's screens keeps M, and every other pair of M at that total is built too, so transfers
  of different kinds tied at a face's fewest total are all kept, as siblings. A face with no transfer below its
  bound is logged `unreached`. No transfer onto L is built after run ticks (L's fewest-total transfer is its
  jump-now hop, O11). The landing face's own expansion then finds the moves after it.
- **Run-tick bases.** The plain runs a transfer is composed onto are checked only when a run tick switched rectangle
  ([execution reference](../ANCHOR_SEARCH_EXECUTION_REFERENCE.md)); each transfer is checked whole.
- **Walk-off ways.** A walk-off's player centre must be off its launch face at the
  walk-off tick (the Y sweep of that input starts from the previous state's X/Z).
  The launch face's ways off (a walled part of an edge is no way) that border the
  rectangle the player leaves from are tried by where the landing lies, the transfer table's landing groups: beyond one side,
  that side and the two side ways (nearest the reach first), the opposite only
  when none of those three reaches; diagonal, the two facing ways, the two
  opposite only when neither reaches; overlapping, all four. Generation drops a
  run-off that reaches no way and otherwise makes it once per reachable way of the
  first group that has one, with that way's rows
  ([obstacle relevance](OBSTACLE_RELEVANCE.md#run-off-walk-off-faces)).
- **Reserves**, per face, are held in the frontier's `alternatives` with the
  options they wait on (`watch`), restored when every watched option's branch died
  (its node check failed or everything below it died), and never once a watched
  branch reached a validated group-end arrival. A kept face reserves its
  next-fewest total within the cap, watching its kept transfers' own nodes (not the
  other top points of their solves, which are nodes beside them) and M's jump-now landings
  that take no longer than it (there are none below N_M). A slower one is no reason to
  wait (user, 2026-12-26): a slab boost and "one run tick, then step" both take 2 ticks onto
  a slab, so the step waits for the boost, but not for a 3-tick blip onto it.
  A face unreached below N_M reserves its first total at or past N_M in the same way. A restored reserve (`TakeoffSearch` `next`: the face, the total
  it resumes from, N_M and those landings) runs its face's part of the round from
  that total under the same rule; none past the cap.

Every resolution is logged in the frontier's `takeoffCandidates`: the landing face's key, the run count k, the total,
A, N (the face's N_M) and the round (the face's restores, 0 at the decision's own expansion).
Turnaround decisions generate run ticks and prefer them (`(T,-J,A)`), at most
`max_takeoff_run_ticks()` = 11 since the decision (`expand_type` in `search/node`).

## O10 — Backward moves at ordinary decisions are held in reserve

An ordinary
decision (not a turnaround) holds in reserve every move that ends farther from its target
or enters a stepping face from behind, trying it only once the decision's other moves and
reserves died;
turnarounds are where backward moves belong (O5, O7). The heading runs from
the decision's validated point toward the anchor guide its objective aims at
(`decision_target`: the next unreached one, past a turn the point is inside; on an edge
guide, the edge's point nearest the decision point; horizontal),
so it follows the player as the decision moves past the guides (`heading`,
`search/node`). The DFS gives the generator context that point, the moves its heading
allows and the guide set it aims at. No guide point left, or a point on it, gives no
filter.

The allowed moves come from the heading's direction class (`leg_class`,
`heuristics/backward`; its one knob is `kAxisLegDegrees`, 22.5°). In the search only the side
rule reads them, when the decision point faces no side (O12); the landing rules do not.
Within 22.5° of an axis the heading is that axis and allows moving forward and both ways
sideways, so only straight back is disallowed; otherwise it is its quadrant's diagonal
and allows only its two forward axis directions. This is a heuristic for when the
landing is not known; the run-off walk-off, which knows the region the player reaches
next, keeps its own leave classes (the transfer table's landing groups: `leave_class`,
`constraints/contacts`, over the edges a way crosses from the launch rectangle).

A move is backward for:

- **a start or end region a landing rule fires on** (below): a landing's rectangle, a ceiling
  hit's underside rectangle or a stepping case's position after, judged per rectangle in
  `reachable_rectangle` (`movement/cases`), which landings and ceiling hits call directly and a
  top's or underside's position after through `after_rectangle`: each reachable
  rectangle is its own move, with its own verdict (one the rules fire on is a backward
  move), but for [duplicates](OBSTACLE_RELEVANCE.md#overlapping-rectangles), of which the
  one the rules do not fire on stays. A corner case's position after is the region its
  rows bound one tick after the step (`after_rows`: past the corner, beside the Z edge along
  its run), the far Z side closed by the reachable envelope there (`corner_after`,
  `movement/cases`; not judged without a known envelope). A
  flight case's lower landing is not judged: the rules read where the move ends;
- **a backward side**: a stepping move entered across a side opposite a side the
  decision point faces, or, when it faces none, against the heading (O12's side rule).

Where a move's end region lies relative to the decision point, in a direction its heading
disallows, does not make it backward: only the landing rules judge position. The choice
carries the verdict of the first part that is backward (start, then end, then entry), and O12 never tags it as a side.
The expansion holds it without the creation screen, a relaxed solve (only the entry and
duplicate checks run): it has no landings, sets no face's N (O9) and makes nothing ready. The frontier keeps it as its
own alternative watching the
decision's node (`Frontier::hold_backward`) and restores it once the decision is exhausted,
after the decision's other reserves (restore order under O11). The take screens it before
anything else uses it; a failed screen is its death, so the decision's next reserve comes
back at the next take. The faster take-off bases and moves skip backward variants. Run
ticks are not generated moves and are not judged. A landing back on the launch face is never
judged; O11's fit decides whether it is held.

### Landing rules (`anchorSearch.backwardRules`)

Two rules judge the region a case holds the player in at a move's start and at its end
against the decision's target, the guide set its heading aims at (T): at the start a
ceiling hit's underside rectangle, a grind's position under its underside and a corner jump
cancel's past its corner; at the end a landing's regions and a stepping case's position
after (a top's rectangles, a corner's region as above); never a flight case's lower landing,
which is neither. A whole move shows the start's verdict when it is backward, else the
end's, and lists the start's measures, then the end's. They are settings, each `off`, `count` or `on`,
with its own margin in blocks, required when the rule is not `off`:
`{"closer": MODE, "closerMargin": M, "arrivesAway": MODE, "awayMargin": M}`. The default is
closer `on` at 0.01 and arrives away `off` ([decisions](../DECISIONS_AND_PLANS.md)).

Each region is clipped to the reachable envelope at its input (`reachable_part`,
`reachability/service`; out of reach: no measure). Its
part nearest T (`nearest_set`) is the landing set S. Distances are horizontal.

- **closer**: the landing's distance to T less the decision point d's. A landing that
  gets farther from the target by more than the margin goes. The margin is the larger of
  `closerMargin` and 30% of the decision's last move (`lastMove`; user, 2026-12-26). A solve lands as
  far forward as it can, but the path can usually land a little shorter, so a small step back
  from the solved point is no backward move. Example: the next jump must start under a roof
  that ends 0.29 behind the solved landing; the last hop went 1.07, so 0.32 is allowed and the
  jump is an ordinary move. The share is what a natural fit leaves (1 − `kNaturalFitFactor`).
  The last move is measured on the decision's own solved path, from its position at the previous
  decision's tick to its end (`last_move`, `search/dfs`): the point the previous decision was
  solved at is not on that path. At the search's start there is none, and the margin is
  `closerMargin`.
- **arrives away**: how far the landing lies past the target, the least over the corners
  p of S of (p − q)·unit(q − d), with q T's point nearest p. Past means beyond the line
  through q normal to d→q, so a landing level with the target but to its side is not
  past. A landing past by more than the margin goes.

A rule fires only where it fires at every point of S. The rules run in `reachable_rectangle`
(with its `rules`) and `corner_after` (`judge_region`, `heuristics/backward`), and skip a region
over the launch face (O11) or the target's face (`judged_face`, `movement/cases`): a landing's
face, a blip's or step's higher top, a blip-up's higher face, a corner blip's or corner
blip-up's lower face (the face its pretend face lies over). That move reaches the anchor even
where its reachable part lies past a guide edge that faces the approach (a goal whose objective
points back, or a turn). Undersides are never either, and a corner jump cancel's region past
its corner lies over no face, so starts are always judged. They need a heading,
so turnarounds skip them as above. A rule that is `on` makes the regions it fires on part
of the move's backward variant, held as above, with reason `closer` or `arrives_away` (the
measure as `need`). `count` holds nothing and records each region's measures on the move's
`candidate` search record (`backwardRules`), and a backward verdict carries them
(`measures`), so a `count` run searches as with the rules off.

## O11 — Jumps back onto the launch face must fit it

At an ordinary decision P, a jump that lands back on
the face P stands on is generated only when it naturally fits on that face. Otherwise
it is held as a reserve in case P's run-tick moves fail. Faces are the merged top
faces landings see (the face table's tops, `contact_faces(1, 1)`): coplanar touching tops merge
into one face across blocks, every solid through the plane clips it, and it is widened
by the player's half-width. Individual blocks do not matter
here, only faces (anchors are faces too, O6). On a long face (Real11's B1) a hop back onto
it is natural; on B4 the natural jump overshoots, and landing back needs braking, so
the B4 hop waits while the 3-run-tick jump onto B5 lives.

P's launch face is the face L it stands on, or the face under it when P ends on a pretend face
([O9](#o9--faster-take-offs)). A child of P lands back on it when it jumps on
its first input and ends on L or on a pretend face over L (`hop_face` in `search/node`; user, 2026-12-26: blips
beside a higher block otherwise go on without end, each at a new height): every choice from the ground
is one whole move to its landing, a ceiling hit, grind, slab boost or corner jump cancel
included. Faster take-off candidates (O9) keep their own reserves and are not tested. The test is
the natural-fit test (`natural_fit`, `heuristics/held_ticks`) with the launch face alone held, on the hop's
destination as `measure_moves` measures a jump (`measure_jump` in `search/node`, one measurement for both): its
final landing contact's region rows, or the stepping case position it ends at, within every row at that state. One
that blips past a corner onto a pretend face is measured at its landing on L a tick earlier (`hop_landing`): the area
past the corner lies over no face.
The rows alone bound it, not the player's reach (user, 2026-12-25: whether a landing is reachable is no question of
fit; the relaxed solve has answered it):

- **Q and G:** Q is the region's point nearest the next anchor's guide set (the set the decision's
  objective aims at before its turn rule); G is the set's point nearest Q. With no anchor left there
  is no test.
- **Room R:** from P's validated position to Q. In Real11, B12's face is only 0.4 deep
  (z −1091.7 to −1091.3) because the higher B11 and B13A wall it in.
- **Travel D:** full acceleration aimed at G from P's validated velocity, through the movement magnitudes and
  frictions (`travel_radii`) of the inputs from P to the state the region's rows bind. A landing is supported before
  its input's horizontal motion, so a flat 12-input hop's landing rows bind state 11, and travel stops there; the
  hop's elapsed total stays all of its inputs. A measured position with no region or no input from P is an error:
  missing data never passes (user).
- **Fits** when R > 0.7·D (`kNaturalFitFactor`).
- **A ceiling hit's hop** (user: "natural fit for whole ceiling moves should be two parts"; its hit can come several
  ticks after P, unlike a grind's or a corner jump cancel's, which keep one part) is also measured to its ceiling:
  the same test on the ceiling's rectangle at its hit, held the same way, over the inputs from P to the hit. Its
  destination's room R then runs from P's position through that rectangle to Q, the shortest such path (user: it
  underestimates the fit, since a turn costs speed, and needing a turn to pass under a ceiling is generally
  suboptimal anyway). It fits only when both parts do (user: "both must fit"). A hit that binds at P itself has no
  travel before it, so its ceiling part is neutral and fits.

A hop that does not fit is held, not dropped: the move onto the anchor is not given up
until it was tried. A held jump is not queued and sets no face's N (O9). It is reserved
(the frontier's `alternatives`, watching P's node, or `frameStart` at the frame's initial
program) and restored once P is exhausted: nothing below P pending, the search's
unreleased reserves included, never after a validated
group-end arrival below P. Entries that may come back are ordered by the depth of the
decision they reserve for, deepest first (a decision's reserves before its ancestors'
when both died), then O10's backward variants after the others, then the queue's priority
order, so a faster take-off reserve (a copy of P) goes before a hop, and a two-tick grind
back onto the face before a full hop. They come back one at a time: the first restored
keeps its decision live, so the next waits until it dies. A program is restored through at most
`kMostHeldHops` = 3 held jumps onto one face, pretend faces over it included; the next is refused (`held_hop_limit`;
user, 2026-12-25). [O14](#o14--a-landing-a-faster-one-beats-is-dropped) ends most chains before that; at an ordinary
decision past a turnaround, where it compares nothing, only the limit does. Each held jump is logged in
`takeoffCandidates` (key `["same_face", <face name>]`) with outcome `held`, the room
and travel of the part that does not fit (a ceiling hit's ceiling part first). Restoring it
earlier, once the run ticks spent below P reach its airtime, is deferred
([S9](../DEFERRED_WORK.md)).

## O12 — Other sides of a stepping move wait for the forward side

Every stepping case is generated once per side it enters by: per rectangle of the face, each way off it that shares
an exposed edge with that rectangle, entered across that edge ([stepping cases](STEPPING_CASES.md)); a corner case
once per corner, entered across its X side. The sides the decision point faces move forward over the face; an adjacent
side needs going slightly out of the way, which pays when the forward side is limited; the
side opposite a faced one needs moving past the face and back. So the forward sides are queued
as usual, the adjacent ones are held until the forward is limited, and the opposite ones are
backward (O10).

- **Side rule** (`side_role`, `heuristics/sides`): a side is **forward** when the decision
  point already satisfies its entry row, a straight line from it reaching the side
  (`forward_side`), or is at most 0.001 inside it (`kFacedTolerance`: a solved point within
  float noise of the edge). The faced directions come from every horizontal edge of the face,
  exposed or not, so a forward side the case cannot use still counts. One faced side
  makes the opposite side backward and both adjacent sides held; two faced sides (the
  decision point past a corner) make the other two backward. A corner on a held side is
  held like the side. A turnaround calls no side backward: those are held.
- **Deferred hit** (user, 2026-12-11): when the decision's witness hit a side face and
  deferred the clip (`deferredSide`, [decision point](#decision-point-and-velocity)), the
  edges of the face holding that side face replace the sides the decision point faces: those
  edges are forward, wherever the unclipped point stands, and the rule above runs with that
  one faced direction (adjacent held, opposite backward). It applies to every case, a
  grind's underside included; moves onto other faces keep the decision point.
- **No faced side** (the decision point within the face's span: a grind under its ceiling,
  or a flight case launched from a face over the higher face): the heading's direction
  class (O10) decides; an entry the class disallows is backward (`entry_against_guide`),
  the others are held. Along an axis that tries the back edge and both side edges, on a
  diagonal the two back edges behind the decision point; never the edges in front.
- **Move and sides** (`side_variants`, `movement/generation`): one move is a case onto one
  merged face with one set of shared rows (a top's or underside's region, a flight case's
  lower landing; a corner case's corners share only those); its
  sides differ only in their judged crossings' entry rows (`case:outside`, `blip:wall_avoid`,
  `blip_up:outside`, `grind:outside`, a corner's X edge row). Each judged crossing gets the
  rule above against its own face's edges and deferred hit; the move's role combines them
  (`move_role`, `heuristics/sides`): the first backward crossing makes the move a backward
  variant (reason `side_behind`, or `entry_against_guide` with no faced side, its side that
  crossing's), else it is forward only when every crossing is, else held. A
  move with a generated forward side and at least one other side tags each remaining
  choice `sideVariant` (`forward` and its `crossings`: each one's row, case, face and side). A
  move without a generated forward side, or with one side, is not tagged, so its held sides
  are queued at once.
- **Hold** (`queue_child`, `search/frontier`): at the end of the expansion
  (`hold_sides`) a move's other sides are reserved behind its queued forward nodes
  (`sideReserves`, one per parent program and move). They are queued at once
  when no forward was queued (screened, or already queued elsewhere) or when a forward is
  complete (it lands on the goal and has no node solve).
- **Forward outcome** (`side_outcome`, `search/dfs`): once the forward node is fully
  solved, its kept solution's distance from each of its crossings' rows at that row's tick
  is read; any within 1e-3 (`kSideSlack`, `search/repair`) makes it `tight`, else it is
  `slack`. A node that is not solved (solve interval) counts as tight. An oracle-rejected
  or exhausted node (an unknown solve counts as infeasible), or one dropped when taken from
  the queue, has failed.
- **Promote or reserve**: once every forward of the move has an outcome, its sides join the
  forwards' open [sibling group](../ANCHOR_SEARCH_EXECUTION_REFERENCE.md#sibling-groups) when none
  is slack, so they are solved before any of them is expanded. Otherwise each is held (`alternatives`, watching the slack
  forwards and their node's siblings):
  restored once those branches died, never below a validated group-end arrival. An
  unresolved node is rejected, so it never keeps a branch alive.
- **Faster take-offs**: a held side counts as live work (`Reserves`, `search/reserves`), so a faster
  take-off reserve, held jump or backward variant watching it, or its decision, waits until
  the side variants are exhausted, or dropped by an arrival below a slack forward (as O13's held siblings). A held side otherwise counts as a queued child of its
  decision: its landing sets its face's N (O9).

Why a slack forward may wait: the forward and another side are the same program but for
one row, so for the convex disk relaxation of one avoidance family, a forward whose row is
inactive has the optimum of the program with neither row, which bounds the other side's
node objective. The node keeps the best of several families and the bound covers the
node, not its subtree; restoring when the forward's branch dies covers the subtree.

Each held side is logged in `sideVariants` (its decision, its `crossings` with their row,
case, face and side, its forwards with their crossings' sides, their outcomes and its
alternative entry); the solve report lists them under the decision's expansion.

## O13 — Only competitive siblings are expanded

The solutions of a [sibling group](../ANCHOR_SEARCH_EXECUTION_REFERENCE.md#sibling-groups) have the same inputs and the
same landing, so they are compared by where on it they end. They can have launched from different faces and heights
(user, 2026-12-27: "the pretend one just has the extra constraints. so this would be another type of variant"); each
keeps its own path, constraints and wall checks. Inside a turnaround the rule is the same. Once every member is checked
(`Frontier::rank_group`):

- **Score** (`guide_distance`, `search/node`): the straight horizontal distance from one free tick past the solution's
  end (`decision_point` plus `decision_velocity`, the point its solve scored) to the nearest point of its guide's set.
  The free tick keeps a speed difference that a held last position hides (a walking step's, the blip family's). Its
  guide is its next anchor's set or, solved inside that anchor's turn (O5), the set of the anchor after it, judged at the
  solved position. The solves' own values are not compared: each solves toward its own aim.
- **Different guides**: distances to different anchors do not compare, so a solution is ranked, held and dropped only with
  those that have its guide, as if each guide's solutions were a group of their own (user, 2026-12-27). Being
  inside the turn is no advantage by itself: of two landings on Real11's b19, the one already inside b20's turn, aiming at
  b22, lay further back and reached b20 a tick later than the one still aiming at b20.
- **Cut**: every solution within `kCompetitiveGap` (0.3 blocks, the repair's gap) of the best is expanded, best first,
  with no limit on their number. A group with one solution is not ranked, and a program with no solve of its own (a
  turnaround's run tick) is always expanded.
- **Duplicates**: of competitive solutions that end alike (`ends_alike`: X, Z and both speeds within 1e-3, as two
  overlapping rectangles solved to one point do), the first in rank is expanded and the others are held like a miss, not
  dropped: their rows can allow a later path the first one's do not.
- **Hold**: the others wait in `alternatives`, watching every expanded one (`behind`), unless a competitive one was beaten
  by a faster landing: then they go with it ([O14](#o14--a-landing-a-faster-one-beats-is-dropped)). They come back together once
  those branches died, are not solved again, and are ranked again among themselves. An expanded sibling's own fallbacks
  come back before them, also when the held one took more moves (its run-up stepped onto the next face where the other's
  ran on): its reserve counts as deep as the shallowest of the group's expanded ones and itself. They come back before
  their decision's unfit hops and backward moves: a held sibling counts as live work at its node. A slower take-off
  waits for its kept transfers' own nodes, so for a held sibling with a program of its own, but not for a held one that
  is another top point of a kept transfer's solve.
- **Drop**: a validated group-end arrival below an expanded one drops them. They can no longer return, so they stop
  counting as live work: siblings can have different decisions, and the held one's own decision must not wait for it.
- **Arrivals at an anchor** have no decision check, so the frame applies the same rule to them when it chooses
  (`DfsSearch::rank_arrivals`): of its untried sibling arrivals it tries the competitive ones that end differently, and
  the others wait (`behind`, their record ids). They come back only once every one of those failed, and never after a
  finish below one of them or once a faster landing beat one (O14). They are ranked by the frame's own order (`witness_rank`): all have reached one anchor, so
  the stage's objective compares them. The final frame holds none: a finish that cannot beat the incumbent is not solved
  again there.

## O14 — A landing a faster one beats is dropped

A slower landing is only worth searching when it lands somewhere, or at a speed, that no faster path can. So before a
solved landing is expanded, it is compared with every landing expanded so far that is on the same face and took fewer
ticks. If one of those paths can end on the same spot at least as fast, the slower one is dropped
(`solved_landing` and `beaten_by` in `search/node`, `Frontier::rank_group`; user, 2026-12-26). Under a ceiling this ends
the chains of hops that only repeat what an earlier hop could do: from a 3-block start, hops 1 to 3 each gain something,
and hop 4 lands where hop 3 can already land at full speed.

- **Compared**: solved landings that stand on a face with an anchor still to reach. A pretend face
  ([O9](#o9--faster-take-offs)) is a face of its own, by name and height (user: "Pretend faces are distinct. They are only
  compared against other arrivals on the same pretend face"). Not a program with no solve of its own, nor a held take-off
  search.
- **Not past a turnaround**: a landing whose own solve aimed past a turn neither beats nor is beaten (`aimsPastTurn`, from
  `AnchorScene::program_aim`): there, being further along the aim is not better. This is what the solve was asked for.
  `decisionTurnaround` classifies the solved point afterwards and can disagree.
- **With**: every such landing of the whole search (`DfsState::landings`), whatever its frame or decision, that has
  strictly fewer ticks, the same face and as many anchors reached. Every program holds its whole path from tick 0, so
  frames do not matter. It still beats when nothing below it worked: the slower one could do no more. The arrival a frame
  starts from is one of them.
- **The comparison** (`lands_as_fast`) solves the faster path again, relaxed, in one piece of each of its own places,
  with its end held within 0.001 blocks of the slower one's X and Z. Along the direction from there to the next anchor's
  guide it must reach the slower one's speed, and beside that speed, sideways, the slower one's sideways speed. Only the
  spot the slower landing was solved at is asked about: a landing that wants to be near the back edge instead is not
  recognised ([S14](../DEFERRED_WORK.md)). With as many ticks that went wrong on Real11, so ties are not compared.
- **What goes with it**: everything in reserve that waits on the dropped landing, even if it also waits on others (user:
  "If a node is dropped, then its entire branch is pruned, and any reserve waiting on it (even partially) is also
  dropped"), and what waits on those in turn (`Reserves::drop`): the siblings its group would have held (O13), sides held
  behind it (O12), the next total of its face (O9). Hops back, backward moves and the decision's other faces wait on the
  decision before, which was not dropped.

A dropped landing never comes back (`droppedNodes`).

- **Arrivals on a stretch's last anchor** have no decision check, so the frame compares them itself
  (`DfsSearch::drop_beaten`), each when it is about to try it: past the hard latch and the finish bound, before its
  frame-end re-solve. A frame tries its arrivals by fewest ticks, so by then every faster one was tried, and it counts
  only once its own frame started: one the latch or its re-solve refused beats nothing. On a half-block anchor the
  walk-up arrives before the jump and the latch then refuses it; had it dropped the jump, both would be gone. An
  arrival above the anchor's top is compared as the next frame starts from it, on its pretend face. The siblings held behind a
  dropped arrival go with it, even when another one they wait behind stays (`droppedBy`). A dropped arrival still
  counts as a success for the landings before it: it shows the anchor can be reached.
- **The final frame** drops nothing: no anchor is left after its finishes.

## Heuristics index

Every heading-based heuristic, what it does to a move and where it lives. The pure judges are in `heuristics/`;
the search keeps what needs the guide plan or the frontier.

| Heuristic | Does | Judge | Call sites |
| --- | --- | --- | --- |
| O5 turnaround or ordinary | an ordinary decision gets a heading, a turnaround none, so of the rows below only O12 (which then holds sides and calls none backward) and O13 apply | `classify` (`search/anchors/policy`) | `search/dfs`, `search/dfs_search` |
| Heading | the target O10's landing rules read and the direction whose class O12 reads | `heading` (`search/node`), `decision_target` (`search/anchors/policy`) | `expansion_context` (`search/node`) puts it in the generator context's `Forward` |
| Direction class | the moves the heading allows | `leg_class` (`heuristics/backward`) | `expansion_context`; the research-only held strats (`frame/held_strats`) |
| O9 faster take-offs | reserves each face's next total | `faster_takeoffs` (`search/node`) | held by `Frontier::hold_takeoffs` |
| O10 landing rules: closer, arrives away | moves the region into the move's backward variant, held by `Frontier::hold_backward`, when `on`; measures it when not `off` | `backward_measures` on `reachable_part` (`reachability/service`), `judge_region` (`heuristics/backward`) | `reachable_rectangle` (`movement/cases`) for landings and ceiling hits (`movement/generation`), and through `after_rectangle` for stepping cases' tops and undersides; `corner_after` for corner cases |
| O11 launch-face fit | holds a jump back onto the launch face that does not naturally fit | `natural_fit` (`heuristics/held_ticks`) with the next anchor's guide set (`anchor_guide_set`, `search/node`) | `expand_type` (`search/node`); held by `Frontier::hold_same_face` |
| O12 side rule | holds a stepping move's sides adjacent to a faced one behind its forward sides, and makes a side opposite a faced one (or, with none faced, one entered against the heading's class) a backward variant held by `Frontier::hold_backward` | `side_role`, `forward_side` (`heuristics/sides`) | `side_variants` (`movement/generation`): every stepping case; held by `Frontier::hold_sides` |
| O13 sibling cut | holds the solved siblings more than 0.3 blocks behind the best one with their guide, or ending like an expanded one | `guide_distance` (`search/node`), `competitive` (`search/ordered_route`) | `Frontier::rank_group`; also at a turnaround. An anchor's arrivals: `DfsSearch::rank_arrivals`, ranked by `witness_rank` |
| O14 beaten landing | drops a solved landing whose spot a faster one on the same face can reach at least as fast, with what waits on it; not past a turnaround | `solved_landing`, `beaten_by` (`search/node`) | `Frontier::rank_group`, over `DfsState::landings`. An anchor's arrivals: `DfsSearch::drop_beaten` |

## Future work

Solve cadence 2 or 4 (S5), turnaround tuning (S6) and revisit generation (M1, with the
[deferred revisit plan](../../research/design-plans/REVISIT_DISCOVERY_DEFERRED_PLAN.md)) are in the
[deferred-work register](../DEFERRED_WORK.md).
