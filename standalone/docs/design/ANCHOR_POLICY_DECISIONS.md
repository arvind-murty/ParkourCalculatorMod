# Anchor search decisions: DFS, binary turns and observability

The policies of the anchor DFS, O1 to O12. The [execution reference](../ANCHOR_SEARCH_EXECUTION_REFERENCE.md) is the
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
- An encounter group is one frame; its alternatives are compared only at its end (O8).
- An ordinary decision generates jump-now children plus only faster take-offs (O9), no backward moves (O10),
  launch-face jumps only when they fit (O11), and holds a step's or slab boost's other sides behind its forward side
  (O12).
- Every node and leg solve optimizes its objective ([search objective](SEARCH_OBJECTIVE.md#contract)).

## O1 — Hard-jump status is a solve-wide latch

A hard jump has one transfer jump between S and E. It can have any allowed number of setup jumps that land back on S before that transfer. This applies to every starting anchor, including the implicit opening support.

A validated one-transfer S→E witness latches the ordered pair globally for the solve, across changed incoming histories/backtracking. Preparatory S→S hops remain legal after the latch. Ordinary runs and setup jumps remain subject to the original domain/caps, and all requested grounded impulses still count in J for ordering. No initial-span exception is needed.

The transfer starts after the last completed source contact before the target arrival. Earlier impulses are preparation; the final transfer has exactly one requested grounded impulse. An unfinished prefix can be preparing or in flight without already committing to target versus source landing. A source contact in the target-arrival input belongs to that same physical transfer case rather than resetting preparation. Aliased patches use physical owners.

Examples after a latch:

```text
S → S → S → E    allowed: setup hops on S, one transfer to E
S → air → S → E allowed when the final S→E transfer jumps
S → C → E        outside the hard transfer domain: intermediate support C
S → S → E        excluded if the final transfer is only a run-off, without a jump
```

Initial-0 Real11 jumps at0 back onto B1@12 and at12 to B2@21. The first is preparation; the second is the hard transfer. A latch learned from jump8→B2@17 must preserve that initial-0 program. Preparatory hops on later anchors receive exactly the same treatment.

Global latches survive certifier abandonment. Hard-arrival comparison is frame-local.
A slower
compatible arrival stays first-class if it has **more J OR fewer R ordinarily /
fewer A in turnaround**. Otherwise it can be recoverably deferred against one
validated earlier peer. Earlier preparation histories/actual programs are not
merged. Recovery preserves parent/rows and uses a scoped bypass. Optional inter-block revisits remain deferred; same-source setup does not consume the required-anchor cursor.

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

There is no separate effective-launch ranking metric. Preserve the named case's existing compiled horizontal/vertical behavior and independent validation. An ordinary jump with false support assumptions remains invalid; the named cancellation is an explicitly modeled outcome rather than evidence of such a mismatch. [Existing counter](../../native/cpp/include/pkc/search/identity.hpp), [named vertical validation](../../native/cpp/include/pkc/vertical.hpp), [case regressions](../../native/cpp/tests/movement/cases_test.cpp).

Same-block hops do not reset the span start. Only a required-anchor advancement does. Whole inputs retain their existing phase/counting convention, including landing then horizontal run-off during that input.

## O3 — Finite extended B7, backward guides and onward objectives

### New Real11 task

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

A decision check, the relaxation screen of a child when it is created, and an anchor arrival optimize the program's
own objective (`AnchorScene::program_objective`). It aims from the program's end set toward the next required
anchor's guide set. The end set (`AnchorScene::end_set`) is the guide set of the contact the program ends on, placed
toward that target by the rule the anchor guides use (`contact_set`): the part of the contact's region nearest the
target, over the region's rectangles, each first clipped to the program's reach at the contact's tick. That contact is
the ceiling contact when the program ends airborne after one, else its last landing contact. A stepping case is placed
by the same rule on the face it puts the player on, over the reachable rectangles its own rows bound (`case_set`): a
case visiting its higher top uses that top at the state after its input, a corner blip or corner blip-up its lower
face at its landing input (an anchor is a face, never the corner's open region), and a program ending airborne after a
grind uses the underside at the state after its input, like a ceiling contact. A corner jump cancel stands on no face,
so its launch face's set stays; before any landing the end set is the start's guide. An end edge's tie is broken at the decision point the program carries (below): the end set's
point nearest it is the end point. When the end point is inside the target anchor's turnaround boundary, the end set is
placed again toward the anchor after it, and the objective aims there. The aim runs from the end point to the target
set's point nearest it: a nearest pair of the two sets, so across lined-up edges it is their normal wherever the end
point lies along them. When the end point is on the target the objective aims onward from it (`onward_objective`);
with no guide past the target that is the scene objective. Landing on a group's last anchor across its whole cover
therefore aims like that group's end. Every objective but a program's on the goal (every anchor reached, standing on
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

A decision level here means a completed jump/landing or selected physical contact/case choice. It does **not** mean a simulation input or a raw one-input run-tick construction node. Consecutive ordinary ground-run inputs are preparation of a run-length choice and are included in the next completed movement decision's model. Do not add an IPOPT call merely because the generator extended an ordinary run from R2 to R3. If a whole run-duration action is exposed as a meaningful decision in a different generator, count that action once, not once per input.

For example, run3→jump→land on the same block is one completed movement decision including its run preparation. A second setup jump is another level. Required anchor arrival is always solved even if it occurs before the next scheduled level. Existing [`append_choice`](../../native/cpp/include/pkc/program.hpp), [`normal_choices`](../../native/cpp/include/pkc/movement/normal.hpp) and named-choice boundaries provide the underlying actual choices; distinguish raw construction steps from this solve cadence explicitly.

Each feasible node retains the rows its repair chose (its route's own constraints: the exact avoidance/contact rows) ([side families](AVOIDANCE_PASSAGES.md#side-families-in-search-branches)), plus a yaw seed; no fixed X/Z/velocity seam is created. `evaluate_node` calls `commit_arrival`, whose `retain_prefix` preserves those rows before the next movement extension. Every other row (support regions, contact regions) is compiled again from the program itself, so it is never kept twice. Later node/anchor solves still optimize all earlier facings jointly from the original state, within the retained constraints. This does not introduce optional-support **comparison goals**: actual time comparisons/promotion remain at required anchors/final task. An internal feasible node is not a new required anchor. The [avoidance follow-up plan](AVOIDANCE_PASSAGES.md) separately records the need to specify recoverable passage-alternative retention; continuous reoptimization alone does not reopen a selected discrete side.

Solving every 2 or 4 decision levels is not implemented; measuring it is deferred (S5 in the
[deferred-work register](../DEFERRED_WORK.md)). Required anchors and the final task are always solved.

### Full-finish pruning and lazy checks

One validated full incumbent bounds new/selected candidates. Compute optimistic
finish `T+max(H,V)` from phase-correct landing-state covers and applicable latched
ceiling-aware flight minima, subtracting already-paid ordinary flight inputs.
Exclude only if strictly later than the incumbent. Equality remains eligible,
including unfinished work; a separately justified positive remaining bound can
then exclude it. Guide distances are estimates, not these pruning enclosures.
This bound overrides local count protection. Incumbent updates do not rescan
queued bounds. A different earlier history is a different candidate.

## O5 — Preliminary binary turnaround heuristic and observability

Each decision is either turnaround or ordinary. Classify its current decision point against the preprocessed approach-facing edge plus margin, then select the corresponding existing heuristic. Do not split a decision into input contributions, aggregate different mode costs or introduce a third membership class. It is a preliminary heuristic, observable and tunable (S6).

### One approach edge, including an imaginary diagonal edge

Detect guide turns >110° as already agreed. For E between S/N, construct one horizontal normal pointing away from their approach side:

```text
u_S = normalize_xz(q_E - q_S)
u_N = normalize_xz(q_E - q_N)
n = normalize(u_S + u_N)  # approach bisector; away from S/N
c = min(dot(n, v) for v in player_space_footprint(E))  # the corners of E's face cover bounding box
m = 0.3  # initial spatial margin; configurable and logged
is_turnaround = dot(n, decision_point_xz) >= c - m
```

The line n·p=c is E's approach-facing support edge. If the approach is diagonal, it is the imaginary diagonal edge supporting the footprint on that side. Move it toward S/N by m. At an axis-aligned reversal with E's block starting at X=10 (its face at X=9.7), the boundary is X=9.4. For a diagonal normal `(1,1)/sqrt(2)` and a face footprint `[9.7,12.3]×[9.7,12.3]`, the boundary is X+Z=19.4−0.3sqrt(2). The footprint is player space; the margin is a separate heuristic (`turnaround.spatialMargin`, also O10's backward tolerance), not the player's half-width and not a new collision clearance.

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

In turnaround mode, use T/−J/A and protect more J OR fewer A. Outside, use T/−J/R and protect more J OR fewer R. Local hard-arrival deferral applies in either mode only without the corresponding independent protections; raw extra R/A alone is not protection. Global hard topology stays single-jump wherever already latched. Do not split one run of ticks into differently ranked pieces.

The margin is 0.3 blocks. Any change must remain a documented binary rule.

### Decision point and velocity

A program's `decisionPoint` and `decisionVelocity` are the position and stored velocity of a validated witness at its
`decisionPointTick`, with `decisionPointSource` saying which witness:

| Source | Set by | Witness and tick |
| --- | --- | --- |
| `original_initial` | the first frame's roots (`DfsSearch::generate`, `search/dfs_search.cpp`; later frames' roots keep their arrival's point) | the task's initial state, tick 0 |
| `validated_node` | a decision check that keeps its best point (`search/dfs.cpp`) | that node solve's witness, its last tick |
| `validated_anchor` | a scored arrival (`DfsSearch::score`), a leg's queued alternative (`variant_record`) or a frame-end answer (`frame_end`), all in `search/dfs_search.cpp` | that solve's witness, at the arrival tick |

The witness's scene check can defer a side-face clip to the next movement
([deferred clips](AVOIDANCE_PASSAGES.md#deferred-clips)); the replay stopped there but the decision point is the
unclipped end state, which can stand past the side. `commit_arrival` (`search/dfs.cpp`), which every validated source above calls,
records that side face as `deferredSide` (none for a deferred top or underside clip), and O12 reads it.

Children inherit their decision's annotations (`search/node.cpp`). The turnaround classifier (O5), the backward-move
filter (O10) and the launch-face fit (O11) read them. The velocity is the kept witness's, from a
solve that scores speed only through its free tick past the end, not an optimized speed
([search objective](SEARCH_OBJECTIVE.md#contract)).

The decision objective (`AnchorScene::program_objective`) reads `decisionPoint` only to break an end edge's tie: before
a node's own solve that is its parent's point, so the creation screen and the node solve build the same objective.

### Required observability for this preliminary rule

Persist/log a compact record whenever a decision's mode is selected:

| Field | Purpose |
| --- | --- |
| Decision/node/parent IDs, anchor span, decision depth and absolute input/state | Identify the exact choice and its owner. |
| Decision X/Z and position source | Reproduce which point was classified; distinguish original state, validated witness and any later batching reference. |
| Boundary/guide IDs, source S/E/N, edge normal/c, margin/value units and policy version | Reconstruct the axis/imaginary-diagonal edge without copying geometry into every row. |
| Signed edge distance n·p−c and signed margin-boundary distance n·p−(c−m) | Explain how close the decision is to changing its binary label. |
| isTurnaround, selected heuristic and actual priority tuple with T/J/R/A | Verify the label selects precisely one agreed rule. |
| Hard-latch state, effective run deferral, actual deferred/restored alternatives and reason | Verify turnaround preparation is not suppressed accidentally. |
| Feasibility/selection outcome and solver/worker timing references | Relate heuristic choices to search behavior and cost. |

Later full-history solves can move the earlier decision location. Record its replayed position/distance and whether the same boundary rule would flip the label. This is a diagnostic boolean, not a third mode or an extra hard constraint. Keep keys stable for already-owned work; a deliberately reclassified decision is a versioned service event with an explicit reason, not silent in-place mutation.

Add aggregate per-span/per-turn counts for the two labels, mode selections, run deferrals/restorations and later label flips. Include a distance histogram and solver calls/time/accepted continuations by mode. Near-boundary distances are diagnostic measurements only; do not create an uncertain category or blend scores.

Store boundary geometry once and reference its ID in compact events. Resume needs a stable logging cursor so the same event is not emitted twice; diagnostics must not change ordering, constraints or consume numerical-solve budget. Avoid copying full trajectories/NLP requests into every mode event. Test that logging on/off leaves selected keys and physical rows identical.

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

Use stable physical support provenance: a visit names the merged top face its landing contact stands on, or a named case's higher top when its position after is on or over it (normal step, slab boost, blip, blip-up, airborne or above the top included), read from the event's `face` (a flight case's landing too, [`heuristics/stepping`](STEPPING_CASES.md#where-a-case-puts-the-player); `AnchorScene::visits`, `search/anchors/policy`): its name in the scene's face table ([scene surfaces](SCENE_SURFACES.md#faces)): its blocks' ids joined, so a block whose top touches no coplanar neighbour is named by its id, and run ticks across a flush seam stay on one face. Anchors, the start and the goal are declared as blocks and searched as their blocks' top faces (`SceneGeometry::block_top`; `settings` resolves the anchors): such a face may be merged with neighbours and is assumed never split, and different anchors are assumed to be on different faces. Ignore transient air; compress consecutive same-face occurrences only for eligibility. Keep every jump event, input count, physical patch/case and actual program in the solver model.
Track departed faces: the current face remains eligible for repeated local jumps; after another face is visited, the departed face is ineligible for every interaction at the feet (landings, lower landings and the blocks a stepping case steps onto, over or around), while ceiling hits, grinds and wall contacts with it stay allowed. Apply this before expensive contact generation (the `feetAllowed` context predicate) and audit emitted programs as well. Initialize from the original support and reconstruct the same state on resume; supplied roots violating this selected domain must be identified explicitly. Do not use a visited set that rejects the second landing on the **current** face. A feet touch that is itself a visit at that tick is that arrival, not a return: a blip that lands on a lower face and steps onto another in one input visits both.

A required-anchor cursor advances only on its next actual required contact, never from a same-block setup hop. Optional supports are not globally disabled. Required order remains enforced; do not enter a later required anchor prematurely if that would require a currently unsupported return to fulfill the required sequence.

Global hard latches intentionally restrict the transfer to one jump. Same-block setup preparation remains available on the departure anchor in both latched and unlatched spans, including recovery. Do not accidentally remove all same-block hops from the generator while enforcing no inter-block returns. At an ordinary decision, a setup jump that does not naturally fit its merged launch face is held as a reserve, not dropped ([O11](#o11--jumps-back-onto-the-launch-face-must-fit-it)).

Current tests must assert both sides: several legal same-block jumps are generated/validated, while A→C→A is excluded as deferred feature scope. Logical DFS backtracking is allowed and is not a physical revisit. No revisit-pair source/family cursor is implemented now; positive-duration horizon and ordinary source limits still bound local chains.

## O7 — Turnaround heuristic means momentum ordering

One turnaround decision uses `(T,-J,A,id)`. At equal T/J, fewer A
favors R. For a *slower* candidate the confirmed protection is **more J OR fewer A**,
not raw more R. Extra run time with unchanged J/A can therefore defer against an
earlier compatible hard peer. Ordinary mode analogously protects more J OR fewer R.
Equal T remains live.

Global hard topology and regional mode are independent: a latched span still has
one actual transfer after allowed source setup hops. Restore an unprotected slower
candidate only on explicit failed-continuation recovery, with scoped bypass and
all bounds/domain limits still enforced.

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
B5, B7, B20, B22), reached through the hit-only blocks B6 and B8 that B22 touches.

A frame searches one group (cursor `anchorIndex` … `groupEnd`). Anchors inside it
stay required and ordered (`audit`); a group-end arrival must have visited them
all, and feet stay forbidden on anchors after the group's end block. Alternatives
are compared only at the group's end. Inside a group the hard latch is per pair:
a validated group-end arrival latches every pair whose transfer is one jump
(`AnchorScene::transfer_structure` with `until_arrival` ignores the later pairs' history),
and every latched pair the program has entered is enforced. Slower-arrival
deferral at a group end applies only when every pair of the group is latched, so
a one-pair group behaves like a single pair.

## O9 — Faster take-offs

The **take-off search** decides how long the player stays on a face before the jump that leaves it. Its faster
take-offs are the run-tick moves that reach somewhere sooner than jumping now. A run tick (a grounded tick without a
jump) leaves the player on the same block, so outside turnarounds it is generated only as the
minimum that lets the jump after it be **advantageous**: the jump lands on the
next required anchor (anchors are visited in order; the task block after the
last), or it hits a ceiling, or it is a `grind`, `slab_boost` or
`corner_jump_cancel`. A run-off or walking step-up onto another block is itself
a run tick, kept when it reaches that block sooner than jumping would (Real11's
run-off from B7 onto B11 under B8's 2-block ceiling). This mirrors minimum run
ticks for hard jumps (`run_bound`, O7).

An **ordinary decision** P is a grounded program whose last decision is not a
turnaround (`decisionTurnaround`). Its expansion generates jump-now children only
(`run_tick_choices` false in the generator context: `choice_approaches` and the
stepping generator's `normal_step`); ladder walk-ins are not affected. `faster_takeoffs`
(`search/frontier`) then adds run ticks, bounded by time:

- **Airtime** counts the jump input and the air inputs after it through the
  landing input: 12 for a flat jump, 3 for a jump under a ceiling 2 blocks above
  the feet, 2 for a grind or slab boost, and for a corner jump cancel 2 onto a flush
  ledge or the jump input plus the fall onto a lower one. A run-off has no jump
  input, so its airtime is its air inputs. (The comparison counts' A is different:
  air inputs only, with the jump input counted in J; a profile's `duration` counts
  all of its inputs, run ticks included.)
- **Built landings.** A ceiling hit's built choice stops at the hit, and a grind's
  or corner jump cancel's at its jump tick, so each lands in its own child's choice;
  a slab boost's goes on one air tick and lands on its higher top. Its landing on each block is the earliest of those choices that
  passes the screens (`landings_of`; these screens are not recorded, and the
  child's own expansion repeats them). These count as jump-now landings below:
  a grind, slab boost or corner jump cancel is a 2-tick jump, whose input after the
  jump tick is always airborne.
- **N** is P's fastest jump-now landing: on the next anchor if any child lands
  there, else on any face other than P's own (a flush neighbour of P's block is P's face). "N is a heuristic for how many run
  ticks we tolerate": it bounds run ticks only, and a built move that lands past it
  is kept.
- **Candidates** come from `faster_takeoff_entries` (`search/node`)
  without building anything: the launch tables (`face_table`, measured from P's face) give the top faces and
  undersides (candidate keys name them: a ceiling or grind by its underside, `lid under`), and the gate's airtime
  table (`movement/airtimes`, built once per launch face from vertical replays) gives each move's airtime A onto each
  face, of which a candidate takes the fastest (A = 2 for slab boosts;
  a corner jump cancel's is its fastest landing on a ledge past one of the face's
  convex corners; a ceiling or grind A is the earliest descent through any
  landing top of the launch table, a lower bound since it ignores where the player
  can be after the hit). There are three kinds:
  1. **Advantageous jump**: k same-face run ticks then the jump, built while
     k + A < N, cheapest (total, A) first, at most
     `max_takeoff_run_ticks()` = 11 run ticks (a flat jump
     lasts 12 ticks), on top of the request caps and the time bound. One beaten on
     both total and A by a kept one (advantageous jump-now children count) is not
     built. A kept one beats with its built landing (total and A), not the table's.
  2. **Run-off onto another face B**: R run ticks, the last walking off the edge
     (it moves as a run tick: a grounded input), then r airborne inputs (0 when it
     lands within the walk-off input). The fewest R, from 1 to 11, with R + r < J_B,
     the airtime of a jump from P onto B: the vertical replay of an unhit jump,
     lowered to any jump-now landing on B (built landings included), so
     it is how long reaching B takes (it may exceed N). Offered
     only when a jump-now child lands on B, since a run-off reaches only blocks
     close enough to jump onto. The run-off must leave its launch block: see
     walk-off faces below.
  3. **Walking step-up onto another block**: its step input is a run tick too, so 1
     run tick (the step on the first tick), else 2 (one run tick then the step);
     more run-up than that is a slab boost.

  Run-offs and step-ups take no part in beating and hold no reserve. The first run
  count whose children pass the frontier's screens keeps a candidate; the landing
  block's own expansion then finds the jumps after it.
- **Walk-off faces.** A run-off's player centre must be off its launch block's
  exposed top at the walk-off tick (the Y sweep of that input starts from the
  previous state's X/Z). The launch block's faces are tried by where the landing
  block lies: beyond one face, that face and the two side faces (the one toward
  the landing block first), the opposite face only when those three are blocked;
  diagonal, the two facing faces, the two opposite only when both are blocked;
  overlapping, all four, nearest first. A face is blocked when a neighbouring
  solid covers it entirely (`SceneGeometry::sides`, as for obstacle sides). The
  generators drop a run-off that cannot reach any open face, the creation screen
  picks the first face whose disk relaxation is not infeasible (both faces in a
  diagonal tie), and the node solve carries that choice instead of generic floor
  checks ([obstacle relevance](OBSTACLE_RELEVANCE.md#run-off-walk-off-faces)).
- **Reserves** (advantageous jumps only) are held in the frontier's `alternatives`
  with the options they wait on (`watch`), restored when every watched option's
  branch died (its node check failed or everything below it died), and never once
  a watched branch reached a validated group-end arrival. A kept candidate reserves
  its next run count while the total stays below N; beaten candidates wait for
  every candidate that beat them (one reserve per set of beaters); when every child
  landing on N's block died, that block is a dead end for this decision and N
  widens to the next landing (the next anchor is never a dead end).
- **Without N** (no jump-now landing on another block), run counts are scanned
  until a jump (by its built landing) or run-off lands on
  the next anchor, else on another block; that sets N and its next count is
  reserved. A run-off's walk-off input counts as a run tick here too, so its A is
  its airborne inputs.

Every resolution is logged in the frontier's `takeoffCandidates`. This mirrors
minimum run ticks for hard jumps (`run_bound`, O7).
Turnaround decisions generate run ticks and prefer them (`(T,-J,A)`).

Each arrival, an ordinary decision standing on a face, keeps a ledger of the moves built from it (the frontier's
`ledger`, keyed by decision node, `frameStart` for the frame start): one `LedgerMove` per face a queued jump or step
up lands on, from its expansion or its faster take-offs, with its run ticks, its ticks to that landing (both from the
arrival's end), and its first case and that case's face. Walk-offs and moves that land on no named face (a blip-up or
corner blip ends at its case's contact) have none. A row's outcome is its node's. Minimum held ticks is to read it
to reuse the strats already built when a ladder starts part-way (S23); nothing reads it yet.

When every move of an ordinary decision onto its next anchor and every one of its faster take-offs has failed, the
decision's minimum-held-ticks ladder starts (O13).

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
`heuristics/backward`, shared with O11 and O12; its one knob is `kAxisLegDegrees`, 22.5°).
Within 22.5° of an axis the heading is that axis and allows moving forward and both ways
sideways, so only straight back is disallowed; otherwise it is its quadrant's diagonal
and allows only its two forward axis directions. This is a heuristic for when the
landing is not known; run-off avoidance, which knows its landing, keeps its own
beyond-on-both-axes test (`walk_off_faces`, `constraints/contacts`).

A move is backward for:

- **an end region a landing rule fires on** (below): a landing's regions, a ceiling hit's
  underside regions or a stepping case's position after, judged in `reachable_option`
  (`movement/cases`), which every region-carrying generator calls: it splits an option's
  reachable rectangles into the ones the rules pass and the ones they fire on, and the
  generator builds the move once from each set (the second is the move's backward
  variant, with its own region choices). A corner case's position after is the region its
  corner edges bound one tick after the step, the far sides closed by the reachable
  envelope there (`corner_after`, `movement/cases`; not judged without a known envelope). A
  flight case's lower landing is not judged: the rules read where the move ends;
- **a backward side**: a stepping move entered across a side opposite a side the
  decision point faces, or, when it faces none, against the heading (O12's side rule).

Where a move's end region lies relative to the decision point, in a direction its heading
disallows, does not make it backward: only the landing rules judge position. The choice
carries the verdict of the first part that is backward (position after, then entry; of
several rectangles, the one needing least), and O12 never tags it as a side.
The expansion holds it without the creation screen, a relaxed solve (only the entry and
duplicate checks run): it sets no N, has no landings or targets, beats no faster take-off
and makes nothing ready. The frontier keeps it as its own alternative watching the
decision's node (`Frontier::hold_backward`) and restores it once the decision is exhausted,
after the decision's other reserves (restore order under O11). The take screens it before
anything else uses it; a failed screen is its death, so the decision's next reserve comes
back at the next take. The peeked children of `landings_of` and the faster take-off bases
and moves skip backward variants. Run ticks are not generated moves and are not judged.
A landing back on the launch face is never judged; O11's fit decides whether it is held.

### Landing rules (`anchorSearch.backwardRules`)

Two rules judge the region a move ends in against the decision's target, the guide
set its heading aims at (T): a landing's regions, a ceiling hit's underside regions and a
stepping case's position after (a top's or underside's rectangles, a corner's region as
above; never a flight case's lower landing). They are settings, each `off`, `count` or `on`,
with its own margin in blocks, required when the rule is not `off`:
`{"closer": MODE, "closerMargin": M, "arrivesAway": MODE, "awayMargin": M}`. The default is
closer `on` at 0.01 and arrives away `off` ([decisions](../DECISIONS_AND_PLANS.md)).

Each region is clipped to the reachable envelope at its input (`reachable_part`,
`reachability/service`; out of reach: no measure). Its
part nearest T (`nearest_set`) is the landing set S. Distances are horizontal.

- **closer**: the landing's distance to T less the decision point d's. A landing that
  gets farther from the target by more than the margin goes.
- **arrives away**: how far the landing lies past the target, the least over the corners
  p of S of (p − q)·unit(q − d), with q T's point nearest p. Past means beyond the line
  through q normal to d→q, so a landing level with the target but to its side is not
  past. A landing past by more than the margin goes.

A rule fires only where it fires at every point of S. The rules run in `reachable_option`
(with its `rules`) and `corner_after` (`judge_region`, `heuristics/backward`), and skip a landing
or stepping top back on the launch face (O11) and one on the target's face: that move reaches
the anchor even where its reachable part lies past a guide edge that faces the approach (a
goal whose objective points back, or a turn). Undersides and corner regions are never either. They need a heading,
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

A program stands on the merged top faces, at its feet, named by the face it last visited
(`launch`: landing contacts and case events, so a blip-up, on its higher top, or a corner
blip(-up), on its lower face, that sets no `terminalSupport` counts). P's launch face is the one of those nearest its validated
position; with none (feet on no top with that name, or a ladder tick) nothing is held.
A child of P lands back on it when it jumps on its first input and every landing
`landings_of` finds for it (its own, or a ceiling hit's, grind's, slab boost's or
corner jump cancel's earliest landings) stands on exactly that face. A support whose
top solids cut into several faces is never counted, since an unsolved landing's piece
is unknown.
Faster take-off candidates (O9) keep their own reserves and are not tested. The test is
the natural-fit test of minimum held ticks (`natural_fit`, `heuristics/held_ticks`) for the
strat of one jump with the launch face alone held:

- **Q and G:** Q is the face's point nearest the next anchor's guide set (the set the decision's
  objective aims at before its turn rule); G is the set's point nearest Q. With no anchor left there
  is no test.
- **Room R:** from P's validated position to Q. In Real11, B12's face is only 0.4 deep
  (z −1091.7 to −1091.3) because the higher B11 and B13A wall it in.
- **Travel D:** full acceleration aimed at G from P's validated velocity, through
  the landing's movement magnitudes and frictions (`travel_radii`).
- **Fits** when R > 0.7·D (`kNaturalFitFactor`).

A hop that does not fit is the one-more-jump strat: the move onto the anchor is not given up
until it was tried. A held jump is not queued, sets no N and beats no faster take-off. It is reserved
(the frontier's `alternatives`, watching P's node, or `frameStart` at the frame's initial
program) and restored once P is exhausted: nothing below P pending, the search's
unreleased reserves included, never after a validated
group-end arrival below P. Entries that may come back are ordered by the depth of the
decision they reserve for, deepest first (a decision's reserves before its ancestors'
when both died), then O10's backward variants after the others, then the queue's priority
order, so a faster take-off reserve (a copy of P) goes before a hop, and a two-tick grind
back onto the face before a full hop. They come back one at a time: the first restored
keeps its decision live, so the next waits until it dies. Each held jump is logged in
`takeoffCandidates` (key `["same_face", <face name>]`) with outcome `held`, its room
and its travel. Restoring it
earlier, once the run ticks spent below P reach its airtime, is deferred
([S9](../DEFERRED_WORK.md)).

## O12 — Other sides of a stepping move wait for the forward side

Every stepping case is generated once per exposed side (a corner case once per corner, entered
across its X side). The sides the decision point faces move forward over the face; an adjacent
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
  merged face with one set of shared rows (a top's or underside's region and ceiling
  clearances, a flight case's lower landing; a corner case's corners share only those); its
  sides differ only in their entry row (`case:outside`, `blip:wall_avoid`,
  `blip_up:outside`, `grind:outside`, a corner's X edge row). A backward side becomes a
  backward variant (reason `side_behind`, or `entry_against_guide` with no faced side). A
  move with a generated forward side and at least one other side tags each remaining
  choice `sideVariant` (`forward`, the row, the case, face and side). A move without a
  generated forward side, or with one side, is not tagged, so its held sides are queued at
  once.
- **Hold** (`queue_child`, `search/frontier`): at the end of the expansion
  (`hold_sides`) a move's other sides are reserved behind its queued forward nodes
  (`sideReserves`, one per parent program and move). They are queued at once
  when no forward was queued (screened, or already queued elsewhere), when a forward is
  complete (it lands on the goal and has no node solve) or when the search has no node
  solves.
- **Forward outcome** (`side_outcome`, `search/dfs`): once the forward node is fully
  solved, its kept solution's distance from its own row at the take-off is read; within
  1e-3 (`kSideSlack`, `search/repair`) it is `tight`, else `slack`. A node that is not solved (solve
  interval) counts as tight. An oracle-rejected, exhausted or deferred (numerically
  unknown) node, or one dropped when taken from the queue, has failed.
- **Promote or reserve**: once every forward of the move has an outcome, its sides are
  queued when none is slack. Otherwise each is held (`alternatives`, watching the slack
  forwards and their node's siblings):
  restored once those branches died, never below a validated group-end arrival. An
  unresolved node is rejected, so it never keeps a branch alive.
- **Faster take-offs**: a held side counts live in `restore_alternatives`, so a faster
  take-off reserve, held jump or backward variant watching it, or its decision, waits until
  the side variants are exhausted. A held side otherwise counts as a queued child of its
  decision: its landings set N and it can beat faster take-off candidates (O9).

Why a slack forward may wait: the forward and another side are the same program but for
one row, so for the convex disk relaxation of one avoidance family, a forward whose row is
inactive has the optimum of the program with neither row, which bounds the other side's
node objective. The node keeps the best of several families and the bound covers the
node, not its subtree; restoring when the forward's branch dies covers the subtree.

Each held side is logged in `sideVariants` (its decision, case, face, side,
forwards, their outcomes and its alternative entry); the solve report lists them under the
decision's expansion.

## O13 — Minimum held ticks: the ladder

An ordinary decision P (grounded on a named face, not a turnaround) whose moves include one onto its next anchor
with a node of its own (a jump, a step or a case; a plain walk onto it needs no held ticks) gets a ladder, the
frontier's `ladders` entry keyed by P's node (`frameStart` at the frame start):

- **Waiting.** It watches the nodes of those moves and of every move P's faster take-offs (O9) queue, the ones
  their restored reserves queue later included. A watched node solved feasible, or an arrival the DFS validated
  (`succeededNodes`), closes the ladder for good. It starts once every watched node has died (nothing at or below it
  live) and P has no faster take-off work left (no take-off reserve of P unrestored, none queued or expanding). The
  check runs where held alternatives are restored, before them, so P's held hops and backward moves stay behind the
  ladder.
- **Strats** (`heuristics/held_ticks`). The held set is P's face and the faces a step up, a slab boost or a jump of
  3 ticks or less joins to it; the anchor never joins. A strat is run ticks (some of them steps up along a path of
  held faces, each step between two faces at most once), then hops between held faces, then the move onto the
  anchor. Its length is its run ticks and the hops' airtimes. Its first move is its run ticks with its first hop (or
  with the move onto the anchor); each later move is one hop. Each move must pass the natural-fit test on its own
  ticks, from the solved point and velocity of the node it leaves (P, or the node where the strat's last hop
  landed), toward the next anchor's guide set (`InteractionGate::coefficients_after`). Strats with k hops take run
  ticks only while shorter than the shortest strat of k + 1 hops.
- **A list that grows** (`strat_extensions`). The start, a copy of P with a `ladder` take-off search, builds nothing:
  it finds the held set and queues P's fitting first moves. A hop's landing, once solved, builds the move onto the
  anchor (completing its strat) and queues its fitting next hops. A node that failed is never expanded, so no strat
  through it is ever queued. Every queued strat is longer than the one whose landing queued it, so strats are still
  built in solve order (length, then fewer run ticks). Each strat keeps one index in the ladder's `strats`; a queued
  entry names it and the prefix it is built from (`prefixes` keeps each landing's program).
- **One strat at a time.** Where held alternatives are restored, a running ladder whose current strat has died
  (every copy and node it built, their node siblings included) takes the first queued strat and pushes a copy of each
  of its prefixes (key `takeoffTicks` with its index). It runs after the reserves of deeper decisions (the current
  strat's own come back first) and before P's own reserves, which stay behind it. With nothing queued comes the
  one-more-jump strat: of the hops that failed the fit from a prefix with no run ticks, the first in solve order with
  one hop more than any fitting strat, built without the fit; its landing queues nothing, and the move onto the
  anchor is given up only after it was tried. Then the ladder is over.
- **Building a strat** (`faster_takeoffs` with a `LadderBuild`): from bases still on the program's face, every
  placement of its next step, then its first hop after the run ticks left (its kind and underside or step face as
  `advantageous_targets` gives them, its landings including the hop's face), a later hop with no run ticks, and
  finally every move onto the anchor. Its programs carry the `ladder` note (ladder, strat, run ticks, steps and hops
  made, the face to stand on next). A grounded strat program on that face builds only its strat's next moves, with
  nothing backward and no faster take-offs or ladder of its own; one on the anchor drops its note and the search goes
  on. A strat program still in the air (a ceiling hit, grind or corner jump cancel before its landing) lands only on
  its note's face: the generator's face filter also requires it, a further mid-air contact stays only while its
  flight can still land there, and its backward variants are dropped. A move already built (a step placement an
  earlier strat shares, or an ordinary move) is built again under its strat, its node solve read back from the node
  table, unless it ends on the goal (already emitted).

Not yet: starting a ladder part-way (the root walked back over the held set, the ledger's strats reused), the strats
in `takeoffCandidates` and the report, steps between hops (S27), and release by ticks against P's live work.

## Heuristics index

Every heading-based heuristic, what it does to a move and where it lives. The pure judges are in `heuristics/`;
the search keeps what needs the guide plan or the frontier.

| Heuristic | Does | Judge | Call sites |
| --- | --- | --- | --- |
| O5 turnaround or ordinary | an ordinary decision gets a heading, a turnaround none, so none of the rows below apply | `classify` (`search/anchors/policy`) | `search/dfs`, `search/dfs_search` |
| Heading | the target and unit vector every row below reads | `heading` (`search/node`), `decision_target` (`search/anchors/policy`) | `expansion_context` (`search/node`) puts it in the generator context's `Forward` |
| Direction class | the moves the heading allows | `leg_class` (`heuristics/backward`) | `expansion_context`; the research-only held strats (`frame/held_strats`) |
| O9 faster take-offs | reserves the next run count | `faster_takeoffs` (`search/node`) | held by `Frontier::hold_takeoffs` |
| O10 landing rules: closer, arrives away | moves the region into the move's backward variant, held by `Frontier::hold_backward`, when `on`; measures it when not `off` | `backward_measures` on `reachable_part` (`reachability/service`), `judge_region` (`heuristics/backward`) | `reachable_option` (`movement/cases`) with `rules` for normal landings and ceiling hits (`movement/generation`), and for stepping cases' tops and undersides through `after_choices`; `corner_after` for corner cases |
| O11 launch-face fit | holds a jump back onto the launch face that does not naturally fit, the one-more-jump strat | `natural_fit` (`heuristics/held_ticks`) with the next anchor's guide set (`anchor_guide_set`, `search/node`) | `expand_type` (`search/node`); held by `Frontier::hold_same_face` |
| Minimum held ticks | the natural-fit test of a move, the held set of a take-off face and the strats one move longer than a prefix, in solve order | `natural_fit`, `held_set`, `strat_extensions`, `solved_before` (`heuristics/held_ticks`) | O11's hop fit; the ladder (O13): `ladder_held`, `ladder_extensions` and the strat builder in `faster_takeoffs` (`search/node`), queued by `Frontier::faster_takeoffs`, started and released by `restore_alternatives` |
| O12 side rule | holds a stepping move's sides adjacent to a faced one behind its forward sides, and makes a side opposite a faced one (or, with none faced, one entered against the heading's class) a backward variant held by `Frontier::hold_backward` | `side_role`, `forward_side` (`heuristics/sides`) | `side_variants` (`movement/generation`): every stepping case; held by `Frontier::hold_sides` |

## Future work

Solve cadence 2 or 4 (S5), turnaround tuning (S6) and revisit generation (M1, with the
[deferred revisit plan](../../research/design-plans/REVISIT_DISCOVERY_DEFERRED_PLAN.md)) are in the
[deferred-work register](../DEFERRED_WORK.md).
