# Anchor search: combinations, pruning and solver dispatch

The execution reference for the physical required-anchor search: which combinations it generates, where each is
pruned, and which solver answers what. The policies behind it are in
[anchor policy decisions](design/ANCHOR_POLICY_DECISIONS.md); avoidance alternatives are
[geometry-driven phase covers](design/AVOIDANCE_PASSAGES.md).

## Contract

- The numerical solver never chooses a discrete method: every movement, contact and obstacle side is fixed before a
  request is built.
- Caps, deadlines and peer deferrals are limits, not proofs; only the exact solved model receives an infeasible
  verdict, and a failed child never invalidates an unqueried ancestor.
- Every interim request is solved on the disk relaxation; an alarmed point is answered at full strength
  (post-alarm pipeline or IPOPT), and every chosen witness is re-solved at full strength before the search commits to
  it. Incumbents are only these frame-end answers.
- A frame scores its whole queue before it chooses, by fewest ticks and then objective.

## What constitutes a candidate

A **program** fixes input counts, requested jumps, scalar vertical/contact history,
physical choices and owned constraint rows. Its horizontal facings remain continuous
variables. A **proposal** appends a movement choice. A **constraint variant** chooses
concrete obstacle-side/contact/tick rows for that program. One program can produce
several variants and numerical calls. Neither is the same unit as a spatial route.
The opt-in [search records](design/SEARCH_RECORDS.md) log every checked proposal and each later change of its fate.

A frame searches one [encounter group](design/ANCHOR_POLICY_DECISIONS.md#o8--encounter-groups):
consecutive anchor pairs S→E (start/finish supports are implicit anchors) whose
encounters touch. All choices within the group are coupled, and anchors inside it
stay required and ordered, but alternatives are compared (anchor query, best kept,
queued alternatives, peer deferral) only at the group's end. A one-pair group is a
single span. Per-pair rules (hard latch, remaining-time bound, turnaround test,
decision-check objective) use the pair the program is in, capped at the group's
last pair. Optional supports remain choices until a validated one-transfer jump
permanently latches that pair S→E as hard. Hard status
and the ordinary/turnaround ordering mode are independent. There is no separate
three-way classifier for time, hard and momentum routes.

The catalogue below describes combinations the implementation can propose, subject
to the declared fixture/domain and current search state. It does not claim exhaustive
service before wall/call/catalogue caps. IPOPT never chooses these discrete methods.

## Combinations we generate and when they reach the solver

| Combination / candidate | What we construct or preserve | Filtering / ordering before numerical work | Given to IPOPT? |
| --- | --- | --- | --- |
| `run(r) → jump → E` | At a turnaround decision, run ticks compose one input at a time; the launch/landing clock comes from scalar physics. Different run placements remain different histories. At an ordinary decision only [each landing face's fewest-total transfer](design/ANCHOR_POLICY_DECISIONS.md#o9--faster-take-offs) is generated: run ticks then a departure faster than that face's own fastest jump-now landing (within the run cap without one), ties kept, with a reserve for each face's next total. | Initial-jump domain, resource caps, required order, physical screens, current hard policy, strict optimistic finish bound; at a hard arrival, protected peer comparison. | An eligible selected anchor arrival is evaluated. Raw run-tick construction does not independently request an NLP. |
| `jump → S → jump → E` | A source setup hop followed by one transfer. Setup impulses remain in the span's J count. | Same tests; more J or fewer R/A can protect the later arrival from peer deferral. | Selected completed setup hop gets a node feasibility query; eligible arrival gets its anchor query. |
| `S → S → S → E`, including runs before/between hops | Multiple current-owner setup hops, before or after hard latching; bounded by existing caps. | Never banned merely for having multiple span jumps. A late optimistic full finish can still exclude it. | Selected meaningful nodes and eligible anchor arrivals, not every generated sibling. |
| `S → C → E` through a new optional support | Optional acyclic support contacts within an unlatched span. Required anchors still stay ordered. | Owner/order/reachability checks. After S→E latches hard, an intermediate support is outside that transfer domain. | Only surviving selected nodes/arrivals. A latch-excluded topology does not get a recovery NLP. |
| `S → air → E` or run-off | Normal free movement from the actual scalar boundary; approaches, all from the ground, consider jump and nonjump outcomes (at an ordinary decision run ticks, walk-offs and walking steps are generated only inside a landing face's fewest-total transfer). | Scalar landing clock, supports and reachability. A completed hard transfer must have exactly one transfer jump, so pure run-off cannot satisfy it. | Eligible selected meaningful landing/contact or anchor query; no per-air-input NLP. |
| Named stepping: normal step, slab boost, corner cancel, blip/up/corner variants | Existing case builders fix the contact outcome and corresponding physical rows; enabled cases depend on scene/generator settings. | Height and departed-face checks, each option's rows against the approach reach, then the whole move's states against each other (`choice_reachable`). | Surviving selected cases can reach numerical evaluation in generic/unlatched movement or permitted source preparation. Completed stepped transfers cannot establish/satisfy a hard latch. |
| Lower/higher blip pair with 8 wall choices or 4 corner choices | Check each wall choice's and corner's own rows against the approach reach (and a corner's crossing); name the choices that pass if the shared rows name a choice. | Each named side or corner is its own child. One whose lower landing and higher face the player cannot reach together is rejected, by the whole-move check or, counting the states before the move, by its fixed-model screen: B3@28's sides and corners are. | No worker for a screen-rejected child. Surviving variants still require selection. |
| Ceiling clip or launch grind | Existing ceiling family when enabled; fixed contact/case history. | Shared eligibility and scene checks. A possible/unknown shortening ceiling disables the ordinary-flight contribution for that transfer. | Eligible selected choices can reach a worker. The maintained Real11 case enables normal, stepping and ceiling movement. |
| Go left/right around an obstacle; different phase timings | `constraints/encounters` prepares one phase cover per hit face and landing segment; `ConstraintVariants` conditions later domains on earlier rows. A face gets items only once a solve hits it, in that solve's [repair tree](design/AVOIDANCE_PASSAGES.md#the-repair-tree), the same for every solve. | Scoped relevance removes absent unwanted contacts; canonicalization merges identical effective models; new rows get new reachability checks. | A surviving concrete variant may produce a numerical call. No discrete side/corner variable is left for IPOPT to select. |
| `S → C → S`, or revisiting a departed face | Not generated in the current physical-anchor domain. Visits name merged top faces, so patches and flush blocks of one face are one visit. | Departed-face filter plus emitted-program audit. Repeated required anchors are also unsupported. | No. Current-face `S→S` hops are different and remain legal. |
| Arbitrary intentional wall-hit combinations | Deferred feature; named cases can still carry their required finite contact. | No new intentional-hit generator in this feature. | Not an additional search family. |
| First jump at 9/10/11 rather than 0/8 | The maintained Real11 case has no whitelist. | Shared physical screening, hard-anchor peer deferral and strict finish bounds choose work. Explicit `initialJumpInputs` remains available for controlled experiments. | Peer deferral and the finish bound decide which first jumps reach a solve ([decisions](DECISIONS_AND_PLANS.md)). |

Ordinary landing durations are not independent air-tick permutations. The model
finds the descending support-height crossing, then choices compose that history.
Different source preparations change the launch time/momentum; they do not shorten
a no-stepping/no-shortening-ceiling flight between fixed heights.

### Complete moves from one grounded program

`complete_moves` (`search/node`) lists every distinct forward move the frame's enabled
generators offer from one grounded program, up to the next grounded state: one
transfer, built on the program as given (it may already hold runs) and never a run-up
of its own. Every grounded result is a move except a plain run tick: one input that
stays on the base's named support and forms no decision node. A run tick is prepended
to a later move and is never one itself; an unsupported base has none. The moves are a
hop back onto the base's face, a jump, step, slab boost or blip onto another face, and
a walk-off, including a one-input crossing or step-up onto another face. The live
search uses the same split (`forms_node`): every choice but a plain run forms a
decision node in `link`, and only plain runs make the take-off search's run-tick
bases. A base (the decision plus its plain runs) is checked only when its newest run tick holds the player in a
rectangle its parent did not last hold them in (`last_held_rectangles`, `movement/generation`): only then can its own
screen tell more than the screens of the transfers built after it, which hold its run ticks' rows. A base that fails
seeds nothing; one that stayed in its rectangle is linked unchecked.
`meaningful_choice` alone sees only the choice, and a one-input crossing stands on its new face at offset 0 like a
run tick, so the rule also compares the base's and the child's supports. Every choice
from the ground lands (a ceiling hit, grind or corner jump cancel is one whole move to
its landing), so a move is one choice appended to its base, with the actual inputs
through its landing; one that does not end within the absolute input limit is not
completed (a program with no input left has no choices).

A move's `terminal_support` alone names its destination face. A blip-up, corner blip
or corner blip-up ends grounded without one; that end is a new decision of its own,
which the next call expands from its boundary state (a walk-off onto the face below
is one of its moves). A blip-up that completes a frame's goal gets the goal as its
support on the completion record, and the next frame's root drops it again
(`leg_start`, `search/goals`). `last_visited_face` (the
`AnchorScene::launch` visit) is history: a blip-up's upper face, a corner case's lower
face. Moves are distinct by `program_key`, never by destination or tick, and
keep type and choice order.

These are raw physical proposals: nothing is screened, checked, linked, fitted or
solved, and they may still fail search policy, feasibility or validation. The frontier
does not call `complete_moves`. Its expansions name each child's landing face (`takeoff_launch`; every move from the
ground lands whole), which sets that face's N for the take-off search. The take-off search, `complete_moves` and
`moves_after_runs` share one choice traversal (`for_each_forward_choice`: the frame's types in order, backward
variants skipped). The take-off search asks generation only for what it tries (`GenerationContext::wanted_fn`, by how
a transfer leaves, its landing face and its airtime): the run ticks alone to make the next bases, each (total, face,
run count) it reaches only that face's transfers of that airtime, and, for walk-offs, whether a jump-now lands on the
face. A move made for a transfer that leaves, lands or takes its ticks unlike it is an error, not skipped.

### Complete moves after plain runs

`moves_after_runs` (`search/node`) lists the completed moves after p consecutive plain
runs on the decision's named face L, for every allowed p from 0. Each group holds
one prepared base B, the grounded program after those runs, and its moves exactly as
`complete_moves` gives them from B; B is shared by its moves. The decision is the base
at p = 0, and every base is generated with its point, heading and deferred side. Each base brings its own state,
duration and remaining inputs. One traversal per base yields both its moves and the
plain runs that seed the next level, so each distinct run history is expanded once.

Durations are input counts from the decision D: p = duration(B) − duration(D), and a
move's edge is duration(Q) − duration(D), every input through the landing once. A
nonzero history before D uses up the absolute limit but adds nothing to p. Only plain
runs on L count toward p. A walk-off, walking step or one-input crossing onto another
face is a move; it ends the transfer and seeds no level. A blip-up or corner-blip end
without a support is likewise a move. A hop back onto L ends the transfer too: no move
is extended by more runs.

Two preparation limits come from the shortest chains of one and two jumps on L
alone, with H the shortest return the decision itself generates at p = 0: a move whose
first input jumps, landing back on L, counted in inputs from the decision. Generation's
reach decides which returns exist (a two-input corner jump cancel returns only where L
continues past the corner), so the transfer table's formula estimate does not set it:

- p stays within `max_takeoff_run_ticks()` (11) and below H; without a generated return
  only the 11 applies, and without a named face p is 0 (a pretend face after a blip-up,
  corner blip or corner blip-up is left on its next input).
- A prepared jump back onto L (p > 0, a jumping first choice ending on L's support)
  stays only when its edge is below 2H, the cost of two shortest hops in succession.
  It is compared per landing, so a sibling landing elsewhere from the same flight
  stays. Every other move, and every move at p = 0, has the run limit alone.

| H | Plain runs before a departure | Before a return of duration A |
| --- | --- | --- |
| 12 | 0–11 | 0–11 for A = 12 |
| 6 | 0–5 | 0–5 for A = 6, only 0 for A = 12 |
| 2 | 0–1 | 0–1 for A = 2, only 0 for A = 3 or 12 |

H is a face-level estimate: no guide, reach from the decision, solve or natural fit
changes it. It can be too tight for a decision that cannot reach that return, for
example a ceiling over only the far part of L. A run limit is not an infeasibility
certificate. A walking step after 11 runs lands at relative tick 12, so the
comparison's run count R (every grounded non-jump input, `search/comparison`) can be
12. Groups come in p order and then in discovery order, and only bases with moves are
listed. A move's `program_key` is kept at its first admission in the call.

The live search does not call `moves_after_runs`. Its take-off search keeps its own
policy: each landing face's fewest-total transfer below that face's own N, a step after at most one run,
and per-face reserves ([take-off selection](design/ANCHOR_POLICY_DECISIONS.md#o9--faster-take-offs)). The
comparison keeps its counts.

### Natural fit of prepared moves

`measure_moves` (`search/node`) takes `moves_after_runs`' groups from D and returns
them in the same order, with the same bases, programs and choices, adding
natural fits (`natural_fit`, `heuristics/held_ticks`). The raw calls stay unmeasured;
nothing calls `measure_moves` in the live search. Every estimate starts at D's
annotated decision point and velocity and aims at the next anchor's guide set from D
(`anchor_guide_set`, before the turn rule). A decision without those annotations, or
with no anchor left, gets its groups back unmeasured.

Each measurement (`FitMeasure`) is taken at the state s that the move's own
constructed rows bind, read from the event and its rows, over the model's inputs
[duration(D), s). Travel uses that whole program's compiled per-tick magnitude and
friction (its analysis's coefficients, the values its model copies), shared by every
position of the program, whichever choice owns the position. Measurement builds no
analysis: regions come from the move's own rows, held within the program's own
envelopes (below). That state can coincide with the program's duration or the one before it, but it is
never derived from the duration: elapsed costs and caps keep every input, and several
checks in one move add nothing to its edge. A check at D itself has no travel and is
neutral (left unmeasured). Every other position is measured: one with no region or no
input from D is an error (user: missing data never passes). A miss is not an
infeasibility proof.

| Situation | Region | State |
| --- | --- | --- |
| p > 0 runs (`run_fit` on the group) | the last plain run's support contact on L | its `contact_region_offset`; D itself (neutral) after one run |
| Jump with an ordinary landing (a hop, a ceiling hit's or grind's descent included) | the landing contact's rectangle, its program's rows (`contact_regions`) | the landing's `contact_region_offset` |
| Flight case (blip, blip-up, corner blip(-up)) | lower: the lower face's rectangles within its `landing_rows` (its `case:lower_landing` rows and its own side rows there); after: a top's `case:region` rows, or past a corner its crossing, Z edge outside and that edge's tangent rows | the landing input; input + 1 |
| Ground case (slab boost, corner jump cancel) | before: its band, within one jump tick (0.7, `kJumpTick`) of its position after on every side, cut by every row at the input; after: as above | the case input; input + 1 |
| Ceiling hit (its route's upward contact; `TransferFit::ceiling`) | the ceiling's rectangle, its program's rows (`contact_regions`); every later position's room runs through it | the hit's `contact_region_offset` |
| Grind | none: an underside is no floor | — |
| Walk-off, crossing, walking step, any move not jumping first | no transfer fit | — |

Every region is then taken within every row the move binds at its state (`tick_rows`),
another case's or a landing's included: overlapping moves are not restricted, their
rows only narrow (user). It is also taken within the program's own envelopes at that
state, on every side (user: reach bounds every side), clipped as the anchor objective
clips (`within_reach`): the analysis the screen built for the program, read from the
gate's cache (`InteractionGate::cached_analysis`) and never built for the fit (user:
only existing envelopes; a program without one is an error). Those envelopes hold every
row of the move at every state and its own vertical schedule, so a position after a
ceiling hit lies where the player can be having passed under the ceiling. A jump's
cases, landing and ceiling hit belong to its one choice (each case matched to the
composed case by its shifted input and type), and the run position to the plain run. A
ground case's band and the area past a corner come from that choice's rows; the
envelopes close the sides those rows leave open (the far Z side past a corner). The
launch support is checked a state earlier (the last run's contact, or D's), so its face
never cuts the band: a supported player can start the jump input past its edge.

A rectangle cut away is dropped, and a position with none left cannot be where the move
puts it, so it prunes the move (user: an empty position prunes), as does a position at or
past the envelopes' contradiction (no path reaches it); a position past envelopes without
a contradiction is an error. `measure_moves` drops the move, a run position's whole group
(every move starts after that run) and any group left with no moves; the hop hold
screens the hop (below). Only a measured move is clipped or pruned, and its measurement
stops at its first pruned position.

A ceiling hit's move (user: two parts) is also measured on its ceiling rectangle at its
hit, the same test over the inputs from D to the hit (`TransferFit::ceiling`; neutral when
the hit binds at D), and every later position's room runs through that rectangle: the
shortest path from D's point through it to that position's Q (`natural_fit`'s `via`,
recorded as the point where the path meets it). Q, G and the travel are those of the
straight fit. A grind's and a corner jump cancel's hit is on their jump tick, so they
keep one part.

Rectangles come from the owners the anchor objective uses (`contact_regions`,
`case_regions`): each program's one rectangle there, as its rows hold it. A jump is decided by the first
input of its choice. A jump whose visits
after B (`AnchorScene::visits`) reach D's next anchor (`next_anchor`, the task's face
when it is next) has no transfer fit: it is the jump the preparation is for. That
exemption decides nothing else. A move's `TransferFit` keeps each stepping case's
positions in state order (`cases`, by absolute input, before or after). Its destination
is either the final landing contact's measurement (`landing`) or, when the move ends at
a case's position after, that entry (`destination_case`). A slab boost's landing binds
its rows with the case's after state on the same face and is counted once; so is a
landing whose rows bind where a corner's area is (a corner jump cancel landing flush on
its jump tick): that position is the landing's rectangles within the corner's rows.
`case_fits` gives a case's verdict: both positions fit, a neutral one counting as
fitting, and none without a case at that input. No crossing-phase (X) fit is taken.

Measurement only reads: no screen, generation, analysis, solve or
ordering change. Its gate work is reading each measured program's cached analysis (its
preparation, envelopes and coefficients), which never builds, counts or refreshes; a
program the caller's screen left no analysis for is an error. `measure_moves`' callers
(its tests) screen first, each move right before its measurement, as the live search does:
the gate keeps 512 entries, so screening a large expansion whole would evict earlier
analyses before they are read. `budget` runs before each program's measurement and may
throw, leaving no result. Each candidate's screen and later solves stay separate: a fit
proves nothing, though a position out of reach prunes. The live hop fit (O11) is the
same measurement (`measure_jump`) of the hop, on the analysis the screen built for it in
the same proposal, its choice read from the expansion's decision: its fit is the
destination's and, for a ceiling hit, its ceiling's. A hop with a position out of reach is
screened (`fit_position_unreachable` at that state and face, scope `owned_proposal`):
neither queued nor held.

## The dispatch pipeline: what “pruned” actually means

| Boundary | Decision and evidence | Fate of the work | IPOPT worker at this boundary? |
| --- | --- | --- | --- |
| Domain / ownership | Enabled movement types, requested caps, initial-jump domain, required order, departed faces, learned hard structure. | Outside-domain proposals are excluded. Caps are limits, not physical-impossibility proofs. | No. |
| Early producer prerequisite | Shared `InteractionGate` approach checks. Required contact absent means reject that proposal; unwanted contact absent means omit its avoidance alternatives. Top and underside contacts are checked per rectangle, so an unreachable rectangle is never a walk decision. A built move whose own states cannot be reached together is dropped in generation too (`choice_reachable`). | Retain unknowns; budget/timeout does not become absence. | No; coefficient compilation and interval/disk-relaxation work are analytical preparation. |
| Composition | Compose once at stable raw ordinal. Every move ends at its arrival, so a move arriving on the frame's goal names it as its support (`goal_arrival`, `search/goals`; a blip-up names none of its own). | The composed program is the one screened and queued. Persist the cursor across JSON resume. | No. |
| Fixed-model screen | The program's vertical schedule read from its own trace (`scheduled_vertical`: each move simulated once by the transfer table, never replayed here; the final route's check replays it), required-event envelopes, propagated reach/travel bounds and disk-relaxation exclusion. Accumulated obstacle rows are screened before downstream generation and again when more rows are added. | Reject only the checked proposal/model. Changed rows/projections need their own analysis; separate passes do not establish joint feasibility. | No. The disk relaxation is not the full-strength problem. |
| Global finish bound | Compare current `T + max(H,V)` with the one best validated full finish. | Exclude only if strictly greater; equality remains eligible. No queue-wide bound refresh. This overrides local count protection. | No. |
| Final-frame best finish | In the final frame, the earliest arrival among its scored finishes that are not excluded and did not fail their frame-end re-solve (`best_arrival`). | A node whose elapsed ticks are at least that arrival is a restorable reserve (`frame_best_reached`), not solved; no count protection, ticks are the objective. Anchor frames keep the guarded peer deferral. | No. |
| Local hard-arrival peer comparison | One compatible validated peer must be strictly earlier, with no more-J or lower-cost protection for the candidate. | **Recoverably defer**, retaining exact program/ownership/proof. Open prefixes and unlatched spans are not suppressed by this arrival rule. | No. |
| Queue selection | A frame scores its whole queue in shared ordinary/turn priority order: every arrival its generator yields, every interrupted solve refined, until the generator is exhausted. Only then does it choose, by fewest ticks and then best objective (`witness_rank`: at an anchor, the stage's onward objective scored on each arrival's own path), lazily rechecking the chosen record against current peers/incumbent. Reserved work (deferred slower run-tick arrivals, held alternatives) is not part of the queue. | Descend via DFS; unchosen arrivals stay for the frame's later chooses. Priority alone is not a deferral proof. | No. |
| Selected meaningful internal decision | Every completed meaningful movement decision; retain prior contacts/anchors but omit the pending end-anchor predicate. | Evaluate exact node from original state. Reuse saved exact feasible/rejected node result where applicable; unknown work remains saved. | Possibly. Eligible solve preparation can still screen/block before a wrapper call. |
| Required anchor arrival | Query the actual achieved anchor clock, regardless of cadence. | Optimize the onward guide objective over the alternatives the switch-tick climb visits, keep the best and queue up to two close alternatives as records of their own; physical validation; validated arrival can learn hard topology and become peer evidence. | Yes for every visited alternative; screens and caps can still prevent a call. |
| Final physical landing | Optimize configured terminal objective at fixed candidate T; outer search compares actual T first, then terminal objective. | Update the single validated incumbent with the finish's frame-end answer (below). | Normally for surviving terminal variants: `stopOnFeasible: false`, so a feasible seed does not replace optimization. Caps/screens may prevent a call. |
| Rejected / suspended result | Distinguish exact operational oracle rejection, exhausted repair catalogue, budget-interrupted work and feasible evidence. An unresolved branch (a geometry error, a solver error, or a solve ending without a verdict) is infeasible: never retried, logged in `repairState.unresolved` with its `cause`. A deadline or cancellation instead leaves the branch in flight, and a resume repeats it. A constraint generator exhausted before emitting any numerical branch is also exhausted when no pending/in-flight repair remains. An alternative whose every attempt the pre-solve check on its compiled problem blocked keeps those certificates and is `proven`; with oracle rejection a node closes when each alternative is oracle-rejected, proven or unresolved. | Only the exact solved model receives its rejection. Empty-domain exhaustion backtracks its node without inventing an IPOPT rejection. A failed child never invalidates an unqueried ancestor. | No additional ancestor-probing pass. |
| Feasibility recovery | A failure at any point of what the frame chose (its frame-end re-solve, or a later frame that closes without a validated finish, whatever the reason) plus drained runnable first-class work in its owning context; a validated finish never reopens reserved work, so it retires the reserves of every frame on its route, and any those frames reserve later, at once (`retire_reserve`): they no longer count as pending at their nodes (`live_work`). | Once the frame has no untried record left (queued alternatives included), its held alternatives come back first (`restore_alternatives`); with none, restore one eligible reserve with frame-scoped bypass: a saved slower run-tick alternative, or a final-frame reserve once it can beat the frame's best live finish. Skip globally excluded alternatives; reuse matching saved witness when available. Keep all hard/cap/order limits. | Only if restored work needs a query; not automatically on every restoration. |

A **candidate evaluation**, **solver wrapper invocation** and **worker launch** are
three counts. One evaluation can enumerate several fixed variants, be screened,
or reuse work. In early-stop mode a validated feasible yaw seed can return from
the wrapper without IPOPT. Worker feasibility still needs the recorded vertical
and scene checks before anchor/terminal acceptance. Every solve but the final arrival leaves a clip whose switch
window reaches past the program's end to the next movement
([deferred clips](design/AVOIDANCE_PASSAGES.md#deferred-clips)); the final arrival and the whole-route validation
check every tick.

### Numerical backend and frame-end re-solves

The anchor search (`search_anchor_routes`, `search/application.cpp`) runs with solve policy
`NumericalBackend::relaxed_pipeline` (`relaxed` when the case sets `post_alarm: ipopt`); the ordered-route search keeps
`ipopt`. The backend is in the solve policy, the repair context and the DFS context, so no state resumes across
backends. A relaxed evaluation answers each candidate request through
[`relaxed_dispatch`](../native/cpp/include/pkc/numerics/disk.hpp) with the disk relaxation: a feasible point
becomes a candidate tagged `CandidateModel::relaxed_disk` (`relaxed_disk`) with its acceleration `controls` and is
checked, repaired, ranked and adopted exactly like an IPOPT candidate; a relaxation-infeasible request counts as
oracle-rejected (`termination: "disk_finished"`, the solve's status in `workerStatus`), as does a relaxed point the
scalar validator rejects (`termination: "disk_rejected"`). IPOPT answers only requests outside the supported class
(threshold, ladder, non-X/Z rows); every relaxed status is a verdict
([mapping](reference/NUMERICAL_SOLVER.md#disk-relaxation)). Every repair-loop solve of a decision check, anchor leg or
finish stays relaxed, and the switch-tick climb compares relaxed objectives.

A point whose relaxed optimum leaves more than 10% of a jump tick's acceleration unused (`alarmTicks`) is alarmed.
A confirmation walk at the loop's end (`RepairLoop::walk`, `search/repair.cpp`) takes the accepted points of each
side family's kept switch timings (its 3 best, `kKept`) and visits them best first by `candidate_rank`: an alarmed
point is answered once on its own branch (`relaxed_dispatch` in `confirmed` mode), by
the [post-alarm pipeline](reference/NUMERICAL_SOLVER.md#post-alarm-pipeline) with `PostAlarm::pipeline` (the
default) or by IPOPT with `PostAlarm::ipopt`, and the answer must pass the same audit; any other point is accepted
as is. No answer (no pipeline answer, an IPOPT timeout or unknown) counts as infeasible. An answer that clips a face
is a hit point, as a relaxed point's clip is (`RepairLoop::examine`): the loop runs its repair node and walks again,
until a walk records no new hit point. Once one is confirmed, the walk stops at a relaxed point that ranks more than
`kCompetitiveGap` (0.3 blocks) below the best confirmed one (its relaxed point bounds its own confirmation, so it cannot
join the top points), or after 3 examined candidates (`kWalkLimit`).
With none confirmed it keeps walking, and if nothing confirms the check has no point: a decision check is
`oracle_rejected`, or `exhausted` when another branch failed differently, and both drop the branch. Walk-rejected
points are never held as alternatives, and confirmed ones are held with their confirmed point. A walk cut off by the budget leaves its candidate in flight, so a resume repeats only the walk (`work`:
`confirmations`, `confirmationIpoptCalls`, `confirmationTickSolves`, `materialGaps`). The anchor
`feasibilityPolicy` has one value, `numerical_oracle`: the numerical backend's infeasibility verdict (IPOPT
`Infeasible_Problem_Detected` or an infeasible disk relaxation) rejects the node.

Before the search commits to a relaxed witness, it re-solves it at full strength (`DfsSearch::frame_end`,
`search/dfs_search.cpp`): at the choose of every frame, after the chosen record passes its bounds and before an anchor
opens its child frame or a finish updates the incumbent. A final frame stays open after a choose and takes its next
finish, since a confirmed answer can fall below the next finish's relaxed value; a finish whose relaxed rank cannot
beat the incumbent is chosen without the solve, since its relaxed value bounds what the solve can reach. When the
run's budget ends inside a final frame, the frame confirms its best scored finish that can beat the incumbent
(falling back to the next) before the run returns; the rest of its queue waits for a resume. The re-solve repairs the
witness's own branch route through the repair loop with solve policy `numerical='full_strength'`,
`rankEqualCost=False` and oracle rejection, on a fresh work budget, so a geometry conflict on the exact trajectory is
repaired as in any solve: the tree starts at that branch, never draws the program's other route variants, and a hit's
node is the solve's generator's child. Each request is answered by `relaxed_dispatch` in `full_strength` mode
([frame-end re-solves](reference/NUMERICAL_SOLVER.md#frame-end-re-solves)): the relaxed point itself when it is
already full strength, else the post-alarm pipeline's full-strength answer, then one IPOPT polish from that answer's
exact facings, keeping the better. Without an answer or an infeasibility certificate, IPOPT starts from the relaxed facings turned by `ipopt_seed`. On
success the record's witness and child become the answer's (transition `frame_end_confirmed`), so an anchor's next
frame starts from the answer's end state; the child keeps the faces the witness's kept corners turn onto
([kept corners](design/AVOIDANCE_PASSAGES.md)), which the fixed branch does not name. On failure the record keeps `frameEnd` with `status='failed'`, the
transition `frame_end_rejected` is logged, and the frame takes its next option; a frame out of options backtracks as
usual. Each solve has no deadline: it runs past the run's deadline and outside its call budget, up to
`kFrameEndSeconds` (600 s), which only bounds a hung solve and which a
[work-only run](RUNBOOK.md#current-physical-anchor-solve-profile-and-resume) lifts. A cancellation during it leaves
the record untried, so a resume repeats it; a confirmed record is never solved again. Incumbents are only frame-end
answers, so the run publishes its incumbent as is, also when cancelled; with none, it publishes no route. `work`
counts `frameEnds`, `frameEndRejections` and `frameEndIpoptCalls` apart from the traversal's counters.

### Repair hit points

Every solve repairs the faces its branches hit in a [repair tree](design/AVOIDANCE_PASSAGES.md#the-repair-tree):
inside the solve, hit points that can still join the top points are expanded depth first and the others dropped
(`dropped`), and when no clean point exists the solve keeps expanding until one does or none is left. Nothing of a
solve's repair waits outside it: once the solve returns, a hit point is expanded (`repairState.hitPoints` with a
`serial`) or dropped, unless a budget or deadline cut the solve short, which leaves the rest pending for its resume.

A state with a running node or `expansionDue` is pending: a decision check is `suspended` (resumed exactly first), a
record is refined (`numerical_pending`), and outcome classification does not close the node. A decision check and a
leg handle the repair's runner-ups alike: its other top points (`node_alternatives`) stand beside the best at once, a
decision check's as solved programs of its [sibling group](#sibling-groups), a leg's as frame records of their own
(`variant_record`, transition `queued_alternative`, `variantOf` naming the original) that the frame takes in its
finish order once the original's subtree is done.

### Sibling groups

Siblings are programs with one `sibling_key`: the same inputs, contacts, cases and faces, differing only in variant rows
(rectangle, edge, corner, walk-off side), repair rows and facings. They can come from different decisions, themselves
siblings. The frontier takes the first waiting program with every other waiting sibling (`Frontier::take_group`;
siblings share their ticks and jumps, so only the queue's entries with those are searched) and checks them all before it expands any
(`check_member`): the program filter, a restored backward variant's screen, the node solve. Each feasible solve adds its
best point and its runner-ups to the group's solutions, the runner-ups with no check of their own. Held sides whose
forwards are solved without slack ([O12](design/ANCHOR_POLICY_DECISIONS.md#o12--other-sides-of-a-stepping-move-wait-for-the-forward-side))
join the open group. Then the group is ranked: the competitive solutions that end differently are kept, best first, and the others held behind
them ([O13](design/ANCHOR_POLICY_DECISIONS.md#o13--only-competitive-siblings-are-expanded)). Each kept one is expanded in
turn (`start_expansion`), after the program filter once more: an
arrival of the group may have latched a hard transfer it breaks. A held take-off search is taken alone. A program with
no node solve of its own (a turnaround's run tick) is expanded unsolved. A sibling that waits only after its group closed
(a restored backward variant, held sibling or slower run) forms a group with whatever siblings wait then.

The open group is saved with the frame's continuation (`group`: `members` still to check, `solutions`, `kept` still to
expand; the member being solved is `nodeInFlight`), since the frontier is built again after every arrival it yields. Each
of its programs counts as live work at its node, as in the queue.

## Tick policy, protections and examples

`T` is the absolute end input/state. J/R/A count only inputs since the current
required anchor: requested grounded impulse J, grounded nonjump R, otherwise A.
A named cancellation with a horizontal jump impulse still counts J. Airborne
jump presses do not become grounded J. Same-source hops do not reset the span.

| Mode | Ordering key | Protection against a strictly faster compatible peer |
| --- | --- | --- |
| Ordinary | `(T, -J, R, stable_id)` | **More J OR fewer R** |
| Turnaround | `(T, -J, A, stable_id)` | **More J OR fewer A** |

A queued program has no id in its key: ties keep the order they were added.

Raw extra A ordinarily, or extra R in turnaround, is not protection by itself.
Equal T stays live. Incompatible mode/incoming-frame/milestone/landing-phase
or missing required metadata prevents local deferral. Equal counts do not merge
physical schedules. The peer index stores count representatives; complete actual
programs and physical variants stay in their owning records.

| Example | T/J/R/A | Current outcome and reason |
| --- | --- | --- |
| Initial8: run8, transfer to B2 |17/1/8/8 | Earlier B2 arrival; can learn global B1→B2 hard latch. |
| Initial0: jump0 back to B1@12, jump12 to B2@21 |21/2/0/19 | Remains first-class: more J and fewer R than initial8. One source hop plus one transfer, not two transfer jumps. |
| Ordinary slower peer: baseline20/1/0/19 versus candidate21/1/0/20 |21/1/0/20 | Defer if otherwise compatible and hard: merely spending another air tick is not a momentum advantage under the selected rule. |
| Turn peer20/1/10/9 versus candidate21/1/12/8 |21/1/12/8 | Protect for fewer A. |
| Same turn peer versus candidate21/1/11/9 |21/1/11/9 | Unprotected: extra R alone does not improve J/A; eligible for recoverable deferral. |
| Grounded B3@38 with later hard spans bounded10+15+9 |Elapsed38, remaining≥34 | Finish≥72; exclude against validated67 even with more-J protection. |
| Optimistic finish equals best full finish |Any valid counts | Keep for potentially better terminal Z. |

The pure predicates live only in `search/comparison`.

## Flight bounds, guides and turn geometry

**Declared domain assumption:** hard transfers between anchors never involve
stepping. A completed transfer containing stepping cannot learn/satisfy the latch.
Closed or pending source-local preparation is not blanket-rejected. The latch is
solve-global and monotone, even if its certifying branch is later abandoned.

The derived whole-flight clocks on the stored Real11 heights are:

| Transfer | B1→B2 | B2→B3 | B3→B4 | B4→B5 | B5→B7 |
| --- | ---: | ---: | ---: | ---: | ---: |
| Ordinary inputs, including launch |9 |9 |10 |15 |9 |

These come from the existing scalar helper at the active threshold. Only potential
ceiling changes before ordinary arrival can shorten the conditional bound. Retained
or unknown shortening ceilings contribute zero. An applicable global hard latch
is required before using its duration. Completed transfers are left out. The current
one counts in full when the program stands at rest on its source, and adds nothing
otherwise. No additional route/NLP solve derives this table.

`H` uses full phase-correct landing-state covers and a shared displacement upper
bound, not point-to-point guide distances or one witness's velocity. Pre-contact
landing constraints may precede a horizontal move, so covers enclose that move.
`V` sums applicable remaining conditional flight minima. Use **max(H,V)**, not
H+V; horizontal and vertical motion share inputs. Guide-distance estimates are
diagnostic only. This is conditional pruning within the declared domain, not a
proof that stepping could never help in an arbitrary world.

Backward guide inference starts at the finite terminal objective edge, projects
each successor guide into the previous anchor's exposed landing cover, and uses
the original initial point at the start. Each node and leg solve aims from the program's
own end set toward the next anchor's guide set
([O3](design/ANCHOR_POLICY_DECISIONS.md#guide-recursion-and-objective)); the direction E→N
ranks a frame's arrivals. Guides are soft: no guide
waypoint equality, guide-based discrete progress pruning, slack score, or raw-cell
walk containment is imposed by current physical automatic search.

Preprocess turns exceeding110° using guide triples S/E/N. The approach-facing
physical edge, or its imaginary diagonal support line, is shifted0.3 blocks toward
the approach. At each decision a point belongs to that half-space or does not;
equality is turnaround. Applicable boundaries are local to their adjacent spans.
Freeze the resulting binary ordering mode for owned alternatives. Later full-history
re-solves may move the earlier point; log flips without silently changing queued
keys or adding a pose constraint. No mixed or uncertainty mode exists.

## Decisions, rationale and present scope

| Decision | Why it was requested | Implemented consequence / limit |
| --- | --- | --- |
| Ordered caller anchors; compare only at group ends/final | Decisions between anchors are coupled; optional intermediate landings should not become independent comparison rubrics. Congested anchors (Real11 B5–B7) need their neighbours decided together. | `AnchorAdapter` owns required milestones and searches each encounter group as one frame. Optional contacts remain internal decisions. With no supplied anchors, there is one open start→finish span. |
| Hard means one transfer, not one jump in the whole span | Chained source hops gain momentum; banning them would remove Real11's initial-0 T64 route. | Global topology latch, last-source-contact boundary, multiple setup hops preserved. |
| No stepping in hard transfer | User explicitly chose this assumption to make useful flight minima tractable. | Completed stepped transfers cannot latch; ceiling-aware bounds are conditional on that domain. |
| Protect more J or fewer R/A before slower-arrival deferral | A later intermediate arrival can lead to a better final finish. | Initial0 remains first-class after initial8 succeeds; raw extra air/run ticks alone do not protect. |
| Restore slower unprotected work only on actual feasibility fallback | Extra preparations should remain reconstructable without consuming routine improvement search after success. | Lossless saved alternatives, one-at-a-time restoration, scoped bypass and failed-edge cause. |
| One incumbent, lazy strict bound checks | Queue-wide rescans repeated unnecessary work and equality can improve Z. | Check new/selected candidates only; strict greater-than cutoff; no incumbent-triggered queue scan. |
| Shared model preparation | Identical screens/compiles were repeated. | `InteractionGate` owns preparation/coefficients/analyses; model-changing rows retain separate keys. A stepping case's lower landing and higher face are checked together for each choice (`choice_reachable`), then by its screen with the states before the move; there is no separate shared-rows check. |
| Feasibility never chooses | A first feasible alternative is an arbitrary choice; comparing alternatives needs their optimized objectives. | Anchor legs use `stopOnFeasible=False`, `rankEqualCost=True` with the switch-tick climb; decision checks use the same policy at their [decision objective](design/ANCHOR_POLICY_DECISIONS.md#o3--finite-extended-b7-backward-guides-and-onward-objectives), keep the best (every row its repair chose) and put up to two other top points beside it as solved programs of its [sibling group](#sibling-groups). No constant-zero default or slack proxy. |
| Exact-node queries at every meaningful decision | Reject a selected impossible action before extending it, with unambiguous ownership. | No raw-hold NLPs or separate ancestor tests. Cadence 2/4 is deferred (S5). |
| Binary spatial turnaround, observable | A single decision needs one clear priority; witness positions can change on later re-solves. | One 110° edge+margin classification, frozen key, distances/query/replay-flip records. Preliminary heuristic, not a completeness theorem. |
| No inter-block revisits yet | Cyclic histories enlarge the decision domain and need dedicated repeat-family design. | Departed-owner filter; same-owner hops remain. [Revisit plan](../research/design-plans/REVISIT_DISCOVERY_DEFERRED_PLAN.md) stays deferred. |
| Real physical B7 landing; minT then MAXZ | The task is landing on the actual block, not reaching a height or a fixed tick. | B7 extends to `[729,0,-1095,730,7,-1093]`; terminal guide `(729.5,7,-1092.7)` is not a player-center cap. |

## Implementation ownership and persistence

Paths are under `native/cpp/include/pkc` and `native/cpp/src`.

| Owner | Current responsibility |
| --- | --- |
| [`search/application`](../native/cpp/include/pkc/search/application.hpp), [`search/anchors/adapter`](../native/cpp/include/pkc/search/anchors/adapter.hpp) | Physical automatic dispatch, required-anchor frames, immutable stage objectives, continuous anchor DFS under the session budget. |
| [`search/anchors/policy`](../native/cpp/include/pkc/search/anchors/policy.hpp) | Face visits, required order/caps, source preparation versus hard transfer, encounter groups, guide plan, decision and onward objectives. |
| [`search/comparison`](../native/cpp/include/pkc/search/comparison.hpp) | Sole intermediate count/key, OR-protection, peer verdict and strict-incumbent predicate owner. |
| [`search/dfs`](../native/cpp/include/pkc/search/dfs.hpp), [`search/dfs_search`](../native/cpp/include/pkc/search/dfs_search.hpp) | Decision checks, traversal, validated peer index, the `minimumRunExclusions` table, selected-only checks and recovery. A contact on a face of several rectangles is one program per rectangle, its rows in the profile (generation's choice). Every landing, step and named case onto the goal block carries the goal block's exposed top itself; there is no separate goal-region item, so decision checks apply it too. |
| [`movement/generation`](../native/cpp/include/pkc/movement/generation.hpp), [`search/frontier`](../native/cpp/include/pkc/search/frontier.hpp), [`search/node`](../native/cpp/include/pkc/search/node.hpp) | Shared composition/assessment, owned endpoints, raw ordinals, queued nodes and `nodeInFlight`. At an ordinary decision the expansion withholds run-tick choices and `faster_takeoffs` adds each landing face's fewest-total transfer after the types finish; it computes every level before changing frontier state, so a deadline inside it redoes the step on resume. Its reserves are `alternatives` entries with a `watch` list and a `takeoffSearch` program, restored by [`Reserves`](../native/cpp/include/pkc/search/reserves.hpp) like held branch choices. A jump-now child landing back on the merged launch face that does not fit it (O11) is held in the expansion and, when it ends, reserved the same way, watching the decision's node (`kFrameStart` at the frame's initial program). A held entry comes back only once its node is exhausted: the search counts each of its unreleased slower runs as live work at the node that holds it (`frame_work`), so a pending reserve below a node keeps it waiting. Waiting entries are released by the `depth` of the decision they reserve for (deepest first), then with `backward` entries last, then in the queue's priority order, and a program `restore_alternatives` restores counts as alive for the entries after it in the same pass, so a decision's siblings come back one at a time. A backward variant (O10, `held_backward`) is reserved as soon as it is generated, watching the decision's node, without its creation screen; the take runs that screen (`screen_held`) after the take's policy check and before the completeness check, and a failure drops it like any dead child; a screened reserve restored into the frontier gets a node of its own under the node that reserved it. The held sides of a stepping move (`sideVariant`, O12) are held in the expansion (`sides`), reserved behind its queued forward nodes when it ends (`sideReserves`), and join their forwards' open [sibling group](#sibling-groups) once every forward is tight or failed, or else are held as one `alternatives` entry each (`behind`: the slack forwards; `watch`: those and the other top points of their solves). A held side or sibling counts as live work at its node until an arrival below a node it waits on is validated. |
| [`movement/transfer_table`](../native/cpp/include/pkc/movement/transfer_table.hpp) | Every way to leave a launch for another face, with airtimes, rows and one vertical trace per move; generation and the take-off search read it ([obstacle relevance](design/OBSTACLE_RELEVANCE.md#selected-shared-interface)). |
| [`reachability/service`](../native/cpp/include/pkc/reachability/service.hpp), [`coefficients`](../native/cpp/include/pkc/coefficients.hpp) | Session cache (512 entries) for preparations, coefficients, analyses and screens; approach reach queries; the whole-move reach check; one transfer table per launch, never evicted. |
| [`envelopes`](../native/cpp/include/pkc/envelopes.hpp), [`numerics/disk`](../native/cpp/include/pkc/numerics/disk.hpp) | Conservative phase envelopes and the disk-relaxation screen. |
| [`search/dfs_state`](../native/cpp/include/pkc/search/dfs_state.hpp) (`transfer_time_bounds`), [`search/bounds/remaining`](../native/cpp/include/pkc/search/bounds/remaining.hpp) | Conditional duration certificates, phase-correct state covers and H/V. |
| [`search/anchors/policy`](../native/cpp/include/pkc/search/anchors/policy.hpp), [`observability/turns`](../native/cpp/include/pkc/observability/turns.hpp) | Backward guide plan, onward objective, binary boundaries and compact reproducible diagnostics. |
| [`search/engine`](../native/cpp/include/pkc/search/engine.hpp), [`constraints/variants`](../native/cpp/include/pkc/constraints/variants.hpp), [`search/repair`](../native/cpp/include/pkc/search/repair.hpp) | Fixed model preparation, discrete physical alternatives, resumable repair, numerical dispatch and scene acceptance. |
| [`search/feasibility`](../native/cpp/include/pkc/search/feasibility.hpp), [`io/search_checkpoint`](../native/cpp/include/pkc/io/search_checkpoint.hpp), [`io/checkpoint_store`](../native/cpp/include/pkc/io/checkpoint_store.hpp) | Exact-model outcome and when a solve is due, all mutable aliases at dispatch, lossless manifest/SQLite persistence, isolated external decode. |
| [`numerics/solver`](../native/cpp/include/pkc/numerics/solver.hpp), [`search/ordered_route`](../native/cpp/include/pkc/search/ordered_route.hpp) | Seed check/worker lifecycle/scalar validation; terminal actualT/objective ranking stays distinct from intermediate J/R/A policy. |
| [`numerics/disk`](../native/cpp/include/pkc/numerics/disk.hpp) `relaxed_dispatch` | Relaxed candidate requests, their IPOPT fallbacks, and the frame-end `full_strength` answers. |

A feasible node keeps only its repair's log (the whole repair in a debug run), a rejected one its repair in its
program, and a rejected confirmation's point is kept nowhere; with `pkc_solve --debug`
each repair's solves, confirmations, climb steps, walks and decision points are written as
[debug events](design/SEARCH_RECORDS.md#debug-events).

The search's checkpoint context fingerprints its policies, the DFS `numericalBackend`, the solve policy's
`numerical` field and the constraint generation policy; matching schema numbers alone do not make an older checkpoint
compatible, and a checkpoint from another policy is refused ([checkpoint storage](CHECKPOINT_STORAGE.md)).

The anchor search is `search_goals` (`search/dfs_search.hpp`) over the typed state of `search/dfs_state.hpp`: frames,
scoring, selection, refinement, recovery, windows, latches and frame-end re-solves, each frame's movement frontier
(`search/frontier.hpp`) and its decision checks, and the anchor adapter's stage views, discovery, advance and candidate
checks (`search/anchors/adapter.hpp`). The solve entry (`search/application.hpp`)
builds the roots, context, resume checks and gate, and keeps the result. Each publish hands the saver a frozen
snapshot that names the paths of the repair it patches ([checkpoint storage](CHECKPOINT_STORAGE.md)). The frontier
expands each decision one movement type at a time (`search/node.hpp`): generation, composition (which names a goal
arrival's support), the frame's screen and eligibility (incumbent, hard-latch and run bounds, program screen, caps,
anchor audit), acceptance and linking run in one call, with an ordinary decision's landing faces and launch-face
hops' natural fit (O11), and the frontier applies its queued and held children, exclusions, take-off records and DFS
state changes in proposal order. The take-off search after the types (and each held take-off search) commits its
exclusions, queues its children and holds each face's reserved next total as an alternative. Nothing is kept between
a decision's take-off searches: a restored reserve makes its run-tick bases and moves again from its decision.
A batch stops where a ready program would be emitted and commits nothing when the budget stops it, so a resumed
expansion redoes it from the saved cursor.
Each decision check (`evaluate_node`, `search/dfs.hpp`) runs once the gate has prepared the route (a route with wall
hits or ladder events throws): its node solve (`search/engine.hpp`: identity, constraint
generator, repair loop, outcome), the branch program it commits and the alternatives it holds. The gate's analysis
and the relaxed dispatch (its post-alarm pipeline, frame-end answers and IPOPT solves) run on the
interaction gate (`reachability/service.hpp`, `numerics/disk.hpp`, `numerics/post_alarm.hpp`, `numerics/solver.hpp`);
the check records into the search's node table, checkpoint progress and observations. The anchor-leg and finish
solves run the same way after the gate's preparation of the leg's scene (`DfsSearch::evaluate_leg`), with the
constraint generator (`constraints/variants.hpp`) and repair loop (`search/repair.hpp`).

The movement continuation also keeps what the [solve report](RESULTS_AND_DEBUGGING.md#solve-reports)
needs for its search tree; no search decision reads it. Each exclusion (a screen's proof or a
search-policy rejection of a generated child) names the decision node whose expansion
generated it. A feasible node's saved entry keeps its repair's log beside the committed
program, which drops it; a later visit reuses the committed program.
