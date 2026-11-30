# Anchor search: combinations, pruning and IPOPT dispatch

Avoidance follow-up: [geometry-driven phase covers](design/AVOIDANCE_PASSAGES.md)
replace full-horizon permutations and local repair/passage caps, carrying tightened
bounds into downstream generation. Constraint policy23/state11 and repair assembly14
are current. The measured source-era tables below retain their original settings;
[replacement evidence](../research/geometry-passages/README.md) records the new run.

Runtime described: `perf/early-passage-screen` at `7e4d85d4`; measured tables keep their source revisions. This is the current execution reference
for physical required-anchor search. The [detailed implementation record](design/HARD_JUMP_TICK_PRUNING_AND_REACHABILITY_PLAN.md)
contains the design/caller migration; [measured evidence](../research/hard-jump-comparisons/README.md)
contains source hashes, fixtures and validation.

## What constitutes a candidate

A **program** fixes input counts, requested jumps, scalar vertical/contact history,
physical choices and owned constraint rows. Its horizontal facings remain continuous
variables. A **proposal** appends a movement choice. A **constraint variant** chooses
concrete obstacle-side/contact/tick rows for that program. One program can produce
several variants and numerical calls. Neither is the same unit as a spatial route.

A frame searches one [encounter group](design/ANCHOR_POLICY_DECISIONS.md#o8--encounter-groups):
consecutive anchor pairs S→E (start/finish supports are implicit anchors) whose
encounters touch. All choices within the group are coupled, and anchors inside it
stay required and ordered, but alternatives are compared (anchor query, best kept,
fallbacks, peer deferral) only at the group's end. A one-pair group is today's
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
| `run(r) → jump → E` | At a turnaround decision, run ticks compose one input at a time; the launch/landing clock comes from scalar physics. Different run placements remain different histories. At an ordinary decision only the [minimum run ticks for an advantageous jump](design/ANCHOR_POLICY_DECISIONS.md#o9--minimum-run-ticks-for-advantageous-jumps) are generated: candidates faster than the decision's fastest jump-now landing, cheapest first, with reserves for the next run count, beaten candidates and a widened bound. | Initial-jump domain, resource caps, required order, physical screens, current hard policy, strict optimistic finish bound; at a hard arrival, protected peer comparison. | An eligible selected anchor arrival is evaluated. Raw run-tick construction does not independently request an NLP. |
| `jump → S → jump → E` | A source setup hop followed by one transfer. Setup impulses remain in the span's J count. | Same tests; more J or fewer R/A can protect the later arrival from peer deferral. | Selected completed setup hop gets a node feasibility query at cadence1; eligible arrival gets its anchor query. |
| `S → S → S → E`, including runs before/between hops | Multiple current-owner setup hops, before or after hard latching; bounded by existing caps. | Never banned merely for having multiple span jumps. A late optimistic full finish can still exclude it. | Selected meaningful nodes and eligible anchor arrivals, not every generated sibling. |
| `S → C → E` through a new optional support | Optional acyclic support contacts within an unlatched span. Required anchors still stay ordered. | Owner/order/reachability checks. After S→E latches hard, an intermediate support is outside that transfer domain. | Only surviving selected nodes/arrivals. A latch-excluded topology does not get a recovery NLP. |
| `S → air → E` or run-off/continuation | Normal free movement from the actual scalar boundary; grounded approaches consider jump and nonjump outcomes (at an ordinary decision a nonjump outcome is a run tick, generated only as a minimum for an advantageous jump), airborne ones do not invent grounded impulses. | Scalar landing clock, supports and reachability. A completed hard transfer must have exactly one transfer jump, so pure run-off cannot satisfy it. | Eligible selected meaningful landing/contact or anchor query; no per-air-input NLP. |
| Named stepping: normal step, slab boost, corner cancel, blip/up/corner variants | Existing case builders fix the contact outcome and corresponding physical rows; enabled cases depend on scene/generator settings. | Cheap height/owner checks, shared approach reachability, then the common joint outcome before side/corner fan-out where applicable. Unknown named probe heights retain coverage. | Surviving selected cases can reach numerical evaluation in generic/unlatched movement or permitted source preparation. Completed stepped transfers cannot establish/satisfy a hard latch. |
| Lower/higher blip pair with 8 wall choices or 4 corner choices | First build one shared scalar outcome per case and test its jointly required contacts/rows. | If the conjunction is ruled out, build no side variants for that case. B3@28 rejects both common outcomes before the old8+4 fan-out. | No worker for a rejected common outcome. Surviving variants still require fixed-model screening/selection. |
| Ceiling clip or launch grind | Existing ceiling family when enabled; fixed contact/case history. | Shared eligibility and scene checks. A possible/unknown shortening ceiling disables the ordinary-flight contribution for that transfer. | Eligible selected choices can reach a worker. The maintained Real11 case enables normal, stepping and ceiling movement. |
| Go left/right around an obstacle; different phase timings | `constraints/encounters.py` prepares one phase cover per box encounter and landing segment; `ConstraintVariants` conditions later domains on earlier rows. An obstacle gets items only once a solve hits it ([conflict-driven](design/AVOIDANCE_PASSAGES.md#conflict-driven-obstacles-in-anchor-search)); legacy collision repair uses the same builder. | Scoped relevance removes absent unwanted contacts; canonicalization merges identical effective models; new rows get new reachability checks. | A surviving concrete variant may produce a numerical call. No discrete side/corner variable is left for IPOPT to select. |
| Compound choice arriving at E before an unused tail ends | Derive the actual owned E prefix, with only its committed rows/events and its own T/J/R/A. | Check owned prefix separately. Rejection of an unused extension is scoped to the extension. | Valid owned arrival remains eligible; an impossible tail does not force its rejection. Legacy fixed-checkpoint controls retain their full-first checks. |
| `S → C → S`, or revisiting a departed face | Not generated in the current physical-anchor domain. Visits name merged top faces, so patches and flush blocks of one face are one visit. | Departed-face filter plus emitted-program audit. Repeated required anchors are also unsupported. | No. Current-face `S→S` hops are different and remain legal. |
| Arbitrary intentional wall-hit combinations | Deferred feature; named cases can still carry their required finite contact. | No new intentional-hit generator in this feature. | Not an additional search family. |
| First jump at9/10/11 rather than0/8 | The maintained Real11 case has no whitelist; archived controls retain `[0,8]`. | Shared physical screening, hard-anchor peer deferral and strict finish bounds choose work. Explicit `initialJumpInputs` remains available for controlled experiments. | In the unrestricted control, first0/8 were queried;9–12 arrivals were recoverably deferred before numerical work. See [audit](DECISIONS_AND_PLANS.md). |

Ordinary landing durations are not independent air-tick permutations. The model
finds the descending support-height crossing, then choices compose that history.
Different source preparations change the launch time/momentum; they do not shorten
a no-stepping/no-shortening-ceiling flight between fixed heights.

## The dispatch pipeline: what “pruned” actually means

| Boundary | Decision and evidence | Fate of the work | IPOPT worker at this boundary? |
| --- | --- | --- | --- |
| Domain / ownership | Enabled movement types, requested caps, initial-jump domain, required order, departed faces, learned hard structure. | Outside-domain proposals are excluded. Caps are limits, not physical-impossibility proofs. | No. |
| Early producer prerequisite | Shared `InteractionGate` approach and common-case checks. Required conjunction absent means reject that proposal; unwanted contact absent means omit its avoidance alternatives. Top and underside contacts are checked per rectangle, so an unreachable rectangle is never a walk decision. | Retain unknowns; budget/timeout does not become absence. | No; coefficient compilation and interval/disk-relaxation work are analytical preparation. |
| Composition / owned projection | Compose once at stable raw ordinal; identify first actual owned anchor arrival; preserve row/event ownership. | Keep owned model independently of unused-tail evidence. Persist projection flag/cursor across JSON resume. | No. |
| Fixed-model screen | Scalar validity, initial-floor guard, required-event envelopes, propagated reach/travel bounds and disk-relaxation exclusion. Accumulated obstacle rows are screened before downstream generation and again when more rows are added. | Reject only the checked proposal/model. Changed rows/projections need their own analysis; separate passes do not establish joint feasibility. | No. The disk relaxation is not the full-strength problem. |
| Global finish bound | Compare current `T + max(H,V)` with the one best validated full finish. | Exclude only if strictly greater; equality remains eligible. No queue-wide bound refresh. This overrides local count protection. | No. |
| Final-frame best finish | In the final frame, the earliest arrival among its scored finishes that are not excluded and did not fail their frame-end re-solve (`best_arrival`). | A node whose elapsed ticks are at least that arrival is a restorable reserve (`frame_best_reached`), not solved; no count protection, ticks are the objective (user, 2026-11-24). Anchor frames keep the guarded peer deferral. | No. |
| Local hard-arrival peer comparison | One compatible validated peer must be strictly earlier, with no more-J or lower-cost protection for the candidate. | **Recoverably defer**, retaining exact program/ownership/proof. Open prefixes and unlatched spans are not suppressed by this arrival rule. | No. |
| Queue selection | A frame scores its whole queue in shared ordinary/turn priority order: every arrival its generator yields, every interrupted solve refined, until the generator is exhausted. Only then does it choose, by fewest ticks and then best objective (the guide objective at an anchor, `candidate_rank`), lazily rechecking the chosen record against current peers/incumbent (user, 2026-11-23). Reserved work (deferred slower run-tick arrivals, held alternatives) is not part of the queue. | Descend via DFS; unchosen arrivals stay for the frame's later chooses. Priority alone is not a deferral proof. | No. |
| Selected meaningful internal decision | Default cadence1 since last solved completed movement decision; retain prior contacts/anchors but omit the pending end-anchor predicate. | Evaluate exact node from original state. Reuse saved exact feasible/rejected node result where applicable; unknown work remains saved. | Possibly. Eligible solve preparation can still screen/block before a wrapper call. |
| Required anchor arrival | Query the actual achieved anchor clock, regardless of cadence. | Optimize the onward guide objective over the alternatives the switch-tick climb visits, keep the best and up to two close fallbacks; physical validation; validated arrival can learn hard topology and become peer evidence. | Yes for every visited alternative; screens and caps can still prevent a call. |
| Final physical landing | Optimize configured terminal objective at fixed candidate T; outer search compares actual T first, then terminal objective. | Update the single validated incumbent with the finish's frame-end answer (below). There is no fixed64 target and no maximum-Z-at64 task. | Normally for surviving terminal variants: `stopOnFeasible=False`, so a feasible seed does not replace optimization. Caps/screens may prevent a call. |
| Rejected / suspended result | Distinguish exact operational oracle rejection, exhausted repair catalogue, budget-interrupted work and feasible evidence. An unresolved branch (uncertain step/grind geometry, a geometry error, a solver error, or a solve ending without a verdict) is infeasible: never retried, logged in `repairState.unresolved` with its `cause` (user, 2026-11-23). A deadline or cancellation instead leaves the branch in flight, and a resume repeats it. A constraint generator exhausted before emitting any numerical branch is also exhausted when no pending/in-flight repair remains. An alternative whose every attempt the pre-solve check on its compiled problem blocked keeps those certificates and is `proven`; with oracle rejection a node closes when each alternative is oracle-rejected, proven or unresolved. | Only the exact solved model receives its rejection. Empty-domain exhaustion backtracks its node without inventing an IPOPT rejection. A failed child never invalidates an unqueried ancestor. | No additional ancestor-probing pass. |
| Feasibility recovery | A failure at any point of what the frame chose (its frame-end re-solve, or a later frame that closes without a validated finish, whatever the reason) plus drained runnable first-class work in its owning context; a validated finish never reopens reserved work (user, 2026-11-24). | First restore the next fallback of a failed record (`failedCandidates`, in failure order, transition `restore_alternative`); only when none remains restore one eligible reserve with frame-scoped bypass: a saved slower run-tick alternative, or a final-frame reserve once it can beat the frame's best live finish. Skip globally excluded alternatives; reuse matching saved witness when available. Keep all hard/cap/order limits. | Only if restored work needs a query; not automatically on every restoration. |

A **candidate evaluation**, **solver wrapper invocation** and **worker launch** are
three counts. One evaluation can enumerate several fixed variants, be screened,
or reuse work. In early-stop mode a validated feasible yaw seed can return from
the wrapper without IPOPT. Worker feasibility still needs the recorded vertical,
scene and scope checks before anchor/terminal acceptance.

### Numerical backend and frame-end re-solves

Automatic discovery (`search_event_routes`) runs with solve policy
`numerical='relaxed_pipeline'` (`'relaxed'` with `post_alarm='ipopt'`); every other entrypoint keeps `'ipopt'`. The backend is in
the solve policy, the repair context and the DFS context, so no state resumes
across backends. A relaxed evaluation hands `find_route` a
[`RelaxedDispatch`](../native/cpp/include/pkc/numerics/disk.hpp), which answers each
candidate request with the Clarabel disk relaxation: a feasible point becomes a
candidate tagged `model='relaxed_disk'` with its acceleration `controls` and is
checked, repaired, ranked and adopted exactly like an IPOPT candidate; a
relaxation-infeasible request counts as oracle-rejected (`termination
'disk_finished'`, Clarabel status in `workerStatus`), as does a relaxed point the
scalar validator rejects (`termination 'disk_rejected'`). IPOPT answers, with stock
semantics, only requests outside the supported class (threshold, ladder, non-X/Z
rows); every other Clarabel status is a verdict ([mapping](reference/NUMERICAL_SOLVER.md#disk-relaxation)). Every repair-loop solve of a
decision check, anchor leg or finish stays relaxed, and the switch-tick climb
compares relaxed objectives. When the loop ends, a confirmation walk
(`search/repair.py` `walk`) takes each side family's best accepted point plus a
second one with the same ticks within `FALLBACK_GAP` (0.3 blocks), and visits them
best first by `candidate_rank`. A point whose relaxed optimum leaves more than 10%
of a jump tick's acceleration unused (`alarmTicks`) is re-solved once by IPOPT on
its own branch (`RelaxedDispatch.confirmed`), and that point must pass the same
audit; any other point is accepted as is. An IPOPT timeout or unknown counts as
infeasible. The walk stops when its best confirmed point ranks at least as well as
the next relaxed one, which bounds its own branch, or after 3 examined candidates
once one is confirmed. With none confirmed it keeps walking, and if nothing
confirms the check has no point: a decision check is `oracle_rejected`, or
`exhausted` when another branch failed differently, and both drop the branch.
Walk-rejected points are never held as alternatives, and confirmed ones are held
with their IPOPT point. A walk cut off by the budget leaves its candidate in
flight, so a resume repeats only the walk (`work`: `confirmations`,
`confirmationIpoptCalls`, `confirmationClarabelSolves`, `materialGaps`). The
`find_checkpoint_route` setting `post_alarm` answers those alarms with
the [post-alarm pipeline](reference/NUMERICAL_SOLVER.md#post-alarm-pipeline)
by default, `'ipopt'` with the IPOPT confirmation above (solve policy `numerical: relaxed_pipeline`, recorded in the run and DFS
identities, so neither value resumes the other's state); its answer is always
a full-strength physical point. The anchor `feasibilityPolicy` has one value,
`numerical_oracle`: the numerical backend's infeasibility verdict (IPOPT
`Infeasible_Problem_Detected` or a Clarabel infeasible status) rejects the node.

Before the search commits to a relaxed witness, it re-solves it at full strength
(`frame_end` in `search/dfs.py`, user, 2026-11-23): at the choose of every frame,
after the chosen record passes its bounds and before an anchor opens its child
frame or a finish updates the incumbent. A final frame stays open after a choose
and takes its next finish, since a confirmed answer can fall below the next
finish's relaxed value; a finish whose relaxed rank cannot beat the incumbent is
chosen without the solve, since its relaxed value bounds what the solve can
reach. When the run's budget ends inside a final frame, the frame confirms its
best scored finish that can beat the incumbent (falling back to the next) before
the run returns; the rest of its queue waits for a resume. The re-solve repairs the witness's own branch route
through the repair loop with solve policy `numerical='full_strength'`,
`rankEqualCost=False` and oracle rejection, so a geometry conflict on the exact
trajectory is repaired by the usual avoidance sources. Each request is answered
by [`RelaxedDispatch.full_strength`](reference/NUMERICAL_SOLVER.md#frame-end-re-solves):
the relaxed point itself when it is already full strength, else the post-alarm
pipeline's full-strength answer, then one IPOPT polish from that answer's exact
facings, keeping the better. Without an answer, IPOPT starts from the relaxed
facings turned by `ipopt_seed`. On success the record's witness and child become
the answer's (transition `frame_end_confirmed`), so an anchor's next frame starts
from the answer's end state. On failure the record keeps `frameEnd` with
`status='failed'`, the transition `frame_end_rejected` is logged, and the frame
takes its next option; a frame out of options backtracks as usual. Each solve
has no deadline: it runs past the run's deadline and outside its call budget, up
to `FRAME_END_SECONDS` (600 s), which only bounds a hung solve and which a
[work-only run](RUNBOOK.md#current-physical-anchor-solve-profile-and-resume) lifts. A cancellation
during it leaves the record untried, so a resume repeats it; a confirmed record
is never solved again. Incumbents are only frame-end answers, so the run
publishes its incumbent as is, also when cancelled; with none, it publishes no
route. `work` counts `frameEnds`, `frameEndRejections` and `frameEndIpoptCalls`
apart from the traversal's counters. IPOPT-backend searches keep their
witnesses. The native loop (`search/dfs_search.hpp`) re-solves at the same
points through `DfsSearch::frame_end`, its leg solve on a fresh work budget.

## Tick policy, protections and examples

`T` is the absolute end input/state. J/R/A count only inputs since the current
required anchor: requested grounded impulse J, grounded nonjump R, otherwise A.
A named cancellation with a horizontal jump impulse still counts J. Airborne
jump presses do not become grounded J. Same-source hops do not reset the span.

| Mode | Ordering key | Protection against a strictly faster compatible peer |
| --- | --- | --- |
| Ordinary | `(T, -J, R, stable_id)` | **More J OR fewer R** |
| Turnaround | `(T, -J, A, stable_id)` | **More J OR fewer A** |

Raw extra A ordinarily, or extra R in turnaround, is not protection by itself.
Equal T stays live. Incompatible mode/incoming-frame/scope/milestone/landing-phase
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

The pure predicates live only in `search.comparison`.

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
is required before using its duration. Remove completed transfers, subtract paid
ordinary airborne launch age, and omit unsupported/noncanonical current-boundary
contributions. No additional route/NLP solve derives this table.

`H` uses full phase-correct landing-state covers and a shared displacement upper
bound, not point-to-point guide distances or one witness's velocity. Pre-contact
landing constraints may precede a horizontal move, so covers enclose that move.
`V` sums applicable remaining conditional flight minima. Use **max(H,V)**, not
H+V; horizontal and vertical motion share inputs. Guide-distance estimates are
diagnostic only. This is conditional pruning within the declared domain, not a
proof that stepping could never help in an arbitrary world.

Backward guide inference starts at the finite terminal objective edge, projects
each successor guide into the previous anchor's exposed landing cover, and uses
the original initial point at the start. At E, the intermediate continuous objective
aims onward toward N via the horizontal direction E→N. Guides are soft: no guide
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
| Hard means one transfer, not one jump in the whole span | Chained source hops gain momentum; banning them incorrectly removed the initial0 T64 route. | Global topology latch, last-source-contact boundary, multiple setup hops preserved. |
| No stepping in hard transfer | User explicitly chose this assumption to make useful flight minima tractable. | Hard policy4 excludes completed stepped transfers; ceiling-aware bounds are conditional on that domain. |
| Protect more J or fewer R/A before slower-arrival deferral | A later intermediate arrival can lead to a better final finish. | Initial0 remains first-class after initial8 succeeds; raw extra air/run ticks alone do not protect. |
| Restore slower unprotected work only on actual feasibility fallback | Extra preparations should remain reconstructable without consuming routine improvement search after success. | Lossless saved alternatives, one-at-a-time restoration, scoped bypass and failed-edge cause. |
| One incumbent, lazy strict bound checks | Queue-wide rescans repeated unnecessary work and equality can improve Z. | Check new/selected candidates only; strict greater-than cutoff; no incumbent-triggered queue scan. |
| Shared prerequisite/model preparation | Independent lower/higher tests allowed jointly impossible stepping cases to fan out; identical screens/compiles were repeated. | `InteractionGate` owns preparation/coefficients/analyses; common-case check precedes fan-out; model-changing rows retain separate keys. |
| Feasibility never chooses | A first feasible alternative is an arbitrary choice; comparing alternatives needs their optimized objectives. | Anchor legs use `stopOnFeasible=False`, `rankEqualCost=True` with the switch-tick climb; decision checks use the same policy at their [decision objective](design/ANCHOR_POLICY_DECISIONS.md#o3--finite-extended-b7-backward-guides-and-onward-objectives), keep the best as an intermediate choice for the branch (the exact rows of every stretch settled at the node; the open stretch's rows go), and hold the other choices' best points and close timings, restored one at a time when the branch below the node dies. No constant-zero default or slack proxy. |
| Normal exact-node queries at cadence1 | Reject a selected impossible action before extending it, with unambiguous ownership. | No raw-hold NLPs or separate ancestor tests. Cadence2/4 remains a future measured tradeoff. |
| Binary spatial turnaround, observable | A single decision needs one clear priority; witness positions can change on later re-solves. | One110° edge+margin classification, frozen key, distances/query/replay-flip records. Preliminary heuristic, not a completeness theorem. |
| No inter-block revisits yet | Cyclic histories enlarge the decision domain and need dedicated repeat-family design. | Departed-owner filter; same-owner hops remain. [Revisit plan](design/REVISIT_DISCOVERY_DEFERRED_PLAN.md) stays deferred. |
| Real physical B7 landing; minT then MAXZ | The old unbounded +Z/fixed64 proxy did not express the intended task. | B7 extends to `[729,0,-1095,730,7,-1093]`; terminal guide `(729.5,7,-1093)` is not a player-center cap. |

## Implementation ownership and persistence

| Owner | Current responsibility |
| --- | --- |
| [`event_search`](../native/cpp/include/pkc/search/application.hpp), [`anchor_adapter`](../native/cpp/include/pkc/search/anchors/adapter.hpp) | Physical automatic dispatch, required-anchor frames, immutable stage objectives, continuous anchor DFS under the session budget. |
| [`anchor_policy`](../native/cpp/include/pkc/search/anchors/policy.hpp) | Owner visits, required order/caps, source preparation versus hard transfer, encounter groups; hard policy4, search policy6. |
| [`search.comparison`](../native/cpp/include/pkc/search/comparison.hpp) | Sole intermediate count/key, OR-protection, peer verdict and strict-incumbent predicate owner; comparison policy1. |
| [`depth_first`](../native/cpp/include/pkc/search/dfs.hpp), [`search.deferrals`](../native/cpp/include/pkc/search/comparison.hpp) | Traversal, validated peer index, single `minimumRunExclusions` compatibility table, selected-only checks and recovery. Generator contexts set `regionItems`, so a contact on a face of several rectangles keeps the rectangle open as a `regionChoices` entry; a kept leg closes the entries it solved (their rows become retained constraints), a decision check closes the entries it commits (siblings take the other rectangles), and a restored fallback keeps its own rectangle. The run-tick deferral (`compat/minimum_runs`, policy3) never defers across an open entry in the ground hold and keys entries after takeoff into the pattern. Every landing, step and named case onto the goal block carries the goal block's exposed top itself; there is no separate goal-region item, so decision checks apply it too. |
| [`movement.generation`](../native/cpp/include/pkc/movement/generation.hpp), [`search.frontier`](../native/cpp/include/pkc/search/frontier.hpp) | Shared composition/assessment, owned endpoints, raw ordinals, projected flag, queued nodes and `nodeInFlight`. At an ordinary decision the expansion withholds run-tick choices and `minimum_runs` adds the minimum run ticks per advantageous-jump target after the types finish; it computes every level before changing frontier state, so a deadline inside it redoes the step on resume. Its reserves are `alternatives` entries with a `watch` list and a `minimumRunSearch` program, restored by `restore_alternatives` like held branch choices. A jump-now child landing back on the merged launch face (`run_policy['back']`) that does not fit it (`run_policy['fits']`, O11) is held in the expansion and, when it ends, reserved the same way, watching the decision's node (`FRAME_START` at the frame's initial program). A held entry comes back only once its node is exhausted: the search passes its unreleased reserves and fallbacks to `restore_alternatives` as live markers at the node that holds them (`live_programs`), so a pending reserve below a node keeps it waiting (user, 2026-11-24). Waiting entries are released in the queue's priority order, and a program `restore_alternatives` restores counts as alive for the entries after it in the same pass; a screened reserve restored into the frontier gets a node of its own under the node that reserved it. The non-forward sides of a step or slab boost (`sideVariant`, O12) are held in the expansion (`sides`), reserved behind its queued forward nodes when it ends (`sideReserves`), and queued once every forward is tight or failed, or else held as one `alternatives` entry each (`side`, watching the slack forwards and their node alternatives); a held side counts as alive in `restore_alternatives`. |
| [`reachability.service`](../native/cpp/include/pkc/reachability/service.hpp), [`bridge.compiler`](../native/cpp/include/pkc/coefficients.hpp) | Disposable bounded session cache for preparation, canonical coefficient payloads, exact envelopes/screens and common-case eligibility; proof policy 3. |
| [`reachability.intervals`](../native/cpp/include/pkc/envelopes.hpp), [`numerics.disk`](../native/cpp/include/pkc/numerics/disk.hpp) | Conservative phase envelopes and the disk-relaxation screen; named internal probe uncertainty retained. |
| [`transfer_time_bounds`](../native/cpp/include/pkc/search/application.hpp), [`anchor_time_bound`](../native/cpp/include/pkc/search/bounds/remaining.hpp) | Conditional duration certificates, phase-correct state covers, H/V and paid-input residuals; transfer-bound policy1. |
| [`anchor_guides`](../native/cpp/include/pkc/search/anchors/policy.hpp), [`observability.turns`](../native/cpp/include/pkc/observability/turns.hpp) | Backward guide plan version2, onward objective, binary boundaries and compact reproducible diagnostics. |
| [`checkpoint_search`](../native/cpp/include/pkc/search/engine.hpp), [`constraints.variants`](../native/cpp/include/pkc/constraints/variants.hpp), [`search.repair`](../native/cpp/include/pkc/search/repair.hpp) | Fixed scoped model preparation, discrete physical alternatives, resumable repair, numerical dispatch and scene acceptance. |
| [`node_feasibility`](../native/cpp/include/pkc/search/feasibility.hpp), [`checkpoint_persistence`](../native/cpp/include/pkc/io/search_checkpoint.hpp), [`io.checkpoint_store`](../native/cpp/include/pkc/io/checkpoint_store.hpp) | Exact-model outcome/cadence, all mutable aliases at dispatch, lossless manifest/SQLite persistence, isolated external decode. |
| [`numerics.solver`](../native/cpp/include/pkc/numerics/solver.hpp), [`search.ranking`](../native/cpp/include/pkc/search/ordered_route.hpp) | Seed check/worker lifecycle/scalar validation; terminal actualT/objective ranking stays distinct from intermediate J/R/A policy. |
| [`numerics.disk`](../native/cpp/include/pkc/numerics/disk.hpp) `RelaxedDispatch` | Relaxed candidate requests, their IPOPT fallbacks, and the frame-end `full_strength` answers `search_goals` asks for. |

Physical automatic continuation is outer schema2 / DFS8 / movement context4 /
repair assembly14. Hard3/search5/comparison1/guide2/proposal1 semantics, event
constraint policy15 and numerical policy1, the DFS `numericalBackend`, the solve
policy's `numerical` field, reachability proof policy3 and constraint generation
policy14 participate in the relevant context fingerprints. Matching schema numbers alone do not make
an older checkpoint compatible. Old wrong-policy exact continuations reject;
checkpoint storage format stays version1. Never redirect work to an old checkout
because a source-era handoff contains its absolute path.

Under `PKC_NATIVE_CORE`, an anchor search whose gate has a native core and whose program filter is at most an initial
jump domain runs `search_goals` natively (`search/dfs_search.hpp`) over the typed state of `search/dfs_state.hpp`: frames,
scoring, selection, refinement, recovery, windows, latches and finalization, each frame's movement frontier
(`search/frontier.hpp`) and its decision checks, and the anchor adapter's stage views, discovery, advance and candidate
checks (`search/anchors/adapter.hpp`, on `spatial/event_routes.hpp`; its counts join the Python adapter's summary).
Python keeps the preamble (roots, context, resume checks, the gate) and the result, and serves gate preparations, the
Python parts of the solve services and the work budget through hooks. Each publish hands `on_progress` a frozen snapshot, read field by field (`to_python()` builds the
whole dict); the checkpoint store encodes it natively and it names the paths of the repair the saver patches
([checkpoint storage](CHECKPOINT_STORAGE.md)). The frontier expands each decision one movement type at a time
natively (`search/node.hpp`): generation,
composition, owned-endpoint projection, the frame's screen and eligibility (incumbent, hard-latch and run bounds,
viability, program screen, caps, anchor audit), acceptance and linking run in one call, with an ordinary decision's
landings, same-face fit and advantageous targets, and the frontier applies its queued and held children, exclusions,
minimum-run records and DFS state changes in proposal order. The minimum-run search after the types (and each held
minimum-run search) also runs natively; the frontier commits its exclusions, queues its children and holds its
reserved run counts as alternatives in the same order as the Python search. A batch stops where the Python loop would emit a ready program and commits nothing when the budget stops it,
so a resumed expansion redoes it from the saved cursor. Each decision check (`dfs.evaluate_node`) runs natively
(`search/dfs.hpp`) once the gate has prepared the route (a route with wall hits or ladder events throws): its node solve
(`search/engine.hpp`: scope, floor checks, identity, constraint generator, repair loop, outcome), the branch program it
commits and the alternatives it holds. The gate's analysis and face tables and the relaxed dispatch (its post-alarm
pipeline, frame-end answers and IPOPT solves) run on the gate's native core (`reachability/service.hpp`,
`numerics/disk.hpp`, `numerics/post_alarm.hpp`, `numerics/solver.hpp`); the
compiler and the work budget stay Python callbacks (and, in the Python loop, the adapter's candidate check), and the
check records into
the search's node table, checkpoint progress and observations through callbacks. The native search's anchor-leg and
finish solves run the same way after the gate's preparation of the leg's scene (`DfsSearch::evaluate_leg`);
`search/engine.evaluate_program` solves the routes they leave to Python, on the frame's Python stage view. There, and in the
Python loop, it runs its constraint generator and repair loop natively (`constraints/variants.hpp`,
`search/repair.hpp`) for the same routes; the loop calls the compiler, the numerical solve, the candidate filter, the
work budget and the progress callback in Python and returns the Python result and repair state.

The movement continuation also keeps what the [solve report](RESULTS_AND_DEBUGGING.md#solve-reports)
needs for its search tree; no search decision reads it. Each exclusion (a screen's proof or a
search-policy rejection of a generated child) names the decision node whose expansion
generated it. A feasible node's saved entry keeps its repair state beside the committed
program, which drops it; a later visit reuses the committed program.

## Real11 domain and work measured at `dd738c98`

The [fixture](../research/anchor-feasibility/real11-anchors.json) declares
B2/B3/B4/B5 anchors, normal+stepping generators, horizon200,
64 total/per-jump run cap, 2,048 prefix cap, 32 contact branches, 128 passage
candidates, cadence1, 2s candidate and8s score slices, 1,024 wrapper-call guard.
These caps/domain choices are not proofs that excluded alternatives cannot help. The contact-branch and passage caps and the score slices no longer exist; see [avoidance passages](design/AVOIDANCE_PASSAGES.md).
Normal momentum remains; inertia thresholds are zero. No B6 replacement bounds
have been supplied, so validation uses the stored B6 geometry.

| Updated combined300s span | Consumed composed proposals | Admitted programs | Expanded prefixes |
| --- | ---: | ---: | ---: |
| B1→B2 |22 |13 |10 |
| B2→B3 |26 |14 |9 |
| B3→B4 |19 |11 |7 |
| B4→B5 |15 |12 |5 |
| B5→B7 |12 |7 |4 |
| Total |94 |57 |35 |

These are saved continuation counters, not all iterator `next()` calls, all raw
case descriptors, all feasible routes, or worker calls. Reconstructed generators
can revisit consumed descriptors. The finite run does not exhaust all possible
maps/routes or prove optimality.

| Matched arm | Best T | Wrapper invocations / workers / feasible-seed returns | Expansions | Independent retained-witness replays |
| --- | ---: | ---: | ---: | ---: |
| Baseline combined300s |67 |198 /159 /39 |1,114 |75/75 |
| Updated combined300s |64 |61 /55 /6 |35 |57/57 |
| Baseline initial0-only90s |64 |73 /56 /17 |427 |34/34 |
| Updated initial0-only90s |64 |26 /22 /4 |7 |23/23 |

Updated final Z is−1093.2381026602416 in both arms. Combined records22 bound
exclusions (18 with positive flight contribution),8 recoverable deferrals,
0 restores and18 common-sequence exclusions. Its61 invoked fixed-model fingerprints
are distinct; this is not61 duplicate solves of one model. `numerics.model.fingerprint`
normalizes away seeds, service budgets and stopping/objective-mode flags; the
invocation ledger records the stopping flag separately. This is model identity,
not a byte-for-byte hash of the full request including its seed. Peer/bound predicates
cost milliseconds in the profile. Remaining wall cost is mostly numerical
preparation/refinement, digesting and retained-state copying. The simultaneous
feature changes do not isolate each change's individual causal contribution.

At `dd738c98`, 600 native-enabled tests passed without skips; all131 archived T67/T64 prefix
bounds and80 post-change retained-witness scene replays pass. Timings include
instrumentation; the early combined arm overlapped a read-only audit. See the
[evidence README](../research/hard-jump-comparisons/README.md) for
exact walls, scopes and limitations. Neither these runs nor an operational IPOPT
rejection prove global minimum time or actual-world executable replay. No further
implementation is pending from this plan; revisits, intentional wall hits,
cadence/turn tuning and remaining bookkeeping optimization require separate work.

The maintained Real11 case now omits the initial `[0,8]` filter. The [unrestricted control](../research/initial-domain-selection/README.md) verifies natural first0/8 query selection and recoverable9–12 deferral. Earlier measured arms above retain their recorded restricted domains. Domain identity changes, while solver policy versions do not.
