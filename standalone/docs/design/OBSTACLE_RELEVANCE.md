# Shared block-interaction reachability

## Contract

- Reachability screens only remove what they prove impossible; an unknown keeps its coverage, and a screen pass never
  proves an interaction feasible.
- The face table removes faces no single flight from the node's launch face can touch, and step neighbours remove tops
  no step can reach, before any generator asks a route-based question; route-based questions (`InteractionGate`) answer for one partial route.
- The disk-relaxation screen is a necessary feasibility check: its infeasible verdict excludes a proposal
  (`disk_control_relaxation_infeasible`), but it is not an independently checked certificate.
- An appended program checks travel only between its new states and its new states plus the last 10 parent states
  (`kParentWindow`).

The shared reachability prepass lives in the reachability service and screen (`reachability/service`, `reachability/screen`). The search uses it for selected-program screening, obstacle phases, avoid variants and conservative dead-prefix checks. It uses the existing compiler, normal momentum, zero inertia thresholds and a fixed discrete movement/contact schedule. All facings remain free. No IPOPT call is needed.

The disk screen (`disk_screen`) solves the disk relaxation in [`numerics/disk`](../../native/cpp/include/pkc/numerics/disk.hpp) with Clarabel: the exact position/velocity equations, selected horizontal clip/reset contacts with the IPOPT worker's approach and `kSolverMargin` reach rows, the X/Z rows, and each acceleration inside its disk `|a[t]| <= magnitude[t] + 1e-9`. The disk contains every full-strength control, so this is a necessary feasibility screen; rows it cannot express (facing, `DXZ`/`DZX`) are dropped, which keeps it a relaxation. An infeasible verdict excludes, with reason `disk_control_relaxation_infeasible`: a primal-infeasible status, or any status but a feasible point once a limit is retried ([mapping](../reference/NUMERICAL_SOLVER.md#disk-relaxation)). The relaxation optimizes the problem's own progress objective at the model's horizon. A node solve's repair tree screens partial combinations by intervals only, since each branch's own solve is that check. A proposal's creation-time screen (`InteractionGate::check_program`, after the initial-floor guard and the interval checks of `required`) solves the request a decision check's repair loop sends for the program without avoidance rows, or, for a run-off, with each candidate [walk-off face](#run-off-walk-off-faces) row: `relaxation` builds it with `numerical_problem` (`numerics/builders`) from the compiler-derived footprints and the program's [decision objective](ANCHOR_POLICY_DECISIONS.md#o3--finite-extended-b7-backward-guides-and-onward-objectives) (outside anchor search, the stage's guide objective, else the scene objective). The repair loop's identical request is then a cache hit, not a second solve. Verdicts are cached process-wide by the canonical spec. Nonzero inertia thresholds or ladder controls skip the screen. The numerical infeasibility verdict is not an independently checked rational certificate.

Constraint-generation checkpoints save excluded row hashes/proofs and duplicate counts. Whole-obstacle exclusions save the actual separating tick/phase/axis bounds. These screens can leave substantial false positives; see [the results and remaining discovery bottleneck](../../research/orchestrator-fixes/README.md).

## Selected shared interface

User clarification: unreachable target blocks and irrelevant obstacle avoidance are applications of one shared block-interaction screen. Do not build separate target-reachability and avoid-relevance helpers. Compute conservative position/velocity envelopes once for the fixed movement/constraint context, then query existing interaction constraint bundles at their required ticks and Y/X/Z collision phases:

```text
interaction_reachability(envelopes, interaction_constraints)
    -> ruled_out(reason, tick, phase, separating_bound)
    or not_ruled_out
```

Use the rows, finite contact footprint and swept phase conditions from the existing movement/contact builders as the interaction description. A query can span multiple phases/ticks where a step or other movement requires them. Unsupported tests or loose envelopes return not_ruled_out; that result is not a feasibility certificate. Disjunctive region choices are ruled out only when all alternatives are excluded. A single required condition excluded by the envelope suffices to reject a conjunctive interaction bundle.

`interaction_reachability_many(envelopes, interactions)` screens an ordered batch
of independent queries against the same unchanged bounds. It returns the full
scalar proofs in input order and performs no numerical refinement. Encounter
preparation batches the active members of each phase, then that phase's candidate
face rows. Contact-region generation queries each region through `bounds_allowed`
(a one-box `InteractionGate::query_many`), then that region's O10 landing rules; per-query
approach/fallback accounting and exclusion order remain the same as scalar queries. A later batch must observe any intervening
bound mutation; no handle is serialized with those bounds.

The helper has no target-versus-obstacle policy. Callers interpret its result:

| Query | If ruled out |
| --- | --- |
| Proposed required landing/run/step/ceiling/hit interaction | Discard that interaction candidate. If it was already mandatory in a composed candidate, discard that candidate. Do not remove its required rows and keep solving. |
| Potential unwanted contact whose prevention would require avoidance | Omit avoidance for that contact/tick because contact cannot occur. |
| One specific avoid-side/timing branch | Discard that branch if its own required constraints are unreachable; other branches may remain. |

Generators ask through `InteractionGate::query` (`reachability/service`): the envelope of the prefix plus a free normal approach, with Y widened for named outcomes. The gate builds one approach per prefix and jump/no-jump start, long enough for the last tick a generator can query (the first descent below the lowest top face, plus the blip's hit tick), and reads every shorter tick from it: an n-input approach's envelope is exactly the first n ticks of a longer one, because the free approach adds no rows. A generated move's check asks for its own rows, state by state (`rows_reachable`, `movement/cases`): a landing's, ceiling hit's, top's or underside's are a face's region rectangles at one state, a stepping option's its edge, corner, clearance and position-after rows; a corner case also asks for its crossing in its first tick's X phase (`corner_crossing_reachable`). Every query is horizontal. Checks outside the gate (floor checks, `required_proof`, transfer bounds, the walk-off's launch face) query a cover rectangle as `contact_region`: the feet positions whose body reaches the face's plane. A tick past that horizon, or a prefix whose long approach cannot be built, falls back to its own approach (`approachFallbacks`). The gate keeps these approaches (512 entries, oldest evicted) keyed by the prefix's physics key and threshold, the start and the input count, so the normal, stepping and ceiling generators of one node share them; each context computes the prefix key once (`approachBuilds` counts builds). Every generator check goes through `bounds_allowed_many`, which allows every box when the context has no gate (a producer without a prefix program, [deferred P10](../DEFERRED_WORK.md)).

The gate names an analysis of a program by its `prepare` key (scene and program physics key), any initial intervals and the program's `parentTicks`, which sets the travel check below. Its model and envelope are functions of those, so `analyze` never serializes the model to key it, and `required` uses that analysis key as the proof context of its interaction queries (`kProofPolicy` 5). Two programs with the same model therefore keep separate analyses. Callers of `analyze_model` without a prepare key (the decision solve, transfer bounds) still key the model's content. A cached preparation is physical too, so `prepare` returns it with the asking program's own warm yaw (`guideSeedYaw` as the route's `warmYaw`), never the yaw of the program that built it.

`coefficients(route, plan)` compiles a preparation's per-tick coefficients (the `coefficient_compiler` seam, else `compile_coefficients`) once per coefficient request; `analyzed`, on an analysis miss, and `analyze_model` model with the same cached result. A reader that needs only magnitude and friction, such as prepared natural fit ([execution reference](../ANCHOR_SEARCH_EXECUTION_REFERENCE.md#natural-fit-of-prepared-moves)), asks for them alone and builds no analysis or reach envelope. During generation `rows_reachable` passes each approach box it closes open rows with to the context's `observe_approach` before using it. `moves_after_runs` keeps those boxes for the open sides of fit regions, and the gate is not asked again.

Before any route-based question, generators skip faces no single flight from the node's launch face can touch. The scene's face table builds every top's table up front, once, when it is built (`spatial/reach`), and `SceneGeometry::reachable(name)` returns the launch face's (no launch face: an empty table). The launch face is the merged top face of the program's last visit (`search.anchors.policy.launch`), so a node that ends mid-air uses the face its flight left; ceiling hits and grinds only shorten that flight. After a ladder tick there is no table, because the ladder may have carried the player anywhere. The table measures from the launch face's `regions` (player space, so a merged face measures from all of its members). The jump from its plane falls through the lowest top face's plane at tick D, and a generator queries positions up to state D+1 (a blip's higher block at the lower landing's next state). The horizontal travel radius uses the per-tick speed limits 0.7 blocks on a jump tick, 0.5 on a ground tick and 0.4 on an air tick, as given by the user: one air tick for the landing tick that ended the prefix (a landing row constrains the state before that tick's X/Z move), one jump tick, then D air ticks, so R = 0.4 + 0.7 + 0.4 D. Heights are measured from the launch face's plane (the feet). The jump rise (`jump_rise()`) (`movement/normal`, 1.24919) is the game's highest feet rise of a jump from rest, replayed under Minecraft's 0.005 inertia threshold (user decision; the solver's threshold-0 peak is 1.2522), and head reach is the body height 1.8 plus the jump rise (`jump_rise()`) (3.04919). The table has one set of face names per kind, each over the faces whose cover lies within R (Euclidean distance from the launch regions to the cover's X/Z projection; a side's cover projects to a segment):

- `reach`: faces of any direction whose own lowest player-space point (a top or underside's plane, a side face's lowest cover height) is at most feet plus the jump rise (a body's head reaches it), and always the launch face. Encounter grouping reads it.
- `landing`: top faces at most feet plus the jump rise (`jump_rise()`). The normal generator reads it.
- `ceiling`: undersides in `reach` whose plane is at least the feet (the player-space bottom). Ceiling hits and grind read it.

A table also lists `reach` by direction (`reach_faces`) and keeps its `flight`, D+1 ticks, for the scene check.

Steps take their higher face from step neighbours, a property of each top (`Face::step_neighbours`), not from the table. Ground steps (normal step, slab boost, corner jump cancel) rise from the face the player stands on, the launch face, onto its step neighbours; air steps (blip, blip-up, corner blip, corner blip-up) land on a lower face of the launch face's `landing` set and rise onto that lower face's step neighbours in the landing tick's one move. A top's step neighbours are the tops with regions at most a tick's fastest fall (`kTerminalFall`, 3.92) plus the 0.6 step (`kStepHeight`) above it, since an air step's landing tick starts at most one tick's fall above the lower face and steps up at most 0.6 from there, whose cover lies within 0.4 + 0.7 of its cover: a ground step starts from a decision point up to one air tick off the face (as the radius above) and takes one jump tick. The step cases' own height and reach tests stay exact; the list only skips tops no step can reach. Jumping variants (slab boost, corner jump cancel, a jump from a blip state) add no reach: anything after their jump belongs to the next jump's table. The faster take-off entries take their step and slab-boost faces from the launch face's step neighbours too.

No lower height bound applies: every top is at or above the lowest top. Candidates are every face of the face table whose cover lies within the flight radius. `candidate_faces(context, kind)` and `candidate_option(context, option, kind)` (`reachability/service`) keep a face whose name is in the kind's set in the normal, stepping, ceiling and grind loops. Avoidance does not read the table: a face gets an item once a solve hits it ([avoidance passages](AVOIDANCE_PASSAGES.md#the-repair-tree)). Both screens apply only with a gate and a launch face. `FaceTableTests` (`native/cpp/tests/constraints/contacts_test.cpp`) checks that every generator returns the same choices with and without them (no launch face) on Real11, the stepping fixtures and 20 random box scenes, for roots, their children and mid-air truncations, pins the extended Real11 sets for `b5` and a small scene's step neighbours.

These are the same geometric reachability question with different caller actions. In particular, unreachable contact and unreachable avoidance branch must not be conflated. Known required landings are screened through the same helper, rather than being exempted from reachability screening; a reachable landing still retains its contact constraints.

Reuse the same precomputed envelopes and helper in block-opportunity generation, avoid generation and fixed-branch screening. Cache by original state, discrete movement schedule and constraint context; do not apply one schedule's envelope to a stepping/ceiling alternative that changes the coefficients or Y history. Begin with the existing conservative travel/interval mechanisms; tighter propagation can be shared later. The research-only B2 probe below demonstrates the underlying bound, not a separate production obstacle subsystem.

## Run-off walk-off faces

A run-off (a grounded no-jump input whose position descends) must have the player centre off its launch face at its walk-off state: that input's Y sweep starts from the state's X/Z, so a centre still over the top keeps the player grounded. `walk_off_faces` (`constraints/contacts`) gives the sides of the launch face's cover bounding box to leave by. The launch face is the face the previous input landed or stepped on; without such an event, the start face at tick 0, else the one top face at the feet height the envelope reaches (none or several: no walk-off). At tick 0 the walk-off state is the initial position itself, so standing on the start face rejects the run-off whatever its shape. When the cover does not fill its bounding box, unless every edge of the cover inside the box is walled off at the feet (a taller face cut the cover there), it returns `std::nullopt` and only the generic floor checks apply ([P18](../DEFERRED_WORK.md)). The sides are ordered by where the landing lies (its contact event's regions, or the lower face's), in player space (`leave_sets`, shared with vertical hits): beyond one side, that side and the two side ones, the one toward the landing first, with the opposite side only when those three are blocked; diagonal, the two facing sides, the two opposite only when both are blocked; overlapping, all four, nearest the envelope's midpoint first. A side is open where an edge of the cover lies on it and part of that edge is not walled off (`blocked(edge, y)`: a side face facing back across the edge with a cover rectangle at the feet height, closed height edges counting). Sides the envelope cannot reach at the walk-off state are dropped. Rows are `avoid_contact_rows` rows named by the launch face.

- The normal generator (per landing event) and the stepping lower-landing loop ask `walk_off_allowed` (`InteractionGate::walk_off`, on the no-jump approach envelope `query` uses) for a no-jump approach from the ground onto a lower block. No reachable open face drops the proposal and logs an exclusion with reason `launch_support_not_left`.
- `InteractionGate::check_program` finds the program's last walk-off tick without a carried selection (`walk_off_tick`) and its first landing's regions (`landing_regions`), then solves the relaxation with each face row in order: the first not proven infeasible is the selection, or every one in a diagonal tie; none rejects. Without the relaxed screen (wall hits, or a request outside its class) every reachable open face is carried. The screen cache keeps the selection, and the screen appends it to `program.walk_offs` (`walkOffs`), which `append_choice` carries and `truncate_program` clips. It is not part of the program's search key, since it follows from the program.
- The node solve (`search/engine`) drops the floor checks on a carried selection's face at its tick and gives `ConstraintVariants` one `walk_off` item per selection ([avoidance passages](AVOIDANCE_PASSAGES.md)).

## Procedure

1. Preserve all selected landing/run/step/ceiling contact constraints. The test below removes only additional avoid requirements and their branching, not intended interactions.
2. For each solid and input/movement phase, check whether the player's vertical hitbox could intersect it under the fixed scalar schedule. For a floor block with bottom0, feet at or above its top need no horizontal side avoidance. In general use both the top and bottom, player height, swept movement and the Y->X->Z collision phases. Planned landing on the top remains a required finite contact. Never interpret above-top irrelevance as permission to remove the landing constraint.
3. Build a conservative horizontal reach envelope from the original position and velocity. Use the existing per-input compiled acceleration magnitudes and friction, including sprint-jump effects. Ignore restrictive facings and obstacles when making this optimistic envelope. Cover the full input sweep, including the intermediate X-before-Z position, rather than checking only endpoint positions.
4. Intersect that envelope with the obstacle's player-center collision footprint. If disjoint, every candidate represented by this fixed schedule is clear for that phase, so no avoid choice/row is needed. Record the separating axis/bound and margin. If they overlap, keep the interaction as potentially relevant. Overlap is not proof of collision or reachability.
5. Remove all obstacle-specific avoidance branching when every relevant phase is excluded. Otherwise limit the existing face/timing builders to the remaining interaction windows. A selected route may further limit which sides are considered, but cannot turn an optimistic reach overlap into a proof that one side is forced.

## Cheapest travel upper bound

Let S_t bound the stored horizontal speed at pre-input state t, a_t bound the magnitude of that input's acceleration (from the compiler), and f_t be its drag multiplier. Starting at R_0=0 and S_0=norm(original horizontal velocity), use:

```text
D_t     = S_t + a_t
R_(t+1) = R_t + D_t
S_(t+1) = f_t * D_t
```

`travel_radii` (`envelopes.hpp`) is the one implementation of this recurrence; the interval engine, the support graph, spatial proposal annotation, event ranking and the ladder-exit check all call it with their own start speed, input slice and padding. `motion_bound` (`search/application.cpp`) is the one stored-speed cap (the largest `f*m/(1-f)` of a run-and-jump sample, or the original speed if larger).

R_t bounds distance from the original horizontal position at state t. R_(t+1) also conservatively covers the horizontal movement phases during input t: an intermediate X-only displacement cannot exceed D_t. For a cheap axis test, enclose the disk in X0+/-R and Z0+/-R and compare that box against the expanded obstacle rectangle. If either axis is separated, the obstacle is irrelevant for that input. A disk-to-rectangle test can tighten this but is optional. Use outward numerical padding; tangency or an uncertain near-boundary comparison must retain the interaction.

`reachable_envelopes` compares every earlier state with each state up to the last one a row or contact constrains: the gap between their boxes against `R_j - R_i`. Later pairs never fire. Past the last constrained state each box contains the one before it, so its gap to any earlier box is at most that box's gap, while the allowance only grows. A free approach therefore costs no pairs (`native/cpp/tests/reachability/screen_test.cpp` checks the shortened loop against all pairs).

An appended program records its parent's input count as `parentTicks` (`append_choice`; truncation drops it). For such a program `reachable_envelopes(model, y, parent_ticks)` pairs only states after the parent's with later states and the last 10 parent states (`kParentWindow`): the parent's own pairs were checked when their later state was new. This is not exact. It misses a contradiction between a new state and an earlier parent state, and one inside the parent that the child's rows create by tightening parent states backward; such a child still faces the creation screen's disk relaxation and its solve. On the Real11 extended task every contradiction between new and parent states involved one of the last 6 parent states, and none arose inside the parent. Programs built any other way still check every pair.

This follows triangle inequalities for the fixed continuous movement model. It carries all momentum and does not assume the player resets to rest on each jump/landing. It is an upper bound on possible travel, not an estimated objective or a global optimality bound. A loose envelope causes extra work, not loss of valid candidates.

For longer prefixes, per-axis position/velocity intervals can be intersected with already-selected support/contact bounds. Forward/backward propagation from those bounds may be tighter than a growing disk. Preserve position/velocity dependence conservatively and correct contact phases; do not reset an envelope to the endpoint of one optimized witness. Start with the cheap forward bound and add tightening only when overlap remains expensive.

## Existing code to reuse

- block_search.build_transition_graph compares support gaps against optimistic travel from compiled magnitude/friction arrays to reject unreachable block transitions.
- screen.condition_envelopes over intervals.reachable_envelopes propagates position/velocity intervals, intersects supplied X/Z walls and accounts for selected horizontal contacts to reject inconsistent fixed problems. A box tightened by a row sits `kRowWidening` (1e-7) outside it, so the boxes stay a superset; the "already implied" test (`rows_entailed`) allows twice that, so the row itself counts as implied.
- blockages.passage_options already combines forward/backward travel envelopes with vertical face feasibility and reachable face chains.
- The generic normal catalogue itself still visits candidate blocks, entry_possible checks the initial positional domain, and later screens/route filters remove choices. Do not claim all normal-block generation already has the desired per-obstacle/per-tick filter.

Extract/reuse these mechanisms behind the single shared interaction helper; do not implement another movement model or separate target/avoid reachability paths. The caller actions are specified above.

## Real11 B2 check

A worked example of the travel bound on Real11's B2, with exact coefficients, padded envelopes and per-input
exclusions, is in [audit/b2-reachability.json](../../research/linkcraft11-opening/audit/b2-reachability.json): an
immediate-jump schedule excludes every early B2 interaction, while a five-ground-input schedule's envelope can reach
B2 on inputs 15 to 19, so its early B2 avoidance must stay. The bound only removes interactions; it never asserts a
collision.
