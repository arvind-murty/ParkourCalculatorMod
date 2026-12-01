# Learned search: map generation

C++ tools that generate solvable parkour maps as standalone cases, as training data for a
learned search policy. Built on the native core (`native/cpp`), whose CMake project it
includes, so `pkc_core` compiles with its own flags.

`make_case` writes a case in the `cases/real11/physical-anchors.json` format. A case's
geometry, endpoints, anchors, initial state, objective, movement types, time and solver-call
budget come from the caller; every other field is Real11's, so generated maps solve under the
same policy. Numbers keep their int or float kind (`pkc::Num`), because request digests
distinguish `1` from `1.0`.

## Legacy

Not in the current flow (generated maps, auto anchors, oracle reruns with records, `labels.py`, `moves_dataset.py`
and `frame_facts moves`, `move_ranker.py`, `move_beam.py`). Frozen: kept for reference, never modified or reused.
- The natural-jump chain: `guide_points.{hpp,cpp}`, `guide_points_main.cpp`, `guide_points_test.cpp`,
  `chain_eval.py`, `plan_check.py` (section "Guide points (direction of progress)", `results/chain-validation-p2.md`).
  The current guide-point code is the core's `pkc/frame/guide_points.hpp`, not this.
- The hold model: `features.py`, `train.py`, `train_test.py` (`results/hold-model-baseline.md`).

Unverified but potentially useful: not in the current flow and not audited, kept for profiling the search again.
Verify them before relying on their output.
- The time profile: `time_profile.py`, `sample_profile.py` (`results/time-profile.md`).

## Infinite Parkour tier

`ip_generate --seed N --out DIR --standalone DIR --python PATH` builds one full-block course.
Hops follow IP-Reborn at `32de1930` (`src/main/resources/generation.yml`, distance weights
{1: 10, 2: 55, 3: 34, 4: 1}, height weights {+1: 20, 0: 65, -1: 10, -2: 5};
`generator/ParkourGenerator.selectNext` and `JumpOffsetGenerator`: an upward hop shortens its
distance by its height, sideways offset from the per-(height, distance) table with normal weights,
sd 1). Our additions: block lengths 1 to 5 along the heading (run-up), a 90 degree turn with
probability 0.1, and a headroom collision check. Course length is drawn from 3 to 10 blocks.

Each hop is accepted when the anchored solve of the course so far (every block between start and
the new block anchored, 30 s, normal movement only) finds a route that passes its replay; a hop is
redrawn up to 8 times, then the course ends. Solves run as `tools.profiling.run` subprocesses, which drive
`pkc_solve`. Per seed the output holds `map.json` (anchored), `map-open.json` (no anchors),
`proposals.jsonl` (every draw and its solve outcome) and `solves/`. A seed regenerates the same
bytes as long as each solve's outcome does.

`ip_batch.sh OUT FIRST LAST [JOBS] [ORACLE_SECONDS]` generates a seed range in parallel, runs the
unanchored oracle on every `map-open.json` one at a time, and writes `report.md` with
`ip_report.py`.

### Results: seeds 1 to 50

[results/ip-seeds-1-50.md](results/ip-seeds-1-50.md), generated 2026-11-23 at `1b964199` plus the
uncommitted generator (native core, 3 parallel jobs; oracle 30 s, one at a time). All 50 maps
complete (3 to 10 blocks); all 293 proposed hops were accepted on their first solve, no collisions,
so this tier is easy for the solver. A second generation of all 50 seeds gave identical
`map.json`, `map-open.json` and `proposals.jsonl` bytes. Unanchored oracle: 47 `exhausted`,
3 `deadline`; 44 found a route (30 with the witness's ticks, 11 with fewer ticks than the anchored witness, 3
slower: seeds 4, 28, 43); 6 found none although the anchored witness exists, 4 of them
`exhausted` (seeds 1, 38, 39, 42) and 2 at the deadline (44, 50). On seed 1 every one of the 136
solved nodes lands on B1 or B2 (repeated hops along B2 up to depth 16, 16
`mandatory_contacts_after_horizon` prunes) and none reaches B3. So an unanchored `exhausted` run
is not evidence that no route exists.

## Launchpad tier

`launchpad_generate --seed N --out DIR --standalone DIR --python PATH [--techniques a,b]` builds one course as a
rhythm of 3 to 8 hop templates, each tagged with the technique its witness must use: `jump` (flat, one up or one
down), `momentum` (a four-cell run-up, then the gap), `head_hitter` (the run-up under a 2 or 2.5 block ceiling),
`neo` (a wall across the straight line), `slab` (half a block up or down), `stepping` (a half block directly ahead) and
`turnaround` (the landing two cells back and to one side). Movement types `normal`, `stepping` and `ceiling`;
`maxInputs` 400, the solver schema's maximum. A template's gap is its difficulty dial: it is bisected (4 probes, 1/16
grid) with the anchored solve of the course so far, then placed at the found edge less a sampled margin (0 to 8/16).
A probe that ends at the deadline counts as failing, so the edge is the solver's best found within 30 s, not a proof.
The placed hop's witness must use the technique (read from `routes.json`: a ceiling hit on the hop's ceiling, a
passage or side row at the wall, a stepping case on the landing, three ticks on a momentum runway or two jumps from it);
otherwise the widest passing probe whose witness did is placed, else the template is redrawn (up to four times, then
the course ends). Per seed: `map.json` (anchored), `map-open.json`, `proposals.jsonl` (every probe) and `solves/`.

`launchpad_batch.sh OUT FIRST LAST [JOBS] [ORACLE_SECONDS]` generates a seed range in parallel, then for each map
writes `map-auto.json` with `auto_anchors` and runs that oracle one solve at a time, and writes `report.md` with
`launchpad_report.py`.

### Results: seeds 1 to 50

[results/launchpad-seeds-1-50.md](results/launchpad-seeds-1-50.md): 37 complete, 6 ended early, 7 too short. Placed
hops whose witness uses the technique: jump 69, neo 48, momentum 36, slab 30, turnaround 27, head hitter 25, stepping
4; no bisection was non-monotone. Stepping fails its check 38 times: the solver finds slab boosts onto the step, but
once a plain jump onto it finishes first, the solve-wide single-jump hard latch drops every stepping finish
(`stepping_during_hard_transfer`), so the witness jumps. Head hitters account for 96 of the 220 probe deadlines: a
head-hitter frame that is not the final one has no frame-best bound and keeps chaining hops under the ceiling.
Auto-anchored oracle on the 47 maps the annotator could place then: 38 `exhausted`, 9 `deadline` (7 of them with a head
hitter), 44 with a route: 33 with the witness's ticks, 6 fewer, 5 more (up to 20). The momentum-aware graph (below)
also places seeds 6, 17 and 26; their oracles end at the deadline with the witness's 35 ticks.

Seeds 51 to 100 ([results/launchpad-seeds-51-100.md](results/launchpad-seeds-51-100.md), `maxInputs` 400, momentum-aware anchors): 25 complete, 14 ended early, 11 too short; one witness passes 200 ticks (seed 94, 204). Oracle: 31 `exhausted`, 19 `deadline` (16 of them with a head hitter); of the 42 with a route, 32 match the witness's ticks and 10 beat it. Stepping still rarely passes its technique check (11 placed, 29 unused), as the single-jump latch drops stepping finishes (deferred, S14).

## Archive (MAP-Elites)

`archive_run --seeds DIR --out DIR --standalone DIR --python PATH --iterations N --seed S [--oracle-seconds 30]`
searches for hard maps around a `launchpad_batch.sh` run. A map is a genome (`genome.hpp`): its placed hops
(`provenance.hops`, template and gap) and its distractor blocks, so a mutant is rebuilt hop by hop instead of
re-bisected. Distractors hang off a route landing: a `decoy` two blocks of air beside it, a `parallel` landing beside
the way to the next one, a `shortcut` past the next one. Each iteration mutates a random elite (jitter one gap by
1/16 or 2/16, add or remove a distractor, or swap one hop's template at its easiest gap), rejects collisions,
verifies the anchored witness (route landings anchored, distractors never; an added distractor may not slow it) and
scores the auto-anchored oracle. Fitness is the oracle's solver calls when it ends `exhausted` with a route, so the
archive keeps the maps the current search finds hardest; others go to an unsolved pool and are never scored. Cells:
distinct techniques, route landings (3-4, 5-6, 7-8, 9+) and turnaround hops (0, 1, 2+). `archive_compare.py` builds
the same cells from random maps generated for the same wall time and compares the two.

### Results: 120 iterations

[results/launchpad-archive-120.md](results/launchpad-archive-120.md): from the 47 seed maps' 23 cells, 99 children
(20 inserted, 50 dominated, 14 without a verified witness, 7 collisions, 5 unsolved, 3 distractors that slowed the
witness) gave 24 cells with median fitness 60 solver calls. Random generation in the same 29.6 minutes added 4 maps:
23 cells, median 43. Of the 23 cells both fill, the archive is higher in 14, equal in 8 and lower in 1. Template swaps
(8) and distractors (6) made most insertions; gap jitters were mostly dominated (39 of 57). Real11's physical-anchors case falls in
the cell "3 techniques, 5-6 landings, 0 turns" with 39 solver calls, next to that cell's elite at 38.

[results/launchpad-archive-400.md](results/launchpad-archive-400.md): 400 iterations (361 children, 76 inserted) gave
26 cells with median fitness 214; random generation in the same 101.5 minutes (18 maps) gave 24 cells, median 42.5.
Of the 23 cells both fill, the archive is higher in 18, equal in 4 and lower in 1.

## Automatic anchors

`auto_anchors --input CASE --output CASE [--plan PLAN.json] [--margin M]` replaces a case's anchors with the
user's convention, the next block every route is guaranteed to land on: the dominators of the goal in a
block jump graph. An edge A to B exists when the gap between their tops (wiki form,
sqrt(max(0, dx - 0.6)^2 + max(0, dz - 0.6)^2)) is within the longest jump for that height from A's launch-speed
bound, plus a margin (default 0.25). Distances and speeds come from the wiki's closed forms
(`docs/reference/mcpk/01-movement-formulas.md`, largest jump bonus and multiplier), which reproduce the
longest-jump-per-tier table at flat momentum to within 0.001; past 17 ticks each tick adds 0.4.

A node's speed bound is the speed limit of hopping on it or the speed a jump carries in, whichever is larger:
- hopping: every 12 ticks on open ground; under a ceiling, the shortened hop (every 3 ticks under a ceiling 2 above);
  a ceiling less than a jump rise above standing height also allows a grind, a 2-tick hop;
- carried in: the speed after the shortest flight the jump could have (a hop cut short by the launch's ceiling, or a
  2-tick slab or stair boost onto a top up to 0.6 above), from the launch's own bound; the start also keeps the
  case's initial speed.

Edges and speed bounds grow together until neither changes. The graph ignores obstacles and over-approximates
reach, so every anchor it finds is guaranteed and a larger margin only finds fewer: fewer anchors mean longer guide
legs and a harder solve, never a wrong anchor. Blocks whose tops at one height are less than 0.612 apart (the
player's width plus the 0.012 free-width tolerance) form one node; such a node cannot be named as an anchor and is
reported instead. `--plan` also writes each node's hop period and speed bound.

**Soundness check** (`reach_check.py`, 2026-11-24). Every feasible route in the P1, P2 (seeds 1 to 50), P3 archive
and random-baseline runs, the latch experiment, the head-hitter and step cases and the long-course regenerations
must move between landing blocks only along graph edges. Touches through stepping cases count; a grind names its
ceiling, so it does not.
- Momentum-aware graph: 2839 cases, 20,180 routes, 81,125 block-to-block steps, 0 off the graph.
- The previous flat-momentum table: 11 steps off the graph in 4 solves, all head-hitter maps.
- 14 probe cases have their goal out of reach; none of those probes found a route.

Anchors against the previous table: identical on all 50 P1 maps and 47 P2 maps; P2 seeds 6, 17 and 26 (one head
hitter each) go from "goal out of reach" to anchor b2.

Against the hand anchors: Real11 `physical-anchors.json` (b2 b3 b4 b5) gives b2 b3 b4 at margins 0.25, 0.1 and 0.
The flat table had all four at 0.1 and 0. A slab boost onto b4 can carry 0.3684 blocks per tick, which puts b7 in reach
of b4. `extended-anchors.json` (b2 b3 b4 b5 b7 b20) gives b2 b3 b4 b20 at every margin. At margin 0 the flat table
had its goal out of reach: b20 to b22 is one block up over a 4-block gap, which the route makes with momentum from
the head hitters above b20, now in the bound. The missed b5 and b7 are bypassed by jumps past or through the
20-high pillar b6, which the graph does not model. No setting anchored a block the user did not.

On seeds 1 to 50 ([results/ip-seeds-1-50-auto-anchors.md](results/ip-seeds-1-50-auto-anchors.md), margin
0.25, 30 s): 188 anchors over 243 middle blocks; every solve `exhausted` with a route, 35 with the
witness's ticks, 14 with fewer, 1 with more (seed 34, 83 against 80); the six open-oracle misses all solve.
Three maps take 1 to 3 more ticks than the open oracle (seeds 27, 34, 40), whose routes land on every
automatic anchor too.

## Guide points (direction of progress)

`guide_points --input CASE --from BLOCK --to BLOCK [--max-nodes 10] [--route B1,B2,...]` lists routes between two
blocks in the automatic-anchor graph with their guide points. A route is a list of landing steps; its path is the
shortest horizontal path through each step's block tops in order that enters no obstacle. A box is an obstacle
for a move when it is too high to jump over from the higher top and starts below head height at the lower one. The
corners where the path bends are the guide points, which is how the user picks them by hand: edges and corners of
landing blocks and obstacles. `--route` names single blocks, so blocks the solver merges into one face (Real11's
b13b and b18) can be separate steps.

First test (2026-11-24), Real11 `extended-anchors.json`, route b5 b7 b11 b12 b13a b13b b18 b19 b20, against the
user's three guide points for the b7 to b20 span:
- **Corner of b6 (x-, z+):** found exactly, at (730, -1094). It needs the route to start before b7; from b7 itself
  the path starts at that corner.
- **Corner of b13b (x+, z+), (731, -1090):** the path runs up b13b's x+ edge and turns along z = -1090, so the turn
  is split over (731, -1091), (731, -1090.5) and (732, -1090). Touching a block's edge counts as landing on it,
  so the path hugs edges. With b13b and b18 as one merged step, the turn shifts to the b12 / b13a corner.
- **b19's z+ edge near b20's x- edge:** not found. It is a momentum setup point for the hard b20 to b22 jump (a
  forward strat needing about 1.6 blocks of backward momentum), not a geometric one.

The direct route b5 b7 b20 is shorter (6.243 against 6.780); the user prefers the curve for its extra jumps, so
ranking routes needs the natural-jump chain, not path length.

**Natural-jump chain** (`natural_chain`, `--speed V`, routes ranked by it; the full model is in `guide_points.hpp`):
- Inputs are always sprint 45 and sprint jump, so a jump of t ticks launched at velocity u lands within a disc
  centred at p + c(t) u, radius R(t), from the annotator's closed forms. Nearer landings shed launch speed.
- Progress is the distance left along the route's guide path.
- A jump's score is progress over its full natural distance; a chain is ranked by fewest ticks, then least lost
  distance (natural distance minus progress), then end speed.
- Landing points are searched over a grid on each top. On a top the player may hop in any direction, and run up to
  8 ticks before a jump or hop, with Minecraft's tick order.
- Landing speed comes from splitting the jump into its boost and its air sprint: a shortened jump keeps less speed,
  and a hop back can land moving forward.
- A ceiling cuts a jump only on the ticks the head is under it. A jump lands on the first move that brings the feet
  down to the target top (0.5 up: the 10th move).

Checks on Real11 (2026-11-25):
- **b1 to b7 from rest:** the solver's route (b1 b2 b3 b4 b5 b7) is reached in 53 ticks; the solver's own takes 52
  after its opening hop. A route takes about 5 s, so ranking all routes between these anchors takes minutes.
- **b20 to b22, the turnaround after the user's b7 to b20 curve:** from b20's x- edge (x 732.7, z -1090.3) with a
  landing move of at least 0.332 toward b22 (0.342 at x 732.8) the chain lands it in 9 ticks, passing beside b21, but
  it cannot build that speed on b20 under the b15, b16 and b17 ceilings, nor on routes that revisit b19.

**Against the oracle on P2 maps** ([results/chain-validation-p2.md](results/chain-validation-p2.md)):
`guide_points ... --rank B1,B2,...` prints one JSON line with that route's rank among the enumerated routes, its chain
and landings (step, x, z, tick, run ticks before, the landing tick's move); `--start-at X,Z --start-velocity VX,VZ` starts every chain there.
`python research/learned-search/chain_eval.py [--forced] GUIDE_POINTS OUT.json ROOT...` runs it on every span between
automatic anchors of each solved map, starting each span at the solver's own landing state with `--forced` (needs
the solver's Python environment to read the report); `chain_eval.py --summarize OUT.json` prints the rates. Forced,
on 294 spans of 68 maps: the solver's sequence is reached on 276, ranks first on 22 of the 25 spans with several
routes, takes the solver's exact ticks on 175, and lands within 0.25 of the solver's landing along its last jump
on 229. 269 of the 277 chain plans exist in the exact replay below.
`python research/learned-search/plan_check.py FORCED.json OUT.json [--faster N]` replays each chain plan (its run
ticks and flights per jump, from the landings) exactly in the horizontal plane with every tick's direction free
and reports the best support slack: positive means the plan exists, walls and vertical motion aside. On seed 1's
opening it gives 0.026; without the run tick, or with the last flight a tick shorter, -0.126 and -0.115.

## Guide points from solves

`frame_facts tight REPORT OUT` (C++, links `pkc_core`) writes one JSON line per feasible record of a saved solve.
It rebuilds the record's numerical problem from its witness, as the independent replay does
(`search/application.hpp` `witness_problem`), and checks that replaying the witness facings reproduces the witness
positions exactly. It also writes the guide points from `pkc/frame/guide_points.hpp`: each tight X or Z row (slack
at most 1e-3) as the block face it binds. A support point is a ground contact's region edge (a landing, a run tick or
the tick before a jump) with its merged top face; an obstacle point carries the tight corners of the cluster it
bounds: the ends of the binding face the player is at or past, or reaches before the next tick. It also writes the route's ground contacts.

`tight_points.py collect LABEL_DIR OUT_DIR` runs it over every run unpacked by `labels.py`.
`tight_points.py summarize LABEL_DIR OUT_DIR` counts reproduction, guide points by kind, how often a take-off binds
its block's forward edge, and the tight corners of each obstacle pass (a jump past a cluster). A take-off is the last ground contact before an airborne tick; its forward edge is
on the axis and side toward the next ground contact. The counts cover every record and each frame's chosen arrival.

## Probing a frame's held strats

These commands check one frame by hand (a strat list, one named route and its solve); they are debugging tools, not
part of the model pipeline, whose candidates come from the model's per-move proposals.

`frame_facts probe CASE ENTRY SET TAKEOFF TARGET OUT MAX_HELD LIMIT SECONDS` builds the held strats over the held SET
(comma list of faces held as one, register S12) from the case's initial state with `pkc/frame/held_strats.hpp`: it
lands on ENTRY (`move:face` or `face`) by an ordinary move, tries run ticks on the set only while no jump onto a face
of the set fits, then run ticks followed by one, two, ... such jumps, all run ticks first (register S15), and keeps
the strats grounded on TAKEOFF. A slab boost between two faces of the set is one of those jumps. The jumps come from
the core's own generators, including grinds and ceiling hops, with the search's interaction gate screening every
program.
Each strat is followed by every way to land on TARGET, and the first LIMIT are each solved once with `solve_program`
(`search/application.hpp`, the production node solve) and their witness's guide points written. `frame_facts choices
CASE` lists every choice the generators build from the case's initial state. `frame_facts sequence CASE MOVES OUT
SECONDS` builds one program by the moves named in MOVES (`|`-separated, as the probe describes them, such as
`grind z+ 1t onto air`) and solves it once with `solve_program`. Each move names the sides its outside rows enter from (`grind x+`), so variants that differ in parkour terms are
separate strats. The solved strats' obstacle sides (`obstacleSides`: each avoidance branch row on the obstacle's
cluster face, with the side's corners) are shared by the frame, and every line gets `facts` per side: the side's
corner nearest the take-off face, the take-off guide point (that face's point nearest the corner), the direction of
progress between them, and per held move its ticks, its offset (how far its rows hold the player off the line of
progress) and its distance from the guide point.

## Training labels

`labels.py` turns exhausted oracle runs into training rows, one per solved decision node and per anchor arrival
(needs the solver's Python environment to read the reports):

```sh
python research/learned-search/labels.py unpack runs/learned-search/labels p2a='runs/learned-search/p2-batch1/seed*/oracle/summary.json' ...
python research/learned-search/labels.py label runs/learned-search/labels
```

A row is `useful` when an arrival its frame continued from (or the route's final arrival) lies below it,
`reachesGoal` when an arrival leading to a complete route does, and `onRoute` for the best route only. Its cost is
the node solves below it, infeasible ones included. The search reopens frames from other arrivals, so frames repeat
by index; the module docstring has the exact definitions. `python research/learned-search/labels_test.py` checks
them on a hand-built run.

`moves_dataset.py collect LABEL_DIR OUT_DIR` builds the per-move dataset the proposal model trains on (plan "Next
steps" 1): `frame_facts moves REPORT OUT` walks each feasible anchor arrival's program from its frame's start, and at
every decision state lists every move the core's generators build there (unscreened) and the one the arrival took
(the move whose jumps, grounded ticks, case events and contacts agree with the arrival's). Each move carries its
facts against the frame's anchor guide point (`pkc/frame/moves.hpp`: kind, ticks, whether it jumps, the face it
lands on, the sides it enters across with whether the departure face reaches past them and their heading against
the direction of progress, its end region, its progress toward the guide point, its offset from the line to it and
its progress along the frame's guide points) and the reason the search's screen rules it out, if it does. Each state
carries its own facts (`state_facts`: its ticks, its trailing grounded and the airborne ticks before them, its face's
depth toward the guide point, its distance to it and the route left). `moves_dataset.py
summarize LABEL_DIR OUT_DIR` joins the taken moves with the arrivals' labels and counts the states that give a real
choice.

`oracle_rerun.py run LABEL_DIR OUT_DIR` reruns every labelled oracle run on the current solver in work-only mode with
search records (`tools.profiling.run --records`, `docs/design/SEARCH_RECORDS.md`), and `oracle_rerun.py compare`
counts the reruns that ended exhausted and found a route of the original's ticks. `frame_facts moves REPORT OUT
RECORDS` then adds each move's record: what the search did with it (`solved_feasible`, `solved_infeasible`,
`solved_unknown`, `physics_impossible`, or `policy` when it was never solved), matched by `move_key` and the parent's
duration. Only the physics classes may label a move; `policy` and unrecorded moves are censored. `frame_facts moves
REPORT OUT RECORDS SOLVE_STATES SECONDS` also solves the states listed in SOLVE_STATES (`{frame, tick}` lines) as the
search solves a node and adds the witness's velocity at the state's end (the node's decision velocity) to their facts.

`move_ranker.py LABEL_DIR MOVES_DIR [OUT_JSON]` (training environment) ranks each decision state's allowed moves
(plan "Next steps" 3): positives are moves taken toward a useful arrival, negatives the other moves the search itself
generated there (the recorded ones with search records, else the rebuilt `offered` flag); it reports top-1, recall at
2 and 3 and mean reciprocal rank for the generators' order, most progress first, and a LightGBM lambdarank model on
the move's and the state's facts with one map family held out per fold (plus two variants: every allowed move a
negative, no state facts), among every allowed move, among the generated ones, and among the exact negatives.
`move_beam.py LABEL_DIR MOVES_DIR CASE PREFIX STAGES OUT_MD WIDTH DEPTH [REFERENCE]` trains that model
on every state and runs a beam over the moves the generators build after PREFIX on a case (`frame_facts expand`: the
end state's moves with their facts and the screen's verdict, no solves), against the route of the frame each state is
in (STAGES: the anchors ahead with their guide points, as the search's guide plan gives them), each variant scored by
its moves'
log-probabilities under the model, with a REFERENCE sequence scored along its own states; `move_beam_test.py` checks
the per-state distribution. `move_ranker_test.py` checks the labels, features and metrics on a hand-built state.

`features.py LABEL_DIR` adds baseline features from recorded solver values only: the parent's solved state (the
hold decision comes before the candidate's own solve) and what the candidate's program fixes beforehand.
`train.py LABEL_DIR` (needs LightGBM and numpy, a separate environment from the solver's) trains a hold model with
one map family held out per fold and replays the recorded frame trees under hold thresholds; `train_test.py` checks
the replay. Results: [results/hold-model-baseline.md](results/hold-model-baseline.md). The model saves 25.6% of
node solves with no frame changed, against 22.9% for holding by ticks rank. `features.py plans LABEL_DIR AUTO_ANCHORS`
adds a bare-bones lookahead from the automatic-anchor jump graph (fewest jumps and air ticks to the frame's anchor,
whose edges now carry their shortest airtime); it does not improve the holds.

`time_profile.py collect LABEL_DIR` splits each run's search time into stages from the timers the run already saved
(transition timestamps, node-solve elapsed); `summarize` prints the shares. `sample_profile.py run CASE OUT_DIR`
reruns a case uninstrumented under macOS `sample` (the DFS is native, so Python timers cannot split it) and `table`
splits its native stacks by step and kind of work. Results: [results/time-profile.md](results/time-profile.md).
Generation is 77% of search time and node solves 31%; replays count savings in seconds (181 ms per solved node in a
held subtree, 32 ms per infeasible solve).

## Build and test

From `standalone/`, after building the native core as the [runbook](../../docs/RUNBOOK.md) describes (the
solves need `build/native/cpp/pkc_solve` and `pkc_report`):

```sh
cmake -S research/learned-search -B build/learned-search
cmake --build build/learned-search -j3
ctest --test-dir build/learned-search --output-on-failure
```

`make_case_test` rebuilds Real11 and every file in `calibration/` and compares them with the
files field for field (provenance excluded). `ip_generator_test` checks hop placement, the
collision check and seed repeatability. `auto_anchors_test` checks the reach bound against the wiki's
airtime and longest-jump tables, the hop period under a ceiling, a head-hitter runway reaching past flat momentum, the edges' shortest airtimes (flat, slab boost, grind) and the dominator chain on small courses. `launchpad_generator_test` checks the
templates' geometry in every heading, the turnaround angle over its dial and the collision rules. `genome_test` rebuilds a generated map from its genome block for block and places each kind of
distractor. `guide_points_test` checks the bend at a pillar corner, route enumeration, and the natural-jump chain against four spans of the oracle's own solves (a run-up, a hop under a ceiling, a jump 0.5 up, and a hop back from rest).

## Calibration cases

`calibration/straight{2,4,6,8}-{anchored,open}.json`: straight +Z courses of full 1x1x1
blocks with gaps alternating 2 and 3, start on `b1`, landing on the last block. "anchored"
declares every block between start and goal; "open" declares none. On 2026-11-23 at
`5cb0d44f` (Python mode, `tools.profiling.run`, 60 s and 300 s) every case ended `exhausted`
with replays passing; anchored and open found the same ticks with the same solver calls (12,
36, 60 and 84 ticks; 1, 3, 6 and 9 calls), the slowest search took 2.41 s. Real11
`physical-anchors.json` with and without its anchors also matched: 64 ticks, 39 calls.
