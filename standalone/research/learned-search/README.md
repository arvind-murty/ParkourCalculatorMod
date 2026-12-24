# Learned search: data tools

Tools that build training data for a model that proposes, frame by frame, the few candidate strats worth solving.
The bulk data comes from generated maps solved by the exhaustive anchor search (the oracle); real maps are for
evaluation only. The C++ tools build on the native core (`native/cpp`), whose CMake project this one includes; the
Python scripts read the solver's outputs. `frame_facts` is stale: it no longer builds against the current core and is not
maintained.

The pipeline: generate maps (IP and Launchpad tiers, the MAP-Elites archive), anchor them automatically
(`auto_anchors`), solve each with the oracle in work-only mode with search records (`oracle_rerun.py`), label the
search tree (`labels.py`), and walk each arrival move by move against the moves the generators offer
(`moves_dataset.py`, `frame_facts moves`). Moves carry no facts yet, and no model exists.

## Cases

`make_case` writes a case in the `cases/real11/physical-anchors.json` format. A case's geometry, endpoints, anchors,
initial state, objective, movement types, time and solver-call budget come from the caller; every other field is
Real11's, so generated maps solve under the same policy. Numbers keep their int or float kind (`pkc::Num`), because
request digests distinguish `1` from `1.0`.

`calibration/straight{2,4,6,8}-{anchored,open}.json` are straight +Z courses of full blocks with gaps alternating 2
and 3, start on `b1`, landing on the last block; "anchored" declares every block between start and goal, "open"
none. They are `make_case_test`'s golden files.

## Infinite Parkour tier

`ip_generate --seed N --out DIR --standalone DIR --python PATH` builds one full-block course. Hops follow IP-Reborn
at `32de1930` (`src/main/resources/generation.yml`: distance weights {1: 10, 2: 55, 3: 34, 4: 1}, height weights
{+1: 20, 0: 65, -1: 10, -2: 5}; `generator/ParkourGenerator.selectNext` and `JumpOffsetGenerator`: an upward hop
shortens its distance by its height, sideways offset from the per-(height, distance) table with normal weights, sd
1). Additions: block lengths 1 to 5 along the heading, a 90 degree turn with probability 0.1, and a headroom collision
check. Course length is drawn from 3 to 10 blocks.

A hop is accepted when the anchored solve of the course so far (every block anchored, 30 s, normal movement only)
finds a route that passes its replay; it is redrawn up to 8 times, then the course ends. Solves run as
`tools.profiling.run` subprocesses, which drive `pkc_solve`. Per seed: `map.json` (anchored), `map-open.json` (no
anchors), `proposals.jsonl` (every draw and its outcome) and `solves/`. A seed regenerates the same bytes as long as
each solve's outcome does. `ip_batch.sh OUT FIRST LAST [JOBS] [ORACLE_SECONDS]` generates a seed range and runs the
unanchored oracle on each map; `ip_report.py` writes the batch report. Batch evidence:
[results/ip-seeds-1-50.md](results/ip-seeds-1-50.md).

## Launchpad tier

`launchpad_generate --seed N --out DIR --standalone DIR --python PATH [--techniques a,b]` builds one course as a
rhythm of 3 to 8 hop templates, each tagged with a technique: `jump` (flat, one up or one down), `momentum` (a
four-cell run-up, then the gap), `head_hitter` (the run-up under a 2 or 2.5 block ceiling), `neo` (a wall across the
straight line), `slab` (half a block up or down), `stepping` (a half block directly ahead) and `turnaround` (the
landing two cells back and to one side). Movement types `normal`, `stepping` and `ceiling`; `maxInputs` 400.

A template's gap is its difficulty dial: bisected (4 probes, 1/16 grid) with the anchored solve of the course so far,
then placed at the found edge less a sampled margin (0 to 8/16). The placed hop's witness must use the technique
(`technique_used`, read from `routes.json`: a ceiling hit on the hop's ceiling, a wall hit or side row at the wall, a
stepping case on the landing, three ticks on a momentum runway or two jumps from it); otherwise the widest passing
probe whose witness did is placed, else the template is redrawn (up to four times, then the course ends). Per seed:
`map.json`, `map-open.json`, `proposals.jsonl` (every probe) and `solves/`. `launchpad_batch.sh OUT FIRST LAST [JOBS]
[ORACLE_SECONDS]` generates a seed range, writes `map-auto.json` with `auto_anchors`, runs that oracle and writes the
report with `launchpad_report.py`. Batch evidence: [seeds 1 to 50](results/launchpad-seeds-1-50.md),
[seeds 51 to 100](results/launchpad-seeds-51-100.md).

Limits:
- `turnaround` has no technique check (`technique_used` accepts any witness), and its hops do not produce search
  turnarounds: the automatic anchors need not land on the turn, so the guide plan never turns there. Of the 467
  labelled oracle runs, one (archive map `i301`) has a search turnaround.
- Probes run with wall-clock deadlines, and a probe that ends at the deadline counts as failing, so a gap edge is the
  solver's best found within 30 s on the machine's load, not a feasibility edge. Most head-hitter probes end there.
- `stepping` rarely passes its check: once a plain jump onto the step finishes, the single-jump latch drops every
  stepping finish (`stepping_during_hard_transfer`, deferred-work row S14).

## Archive (MAP-Elites)

`archive_run --seeds DIR --out DIR --standalone DIR --python PATH --iterations N --seed S [--oracle-seconds 30]`
searches for hard maps around a `launchpad_batch.sh` run. A map is a genome (`genome.hpp`): its placed hops
(`provenance.hops`, template and gap) and its distractor blocks, so a mutant is rebuilt hop by hop instead of
re-bisected. Distractors hang off a route landing: a `decoy` two blocks of air beside it, a `parallel` landing beside
the way to the next one, a `shortcut` past the next one. Each iteration mutates a random elite (jitter one gap by
1/16 or 2/16, add or remove a distractor, or swap one hop's template at its easiest gap), rejects collisions,
verifies the anchored witness (route landings anchored, distractors never; an added distractor may not slow it) and
scores the auto-anchored oracle. Cells: distinct techniques, route landings (3-4, 5-6, 7-8, 9+) and turnaround
template hops (0, 1, 2+). `archive_compare.py` builds the same cells from random maps generated for the same wall time.
Evidence: [120 iterations](results/launchpad-archive-120.md), [400 iterations](results/launchpad-archive-400.md).

Fitness is the oracle's solver calls when it ends `exhausted` with a route; other maps go to an unsolved pool and are
never scored. So the archive keeps the maps the current search finds costliest, and drops maps the oracle cannot
exhaust.

## Automatic anchors

`auto_anchors --input CASE --output CASE [--plan PLAN.json] [--margin M]` replaces a case's anchors with the
user's convention, the next block every route is guaranteed to land on: the dominators of the goal in a block jump
graph. It is a rough guide, not the solver's physics: an edge A to B exists when the gap between their tops (wiki
form, sqrt(max(0, dx - 0.6)^2 + max(0, dz - 0.6)^2)) is within the longest jump for that height from A's launch-speed
bound, plus a margin (default 0.25). Distances and speeds are the wiki's closed forms
(`docs/reference/mcpk/01-movement-formulas.md`, largest jump bonus and multiplier); at flat momentum they fall
0.00006 to 0.00017 short of the longest jump per tier (`docs/reference/mcpk/05-status-effects-tiers-jumps.md`), so
the margin is what covers the estimate's error. Past 17 ticks each tick adds 0.4.

A node's speed bound is the larger of the speed limit of hopping on it and the speed a jump carries in:
- hopping: every 12 ticks on open ground; under a ceiling, the shortened hop (every 3 ticks under a ceiling 2 above);
  a ceiling less than a jump rise above standing height also allows a grind, a 2-tick hop;
- carried in: the speed after the shortest flight the jump could have (a hop cut short by the launch's ceiling, or a
  2-tick slab or stair boost onto a top up to 0.6 above), from the launch's own bound; the start also keeps the
  case's initial speed.

Edges and speed bounds grow together until neither changes. The graph ignores obstacles, which only adds edges.
Blocks whose tops at one height are less than 0.612 apart form one node; such a node cannot be named as an anchor and
is reported instead. `--plan` also writes each node's hop period and speed bound.

`reach_check.py AUTO_ANCHORS_BINARY OUT_JSON ROOT...` checks the graph against solved routes: every feasible route
under ROOT must move between landing blocks along graph edges (stepping-case touches count; a grind names its ceiling,
so it does not). Over every saved solve (139,637 steps) one step is off the graph: a generation probe that jumps with
head-hitter momentum and blips onto the far block, beating the speed bound. Run it on new head-hitter and turnaround
maps. Anchored oracles can be slower than open ones although the open route lands on every automatic anchor (IP seeds
27, 34 and 40, 1 to 3 ticks): that is the anchored search's frame-by-frame policy, not the anchors. Evidence:
[results/ip-seeds-1-50-auto-anchors.md](results/ip-seeds-1-50-auto-anchors.md).

## Oracle runs and labels

`oracle_rerun.py run LABEL_DIR OUT_DIR` reruns every labelled oracle run on the current solver in work-only mode with
search records (`tools.profiling.run --records`, `docs/design/SEARCH_RECORDS.md`); `oracle_rerun.py compare` counts
the reruns that ended exhausted with the original's ticks.

`labels.py` turns exhausted oracle runs into rows, one per solved decision node and per anchor arrival:

```sh
python research/learned-search/labels.py unpack OUT_DIR SET=GLOB...
python research/learned-search/labels.py label OUT_DIR
```

`unpack` keeps only runs that ended `exhausted` with a route, so maps the oracle cannot exhaust carry no labels. In a
frame the solved nodes form a tree; each arrival hangs under the nearest solved node above it. A row is `onRoute` when
the run's best route lies below it, `reachesGoal` when an arrival leading to a complete route does, and `useful` when
an arrival the search continued from does (81% of arrivals are useful, 57% on the route, in the 467 reruns). The
module docstring has the exact definitions; `labels_test.py` checks them on a hand-built run.

## Moves along each arrival

`frame_facts moves REPORT OUT [RECORDS]` walks each feasible anchor arrival's program from its frame's start. At every
decision state it lists every move the core's generators build there (unscreened), named by `frame::describe`, with
its generator, the reason the search's screen rules it out (or null), and which of them the arrival took (the move
whose jumps, grounded ticks, case and contact events agree with the arrival's and whose rows are all among its rows).
Every grounded tick is a state, so single run ticks are moves. With RECORDS, each move carries what the search did
with it (`solved_feasible`, `solved_infeasible`, `solved_unknown`, `physics_impossible`, or `policy` when never
solved), matched by `move_key` and the parent's duration; a key shared by two parents at one tick can return the other
parent's fate. `moves_dataset.py collect LABEL_DIR OUT_DIR` runs it over every unpacked run (skipping outputs that
exist); `summarize` counts the states that give a real choice.

## Natural jumps of the offered moves

`frame_facts natural REPORT OUT [FINAL...]` walks each feasible anchor arrival as `moves` does (the same offered moves and the
same taken test). At every decision state it writes every move offered there, with the search's screen reason, its
airtime and, for a jump, its natural jump (`pkc/frame/natural_jump.hpp`): from the arrival's solved state at that
tick toward the frame's anchor guide point, under the move's own rows (its landing and contact regions, from the
program's rows after the decision) and the per-tick coefficients of the gate's analysis of the move's program. The
anchor guide point is what the search aims its node objective at before any move is chosen, so the target carries
nothing of the choice. Each jump also gets a second natural jump (`contact`) aimed at the first contact guide point
(`pkc::frame::contact_guides` on a rebuilt route) after the jump's own landing: the first guide that starts a new
stay (consecutive ticks on one face) at or after the landing, so a jump never aims at the face it lands on, or
the anchor guide point when none follows. The guides are the route's own on the chain of each FINAL record (the
route's final arrivals, back frame by frame to the first), so a jump that ends its arrival still aims where the route
goes next, and the arrival's own elsewhere. On those chains `contact` also has `sweep` (`pkc::frame::sweep`, below),
each turned heading checked as the search's repair checks a candidate (`check_geometry` on the record's witness up to
the decision, then the turned jump): something it clips between the decision and its landing is in its way, named by
the face the check clipped and its cover rectangle, with that rectangle's two ends as corners (`face_corners`); a
failure with nothing clipped (a landing off its block) or the landing move clipping a side face whose rectangle tops
out at the landing's height (`landing_floor_side`) is only noted (`sceneReason`). `natural_jumps.py collect LABEL_DIR OUT_DIR` runs it over every unpacked
run with its finals (`natural_jumps.py finals LABEL_FILE` prints them, `labels.final_records`); `summarize`
ranks each route's taken jumps among the offered jumps the screen passes, by each score, and counts the run-tick
states where an offered jump already fits ([results/natural-jumps.md](results/natural-jumps.md)). `natural_jumps.py
sweep LABEL_DIR OUT_DIR TIGHT_DIR` checks the route jumps' sweeps against the solves: the obstacle corners the solve
holds tight (TIGHT_DIR: `frame_facts tight` per run) against the obstacle stops' corners, the landing stops against
the solved landings, and the taken jump's rank by its best option.

## The route solved one jump at a time

`frame_facts loop REPORT OUT SECONDS FINAL...` walks the chain of each FINAL record as `natural` does (a record on two
chains belongs to the first) and gives every decision state a start of its own instead of the search's finished
witness: the initial state at tick 0, the parent record's witness at a later frame's first state (the search's arrival
solve, which keeps the search's own objective), and elsewhere a `solve_program` of the route's program up to that
state for SECONDS with a coast objective: the coast point (position + A * velocity) along the direction from the
centre of the face the program ends on (`AnchorScene::decision_point`) to the route's next contact guide point (the
frame's anchor guide point when none follows), A the travel share of the start velocity up to that guide's tick at the
route's frictions (`travel_radii` from speed 1, as `natural_jump` takes its coast point). Once a chain is solved,
every state with a start gets its moves exactly as `natural` writes a route state (one shared function), from its own
start, its sweeps checked on its own start's path; each jump also gets `momentum`: the natural jump and sweep toward
the momentum point of the held strat the route enters next (the first starting after the state). Held strats are
found backward from each leaving jump (a jump that is not a join and lands elsewhere; joins are `stepping` moves and
jumps of 3 ticks or fewer): the moves before it are held while each is a join with the take-off support at one end
(its other end joins the held set, which grows no further) or has both ends in the held set. The momentum point is
the position at the strat's start in the start source of the leaving jump's landing state (the final record's witness
when that jump ends the route), with {target, heldStart, leavingTick, heldMoves}. One line per route state: frame,
tick, record, target, start, taken, moves and `loop` {source (`initial`, `parent_witness` or `solve`), status,
seconds, objective, value, shift (from this start to the record witness's state, in position and velocity)}.
`natural_jumps.py loop LABEL_DIR OUT_DIR SWEEP_DIR` checks it: solves by source, the taken jump's rank from the loop's
starts beside the witness starts of the sweep (SWEEP_DIR), and the fit toward the momentum target against the contact
target ([results/natural-jumps.md](results/natural-jumps.md)).

## Guide points from a solve

`frame_facts tight REPORT OUT` writes one JSON line per feasible record: its numerical problem rebuilt from the
witness as the independent replay does (`search/application.hpp` `witness_problem`), whether replaying the witness
facings reproduces its positions exactly, its guide points (`pkc/frame/guide_points.hpp`) and its tight points.
`guidePoints` maps every X or Z row before solving to one face, by its name: an obstacle row names the face it holds
the player off (`avoidance:<face>`, `walk_off:<face>`, `earlier_floor:<face>`, `unplanned_stair:<face>`), with that
face's corners on the row's side; `contact:region` is the region edge of a contact event (support, ceiling or wall)
with the event's face; `initial:0:<axis>:lo|hi` bounds the start face. `tightPoints` keeps the rows with slack at most
1e-3, and an obstacle's corners at the witness's feet height that the player is at, past or reaching. Rows of the named
movement cases, unnamed route rows and a contact's own avoidance rows stay unmapped. `tight_points.py collect` and
`summarize` run it over the unpacked runs ([results/tight-points.md](results/tight-points.md)).

`pkc::frame::contact_guides` turns the route's contact events (the take-off floor, landings and steps, ceilings,
walls) into distinct guide points in tick order: each region's point nearest the next one's, the last one's nearest
a point past the sequence, so a landing's point is the edge of its region toward where the route goes next. The point
is the nearest over the region's rectangles, by the rule the search's objective uses (`pkc::contact_point`).
`pkc::frame::face_corners` gives the corners a player passes a face around: a side face's two ends (over its cover
rectangles at a given height), or a top or underside's edge on a row's line.

`pkc::frame::natural_jump` (`pkc/frame/natural_jump.hpp`) is the natural jump: one heading held at full
acceleration through a jump's ticks (the relaxed model's magnitudes and frictions), aimed from the coast point at the
next guide point. The jump's own rows (landing region, ceiling region) never turn it: the guide point decides which
side of each region is tight. Fit is a weighting that falls off with how far the aimed jump misses: per constrained
state, 1 less its distance from that tick's region over its distance from the start (1 when every row is met, floored
at 0), whether it overshoots, falls short or passes beside the region; miss is the worst row violation; `fitTick` is
the state whose region sets fit (which constraint binds). Its positions and velocities equal the core's replay of the
heading exactly. `natural_jump_at` is the same jump held at a given heading.

`pkc::frame::sweep` (`pkc/frame/sweep.hpp`) turns the natural jump's heading off its aim, 5 to 90 degrees left and
right in 5 degree steps, each heading checked by a caller's scene check. Per side it walks from the aimed heading
until a heading is clear with fit 1 and keeps its stops: an obstacle cleared (with the obstacle's corner the path
passes), the first full landing (with the region edge it lands against), or, when the side never lands, its best
fit. Stops are refined by 3 bisection steps. It presents every sample and stop with its fit, turn and distance and
picks none: weighing fit against aim is the model's.

`frame_facts sequence CASE MOVES OUT SECONDS` builds one program from the case's initial state by the moves named in
MOVES (`|`-separated, as `frame::describe` names them, such as `grind z+ 1t onto air`) and solves it once with
`solve_program`, writing the status, the witness's guide points and the obstacle sides its repair state keeps (a
side solved infeasible and dropped is kept only by its branch key, so it is not listed). Several
choices share a description and the first variant that passes the screen is built, so an entry or obstacle side can
differ from the one meant; the solve uses the route's own objective, not the search's node objective.

## Probing a frame's held strats (prototype)

The minimum held tick prototype, restored as it was before its deletion so it can be reworked toward PLAN step 5's
ladder. It enumerates instead of finding the fewest run ticks by solving, and caps run ticks below the shortest hop.

`frame_facts probe CASE ENTRY SET TAKEOFF TARGET OUT MAX_HELD LIMIT SECONDS` builds the held strats over the held SET
(comma list of faces held as one, register S12) from the case's initial state with `pkc/frame/held_strats.hpp`: it
lands on ENTRY (`move:face` or `face`) by an ordinary move, tries run ticks on the set only while no jump onto a face
of the set fits, then run ticks followed by one, two, ... such jumps, all run ticks first, and keeps the strats
grounded on TAKEOFF. A slab boost between two faces of the set is one of those jumps. The jumps come from the core's
own generators, including grinds and ceiling hops, unscreened. Each strat is followed by every way to land on TARGET,
and the first LIMIT are each solved once with `solve_program` and their witness's guide points written. The solved
strats' obstacle sides are shared by the frame, and every line gets `facts` per side: the side's corner nearest the
take-off face, the take-off guide point (that face's point nearest the corner), the direction of progress between
them, and per held move its ticks, its offset (how far its rows hold the player off the line of progress) and its
distance from the guide point. `frame_facts solve CASE PROBES OUT SECONDS` re-solves a probe's lines.

## Legacy

Unverified but potentially useful: kept for profiling the search again; verify before relying on their output.
- The time profile: `time_profile.py`, `sample_profile.py` ([results/time-profile.md](results/time-profile.md)).

## Build and test

From `standalone/`, after building the native core as the [runbook](../../docs/RUNBOOK.md) describes (the solves need
`build/native/cpp/pkc_solve` and `pkc_report`):

```sh
cmake -S research/learned-search -B build/learned-search
cmake --build build/learned-search -j3
ctest --test-dir build/learned-search --output-on-failure
python research/learned-search/labels_test.py
```

`make_case_test` rebuilds Real11 and every calibration case and compares them field for field (provenance excluded).
`ip_generator_test` checks hop placement, the collision check and seed repeatability. `auto_anchors_test` checks the
reach bound against the wiki's airtime and longest-jump tables, the hop period under a ceiling, a head-hitter runway
reaching past flat momentum, the edges' shortest airtimes and the dominator chain on small courses.
`launchpad_generator_test` checks the templates' geometry in every heading, the turnaround angle over its dial and the
collision rules. `genome_test` rebuilds a generated map from its genome block for block and places each kind of
distractor. The core's `frame` module is tested in `native/cpp/tests/frame/`.
