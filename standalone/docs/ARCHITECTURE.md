# Architecture and execution flow

The solver is the C++ under `native/cpp`; nothing in it depends on the working directory. The
[code map](CODE_MAP.md) lists every file with its purpose, [layout](LAYOUT.md) the ownership of each root, the
[execution reference](ANCHOR_SEARCH_EXECUTION_REFERENCE.md) the combinations, pruning and dispatch boundaries, and
the [runbook](RUNBOOK.md) the entry points. Paths below are under `native/cpp/src` (headers under
`native/cpp/include/pkc`).

The solver's search is the [anchor DFS](design/ANCHOR_POLICY_DECISIONS.md): caller-declared required anchors,
or one open span when there are none. Geometry keeps physical contact and passage alternatives; backward soft guide
objectives and the movement/constraint/numerical pipeline decide feasibility. Inter-block returns are excluded;
repeated jumps on the current face are generated. `pkc_solve --search backward` runs the
[backward search](design/BACKWARD_SEARCH.md) (`search/backward/`) instead: the whole course at once, from the goal back,
with the same generators, repair loop, tick solver and final replay. A run uses one search, never one after the other.

## The three layers

1. **Geometry and anchor faces.** `spatial/surfaces` builds one `SceneGeometry` per scene, once, when the scene is
   decoded, and the scene holds it: the face table (every merged player-space face, uniquely named) with each
   face's edges, touching faces and step neighbours
   ([scene surfaces](design/SCENE_SURFACES.md)). The anchor adapter (`search/anchors/adapter`) turns the anchor faces
   into one frame goal at a time (a landing on a face) and builds the guide plan with its encounter groups
   (`search/anchors/policy`). An anchor guide point is a soft objective and turn cue, not a solver wall; the geometry
   alone does not decide dynamics, contact schedule or travel time.
2. **Discrete program.** `movement/generation` and the normal, stepping and ceiling generators build each move
   whole, from the ground to its landing, out of the launch's transfer table (`movement/transfer_table`, which
   simulates each move once); `program` appends a choice to an original-state program by joining its trace. The
   interaction gate (`reachability/service`, `gate`) shares program preparation, reach envelopes and
   screens. Before generation it skips the faces out of one flight's reach, by the launch face's reachable-faces
   table, and steps skip the tops out of one step's reach, by step neighbours; the scene's face table built both up
   front (a pretend face's table and each launch's transfer table are built on first use).
   The gate builds a typed one-program route directly from the scene and program, using the shared start-support,
   contact-event and movement-unit checks; JSON is used only when serializing the preparation. A plan's support
   checks carry `SupportKind`: the initial support, then each landing.
   Physical selectors share `Axis` and guide moves pair an axis with a direction. Constraint rows use
   `ConstraintMode` for coordinate, facing and cross-axis rows; `MovementPhase` identifies a state or collision
   sweep. Encounter sides use `EncounterAxis`, whose `XZ` corner has two physical axes rather than one.
   Prepared scenes use `SceneModel`; profiles, routes and comparison labels share `LandingPhase` for the
   pre- or post-movement landing state. Their names are converted at serialization boundaries.
3. **Continuous solve and validation.** Coefficients come from tables generated from the Java movement compiler
   (`coefficients`); the finite-scene and footprint checks are `scene/static_collision` (on the face table:
   [collision on faces](design/SCENE_SURFACES.md#collision-on-faces)) and `scene/geometry`, held to the Java
   compiler's replies by the movement-compiler fixture ([testing](TESTING.md)). A node solve
   (`search/engine`) runs the repair loop (`search/repair`), which chooses concrete contact and avoidance rows
   (`constraints/variants`, `constraints/encounters`) and solves each on the disk relaxation
   (`numerics/disk`, `numerics/tick_solver`); an alarmed candidate goes through the post-alarm pipeline (`numerics/post_alarm`) or IPOPT
   (`numerics/solver`, which runs the worker process `numerics/worker`), per the case's `post_alarm` setting.
   Scalar validation (`validation/`) checks every witness independently, and the scene check replays it.

## The solve, end to end

`pkc_solve` (`tools/solve.cpp`) runs one task through the solve entry (`search/application`): it validates the
scene, goal and explicit caps once (`prepare_search_task`, which refuses ladder scenes and wall hits), carries them
as a `SearchTask` through `find_checkpoint_route`, builds the services (work
budget, compiler, gate, node solves, transfer-time bounds, final replay), and runs the anchor DFS loop
(`search/dfs_search`). The loop owns the typed search state (`search/dfs_state`) and works frame by frame:

1. the frame's movement frontier (`search/frontier`) expands each movement type's proposals (`search/node`):
   generate, screen, accept and link;
2. waiting siblings are taken together: each gets a decision check (`search/dfs`, one node solve), then the
   competitive ones are expanded, best first; a landing or arrival a faster path can match is
   dropped (`beaten_by`, `search/node`);
3. once the frame's whole queue is examined, it chooses by fewest ticks, then objective, and re-solves the chosen
   witness at full strength before committing to it
   ([frame-end re-solves](ANCHOR_SEARCH_EXECUTION_REFERENCE.md#numerical-backend-and-frame-end-re-solves)).

The input boundary also resolves execution budgets, discovery limits and the scene's anchor policy into typed
settings. The session loop receives these records; it does not parse fixture settings. Post-alarm selection uses
the `PostAlarm` enum, encoded by its name only at input/output and identity boundaries.

Search returns an owning typed result containing its state, session summary and totals, or an interrupted result.
The solve boundary replays its typed incumbent on the task's scene before serializing the final report. The
writers read those same records; search orchestration does not read its serialized output to continue computing.

The report and checkpoints are written by the checkpoint store (`io/store`); `--records` adds the
[search records](design/SEARCH_RECORDS.md) (`io/search_records`).

The solve entry constructs its zero-input `Program` directly from the typed scene initial state. The DFS root and
transfer-bound approaches share this builder.

Every node solve starts at the original state with all earlier facings free. Feasible rows, selected contacts and
yaw seeds carry forward; endpoint, velocity and facing equalities are not introduced. A failed child never assigns
a status to an unqueried ancestor. Hard-jump latches are global and survive backtracking; slower comparable
hard-anchor arrivals are deferred unless protected (more J, or fewer R / fewer A in a turnaround) and restored one
at a time when a continuation fails ([decisions](DECISIONS_AND_PLANS.md)).

## Persistence and identity

The **outer search** selects discrete programs; its state holds generated, deferred, active and terminal work. The
**inner repair search** explores fixed constraints for one program; its state holds pending, seen, in-flight and
completed branches, accepted results, guesses, the constraint generator's state and logs. Saving only programs loses
repair progress; saving only repair state loses ungenerated programs.

Resume requires matching model and context identity (`search/identity`): horizon, goal and objective,
geometry, inputs, contacts and coefficients. The solve identity takes typed program, objective and evaluation
options; its hash builder owns their JSON encoding. A longer child is a new numerical problem, not a continuation of its
parent's queue. The solve entry checks the saved state's versions and context digest before resuming; a
checkpoint from another version is refused ([checkpoint storage](CHECKPOINT_STORAGE.md)). IPOPT's internal state is
not saved.

The search does not prove global dynamic reachability or optimal time.
