# Standalone agent entry point

This file is the entry point for work in `standalone/`. Start with the user's task and read only the supporting documentation needed for it. Current tasks, branch names, implementation plans and experiment status belong in the linked documentation, not here.

## Scope and checkout

Standalone work uses this file's guidance. Read the repository-root `AGENTS.md` and the affected module's guidance only when the task actually touches the mod: inspecting or changing its source, reusing its physics or constraint APIs, or integrating with its UI, simulation or loaders. Ordinary standalone solver, documentation and experiment work does not require the root instructions or mod-wide build/test gates.

Work in the checkout where the session started. If the path is symlinked or a command needs the repository root, use `pwd -P` and `git rev-parse --show-toplevel` to identify the physical worktree. Resolve parent-repository references there; do not switch to another checkout based on an old path in a document. Preserve unrelated edits.

## Orientation

Use [current state](docs/CURRENT_STATE.md) for ongoing work and [decisions and plans](docs/DECISIONS_AND_PLANS.md) to distinguish implemented behavior, approved changes, deferred ideas and historical proposals. A linked plan is context, not an instruction to begin that work. Verify relevant claims against the current code.

| Need | Read |
| --- | --- |
| New Codex/Claude/Antigravity sessions, worktrees and branches | [Agent setup](docs/AGENT_SETUP.md) |
| Current capabilities, status and focus areas | [Current state](docs/CURRENT_STATE.md), [decisions](docs/DECISIONS_AND_PLANS.md) |
| Before comparing speed; where solver time goes and what speedups must preserve | [Performance](docs/PERFORMANCE.md) |
| Deferred work and resumption pointers | [Deferred-work register](docs/DEFERRED_WORK.md) |
| Immediate Real11 questions | [Real11 guide](docs/REAL11_GUIDE.md), then linked candidate/question/call ledgers |
| Code structure and function flow | [Architecture](docs/ARCHITECTURE.md), [code map](docs/CODE_MAP.md) |
| Run, resume, build helpers, replay/export | [Runbook](docs/RUNBOOK.md) |
| Before running or writing any test: which to run when, course sets, fixtures | [Testing](docs/TESTING.md) |
| Interpret output or debug failure | [Results and debugging](docs/RESULTS_AND_DEBUGGING.md) |
| Write a fix or add a case | [Development](docs/DEVELOPMENT.md) |
| Reuse mod physics/constraints | [Mod references](docs/MOD_REFERENCES.md) |
| How upstream's plan search works and compares with ours | [Upstream's plan search](research/upstream-plan-search/README.md) |
| Find any document or tracked file | [Documentation index](docs/DOC_INDEX.md), [code map](docs/CODE_MAP.md), `git ls-files -- <dir>` |

## Working practices

- You own this code. Before implementing a feature, make sure it does not already exist: search the native core, tools and research code for the concept under its domain names, and reuse what is there wherever possible.
- Work in player space, everywhere: when thinking about a scene, when explaining it to the user and in code. Block names are shorthand; what a move depends on is how the player's box (0.6 wide, 1.8 tall) meets the blocks: their boxes expanded by the player's half-width and height, merged into faces (coplanar tops less than a player's width apart are one face, touching solids one obstacle cluster) and clipped where a taller neighbour blocks ([scene surfaces](docs/design/SCENE_SURFACES.md)). A ceiling, support or obstacle acts over that expanded region, not up to its block's edge: a ceiling block that ends at a support block's edge still covers a 0.6-wide strip of the support's face. Every geometric quantity (faces, edges, covers, points, footprints, reach) is in player space; the core computes it once (`SceneGeometry` expanded boxes and clusters, `contact_options` merged faces and regions), so read it there and never derive an edge, ceiling, landing or obstacle from raw block coordinates or add the half-width again. The half-width is physics; heuristic margins that happen to equal it (`turnaround.spatialMargin`) are separate settings.
- Once blocks are merged into faces, label the faces and use only those for the rest of the solve: rows, anchor guide points, facts, records and reports carry the face's name from the face table, never block ids or solid indices. New feature work starts from faces.
- When the user says "block", they almost always mean a face. If which face (or which part of it) is not clear from context, ask before acting on it.
- Before any claim about movement timing (jump, landing, grounded tick, airtime, which phase meets a face), read the [tick terminology](docs/design/STEPPING_CASES.md#tick-terminology) and write the move out tick by tick in its terms: each position state, its label (J, L, G), its feet height, and the input whose Y, X and Z phases move it. Check the result against the simulation, case conditions or a test that encodes it, never against a recollection of Minecraft movement.
- Work on what the production solve runs. Ladders (`movement/ladder/` and ladder geometry) and authored route input (hand-written contact events, passages) are not in production, and neither is anything else the production solve never reaches. Intentional wall hits are in production in the backward search only. In the forward search no planned contact is sideways (its planned contacts are landings and ceiling hits), so there code that serves a planned sideways contact, such as the repair's zero clearance at one (`face_clearance`), never fires: don't account for it. Don't change, extend, test or plan around them unless the user asks; a change elsewhere leaves them as they are.
- Reuse existing models, movement/constraint builders and validation paths. Read the affected module's conventions before changing behavior; keep fixture-specific data out of generic algorithms.
- Follow the [feature workflow](docs/DEVELOPMENT.md#keeping-the-codebase-clean) for every implementation: identify the existing owner and callers, keep shared rules in one implementation, and use the [layout](docs/LAYOUT.md) to place production code, tools, research and data.
- Finish features with a cleanup review: remove superseded paths and temporary instrumentation, check dependency boundaries, run appropriate tests, and update affected documentation. Commit coherent working features with their related tests/docs/fixtures; documentation-only work does not require a commit.
- Read the [testing guide](docs/TESTING.md) before you run or write a test. Run focused standalone checks and widen according to the affected scope. For a suspected bug or a changed rule, work out from the code what trips it and build a small course that does; random courses come after that and are never the evidence for one rule. Record and compare speed in instructions, never CPU or wall time ([measuring](docs/PERFORMANCE.md#measuring)). Rebuild helpers only when needed; launch Minecraft or run mod checks only when the task calls for them.
- Distinguish numerical feasibility, scene validation and executable replay. A timeout, cap or local solver failure is not an infeasibility or optimality certificate.
- Answer any question about a solve with a detailed, human-readable Markdown report file. Run the solve, or regenerate the report for an existing one, with the [solve report commands](docs/RUNBOOK.md#run-a-solve-and-report-it) ([what it contains](docs/RESULTS_AND_DEBUGGING.md#solve-reports)), then reply with the report's absolute path and a short summary.
- Solve artifacts are huge: never print `report.md`, `report.json.gz`, `nodes.json`, `requests.json` or fixture JSON whole. Grep `report.md` for the node or line in question, and read the others with a small script that prints only the fields you need ([safe inspection](docs/RESULTS_AND_DEBUGGING.md#report-layout-and-safe-inspection)).
- Preserve historical evidence and write new experiment runs to new output paths. Record source revision, settings and validation scope when reporting measurements.

## Keeping docs current

Update docs continually while you work, not at the end. Whenever you read code and
find a doc that is wrong, stale or duplicated, fix or delete it in the same change;
whenever you change behavior, commands, defaults, names or measured facts, update the
owning doc in the same commit as the code.

Each fact has one owner; other docs link to it instead of restating it:

| Fact | Owner |
| --- | --- |
| Current status, branches, focus areas | [current state](docs/CURRENT_STATE.md) |
| Standing user decisions | [decisions](docs/DECISIONS_AND_PLANS.md) |
| Deferred and unapproved work | [deferred-work register](docs/DEFERRED_WORK.md) |
| Test suite and fixtures | [testing](docs/TESTING.md) |
| Timings, hotspots, speedup invariants | [performance](docs/PERFORMANCE.md) |
| Commands and environment | [runbook](docs/RUNBOOK.md) |
| What changed in the solver, by pull request | [changelog](CHANGELOG.md), written with the [open-pr skill](.agents/skills/open-pr/SKILL.md) before a push or pull request |

| Code (under `native/cpp/src` and `native/cpp/include/pkc`) | Owning doc |
| --- | --- |
| `constraints/` (encounters, variants, avoidance) | [avoidance passages](docs/design/AVOIDANCE_PASSAGES.md) |
| `reachability/` | [obstacle relevance](docs/design/OBSTACLE_RELEVANCE.md) |
| `search/dfs`, `search/repair`, dispatch and pruning boundaries | [execution reference](docs/ANCHOR_SEARCH_EXECUTION_REFERENCE.md) |
| `search/backward/` | [backward search](docs/design/BACKWARD_SEARCH.md) |
| `search/comparison`, `search/anchors/`, `search/bounds/`, `heuristics/` | [anchor policy](docs/design/ANCHOR_POLICY_DECISIONS.md) |
| Node objectives (`search/anchors/policy`, the objective `type` in `numerics/model`) | [search objective](docs/design/SEARCH_OBJECTIVE.md) |
| Candidate keys and protections (`search/comparison`) | [time-progress frontier](docs/design/TIME_PROGRESS_FRONTIER.md) |
| `io/search_records` | [search records](docs/design/SEARCH_RECORDS.md) |
| `movement/` stepping and ceiling cases | [stepping cases](docs/design/STEPPING_CASES.md) |
| `movement/ladder/`, movement units | [movement units](docs/design/MOVEMENT_UNITS.md) |
| `numerics/` | [numerical solver](docs/reference/NUMERICAL_SOLVER.md) |
| `io/` checkpoints | [checkpoint storage](docs/CHECKPOINT_STORAGE.md) |
| `scene/`, `spatial/surfaces`, source layout | [layout](docs/LAYOUT.md), [architecture](docs/ARCHITECTURE.md) |
| `cases/real11/` | [Real11 guide](docs/REAL11_GUIDE.md) |

`docs/` states only what holds at the current revision: no history, no superseded or
dated status text. When text stops holding, rewrite or delete it; never annotate it.
Dated measurements and experiment write-ups live under `research/` and are cited as
evidence, never as contracts.
Plan, handoff and resume notes stay outside the repository. Regenerate the indexes
with `python -m tools.docs_index` after adding, moving or renaming files.
