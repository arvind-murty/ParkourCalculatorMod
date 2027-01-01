# Writing code and fixes

Before changing candidate behavior, read the [execution reference](ANCHOR_SEARCH_EXECUTION_REFERENCE.md). Reuse `search/comparison` for intermediate predicates and `InteractionGate` for exact-model preparation/reachability. Do not add another local count rule, queue-wide bound scan, constant-zero default, future-count comparison for open prefixes, or source-hop ban. The hard-transfer no-stepping assumption and its ceiling-only conditional duration bounds are explicit domain policy, not a general theorem.

Read [AGENTS](../AGENTS.md), [current state](CURRENT_STATE.md), [architecture](ARCHITECTURE.md) and the affected module in [code map](CODE_MAP.md). Work in your workstream's worktree and preserve unrelated edits. Only commit after a feature implementation, bundling its related documentation, tests and fixtures; investigation/planning/documentation-only turns do not require a commit.

## Where new behavior belongs

- Shared movement/contact/constraint rules: extend the existing builders under `native/cpp`. Movement coefficients come from the Java input model through generated tables; a change there belongs in the shared Java code, followed by table regeneration. The finite-scene and footprint checks are held to the Java compiler's replies (the movement-compiler fixture); a change to either side updates the fixture. Avoid a second derivation of stepping, signed blockage faces or player footprint geometry.
- Generic reachability: `envelopes.hpp` and callers, using actual model context. Eligibility must occur before generation/derived rows/checks across all families. The disk relaxation's screen (`numerics/disk.hpp`) is a numerical relaxation screen, not a change to the full model's physics.
- Discrete branch traversal, comparison, persistence: `search/dfs_search`, `search/frontier`, `search/comparison`, `search/engine`, `search/goals` and the existing repair and state helpers. Do not embed fixture IDs in these modules.
- Fixed continuous equations, scalar replay, worker process lifecycle: `numerics/`. Do not place new discrete decision ownership inside the worker.
- One-off reproduction/measurement: a clearly named script in an experiment directory, with settings, source/provenance and a result note. Extract shared logic into production modules when genuinely reused.
- Mod physics inspiration and lifting: [mod references](MOD_REFERENCES.md); compile/reuse current checked-in classes rather than materializing historical copies or importing MC loader classes into core.

## A new kind of move

The moves are listed from the transfer table, and the backward search's map asks where they lead before any is made
([places and moves](design/BACKWARD_SEARCH.md#places-and-moves)). Does the change add a place, a way between two places, or one with
fewer ticks? Then both have to know it, or routes are lost:

1. Its heights and ticks go into `outline_transfers` or `outline_blips` (`movement/transfer_outline.cpp`), which both call.
2. Which edges and corners it may cross goes into the function for its kind in `movement/transfer_variants.cpp`, which both call. A
   kind without a case there doesn't build.
3. If it gets farther or is faster than any other, the speed limits have to allow it: `Travel`, and `kFastest` for what it leaves the
   player with.
4. `TransferTargetsTests` gets courses with it, on both sides of each condition it has.
5. What it still leaves out is listed in [what can lose a route](design/BACKWARD_SEARCH.md#what-can-lose-a-route).

The tests compare the two with each other. Whether the rule itself is the game's is for the tests against its own movement.

## Keeping the codebase clean

Apply this workflow to each feature, including small fixes. Cleanup belongs in
the implementation, with the tests and documentation for that feature.

1. **Find the owner before writing code.** Read the affected module and search
   for existing helpers and callers. Name which module owns the new behavior
   and which callers need it. Extend that owner where appropriate; introduce a
   new module when it has a distinct responsibility. Avoid general `utils` or
   `helpers` dumping grounds and a separate module for every small function.
2. **Keep each shared rule authoritative.** Comparison/pruning predicates,
   reachability preparation, movement physics, constraint construction and
   validation should each have one maintained implementation of their rule.
   When two callers need the same behavior, make them call the shared helper.
   Pass differing policy or context explicitly. Investigate existing differences
   before merging similar-looking code: matching shapes do not establish matching
   semantics. Tests should check behavior, rather than copy the rule under test.
3. **Keep responsibilities and dependencies clear.** Scene parsing belongs in
   `scene`, numerical work in `numerics`, traversal in `search`, and physical
   acceptance in `validation`. Executables (`src/tools/`) handle arguments and IO
   and delegate behavior to the library. Split a module when it mixes
   responsibilities or requires unrelated dependencies; line count alone is not
   a reason to split. Production code cannot include research, tools, tests or
   fixtures; physics and scene primitives cannot depend on search.
4. **Put experiments and data in their own homes.** Follow [layout](LAYOUT.md):
   reusable developer commands go in `tools`, scientific probes in a named
   `research` topic, local outputs in ignored `runs`, reusable test builders in
   `tests/support`, minimal regression inputs in `tests/fixtures`, and curated
   runnable tasks in `cases`. Promote an experiment's useful logic into its
   production owner and make maintained drivers call it. Keep frozen source
   snapshots as evidence; runtime must never load them. Avoid fixture IDs,
   coordinates and saved benchmark paths in generic algorithms.
5. **Complete the replacement in the same feature.** Update all maintained
   callers, remove superseded implementations, dead imports, temporary prints
   and one-off instrumentation. Keep useful diagnostics in the existing
   observability/tooling paths: what a repair saw or decided goes into a
   [debug event](design/SEARCH_RECORDS.md#debug-events), not a temporary print. Retain compatibility only for a named supported
   contract, with a reason and relevant coverage. Avoid leaving old/new solver
   paths or feature flags behind. Preserve
   unrelated edits and frozen historical evidence.
6. **Review the final diff as a maintainer.** Check for duplicated rules, hidden
   fixture dependencies, new coupling, unnecessary abstraction and behavior
   changes disguised as cleanup. Keep renames/extractions distinguishable from
   policy changes; update identity/schema versions only when semantics require
   it. Run the checks below, update the current contract/docs, and commit at a
   coherent working boundary. For a longer feature, use tested recovery commits.

Before completing a feature, run the suite in the three build trees and, from `standalone/`:

```sh
python -m tools.validate_layout
```

The layout validator checks that relocated evidence is present and that protected
evidence keeps its recorded hashes. No check enforces dependency direction or
catches duplicated algorithms; ownership and semantic duplication require review.

Also run focused tests for the changed behavior and affected consumers of shared
helpers. Changes spanning solver orchestration, worker, replay or persistence
boundaries run the whole suite in all three build trees ([testing](TESTING.md)). Do not run
long cold experiments for every small edit. When modules/functions/files move or
public APIs change, refresh the affected navigation and commands; the index
generator rewrites generated files, so inspect/reconcile local edits first.
Run `python -m tools.check_docs` when documentation changes. Documentation-only
work needs the relevant documentation checks, not numerical reruns or a mandatory
commit. No new formatter, arbitrary file-size cap or broad rewrite is required by
this workflow.

## Fix workflow

1. Trace root cause with the [debugging workflow](RESULTS_AND_DEBUGGING.md); distinguish generation, assembly, numerical solve, validation, retention and continuation failures.
2. State a generic invariant. Examples: impossible interactions never reach any consumer; a projected prefix cannot retain an uncommitted removed event's accidental approach rows; completed exact-context work is not redispatched after resume.
3. Reproduce minimally, on a small course built from the rule's own condition and shown to reach it ([trip-the-bug](../.agents/skills/trip-the-bug/SKILL.md)); random courses are for what nobody thought of. Then add a meaningful generic regression plus any useful Real11 regression. Include a feasible counterexample to each new rejection rule, required contacts, uncertainty and phase boundaries. Translations/reflections/changed schedules expose hidden coordinate assumptions.
4. Reuse current constraints/coefficient and scene checks. Leave all original-state facings free. A scored arrival child must carry its actual discrete program; comparison-only rows cannot become task constraints.
5. Preserve all unfinished work and accepted incumbents. Version persistence when semantics change. Separate unknown, proven exclusion, exhausted catalogue and heuristic drop. Do not silently deserialize old raw queues into a new traversal as exact continuation.
6. Run focused checks, then affected broad standalone suites. Report skipped/native tests and known baselines. A cold run and a seeded control answer different questions. Complete false-pruning audits when exclusions are changed.
7. Update current decisions/plan status, commands/schema notes and evidence manifests at the implementation boundary. Do not claim a plan is shipped before tests and call-site coverage exist.

## Style and formatting

There is no formatter configuration. Follow the surrounding C++ style (four-space indentation, the existing headers and helpers); avoid broad cosmetic rewrites. Dependencies are pinned where CMake fetches them (Clarabel.cpp and its `Cargo.lock`, GoogleTest, casadi). Tests use GoogleTest through `ctest`.

Prefer pure serializable search state, stable keys and deterministic ordering. Canonicalization must include physics, contact ownership and remaining resource/cap capabilities when relevant. Equal trajectories or equal jump/run counts alone do not establish equivalence. Do not use floating-point string rounding to merge distinct physical models. When saving evidence write canonical JSON without non-finite numbers and deterministic gzip, preserve exact doubles, atomic progress/output writes and stable source hashes.

Markdown uses descriptive relative links and small comparable tables. Put blank lines before lists. Long inventories stay in supporting docs, not AGENTS; history stays in `research/`. New source files start with a one-line `//` purpose comment (the code map reads it), and commands must be verified against the executable's usage text or the tool's `--help`. Generated indexes are snapshots; refresh them when files/functions move.

## Boundaries on claims

Conservative interval/phase exclusion differs from a numerical relaxation infeasibility result with tolerances. IPOPT is a local continuous solver, not a global discrete certificate. A guide is not a reach envelope. A valid supplied-scene trajectory is not validated against undeclared world blocks. Keep exact local replay and actual-world validation as separate claims. These distinctions should appear in output and audit records, not as implementation jargon in user-facing product flows.


For a new named contact case, make its vertical contact metadata explicit through the existing profile/compiler path. The stepping code itself is not simulated: the case's rows and vertical conditions are its contract, and the envelope assumes the case performs as they say. Give the new case its stopping height in `reachable_envelopes` (`envelopes`), the height where its move stops before the stepping code sets the end height; its stepping tick's phases move there ([obstacle relevance](design/OBSTACLE_RELEVANCE.md#procedure)).
