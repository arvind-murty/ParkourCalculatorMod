# Search checkpoint storage

`pkc_solve` saves its report and, with `--save-progress`, its progress through this store. Incremental writes cover
the active program's repair state, its declared extra targets and cumulative calls; any other mutation requires a full
checkpoint. See the [integration contract](ARCHITECTURE.md). Keep both manifest and database companion when moving a
report.

## Contract

- A report is a small JSON manifest plus its companion `<output>.store.sqlite3`; keep both together, with the
  companion's basename. A single writer owns each output path.
- Objects commit before the manifest switches to the new root, so an interrupted write leaves the previous root
  readable.
- Storage is lossless: what is saved decodes to the same JSON structure, with exact doubles. With `--save-progress` that
  is the whole search state: every candidate, pruning record, pending or unknown candidate, accepted variant, repair
  cursor and completed request.
- Only a run with `--save-progress` can be resumed. Any other report says `resumable: false`, and `--resume` refuses it.
- During a node solve only the active program's `repairState` and `cumulativeCalls` change; any other mutation needs a
  full checkpoint.
- Storage has its own format version 1, independent of the DFS state schema; resume compatibility is the search's
  context check ([architecture](ARCHITECTURE.md#persistence-and-identity)).
- Route provenance is discarded at import and does not enter repair contexts or affect resume compatibility.

## What is stored

A report that cannot be resumed keeps what the solve report reads, and all else of the search state. In each frame's
continuation:

| Field | Kept |
| --- | --- |
| `pending`, `ready` | Per program, `[null, {decisionParent, decisionNode, needsNodeSolve}]`, each only when set |
| `alternatives` | All but `programs`, which is empty; a backward one is whole |
| `sideReserves`, `seen` | Empty |

A tool that reads these, such as `research/anchor-candidate-audit/audit.py`, needs a report saved with `--save-progress`.

Neither form stores what a decision's take-off searches made (`SearchNotes::takeoff_programs`): a take-off reserve
loaded from a checkpoint makes it again from its decision.

Repair contexts are typed records of the stable route, geometry, scope, objective, policy and probe constraints.
Supported added constraints and extensions of the same vertical profile can reuse repair work; exact resume
requires an unchanged context. Checkpoints encode the same fields the compatibility check reads.
New stable route fields must also enter the repair context so resume cannot ignore them.

The solve entry loads an owning `EventSearchState` through `SolveCaseOptions::load_resume_state`. The CLI decodes
the checkpoint at that boundary for each invocation; the search takes the loaded state by move. Reusing a loader
therefore does not share mutable DFS frames between runs.

State schema 3 stores a typed `SearchTask`: the prepared `Scene`, `FaceGoal` and optional `SearchCaps`. The input
boundary prepares these once, preserving explicitly supplied caps before scene defaults are applied. Resume loads
the task directly; replay reads its scene. The report's `task` uses the same codec as the saved state. The raw
`effectiveRequest` and separate `taskGoal` fields are removed. Report rendering maps each collision solid to its
prepared support ID through `solidIndex`.

Archived windows are stored once; repeated programs, long seen-key strings, witnesses and diagnostics share stored
content. The runtime still keeps audit history in memory: the store removes repeated stored content and serialization
work, not in-memory copies. It does not hash or alter the search's seen-key semantics or canonicalize solver rows.

## Files and commands

An output such as `runs/run.json.gz` is a small JSON manifest with a companion `runs/run.json.gz.store.sqlite3`. The
SQLite database uses ordinary transactions, compressed immutable objects, content hashes and a store identity. A
request interrupted before its result is checkpointed may need to run again.

`pkc_solve --resume` takes the manifest path and also reads a plain JSON report. For tools that need ordinary JSON,
`pkc_report` writes a self-contained copy (C++ callers use `read_report` in `io/store.hpp`):

```sh
build/native/cpp/pkc_report runs/run.json.gz --output runs/run-export.json
```

The export expands shared copies again. Scripts that read `gzip`/`json` directly should consume an export.

## Code and callback contract

DFS constructs checkpoint paths from typed string keys and integer indices. The I/O owner encodes those paths
and freezes each published DFS state before the live search continues. The same I/O owner encodes the outer
event-search snapshot with a null DFS field, without changing or copying the live DFS graph. The saver accepts
these frozen snapshots for full saves and repair patches.

`SolveCaseOptions::make_saver` creates each session's saver from its frozen outer snapshot and stored window keys.
The CLI binds the output store and report metadata through `search_saver_factory`; the search carries neither
raw fixture metadata nor the store separately. An empty factory writes no report, while `save_progress` controls
transition and repair publications and whether the final report can be resumed. The final report is saved whenever the factory is present.

`solve_case` returns the result with a null `searchState` beside the typed state (`SolvedCase`). The final save writes
that state in pieces: it walks the state's outer records field by field and turns one program, solved node or held
alternative at a time into JSON, which it encodes, stores and drops. The objects of a resumable report are the ones the whole JSON tree
would give, and that tree, several times the size of the search, is never in memory. Progress saves still build it.

| File | Responsibility |
| --- | --- |
| [store.hpp](../native/cpp/include/pkc/io/store.hpp) | The store: the manifest and its SQLite companion database, objects keyed by the SHA-256 of their uncompressed encoding and compressed with zlib, transactional commits before the manifest is replaced, patch roots, final compaction, and `read_report`, which reads manifests and plain JSON reports. |
| [checkpoint_store.hpp](../native/cpp/include/pkc/io/checkpoint_store.hpp) | Lossless object encoding of a value tree: tagged objects and content keys, containers the tree shares stored once, and an encode cache across saves that turns an unchanged frame's programs, attempts or frozen domain into a lookup. |
| [search_checkpoint.hpp](../native/cpp/include/pkc/io/search_checkpoint.hpp) | The search's saver: full saves at transitions (windows archived once) and repair patches against the last full save, each naming where the active program and its extra targets sit, and the final save of the result with its typed state. |
| [state_pieces.hpp](../native/cpp/src/io/state_pieces.hpp) | The final save's encoding of the typed search state, one piece at a time. |
| [dfs_search.hpp](../native/cpp/include/pkc/search/dfs_search.hpp) | Publishes a frozen snapshot at each transition and, during evaluation, repair progress for the saver to patch. With no saver the repair loop publishes nothing and the search takes the final repair state from the result. |
| [store_test.cpp](../native/cpp/tests/io/store_test.cpp), [search_checkpoint_test.cpp](../native/cpp/tests/io/search_checkpoint_test.cpp) | Storage equality, mutation isolation, interruption/atomicity, plain-JSON reading, compaction, pending repair restore, completed-call dedup, and the saver's repair publications checked against the live search state after every save and patch. |

During a node solve (`evaluate_prepared`), the outer state changes only the active program's `repairState` and `cumulativeCalls`. The
adapter persists those fields against the dispatch root, including any repeated references to that same program in
records/archived refinement frames. Every update starts from that frozen root; it does not build an ever-growing patch
chain. A new transition publishes a full checkpoint. **If evaluation starts mutating other outer state, extend this
contract and the callback equality regression.** Snapshot handles never enter the search's runtime state.

A frame-end re-solve ([numerical backend](ANCHOR_SEARCH_EXECUTION_REFERENCE.md#numerical-backend-and-frame-end-re-solves))
reports no repair progress. Its record's `frameEnd` = `status` (`confirmed`/`failed`), `termination`, `attempts` (each
request's `full_strength` record), `ipoptCalls` and `seconds`. A confirmed record's `witness` and `child` are the
answer's; the `frame_end_confirmed` transition does not publish, so the record's `tried` flag and the child frame it
opens stay one checkpoint transaction. A cancellation during the solve leaves the record untried, so a resume repeats
it.

The decoder makes independent mutable copies at each reference, matching ordinary JSON's behavior. Literal
lists/dictionaries that resemble storage tags are escaped by the encoding. Content hashes are checked while reading.
The store rejects a missing/mismatched companion. When the store held objects before the final save (progress
saves, or a reused output path), final publication deletes the superseded unreachable ones and vacuums the database; a
new store has none, so the pass, which reads every object back, is skipped. All the final report keeps remains reachable. Active runs can temporarily
retain older roots until final compaction.

Storage size and save-time measurements are in [checkpoint cost](../research/checkpoint-cost/README.md).
