# Search checkpoint storage

2026-11-10: shared persistence also supports the automatic anchor/event CLI.
The adapter accepts the nested outer event state and explicit `begin_repair`
ownership, including mutable internal-node cache entries. Incremental writes
cover the active program aliases, those declared extra targets and cumulative
calls. Unknown mutation sets require a full checkpoint. See the
[current integration contract](ARCHITECTURE.md). The store was first built for the
fixed-clock CLI, since removed (2026-11-21); `cli/solve.py` is its caller now.
Keep both manifest and database companion when moving any new report.

Implemented 2026-11-03. Storage has its own version1, independent of the DFS state schema. [Measured probe](../research/last-jump-runs/row-benchmark/checkpoint-results.json), [probe source](../research/last-jump-runs/row-benchmark/checkpoint_probe.py).

## What is removed

Frequent saves no longer format, compress and rewrite the whole report. Historical windows are archived once; repeated programs, long seen-key strings, witnesses and diagnostics share stored content. Full reports still decode to the same ordinary JSON structure, preserving all candidate/pruning evidence and exact doubles. No pending or unknown candidate, accepted variant, unfinished repair cursor or completed request is discarded.

The runtime still keeps audit history in memory. This change removes repeated **stored content and serialization work**, not all in-memory copies. It does not hash or alter the search's seen-key semantics, canonicalize solver rows, enable simple-bound extraction or change corridor/cell behavior.

## Files and commands

An output such as `/tmp/run.json.gz` is now a small JSON manifest with a companion `/tmp/run.json.gz.store.sqlite3`. **Keep/copy both files together, keeping the companion basename.** The SQLite database uses ordinary transactions, compressed immutable objects, content hashes and a store identity. Objects commit before the manifest atomically switches to the new root. An interrupted write leaves the previous committed root readable; a request interrupted before its result is checkpointed may need to run again.

`--resume` (the Python CLI's and `pkc_solve`'s) takes the manifest path, just as it took the old JSON report path. It accepts both formats. For programmatic inspection:

```python
from parkour_solver.io.checkpoint_store import read_report
report = read_report('/tmp/run.json.gz')
state = report.get('result', report)['searchState']
```

For external tools that require ordinary JSON, export a self-contained copy:

```sh
../.venv-guidance/bin/python -m parkour_solver.io.checkpoint_store \
  /tmp/run.json.gz --output /tmp/run-export.json.gz
```

The export intentionally expands historical copies again. Legacy reports remain readable without conversion. `research/dfs-interactions/summarize.py` uses the shared reader; older one-off scripts that directly call `gzip`/`json` should consume an export or adopt `read_report`.

## Code and callback contract

| File | Responsibility |
| --- | --- |
| [checkpoint_store.hpp](../native/cpp/include/pkc/io/checkpoint_store.hpp) | Generic lossless object encoding, sharing, transactional storage, atomic manifest publication, patch roots, final compaction, legacy reader and JSON export. Under `PKC_NATIVE_CORE`, `read_report` reads through the native reader (`native/cpp/include/pkc/io/store.hpp`, the same checks and messages, about four times faster), as writes go through the native store. `archive` also returns every key path at which given objects occur, found in the same walk. A value with `checkpoint_encode` (a native search's snapshot) encodes itself natively into the same objects (`native/cpp/include/pkc/io/checkpoint_store.hpp`); under `PKC_NATIVE_CORE` an archive without targets hands each plain JSON container to that encoder too, keeping containers the tree shares as one value, and walks in Python only the levels that hold stored references or native values. The store keeps a native encode cache across saves: for each immutable native container it stored as its own object, that object's reference, watched without keeping the container alive, so an unchanged frame's programs, attempts or a frozen domain cost a lookup; entries go when their container dies or the last two snapshots did not touch them, and a failed archive or a compaction empties it. Under `PKC_NATIVE_CORE` the store's writes go through a native store on the same files (`native/cpp/include/pkc/io/store.hpp`: SQLite, zlib, the manifest, patches and compaction, the same objects and keys); a failed file write raises the same `OSError`. Standard library only. |
| [search_checkpoint.hpp](../native/cpp/include/pkc/io/search_checkpoint.hpp) | Adapts DFS reports to the store; archives immutable window snapshots once; tracks every alias of the active program (from the full save's own walk, or for a native snapshot from the paths it names) and writes repair updates against the frozen dispatch checkpoint. Under `PKC_NATIVE_CORE` it hands the store native values: the snapshot, or a dict state converted once when no alias needs finding; one frozen copy of the event search's domain and graph, which never change after they are built; and a native snapshot's repair parts unconverted. On a native store, `native_saver` gives the native anchor search its own saver (`native/cpp/include/pkc/io/search_checkpoint.hpp`): the search's full saves and repair patches are written natively, with no Python call, as the same objects this class writes, and the windows it stores are taken back before the next Python save. `native_final` hands it the search's last snapshot, so the final save encodes the result's state from it rather than from its converted dict. |
| [dfs.hpp](../native/cpp/include/pkc/search/dfs.hpp) | Still publishes full state at transitions; under `PKC_NATIVE_CORE` the native anchor search publishes frozen snapshots instead (read field by field, `to_python()` for a dict), each naming where its repair's program and extra targets sit. During evaluation, invokes the optional `on_progress.repair_progress(state)` method; ordinary function callbacks still receive full progress as before. With no callback the repair loop publishes nothing and the search takes the final repair state from the result. |
| [store_test.cpp](../native/cpp/tests/io/store_test.cpp), [search_checkpoint_test.cpp](../native/cpp/tests/io/search_checkpoint_test.cpp) | Storage equality, mutation isolation, interruption/atomicity, legacy compatibility, compaction, pending repair restore, completed-call dedup, and the native saver's repair publications checked against the live search state after every save and patch. |

During `evaluate_program`, the outer state changes only the active program's `repairState` and `cumulativeCalls`. The adapter persists those fields against the dispatch root, including any repeated references to that same program in records/archived refinement frames. Every update starts from that frozen root; it does not build an ever-growing patch chain. A new transition publishes a full checkpoint. **If evaluation starts mutating other outer state, extend this contract and the callback equality regression.** Snapshot handles never enter the search's runtime state.

A frame-end re-solve ([numerical backend](ANCHOR_SEARCH_EXECUTION_REFERENCE.md#numerical-backend-and-frame-end-re-solves)) reports no repair progress. Its record's `frameEnd` = `status` (`confirmed`/`failed`), `termination`, `attempts` (each request's `full_strength` record), `ipoptCalls` and `seconds`. A confirmed record's `witness` and `child` are the answer's; the `frame_end_confirmed` transition does not publish, so the record's `tried` flag and the child frame it opens stay one checkpoint transaction. A cancellation during the solve leaves the record untried, so a resume repeats it. The DFS `best` is always a frame-end answer.

The decoder makes independent mutable copies at each reference, matching ordinary JSON's behavior. Literal lists/dictionaries that resemble storage tags are escaped by the encoding. Content hashes are checked while reading. The store rejects a missing/mismatched companion. On final publication it deletes superseded unreachable objects and vacuums the database; current queues and all report audit records remain reachable. Active runs can temporarily retain older roots until final compaction. A single writer owns each output path.

## Measurements and limits

The saved Real11 report is166.63MB indented /68.41MB compact JSON,6.30MB gzipped. The new final manifest plus compacted store is **1.97MB**, containing **10.57MB of unique encoded data**; decoding equals the entire original report. Its windows, solver requests, constraints, results and histories are all retained.

A saved late state with an active candidate is110.52MB in the old pretty format; encoding/compression alone takes4.284s. The new first checkpoint, including archival and disk commit, takes1.193s. Five durable repair saves have a **12.46ms median**, including disk publication. Final report save/compaction takes0.878s. The fixed-request2s probe completes both IPOPT phases with repair saves enabled (three callbacks about12–14ms each), with the same objective as the no-callback control. These are saved-state/fixed-request measurements, not a full new Real11 search or a measured overall search speedup. First/full transition saves and inner repair-state copying still have costs.

Focused validation:74 tests pass with Java/IPOPT enabled and no skips, including the native test that decodes **every repair publication** and compares it to the full live state before independent scene replay. No new Real11 route search was run. Reproduction commands and source hashes are in the benchmark README/results.
