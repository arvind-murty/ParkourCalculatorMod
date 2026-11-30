# Search checkpoint storage

`pkc_solve` saves its report and, with `--save-progress`, its progress through this store. Incremental writes cover
the active program's repair state, its declared extra targets and cumulative calls; any other mutation requires a full
checkpoint. See the [integration contract](ARCHITECTURE.md). Keep both manifest and database companion when moving a
report.

Storage has its own version 1, independent of the DFS state schema. [Measured probe](../research/last-jump-runs/row-benchmark/checkpoint-results.json), [probe source](../research/last-jump-runs/row-benchmark/checkpoint_probe.py).

## What is removed

Frequent saves no longer format, compress and rewrite the whole report. Historical windows are archived once; repeated programs, long seen-key strings, witnesses and diagnostics share stored content. Full reports still decode to the same ordinary JSON structure, preserving all candidate/pruning evidence and exact doubles. No pending or unknown candidate, accepted variant, unfinished repair cursor or completed request is discarded.

The runtime still keeps audit history in memory. This change removes repeated **stored content and serialization work**, not all in-memory copies. It does not hash or alter the search's seen-key semantics, canonicalize solver rows, enable simple-bound extraction or change corridor/cell behavior.

## Files and commands

An output such as `/tmp/run.json.gz` is now a small JSON manifest with a companion `/tmp/run.json.gz.store.sqlite3`. **Keep/copy both files together, keeping the companion basename.** The SQLite database uses ordinary transactions, compressed immutable objects, content hashes and a store identity. Objects commit before the manifest atomically switches to the new root. An interrupted write leaves the previous committed root readable; a request interrupted before its result is checkpointed may need to run again.

`pkc_solve --resume` takes the manifest path and also reads a legacy plain JSON report. For tools that need ordinary
JSON, `pkc_report` writes a self-contained copy (C++ callers use `read_report` in `io/store.hpp`):

```sh
build/native/cpp/pkc_report /tmp/run.json.gz --output /tmp/run-export.json
```

The export intentionally expands historical copies again. Legacy reports remain readable without conversion. Older
one-off research scripts that read `gzip`/`json` directly should consume an export.

## Code and callback contract

| File | Responsibility |
| --- | --- |
| [store.hpp](../native/cpp/include/pkc/io/store.hpp) | The store: the manifest and its SQLite companion database, objects keyed by the SHA-256 of their uncompressed encoding and compressed with zlib, transactional commits before the manifest is replaced, patch roots, final compaction, and `read_report`, which reads manifests and legacy plain JSON reports. |
| [checkpoint_store.hpp](../native/cpp/include/pkc/io/checkpoint_store.hpp) | Lossless object encoding of a value tree: tagged objects and content keys, containers the tree shares stored once, and an encode cache across saves that turns an unchanged frame's programs, attempts or frozen domain into a lookup. |
| [search_checkpoint.hpp](../native/cpp/include/pkc/io/search_checkpoint.hpp) | The search's saver: full saves at transitions (windows archived once) and repair patches against the last full save, each naming where the active program and its extra targets sit. The final save encodes the result's state. |
| [dfs_search.hpp](../native/cpp/include/pkc/search/dfs_search.hpp) | Publishes a frozen snapshot at each transition and, during evaluation, repair progress for the saver to patch. With no saver the repair loop publishes nothing and the search takes the final repair state from the result. |
| [store_test.cpp](../native/cpp/tests/io/store_test.cpp), [search_checkpoint_test.cpp](../native/cpp/tests/io/search_checkpoint_test.cpp) | Storage equality, mutation isolation, interruption/atomicity, legacy compatibility, compaction, pending repair restore, completed-call dedup, and the saver's repair publications checked against the live search state after every save and patch. |

During `evaluate_program`, the outer state changes only the active program's `repairState` and `cumulativeCalls`. The adapter persists those fields against the dispatch root, including any repeated references to that same program in records/archived refinement frames. Every update starts from that frozen root; it does not build an ever-growing patch chain. A new transition publishes a full checkpoint. **If evaluation starts mutating other outer state, extend this contract and the callback equality regression.** Snapshot handles never enter the search's runtime state.

A frame-end re-solve ([numerical backend](ANCHOR_SEARCH_EXECUTION_REFERENCE.md#numerical-backend-and-frame-end-re-solves)) reports no repair progress. Its record's `frameEnd` = `status` (`confirmed`/`failed`), `termination`, `attempts` (each request's `full_strength` record), `ipoptCalls` and `seconds`. A confirmed record's `witness` and `child` are the answer's; the `frame_end_confirmed` transition does not publish, so the record's `tried` flag and the child frame it opens stay one checkpoint transaction. A cancellation during the solve leaves the record untried, so a resume repeats it. The DFS `best` is always a frame-end answer.

The decoder makes independent mutable copies at each reference, matching ordinary JSON's behavior. Literal lists/dictionaries that resemble storage tags are escaped by the encoding. Content hashes are checked while reading. The store rejects a missing/mismatched companion. On final publication it deletes superseded unreachable objects and vacuums the database; current queues and all report audit records remain reachable. Active runs can temporarily retain older roots until final compaction. A single writer owns each output path.

## Measurements and limits

The saved Real11 report is166.63MB indented /68.41MB compact JSON,6.30MB gzipped. The new final manifest plus compacted store is **1.97MB**, containing **10.57MB of unique encoded data**; decoding equals the entire original report. Its windows, solver requests, constraints, results and histories are all retained.

A saved late state with an active candidate is110.52MB in the old pretty format; encoding/compression alone takes4.284s. The new first checkpoint, including archival and disk commit, takes1.193s. Five durable repair saves have a **12.46ms median**, including disk publication. Final report save/compaction takes0.878s. The fixed-request2s probe completes both IPOPT phases with repair saves enabled (three callbacks about12–14ms each), with the same objective as the no-callback control. These are saved-state/fixed-request measurements, not a full new Real11 search or a measured overall search speedup. First/full transition saves and inner repair-state copying still have costs.

Focused validation:74 tests pass with Java/IPOPT enabled and no skips, including the test that decodes **every repair publication** and compares it to the full live state before independent scene replay. No new Real11 route search was run. Reproduction commands and source hashes are in the benchmark README/results.
