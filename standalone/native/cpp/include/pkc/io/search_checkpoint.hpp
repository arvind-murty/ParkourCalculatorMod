// The checkpoint saver for a search's states: full saves at transitions and repair patches against the last one. The
// saved document is the metadata with `windows` (the stored windows) and `searchState` (the event search's state with
// the DFS state in its dfs entry, the DFS's windows replaced by the stored ones).
#pragma once

#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <variant>
#include <vector>

#include "pkc/io/store.hpp"
#include "pkc/value.hpp"

namespace pkc {

using CheckpointPathStep = std::variant<std::string, std::int64_t>;
using CheckpointPath = std::vector<CheckpointPathStep>;

// Where the program of the repair a checkpoint saver follows sits in a published state (paths from the state's root),
// and where each extra target sits (a decision check's node entry): until the next full save, the saver writes the
// program's repairState and each target whole there: the active anchor-leg program by default, the program and
// targets a repair began with.
struct RepairTargets {
    std::int64_t token = 0;  // the full save these paths belong to
    bool patch = false;      // a repair's progress: patch that save rather than saving in full
    std::vector<CheckpointPath> program;
    std::vector<std::vector<CheckpointPath>> targets;
};

struct DfsState;
struct EventSearchState;

// The saver supplies DFS separately, so the frozen outer publication encodes it as null.
struct EventSearchSnapshot {
    Value state{nullptr};
};
EventSearchSnapshot encode_event_search_snapshot(const EventSearchState& state);

// The encoded checkpoint publication stays frozen while the live search continues.
struct DfsSnapshot {
    Value state;
    RepairTargets repair;
};
using Snapshot = std::shared_ptr<const DfsSnapshot>;
Snapshot encode_search_snapshot(const DfsState& state, RepairTargets repair);
using SearchPublicationObserver =
    std::function<void(const std::string&, const EventSearchSnapshot&, const DfsSnapshot&)>;

class SearchSaver {
public:
    // `outer` is the event search's state, whose dfs entry the saver fills in place (null when the search state is
    // saved alone); `windows` the windows already stored, in order.
    SearchSaver(std::shared_ptr<CheckpointStore> store, Value metadata, EventSearchSnapshot outer,
                std::vector<std::string> windows);

    void save(const DfsSnapshot& snapshot);      // a full save
    void progress(const DfsSnapshot& snapshot);  // a repair's progress: a patch when it can
    // The final report (metadata, windows, the result with its windows, validation), saved, with `state` (null when the
    // search kept none) in the result's searchState entry. The state is written a piece at a time (io/state_pieces.hpp),
    // so its JSON is never in memory at once. A store that held objects before it is then compacted; every object of a
    // new one is in the report. Unless `resumable`, the state keeps only what reports read, and the report says
    // `resumable: false`.
    void finish(const Value& result, const EventSearchState* state, const Value& validation, bool resumable);
    const std::vector<std::string>& windows() const { return windows_; }

    double seconds = 0, max_seconds = 0;  // spent saving, in all and in the longest save or patch
    std::int64_t saves = 0, patches = 0;

private:
    // Each audit window once, in order: the search has `count`, and `window(i)` is the JSON of one not stored yet.
    void store_windows(std::size_t count, const std::function<Value(std::size_t)>& window);
    // The event state `outer` with `dfs` in its dfs entry, the dfs's windows replaced by the stored ones.
    std::string search_state(CheckpointEncoder& e, const Value& outer, const Value& dfs) const;
    // The metadata with `entries`: each entry in the metadata's place when it has one, else appended in order.
    std::string document(CheckpointEncoder& e, const std::vector<std::pair<std::string, std::string>>& entries) const;

    std::shared_ptr<CheckpointStore> store_;
    Value metadata_, outer_;
    Array dfs_path_;
    std::vector<std::string> windows_;
    std::optional<std::string> base_;
    std::int64_t token_ = 0;
    std::vector<Array> paths_;
    std::vector<std::vector<Array>> extra_;
};

using SearchSaverFactory =
    std::function<std::shared_ptr<SearchSaver>(EventSearchSnapshot, std::vector<std::string>)>;
// Keep the report's wire metadata with its output store, outside the solver's options.
SearchSaverFactory search_saver_factory(std::shared_ptr<CheckpointStore> store, Value metadata);

}  // namespace pkc
