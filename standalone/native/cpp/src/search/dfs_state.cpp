#include "pkc/search/dfs_state.hpp"

#include "dfs_state_records.hpp"
#include "../value_ops.hpp"

namespace pkc {

void decode(const Value& value, Generation& out, const codec::Path& path) {
    if (codec::as<std::shared_ptr<const Object>>(value, path, "object")->empty()) {
        out.report.reset();
    } else {
        codec::decode(value, out.report.emplace(), path);
    }
}

Value encode(const Generation& generation) {
    return generation.report ? codec::encode(*generation.report) : object({});
}

DfsState dfs_state_from_value(const Value& value) { return codec::from_value<DfsState>(value, "dfs"); }

Value to_value(const DfsState& state) {
    // A search encodes its state at every checkpoint; its unchanged programs keep their JSON nodes from one to the
    // next.
    thread_local codec::EncodeMemo memo;
    const codec::UseMemo use(memo);
    Value out = codec::encode(state);
    memo.next_generation();
    return out;
}
Value to_value(const Incumbent& incumbent) { return codec::encode(incumbent); }
Value to_value(const HardLatch& latch) { return codec::encode(latch); }
Value to_value(const ObservationQuery& query) { return codec::encode(query); }
Value to_value(const ObservationReplay& replay) { return codec::encode(replay); }

}  // namespace pkc
