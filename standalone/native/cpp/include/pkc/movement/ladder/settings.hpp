// Declared ladder search domain.
#pragma once

#include <cstdint>

#include "pkc/value.hpp"

namespace pkc {

// A scene's ladder search domain, defaults filled in.
struct LadderSettings {
    std::int64_t max_entry_inputs = 14, max_inputs = 48, entry_delay = 5, max_skeletons = 2048, max_schedules = 2000,
                 max_mask_work = 30000, max_ranked = 256, representatives = 3, max_numerical_schedules = 32,
                 max_ordinary_paths = 8, max_suffix_paths = 3, max_route_contexts = 24, max_run_allocations = 4,
                 min_climb_inputs = 0, max_interactions = 12;
    bool require_ladder = false;
    std::int64_t max_contact_variants = 16, max_mixed_contacts = 3, max_transfer_programs = 16,
                 max_transfer_windows = 4, max_transfer_prefixes = 64, max_transfer_queued_prefixes = 256;
};

// A scene request's ladderSearch (null when absent) checked, defaults filled in.
LadderSettings ladder_settings(const Value* declared);

}  // namespace pkc
