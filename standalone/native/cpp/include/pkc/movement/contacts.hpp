// Contact signatures, family interleaving, contact variants and the mixed ladder
// schedule pool.
#pragma once

#include <cstdint>
#include <functional>
#include <optional>
#include <string>
#include <vector>

#include "pkc/movement/contact_combinations.hpp"
#include "pkc/value.hpp"

namespace pkc {

// The contact signature of `events` as a canonical text: equal exactly when the signatures are equal (numbers by
// value).
std::string contact_signature(const Array& events);
// interleave_families(values, key, within=within): every value, round robin over the key's families.
Array interleave_families(const Array& values, const std::function<std::string(const Value&)>& key,
                          const std::function<std::string(const Value&)>& within = {});

struct ContactStops {
    std::function<bool()> deadline_passed;              // empty: no deadline
    std::function<bool()> cancelled;                    // empty: never
    std::function<bool(const Array& box)> box_allowed;  // box_allowed(box); empty: every box
};

// contact_variants(solids, horizon, schedules=..., start=..., end=..., existing=..., max_variants=..., max_events=...).
Value contact_variants(const Array& solids, std::int64_t horizon, const Array& schedules, std::int64_t start,
                       std::optional<std::int64_t> end, const Array& existing, std::int64_t max_variants,
                       std::int64_t max_events, const ContactStops& stops);
// mixed_schedule_pool(request, solids, schedules=..., max_variants=..., max_events=...).
Value mixed_schedule_pool(const Value& request, const Array& solids, const Array& schedules, std::int64_t max_variants,
                          std::int64_t max_events, const ContactStops& stops);

}  // namespace pkc
