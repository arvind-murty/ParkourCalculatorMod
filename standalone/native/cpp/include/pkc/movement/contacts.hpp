// Contact signatures, family interleaving, contact variants and the mixed ladder schedule pool.
#pragma once

#include <array>
#include <cstdint>
#include <functional>
#include <map>
#include <optional>
#include <string>
#include <vector>

#include "pkc/movement/contact_combinations.hpp"
#include "pkc/movement/ladder/schedules.hpp"
#include "pkc/program.hpp"

namespace pkc {

// The contact signature of `events` as a canonical text: equal exactly when the signatures are equal (numbers by
// value).
std::string contact_signature(const std::vector<ContactEvent>& events);

// Every value, round robin over the families `key` names (in first-seen order); `within`, when given, interleaves each
// family by its own key first.
template <class T>
std::vector<T> interleave_families(const std::vector<T>& values, const std::function<std::string(const T&)>& key,
                                   const std::function<std::string(const T&)>& within = {}) {
    std::vector<std::string> order;
    std::map<std::string, std::vector<T>> families;
    for (const T& v : values) {
        const std::string k = key(v);
        auto [found, inserted] = families.try_emplace(k);
        if (inserted) order.push_back(k);
        found->second.push_back(v);
    }
    std::vector<std::vector<T>> active;
    for (const std::string& k : order)
        active.push_back(within ? interleave_families(families[k], within) : families[k]);
    std::vector<T> out;
    std::vector<std::size_t> next(active.size(), 0);
    for (bool any = true; any;) {
        any = false;
        for (std::size_t f = 0; f < active.size(); ++f)
            if (next[f] < active[f].size()) {
                out.push_back(active[f][next[f]++]);
                any = true;
            }
    }
    return out;
}

struct ContactStops {
    std::function<bool()> deadline_passed;            // empty: no deadline
    std::function<bool()> cancelled;                  // empty: never
    std::function<bool(const Box& box)> box_allowed;  // empty: every box
};

// A trace a contact search runs along: its inputs, vertical trace and ladder ticks, with the ladder units of the
// schedule it comes from (none for a plain trace).
struct ContactSeed {
    std::int64_t ticks = 0;
    Trace trace;
    std::vector<bool> ladder_ticks;
    std::vector<MovementUnit> phases;
};
// The seed of a ladder schedule.
ContactSeed schedule_seed(const LadderSchedule& schedule);

enum class ContactTermination { cancelled, deadline, disabled, exhausted, variant_limit, work_limit };

// Contact variants over [start, end): each a set of events merged with the existing ones (and different from them),
// the attempts made, how the search ended (exhausted, a limit, the deadline or cancelled) and whether it covered every
// combination. The search has no route-specific pruning.
struct ContactVariants {
    std::vector<std::vector<ContactEvent>> variants;
    std::int64_t attempted = 0;
    ContactTermination termination = ContactTermination::exhausted;
    bool complete = false;
    std::array<std::int64_t, 2> scope{};  // [start, end)
};
ContactVariants contact_variants(const std::vector<Box>& solids, std::int64_t horizon,
                                 const std::vector<ContactSeed>& seeds, std::int64_t start,
                                 std::optional<std::int64_t> end, const std::vector<ContactEvent>& existing,
                                 std::int64_t max_variants, std::int64_t max_events, const ContactStops& stops);

// The generation behind a mixed pool: each contact variant's run, the mask work spent, the schedules generated and the
// variants left unvisited.
struct MixedGeneration {
    std::vector<GenerationRun> variants;
    std::int64_t mask_work = 0, generated = 0, unvisited_variants = 0;
};
// The schedules generated with each proposed contact variant merged into the request's own, interleaved by contact
// signature, with the proposals, the merged variants and the generation (absent when no variant was generated).
struct MixedSchedulePool {
    std::vector<LadderSchedule> schedules;
    ContactVariants contacts;
    std::vector<std::vector<ContactEvent>> contact_variants;
    std::optional<MixedGeneration> generation;
};
MixedSchedulePool mixed_schedule_pool(const LadderRequest& request, const std::vector<Box>& solids,
                                      const std::vector<LadderSchedule>& schedules, std::int64_t max_variants,
                                      std::int64_t max_events, const ContactStops& stops);

}  // namespace pkc
