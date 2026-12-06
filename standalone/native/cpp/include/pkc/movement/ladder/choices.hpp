// Ladder climb contacts and the ladder movement choices.
#pragma once

#include <cstdint>
#include <functional>
#include <map>
#include <optional>
#include <string>
#include <tuple>
#include <vector>

#include "pkc/movement/contacts.hpp"
#include "pkc/program.hpp"
#include "pkc/scene/scene.hpp"
#include "pkc/value.hpp"

namespace pkc {

// The wall contacts of each climb hit, on the wall part its height touches; a hit with none throws
// std::invalid_argument("Climb hit has no finite face").
std::vector<ContactEvent> climb_contacts(const std::vector<bool>& hit, const Trace& trace, const ClimbWall& wall);
// The schedule regenerated with `extra` contacts added to its own and its climb's, landing on `target_top` (or
// finishing in the air at its exit without one): none when nothing is added or the contacts do not compose.
std::optional<LadderSchedule> with_contacts(const LadderSchedule& schedule, const std::vector<ContactEvent>& extra,
                                            const LadderRegion& column, const ClimbWall& wall,
                                            const std::optional<double>& target_top, std::int64_t max_inputs);
// The movement choice of a ladder event from input `start`, or none for an invalid trace.
std::optional<MovementChoice> ladder_event_choice(const LadderEvent& event, std::int64_t start = 0);

// A ladder pool: the schedules generated for one region, wall, inside flag and jump, the run, and the mixed contact
// pool (its schedules joined to the pool's) when contact variants were proposed.
struct LadderPool {
    std::vector<LadderSchedule> schedules;
    GenerationRun run;
    std::optional<MixedSchedulePool> mixed;
};
// A ladder generator context's pool cache, by region, wall (axis, direction, plane), inside and jump.
struct LadderPools {
    using Key = std::tuple<std::string, Axis, std::int64_t, double, bool, bool>;
    std::map<Key, LadderPool> by_key;
};
// The generation record of a new pool: its region, run and mixed contact pool.
struct LadderPoolRecord {
    std::string region;
    GenerationRun run;
    std::optional<MixedSchedulePool> mixed;
};

struct LadderContext {
    const Scene* scene = nullptr;
    // The boundary of `program`, else `state`.
    std::optional<Program> program;
    ScalarState state;
    std::optional<std::int64_t> max_inputs, max_entry_inputs;
    std::function<bool(const LadderRegion& region)> region_allowed;
    std::function<void()> check_budget;
    ContactStops stops;  // deadline, cancel event and box_allowed
};

// The ladder choices of `kind`, filling the context's ladder `pools` and appending to its generation `records`.
std::vector<MovementChoice> ladder_choices(const LadderContext& context, MovementType kind, LadderPools& pools,
                                           std::vector<LadderPoolRecord>& records);

}  // namespace pkc
