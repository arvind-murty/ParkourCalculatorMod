// movement/ceiling_profiles.py, movement/contact_profiles.py and contact_combinations.contact_combinations on JSON
// values. Face options over bare solids are spatial/surfaces.ContactOption rows of scene_geometry({'solids': solids}).
#pragma once

#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "pkc/movement/cases.hpp"  // contact_event
#include "pkc/movement/contact_combinations.hpp"
#include "pkc/value.hpp"

namespace pkc {

// scene_geometry(dict(solids=solids)).contact_options(axis, sign, clearance=clearance, members=members).
std::vector<FaceOption> solid_contact_options(const Array& solids, int axis, std::int64_t sign, const Value& clearance,
                                              const std::vector<std::int64_t>& members);
// contact_combinations.wall_heights(region, axis).
std::pair<double, double> wall_heights(const Array& region, const std::string& axis);

// ceiling_profiles.ceiling_options(solids): every solid a member, SOLVER_MARGIN clearance.
std::vector<FaceOption> ceiling_options(const Array& solids);
// ceiling_profiles.ceiling_opportunities(solids, horizon), every item.
Array ceiling_opportunities(const Array& solids, std::int64_t horizon);
// ceiling_profiles.ceiling_sequence(schedule, option, start=start).
Array ceiling_sequence(const Object& schedule, const FaceOption& option, std::int64_t start = 0);

// contact_profiles.contact_profile(source_top, target_top, events, ...): null when it does not hold.
struct ContactProfileOptions {
    std::int64_t max_inputs = 200;
    std::optional<Array> ladder, sneak;
    Value initial_velocity;  // null: REST_CARRY
    bool initial_ground = true, jump_at_start = true;
    std::int64_t min_landing_state = 1;
};
Value contact_profile(const Value& source_top, const Value& target_top, const Array& events,
                      const ContactProfileOptions& options);
// contact_profiles.contact_opportunities(solids, horizon, block_ids=..., ceilings=..., horizontal=...), every item.
Array contact_opportunities(const Array& solids, std::int64_t horizon, const std::optional<Array>& block_ids = std::nullopt,
                            bool ceilings = true, bool horizontal = true);

// contact_combinations.contact_combinations(opportunities, ...) as a lazy stream: consumers stop early.
class ContactCombinations {
public:
    ContactCombinations(const Array& opportunities, std::int64_t max_events, std::int64_t limit, Array ladder_windows,
                        std::function<bool()> cancelled, bool independent_events);
    ~ContactCombinations();
    std::optional<Array> next();

private:
    struct State;
    std::unique_ptr<State> state_;
};

// contact_profiles.generate_contact_profiles(source_top, target_top, opportunities, ...).
Value generate_contact_profiles(const Value& source_top, const Value& target_top, const Array& opportunities,
                                std::int64_t max_inputs, std::int64_t max_events, std::int64_t limit,
                                const std::optional<Array>& ladder, const std::optional<Array>& sneak,
                                const Array& ladder_windows, std::function<bool()> cancelled,
                                std::optional<std::int64_t> max_horizontal);

}  // namespace pkc
