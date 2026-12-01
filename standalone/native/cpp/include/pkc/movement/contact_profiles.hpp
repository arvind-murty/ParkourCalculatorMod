// Ceiling and contact profiles and contact combinations on JSON values. Face options over bare solids are the
// contact options of a scene geometry built from those solids alone (spatial/surfaces.hpp).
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

// The contact options of a geometry of `solids` alone on `axis` and `sign`, with `clearance`, among `members`.
std::vector<FaceOption> solid_contact_options(const Array& solids, int axis, std::int64_t sign, const Num& clearance,
                                              const std::vector<std::int64_t>& members);
std::pair<double, double> wall_heights(const Array& region, const std::string& axis);

// Ceiling options with every solid a member and kSolverMargin clearance.
std::vector<FaceOption> ceiling_options(const Array& solids);
// Every ceiling opportunity within `horizon`.
Array ceiling_opportunities(const Array& solids, std::int64_t horizon);
// The ceiling sequence of `option` along a trace of `ticks` inputs (with its ladder ticks) from input `start`.
std::vector<ContactEvent> ceiling_sequence(std::int64_t ticks, const Trace& trace, const std::vector<bool>& ladder,
                                           const FaceOption& option, std::int64_t start = 0);

// The contact profile between the two tops through `events`: null when it does not hold.
struct ContactProfileOptions {
    std::int64_t max_inputs = 200;
    std::optional<Array> ladder, sneak;
    Value initial_velocity;  // null: the rest carry
    bool initial_ground = true, jump_at_start = true;
    std::int64_t min_landing_state = 1;
};
Value contact_profile(const Value& source_top, const Value& target_top, const Array& events,
                      const ContactProfileOptions& options);
// Every contact opportunity within `horizon`.
Array contact_opportunities(const Array& solids, std::int64_t horizon, const std::optional<Array>& block_ids = std::nullopt,
                            bool ceilings = true, bool horizontal = true);

// The contact combinations of `opportunities` as a lazy stream: consumers stop early.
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

// The contact profiles between the two tops over `opportunities`.
Value generate_contact_profiles(const Value& source_top, const Value& target_top, const Array& opportunities,
                                std::int64_t max_inputs, std::int64_t max_events, std::int64_t limit,
                                const std::optional<Array>& ladder, const std::optional<Array>& sneak,
                                const Array& ladder_windows, std::function<bool()> cancelled,
                                std::optional<std::int64_t> max_horizontal);

}  // namespace pkc
