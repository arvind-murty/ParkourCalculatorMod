// Ceiling and contact profiles and contact combinations. Face options over bare solids are the contact options of a
// scene geometry built from those solids alone (spatial/surfaces.hpp).
#pragma once

#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "pkc/movement/cases.hpp"  // contact_event
#include "pkc/movement/contact_combinations.hpp"
#include "pkc/program.hpp"

namespace pkc {

// The contact options of a geometry of `solids` alone on `axis` and `sign`, with `clearance`, among `members`, as
// faces without a face table: id, plane, members and regions only (ladder geometry).
std::vector<Face> solid_contact_options(const std::vector<Box>& solids, int axis, std::int64_t sign, double clearance,
                                        const std::vector<std::int64_t>& members);
// The height span [lo, hi) of a wall's tangent rectangle on `axis` (X walls run along Y in the rectangle's first pair).
std::pair<double, double> wall_heights(const Region& region, Axis axis);

// Ceiling options with every solid a member and kSolverMargin clearance.
std::vector<Face> ceiling_options(const std::vector<Box>& solids);
// Every ceiling opportunity within `horizon`.
std::vector<ContactEvent> ceiling_opportunities(const std::vector<Box>& solids, std::int64_t horizon);
// The ceiling sequence of `option` (one of `solids`' ceiling options) along a trace of `ticks` inputs (with its ladder
// ticks) from input `start`.
std::vector<ContactEvent> ceiling_sequence(const std::vector<Box>& solids, std::int64_t ticks, const Trace& trace,
                                           const std::vector<bool>& ladder, const Face& option,
                                           std::int64_t start = 0);

// The contact profile between the two tops through `events`: none when it does not hold.
struct ContactProfileOptions {
    std::int64_t max_inputs = 200;
    std::optional<std::vector<bool>> ladder, sneak;
    std::optional<double> initial_velocity;  // none: the rest carry
    bool initial_ground = true, jump_at_start = true;
    std::int64_t min_landing_state = 1;
};
// The profile's events keep only the wall regions a horizontal contact's height touches; it has no case events, rows
// or units, and lands in its pre phase.
std::optional<Profile> contact_profile(double source_top, const std::optional<double>& target_top,
                                       const std::vector<ContactEvent>& events, const ContactProfileOptions& options);
// Every contact opportunity within `horizon`, named by the block ids when given (else solid:<index>).
std::vector<ContactEvent> contact_opportunities(const std::vector<Box>& solids, std::int64_t horizon,
                                                const std::optional<std::vector<std::string>>& block_ids = std::nullopt,
                                                bool ceilings = true, bool horizontal = true);

// A ladder window [start, end]: contacts more than one input apart combine only inside one.
struct LadderWindow {
    std::int64_t start = 0, end = 0;
};

// The contact combinations of `opportunities` as a lazy stream: consumers stop early.
class ContactCombinations {
public:
    ContactCombinations(const std::vector<ContactEvent>& opportunities, std::int64_t max_events, std::int64_t limit,
                        std::vector<LadderWindow> ladder_windows, std::function<bool()> cancelled,
                        bool independent_events);
    ~ContactCombinations();
    std::optional<std::vector<ContactEvent>> next();

private:
    struct State;
    std::unique_ptr<State> state_;
};

// The contact profiles between the two tops over `opportunities`: distinct profiles, the combinations tried and the
// work limit; never complete, since the combinations are bounded without route-specific pruning.
struct ContactProfiles {
    std::vector<Profile> profiles;
    std::int64_t attempts = 0, work_limit = 0;
};
ContactProfiles generate_contact_profiles(double source_top, const std::optional<double>& target_top,
                                          const std::vector<ContactEvent>& opportunities, std::int64_t max_inputs,
                                          std::int64_t max_events, std::int64_t limit,
                                          const std::optional<std::vector<bool>>& ladder,
                                          const std::optional<std::vector<bool>>& sneak,
                                          const std::vector<LadderWindow>& ladder_windows,
                                          std::function<bool()> cancelled, std::optional<std::int64_t> max_horizontal);

}  // namespace pkc
