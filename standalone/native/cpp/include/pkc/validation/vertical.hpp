// Independent check of a selected vertical/contact schedule.
#pragma once

#include <vector>

#include "pkc/scene/route.hpp"
#include "pkc/value.hpp"

namespace pkc {

// The check of a plan's vertical schedule against the program's profile: the simulated heights, vertical speeds and
// ground flags of its setup, and whether they match the profile and the plan's grounded inputs.
struct VerticalCheck {
    bool feasible = false;
    VerticalSetup vertical;
    std::vector<double> y, vy;
    std::vector<bool> on_ground;
};

VerticalCheck validate_vertical_schedule(const Route& route, const Profile& profile, const Plan& plan);
// The plan's vertical schedule as the program's own trace already holds it, without the replay: the setup
// validate_vertical_schedule checks, with the profile's heights, vertical speeds and ground flags. For a generated
// program (every state the transfer table's or a free trace's, joined by composition) it equals the check's; the
// final route, the repair and the ordered route still check theirs.
VerticalCheck scheduled_vertical(const Route& route, const Profile& profile, const Plan& plan);
Value to_value(const VerticalCheck& check);

// The check's setup with its heights and vertical speeds as the reference a solve uses.
VerticalSetup with_reference(const VerticalCheck& check);

}  // namespace pkc
