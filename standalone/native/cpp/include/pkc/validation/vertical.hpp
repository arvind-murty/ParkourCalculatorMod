// Independent check of a selected vertical/contact schedule.
#pragma once

#include <vector>

#include "pkc/scene/route.hpp"
#include "pkc/value.hpp"

namespace pkc {

// The check of a plan's vertical schedule against the profiles: the simulated heights, vertical speeds and ground
// flags of its setup, and whether they match the profiles and the plan's grounded inputs.
struct VerticalCheck {
    bool feasible = false;
    VerticalSetup vertical;
    std::vector<double> y, vy;
    std::vector<bool> on_ground;
};

VerticalCheck validate_vertical_schedule(const Route& route, const std::vector<LegProfile>& profiles,
                                         const Plan& plan);
Value to_value(const VerticalCheck& check);

// The check's setup with its heights and vertical speeds as the reference a solve uses.
VerticalSetup with_reference(const VerticalCheck& check);

}  // namespace pkc
