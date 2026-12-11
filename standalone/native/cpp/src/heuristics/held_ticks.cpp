#include "pkc/heuristics/held_ticks.hpp"

#include <cmath>

#include "../envelopes_internal.hpp"
#include "pkc/heuristics/takeoff.hpp"

namespace pkc {

NaturalFit natural_fit(const std::vector<double>& point, const std::vector<double>& velocity,
                       const std::vector<Region>& held, const std::vector<NumBox>& anchor_set,
                       const std::vector<double>& magnitudes, const std::vector<double>& frictions) {
    // Flat boxes at y 0: the fit is horizontal.
    std::vector<NumBox> faces, target;
    for (const Region& r : held) faces.push_back({r[0], 0., r[1], r[2], 0., r[3]});
    for (const NumBox& b : anchor_set) target.push_back({b[0], 0., b[2], b[3], 0., b[5]});
    const std::array<double, 3> q = nearest(nearest_set(faces, target), {point[0], 0., point[1]});
    const std::array<double, 3> g = nearest(target, q);
    NaturalFit out;
    out.q = {q[0], q[2]};
    out.g = {g[0], g[2]};
    out.room = std::hypot(q[0] - point[0], q[2] - point[1]);
    const double dx = g[0] - point[0], dz = g[2] - point[1], length = std::hypot(dx, dz);
    const double speed = length > 0. ? (velocity[0] * dx + velocity[1] * dz) / length : 0.;
    out.travel = travel_radii(speed, magnitudes, frictions, 0.).back();
    out.fits = out.room > kSameFaceFitFactor * out.travel;
    return out;
}

StratTicks strat_ticks(std::int64_t run_ticks, const std::vector<std::int64_t>& airtimes) {
    StratTicks out;
    out.grounded.assign(static_cast<std::size_t>(run_ticks), true);
    out.jump.assign(static_cast<std::size_t>(run_ticks), false);
    for (std::int64_t airtime : airtimes)
        for (std::int64_t t = 0; t < airtime; ++t) {
            out.grounded.push_back(t == 0);
            out.jump.push_back(t == 0);
        }
    return out;
}

}  // namespace pkc
