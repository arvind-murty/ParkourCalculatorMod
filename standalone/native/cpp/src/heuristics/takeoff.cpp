#include "pkc/heuristics/takeoff.hpp"

#include <algorithm>
#include <cmath>

#include "pkc/heuristics/backward.hpp"

namespace pkc {

SameFaceFit same_face_fit(const std::vector<double>& point, const std::vector<double>& velocity,
                          const std::array<double, 2>& direction, const std::vector<Region>& regions,
                          const std::vector<double>& magnitudes, const std::vector<double>& frictions) {
    const auto [dx, dz] = direction;
    const std::array<double, 2> u = leg_class(dx, dz).heading;
    const double px = point[0], pz = point[1];
    double room = -INFINITY;
    for (const Region& r : regions)
        for (double x : {r[0], r[2]})
            for (double z : {r[1], r[3]}) room = std::max(room, (x - px) * u[0] + (z - pz) * u[1]);
    double speed = velocity[0] * dx + velocity[1] * dz, radius = 0.;
    for (std::size_t t = 0; t < magnitudes.size(); ++t) {
        const double move = speed + magnitudes[t] + 0.;  // travel_radii
        radius += move;
        speed = frictions[t] * move;
    }
    return {room, radius, room > kSameFaceFitFactor * radius, {}, {}};
}

}  // namespace pkc
