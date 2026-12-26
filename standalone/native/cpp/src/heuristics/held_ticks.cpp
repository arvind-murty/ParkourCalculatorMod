#include "pkc/heuristics/held_ticks.hpp"

#include <algorithm>
#include <cmath>
#include <optional>

#include "../envelopes_internal.hpp"

namespace pkc {
namespace {

struct Through {
    double length{};
    std::array<double, 2> at{};  // where the path meets the region
};

// The shortest path from `p` through the rectangle `r` ([x0, z0, x1, z1]) to `q`. When the segment pq meets r it is
// that segment, meeting r where it enters. Otherwise the least lies on r's boundary: along each edge's line the
// length is convex with its least where the segment from p to q, reflected onto one side of the line, crosses it (at
// the share of the way given by the two points' distances from the line), so each edge's best point is that one held
// to the edge.
Through through(const std::array<double, 2>& p, const Region& r, const std::array<double, 2>& q) {
    const double dx = q[0] - p[0], dz = q[1] - p[1];
    double enter = 0., leave = 1.;  // Liang-Barsky
    bool meets = true;
    for (std::size_t k = 0; k < 2 && meets; ++k) {
        const double from = p[k], step = k == 0 ? dx : dz, lo = r[k], hi = r[k + 2];
        if (step == 0.) {
            meets = from >= lo && from <= hi;
            continue;
        }
        double a = (lo - from) / step, b = (hi - from) / step;
        if (a > b) std::swap(a, b);
        enter = std::max(enter, a);
        leave = std::min(leave, b);
        meets = enter <= leave;
    }
    if (meets)  // held to r against rounding: the entry lies on it
        return {std::hypot(dx, dz),
                {std::clamp(p[0] + enter * dx, r[0], r[2]), std::clamp(p[1] + enter * dz, r[1], r[3])}};
    std::optional<Through> best;
    for (std::size_t k = 0; k < 2; ++k)  // k: the axis the edge's line is fixed on
        for (const double line : {r[k], r[k + 2]}) {
            const std::size_t o = 1 - k;  // the axis along the edge
            const double from = std::fabs(p[k] - line), to = std::fabs(q[k] - line);
            const double share = from + to > 0. ? from / (from + to) : 0.;
            const double along = std::clamp(p[o] + share * (q[o] - p[o]), r[o], r[o + 2]);
            std::array<double, 2> at{};
            at[k] = line;
            at[o] = along;
            const double length = std::hypot(at[0] - p[0], at[1] - p[1]) + std::hypot(q[0] - at[0], q[1] - at[1]);
            if (!best || length < best->length) best = Through{length, at};
        }
    return *best;
}

}  // namespace

NaturalFit natural_fit(const std::vector<double>& point, const std::vector<double>& velocity,
                       const std::vector<Region>& held, const std::vector<NumBox>& anchor_set,
                       const std::vector<double>& magnitudes, const std::vector<double>& frictions,
                       const std::vector<Region>& via) {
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
    std::optional<Through> path;
    for (const Region& r : via) {
        const Through t = through({point[0], point[1]}, r, out.q);
        if (!path || t.length < path->length) path = t;
    }
    if (path) {
        out.room = path->length;
        out.via = path->at;
    }
    const double dx = g[0] - point[0], dz = g[2] - point[1], length = std::hypot(dx, dz);
    const double speed = length > 0. ? (velocity[0] * dx + velocity[1] * dz) / length : 0.;
    out.travel = travel_radii(speed, magnitudes, frictions, 0.).back();
    out.fits = out.room > kNaturalFitFactor * out.travel;
    return out;
}

}  // namespace pkc
