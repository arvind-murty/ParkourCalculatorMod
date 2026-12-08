#include "pkc/frame/natural_jump.hpp"

#include <algorithm>
#include <cmath>
#include <map>

#include "../envelopes_internal.hpp"
#include "../schema.hpp"

namespace pkc::frame {
namespace {

constexpr double kTau = 2 * M_PI;

// How far `x` misses the row (0 when met).
double violation(const ConstraintRow& row, double x) {
    if (row.cmp == Comparison::greater_equal) return std::max(0., row.rhs - x);
    if (row.cmp == Comparison::less_equal) return std::max(0., x - row.rhs);
    return std::fabs(x - row.rhs);
}

}  // namespace

NaturalJump natural_jump(const JumpStart& start, const Model& coefficients, std::array<double, 2> target,
                         const std::vector<ConstraintRow>& rows) {
    const std::vector<double>& friction = coefficients.friction;
    const std::size_t ticks = friction.size();
    // The coast point's share of the start velocity: travel_radii from speed 1 without acceleration.
    const std::vector<double> alpha = travel_radii(1., std::vector<double>(ticks, 0.), friction, 0.);
    const std::array<double, 2> coast{start.position[0] + alpha[ticks] * start.velocity[0],
                                      start.position[1] + alpha[ticks] * start.velocity[1]};
    double heading = std::atan2(target[1] - coast[1], target[0] - coast[0]);
    if (heading < 0) heading += kTau;
    return natural_jump_at(start, coefficients, heading, target, rows);
}

NaturalJump natural_jump_at(const JumpStart& start, const Model& coefficients, double heading,
                            std::array<double, 2> target, const std::vector<ConstraintRow>& rows) {
    const std::vector<double>&magnitude = coefficients.magnitude, &friction = coefficients.friction;
    if (magnitude.size() != friction.size() || magnitude.empty()) fail("A natural jump needs one coefficient per tick");
    const std::size_t ticks = magnitude.size();
    for (const ConstraintRow& row : rows)
        if ((row.mode != ConstraintMode::x && row.mode != ConstraintMode::z) || row.t2 || !row.t1 || *row.t1 < 0 ||
            *row.t1 > static_cast<std::int64_t>(ticks))
            fail("A natural jump takes single-tick X or Z rows within the jump");

    // The relaxed model's own update (validation/numerical.cpp replay), so a replay of this heading matches exactly.
    const std::array<double, 2> u{std::cos(heading), std::sin(heading)};
    std::array<double, 2> p = start.position, v = start.velocity;
    NaturalJump out;
    out.heading = heading;
    out.positions = {p};
    out.velocities = {v};
    for (std::size_t t = 0; t < ticks; ++t) {
        for (int axis = 0; axis < 2; ++axis) {
            const double displacement = v[axis] + magnitude[t] * u[axis];
            p[axis] = p[axis] + displacement;
            v[axis] = friction[t] * displacement;
        }
        out.positions.push_back(p);
        out.velocities.push_back(v);
    }
    std::map<std::int64_t, std::array<std::array<double, 2>, 2>> regions;  // tick -> per axis [lo, hi]
    for (const ConstraintRow& row : rows) {
        const int axis = row.mode == ConstraintMode::x ? 0 : 1;
        out.miss = std::max(out.miss, violation(row, out.positions[static_cast<std::size_t>(*row.t1)][axis]));
        auto [found, fresh] = regions.try_emplace(*row.t1);
        if (fresh) found->second = {{{-INFINITY, INFINITY}, {-INFINITY, INFINITY}}};
        std::array<double, 2>& bounds = found->second[axis];
        if (row.cmp != Comparison::less_equal) bounds[0] = std::max(bounds[0], row.rhs);
        if (row.cmp != Comparison::greater_equal) bounds[1] = std::min(bounds[1], row.rhs);
    }
    // Fit: per constrained state, 1 less its distance from that tick's region over its distance from the start, so it
    // falls off with the miss whether the jump carries past, falls short of or passes beside the region.
    for (const auto& [tick, region] : regions) {
        const std::array<double, 2>& q = out.positions[static_cast<std::size_t>(tick)];
        std::array<double, 2> off{};
        for (int axis = 0; axis < 2; ++axis)
            off[axis] = std::max({region[axis][0] - q[axis], 0., q[axis] - region[axis][1]});
        const double away = std::hypot(off[0], off[1]);
        const double travel = std::hypot(q[0] - start.position[0], q[1] - start.position[1]);
        const double tick_fit = travel > 0. ? std::max(0., 1. - away / travel) : 0.;
        if (away > 0. && (!out.fit_tick || tick_fit < out.fit)) {
            out.fit = tick_fit;
            out.fit_tick = tick;
        }
    }
    out.fits = out.miss == 0.;
    out.distance = std::hypot(p[0] - target[0], p[1] - target[1]);
    return out;
}

}  // namespace pkc::frame
