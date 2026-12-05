#include "pkc/frame/natural_jump.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <map>
#include <string>
#include <vector>

#include "../envelopes_internal.hpp"
#include "../schema.hpp"
#include "../value_ops.hpp"

namespace pkc::frame {
namespace {

constexpr double kTau = 2 * M_PI;

double d(const Value& v) { return num(v).value; }

struct Row {
    std::int64_t tick;
    int axis;
    std::string cmp;
    double rhs;
};

// How far `x` misses the row (0 when met).
double violation(const Row& row, double x) {
    if (row.cmp == "GE") return std::max(0., row.rhs - x);
    if (row.cmp == "LE") return std::max(0., x - row.rhs);
    return std::fabs(x - row.rhs);
}

}  // namespace

Value natural_jump(const Value& start_value, const Value& coefficients_value, const Value& target_value,
                   const Value& rows_value) {
    const Object& start = fields(start_value);
    const Array &position = items(at(start, "position")), &velocity = items(at(start, "velocity"));
    const Array& friction = items(at(fields(coefficients_value), "friction"));
    const std::size_t ticks = friction.size();
    // The coast point's share of the start velocity: travel_radii from speed 1 without acceleration.
    const std::vector<double> alpha = travel_radii(1., Array(ticks, real(0.)), friction, 0.);
    const std::array<double, 2> coast{d(position[0]) + alpha[ticks] * d(velocity[0]),
                                      d(position[1]) + alpha[ticks] * d(velocity[1])};
    double heading = std::atan2(d(items(target_value)[1]) - coast[1], d(items(target_value)[0]) - coast[0]);
    if (heading < 0) heading += kTau;
    return natural_jump_at(start_value, coefficients_value, heading, target_value, rows_value);
}

Value natural_jump_at(const Value& start_value, const Value& coefficients_value, double heading,
                      const Value& target_value, const Value& rows_value) {
    const Object& start = fields(start_value);
    const Array &position = items(at(start, "position")), &velocity = items(at(start, "velocity"));
    const std::array<double, 2> p0{d(position[0]), d(position[1])}, v0{d(velocity[0]), d(velocity[1])};
    const Object& coefficients = fields(coefficients_value);
    const Array &magnitude = items(at(coefficients, "magnitude")), &friction = items(at(coefficients, "friction"));
    if (magnitude.size() != friction.size() || magnitude.empty()) fail("A natural jump needs one coefficient per tick");
    const std::size_t ticks = magnitude.size();
    const std::array<double, 2> target{d(items(target_value)[0]), d(items(target_value)[1])};

    std::vector<Row> rows;
    for (const Value& row_value : items(rows_value)) {
        const Object& row = fields(row_value);
        const std::string& mode = as_text(at(row, "mode"));
        const std::string& cmp = as_text(at(row, "cmp"));
        const std::int64_t tick = as_int(at(row, "t1"));
        if ((mode != "X" && mode != "Z") || !is_null(get_or_null(row, "t2")) || tick < 0 ||
            tick > static_cast<std::int64_t>(ticks) || (cmp != "GE" && cmp != "LE" && cmp != "EQ"))
            fail("A natural jump takes single-tick X or Z rows within the jump");
        rows.push_back({tick, mode == "X" ? 0 : 1, cmp, d(at(row, "rhs"))});
    }

    // The relaxed model's own update (validation/numerical.cpp replay), so a replay of this heading matches exactly.
    const std::array<double, 2> u{std::cos(heading), std::sin(heading)};
    std::array<double, 2> p = p0, v = v0;
    Array positions{array({real(p[0]), real(p[1])})}, velocities{array({real(v[0]), real(v[1])})};
    for (std::size_t t = 0; t < ticks; ++t) {
        for (int axis = 0; axis < 2; ++axis) {
            const double displacement = v[axis] + d(magnitude[t]) * u[axis];
            p[axis] = p[axis] + displacement;
            v[axis] = d(friction[t]) * displacement;
        }
        positions.push_back(array({real(p[0]), real(p[1])}));
        velocities.push_back(array({real(v[0]), real(v[1])}));
    }
    double miss = 0.;
    std::map<std::int64_t, std::array<std::array<double, 2>, 2>> regions;  // tick -> per axis [lo, hi]
    for (const Row& row : rows) {
        miss = std::max(miss, violation(row, d(items(positions[row.tick])[row.axis])));
        auto [found, fresh] = regions.try_emplace(row.tick);
        if (fresh) found->second = {{{-INFINITY, INFINITY}, {-INFINITY, INFINITY}}};
        std::array<double, 2>& bounds = found->second[row.axis];
        if (row.cmp != "LE") bounds[0] = std::max(bounds[0], row.rhs);
        if (row.cmp != "GE") bounds[1] = std::min(bounds[1], row.rhs);
    }
    // Fit: per constrained state, 1 less its distance from that tick's region over its distance from the start, so it
    // falls off with the miss whether the jump carries past, falls short of or passes beside the region.
    double fit = 1.;
    Value fit_tick = kNull;
    for (const auto& [tick, region] : regions) {
        const Array& state = items(positions[static_cast<std::size_t>(tick)]);
        const std::array<double, 2> q{d(state[0]), d(state[1])};
        std::array<double, 2> off{};
        for (int axis = 0; axis < 2; ++axis)
            off[axis] = std::max({region[axis][0] - q[axis], 0., q[axis] - region[axis][1]});
        const double away = std::hypot(off[0], off[1]), travel = std::hypot(q[0] - p0[0], q[1] - p0[1]);
        const double tick_fit = travel > 0. ? std::max(0., 1. - away / travel) : 0.;
        if (away > 0. && (is_null(fit_tick) || tick_fit < fit)) {
            fit = tick_fit;
            fit_tick = integer_value(tick);
        }
    }
    return object({{"fits", boolean(miss == 0.)},
                   {"fit", real(fit)},
                   {"fitTick", fit_tick},
                   {"heading", real(heading)},
                   {"positions", array(std::move(positions))},
                   {"velocities", array(std::move(velocities))},
                   {"distance", real(std::hypot(p[0] - target[0], p[1] - target[1]))},
                   {"miss", real(miss)}});
}

}  // namespace pkc::frame
