#include "pkc/frame/natural_jump.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <string>
#include <utility>
#include <vector>

#include "../envelopes_internal.hpp"
#include "../schema.hpp"
#include "../value_ops.hpp"

namespace pkc::frame {
namespace {

constexpr double kTau = 2 * M_PI;

double d(const Value& v) { return num(v).value; }

using Arcs = std::vector<std::pair<double, double>>;  // heading intervals [lo, hi] within [0, 2 pi]

Arcs arc(double lo, double width) {
    if (width >= kTau) return {{0., kTau}};
    lo = std::fmod(lo, kTau);
    if (lo < 0) lo += kTau;
    if (lo + width <= kTau) return {{lo, lo + width}};
    return {{0., lo + width - kTau}, {lo, kTau}};
}

Arcs intersect(const Arcs& a, const Arcs& b) {
    Arcs out;
    for (const auto& [alo, ahi] : a)
        for (const auto& [blo, bhi] : b)
            if (std::max(alo, blo) <= std::min(ahi, bhi)) out.emplace_back(std::max(alo, blo), std::min(ahi, bhi));
    return out;
}

// The headings with u[axis] >= k (ge) or <= k, u = (cos, sin).
Arcs allowed(int axis, bool ge, double k) {
    if (ge ? k <= -1 : k >= 1) return {{0., kTau}};
    if (ge ? k > 1 : k < -1) return {};
    if (axis == 0) {
        const double a = std::acos(k);
        return ge ? arc(-a, 2 * a) : arc(a, kTau - 2 * a);
    }
    const double s = std::asin(k);
    return ge ? arc(s, M_PI - 2 * s) : arc(M_PI - s, M_PI + 2 * s);
}

double turn(double a, double b) {  // the angle between two headings
    const double d = std::fmod(std::fabs(a - b), kTau);
    return std::min(d, kTau - d);
}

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
    const std::array<double, 2> p0{d(position[0]), d(position[1])}, v0{d(velocity[0]), d(velocity[1])};
    const Object& coefficients = fields(coefficients_value);
    const Array &magnitude = items(at(coefficients, "magnitude")), &friction = items(at(coefficients, "friction"));
    if (magnitude.size() != friction.size() || magnitude.empty()) fail("A natural jump needs one coefficient per tick");
    const std::size_t ticks = magnitude.size();
    const std::array<double, 2> target{d(items(target_value)[0]), d(items(target_value)[1])};
    // State t is p0 + alpha_t v0 + beta_t u: travel_radii from speed 1 without acceleration, and from rest with it.
    const std::vector<double> alpha = travel_radii(1., Array(ticks, real(0.)), friction, 0.);
    const std::vector<double> beta = travel_radii(0., magnitude, friction, 0.);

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

    Arcs headings{{0., kTau}};
    for (const Row& row : rows) {
        const double coast = p0[row.axis] + alpha[row.tick] * v0[row.axis], reach = beta[row.tick];
        for (const bool ge : {true, false}) {
            if (row.cmp == (ge ? "LE" : "GE")) continue;
            if (reach > 0) {
                headings = intersect(headings, allowed(row.axis, ge, (row.rhs - coast) / reach));
            } else if (ge ? coast < row.rhs : coast > row.rhs) {
                headings.clear();  // no acceleration reaches this tick yet
            }
        }
    }
    const std::array<double, 2> coast{p0[0] + alpha[ticks] * v0[0], p0[1] + alpha[ticks] * v0[1]};
    double heading = std::atan2(target[1] - coast[1], target[0] - coast[0]);
    if (heading < 0) heading += kTau;
    const double aimed = heading;
    if (!headings.empty() && std::none_of(headings.begin(), headings.end(), [&](const auto& a) {
            return a.first <= heading && heading <= a.second;
        })) {
        double best = headings.front().first;
        for (const auto& [lo, hi] : headings)
            for (const double end : {lo, hi})
                if (turn(end, heading) < turn(best, heading)) best = end;
        heading = best;
    }

    // The relaxed model's own update (validation/numerical.cpp replay), so a replay of this heading matches exactly.
    const std::array<double, 2> u{std::cos(heading), std::sin(heading)};
    std::array<double, 2> p = p0, v = v0;
    Array positions{array({real(p[0]), real(p[1])})};
    for (std::size_t t = 0; t < ticks; ++t) {
        for (int axis = 0; axis < 2; ++axis) {
            const double displacement = v[axis] + d(magnitude[t]) * u[axis];
            p[axis] = p[axis] + displacement;
            v[axis] = d(friction[t]) * displacement;
        }
        positions.push_back(array({real(p[0]), real(p[1])}));
    }
    double miss = 0.;
    for (const Row& row : rows) miss = std::max(miss, violation(row, d(items(positions[row.tick])[row.axis])));
    return object({{"fits", boolean(!headings.empty())},
                   {"heading", real(heading)},
                   {"turn", real(turn(heading, aimed))},
                   {"positions", array(std::move(positions))},
                   {"distance", real(std::hypot(p[0] - target[0], p[1] - target[1]))},
                   {"miss", real(miss)}});
}

}  // namespace pkc::frame
