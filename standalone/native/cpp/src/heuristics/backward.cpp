#include "pkc/heuristics/backward.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <utility>

#include "../angles.hpp"

namespace pkc {

LegClass leg_class(double dx, double dz) {
    const std::int64_t sx = std::copysign(1., dx) > 0 ? 1 : -1, sz = std::copysign(1., dz) > 0 ? 1 : -1;
    if (std::min(std::fabs(dx), std::fabs(dz)) <= std::tan(radians(kAxisLegDegrees)) * std::max(std::fabs(dx), std::fabs(dz))) {
        if (std::fabs(dx) >= std::fabs(dz)) return {{static_cast<double>(sx), 0.}, {{Axis::x, sx}, {Axis::z, 1}, {Axis::z, -1}}};
        return {{0., static_cast<double>(sz)}, {{Axis::z, sz}, {Axis::x, 1}, {Axis::x, -1}}};
    }
    return {{std::copysign(std::sqrt(.5), dx), std::copysign(std::sqrt(.5), dz)}, {{Axis::x, sx}, {Axis::z, sz}}};
}

namespace {

// A horizontal box: unbounded in height, so nearest points and gaps are measured in x and z.
NumBox horizontal(double x0, double z0, double x1, double z1) {
    constexpr double inf = std::numeric_limits<double>::infinity();
    return {x0, -inf, z0, x1, inf, z1};
}

}  // namespace

std::optional<BackwardMeasures> backward_measures(const Forward& forward, const std::optional<Region>& reachable) {
    const BackwardRules& rules = forward.rules;
    if (rules.closer == RuleMode::off && rules.arrives_away == RuleMode::off) return std::nullopt;
    if (!reachable) return BackwardMeasures{};
    const Region& part = *reachable;
    std::vector<NumBox> target;
    for (const NumBox& b : forward.target) target.push_back(horizontal(b[0], b[2], b[3], b[5]));
    const std::array<double, 3> d{forward.point[0], 0., forward.point[1]};
    const auto gap = [&](const std::array<double, 3>& p) {
        const std::array<double, 3> q = nearest(target, p);
        return std::hypot(q[0] - p[0], q[2] - p[2]);
    };
    // The part of the landing nearest the target; a rule fires only where it fires at every point of it.
    const std::vector<NumBox> set = nearest_set({horizontal(part[0], part[1], part[2], part[3])}, target);
    std::vector<std::array<double, 3>> corners;
    for (const NumBox& b : set)
        for (const double x : {b[0], b[3]})
            for (const double z : {b[2], b[5]}) corners.push_back({x, 0., z});
    BackwardMeasures out;
    // Every point of the set has the same gap to the target.
    if (rules.closer != RuleMode::off) out.closer = gap(corners.front()) - gap(d);
    if (rules.arrives_away != RuleMode::off) {
        // How far past the line through q (the target's point nearest the corner) normal to d -> q, the least of
        // the corners: for the pieces nearest_set makes, that is the least over the piece.
        for (const std::array<double, 3>& p : corners) {
            const std::array<double, 3> q = nearest(target, p);
            const double ux = q[0] - d[0], uz = q[2] - d[2], length = std::hypot(ux, uz);
            const double past = ((p[0] - q[0]) * ux + (p[2] - q[2]) * uz) / length;
            if (!out.arrives_away || past < *out.arrives_away) out.arrives_away = past;
        }
    }
    return out;
}

std::optional<BackwardVerdict> judge_region(const Forward& forward, const Region& part,
                                            const std::optional<BackwardMeasures>& measures) {
    const double x0 = part[0], z0 = part[1], x1 = part[2], z1 = part[3];
    // Order disallowed moves by larger need, then larger side name.
    std::optional<std::pair<double, AxisSide>> worst;
    for (Axis axis : {Axis::x, Axis::z})
        for (std::int64_t sign : {-1, 1}) {
            if (forward.allowed.count({axis, sign})) continue;
            const double point = forward.point[axis == Axis::x ? 0 : 1];
            const double need = sign < 0 ? point - (axis == Axis::x ? x1 : z1) : (axis == Axis::x ? x0 : z0) - point;
            std::pair<double, AxisSide> candidate{need, axis_side(axis, sign)};
            if (!worst || candidate > *worst) worst = std::move(candidate);
        }
    if (worst->first > forward.margin)
        return BackwardVerdict{BackwardReason::behind_decision_point, worst->second, worst->first, forward.margin,
                               measures};
    if (!measures) return std::nullopt;
    const BackwardRules& rules = forward.rules;
    if (rules.closer == RuleMode::on && measures->closer && *measures->closer > *rules.closer_margin)
        return BackwardVerdict{BackwardReason::closer, std::nullopt, measures->closer, rules.closer_margin, measures};
    if (rules.arrives_away == RuleMode::on && measures->arrives_away && *measures->arrives_away > *rules.away_margin)
        return BackwardVerdict{BackwardReason::arrives_away, std::nullopt, measures->arrives_away, rules.away_margin,
                               measures};
    return std::nullopt;
}

std::optional<BackwardVerdict> judge_entry(const Forward& forward, Axis axis, std::int64_t sign) {
    if (forward.allowed.count({axis, -sign})) return std::nullopt;
    return BackwardVerdict{BackwardReason::entry_against_guide, axis_side(axis, sign), std::nullopt, std::nullopt,
                           std::nullopt};
}

}  // namespace pkc
