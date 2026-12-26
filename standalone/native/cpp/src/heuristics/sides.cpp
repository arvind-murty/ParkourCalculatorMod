#include "pkc/heuristics/sides.hpp"

#include <algorithm>

namespace pkc {

bool forward_side(const ConstraintRow& row, const std::vector<double>& point) {
    const double value = point.at(row.mode == ConstraintMode::x ? 0 : 1);
    return row.cmp == Comparison::less_equal ? value <= row.rhs + kFacedTolerance : value >= row.rhs - kFacedTolerance;
}

namespace {

// The direction a side faces: its outside row's axis and sign.
Move facing(const ConstraintRow& row) {
    return {row.mode == ConstraintMode::x ? Axis::x : Axis::z, row.cmp == Comparison::less_equal ? -1 : 1};
}

}  // namespace

SideRole side_role(const ConstraintRow& entered, const std::vector<ConstraintRow>& edges,
                   const std::vector<double>& point, const std::set<Move>* allowed,
                   const std::vector<ConstraintRow>& hit) {
    std::set<Move> faced;  // the directions of the sides the decision point faces: one, or two adjacent
    if (!hit.empty()) {
        for (const ConstraintRow& h : hit)
            if (h.mode == entered.mode && h.cmp == entered.cmp && h.rhs == entered.rhs) return SideRole::forward;
        faced.insert(facing(hit.front()));
    } else {
        if (forward_side(entered, point)) return SideRole::forward;
        for (const ConstraintRow& e : edges)
            if (forward_side(e, point)) faced.insert(facing(e));
    }
    const auto [axis, sign] = facing(entered);
    if (faced.empty())  // inside the face's span (a grind under its ceiling): entering moves -sign along the axis
        return !allowed || allowed->count({axis, -sign}) ? SideRole::held : SideRole::against_guide;
    if (faced.count({axis, sign})) return SideRole::held;  // another edge facing the same way is
    if (faced.count({axis, -sign})) return allowed ? SideRole::behind : SideRole::held;
    return SideRole::held;  // adjacent to a faced side
}

MoveRole move_role(const std::vector<SideRole>& roles) {
    for (std::size_t i = 0; i < roles.size(); ++i)
        if (roles[i] == SideRole::behind || roles[i] == SideRole::against_guide) return {roles[i], i};
    const bool forward = !roles.empty() && std::all_of(roles.begin(), roles.end(),
                                                       [](SideRole r) { return r == SideRole::forward; });
    return {forward ? SideRole::forward : SideRole::held, 0};
}

}  // namespace pkc
