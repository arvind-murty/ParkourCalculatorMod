// Leave classes and sets, the drop rule and a way's rows.
#include "pkc/constraints/contacts.hpp"

#include <algorithm>
#include <cmath>
#include <functional>
#include <string>
#include <utility>
#include <vector>

#include "../schema.hpp"

namespace pkc {

std::vector<std::size_t> open_ways(const std::vector<std::vector<std::size_t>>& sets,
                                   const std::function<bool(std::size_t)>& open) {
    for (const std::vector<std::size_t>& set : sets) {
        std::vector<std::size_t> out;
        for (std::size_t i : set)
            if (open(i)) out.push_back(i);
        if (!out.empty()) return out;
    }
    return {};
}

std::vector<ConstraintRow> way_rows(const FaceSide& way, std::int64_t state, const std::string& name) {
    std::vector<ConstraintRow> rows;
    for (const SideBound& b : way.bounds)
        rows.push_back(ConstraintRow{b.direction > 0 ? Comparison::greater_equal : Comparison::less_equal,
                                     b.axis == Axis::x ? ConstraintMode::x : ConstraintMode::z, name,
                                     b.plane + static_cast<double>(b.direction) * kSolverMargin, state});
    return rows;
}

LeaveClass leave_class(const Face& face, const std::vector<SideBound>& ahead, const std::vector<SideBound>& behind,
                       const Region& next) {
    // The face's extent on X and Z: its least edge facing - and its greatest facing +.
    double least[2] = {INFINITY, INFINITY}, greatest[2] = {-INFINITY, -INFINITY};
    for (const Edge& e : face.edges) {
        const int k = e.axis == 0 ? 0 : 1;
        if (e.sign < 0)
            least[k] = std::min(least[k], e.coordinate);
        else
            greatest[k] = std::max(greatest[k], e.coordinate);
    }
    const Region& n = next;  // [x0, z0, x1, z1]
    for (const SideBound& b : behind) {
        const int k = b.axis == Axis::x ? 0 : 1;
        if (b.direction > 0 ? n[k + 2] <= least[k] : n[k] >= greatest[k]) return LeaveClass::backward;
    }
    for (const SideBound& a : ahead) {
        const int k = a.axis == Axis::x ? 0 : 1;
        if (a.direction > 0 ? n[k] >= a.plane : n[k + 2] <= a.plane) return LeaveClass::forward;
    }
    return LeaveClass::side;
}

LeaveClass way_class(const Face& face, const FaceSide& way, const Region& next) {
    // Only the edges the way crosses: a bound where ways_off cut it back at a wall is never crossed.
    std::vector<SideBound> crossed;
    for (const Edge* e : touched_edges(face, way.region))
        crossed.push_back(SideBound{e->axis == 0 ? Axis::x : Axis::z, e->sign, e->coordinate});
    return leave_class(face, crossed, crossed, next);
}

std::vector<std::vector<std::size_t>> leave_sets(const Face& face, const std::vector<FaceSide>& ways,
                                                 const std::optional<Region>& next,
                                                 const std::array<double, 2>& midpoint) {
    std::vector<std::size_t> forward, side, backward;
    for (std::size_t i = 0; i < ways.size(); ++i) {
        const LeaveClass c = next ? way_class(face, ways[i], *next) : LeaveClass::side;
        (c == LeaveClass::backward ? backward : c == LeaveClass::forward ? forward : side).push_back(i);
    }
    std::vector<Rect> regions;
    for (const FaceSide& way : ways) regions.push_back(way.region);
    return landing_sets(forward, side, backward, regions, midpoint);
}

std::vector<std::vector<std::size_t>> landing_sets(const std::vector<std::size_t>& forward,
                                                   const std::vector<std::size_t>& side,
                                                   const std::vector<std::size_t>& backward,
                                                   const std::vector<Rect>& regions,
                                                   const std::optional<std::array<double, 2>>& midpoint) {
    auto ordered = [&](const std::vector<std::size_t>& set) {
        return midpoint ? nearest_first(regions, set, *midpoint) : set;
    };
    std::vector<std::size_t> first = ordered(forward);
    for (std::size_t i : ordered(side)) first.push_back(i);
    std::vector<std::vector<std::size_t>> out;
    if (!first.empty()) out.push_back(first);
    if (!backward.empty()) out.push_back(ordered(backward));
    return out;
}

std::vector<std::size_t> nearest_first(const std::vector<Rect>& regions, std::vector<std::size_t> set,
                                       const std::array<double, 2>& midpoint) {
    auto distance = [&](std::size_t i) {
        const Rect& r = regions.at(i);
        return std::hypot(std::max({0., r[0] - midpoint[0], midpoint[0] - r[2]}),
                          std::max({0., r[1] - midpoint[1], midpoint[1] - r[3]}));
    };
    std::stable_sort(set.begin(), set.end(), [&](std::size_t a, std::size_t b) { return distance(a) < distance(b); });
    return set;
}

}  // namespace pkc
