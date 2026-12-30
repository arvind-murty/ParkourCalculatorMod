#include "transfer_variants.hpp"

#include <algorithm>
#include <cmath>
#include <set>
#include <tuple>
#include <utility>

#include "../schema.hpp"
#include "pkc/movement/cases.hpp"

namespace pkc {
namespace {

using Rows = std::vector<ConstraintRow>;

Rows joined(Rows a, const Rows& b) {
    a.insert(a.end(), b.begin(), b.end());
    return a;
}

}  // namespace

bool Reach::all_along(const HeldRegions& a, const HeldRegions& b) const {
    return !limits || limits->all_along(jumping, held_by_both(a, b));
}

std::vector<JudgedVariant> distinct(const std::vector<JudgedVariant>& all) {
    const auto before = [](const JudgedVariant* a, const JudgedVariant* b) {
        return std::tie(a->rows, a->launch) < std::tie(b->rows, b->launch);
    };
    std::set<const JudgedVariant*, decltype(before)> seen(before);
    std::vector<JudgedVariant> out;
    for (const JudgedVariant& v : all)
        if (seen.insert(&v).second) out.push_back(v);
    return out;
}

std::vector<HeldRegions> held_by(const std::vector<JudgedVariant>& variants) {
    std::vector<HeldRegions> out;
    for (const JudgedVariant& v : variants) {
        out.push_back(held_regions(v.rows));
        if (v.launch) out.back().push_back({kBeforeStart, *v.launch});
    }
    return out;
}

void keep_in_reach(std::vector<JudgedVariant>& variants, const Reach& reach) {
    if (!reach.limits) return;
    const std::vector<HeldRegions> held = held_by(variants);
    std::vector<JudgedVariant> out;
    for (std::size_t i = 0; i < variants.size(); ++i)
        if (reach.from_launch(held[i]) && reach.all_along(held[i], {})) out.push_back(std::move(variants[i]));
    variants = std::move(out);
}

std::vector<JudgedVariant> contact_rectangles(const Face& face, std::int64_t state, const Reach& reach) {
    std::vector<JudgedVariant> out;
    for (const Region& r : face.regions)
        if (reach.from_launch({{state, r}}))
            out.push_back(JudgedVariant{{with_part(finite_rows(1, r, state), RowPart::variant), r, 0, 0, std::nullopt,
                                         std::nullopt},
                                        {}, r});
    return distinct(out);
}

std::vector<JudgedVariant> entered(const Face& face, double y, std::int64_t state, const std::string& name, After after,
                                   const Reach& reach) {
    std::vector<JudgedVariant> out;
    for (const Region& r : face.regions) {
        if (!reach.from_launch({{state + 1, r}})) continue;
        const Rows rectangle = with_part(rectangle_rows(r, state + 1, region_rows(after)), RowPart::variant);
        for (const EdgeEntry& entry : entries(face, r, y, state, name))
            out.push_back(JudgedVariant{{joined(entry.rows, rectangle), r, 0, entry.rows.size(), std::nullopt, std::nullopt},
                                        {SideBound{entry.edge.axis == 0 ? Axis::x : Axis::z, -entry.edge.sign,
                                                   entry.edge.coordinate}},
                                        std::nullopt});
    }
    return distinct(out);
}

std::vector<JudgedVariant> entered_by_edge(const Face& face, double y, std::int64_t state, const std::string& name, const Reach& reach) {
    // The edges with an open side at `y`, those that touch on one line as one, each between its outermost open ends.
    struct Stretch {
        const Edge* edge;
        double lo, hi;
    };
    std::vector<Stretch> stretches;
    for (const Edge& e : face.edges)
        if (e.axis != 1 && exposed(face, e, y))
            if (const auto open = open_parts(e, face.plane); !open.empty()) stretches.push_back({&e, open.front()[0], open.back()[1]});
    std::sort(stretches.begin(), stretches.end(), [](const Stretch& a, const Stretch& b) {
        return std::tie(a.edge->axis, a.edge->sign, a.edge->coordinate, a.lo) < std::tie(b.edge->axis, b.edge->sign, b.edge->coordinate, b.lo);
    });
    std::vector<Stretch> whole;
    for (const Stretch& s : stretches) {
        const bool goes_on = !whole.empty() && whole.back().edge->axis == s.edge->axis && whole.back().edge->sign == s.edge->sign &&
                             std::fabs(whole.back().edge->coordinate - s.edge->coordinate) <= kEdgeTolerance && s.lo <= whole.back().hi + kEdgeTolerance;
        if (goes_on) whole.back().hi = std::max(whole.back().hi, s.hi);
        else whole.push_back(s);
    }

    std::vector<Region> rectangles;
    for (const Region& r : face.regions)
        if (reach.from_launch({{state + 1, r}})) rectangles.push_back(r);
    std::vector<JudgedVariant> out;
    for (const auto& [edge, lo, hi] : whole) {
        const bool faces_x = edge->axis == 0;
        const std::size_t across = faces_x ? 0 : 1, along = 1 - across;
        // Both boxes go as far from the line as a tick moves. Along it, the one the player meets the side from ends where the
        // edge does, the other a tick's move further.
        const double outward = static_cast<double>(edge->sign) * kJumpTick;
        Region before, after;
        before[across] = edge->coordinate + std::min(0., outward), before[across + 2] = edge->coordinate + std::max(0., outward);
        after[across] = edge->coordinate - std::max(0., outward), after[across + 2] = edge->coordinate - std::min(0., outward);
        Region &met = faces_x ? before : after, &other = faces_x ? after : before;
        met[along] = lo + kSolverMargin, met[along + 2] = hi - kSolverMargin;
        other[along] = lo - kJumpTick, other[along + 2] = hi + kJumpTick;
        std::vector<Region> parts;  // of the top
        for (const Region& r : rectangles)
            if (const std::optional<Region> part = within(r, after)) parts.push_back(*part);
        if (parts.empty()) continue;
        const Region onto = bounding_region(parts);
        Rows rows{outside_row(*edge, state, name)};
        for (ConstraintRow& r : rectangle_rows(before, state, name))
            if (r.mode != rows.front().mode || r.cmp != rows.front().cmp) rows.push_back(std::move(r));
        const std::size_t span = rows.size();
        rows = with_part(joined(std::move(rows), rectangle_rows(onto, state + 1, region_rows(After::top))), RowPart::variant);
        out.push_back(JudgedVariant{{std::move(rows), onto, 0, span, std::nullopt, std::nullopt},
                                    {SideBound{faces_x ? Axis::x : Axis::z, -edge->sign, edge->coordinate}},
                                    std::nullopt});
    }
    return out;
}

std::vector<JudgedVariant> ways_off_launch(const Face& face, bool supported) {
    if (!supported) return {JudgedVariant{}};
    std::vector<JudgedVariant> out;
    for (const Region& rectangle : face.regions)
        for (const FaceSide& way : face.ways) {
            std::vector<SideBound> crossed;
            for (const Edge* e : touched_edges(face, way.region))
                if (borders(*e, rectangle, way.region))
                    crossed.push_back(SideBound{e->axis == 0 ? Axis::x : Axis::z, e->sign, e->coordinate});
            if (crossed.empty()) continue;
            out.push_back(JudgedVariant{{with_part(way_rows(way, 0, "walk_off:" + face.name), RowPart::variant),
                                         std::nullopt, 0, 0, way, rectangle},
                                        std::move(crossed), std::nullopt});
        }
    return distinct(out);
}

std::vector<JudgedVariant> off_and_entered(const std::vector<JudgedVariant>& ways, const std::vector<JudgedVariant>& entries) {
    const std::vector<HeldRegions> way_held = held_by(ways), entry_held = held_by(entries);
    std::vector<JudgedVariant> out;
    for (std::size_t e = 0; e < entries.size(); ++e)
        for (std::size_t w = 0; w < ways.size(); ++w) {
            if (!hold_together(entry_held[e], way_held[w])) continue;
            JudgedVariant both = entries[e];
            both.rows = joined(both.rows, ways[w].rows);
            out.push_back(std::move(both));
        }
    return distinct(out);
}

std::vector<JudgedVariant> over_notches(const Face& face) {
    std::vector<JudgedVariant> out;
    if (face.regions.size() < 2) return out;
    for (const FaceSide& way : face.ways) {
        const std::vector<const Edge*> touched = touched_edges(face, way.region);
        const Rows outside = with_part(way_rows(way, 0, "case:outside"), RowPart::variant);
        const auto between = [&](const Region& left, const Region& onto) {
            for (const Edge* a : touched)
                for (const Edge* b : touched)
                    if (a != b && borders(*a, left, way.region) && borders(*b, onto, way.region)) return true;
            return false;
        };
        for (const Region& left : face.regions)
            for (const Region& onto : face.regions) {
                if (left == onto || gap({left}, {onto}) > 2 * reach_radius(Takeoff::walk_off, 1) ||
                    !between(left, onto))
                    continue;
                const Rows after = with_part(rectangle_rows(onto, 1, region_rows(After::top)), RowPart::variant);
                out.push_back(JudgedVariant{{joined(outside, after), onto, 0, outside.size(), way, left}, {}, std::nullopt});
            }
    }
    return distinct(out);
}

std::vector<JudgedVariant> cornered_rows(const Face& face, double y, std::int64_t first) {
    std::vector<JudgedVariant> out;
    for (std::int64_t xdir : {-1, 1})
        for (std::int64_t zdir : {-1, 1})
            for (const Corner& corner : convex_corners(face, xdir, zdir, y)) {
                Rows rows = with_part(corner_rows(corner, first, first + 1, xdir), RowPart::variant);
                const std::size_t n = rows.size();
                out.push_back(JudgedVariant{{std::move(rows), std::nullopt, 0, n, std::nullopt, std::nullopt},
                                            {SideBound{Axis::x, xdir, corner.x.coordinate}}, std::nullopt});
            }
    return distinct(out);
}

std::vector<JudgedVariant> blip_landings(const Face& lower, std::int64_t landing, const Reach& reach) {
    std::vector<JudgedVariant> out;
    for (const Region& a : lower.regions)
        if (reach.from_launch({{landing, a}}))
            out.push_back(JudgedVariant{{with_part(rectangle_rows(a, landing, kLandingRows), RowPart::variant), std::nullopt, 0, 0,
                                         std::nullopt, std::nullopt},
                                        {}, a});
    return out;
}

std::vector<JudgedVariant> off_landings(const std::vector<JudgedVariant>& landings, const std::vector<JudgedVariant>& onto, const Reach& reach) {
    const std::vector<HeldRegions> landing_held = held_by(landings), onto_held = held_by(onto);
    std::vector<JudgedVariant> out;
    for (std::size_t k = 0; k < landings.size(); ++k)
        for (std::size_t j = 0; j < onto.size(); ++j) {
            if (!hold_together(landing_held[k], onto_held[j]) || !reach.all_along(landing_held[k], onto_held[j])) continue;
            const JudgedVariant &lower = landings[k], &v = onto[j];
            const std::size_t n = lower.rows.size();
            out.push_back(JudgedVariant{{joined(lower.rows, v.rows), v.judged, n + v.crossing_begin, n + v.crossing_end,
                                         std::nullopt, std::nullopt},
                                        {}, lower.first});
        }
    return out;
}

}  // namespace pkc
