#include "transfer_variants.hpp"

#include <algorithm>
#include <cmath>
#include <functional>
#include <set>
#include <string>
#include <tuple>
#include <utility>

#include "../schema.hpp"
#include "pkc/heuristics/stepping.hpp"
#include "pkc/movement/cases.hpp"

namespace pkc {
namespace {

using Rows = std::vector<ConstraintRow>;

Rows joined(Rows a, const Rows& b) {
    a.insert(a.end(), b.begin(), b.end());
    return a;
}

// A part of a face's edges on one line with no wall and no gap in it.
struct Stretch {
    const Edge* edge;  // one of them: its line and the way it faces
    double lo, hi;
    bool wall_at_lo, wall_at_hi;  // whether it ends at a wall, not where the edge does
};

// Those of the face's edges that `counts` takes: edges that touch are one, a wall at the face's plane parts one in two.
std::vector<Stretch> open_stretches(const Face& face, const std::function<bool(const Edge&)>& counts) {
    std::vector<Stretch> open;
    for (const Edge& e : face.edges)
        if (e.axis != 1 && counts(e))
            for (const auto& [lo, hi] : open_parts(e, face.plane)) open.push_back({&e, lo, hi, lo > e.lo, hi < e.hi});
    std::sort(open.begin(), open.end(), [](const Stretch& a, const Stretch& b) {
        return std::tie(a.edge->axis, a.edge->sign, a.edge->coordinate, a.lo) < std::tie(b.edge->axis, b.edge->sign, b.edge->coordinate, b.lo);
    });
    std::vector<Stretch> out;
    for (const Stretch& s : open) {
        const bool goes_on = !out.empty() && out.back().edge->axis == s.edge->axis && out.back().edge->sign == s.edge->sign &&
                             std::fabs(out.back().edge->coordinate - s.edge->coordinate) <= kEdgeTolerance && s.lo <= out.back().hi + kEdgeTolerance;
        if (!goes_on) out.push_back(s);
        else if (s.hi > out.back().hi) out.back().hi = s.hi, out.back().wall_at_hi = s.wall_at_hi;
    }
    return out;
}

// The box past the edge's line, on its outside or over the face, as far as a tick moves (kJumpTick), from `lo` to `hi` along it.
Region beside(const Edge& edge, bool outside, double lo, double hi) {
    const std::size_t across = edge.axis == 0 ? 0 : 1, along = 1 - across;
    const double far = edge.coordinate + static_cast<double>(outside ? edge.sign : -edge.sign) * kJumpTick;
    Region out;
    out[across] = std::min(edge.coordinate, far), out[across + 2] = std::max(edge.coordinate, far);
    out[along] = lo, out[along + 2] = hi;
    return out;
}

// Outside the edge (outside_row, first), and in `box` on its other sides.
Rows outside_in(const Edge& edge, const Region& box, std::int64_t state, const std::string& name) {
    Rows out{outside_row(edge, state, name)};
    for (ConstraintRow& r : rectangle_rows(box, state, name))
        if (r.mode != out.front().mode || r.cmp != out.front().cmp) out.push_back(std::move(r));
    return out;
}

}  // namespace

bool Reach::from_launch(const HeldRegions& held) const {
    if (!limits) return true;
    const auto gets_there = [&](const HeldRegions& start) { return hold_together(start, held) && all_along(start, held); };
    return limits->from_launch(jumping, held) && (!starts || std::any_of(starts->begin(), starts->end(), gets_there));
}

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

// The pieces the four below choose from.
namespace {

// Each way into each rectangle of `face` in reach (entries at feet height `y` on `state`, named `name`), then the
// rectangle's rows at the next state under `after`'s name (a case's position after), as the stepping and grind cases
// write them. Its crossing: the entry's edge, moving into the face; the rectangle is the one judged, the entry's rows its
// span.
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

// The ways onto a top from beside it with one variant per edge, asked from anywhere: outside the edge at `state`, then in the
// box around the parts of the top's rectangles in reach that lie within a tick's move of it (kJumpTick). Edges that touch on one
// line are one, a gap or a wall parts them. The player meets the edge's side between its two ends, or would without a lower block
// in front, whose side makes Minecraft step as well: X moves before Z, so one facing x at the z of `state`, one facing z at the x
// of the next. `own_side_at`: the feet height at which the edge's own side has to be open, for a move the replay wants to meet it;
// none when any block's side will do, so a lower block that covers the edge's side closes nothing. What stands beside the edge and
// where the top has no floor is left to the repair.
std::vector<JudgedVariant> entered_by_edge(const Face& face, std::optional<double> own_side_at, std::int64_t state, const std::string& name,
                                           const Reach& reach) {
    std::vector<Region> rectangles;
    for (const Region& r : face.regions)
        if (reach.from_launch({{state + 1, r}})) rectangles.push_back(r);
    std::vector<JudgedVariant> out;
    for (const Stretch& s : open_stretches(face, [&](const Edge& e) { return !own_side_at || exposed(face, e, *own_side_at); })) {
        const Edge* edge = s.edge;
        const bool faces_x = edge->axis == 0;
        // Along the edge, the box the player meets its side from ends where the edge does, the other a tick's move further.
        const auto box = [&](bool outside) {
            return outside == faces_x ? beside(*edge, outside, s.lo + kSolverMargin, s.hi - kSolverMargin)
                                      : beside(*edge, outside, s.lo - kJumpTick, s.hi + kJumpTick);
        };
        const Region after = box(false);
        std::vector<Region> parts;  // of the top
        for (const Region& r : rectangles)
            if (const std::optional<Region> part = within(r, after)) parts.push_back(*part);
        if (parts.empty()) continue;
        const Region onto = bounding_region(parts);
        Rows rows = outside_in(*edge, box(true), state, name);
        const std::size_t span = rows.size();
        rows = with_part(joined(std::move(rows), rectangle_rows(onto, state + 1, region_rows(After::top))), RowPart::variant);
        out.push_back(JudgedVariant{{std::move(rows), onto, 0, span, std::nullopt, std::nullopt},
                                    {SideBound{faces_x ? Axis::x : Axis::z, -edge->sign, edge->coordinate}},
                                    std::nullopt});
    }
    return out;
}

// Each way a walk-off leaves `face` at the walk-off input's state: from a rectangle of it by a way off the face that
// rectangle borders, at any landing height, crossing only the edges between them: the face edges the way touches
// (way_class's, never a bound cut back at a wall) on the rectangle's side, so on a concave face one way is forward from
// one arm and backward from the other.
std::vector<JudgedVariant> ways_off_launch(const Face& face) {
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

// The same asked from anywhere, by edge as in entered_by_edge: past the edge's line at the walk-off input's state, in a free
// area along the edge (Face::ways) as far as a tick moves from it. The areas differ mostly farther off, so that is one for most
// edges; where another part of the face is that near, there may be more, and none holds any of its floor. A walk-off meets no
// side, so wherever the player ends off the face they walked off it, also around the edge's end, but not past a wall that ends
// it. Each rectangle the edge borders has its own variant with the same rows: which landings lie behind the player is judged by
// the rectangle they leave.
std::vector<JudgedVariant> ways_off_by_edge(const Face& face) {
    std::vector<JudgedVariant> out;
    for (const Stretch& s : open_stretches(face, [](const Edge&) { return true; })) {
        const Edge* edge = s.edge;
        const std::size_t across = edge->axis == 0 ? 0 : 1, along = 1 - across;
        // No run tick gets past a wall it starts beside: a wall is at least the player's width deep.
        const Region past = beside(*edge, true, s.wall_at_lo ? s.lo + kSolverMargin : s.lo - kJumpTick,
                                   s.wall_at_hi ? s.hi - kSolverMargin : s.hi + kJumpTick);
        // Whether a region with its side `side` on the edge's line lies along it.
        const auto on_edge = [&](const Region& r, std::size_t side) {
            return std::fabs(r[side] - edge->coordinate) <= kEdgeTolerance &&
                   std::min(r[along + 2], s.hi) - std::max(r[along], s.lo) > kEdgeTolerance;
        };
        const std::size_t outer = edge->sign > 0 ? across : across + 2, inner = edge->sign > 0 ? across + 2 : across;
        // The free areas along the edge, that near to it: mostly one, as they differ farther off. The face has no floor in one.
        std::vector<Region> parts;
        for (const FaceSide& way : face.ways) {
            if (!on_edge(way.region, outer)) continue;
            Region free = way.region;
            for (const std::size_t k : {0, 1}) free[k] += kSolverMargin, free[k + 2] -= kSolverMargin;
            if (const std::optional<Region> part = within(free, past)) parts.push_back(*part);
        }
        const SideBound crossed{edge->axis == 0 ? Axis::x : Axis::z, edge->sign, edge->coordinate};
        for (std::size_t i = 0; i < parts.size(); ++i) {
            bool in_another = false;
            for (std::size_t j = 0; j < parts.size() && !in_another; ++j)
                in_another = j != i && within(parts[i], parts[j]) == parts[i] && (parts[i] != parts[j] || j < i);
            if (in_another) continue;
            const Rows rows = with_part(outside_in(*edge, parts[i], 0, "walk_off:" + face.name), RowPart::variant);
            for (const Region& r : face.regions)
                if (on_edge(r, inner)) out.push_back(JudgedVariant{{rows, std::nullopt, 0, 0, std::nullopt, r}, {crossed}, std::nullopt});
        }
    }
    return out;
}

// Each convex corner of `face` at feet height `y`, over the four direction pairs, as corner_rows over `first` and the
// next state. Its crossing: the corner's X edge, moving in the corner's x direction (the Z edge is only passed); every
// row is its span.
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

// Onto a top from beside it. `own_side`: whether the move has to meet the side of the edge it crosses.
std::vector<JudgedVariant> onto_top(const Face& top, double y, std::int64_t state, const std::string& name, bool own_side, const Reach& reach) {
    if (!reach.anywhere) return entered(top, y, state, name, After::top, reach);
    return entered_by_edge(top, own_side ? std::optional<double>(y) : std::nullopt, state, name, reach);
}

}  // namespace

std::vector<JudgedVariant> ways_off(const Face& face, bool supported, const Reach& reach) {
    if (!supported) return {JudgedVariant{}};
    return reach.anywhere ? ways_off_by_edge(face) : ways_off_launch(face);
}

std::vector<JudgedVariant> ways_onto(GroundKind kind, const Face& onto, double y, const Reach& reach) {
    switch (kind) {
        // Any block's side starts these.
        case GroundKind::slab_boost:
        case GroundKind::step:
        case GroundKind::level_step: return onto_top(onto, y, 0, "case:outside", false, reach);
        // The replay knows this one by the side it meets (contact_mismatch).
        case GroundKind::step_over: return onto_top(onto, y, 0, "case:outside", true, reach);
    }
    fail("Unknown ground move");
}

bool leaves_the_launch(GroundKind kind) {
    switch (kind) {
        case GroundKind::slab_boost:
        case GroundKind::step: return false;
        case GroundKind::level_step:
        case GroundKind::step_over: return true;
    }
    fail("Unknown ground move");
}

std::vector<JudgedVariant> start_ways(StartKind kind, const Face& face, double y, std::int64_t state, bool supported, const Reach& reach) {
    switch (kind) {
        case StartKind::jump: return {JudgedVariant{}};
        case StartKind::walk_off: return ways_off(face, supported, reach);
        // Each rectangle of the underside, held on the hit's tick (no crossing).
        case StartKind::ceiling: return contact_rectangles(face, state, reach);
        // Each way into each underside rectangle on the jump input, then that rectangle on the next state.
        case StartKind::grind: return entered(face, face.plane, 0, "grind:outside", After::underside, reach);
        case StartKind::slab_boost: return ways_onto(GroundKind::slab_boost, face, y, reach);
        // Each corner, crossed over the jump input and the next state.
        case StartKind::corner_jump_cancel: return cornered_rows(face, y, 0);
    }
    fail("Unknown start of a transfer");
}

std::vector<JudgedVariant> blip_ways(EndingKind kind, const Face& higher, double y, std::int64_t landing, const Reach& reach) {
    switch (kind) {
        case EndingKind::land: return {};
        case EndingKind::blip: return onto_top(higher, y, landing, "blip:wall_avoid", true, reach);
        case EndingKind::blip_up: return onto_top(higher, y, landing, "blip_up:outside", true, reach);
        case EndingKind::corner_blip:
        case EndingKind::corner_blip_up: return cornered_rows(higher, y, landing);
    }
    fail("Unknown ending of a transfer");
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
