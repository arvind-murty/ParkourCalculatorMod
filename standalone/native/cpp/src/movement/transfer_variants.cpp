#include "transfer_variants.hpp"

#include <set>
#include <tuple>
#include <utility>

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

std::vector<Variant> distinct(const std::vector<Variant>& all) {
    const auto before = [](const Variant* a, const Variant* b) {
        return std::tie(a->rows, a->launch) < std::tie(b->rows, b->launch);
    };
    std::set<const Variant*, decltype(before)> seen(before);
    std::vector<Variant> out;
    for (const Variant& v : all)
        if (seen.insert(&v).second) out.push_back(v);
    return out;
}

std::vector<HeldRegions> held_by(const std::vector<Variant>& variants) {
    std::vector<HeldRegions> out;
    for (const Variant& v : variants) {
        out.push_back(held_regions(v.rows));
        if (v.launch) out.back().push_back({kBeforeStart, *v.launch});
    }
    return out;
}

void keep_in_reach(std::vector<Variant>& variants, const Reach& reach) {
    if (!reach.limits) return;
    const std::vector<HeldRegions> held = held_by(variants);
    std::vector<Variant> out;
    for (std::size_t i = 0; i < variants.size(); ++i)
        if (reach.from_launch(held[i]) && reach.all_along(held[i], {})) out.push_back(std::move(variants[i]));
    variants = std::move(out);
}

std::vector<Variant> contact_rectangles(const Face& face, std::int64_t state, const Reach& reach) {
    std::vector<Variant> out;
    for (const Region& r : face.regions)
        if (reach.from_launch({{state, r}}))
            out.push_back(Variant{{with_part(finite_rows(1, r, state), RowPart::variant), r, 0, 0, std::nullopt,
                                   std::nullopt},
                                  {}, r});
    return distinct(out);
}

std::vector<Variant> entered(const Face& face, double y, std::int64_t state, const std::string& name, After after,
                             const Reach& reach) {
    std::vector<Variant> out;
    for (const Region& r : face.regions) {
        if (!reach.from_launch({{state + 1, r}})) continue;
        const Rows rectangle = with_part(rectangle_rows(r, state + 1, region_rows(after)), RowPart::variant);
        for (const EdgeEntry& entry : entries(face, r, y, state, name))
            out.push_back(Variant{{joined(entry.rows, rectangle), r, 0, entry.rows.size(), std::nullopt, std::nullopt},
                                  {SideBound{entry.edge.axis == 0 ? Axis::x : Axis::z, -entry.edge.sign,
                                             entry.edge.coordinate}},
                                  std::nullopt});
    }
    return distinct(out);
}

std::vector<Variant> ways_off_launch(const Face& face, bool supported) {
    if (!supported) return {Variant{}};
    std::vector<Variant> out;
    for (const Region& rectangle : face.regions)
        for (const FaceSide& way : face.ways) {
            std::vector<SideBound> crossed;
            for (const Edge* e : touched_edges(face, way.region))
                if (borders(*e, rectangle, way.region))
                    crossed.push_back(SideBound{e->axis == 0 ? Axis::x : Axis::z, e->sign, e->coordinate});
            if (crossed.empty()) continue;
            out.push_back(Variant{{with_part(way_rows(way, 0, "walk_off:" + face.name), RowPart::variant),
                                   std::nullopt, 0, 0, way, rectangle},
                                  std::move(crossed), std::nullopt});
        }
    return distinct(out);
}

std::vector<Variant> off_and_entered(const std::vector<Variant>& ways, const std::vector<Variant>& entries) {
    const std::vector<HeldRegions> way_held = held_by(ways), entry_held = held_by(entries);
    std::vector<Variant> out;
    for (std::size_t e = 0; e < entries.size(); ++e)
        for (std::size_t w = 0; w < ways.size(); ++w) {
            if (!hold_together(entry_held[e], way_held[w])) continue;
            Variant both = entries[e];
            both.rows = joined(both.rows, ways[w].rows);
            out.push_back(std::move(both));
        }
    return distinct(out);
}

std::vector<Variant> over_notches(const Face& face) {
    std::vector<Variant> out;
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
                out.push_back(Variant{{joined(outside, after), onto, 0, outside.size(), way, left}, {}, std::nullopt});
            }
    }
    return distinct(out);
}

std::vector<Variant> cornered_rows(const Face& face, double y, std::int64_t first) {
    std::vector<Variant> out;
    for (std::int64_t xdir : {-1, 1})
        for (std::int64_t zdir : {-1, 1})
            for (const Corner& corner : convex_corners(face, xdir, zdir, y)) {
                Rows rows = with_part(corner_rows(corner, first, first + 1, xdir), RowPart::variant);
                const std::size_t n = rows.size();
                out.push_back(Variant{{std::move(rows), std::nullopt, 0, n, std::nullopt, std::nullopt},
                                      {SideBound{Axis::x, xdir, corner.x.coordinate}}, std::nullopt});
            }
    return distinct(out);
}

std::vector<Variant> blip_landings(const Face& lower, std::int64_t landing, const Reach& reach) {
    std::vector<Variant> out;
    for (const Region& a : lower.regions)
        if (reach.from_launch({{landing, a}}))
            out.push_back(Variant{{with_part(rectangle_rows(a, landing, kLandingRows), RowPart::variant), std::nullopt, 0, 0,
                                   std::nullopt, std::nullopt},
                                  {}, a});
    return out;
}

std::vector<Variant> off_landings(const std::vector<Variant>& landings, const std::vector<Variant>& onto, const Reach& reach) {
    const std::vector<HeldRegions> landing_held = held_by(landings), onto_held = held_by(onto);
    std::vector<Variant> out;
    for (std::size_t k = 0; k < landings.size(); ++k)
        for (std::size_t j = 0; j < onto.size(); ++j) {
            if (!hold_together(landing_held[k], onto_held[j]) || !reach.all_along(landing_held[k], onto_held[j])) continue;
            const Variant &lower = landings[k], &v = onto[j];
            const std::size_t n = lower.rows.size();
            out.push_back(Variant{{joined(lower.rows, v.rows), v.judged, n + v.crossing_begin, n + v.crossing_end,
                                   std::nullopt, std::nullopt},
                                  {}, lower.first});
        }
    return out;
}

}  // namespace pkc
