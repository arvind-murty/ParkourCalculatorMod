// Run-off faces.
#include "pkc/constraints/contacts.hpp"

#include <algorithm>
#include <cmath>
#include <map>
#include <set>
#include <string>
#include <utility>
#include <vector>

#include "../schema.hpp"
#include "pkc/envelopes.hpp"

namespace pkc {
namespace {

// Whether the envelopes rule out every cover rectangle of a top face (its contact region) at `tick` in `phases`.
bool ruled_out(const Envelopes& envelopes, const Face& face, std::int64_t tick,
               const std::vector<MovementPhase>& phases) {
    for (std::size_t k = 0; k < face.cover.size(); ++k)
        if (!interaction_reachability(envelopes, phase_alternatives(tick, contact_region(face, k), phases, false))
                 .ruled_out)
            return false;
    return true;
}

Region bounding(const std::vector<Region>& rs) {
    Region out = rs[0];
    for (const Region& r : rs) {  // keep the first of equal values
        if (r[0] < out[0]) out[0] = r[0];
        if (r[1] < out[1]) out[1] = r[1];
        if (r[2] > out[2]) out[2] = r[2];
        if (r[3] > out[3]) out[3] = r[3];
    }
    return out;
}

LeaveFace leave_face(const ConstraintRow& row) {
    return {row.mode == ConstraintMode::x ? Axis::x : Axis::z, row.cmp == Comparison::greater_equal ? 1 : -1};
}

}  // namespace

std::vector<ConstraintRow> avoid_contact_rows(std::int64_t tick, const std::string& reason, const std::string& face,
                                              const Region& region, double x, double z) {
    const double clearance = kSolverMargin;
    std::vector<std::pair<double, ConstraintRow>> rows;
    const std::tuple<ConstraintMode, double, double, double> axes[] = {{ConstraintMode::x, x, region[0], region[2]},
                                                                    {ConstraintMode::z, z, region[1], region[3]}};
    for (const auto& [axis, coordinate, lo, hi] : axes)
        for (const auto& [cmp, edge] : {std::pair{Comparison::less_equal, lo - clearance},
                                       {Comparison::greater_equal, hi + clearance}})
            rows.emplace_back(std::fabs(coordinate - edge), ConstraintRow{cmp, axis, reason + ":" + face, edge, tick});
    std::stable_sort(rows.begin(), rows.end(), [](const auto& a, const auto& b) { return a.first < b.first; });
    std::vector<ConstraintRow> out;
    for (auto& [_, row] : rows) out.push_back(std::move(row));
    return out;
}

std::optional<WalkOffFaces> walk_off_faces(const Scene& scene, const SceneGeometry& geometry, const Program& program,
                                           std::int64_t cut, const Envelopes& envelopes, const Region& landing) {
    const Profile& profile = program.profile;
    if (!profile.grounded.at(cut) || profile.ladder_ticks.at(cut)) return std::nullopt;
    // A pretend face (a retained-height case's grounded state) has no support to leave.
    for (const CaseEvent& e : profile.case_events)
        if (e.input + 1 == cut && retained_launch(e.movement_case, e.face, e.lower_face, e.plane)) return std::nullopt;
    const double y0 = profile.position.at(cut);
    // The launch face: the feet's top face the envelopes do not rule out at `cut`.
    auto underfoot = [&](const Face& f) {
        return std::fabs(f.plane - y0) < 1e-7 && !ruled_out(envelopes, f, cut, {MovementPhase::y});
    };
    const Face* launch = nullptr;
    if (cut) {
        // The landing or step that brought the player onto it.
        for (const auto& e : profile.contact_events)
            if (e.offset == cut - 1 && (e.role == ContactRole::landing || e.role == ContactRole::step) && e.face)
                if (const Face* f = geometry.find_face(*e.face); f && underfoot(*f)) launch = f;
    } else if (const Face& start = geometry.start_face(scene); underfoot(start)) {
        // The start position cannot leave its face on the first tick.
        return WalkOffFaces{start.name, bounding(start.cover), {}};
    }
    if (!launch) {
        // Landed earlier and walked: the one top face underfoot.
        for (const Face& f : geometry.faces(1, 1))
            if (underfoot(f)) {
                if (launch) return std::nullopt;
                launch = &f;
            }
        if (!launch) return std::nullopt;
    }
    const Region region = bounding(launch->cover);
    const double r0 = region[0], r1 = region[1], r2 = region[2], r3 = region[3];
    // Whether an edge of the cover lies on the region's boundary on its own side.
    auto on_boundary = [&](const Edge& e) {
        const double line = e.axis == 0 ? (e.sign > 0 ? r2 : r0) : (e.sign > 0 ? r3 : r1);
        return std::fabs(e.coordinate - line) <= kEdgeTolerance;
    };
    // A launch face that does not fill its bounding box leaves no single rectangle to step off; unless every edge of
    // the cover inside the box is walled off at the feet (a taller face cut the cover there), there is no walk-off.
    const std::vector<Edge>& launch_edges = launch->edges;
    for (const Edge& e : launch_edges)
        if (!on_boundary(e) && !open_parts(e, y0).empty()) return std::nullopt;
    const SpaceBox& state = envelopes.states.at(cut);
    const std::vector<ConstraintRow> rows = avoid_contact_rows(cut, "walk_off", launch->name, region,
                                                               (0. + state.x[0] + state.x[1]) / 2,
                                                               (0. + state.z[0] + state.z[1]) / 2);
    std::map<LeaveFace, ConstraintRow> face;
    for (const auto& row : rows) face[leave_face(row)] = row;
    std::vector<LeaveFace> all;
    for (const auto& row : rows) {  // in the face's row order
        const LeaveFace f = leave_face(row);
        if (std::find(all.begin(), all.end(), f) == all.end()) all.push_back(f);
    }
    const LeaveSets leave = leave_sets(region, landing, all);
    // A side of the region is open where an edge of the cover on it is not walled off at the feet.
    std::set<LeaveFace> open_faces;
    for (const Edge& e : launch_edges)
        if (on_boundary(e) && !open_parts(e, y0).empty())
            open_faces.insert({e.axis == 0 ? Axis::x : Axis::z, static_cast<int>(e.sign)});
    // The first leave set with an open side the envelope reaches at `cut`: the order is a preference, so a set whose open
    // sides are all out of reach gives way to the next.
    std::vector<ConstraintRow> options;
    for (const auto& faces : leave.sets) {
        for (const auto& f : faces)
            if (open_faces.count(f) && !interaction_reachability(envelopes, Interaction{{face.at(f)}, {}, {}}).ruled_out)
                options.push_back(face.at(f));
        if (!options.empty()) break;
    }
    return WalkOffFaces{launch->name, region, options};
}

LeaveSets leave_sets(const Region& footprint, const std::optional<Region>& landing,
                     const std::vector<LeaveFace>& overlap) {
    int beyond[2] = {0, 0};
    double displacement[2] = {0., 0.};
    if (landing)
        for (int k = 0; k < 2; ++k) {
            const double lo = (*landing)[k], hi = (*landing)[k + 2], low = footprint[k], high = footprint[k + 2];
            beyond[k] = lo >= high ? 1 : hi <= low ? -1 : 0;
            displacement[k] = (lo + hi) / 2 - (low + high) / 2;
        }
    const Axis xz[2] = {Axis::x, Axis::z};
    LeaveSets out;
    if (beyond[0] == 0 && beyond[1] == 0) {
        out.sets = {overlap};
    } else if (beyond[0] == 0 || beyond[1] == 0) {
        const int k = beyond[0] ? 0 : 1;
        const int toward = displacement[1 - k] > 0 ? 1 : -1;
        out.sets = {{{xz[k], beyond[k]}, {xz[1 - k], toward}, {xz[1 - k], -toward}}, {{xz[k], -beyond[k]}}};
    } else {
        const int order[2] = {std::fabs(displacement[0]) >= std::fabs(displacement[1]) ? 0 : 1,
                              std::fabs(displacement[0]) >= std::fabs(displacement[1]) ? 1 : 0};
        out.sets = {{{xz[order[0]], beyond[order[0]]}, {xz[order[1]], beyond[order[1]]}},
                    {{xz[order[0]], -beyond[order[0]]}, {xz[order[1]], -beyond[order[1]]}}};
    }
    return out;
}

std::vector<std::vector<std::size_t>> leave_sets(const Face& face, const std::vector<FaceSide>& ways,
                                                 const std::optional<Region>& next,
                                                 const std::array<double, 2>& midpoint) {
    // The face's extent on X and Z: its least edge facing - and its greatest facing +.
    double least[2] = {INFINITY, INFINITY}, greatest[2] = {-INFINITY, -INFINITY};
    for (const Edge& e : face.edges) {
        const int k = e.axis == 0 ? 0 : 1;
        if (e.sign < 0)
            least[k] = std::min(least[k], e.coordinate);
        else
            greatest[k] = std::max(greatest[k], e.coordinate);
    }
    std::vector<std::size_t> forward, side, backward;
    for (std::size_t i = 0; i < ways.size(); ++i) {
        bool behind = false, ahead = false;
        if (next) {
            const Region& n = *next;  // [x0, z0, x1, z1]
            for (const SideBound& b : ways[i].bounds) {
                const int k = b.axis == Axis::x ? 0 : 1;
                behind = behind || (b.direction > 0 ? n[k + 2] <= least[k] : n[k] >= greatest[k]);
            }
            for (const Edge* e : touched_edges(face, ways[i].region)) {
                const int k = e->axis == 0 ? 0 : 1;
                ahead = ahead || (e->sign > 0 ? n[k] >= e->coordinate : n[k + 2] <= e->coordinate);
            }
        }
        (behind ? backward : ahead ? forward : side).push_back(i);
    }
    // Nearest the midpoint first: its distance to the way's rectangle (the repair's order).
    auto ordered = [&](std::vector<std::size_t> set) {
        auto distance = [&](std::size_t i) {
            const Rect& r = ways[i].region;
            return std::hypot(std::max({0., r[0] - midpoint[0], midpoint[0] - r[2]}),
                              std::max({0., r[1] - midpoint[1], midpoint[1] - r[3]}));
        };
        std::stable_sort(set.begin(), set.end(), [&](std::size_t a, std::size_t b) { return distance(a) < distance(b); });
        return set;
    };
    if (forward.empty()) {
        std::vector<std::size_t> all(ways.size());
        for (std::size_t i = 0; i < all.size(); ++i) all[i] = i;
        return {ordered(all)};
    }
    std::vector<std::size_t> first = ordered(forward);
    for (std::size_t i : ordered(side)) first.push_back(i);
    std::vector<std::vector<std::size_t>> out{first};
    if (!backward.empty()) out.push_back(ordered(backward));
    return out;
}

}  // namespace pkc
