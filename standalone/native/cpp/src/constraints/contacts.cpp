// Run-off faces and floor requirements.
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
#include "pkc/vertical.hpp"

namespace pkc {
namespace {

// Whether the envelopes rule out every cover rectangle of a top face (its contact region) at `tick` in `phases`.
bool ruled_out(const Value& envelopes, const Face& face, std::int64_t tick, const std::vector<const char*>& phases) {
    for (std::size_t k = 0; k < face.cover.size(); ++k) {
        Array bounds;
        for (const Num& n : contact_region(face, k)) bounds.push_back(value(n));
        Array alternatives;
        for (const char* phase : phases)
            alternatives.push_back(object({{"regions", array({object({{"tick", integer_value(tick)},
                                                                        {"phase", text(phase)},
                                                                        {"bounds", array(bounds)},
                                                                        {"interior", boolean(false)}})})}}));
        if (!is_truthy(at(fields(interaction_reachability(envelopes, object({{"alternatives", array(alternatives)}}))),
                          "ruledOut")))
            return false;
    }
    return true;
}

double n(const Value& v) { return num(v).value; }

Array bounding(const Array& rs) {
    const Array& first = items(rs.at(0));
    Num x0 = num(first[0]), z0 = num(first[1]), x1 = num(first[2]), z1 = num(first[3]);
    for (const auto& rv : rs) {  // min()/max() keep the first of equal values
        const Array& r = items(rv);
        if (n(r[0]) < x0.value) x0 = num(r[0]);
        if (n(r[1]) < z0.value) z0 = num(r[1]);
        if (n(r[2]) > x1.value) x1 = num(r[2]);
        if (n(r[3]) > z1.value) z1 = num(r[3]);
    }
    return {value(x0), value(z0), value(x1), value(z1)};
}

// The parts of an edge not walled off at feet height `y`.
std::vector<std::array<double, 2>> open_parts(const SceneGeometry& geometry, const Edge& edge, double y) {
    std::vector<std::array<double, 2>> out;
    double from = edge.lo.value;
    for (const auto& [lo, hi] : geometry.blocked(edge, y)) {
        if (lo - from > kEdgeTolerance) out.push_back({from, lo});
        from = std::max(from, hi);
    }
    if (edge.hi.value - from > kEdgeTolerance) out.push_back({from, edge.hi.value});
    return out;
}

}  // namespace

Array avoid_contact_rows(std::int64_t tick, const std::string& reason, const std::string& face, const Array& region,
                         double x, double z) {
    const double clearance = kSolverMargin;
    std::vector<std::pair<double, Value>> rows;
    const std::tuple<const char*, double, double, double> axes[] = {{"X", x, n(region[0]), n(region[2])},
                                                                    {"Z", z, n(region[1]), n(region[3])}};
    for (const auto& [axis, coordinate, lo, hi] : axes)
        for (const auto& [cmp, edge] : {std::pair<const char*, double>{"LE", lo - clearance}, {"GE", hi + clearance}})
            rows.emplace_back(std::fabs(coordinate - edge),
                              object({{"mode", text(axis)}, {"t1", integer_value(tick)}, {"cmp", text(cmp)},
                                      {"rhs", real(edge)},
                                      {"name", text(reason + ":" + face)}}));
    std::stable_sort(rows.begin(), rows.end(), [](const auto& a, const auto& b) { return a.first < b.first; });
    Array out;
    for (auto& [_, row] : rows) out.push_back(std::move(row));
    return out;
}

Array floor_checks(const Value& scene_value, const Object& profile, const Value* envelopes) {
    const SceneGeometry geometry = scene_geometry(scene_value);
    // The program lands on the scene's goal face (a frame's goalFace).
    const Face& goal = geometry.goal_face(scene_value);
    const double target_top = n(goal.plane);
    // block_interaction is pure, so the cheap height and step tests run before it; the checks are the same.
    Array checks;
    const std::int64_t duration = as_int(at(profile, "duration"));
    auto listed_or = [&](const char* key, std::size_t size, bool first) {
        if (const Value* list = get(profile, key)) return items(*list);
        Array out(size, boolean(false));
        if (first && size) out[0] = boolean(true);
        return out;
    };
    const Array jump = listed_or("jump", duration, true);
    const Array sneak = listed_or("sneak", duration, false);
    const Array ladder = listed_or("ladderTicks", duration + 1, false);
    const Value* threshold_value = get(profile, "threshold");
    const Value threshold = threshold_value ? *threshold_value : real(.005);
    Array jump_velocity;
    std::vector<std::optional<Num>> jumps;
    std::vector<bool> sneaking;
    for (const auto& j : jump) {
        jump_velocity.push_back(is_truthy(j) ? real(kJumpVelocity) : kNull);
        jumps.push_back(is_truthy(j) ? std::optional<Num>(flt(kJumpVelocity)) : std::nullopt);
    }
    for (const auto& s : sneak) sneaking.push_back(is_truthy(s));
    const Object config{{"threshold", threshold}, {"jumpVelocity", array(jump_velocity)}, {"sneak", array(sneak)}};
    const Array& position = items(at(profile, "position"));
    const Array& velocity = items(at(profile, "velocity"));
    const Value* contact_events = get(profile, "contactEvents");
    const Value* case_events = get(profile, "caseEvents");
    auto emit = [&](std::int64_t offset, const Face& face, const char* reason) {
        for (const auto& region : face.cover)
            checks.push_back(object({{"offset", integer_value(offset)}, {"face", text(face.name)}, {"region", region},
                                     {"reason", text(reason)}}));
    };
    const std::vector<Face>& tops = geometry.faces(1, 1);
    for (std::int64_t offset = 0; offset < duration; ++offset) {
        const double y = n(position.at(offset)), next_y = n(position.at(offset + 1));
        if (n(vertical_move(config, offset, velocity.at(offset), is_truthy(ladder.at(offset)))) >= 0) continue;
        for (const Face& top : tops) {
            const double plane = n(top.plane);
            if (!(next_y <= plane && plane <= y) || (offset + 1 == duration && plane == target_top)) continue;
            bool planned_floor = false;
            if (contact_events)
                for (const auto& e : items(*contact_events)) {
                    const Object& event = fields(e);
                    const Value& role = get_or_null(event, "role");
                    planned_floor |= as_int(at(event, "offset")) == offset &&
                                     (json_equal(role, text("landing")) || json_equal(role, text("step"))) &&
                                     json_equal(get_or_null(event, "face"), text(top.name));
                }
            if (planned_floor || (envelopes && ruled_out(*envelopes, top, offset, {"Y"}))) continue;
            emit(offset, top, "earlier_floor");
        }
    }
    const Value& kind = get_or_null(profile, "profileKind");
    for (const Face& top : tops) {
        bool selected_step = (json_equal(kind, text("stair")) || json_equal(kind, text("step"))) && top.name == goal.name;
        if (case_events)
            for (const auto& e : items(*case_events)) {
                const Object& event = fields(e);
                const Value& movement_case = at(event, "case");
                selected_step |= json_equal(at(event, "input"), integer_value(0)) &&
                                 (json_equal(movement_case, text("normal_step")) ||
                                  json_equal(movement_case, text("slab_boost"))) &&
                                 json_equal(get_or_null(event, "face"), text(top.name));
            }
        if (selected_step) continue;
        VerticalContactRow row{1, -1, num(top.plane)};
        row.step = true;
        Array failures;
        vertical_step({row}, jumps, sneaking, num(threshold), 0, num(position.at(0)), num(velocity.at(0)), false,
                      true, 0, &failures);
        if (!failures.empty() || (envelopes && ruled_out(*envelopes, top, 0, {"Y", "X", "Z"}))) continue;
        emit(1, top, "unplanned_stair");
    }
    return checks;
}

std::optional<Value> walk_off_faces(const Value& scene_value, const SceneGeometry& geometry, const Program& program,
                                    std::int64_t cut, const Value& envelopes, const Value& landing_regions) {
    const Profile& profile = program.profile;
    if (!profile.grounded.at(cut) || profile.ladder_ticks.at(cut)) return std::nullopt;
    const double y0 = profile.position.at(cut).value;
    // The launch face: the feet's top face the envelopes do not rule out at `cut`.
    auto underfoot = [&](const Face& f) {
        return std::fabs(n(f.plane) - y0) < 1e-7 && !ruled_out(envelopes, f, cut, {"Y"});
    };
    const Face* launch = nullptr;
    if (cut) {
        // The landing or step that brought the player onto it.
        for (const auto& e : profile.contact_events)
            if (e.offset == cut - 1 && (e.role == "landing" || e.role == "step") && e.face)
                if (const Face* f = geometry.find_face(*e.face); f && underfoot(*f)) launch = f;
    } else if (const Face& start = geometry.start_face(scene_value); underfoot(start)) {
        // The start position cannot leave its face on the first tick.
        return object({{"face", text(start.name)}, {"region", array(bounding(start.cover))},
                       {"diagonal", boolean(false)}, {"options", array({})}});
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
    const Array region = bounding(launch->cover);
    const double r0 = n(region[0]), r1 = n(region[1]), r2 = n(region[2]), r3 = n(region[3]);
    // Whether an edge of the cover lies on the region's boundary on its own side.
    auto on_boundary = [&](const Edge& e) {
        const double line = e.axis == 0 ? (e.sign > 0 ? r2 : r0) : (e.sign > 0 ? r3 : r1);
        return std::fabs(e.coordinate.value - line) <= kEdgeTolerance;
    };
    // A launch face that does not fill its bounding box leaves no single rectangle to step off; unless every edge of
    // the cover inside the box is walled off at the feet (a taller face cut the cover there), there is no walk-off.
    const std::vector<Edge> launch_edges = edges(*launch);
    for (const Edge& e : launch_edges)
        if (!on_boundary(e) && !open_parts(geometry, e, y0).empty()) return std::nullopt;
    const Array& states = items(at(fields(envelopes), "states"));
    const Object& state = fields(states.at(cut));
    const Array &sx = items(at(state, "X")), &sz = items(at(state, "Z"));
    const Array rows = avoid_contact_rows(cut, "walk_off", launch->name, region, (0. + n(sx[0]) + n(sx[1])) / 2,
                                          (0. + n(sz[0]) + n(sz[1])) / 2);
    std::map<LeaveFace, Value> face;
    for (const auto& row : rows) {
        const Object& r = fields(row);
        face[{as_text(at(r, "mode")), as_text(at(r, "cmp")) == "GE" ? 1 : -1}] = row;
    }
    const std::array<double, 4> footprint{r0, r1, r2, r3};
    std::optional<std::array<double, 4>> landing;
    if (!is_null(landing_regions) && !items(landing_regions).empty()) {
        landing = std::array<double, 4>{INFINITY, INFINITY, -INFINITY, -INFINITY};
        for (const auto& r : items(landing_regions))
            for (std::size_t k = 0; k < 2; ++k) {
                (*landing)[k] = std::min((*landing)[k], n(items(r)[k]));
                (*landing)[k + 2] = std::max((*landing)[k + 2], n(items(r)[k + 2]));
            }
    }
    std::vector<LeaveFace> all;
    for (const auto& row : rows) {  // in the face's row order
        const Object& r = fields(row);
        LeaveFace f{as_text(at(r, "mode")), as_text(at(r, "cmp")) == "GE" ? 1 : -1};
        if (std::find(all.begin(), all.end(), f) == all.end()) all.push_back(f);
    }
    const LeaveSets leave = leave_sets(footprint, landing, all);
    // A side of the region is open where an edge of the cover on it is not walled off at the feet.
    std::set<LeaveFace> open_faces;
    for (const Edge& e : launch_edges)
        if (on_boundary(e) && !open_parts(geometry, e, y0).empty())
            open_faces.insert({e.axis == 0 ? "X" : "Z", static_cast<int>(e.sign)});
    std::vector<LeaveFace> chosen;
    for (const auto& faces : leave.sets) {
        std::vector<LeaveFace> open;
        for (const auto& f : faces)
            if (open_faces.count(f)) open.push_back(f);
        if (!open.empty()) {
            chosen = std::move(open);
            break;
        }
    }
    Array options;
    for (const auto& f : chosen)
        if (!is_truthy(at(fields(interaction_reachability(envelopes, array({face.at(f)}))), "ruledOut")))
            options.push_back(face.at(f));
    return object({{"face", text(launch->name)}, {"region", array(region)},
                   {"diagonal", boolean(leave.diagonal)}, {"options", array(options)}});
}

LeaveSets leave_sets(const std::array<double, 4>& footprint, const std::optional<std::array<double, 4>>& landing,
                     const std::vector<LeaveFace>& overlap) {
    int beyond[2] = {0, 0};
    double displacement[2] = {0., 0.};
    if (landing)
        for (int k = 0; k < 2; ++k) {
            const double lo = (*landing)[k], hi = (*landing)[k + 2], low = footprint[k], high = footprint[k + 2];
            beyond[k] = lo >= high ? 1 : hi <= low ? -1 : 0;
            displacement[k] = (lo + hi) / 2 - (low + high) / 2;
        }
    const char* xz[2] = {"X", "Z"};
    LeaveSets out;
    out.diagonal = beyond[0] != 0 && beyond[1] != 0;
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

}  // namespace pkc
