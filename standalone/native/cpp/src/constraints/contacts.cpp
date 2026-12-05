// Run-off faces and floor requirements.
#include "pkc/constraints/contacts.hpp"

#include <algorithm>
#include <cmath>
#include <map>
#include <set>
#include <string>
#include <utility>
#include <vector>

#include "../codec.hpp"
#include "../schema.hpp"
#include "pkc/envelopes.hpp"
#include "pkc/vertical.hpp"
#include "pkc/scene/geometry.hpp"
#include "pkc/scene/route.hpp"

namespace pkc {
namespace {

// Whether the envelopes rule out the collision box at `tick` in `phases`.
bool ruled_out(const Envelopes& envelopes, const Box& solid, std::int64_t tick,
               const std::vector<MovementPhase>& phases) {
    const Interaction interaction = phase_alternatives(tick, expanded_box(solid), phases, false);
    return interaction_reachability(envelopes, interaction).ruled_out;
}

Region bounding(const std::vector<Region>& rs) {
    Region out = rs[0];
    for (const Region& r : rs) {  // keep the first of equal values
        if (r[0].value < out[0].value) out[0] = r[0];
        if (r[1].value < out[1].value) out[1] = r[1];
        if (r[2].value > out[2].value) out[2] = r[2];
        if (r[3].value > out[3].value) out[3] = r[3];
    }
    return out;
}

}  // namespace

std::vector<Region> exposed_tops(const SceneGeometry& geometry, const Support& block) {
    std::vector<Region> out;
    for (const ContactOption& option : geometry.contact_options(1, 1, flt(0.), {block.solid_index.value()}))
        for (const Rect& r : option.regions) out.push_back({r[0], r[1], r[2], r[3]});
    return out;
}

std::vector<ConstraintRow> avoid_contact_rows(std::int64_t leg, std::int64_t offset, const std::string& reason,
                                              const std::string& block_id, const Region& region, double x, double z) {
    const double clearance = kSolverMargin;
    std::vector<std::pair<double, ConstraintRow>> rows;
    const std::tuple<ConstraintMode, double, double, double> axes[] = {{ConstraintMode::x, x, region[0].value, region[2].value},
                                                                    {ConstraintMode::z, z, region[1].value, region[3].value}};
    for (const auto& [axis, coordinate, lo, hi] : axes)
        for (const auto& [cmp, edge] : {std::pair{Comparison::less_equal, lo - clearance},
                                       {Comparison::greater_equal, hi + clearance}}) {
            ConstraintRow row{cmp, axis, reason + ":" + block_id, flt(edge)};
            row.leg = leg;
            row.offset = offset;
            rows.emplace_back(std::fabs(coordinate - edge), std::move(row));
        }
    std::stable_sort(rows.begin(), rows.end(), [](const auto& a, const auto& b) { return a.first < b.first; });
    std::vector<ConstraintRow> out;
    for (auto& [_, row] : rows) out.push_back(std::move(row));
    return out;
}

std::vector<ContactCheck> floor_checks(const Scene& scene, const std::vector<std::string>& block_ids,
                                       const std::vector<LegProfile>& profiles, const Envelopes* envelopes) {
    const std::optional<CollisionScene>& collision = scene.collision_scene;
    std::optional<SceneGeometry> geometry;
    auto tops = [&](const Support& block) -> std::vector<Region> {
        if (!collision) {
            const Region b = center_bounds(block);
            return {{flt(b[0].value), flt(b[2].value), flt(b[1].value), flt(b[3].value)}};
        }
        if (!geometry) geometry.emplace(collision->solids);
        return exposed_tops(*geometry, block);
    };
    // Looked up only where used: only collision scenes have solids.
    auto solid_of = [&](const Support& block) -> const Box& {
        return collision->solids.at(block.solid_index.value());
    };
    auto has_solid = [](const std::vector<Box>& boxes, const Box& solid) {
        return std::any_of(boxes.begin(), boxes.end(), [&](const Box& b) { return same_box(b, solid); });
    };
    // block_interaction is pure, so the cheap height and step tests run before it; the checks are the same.
    std::vector<ContactCheck> checks;
    for (std::size_t leg = 0; leg < profiles.size(); ++leg) {
        const LegProfile& leg_profile = profiles[leg];
        const Profile& profile = leg_profile.profile;
        const std::string& target_id = block_ids.at(leg + 1);
        const double target_top = support_named(scene, target_id).top.value;
        const std::int64_t duration = profile.duration;
        const Num threshold = profile.threshold.value_or(Num{.005});
        std::vector<std::optional<Num>> jumps;
        for (bool j : profile.jump) jumps.push_back(j ? std::optional<Num>(flt(kJumpVelocity)) : std::nullopt);
        auto emit = [&](std::int64_t offset, const Support& block, ContactCheckReason reason) {
            for (const Region& region : tops(block))
                checks.push_back({static_cast<std::int64_t>(leg), offset, block, region, reason});
        };
        for (std::int64_t offset = 0; offset < duration; ++offset) {
            const auto t = static_cast<std::size_t>(offset);
            const double y = profile.position.at(t).value, next_y = profile.position.at(t + 1).value;
            const std::optional<Num> jump = jumps.at(t) ? std::optional<Num>{*jumps[t]} : std::optional<Num>{};
            if (vertical_move(threshold, jump, profile.sneak.at(t), profile.velocity.at(t), profile.ladder_ticks.at(t))
                    .value >= 0)
                continue;
            for (const Support& block : scene.blocks) {
                const double top = block.top.value;
                if (!(next_y <= top && top <= y) || (offset + 1 == duration && top == target_top)) continue;
                bool planned_floor = false;
                for (const ContactEvent& event : profile.contact_events)
                    planned_floor |=
                        event.offset == offset &&
                        (event.role == ContactRole::landing || event.role == ContactRole::step) &&
                        event.plane.value().value == top && has_solid(event.boxes.value(), solid_of(block));
                if (planned_floor || (envelopes && ruled_out(*envelopes, solid_of(block), offset, {MovementPhase::y}))) continue;
                emit(offset, block, ContactCheckReason::earlier_floor);
            }
        }
        const std::optional<ProfileKind> kind = leg_profile.profile_kind;
        for (const Support& block : scene.blocks) {
            bool selected_step =
                (kind == ProfileKind::stair || kind == ProfileKind::step) && block.id == target_id;
            for (const CaseEvent& event : profile.case_events)
                selected_step |= event.input == 0 &&
                                 (event.movement_case == MovementCase::normal_step ||
                                  event.movement_case == MovementCase::slab_boost) &&
                                 has_solid(event.boxes, solid_of(block));
            if (selected_step) continue;
            VerticalContactRow row{1, -1, block.top, true, {}, {}, {}, {}};
            const bool stair_fails = vertical_step({row}, jumps, profile.sneak, threshold, 0, profile.position.at(0),
                                                   profile.velocity.at(0), false, true, 0)
                                         .failed;
            if (stair_fails || (envelopes && ruled_out(*envelopes, solid_of(block), 0,
                                                     {MovementPhase::y, MovementPhase::x, MovementPhase::z}))) continue;
            emit(1, block, ContactCheckReason::unplanned_stair);
        }
    }
    return checks;
}

std::optional<WalkOffFaces> walk_off_faces(const Scene& scene, const SceneGeometry& geometry, const Program& program,
                                           std::int64_t cut, const Envelopes& envelopes,
                                           const std::vector<Box>& landing_boxes) {
    const Profile& profile = program.profile;
    if (!profile.grounded.at(cut) || profile.ladder_ticks.at(cut)) return std::nullopt;
    const double y0 = profile.position.at(cut).value;
    const std::vector<Box>& solids = scene.collision_scene.value().solids;
    std::vector<const Support*> feet;
    for (const Support& block : scene.blocks)
        if (std::fabs(block.top.value - y0) < 1e-7 &&
            !ruled_out(envelopes, solids.at(block.solid_index.value()), cut, {MovementPhase::y}))
            feet.push_back(&block);
    std::vector<std::pair<const Support*, Region>> regions;
    for (const Support* b : feet)
        for (const Region& r : exposed_tops(geometry, *b)) regions.emplace_back(b, r);
    std::vector<std::size_t> parent(regions.size());
    for (std::size_t i = 0; i < parent.size(); ++i) parent[i] = i;
    auto root = [&](std::size_t i) {
        while (parent[i] != i) i = parent[i];
        return i;
    };
    for (std::size_t i = 0; i < regions.size(); ++i)
        for (std::size_t j = 0; j < i; ++j) {
            const Region &a = regions[i].second, &b = regions[j].second;
            const double dx = std::min(a[2].value, b[2].value) - std::max(a[0].value, b[0].value);
            const double dz = std::min(a[3].value, b[3].value) - std::max(a[1].value, b[1].value);
            if (dx >= -1e-9 && dz >= -1e-9 && std::max(dx, dz) > 1e-9) parent[root(i)] = root(j);
        }
    std::vector<std::pair<std::size_t, std::vector<std::size_t>>> groups;  // in first-seen order
    for (std::size_t i = 0; i < regions.size(); ++i) {
        const std::size_t r = root(i);
        auto found = std::find_if(groups.begin(), groups.end(), [&](const auto& g) { return g.first == r; });
        if (found == groups.end()) {
            groups.push_back({r, {i}});
        } else {
            found->second.push_back(i);
        }
    }
    std::set<std::int64_t> launch;
    if (cut) {
        for (const auto& e : profile.contact_events)
            if (e.offset == cut - 1 && (e.role == ContactRole::landing || e.role == ContactRole::step) && e.boxes)
                for (std::size_t i = 0; i < solids.size(); ++i) {
                    const Box& solid = solids[i];
                    for (const auto& box : *e.boxes) {
                        bool equal = true;
                        for (std::size_t k = 0; k < 6; ++k) equal = equal && solid[k].value == box[k].value;
                        if (equal) launch.insert(static_cast<std::int64_t>(i));
                    }
                }
    } else {
        const std::array<Num, 3>& position = scene.initial.position;
        for (const Support* b : feet)
            if (supports(*b, position[0].value, position[2].value)) launch.insert(*b->solid_index);
        std::vector<Region> start;
        for (const auto& [b, r] : regions)
            if (launch.count(*b->solid_index)) start.push_back(r);
        if (!start.empty()) return WalkOffFaces{{launch.begin(), launch.end()}, bounding(start), false, {}};
    }
    std::vector<const std::vector<std::size_t>*> held;
    for (const auto& [_, g] : groups) {
        bool holds = launch.empty();
        for (auto i : g) holds = holds || launch.count(*regions[i].first->solid_index);
        if (holds) held.push_back(&g);
    }
    if (held.size() != 1) return std::nullopt;
    std::vector<Region> pieces;
    std::map<std::string, const Support*> blocks;  // sorted ids, as the '+'-joined name lists them
    for (auto i : *held[0]) {
        pieces.push_back(regions[i].second);
        blocks.emplace(regions[i].first->id, regions[i].first);
    }
    const Region region = bounding(pieces);
    const double r0 = region[0].value, r1 = region[1].value, r2 = region[2].value, r3 = region[3].value;
    std::vector<NumBox> free_input;
    for (const Region& p : pieces) free_input.push_back({p[0], flt(0.), p[1], p[2], flt(1.), p[3]});
    for (auto i : geometry.near(r0, r1, r2, r3)) {
        const NumBox& b = geometry.boxes()[i];
        if (b[1].value < y0 && y0 < b[4].value + 1e-6) free_input.push_back(b);
    }
    for (const Rect& f : free_rectangles(free_input))
        if (std::min(f[2].value, r2) - std::max(f[0].value, r0) > 1e-9 &&
            std::min(f[3].value, r3) - std::max(f[1].value, r1) > 1e-9)
            return std::nullopt;
    std::set<std::int64_t> members;
    for (const auto& [_, b] : blocks) members.insert(*b->solid_index);
    const SpaceBox& state = envelopes.states.at(cut);
    std::string id;
    for (const auto& [name, _] : blocks) id += (id.empty() ? "" : "+") + name;
    const std::vector<ConstraintRow> rows =
        avoid_contact_rows(0, cut, "walk_off", id, region, (0. + state.x[0].value + state.x[1].value) / 2,
                           (0. + state.z[0].value + state.z[1].value) / 2);
    std::map<std::pair<Axis, int>, ConstraintRow> face;
    for (const auto& row : rows)
        face[{row.mode == ConstraintMode::x ? Axis::x : Axis::z, row.cmp == Comparison::greater_equal ? 1 : -1}] = row;
    double low[2] = {INFINITY, INFINITY}, high[2] = {-INFINITY, -INFINITY};
    for (auto i : members) {
        const Box& box = solids.at(i);
        low[0] = std::min(low[0], box[0].value);
        low[1] = std::min(low[1], box[2].value);
        high[0] = std::max(high[0], box[3].value);
        high[1] = std::max(high[1], box[5].value);
    }
    int beyond[2] = {0, 0};
    double displacement[2] = {0., 0.};
    if (!landing_boxes.empty())
        for (int k = 0; k < 2; ++k) {
            double lo = INFINITY, hi = -INFINITY;
            for (const Box& b : landing_boxes) {
                lo = std::min(lo, b[2 * k].value);
                hi = std::max(hi, b[2 * k + 3].value);
            }
            beyond[k] = lo >= high[k] ? 1 : hi <= low[k] ? -1 : 0;
            displacement[k] = (lo + hi) / 2 - (low[k] + high[k]) / 2;
        }
    using Face = std::pair<Axis, int>;
    const Axis xz[2] = {Axis::x, Axis::z};
    std::vector<std::vector<Face>> sets;
    if (beyond[0] == 0 && beyond[1] == 0) {
        std::vector<Face> all;
        for (const auto& row : rows) {  // in the face's row order
            Face f{row.mode == ConstraintMode::x ? Axis::x : Axis::z, row.cmp == Comparison::greater_equal ? 1 : -1};
            if (std::find(all.begin(), all.end(), f) == all.end()) all.push_back(f);
        }
        sets = {all};
    } else if (beyond[0] == 0 || beyond[1] == 0) {
        const int k = beyond[0] ? 0 : 1;
        const int toward = displacement[1 - k] > 0 ? 1 : -1;
        sets = {{{xz[k], beyond[k]}, {xz[1 - k], toward}, {xz[1 - k], -toward}}, {{xz[k], -beyond[k]}}};
    } else {
        const int order[2] = {std::fabs(displacement[0]) >= std::fabs(displacement[1]) ? 0 : 1,
                              std::fabs(displacement[0]) >= std::fabs(displacement[1]) ? 1 : 0};
        sets = {{{xz[order[0]], beyond[order[0]]}, {xz[order[1]], beyond[order[1]]}},
                {{xz[order[0]], -beyond[order[0]]}, {xz[order[1]], -beyond[order[1]]}}};
    }
    std::vector<std::int64_t> all_solids(solids.size());
    for (std::size_t i = 0; i < solids.size(); ++i) all_solids[i] = static_cast<std::int64_t>(i);
    std::vector<std::int64_t> cluster;
    for (auto& group : geometry.cluster_groups(all_solids))
        if (std::any_of(group.begin(), group.end(), [&](std::int64_t m) { return members.count(m); })) {
            cluster = std::move(group);
            break;
        }
    std::vector<std::int64_t> active;  // the cluster's members active in [y0 - 1e-6, y0]
    for (std::size_t k = 0; k < cluster.size(); ++k) {
        const NumBox& b = geometry.boxes()[cluster[k]];
        if (b[1].value < y0 && y0 - 1e-6 < b[4].value) active.push_back(static_cast<std::int64_t>(k));
    }
    std::map<Face, double> edge{{{Axis::x, -1}, r0}, {{Axis::x, 1}, r2}, {{Axis::z, -1}, r1}, {{Axis::z, 1}, r3}};
    std::set<Face> open_faces;
    for (const ClusterSide& side : geometry.sides(cluster, active))
        for (const SideBound& bound : side.bounds) {
            Face f{bound.axis, static_cast<int>(bound.direction)};
            auto e = edge.find(f);
            if (e == edge.end() || std::fabs(bound.plane.value - e->second) >= 1e-9) continue;
            if (std::any_of(bound.owners.begin(), bound.owners.end(), [&](std::int64_t o) { return members.count(o); }))
                open_faces.insert(f);
        }
    std::vector<Face> chosen;
    for (const auto& faces : sets) {
        std::vector<Face> open;
        for (const auto& f : faces)
            if (open_faces.count(f)) open.push_back(f);
        if (!open.empty()) {
            chosen = std::move(open);
            break;
        }
    }
    std::vector<ConstraintRow> options;
    for (const auto& f : chosen)
        if (!interaction_reachability(envelopes, Interaction{{face.at(f)}, {}, {}}).ruled_out)
            options.push_back(face.at(f));
    return WalkOffFaces{{members.begin(), members.end()}, region, beyond[0] != 0 && beyond[1] != 0, options};
}

}  // namespace pkc
