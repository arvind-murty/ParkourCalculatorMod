// Geometry keys, canonical covers, support components and the geometry graph.
#include "pkc/spatial/regions.hpp"

#include <stdexcept>
#include <tuple>

#include "../value_ops.hpp"
#include "pkc/canonical.hpp"
#include "sorted_set.hpp"

namespace pkc {
namespace {

const double kMinFreeWidth = .012;  // the narrowest free gap kept
bool thin(double width) { return width < kMinFreeWidth / 2; }

}  // namespace

std::string geometry_key(const Value& value) { return sha256_hex(dumps(value, true, true)); }

std::vector<NumBox> canonical_cover(const std::vector<NumBox>& input) {
    const std::vector<NumBox> boxes = sorted_set(input);
    if (boxes.empty()) return {};
    const Num height = boxes[0][1];
    for (const auto& b : boxes)
        if (b[1].value != height.value || b[4].value != height.value)
            fail("A support cover must lie on one horizontal plane");
    std::vector<NumBox> areas;
    for (const auto& b : boxes)
        if (b[0].value < b[3].value && b[2].value < b[5].value) areas.push_back(b);
    std::vector<Num> edge_values;
    for (const auto& b : areas) {
        edge_values.push_back(b[0]);
        edge_values.push_back(b[3]);
    }
    const std::vector<Num> edges = sorted_set(edge_values);
    using Interval = std::array<Num, 2>;
    struct Strip {
        Num x, xx;
        std::vector<Interval> coverage;
    };
    auto same = [](const std::vector<Interval>& a, const std::vector<Interval>& b) {
        if (a.size() != b.size()) return false;
        for (std::size_t i = 0; i < a.size(); ++i)
            if (a[i][0].value != b[i][0].value || a[i][1].value != b[i][1].value) return false;
        return true;
    };
    std::vector<Strip> strips;
    for (std::size_t k = 0; k + 1 < edges.size(); ++k) {
        const Num x = edges[k], xx = edges[k + 1];
        std::vector<Interval> intervals;
        for (const auto& b : areas)
            if (b[0].value <= x.value && xx.value <= b[3].value) intervals.push_back({b[2], b[5]});
        std::stable_sort(intervals.begin(), intervals.end(), value_less<2>);
        std::vector<Interval> merged;
        for (const auto& [lo, hi] : intervals) {
            if (!merged.empty() && lo.value <= merged.back()[1].value) {
                const Num prior = merged.back()[1];
                merged.back()[1] = prior.value > hi.value ? prior : hi;  // max(hi, prior)
            } else {
                merged.push_back({lo, hi});
            }
        }
        if (!strips.empty() && strips.back().xx.value == x.value && same(strips.back().coverage, merged)) {
            strips.back().xx = xx;
        } else if (!merged.empty()) {
            strips.push_back({x, xx, merged});
        }
    }
    std::vector<NumBox> result;
    for (const auto& strip : strips)
        for (const auto& [z, zz] : strip.coverage)
            if (!thin(strip.xx.value - strip.x.value) && !thin(zz.value - z.value))
                result.push_back({strip.x, height, z, strip.xx, height, zz});
    return sorted_set(result);
}

}  // namespace pkc

// ---- support_components and build_geometry_graph

#include <map>
#include <set>

#include "../codec.hpp"
#include "../schema.hpp"
#include "pkc/vertical.hpp"

namespace pkc::codec {

PKC_RECORD(SupportComponent);
PKC_RECORD(GeometryRegion);
PKC_RECORD(GeometryTransition);

template <class R, class V>
void describe(R& s, V& v, SupportComponent*) {
    v.req("key", s.key);
    v.req("owner", s.owner);
    v.req("height", s.height);
    v.req("cover", s.cover);
    v.req("cells", s.cells);
    v.req("solids", s.solids);
    v.req("patches", s.patches);
}

template <class R, class V>
void describe(R& r, V& v, GeometryRegion*) {
    v.req("key", r.key);
    v.req("kind", r.kind);
    v.req("cover", r.cover);
    v.req("cells", r.cells);
    v.req("owners", r.owners);
    v.req("solids", r.solids);
    v.req("predicate", r.predicate);
    v.req("transit_key", r.transit_key);
}

template <class R, class V>
void describe(R& t, V& v, GeometryTransition*) {
    v.req("key", t.key);
    v.req("source", t.source);
    v.req("target", t.target);
    v.req("kind", t.kind);
    v.req("cover", t.cover);
    v.req("portals", t.portals);
    v.req("patches", t.patches);
    v.req("movement_families", t.movement_families);
    v.req("capability", t.capability);
    v.req("evidence", t.evidence);
}

}  // namespace pkc::codec

namespace pkc {
namespace {

Value box_value(const NumBox& b) {
    Array out;
    for (const auto& n : b) out.push_back(value(n));
    return array(std::move(out));
}

Value boxes_value(const std::vector<NumBox>& boxes) {
    Array out;
    for (const auto& b : boxes) out.push_back(box_value(b));
    return array(std::move(out));
}

bool contains(const NumBox& box, const std::array<Num, 3>& point) {  // tolerance 0
    for (int a = 0; a < 3; ++a)
        if (!(box[a].value <= point[a].value && point[a].value <= box[a + 3].value)) return false;
    return true;
}

}  // namespace

Value to_value(const SupportComponent& component) { return codec::encode(component); }
Value to_value(const GeometryRegion& region) { return codec::encode(region); }
Value to_value(const GeometryTransition& transition) { return codec::encode(transition); }

std::vector<SupportComponent> support_components(const Decomposition& decomposition) {
    const std::vector<ContactPatch>& patches = decomposition.contacts;
    // grouped by (owner, height) in first-seen order, then sorted by key
    struct Group {
        std::string owner;
        Num height;
        std::vector<std::pair<std::int64_t, const ContactPatch*>> patches;
    };
    std::vector<Group> groups;
    for (std::size_t index = 0; index < patches.size(); ++index) {
        const ContactPatch& p = patches[index];
        if (p.kind != "support") continue;
        auto found = std::find_if(groups.begin(), groups.end(), [&](const Group& g) {
            return g.owner == p.owner && g.height.value == p.bounds[1].value;
        });
        if (found == groups.end()) {
            groups.push_back({p.owner, p.bounds[1], {}});
            found = groups.end() - 1;
        }
        found->patches.emplace_back(static_cast<std::int64_t>(index), &p);
    }
    std::stable_sort(groups.begin(), groups.end(), [](const Group& a, const Group& b) {
        if (a.owner != b.owner) return a.owner < b.owner;
        return a.height.value < b.height.value;
    });
    std::vector<SupportComponent> components;
    for (const auto& group : groups) {
        std::vector<NumBox> bounds;
        for (const auto& [i, p] : group.patches) bounds.push_back(p->bounds);
        const std::vector<NumBox> cover = canonical_cover(bounds);
        std::set<std::size_t> pending;
        for (std::size_t i = 0; i < cover.size(); ++i) pending.insert(i);
        while (!pending.empty()) {
            std::set<std::size_t> connected{*pending.begin()};
            std::vector<std::size_t> queue(connected.begin(), connected.end());
            pending.erase(pending.begin());
            while (!queue.empty()) {
                const std::size_t current = queue.back();
                queue.pop_back();
                std::vector<std::size_t> adjacent;
                for (std::size_t i : pending)
                    if (intersection(cover[current], cover[i])) adjacent.push_back(i);
                for (std::size_t i : adjacent) {
                    connected.insert(i);
                    pending.erase(i);
                }
                queue.insert(queue.end(), adjacent.begin(), adjacent.end());  // already sorted
            }
            SupportComponent component{"", group.owner, group.height, {}, {}, {}, {}};
            for (std::size_t i : connected) component.cover.push_back(cover[i]);
            for (const auto& entry : group.patches) {
                const ContactPatch* p = entry.second;
                if (std::any_of(component.cover.begin(), component.cover.end(),
                                [&](const NumBox& b) { return intersection(p->bounds, b).has_value(); })) {
                    component.patches.push_back(entry.first);
                    component.cells.push_back(p->cell);
                    component.solids.push_back(p->solid);
                }
            }
            for (auto* ids : {&component.cells, &component.solids}) {
                std::sort(ids->begin(), ids->end());
                ids->erase(std::unique(ids->begin(), ids->end()), ids->end());
            }
            component.key = "support:" + geometry_key(array({text(group.owner), value(group.height),
                                                             boxes_value(component.cover)}));
            components.push_back(std::move(component));
        }
    }
    std::stable_sort(components.begin(), components.end(),
                     [](const SupportComponent& a, const SupportComponent& b) { return a.key < b.key; });
    return components;
}

GeometryGraph build_geometry_graph(const Scene& scene, const Decomposition& decomposition,
                                   const std::vector<SupportComponent>& supports, const Value& task_goal) {
    const std::vector<NumBox>& cells = decomposition.cells;
    const std::vector<Portal>& portals = decomposition.portals;
    const std::vector<ContactPatch>& patches = decomposition.contacts;
    GeometryGraph graph;
    std::vector<std::string> air_keys;
    for (const auto& box : cells) {  // transit = every raw cell's bounds
        const std::string key = "air:" + geometry_key(box_value(box));
        std::vector<std::int64_t> incident;
        for (std::size_t c = 0; c < cells.size(); ++c)
            if (intersection(cells[c], box)) incident.push_back(static_cast<std::int64_t>(c));
        air_keys.push_back(key);
        graph.regions.push_back(
            {key, "air_volume", {box}, incident, {}, {}, Value{nullptr}, "transit:" + geometry_key(box_value(box))});
    }
    for (const SupportComponent& s : supports)
        graph.regions.push_back({s.key, "support_surface", s.cover, s.cells, {s.owner}, s.solids, Value{nullptr}, ""});
    auto link = [&](const std::string& source, const std::string& target, const std::string& kind,
                    std::vector<NumBox> cover, std::vector<std::int64_t> portal_ids,
                    std::vector<std::int64_t> patch_ids) {
        const std::string key =
            "transition:" + geometry_key(array({text(source), text(target), text(kind), boxes_value(cover)}));
        std::vector<std::string> families;
        if (kind != "open_portal") families = {"normal", "stepping", "ceiling"};
        graph.transitions.push_back({key, source, target, kind, std::move(cover), std::move(portal_ids),
                                     std::move(patch_ids), std::move(families)});
    };
    for (const Portal& p : portals) {
        const std::string& a = air_keys.at(p.cells[0]);
        const std::string& b = air_keys.at(p.cells[1]);
        std::vector<std::int64_t> touching;
        for (std::size_t r = 0; r < portals.size(); ++r)
            if (intersection(portals[r].bounds, p.bounds)) touching.push_back(static_cast<std::int64_t>(r));
        link(a, b, "open_portal", {p.bounds}, touching, {});
        link(b, a, "open_portal", {p.bounds}, touching, {});
    }
    const std::vector<Box>& solids = scene.collision_scene.value().solids;
    const double half = f32(0.6) / 2;
    std::vector<std::size_t> air_order(cells.size());
    for (std::size_t i = 0; i < air_order.size(); ++i) air_order[i] = i;
    std::stable_sort(air_order.begin(), air_order.end(), [&](std::size_t x, std::size_t y) { return air_keys[x] < air_keys[y]; });
    for (const SupportComponent& s : supports) {
        for (std::size_t r : air_order) {
            std::vector<std::int64_t> incident_ids;
            std::vector<NumBox> incident_boxes;
            for (std::int64_t id : s.patches) {
                const ContactPatch& patch = patches.at(id);
                const auto overlap = intersection(cells[r], patch.bounds);
                if (!overlap) continue;
                const Box& solid = solids.at(patch.solid);
                const double box[6] = {solid[0].value - half, 0, solid[2].value - half, solid[3].value + half, 0,
                                       solid[5].value + half};
                bool inside = true;
                for (int a : {0, 2}) inside = inside && (*overlap)[a + 3].value > box[a] && (*overlap)[a].value < box[a + 3];
                if (inside) {
                    incident_ids.push_back(id);
                    incident_boxes.push_back(*overlap);
                }
            }
            if (incident_ids.empty()) continue;
            const std::vector<NumBox> cover = canonical_cover(incident_boxes);
            link(air_keys[r], s.key, "support_arrival", cover, {}, incident_ids);
            link(s.key, air_keys[r], "support_departure", cover, {}, incident_ids);
        }
    }
    const std::array<Num, 3>& start = scene.initial.position;
    std::optional<std::string> start_owner;
    for (const Support& b : scene.blocks)
        if (b.id == scene.start_block) {
            start_owner = b.source_block.value_or(b.id);
            break;
        }
    const Value* on_ground = get(scene.initial.annotations, "onGround");
    const bool grounded = !on_ground || is_truthy(*on_ground);
    for (const SupportComponent& s : supports) {
        if (!grounded || s.owner != start_owner) continue;
        if (std::any_of(s.cover.begin(), s.cover.end(), [&](const NumBox& b) { return contains(b, start); }))
            graph.starts.push_back(s.key);
    }
    if (graph.starts.empty()) {
        for (std::size_t c = 0; c < cells.size(); ++c)
            if (contains(cells[c], start)) graph.starts.push_back(air_keys[c]);
        std::sort(graph.starts.begin(), graph.starts.end());
    }
    if (!is_null(task_goal) && !json_equal(get_or_null(fields(task_goal), "kind"), text("landing")))
        fail("Route graph requires a physical landing task goal");
    const Value goal_id = is_null(task_goal) || !get(fields(task_goal), "block") ? text(scene.goal_block)
                                                                                  : at(fields(task_goal), "block");
    const Support* goal_block = nullptr;
    for (const Support& b : scene.blocks)
        if (json_equal(text(b.id), goal_id)) {
            goal_block = &b;
            break;
        }
    if (!goal_block) fail("No goal block");
    const std::string goal_owner = goal_block->source_block.value_or(as_text(goal_id));
    for (const SupportComponent& s : supports)
        if (s.owner == goal_owner && s.height.value == goal_block->top.value &&
            std::count(s.solids.begin(), s.solids.end(), goal_block->solid_index.value()))
            graph.goals.push_back(s.key);
    // the geometry key over schema, bounds, regions, transitions, starts, goals and taskGoal
    Array region_values, transition_values, starts, goals;
    for (const auto& r : graph.regions) region_values.push_back(to_value(r));
    for (const auto& t : graph.transitions) transition_values.push_back(to_value(t));
    for (const auto& k : graph.starts) starts.push_back(text(k));
    for (const auto& k : graph.goals) goals.push_back(text(k));
    graph.context = geometry_key(object({{"schema", integer_value(1)}, {"bounds", box_value(decomposition.bounds)},
                                         {"regions", array(region_values)}, {"transitions", array(transition_values)},
                                         {"starts", array(starts)}, {"goals", array(goals)}, {"taskGoal", task_goal}}));
    return graph;
}

}  // namespace pkc
