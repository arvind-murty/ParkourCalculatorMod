// The event route domain's program readers and cursor.
#include "pkc/spatial/event_routes.hpp"

#include <algorithm>
#include <cmath>
#include <map>
#include <set>
#include <tuple>

#include "../schema.hpp"
#include "../value_ops.hpp"
#include "event_route_records.hpp"
#include "pkc/canonical.hpp"
#include "pkc/movement/settings.hpp"
#include "pkc/scene/geometry.hpp"
#include "pkc/spatial/cells.hpp"
#include "pkc/spatial/regions.hpp"

namespace pkc {
namespace {

std::vector<double> key_of(const Box& box) {
    std::vector<double> out;
    for (const Num& n : box) out.push_back(n.value);
    return out;
}

bool inside(const NumBox& box, const std::array<Num, 3>& point) {  // the box contains the point, tolerance 0
    for (std::size_t a = 0; a < 3; ++a)
        if (!(box[a].value <= point[a].value && point[a].value <= box[a + 3].value)) return false;
    return true;
}

bool flat(const NumBox& z) { return !(z[0].value < z[3].value && z[2].value < z[5].value); }

// surface_groups' connected(a, b): equal heights and a common positive-area body-overlap region.
bool connected(const SupportComponent& a, const SupportComponent& b) {
    if (a.height.value != b.height.value) return false;
    for (const NumBox& x : a.cover)
        for (const NumBox& y : b.cover) {
            if (flat(x) || flat(y)) continue;
            double lo[3], hi[3];
            bool overlap = true;
            for (int i = 0; i < 3; ++i) {
                lo[i] = std::max(x[i].value, y[i].value);
                hi[i] = std::min(x[i + 3].value, y[i + 3].value);
                overlap = overlap && lo[i] <= hi[i];
            }
            if (overlap && lo[0] < hi[0] && lo[2] < hi[2]) return true;
        }
    return false;
}

template <class T>
bool has(const std::vector<T>& values, const T& value) {
    return std::find(values.begin(), values.end(), value) != values.end();
}

const std::string& owner_of(const Support& block) { return block.source_block ? *block.source_block : block.id; }

}  // namespace

std::vector<SurfaceGroup> surface_groups(const std::vector<SupportComponent>& supports) {
    std::map<std::string, const SupportComponent*> pending;
    for (const SupportComponent& s : supports) pending[s.key] = &s;
    std::vector<SurfaceGroup> result;
    while (!pending.empty()) {
        const SupportComponent* first = pending.begin()->second;
        pending.erase(pending.begin());
        std::vector<const SupportComponent*> members{first}, queue{first};
        while (!queue.empty()) {
            const SupportComponent* current = queue.back();
            queue.pop_back();
            std::vector<std::string> adjacent;  // pending's keys, already sorted
            for (const auto& [k, s] : pending)
                if (connected(*current, *s)) adjacent.push_back(k);
            for (const auto& k : adjacent) {
                const SupportComponent* other = pending.at(k);
                pending.erase(k);
                members.push_back(other);
                queue.push_back(other);
            }
        }
        std::vector<NumBox> boxes;
        std::set<std::string> owners, keys;
        std::set<std::int64_t> solids;
        for (const SupportComponent* m : members) {
            boxes.insert(boxes.end(), m->cover.begin(), m->cover.end());
            owners.insert(m->owner);
            keys.insert(m->key);
            solids.insert(m->solids.begin(), m->solids.end());
        }
        SurfaceGroup group{{keys.begin(), keys.end()},       canonical_cover(boxes), first->height, "",
                           {owners.begin(), owners.end()}, {solids.begin(), solids.end()}};
        group.id = "surface:" + geometry_key(array({value(group.height), codec::encode(group.cover),
                                                    codec::encode(group.owners)}));
        result.push_back(std::move(group));
    }
    std::stable_sort(result.begin(), result.end(), [](const auto& a, const auto& b) { return a.id < b.id; });
    return result;
}

RouteDomain build_route_domain(const Scene& scene, const Value& task, std::optional<double> seconds,
                               std::int64_t max_cells, const std::vector<std::string>& registered) {
    const Decomposition d = decompose(scene, max_cells, seconds, true);
    const std::vector<SupportComponent> supports = support_components(d);
    const GeometryGraph graph = build_geometry_graph(scene, d, supports, task);
    RouteDomain domain;
    domain.geometry = {graph.context, object({}), graph.goals,       graph.regions,     1,
                       graph.starts,  supports,   object({}),        graph.transitions};
    // Each solid's six expanded faces, owned by the last block on the solid.
    std::map<std::int64_t, std::string> owners;
    for (const Support& b : scene.blocks) owners[b.solid_index.value()] = owner_of(b);
    const std::vector<Box>& solids = scene.collision_scene.value().solids;
    for (std::size_t i = 0; i < solids.size(); ++i) {
        const auto box = expanded_box(solids[i]);
        for (int axis = 0; axis < 3; ++axis)
            for (int side : {-1, 1}) {
                NumBox bounds = box;
                bounds[static_cast<std::size_t>(axis)] = bounds[static_cast<std::size_t>(axis + 3)] =
                    box[static_cast<std::size_t>(side < 0 ? axis : axis + 3)];
                const std::string& owner = owners.at(static_cast<std::int64_t>(i));
                const std::string id = "face:" + geometry_key(object({{"owner", text(owner)}, {"axis", integer_value(axis)},
                                                                      {"side", integer_value(side)},
                                                                      {"bounds", codec::encode(bounds)}}));
                domain.features.push_back({axis, bounds, id, owner, side, static_cast<std::int64_t>(i)});
            }
    }
    std::stable_sort(domain.features.begin(), domain.features.end(),
                     [](const auto& a, const auto& b) { return a.id < b.id; });
    const Object cfg = fields(movement_settings(scene, registered));
    Object input_domain;
    for (const auto& [k, v] : cfg)
        if (k != "maxPrefixes" && k != "maxQueuedPrefixes" && k != "maxChoicesPerType" && k != "expansionsPerProposal")
            input_domain.emplace_back(k, v);
    domain.scene = scene;
    domain.scene.movement_search.reset();
    domain.body = {flt(static_cast<double>(static_cast<float>(0.6)) / 2), flt(static_cast<double>(static_cast<float>(1.8)))};
    domain.task = task;
    domain.input_domain = object(std::move(input_domain));
    domain.mechanics = at(cfg, "types");
    domain.surfaces = surface_groups(supports);
    domain.coverage = {d.bounds, "unknown", "complete", "unresolved"};
    domain.domain_id = geometry_key(to_value(domain));
    return domain;
}

EventGraph build_event_graph(const RouteDomain& data) {
    const Scene& scene = data.scene;
    const Value task = is_truthy(data.task) ? data.task
                                            : object({{"kind", text("landing")}, {"block", text(scene.goal_block)}});
    const Object& t = fields(task);
    EventGraph graph;
    for (const SurfaceGroup& surface : data.surfaces) {
        std::vector<std::string> names;
        for (const Support& b : scene.blocks)
            if (b.solid_index && has(surface.solids, *b.solid_index)) names.push_back(b.id);
        std::sort(names.begin(), names.end());
        if (as_text(at(t, "kind")) == "landing" && names.size() == 1 && names[0] == as_text(at(t, "block")))
            // This exact contact already is the task; do not score it twice under a generic visit and an identical
            // terminal request.
            continue;
        if (names.empty()) throw std::out_of_range("A target with no blocks");
        const std::string id = "visit:" + surface.id;
        graph.events.push_back({id, "support_visit", surface.id, surface.components, surface.cover,
                                object({{"kind", text("landing")}, {"block", text(names[0])},
                                        {"blocks", codec::encode(names)}, {"surface", text(surface.id)}}),
                                false});
    }
    // Keep an explicit owner-specific task even on a shared coplanar surface.
    graph.events.push_back({"finish:" + geometry_key(task), "finish", std::nullopt, data.geometry.goals, {}, task, true});
    std::stable_sort(graph.events.begin(), graph.events.end(), [](const auto& a, const auto& b) { return a.id < b.id; });
    graph.domain_id = data.domain_id.value();
    graph.backing_context = data.geometry.context;
    graph.outside_attachment = data.coverage.outside_attachment;
    graph.id = geometry_key(to_value(graph));
    return graph;
}

std::vector<SupportEpisode> support_episodes(const RouteDomain& data, const Profile& profile,
                                             const std::vector<std::string>& required_owners) {
    const Scene& scene = data.scene;
    const std::vector<Box>& solids_of = scene.collision_scene.value().solids;
    std::map<std::vector<double>, std::vector<const Support*>> by_box;
    for (const Support& block : scene.blocks)
        by_box[key_of(solids_of.at(static_cast<std::size_t>(block.solid_index.value())))].push_back(&block);
    std::set<std::string> current;
    if (profile.grounded.at(0))
        for (const SurfaceGroup& s : data.surfaces)
            for (const NumBox& b : s.cover)
                if (inside(b, scene.initial.position)) {
                    current.insert(s.id);
                    break;
                }
    // A landing contact or a named case, with its boxes and its compact sorted-key JSON.
    struct Event {
        std::int64_t tick;
        int named;
        std::string json;
        Value value;
        const std::vector<Box>* boxes;
        const CaseEvent* named_case;
    };
    std::vector<Event> events;
    for (const ContactEvent& e : profile.contact_events)
        if (e.axis == "Y" && e.direction == -1) {
            Value v = codec::encode(e);
            std::string json = dumps(v, true, true);
            events.push_back({e.offset, 0, std::move(json), std::move(v), e.boxes ? &*e.boxes : nullptr, nullptr});
        }
    for (const CaseEvent& e : profile.case_events) {
        Value v = codec::encode(e);
        std::string json = dumps(v, true, true);
        events.push_back({e.input, 1, std::move(json), std::move(v), &e.boxes, &e});
    }
    std::stable_sort(events.begin(), events.end(), [](const Event& a, const Event& b) {
        return std::tie(a.tick, a.named, a.json) < std::tie(b.tick, b.named, b.json);
    });
    const std::set<std::string> required(required_owners.begin(), required_owners.end());
    const std::int64_t duration = profile.duration;
    std::vector<SupportEpisode> result;
    for (const Event& event : events) {
        const std::int64_t tick = event.tick;
        std::vector<const Support*> blocks;
        if (event.boxes)
            for (const Box& box : *event.boxes)
                if (auto found = by_box.find(key_of(box)); found != by_box.end())
                    blocks.insert(blocks.end(), found->second.begin(), found->second.end());
        std::set<std::string> owner_set;
        std::set<std::int64_t> solid_set;
        for (const Support* b : blocks) {
            owner_set.insert(owner_of(*b));
            solid_set.insert(b->solid_index.value());
        }
        const double height = profile.position.at(static_cast<std::size_t>(std::min(tick + 1, duration))).value;
        std::set<std::string> surface_set;
        for (const SurfaceGroup& s : data.surfaces) {
            const bool touched = std::any_of(blocks.begin(), blocks.end(),
                                             [&](const Support* b) { return has(s.solids, b->solid_index.value()); });
            if (touched && std::fabs(s.height.value - height) <= 1e-7) surface_set.insert(s.id);
        }
        SupportEpisode episode;
        episode.input = tick;
        episode.owners.assign(owner_set.begin(), owner_set.end());
        episode.solids.assign(solid_set.begin(), solid_set.end());
        episode.surfaces.assign(surface_set.begin(), surface_set.end());
        if (event.named_case) {
            episode.kind = "named_contact";
            episode.movement_case = event.named_case->movement_case;
            episode.event = event.value;
            episode.classification = "observed_program";
            result.push_back(std::move(episode));
        } else {
            bool shared = false, owned = false;
            for (const auto& s : surface_set) shared = shared || current.count(s);
            for (const auto& o : owner_set) owned = owned || required.count(o);
            const auto at_tick = static_cast<std::size_t>(tick);
            if (!(profile.grounded.at(at_tick) && !profile.jump.at(at_tick) && shared && !owned)) {
                episode.kind = "support_visit";
                episode.tick = tick + 1;
                episode.classification = surface_set.empty() ? "unknown" : "observed_program";
                result.push_back(std::move(episode));
            }
        }
        if (!surface_set.empty() && profile.grounded.at(static_cast<std::size_t>(std::min(tick + 1, duration))))
            current = surface_set;
    }
    return result;
}

EventCursor initial_cursor(const RouteDomain& data, const std::vector<Program>& roots) {
    const RouteGeometry& geometry = data.geometry;
    EventCursor cursor;
    cursor.domain_id = data.domain_id.value();
    cursor.attachments = geometry.starts;
    if (std::any_of(roots.begin(), roots.end(), [](const Program& p) { return p.profile.duration != 0; })) {
        std::set<std::string> keys;
        for (const Program& program : roots) {
            const Profile& profile = program.profile;
            if (!profile.grounded.back()) {
                for (const GeometryRegion& r : geometry.regions)
                    if (r.kind == "air_volume") keys.insert(r.key);
                continue;
            }
            // terminalSupport is a face name; frame roots end on the start or an anchor, whose face name is its id.
            std::optional<std::int64_t> solid;
            for (const Support& b : data.scene.blocks)
                if (program.terminal_support.value && b.id == *program.terminal_support.value) {
                    solid = b.solid_index;
                    break;
                }
            const double y = profile.position.back().value;
            for (const SupportComponent& s : geometry.supports)
                if (solid && has(s.solids, *solid) && std::fabs(s.height.value - y) <= 1e-7) keys.insert(s.key);
        }
        cursor.attachments.assign(keys.begin(), keys.end());
    }
    return cursor;
}

EventCursor advance_cursor(const RouteDomain& data, const EventGraph& graph, EventCursor cursor, const Value& request,
                           ObservedRoute observed) {
    const std::string& requested = as_text(at(fields(request), "event"));
    const auto event = std::find_if(graph.events.begin(), graph.events.end(),
                                    [&](const RouteEvent& e) { return e.id == requested; });
    if (event == graph.events.end()) throw std::runtime_error("The request's event is not in the domain");
    cursor.occurrences.push_back(
        {event->id, static_cast<std::int64_t>(cursor.occurrences.size()), std::move(observed)});
    cursor.attachments = event->attachments;
    // No selected raw path is carried forward as a hard requirement.
    cursor.outside_unresolved = data.coverage.enclosure != "complete";
    return cursor;
}

ObservedRoute observed_route(const RouteDomain& data, const Profile& profile, const Value& witness_value,
                             std::int64_t after) {
    ObservedRoute out;
    for (SupportEpisode& e : support_episodes(data, profile))
        if (e.input >= after) out.events.push_back(std::move(e));
    const Object& witness = fields(witness_value);
    Value alternatives;
    if (const Value* listed = get(witness, "selectedInteractionAlternatives")) {
        alternatives = *listed;
    } else {
        const Value* selected = get(witness, "selectedInteractions");
        alternatives = array({selected ? *selected : array({})});
    }
    for (const auto& bundle : items(alternatives)) {
        std::vector<ObservedPassage> variant;
        for (const auto& passage_value : items(bundle)) {
            const Object& passage = fields(passage_value);
            const Value* listed = get(passage, "members");
            const Value members = listed ? *listed : array({get_or_null(passage, "solidIndex")});
            std::vector<std::vector<std::string>> features;
            for (const auto& face_value : items(at(passage, "faces"))) {
                const Value* bounds = get(fields(face_value), "bounds");
                const Value faces = bounds && is_truthy(*bounds) ? *bounds : array({face_value});
                std::vector<std::string> matches;
                for (const auto& bound_value : items(faces)) {
                    const Object& bound = fields(bound_value);
                    const std::string& axis = as_text(at(bound, "axis"));
                    const std::int64_t index = axis == "X" ? 0 : axis == "Y" ? 1 : axis == "Z" ? 2 : -1;
                    if (index < 0) throw std::invalid_argument("substring not found");
                    for (const DomainFeature& f : data.features) {
                        if (!contains(items(members), integer_value(f.solid_index))) continue;
                        if (f.axis != index || f.side != num(at(bound, "direction")).value) continue;
                        if (f.bounds[static_cast<std::size_t>(f.axis)].value == num(at(bound, "plane")).value)
                            matches.push_back(f.id);
                    }
                }
                features.push_back(std::move(matches));
            }
            variant.push_back({"passage", std::move(features), at(passage, "gates"), at(passage, "blockageCounts"),
                               "selected_model", {0, profile.duration}});
        }
        out.passage_alternatives.push_back(std::move(variant));
    }
    out.optional_guide = "uncommitted";
    out.validation = "fixed_model_evidence";
    out.after = after;
    return out;
}

Value to_value(const RouteDomain& domain) { return codec::encode(domain); }
Value to_value(const EventGraph& graph) { return codec::encode(graph); }
Value to_value(const EventCursor& cursor) { return codec::encode(cursor); }
RouteDomain route_domain_from_value(const Value& value) { return codec::from_value<RouteDomain>(value, "domain"); }
EventGraph event_graph_from_value(const Value& value) { return codec::from_value<EventGraph>(value, "graph"); }
EventCursor event_cursor_from_value(const Value& value) { return codec::from_value<EventCursor>(value, "cursor"); }

}  // namespace pkc
