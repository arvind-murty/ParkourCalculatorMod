// Port of the open generators: movement/normal.normal_choices, movement/stepping.open_stepping_choices and
// movement/ceiling_generation.open_ceiling_choices, with generation.generate_choices.
#include "pkc/movement/generation.hpp"

#include <algorithm>
#include <map>
#include <optional>
#include <set>

#include "../schema.hpp"
#include "pkc/canonical.hpp"
#include "pkc/movement/cases.hpp"
#include "pkc/movement/contact_combinations.hpp"
#include "pkc/movement/normal.hpp"
#include "pkc/reachability/service.hpp"
#include "pkc/vertical.hpp"

namespace pkc {
namespace {

Object label(const std::string& owner, const std::string& role) { return {{"owner", text(owner)}, {"role", text(role)}}; }

double n(const Value& v) { return num(v).value; }

// named_choice on a dict event, rows, finite events and region choices.
std::optional<MovementChoice> named(const GenerationContext& context, const std::string& kind, const Object& event,
                                    bool jumping, const Array& rows, const Array& finite,
                                    std::optional<std::string> support, const Array& regions) {
    return named_choice(context, kind, context.state,
                        case_events_from_value(array({object(with(event, "type", text(kind)))})).front(), jumping,
                        position_constraints_from_value(array(rows)), contact_events_from_value(array(finite)),
                        std::move(support), region_choices_from_value(array(regions)));
}

bool fresh(std::set<std::string>& made, const Array& key) {  // _fresh
    return made.insert(dumps(array(key), true, false)).second;
}

Array concat(Array a, const Array& b) {
    a.insert(a.end(), b.begin(), b.end());
    return a;
}

bool enabled(const GenerationContext& context, const std::string& c) { return !context.cases || context.cases->count(c); }

struct Face {
    FaceOption face;
    std::string name;
    std::vector<const Object*> members;
};

std::vector<MovementChoice> normal_choices(const GenerationContext& context) {
    std::vector<MovementChoice> out;
    const SolidOwners& owners = context_owners(context);
    for (const auto& [jumping, trace] : choice_approaches(context)) {
        for (const auto& face : candidate_faces(context, "landing")) {
            context.budget();
            const std::string name = face_name(face, owners);
            if (!context.feet_allowed(name)) continue;
            const auto t = first_descent(trace, n(face.plane));
            if (!t) continue;
            const auto option = reachable_option(context, face, *t, jumping, label(name, "landing"));
            if (!option) continue;
            const Value event = contact_event(*option, "Y", -1, *t, "landing");
            if (context.state.on_ground && !jumping && n(face.plane) < context.state.position.value &&
                !walk_off_allowed(context, at(fields(event), "boxes"), label(name, "landing")))
                continue;
            ChoiceParts parts;
            VerticalContact landing;
            landing.state = *t + 1;
            landing.direction = -1;
            landing.plane = num(face.plane);
            parts.vertical = {landing};
            parts.finite = contact_events_from_value(array({event}));
            parts.support = name;
            parts.landing_phase = "pre";
            parts.region_choices = region_choices_from_value(array(region_choices(context, event, name)));
            if (auto choice = event_choice(context, "normal", context.state, *t + 1, jumping, std::move(parts)))
                out.push_back(std::move(*choice));
        }
    }
    return out;
}

void flight_cases(const GenerationContext& context, bool jumping, const std::vector<Face>& faces, const Face& lower,
                  const Array& lower_boxes, const Array& lower_rows, const Array& lower_regions, std::int64_t landing,
                  const Value& y_value, std::vector<MovementChoice>& out) {  // _open_flight_cases
    const double y = n(y_value);
    for (const Face& entry : faces) {  // named references, not structured bindings: the lambdas below capture them
        const FaceOption& higher = entry.face;
        const std::string& name = entry.name;
        const std::vector<const Object*>& members = entry.members;
        if (n(higher.plane) <= n(lower.face.plane) || !context.feet_allowed(name)) continue;
        const Array boxes = higher.boxes;
        std::set<std::string> made;
        std::map<std::string, bool> sequenced;
        auto sequence_allowed = [&](const Object& event, const Array& rows, std::optional<std::string> support) {
            // The common outcome is the same for every member of the face.
            const std::string key = dumps(array({at(event, "case"), array(rows)}), true, false);
            auto found = sequenced.find(key);
            if (found == sequenced.end()) {
                // stepping._sequence_allowed: no gate, no screen.
                bool allowed = true;
                if (context.gate) {
                    auto common = named(context, "stepping", event, jumping, rows, {}, support, {});
                    allowed = common && is_null(context.gate->sequence(context, *common));
                }
                found = sequenced.emplace(key, allowed).first;
            }
            return found->second;
        };
        auto event_of = [&](const std::string& c, const Value& plane) {
            return Object{{"case", text(c)}, {"input", integer_value(landing)}, {"plane", plane},
                          {"lowerHeight", lower.face.plane}, {"higherHeight", higher.plane}, {"boxes", array(boxes)},
                          {"lowerBoxes", array(lower_boxes)},
                          {"anchors", object({{"landing", integer_value(landing)}, {"hit", integer_value(landing + 1)}})}};
        };
        const Array bounding = items(bounding_region(higher.regions));
        for (const Object* block : members) {
            const Value& box_value = items(at(fields(at(fields(context_scene(context)), "collisionScene")), "solids"))
                                         .at(as_int(at(*block, "solidIndex")));
            const Array& box = items(box_value);
            const std::string id = as_text(at(*block, "id"));
            if (!interaction_allowed(context, box_value, landing, label(id, "flight case"), jumping)) continue;
            if (enabled(context, "blip") && 0 <= n(higher.plane) - y && n(higher.plane) - y <= f32(.6)) {
                for (const auto& [top, regions] : top_choices(context, higher, name, landing + 1, "case:region", jumping)) {
                    // On the lower landing the player keeps clear of each exposed side of the higher block; a hit on
                    // it before the blip is a wall hit followed by a blip.
                    std::vector<Array> options;
                    if (sequence_allowed(event_of("blip", higher.plane), concat(lower_rows, top), name))
                        for (const std::string axis : {"X", "Z"})
                            for (std::int64_t sign : {-1, 1})
                                if (exposed_side(context, *block, axis, sign, y))
                                    options.push_back({outside_row(box, axis, sign, landing, "blip:wall_avoid")});
                    for (const auto& rows : options) {
                        if (!fresh(made, {text("blip"), array(rows), array(top)})) continue;
                        if (auto choice = named(context, "stepping", event_of("blip", higher.plane), jumping,
                                                concat(concat(lower_rows, rows), top), {}, name,
                                                concat(lower_regions, regions)))
                            out.push_back(std::move(*choice));
                    }
                }
            }
            // A corner blip (landing at most 0.6 below the higher top) and a corner blip-up (landing above it) keep
            // the landing height: the player ends beside the block, past its corner.
            for (const std::string c : {"blip_up", "corner_blip", "corner_blip_up"}) {
                const double gap = n(higher.plane) - y;
                const bool above = c == "blip_up" || c == "corner_blip_up";
                if (!enabled(context, c) || !(above ? y > n(higher.plane) : 0 <= gap && gap <= f32(.6))) continue;
                const Object shared = event_of(c, y_value);
                const auto tops = c == "blip_up" ? top_choices(context, higher, name, landing + 1, "case:region", jumping)
                                                 : std::vector<std::pair<Array, Array>>{{{}, {}}};
                bool any = false;
                for (const auto& [top, _] : tops)
                    if (sequence_allowed(shared, concat(lower_rows, top), std::nullopt)) {
                        any = true;
                        break;
                    }
                if (!any) continue;
                auto entered = [&](const std::string& axis, std::int64_t sign) {
                    return !entry_backward(context, axis, sign, bounding, label(id, c));
                };
                std::vector<std::pair<Array, Array>> options;
                if (c == "blip_up") {
                    for (const std::string axis : {"X", "Z"})
                        for (std::int64_t sign : {-1, 1})
                            if (exposed_side(context, *block, axis, sign, y) && entered(axis, sign))
                                for (const auto& [top, regions] : tops)
                                    options.push_back(
                                        {concat({outside_row(box, axis, sign, landing, "blip_up:outside")}, top), regions});
                } else {
                    for (std::int64_t xdir : {-1, 1})
                        for (std::int64_t zdir : {-1, 1})
                            if (convex_corner(context, *block, xdir, zdir, y) && entered("X", -xdir)) {
                                if (context.observe_corner_rows) context.observe_corner_rows();
                                options.push_back({corner_rows(box, landing, landing + 1, xdir, zdir, higher.boxes), {}});
                            }
                }
                for (const auto& [constraint, regions] : options) {
                    if (!fresh(made, {text(c), array(constraint)})) continue;
                    if (auto choice = named(context, "stepping", event_of(c, y_value), jumping,
                                            concat(lower_rows, constraint), {}, std::nullopt,
                                            concat(lower_regions, regions)))
                        out.push_back(std::move(*choice));
                }
            }
        }
    }
}

// A choice onto a face with its side_variants move key (the case and its rows beyond the side; none for other
// cases) and its keep-outside row.
struct Found {
    MovementChoice choice;
    std::optional<std::string> key, move_case;
    Value row;
};

bool satisfies(const Object& row, const Array& point) {  // _satisfies
    const double value = num(point.at(as_text(at(row, "mode")) == "X" ? 0 : 1)).value;
    return as_text(at(row, "cmp")) == "LE" ? value <= n(at(row, "rhs")) : value >= n(at(row, "rhs"));
}

// side_variants: tag each side of a normal step or slab boost move entered from several sides. A side whose row
// the decision point already satisfies is the forward one; the others only gain distance, so the frontier holds them
// until a forward is tight or fails. A move without a forward side is not tagged.
void side_variants(const GenerationContext& context, std::vector<Found>& found, const std::string& face,
                   std::vector<MovementChoice>& out) {
    std::map<std::string, std::vector<const Object*>> moves;
    for (const auto& f : found)
        if (f.key) moves[*f.key].push_back(&fields(f.row));
    for (auto& f : found) {
        if (!is_null(context.decision_point) && f.key) {
            const Array& point = items(context.decision_point);
            const auto& rows = moves.at(*f.key);
            const bool forward_exists =
                std::any_of(rows.begin(), rows.end(), [&](const Object* r) { return satisfies(*r, point); });
            if (rows.size() > 1 && forward_exists) {
                const Object& row = fields(f.row);
                f.choice.side_variant = object(
                    {{"key", text(sha256_hex(*f.key).substr(0, 16))}, {"forward", boolean(satisfies(row, point))},
                     {"row", f.row}, {"case", text(*f.move_case)}, {"face", text(face)},
                     {"side", text(as_text(at(row, "mode")) + (as_text(at(row, "cmp")) == "LE" ? "-" : "+"))}});
            }
        }
        out.push_back(std::move(f.choice));
    }
}

std::vector<MovementChoice> stepping_choices(const GenerationContext& context) {  // open_stepping_choices
    std::vector<MovementChoice> out;
    const Value& scene = context_scene(context);
    const Array& solids = items(at(fields(at(fields(scene), "collisionScene")), "solids"));
    const double y0 = context.state.position.value;
    std::vector<Face> faces;
    for (auto& face : candidate_faces(context, "stepping")) {
        Face f{face, face_name(face, context_owners(context)), {}};
        for (const auto& b : items(at(fields(scene), "blocks")))
            if (std::count(face.members.begin(), face.members.end(), as_int(at(fields(b), "solidIndex"))))
                f.members.push_back(&fields(b));
        faces.push_back(std::move(f));
    }
    if (context.state.on_ground) {
        for (const auto& [face, name, members] : faces) {
            if (!context.feet_allowed(name)) continue;
            const double rise = n(face.plane) - y0;
            const Array bounding = items(bounding_region(face.regions));
            std::set<std::string> made;
            std::vector<Found> found;
            for (const Object* block : members) {
                const Value& box_value = solids.at(as_int(at(*block, "solidIndex")));
                const Array& box = items(box_value);
                const std::string id = as_text(at(*block, "id"));
                for (const auto& [c, jumping] : {std::pair<std::string, bool>{"normal_step", false}, {"slab_boost", true}}) {
                    if (!enabled(context, c) || !(0 < rise && rise <= f32(.6)) || (jumping && rise <= f32(.42)) ||
                        (!jumping && !context.run_tick_choices))
                        continue;
                    if (!interaction_allowed(context, box_value, 0, label(id, c), jumping)) continue;
                    const std::vector<Array> clearances = ceiling_clearances(context, y0, n(face.plane), jumping);
                    for (const std::string axis : {"X", "Z"})
                        for (std::int64_t direction : {-1, 1}) {
                            if (!exposed_side(context, *block, axis, -direction, y0) ||
                                entry_backward(context, axis, -direction, bounding, label(id, c)))
                                continue;
                            for (const auto& [top, regions] : top_choices(context, face, name, 1, "case:region", jumping))
                                for (const Array& clear : clearances) {
                                    const Array rows = concat(concat({outside_row(box, axis, -direction, 0)}, clear), top);
                                    if (!fresh(made, {text(c), array(rows)})) continue;
                                    const Object event{
                                        {"case", text(c)}, {"input", integer_value(0)}, {"plane", face.plane},
                                        {"boxes", array(face.boxes)},
                                        {"anchors", object({{jumping ? "beforeJump" : "beforeStep", integer_value(0)},
                                                            {jumping ? "jump" : "hit", integer_value(1)}})}};
                                    if (auto choice = named(context, "stepping", event, jumping, rows, {},
                                                            jumping ? std::nullopt : std::optional<std::string>(name),
                                                            regions))
                                        found.push_back({std::move(*choice),
                                                         dumps(array({text(c), array(concat(clear, top))}), true, false),
                                                         c, rows[0]});
                                }
                        }
                }
                if (enabled(context, "corner_jump_cancel") && f32(.42) < rise && rise <= f32(.6) &&
                    interaction_allowed(context, box_value, 0, label(id, "corner_jump_cancel"), true)) {
                    // Its zero rise is the step's, so a low ceiling over the take-off stops it as it stops a slab boost.
                    const std::vector<Array> clearances = ceiling_clearances(context, y0, n(face.plane), true);
                    for (std::int64_t xdir : {-1, 1})
                        for (std::int64_t zdir : {-1, 1}) {
                            // corner_rows enter across the X side facing -xdir; the Z side is only passed.
                            if (!convex_corner(context, *block, xdir, zdir, y0) ||
                                corner_ledges(context, box, xdir, zdir, y0, face.boxes).empty() ||
                                entry_backward(context, "X", -xdir, bounding, label(id, "corner_jump_cancel")))
                                continue;
                            for (const Array& clear : clearances) {
                                if (context.observe_corner_rows) context.observe_corner_rows();
                                const Array rows = concat(corner_rows(box, 0, 1, xdir, zdir, face.boxes), clear);
                                if (!fresh(made, {text("corner_jump_cancel"), array(rows)})) continue;
                                const Object event{{"case", text("corner_jump_cancel")}, {"input", integer_value(0)},
                                                   {"plane", value(context.state.position)}, {"higherHeight", face.plane},
                                                   {"boxes", array(face.boxes)},
                                                   {"anchors", object({{"beforeJump", integer_value(0)}, {"jump", integer_value(1)}})}};
                                if (auto choice = named(context, "stepping", event, true, rows, {}, std::nullopt, {}))
                                    found.push_back({std::move(*choice), std::nullopt, std::nullopt, kNull});
                            }
                        }
                }
            }
            side_variants(context, found, name, out);
        }
    }
    for (const auto& [jumping, trace] : choice_approaches(context)) {
        for (const auto& lower : faces) {
            context.budget();
            if (!context.feet_allowed(lower.name)) continue;
            const auto landing = first_descent(trace, n(lower.face.plane));
            if (!landing) continue;
            bool reachable = false;
            for (const Object* b : lower.members)
                if (interaction_allowed(context, solids.at(as_int(at(*b, "solidIndex"))), *landing,
                                        label(as_text(at(*b, "id")), "lower landing"), jumping)) {
                    reachable = true;
                    break;
                }
            if (!reachable) continue;
            const Array lower_boxes = lower.face.boxes;
            if (context.state.on_ground && !jumping && n(lower.face.plane) < y0 &&
                !walk_off_allowed(context, array(lower_boxes), label(lower.name, "lower landing")))
                continue;
            const Value y = value(trace.position[*landing]);
            for (const auto& [lower_rows, lower_regions] :
                 top_choices(context, lower.face, lower.name, *landing, "case:lower_landing", jumping))
                flight_cases(context, jumping, faces, lower, lower_boxes, lower_rows, lower_regions, *landing, y, out);
        }
    }
    return out;
}

std::vector<MovementChoice> ceiling_choices(const GenerationContext& context) {  // open_ceiling_choices
    std::vector<MovementChoice> out;
    const Value& scene = context_scene(context);
    const Object& s = fields(scene);
    if (const Value* hits = get(s, "ceilingHits"); hits && !py_truthy(*hits)) return out;
    std::map<std::int64_t, std::string> names;  // {solidIndex: id}: the last block on a solid names it
    std::map<std::int64_t, const Object*> blocks;
    for (const auto& b : items(at(s, "blocks"))) {
        names[as_int(at(fields(b), "solidIndex"))] = as_text(at(fields(b), "id"));
        blocks[as_int(at(fields(b), "solidIndex"))] = &fields(b);
    }
    auto owner_of = [&](const FaceOption& option) {
        std::vector<std::string> ids;
        for (auto i : option.members) ids.push_back(names.at(i));
        std::sort(ids.begin(), ids.end());
        std::string joined;
        for (const auto& id : ids) joined += (joined.empty() ? "" : "+") + id;
        return joined;
    };
    const auto undersides = scene_contact_options(scene, context_geometry(context), 1, -1);
    for (const auto& option : undersides) {
        context.budget();
        if (!candidate_option(context, option, "ceilingSolids")) continue;
        const double plane = n(option.plane);
        const std::string owner = owner_of(option);
        for (const auto& [jumping, trace] : choice_approaches(context)) {
            std::optional<std::int64_t> hit;
            for (std::size_t t = 0; t < trace.movement.size(); ++t)
                if (trace.movement[t].value > 0 && trace.position[t].value <= plane && plane < trace.position[t + 1].value) {
                    hit = static_cast<std::int64_t>(t);
                    break;
                }
            if (!hit) continue;
            const auto reached = reachable_option(context, option, *hit, jumping, label(owner, "ceiling"));
            if (!reached) continue;
            const Value event = contact_event(*reached, "Y", 1, *hit, "ceiling", {{"blockId", text(owner)}});
            ChoiceParts parts;
            VerticalContact contact;
            contact.state = *hit + 1;
            contact.plane = num(option.plane);
            contact.direction = 1;
            parts.vertical = {contact};
            parts.finite = contact_events_from_value(array({event}));
            parts.region_choices = region_choices_from_value(array(region_choices(context, event, owner)));
            if (auto choice = event_choice(context, "ceiling", context.state, *hit + 1, jumping, std::move(parts)))
                out.push_back(std::move(*choice));
        }
    }
    if (!context.state.on_ground) return out;
    // grind_options(context, feet, allowed)
    const Num feet = context.state.position;
    for (const auto& underside : undersides) {
        context.budget();
        if (!candidate_option(context, underside, "ceilingSolids")) continue;
        const Num clearance = sub(num(underside.plane), feet);
        const std::string owner = owner_of(underside);
        if (!(0 <= clearance.value && clearance.value < f32(.42))) continue;
        bool allowed = false;
        for (const auto& box : underside.boxes)
            if (interaction_allowed(context, box, 0, label(owner, "grind"), true)) {
                allowed = true;
                break;
            }
        if (!allowed) continue;
        const auto option = reachable_option(context, underside, 1, true, label(owner, "grind"));
        if (!option) continue;
        const Array bounding = items(bounding_region(option->regions));
        Array under;
        for (const auto& r : finite_rows(1, bounding, {{"t1", integer_value(1)}}))
            under.push_back(object(with(fields(r), "name", text("case:finite"))));
        Array regions;
        if (option->regions.size() > 1 && context.region_items) {
            Array options;
            for (const auto& region : option->regions) {
                Array rows;
                for (const auto& r : finite_rows(1, items(region), {{"leg", integer_value(0)}, {"offset", integer_value(1)}}))
                    rows.push_back(object(with(fields(r), "name", text("case:finite"))));
                options.push_back(array(std::move(rows)));
            }
            regions.push_back(object({{"offset", integer_value(1)}, {"surface", text(option->surface)},
                                      {"owner", text(owner)}, {"options", array(std::move(options))}}));
        }
        std::set<std::tuple<std::string, std::int64_t, double>> sides;
        for (auto index : option->members) {
            const Array& box = items(items(at(fields(at(s, "collisionScene")), "solids")).at(index));
            for (const std::string axis : {"X", "Z"})
                for (std::int64_t sign : {-1, 1}) {
                    if (!exposed_side(context, *blocks.at(index), axis, sign, n(option->plane)) ||
                        entry_backward(context, axis, sign, bounding, label(owner, "grind")))
                        continue;
                    const Value row = outside_row(box, axis, sign, 0, "grind:outside");
                    if (!sides.insert({axis, sign, n(at(fields(row), "rhs"))}).second) continue;
                    const Object event{{"case", text("grind")}, {"input", integer_value(0)}, {"plane", value(feet)},
                                       {"clearance", value(clearance)}, {"boxes", array(option->boxes)},
                                       {"anchors", object({{"beforeJump", integer_value(0)}, {"jump", integer_value(1)}})}};
                    if (auto choice = named(context, "ceiling", event, true, concat({row}, under), {}, std::nullopt, regions))
                        out.push_back(std::move(*choice));
                }
        }
    }
    return out;
}

}  // namespace

GenerationScene::GenerationScene(Value scene_value)
    : scene(std::move(scene_value)),
      geometry(at(fields(at(fields(scene), "collisionScene")), "solids")),
      top_faces(scene_contact_options(scene, geometry, 1, 1)),
      owners(solid_owners(scene)) {}

namespace {

const GenerationScene& own_scene(const GenerationContext& context) {
    if (!context.scene) fail("KeyError: 'scene'");
    return *context.scene;
}

}  // namespace

const Value& context_scene(const GenerationContext& context) {
    return context.gate ? context.gate->scene() : own_scene(context).scene;
}
const SceneGeometry& context_geometry(const GenerationContext& context) {
    return context.gate ? context.gate->geometry() : own_scene(context).geometry;
}
const std::vector<FaceOption>& context_top_faces(const GenerationContext& context) {
    return context.gate ? context.gate->top_faces() : own_scene(context).top_faces;
}
const SolidOwners& context_owners(const GenerationContext& context) {
    return context.gate ? context.gate->owners() : own_scene(context).owners;
}

std::vector<MovementChoice> generate_choices(const std::string& kind, const GenerationContext& context) {
    if (kind == "normal") return normal_choices(context);
    if (kind == "stepping") return stepping_choices(context);
    if (kind == "ceiling") return ceiling_choices(context);
    fail("Unsupported movement generator: " + kind);
}

}  // namespace pkc
