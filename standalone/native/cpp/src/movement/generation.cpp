// The open generators (normal, stepping and ceiling choices) and generate_choices.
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

// The named choice of a JSON event, rows, finite events and region choices.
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

std::vector<MovementChoice> normal_choices(const GenerationContext& context) {
    std::vector<MovementChoice> out;
    for (const auto& [jumping, trace] : choice_approaches(context)) {
        for (const auto& face : candidate_faces(context, "landing")) {
            context.budget();
            const std::string& name = face.name;
            if (!context.feet_allowed(name)) continue;
            const auto t = first_descent(trace, n(face.plane));
            if (!t) continue;
            const auto option = reachable_option(context, face, *t, jumping, label(name, "landing"));
            if (!option) continue;
            const Value event = contact_event(*option, "Y", -1, *t, "landing");
            if (context.state.on_ground && !jumping && n(face.plane) < context.state.position.value &&
                !walk_off_allowed(context, at(fields(event), "regions"), label(name, "landing")))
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
            parts.region_choices = region_choices_from_value(array(region_choices(context, event)));
            if (auto choice = event_choice(context, "normal", context.state, *t + 1, jumping, std::move(parts)))
                out.push_back(std::move(*choice));
        }
    }
    return out;
}

// The edges of `face` facing (axis, sign) with a side exposed at feet height `y`.
std::vector<Edge> exposed_edges(const GenerationContext& context, const Face& face, const std::string& axis,
                                std::int64_t sign, double y) {
    std::vector<Edge> out;
    for (const Edge& e : edges(face))
        if (e.axis == (axis == "X" ? 0 : 2) && e.sign == sign && exposed(context, face, e, y)) out.push_back(e);
    return out;
}

void flight_cases(const GenerationContext& context, bool jumping, const std::vector<Face>& faces, const Face& lower,
                  const Array& lower_rows, const Array& lower_regions, std::int64_t landing, const Value& y_value,
                  std::vector<MovementChoice>& out) {  // _open_flight_cases
    const double y = n(y_value);
    for (const Face& higher : faces) {  // named references, not structured bindings: the lambdas below capture them
        const std::string& name = higher.name;
        if (n(higher.plane) <= n(lower.plane) || !context.feet_allowed(name)) continue;
        const Array boxes = higher.boxes;
        std::set<std::string> made;
        std::map<std::string, bool> sequenced;
        auto sequence_allowed = [&](const Object& event, const Array& rows, std::optional<std::string> support) {
            const std::string key = dumps(array({at(event, "case"), array(rows)}), true, false);
            auto found = sequenced.find(key);
            if (found == sequenced.end()) {
                // the stepping sequence check: no gate, no screen.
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
                          {"lowerHeight", lower.plane}, {"higherHeight", higher.plane}, {"boxes", array(boxes)},
                          {"lowerBoxes", array(lower.boxes)}, {"face", text(name)}, {"lowerFace", text(lower.name)},
                          {"anchors", object({{"landing", integer_value(landing)}, {"hit", integer_value(landing + 1)}})}};
        };
        const Array bounding = items(bounding_region(higher.regions));
        if (!interaction_allowed(context, higher, landing, label(name, "flight case"), jumping)) continue;
        if (enabled(context, "blip") && 0 <= n(higher.plane) - y && n(higher.plane) - y <= f32(.6)) {
            for (const auto& [top, regions] : top_choices(context, higher, landing + 1, "case:region", jumping)) {
                // On the lower landing the player keeps clear of each exposed side of the higher face; a hit on it
                // before the blip is a wall hit followed by a blip.
                std::vector<Array> options;
                if (sequence_allowed(event_of("blip", higher.plane), concat(lower_rows, top), name))
                    for (const std::string axis : {"X", "Z"})
                        for (std::int64_t sign : {-1, 1})
                            for (const Edge& edge : exposed_edges(context, higher, axis, sign, y))
                                options.push_back({outside_row(edge, landing, "blip:wall_avoid")});
                for (const auto& rows : options) {
                    if (!fresh(made, {text("blip"), array(rows), array(top)})) continue;
                    if (auto choice = named(context, "stepping", event_of("blip", higher.plane), jumping,
                                            concat(concat(lower_rows, rows), top), {}, name,
                                            concat(lower_regions, regions)))
                        out.push_back(std::move(*choice));
                }
            }
        }
        // A corner blip (landing at most 0.6 below the higher top) and a corner blip-up (landing above it) keep the
        // landing height: the player ends beside the face, past its corner.
        for (const std::string c : {"blip_up", "corner_blip", "corner_blip_up"}) {
            const double gap = n(higher.plane) - y;
            const bool above = c == "blip_up" || c == "corner_blip_up";
            if (!enabled(context, c) || !(above ? y > n(higher.plane) : 0 <= gap && gap <= f32(.6))) continue;
            const Object shared = event_of(c, y_value);
            const auto tops = c == "blip_up" ? top_choices(context, higher, landing + 1, "case:region", jumping)
                                             : std::vector<std::pair<Array, Array>>{{{}, {}}};
            bool any = false;
            for (const auto& [top, _] : tops)
                if (sequence_allowed(shared, concat(lower_rows, top), std::nullopt)) {
                    any = true;
                    break;
                }
            if (!any) continue;
            auto entered = [&](const std::string& axis, std::int64_t sign) {
                return !entry_backward(context, axis, sign, bounding, label(name, c));
            };
            std::vector<std::pair<Array, Array>> options;
            if (c == "blip_up") {
                for (const std::string axis : {"X", "Z"})
                    for (std::int64_t sign : {-1, 1}) {
                        const std::vector<Edge> sides = exposed_edges(context, higher, axis, sign, y);
                        if (sides.empty() || !entered(axis, sign)) continue;
                        for (const Edge& edge : sides)
                            for (const auto& [top, regions] : tops)
                                options.push_back({concat({outside_row(edge, landing, "blip_up:outside")}, top), regions});
                    }
            } else {
                for (std::int64_t xdir : {-1, 1})
                    for (std::int64_t zdir : {-1, 1}) {
                        const std::vector<Corner> corners = convex_corners(context, higher, xdir, zdir, y);
                        if (corners.empty() || !entered("X", -xdir)) continue;
                        for (const Corner& corner : corners) {
                            if (context.observe_corner_rows) context.observe_corner_rows();
                            options.push_back({corner_rows(corner, landing, landing + 1, xdir), {}});
                        }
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
    const double y0 = context.state.position.value;
    const std::vector<Face> faces = candidate_faces(context, "stepping");
    if (context.state.on_ground) {
        for (const Face& face : faces) {
            const std::string& name = face.name;
            if (!context.feet_allowed(name)) continue;
            const double rise = n(face.plane) - y0;
            const Array bounding = items(bounding_region(face.regions));
            std::set<std::string> made;
            std::vector<Found> found;
            for (const auto& [c, jumping] : {std::pair<std::string, bool>{"normal_step", false}, {"slab_boost", true}}) {
                if (!enabled(context, c) || !(0 < rise && rise <= f32(.6)) || (jumping && rise <= f32(.42)) ||
                    (!jumping && !context.run_tick_choices))
                    continue;
                if (!interaction_allowed(context, face, 0, label(name, c), jumping)) continue;
                const std::vector<Array> clearances = ceiling_clearances(context, y0, n(face.plane), jumping);
                for (const std::string axis : {"X", "Z"})
                    for (std::int64_t direction : {-1, 1}) {
                        const std::vector<Edge> sides = exposed_edges(context, face, axis, -direction, y0);
                        if (sides.empty() || entry_backward(context, axis, -direction, bounding, label(name, c)))
                            continue;
                        for (const Edge& edge : sides)
                            for (const auto& [top, regions] : top_choices(context, face, 1, "case:region", jumping))
                                for (const Array& clear : clearances) {
                                    const Array rows = concat(concat({outside_row(edge, 0)}, clear), top);
                                    if (!fresh(made, {text(c), array(rows)})) continue;
                                    const Object event{
                                        {"case", text(c)}, {"input", integer_value(0)}, {"plane", face.plane},
                                        {"boxes", array(face.boxes)}, {"face", text(name)},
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
                interaction_allowed(context, face, 0, label(name, "corner_jump_cancel"), true)) {
                // Its zero rise is the step's, so a low ceiling over the take-off stops it as it stops a slab boost.
                const std::vector<Array> clearances = ceiling_clearances(context, y0, n(face.plane), true);
                for (std::int64_t xdir : {-1, 1})
                    for (std::int64_t zdir : {-1, 1}) {
                        // corner_rows enter across the X side facing -xdir; the Z side is only passed.
                        std::vector<Corner> corners;
                        for (const Corner& corner : convex_corners(context, face, xdir, zdir, y0))
                            if (!corner_ledges(context, corner, xdir, y0).empty()) corners.push_back(corner);
                        if (corners.empty() ||
                            entry_backward(context, "X", -xdir, bounding, label(name, "corner_jump_cancel")))
                            continue;
                        for (const Corner& corner : corners)
                            for (const Array& clear : clearances) {
                                if (context.observe_corner_rows) context.observe_corner_rows();
                                const Array rows = concat(corner_rows(corner, 0, 1, xdir), clear);
                                if (!fresh(made, {text("corner_jump_cancel"), array(rows)})) continue;
                                const Object event{{"case", text("corner_jump_cancel")}, {"input", integer_value(0)},
                                                   {"plane", value(context.state.position)}, {"higherHeight", face.plane},
                                                   {"boxes", array(face.boxes)}, {"face", text(name)},
                                                   {"anchors", object({{"beforeJump", integer_value(0)}, {"jump", integer_value(1)}})}};
                                if (auto choice = named(context, "stepping", event, true, rows, {}, std::nullopt, {}))
                                    found.push_back({std::move(*choice), std::nullopt, std::nullopt, kNull});
                            }
                    }
            }
            side_variants(context, found, name, out);
        }
    }
    for (const auto& [jumping, trace] : choice_approaches(context)) {
        for (const Face& lower : faces) {
            context.budget();
            if (!context.feet_allowed(lower.name)) continue;
            const auto landing = first_descent(trace, n(lower.plane));
            if (!landing) continue;
            if (!interaction_allowed(context, lower, *landing, label(lower.name, "lower landing"), jumping)) continue;
            if (context.state.on_ground && !jumping && n(lower.plane) < y0 &&
                !walk_off_allowed(context, array(lower.regions), label(lower.name, "lower landing")))
                continue;
            const Value y = value(trace.position[*landing]);
            for (const auto& [lower_rows, lower_regions] :
                 top_choices(context, lower, *landing, "case:lower_landing", jumping))
                flight_cases(context, jumping, faces, lower, lower_rows, lower_regions, *landing, y, out);
        }
    }
    return out;
}

std::vector<MovementChoice> ceiling_choices(const GenerationContext& context) {  // open_ceiling_choices
    std::vector<MovementChoice> out;
    const Object& s = fields(context_scene(context));
    if (const Value* hits = get(s, "ceilingHits"); hits && !is_truthy(*hits)) return out;
    const auto& undersides = context_geometry(context).contact_faces(1, -1);
    for (const auto& option : undersides) {
        context.budget();
        if (!candidate_option(context, option, "ceiling")) continue;
        const double plane = n(option.plane);
        const std::string& owner = option.name;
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
            const Value event = contact_event(*reached, "Y", 1, *hit, "ceiling");
            ChoiceParts parts;
            VerticalContact contact;
            contact.state = *hit + 1;
            contact.plane = num(option.plane);
            contact.direction = 1;
            parts.vertical = {contact};
            parts.finite = contact_events_from_value(array({event}));
            parts.region_choices = region_choices_from_value(array(region_choices(context, event)));
            if (auto choice = event_choice(context, "ceiling", context.state, *hit + 1, jumping, std::move(parts)))
                out.push_back(std::move(*choice));
        }
    }
    if (!context.state.on_ground) return out;
    // grind_options(context, feet, allowed)
    const Num feet = context.state.position;
    for (const auto& underside : undersides) {
        context.budget();
        if (!candidate_option(context, underside, "ceiling")) continue;
        const Num clearance = sub(num(underside.plane), feet);
        const std::string& owner = underside.name;
        if (!(0 <= clearance.value && clearance.value < f32(.42))) continue;
        if (!interaction_allowed(context, underside, 0, label(owner, "grind"), true)) continue;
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
                for (const auto& r : finite_rows(1, items(region), {{"t1", integer_value(1)}}))
                    rows.push_back(object(with(fields(r), "name", text("case:finite"))));
                options.push_back(array(std::move(rows)));
            }
            regions.push_back(object({{"offset", integer_value(1)}, {"face", text(owner)},
                                      {"options", array(std::move(options))}}));
        }
        std::set<std::tuple<int, std::int64_t, double>> sides;
        for (const std::string axis : {"X", "Z"})
            for (std::int64_t sign : {-1, 1}) {
                const std::vector<Edge> entered = exposed_edges(context, *option, axis, sign, n(option->plane));
                if (entered.empty() || entry_backward(context, axis, sign, bounding, label(owner, "grind"))) continue;
                for (const Edge& edge : entered) {
                    const Value row = outside_row(edge, 0, "grind:outside");
                    if (!sides.insert({edge.axis, edge.sign, n(at(fields(row), "rhs"))}).second) continue;
                    const Object event{{"case", text("grind")}, {"input", integer_value(0)}, {"plane", value(feet)},
                                       {"clearance", value(clearance)}, {"boxes", array(option->boxes)},
                                       {"face", text(owner)},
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
      geometry(scene_geometry(scene)) {}

namespace {

const GenerationScene& own_scene(const GenerationContext& context) {
    if (!context.scene) fail("The generator context has no scene");
    return *context.scene;
}

}  // namespace

const Value& context_scene(const GenerationContext& context) {
    return context.gate ? context.gate->scene() : own_scene(context).scene;
}
const SceneGeometry& context_geometry(const GenerationContext& context) {
    return context.gate ? context.gate->geometry() : own_scene(context).geometry;
}
const std::vector<Face>& context_top_faces(const GenerationContext& context) {
    return context_geometry(context).contact_faces(1, 1);
}

std::vector<MovementChoice> generate_choices(const std::string& kind, const GenerationContext& context) {
    if (kind == "normal") return normal_choices(context);
    if (kind == "stepping") return stepping_choices(context);
    if (kind == "ceiling") return ceiling_choices(context);
    fail("Unsupported movement generator: " + kind);
}

}  // namespace pkc
