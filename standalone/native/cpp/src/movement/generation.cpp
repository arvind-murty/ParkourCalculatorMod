// The open generators (normal, stepping and ceiling choices) and generate_choices.
#include "pkc/movement/generation.hpp"

#include <algorithm>
#include <map>
#include <optional>
#include <set>

#include "../schema.hpp"
#include "../program_records.hpp"
#include "pkc/canonical.hpp"
#include "pkc/movement/cases.hpp"
#include "pkc/movement/contact_combinations.hpp"
#include "pkc/movement/normal.hpp"
#include "pkc/reachability/service.hpp"
#include "pkc/vertical.hpp"

namespace pkc {
namespace {

GateLabel label(const std::string& owner, const std::string& role) { return {owner, role}; }
GateLabel label(const std::string& owner, MovementCase role) {
    return {owner, std::string(codec::enum_name(role))};
}

// The named choice of a case event in the context's state.
std::optional<MovementChoice> named(const GenerationContext& context, MovementType kind, CaseEvent event,
                                    bool jumping, const std::vector<ConstraintRow>& rows,
                                    std::optional<std::string> support, const std::vector<RegionChoice>& regions) {
    return named_choice(context, kind, context.state, std::move(event), jumping, rows, {}, std::move(support),
                        regions);
}

// A case event at `input` on `plane` against `boxes`, with its anchors.
CaseEvent case_event(MovementCase movement_case, std::int64_t input, const Num& plane,
                     const std::vector<Box>& boxes, Anchors anchors) {
    CaseEvent event;
    event.movement_case = movement_case;
    event.input = input;
    event.plane = plane;
    event.boxes = boxes;
    event.anchors = std::move(anchors);
    return event;
}

bool fresh(std::set<std::string>& made, const Array& key) {  // _fresh
    return made.insert(dumps(array(key), true, false)).second;
}

template <class T>
std::vector<T> concat(std::vector<T> a, const std::vector<T>& b) {
    a.insert(a.end(), b.begin(), b.end());
    return a;
}

bool enabled(const GenerationContext& context, MovementCase c) { return !context.cases || context.cases->count(c); }

struct Face {
    FaceOption face;
    std::string name;
    std::vector<const Support*> members;
};

std::vector<MovementChoice> normal_choices(const GenerationContext& context) {
    std::vector<MovementChoice> out;
    const SolidOwners& owners = context_owners(context);
    for (const auto& [jumping, trace] : choice_approaches(context)) {
        for (const auto& face : candidate_faces(context, FaceTableKind::landing)) {
            context.budget();
            const std::string name = face_name(face, owners);
            if (!context.feet_allowed(name)) continue;
            const auto t = first_descent(trace, face.plane.value);
            if (!t) continue;
            const auto option = reachable_option(context, face, *t, jumping, label(name, "landing"));
            if (!option) continue;
            ContactEvent event = contact_event(*option, Axis::y, -1, *t, ContactRole::landing);
            if (context.state.on_ground && !jumping && face.plane.value < context.state.position.value &&
                !walk_off_allowed(context, event.boxes.value(), label(name, "landing")))
                continue;
            ChoiceParts parts;
            VerticalContact landing;
            landing.state = *t + 1;
            landing.direction = -1;
            landing.plane = face.plane;
            parts.vertical = {landing};
            parts.region_choices = region_choices(context, event, name);
            parts.finite = {std::move(event)};
            parts.support = name;
            parts.landing_phase = LandingPhase::pre;
            if (auto choice = event_choice(context, MovementType::normal, context.state, *t + 1, jumping,
                                           std::move(parts)))
                out.push_back(std::move(*choice));
        }
    }
    return out;
}

void flight_cases(const GenerationContext& context, bool jumping, const std::vector<Face>& faces, const Face& lower,
                  const std::vector<Box>& lower_boxes, const std::vector<ConstraintRow>& lower_rows,
                  const std::vector<RegionChoice>& lower_regions, std::int64_t landing, const Num& y_value,
                  std::vector<MovementChoice>& out) {  // _open_flight_cases
    const double y = y_value.value;
    for (const Face& entry : faces) {  // named references, not structured bindings: the lambdas below capture them
        const FaceOption& higher = entry.face;
        const std::string& name = entry.name;
        const std::vector<const Support*>& members = entry.members;
        if (higher.plane.value <= lower.face.plane.value || !context.feet_allowed(name)) continue;
        const std::vector<Box>& boxes = higher.boxes;
        std::set<std::string> made;
        std::map<std::string, bool> sequenced;
        auto sequence_allowed = [&](const CaseEvent& event, const std::vector<ConstraintRow>& rows,
                                    std::optional<std::string> support) {
            // The common outcome is the same for every member of the face.
            const std::string key = dumps(array({codec::encode(event.movement_case), to_value(rows)}), true, false);
            auto found = sequenced.find(key);
            if (found == sequenced.end()) {
                // the stepping sequence check: no gate, no screen.
                bool allowed = true;
                if (context.gate) {
                    auto common = named(context, MovementType::stepping, event, jumping, rows, support, {});
                    allowed = common && !context.gate->sequence(context, *common);
                }
                found = sequenced.emplace(key, allowed).first;
            }
            return found->second;
        };
        auto event_of = [&](MovementCase c, const Num& plane) {
            CaseEvent event = case_event(c, landing, plane, boxes, {{"landing", landing}, {"hit", landing + 1}});
            event.lower_height = lower.face.plane;
            event.higher_height = higher.plane;
            event.lower_boxes = lower_boxes;
            return event;
        };
        const Region bounding = bounding_region(higher.regions);
        for (const Support* block : members) {
            const Box& box = context_scene(context).collision_scene.value().solids.at(*block->solid_index);
            const std::string& id = block->id;
            if (!interaction_allowed(context, box, landing, label(id, "flight case"), jumping)) continue;
            const double rise = higher.plane.value - y;
            if (enabled(context, MovementCase::blip) && 0 <= rise && rise <= f32(.6)) {
                for (const auto& [top, regions] : top_choices(context, higher, name, landing + 1, "case:region", jumping)) {
                    // On the lower landing the player keeps clear of each exposed side of the higher block; a hit on
                    // it before the blip is a wall hit followed by a blip.
                    std::vector<std::vector<ConstraintRow>> options;
                    if (sequence_allowed(event_of(MovementCase::blip, higher.plane), concat(lower_rows, top), name))
                        for (Axis axis : {Axis::x, Axis::z})
                            for (std::int64_t sign : {-1, 1})
                                if (exposed_side(context, *block, axis, sign, y))
                                    options.push_back({outside_row(box, axis, sign, landing, "blip:wall_avoid")});
                    for (const auto& rows : options) {
                        if (!fresh(made, {text("blip"), to_value(rows), to_value(top)})) continue;
                        if (auto choice = named(context, MovementType::stepping,
                                                event_of(MovementCase::blip, higher.plane), jumping,
                                                concat(concat(lower_rows, rows), top), name,
                                                concat(lower_regions, regions)))
                            out.push_back(std::move(*choice));
                    }
                }
            }
            // A corner blip (landing at most 0.6 below the higher top) and a corner blip-up (landing above it) keep
            // the landing height: the player ends beside the block, past its corner.
            for (const MovementCase c :
                 {MovementCase::blip_up, MovementCase::corner_blip, MovementCase::corner_blip_up}) {
                const bool above = c == MovementCase::blip_up || c == MovementCase::corner_blip_up;
                if (!enabled(context, c) || !(above ? y > higher.plane.value : 0 <= rise && rise <= f32(.6))) continue;
                const CaseEvent shared = event_of(c, y_value);
                const auto tops = c == MovementCase::blip_up
                                      ? top_choices(context, higher, name, landing + 1, "case:region", jumping)
                                      : std::vector<std::pair<std::vector<ConstraintRow>,
                                                              std::vector<RegionChoice>>>{{{}, {}}};
                bool any = false;
                for (const auto& [top, _] : tops)
                    if (sequence_allowed(shared, concat(lower_rows, top), std::nullopt)) {
                        any = true;
                        break;
                    }
                if (!any) continue;
                auto entered = [&](Axis axis, std::int64_t sign) {
                    return !entry_backward(context, axis, sign, bounding, label(id, c));
                };
                std::vector<std::pair<std::vector<ConstraintRow>, std::vector<RegionChoice>>> options;
                if (c == MovementCase::blip_up) {
                    for (Axis axis : {Axis::x, Axis::z})
                        for (std::int64_t sign : {-1, 1})
                            if (exposed_side(context, *block, axis, sign, y) && entered(axis, sign))
                                for (const auto& [top, regions] : tops)
                                    options.push_back(
                                        {concat({outside_row(box, axis, sign, landing, "blip_up:outside")}, top), regions});
                } else {
                    for (std::int64_t xdir : {-1, 1})
                        for (std::int64_t zdir : {-1, 1})
                            if (convex_corner(context, *block, xdir, zdir, y) && entered(Axis::x, -xdir)) {
                                if (context.observe_corner_rows) context.observe_corner_rows();
                                options.push_back({corner_rows(box, landing, landing + 1, xdir, zdir, higher.boxes), {}});
                            }
                }
                for (const auto& [constraint, regions] : options) {
                    if (!fresh(made, {codec::encode(c), to_value(constraint)})) continue;
                    if (auto choice = named(context, MovementType::stepping, event_of(c, y_value), jumping,
                                            concat(lower_rows, constraint), std::nullopt,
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
    std::optional<std::string> key;
    std::optional<MovementCase> move_case;
    std::optional<ConstraintRow> row;
};

bool satisfies(const ConstraintRow& row, const std::vector<Num>& point) {  // _satisfies
    const double value = point.at(row.mode == ConstraintMode::x ? 0 : 1).value;
    return row.cmp == Comparison::less_equal ? value <= row.rhs.value : value >= row.rhs.value;
}

// side_variants: tag each side of a normal step or slab boost move entered from several sides. A side whose row
// the decision point already satisfies is the forward one; the others only gain distance, so the frontier holds them
// until a forward is tight or fails. A move without a forward side is not tagged.
void side_variants(const GenerationContext& context, std::vector<Found>& found, const std::string& face,
                   std::vector<MovementChoice>& out) {
    std::map<std::string, std::vector<const ConstraintRow*>> moves;
    for (const auto& f : found)
        if (f.key) moves[*f.key].push_back(&*f.row);
    for (auto& f : found) {
        if (context.decision_point && f.key) {
            const std::vector<Num>& point = *context.decision_point;
            const auto& rows = moves.at(*f.key);
            const bool forward_exists =
                std::any_of(rows.begin(), rows.end(), [&](const ConstraintRow* r) { return satisfies(*r, point); });
            if (rows.size() > 1 && forward_exists) {
                const ConstraintRow& row = *f.row;
                f.choice.side_variant = SideVariant{sha256_hex(*f.key).substr(0, 16), satisfies(row, point), row,
                                                    *f.move_case, face, std::string(codec::enum_name(row.mode)) + (row.cmp == Comparison::less_equal ? "-" : "+")};
            }
        }
        out.push_back(std::move(f.choice));
    }
}

std::vector<MovementChoice> stepping_choices(const GenerationContext& context) {  // open_stepping_choices
    std::vector<MovementChoice> out;
    const Scene& scene = context_scene(context);
    const std::vector<Box>& solids = scene.collision_scene.value().solids;
    const double y0 = context.state.position.value;
    std::vector<Face> faces;
    for (auto& face : candidate_faces(context, FaceTableKind::stepping)) {
        Face f{face, face_name(face, context_owners(context)), {}};
        for (const Support& b : scene.blocks)
            if (std::count(face.members.begin(), face.members.end(), *b.solid_index)) f.members.push_back(&b);
        faces.push_back(std::move(f));
    }
    if (context.state.on_ground) {
        for (const auto& [face, name, members] : faces) {
            if (!context.feet_allowed(name)) continue;
            const double rise = face.plane.value - y0;
            const Region bounding = bounding_region(face.regions);
            std::set<std::string> made;
            std::vector<Found> found;
            for (const Support* block : members) {
                const Box& box = solids.at(*block->solid_index);
                const std::string& id = block->id;
                for (const auto& [c, jumping] :
                     {std::pair{MovementCase::normal_step, false}, {MovementCase::slab_boost, true}}) {
                    if (!enabled(context, c) || !(0 < rise && rise <= f32(.6)) || (jumping && rise <= f32(.42)) ||
                        (!jumping && !context.run_tick_choices))
                        continue;
                    if (!interaction_allowed(context, box, 0, label(id, c), jumping)) continue;
                    const auto clearances = ceiling_clearances(context, y0, face.plane.value, jumping);
                    for (Axis axis : {Axis::x, Axis::z})
                        for (std::int64_t direction : {-1, 1}) {
                            if (!exposed_side(context, *block, axis, -direction, y0) ||
                                entry_backward(context, axis, -direction, bounding, label(id, c)))
                                continue;
                            for (const auto& [top, regions] : top_choices(context, face, name, 1, "case:region", jumping))
                                for (const auto& clear : clearances) {
                                    const auto rows =
                                        concat(concat({outside_row(box, axis, -direction, 0)}, clear), top);
                                    if (!fresh(made, {codec::encode(c), to_value(rows)})) continue;
                                    CaseEvent event = case_event(c, 0, face.plane, face.boxes,
                                                                 {{jumping ? "beforeJump" : "beforeStep", 0},
                                                                  {jumping ? "jump" : "hit", 1}});
                                    if (auto choice = named(context, MovementType::stepping, std::move(event),
                                                            jumping, rows,
                                                            jumping ? std::nullopt : std::optional<std::string>(name),
                                                            regions))
                                        found.push_back({std::move(*choice),
                                                         dumps(array({codec::encode(c), to_value(concat(clear, top))}),
                                                               true, false),
                                                         c, rows[0]});
                                }
                        }
                }
                if (enabled(context, MovementCase::corner_jump_cancel) && f32(.42) < rise && rise <= f32(.6) &&
                    interaction_allowed(context, box, 0, label(id, MovementCase::corner_jump_cancel), true)) {
                    // Its zero rise is the step's, so a low ceiling over the take-off stops it as it stops a slab boost.
                    const auto clearances = ceiling_clearances(context, y0, face.plane.value, true);
                    for (std::int64_t xdir : {-1, 1})
                        for (std::int64_t zdir : {-1, 1}) {
                            // corner_rows enter across the X side facing -xdir; the Z side is only passed.
                            if (!convex_corner(context, *block, xdir, zdir, y0) ||
                                corner_ledges(context, box, xdir, zdir, y0, face.boxes).empty() ||
                                entry_backward(context, Axis::x, -xdir, bounding,
                                               label(id, MovementCase::corner_jump_cancel)))
                                continue;
                            for (const auto& clear : clearances) {
                                if (context.observe_corner_rows) context.observe_corner_rows();
                                const auto rows = concat(corner_rows(box, 0, 1, xdir, zdir, face.boxes), clear);
                                if (!fresh(made, {text("corner_jump_cancel"), to_value(rows)})) continue;
                                CaseEvent event = case_event(MovementCase::corner_jump_cancel, 0,
                                                             context.state.position, face.boxes,
                                                             {{"beforeJump", 0}, {"jump", 1}});
                                event.higher_height = face.plane;
                                if (auto choice = named(context, MovementType::stepping, std::move(event), true,
                                                        rows, std::nullopt, {}))
                                    found.push_back({std::move(*choice), std::nullopt, std::nullopt, std::nullopt});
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
            const auto landing = first_descent(trace, lower.face.plane.value);
            if (!landing) continue;
            bool reachable = false;
            for (const Support* b : lower.members)
                if (interaction_allowed(context, solids.at(*b->solid_index), *landing, label(b->id, "lower landing"),
                                        jumping)) {
                    reachable = true;
                    break;
                }
            if (!reachable) continue;
            const std::vector<Box>& lower_boxes = lower.face.boxes;
            if (context.state.on_ground && !jumping && lower.face.plane.value < y0 &&
                !walk_off_allowed(context, lower_boxes, label(lower.name, "lower landing")))
                continue;
            const Num& y = trace.position[*landing];
            for (const auto& [lower_rows, lower_regions] :
                 top_choices(context, lower.face, lower.name, *landing, "case:lower_landing", jumping))
                flight_cases(context, jumping, faces, lower, lower_boxes, lower_rows, lower_regions, *landing, y, out);
        }
    }
    return out;
}

std::vector<MovementChoice> ceiling_choices(const GenerationContext& context) {  // open_ceiling_choices
    std::vector<MovementChoice> out;
    const Scene& scene = context_scene(context);
    if (!scene.ceiling_hits.value_or(true)) return out;
    std::map<std::int64_t, std::string> names;  // {solidIndex: id}: the last block on a solid names it
    std::map<std::int64_t, const Support*> blocks;
    for (const Support& b : scene.blocks) {
        names[*b.solid_index] = b.id;
        blocks[*b.solid_index] = &b;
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
        if (!candidate_option(context, option, CandidateSolids::ceiling_solids)) continue;
        const double plane = option.plane.value;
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
            ContactEvent event = contact_event(*reached, Axis::y, 1, *hit, ContactRole::ceiling, owner);
            ChoiceParts parts;
            VerticalContact contact;
            contact.state = *hit + 1;
            contact.plane = option.plane;
            contact.direction = 1;
            parts.vertical = {contact};
            parts.region_choices = region_choices(context, event, owner);
            parts.finite = {std::move(event)};
            if (auto choice = event_choice(context, MovementType::ceiling, context.state, *hit + 1, jumping,
                                           std::move(parts)))
                out.push_back(std::move(*choice));
        }
    }
    if (!context.state.on_ground) return out;
    // grind_options(context, feet, allowed)
    const Num feet = context.state.position;
    for (const auto& underside : undersides) {
        context.budget();
        if (!candidate_option(context, underside, CandidateSolids::ceiling_solids)) continue;
        const Num clearance = sub(underside.plane, feet);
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
        const Region bounding = bounding_region(option->regions);
        std::vector<ConstraintRow> under = finite_rows(1, bounding, 1);
        for (auto& r : under) r.name = "case:finite";
        std::vector<RegionChoice> regions;
        if (option->regions.size() > 1 && context.region_items) {
            RegionChoice choice{1, owner, option->surface, {}};
            for (const auto& region : option->regions) {
                std::vector<ConstraintRow> rows = finite_rows(1, region, 0, 1);
                for (auto& r : rows) r.name = "case:finite";
                choice.options.push_back(std::move(rows));
            }
            regions.push_back(std::move(choice));
        }
        std::set<std::tuple<Axis, std::int64_t, double>> sides;
        for (auto index : option->members) {
            const Box& box = scene.collision_scene->solids.at(index);
            for (Axis axis : {Axis::x, Axis::z})
                for (std::int64_t sign : {-1, 1}) {
                    if (!exposed_side(context, *blocks.at(index), axis, sign, option->plane.value) ||
                        entry_backward(context, axis, sign, bounding, label(owner, "grind")))
                        continue;
                    const ConstraintRow row = outside_row(box, axis, sign, 0, "grind:outside");
                    if (!sides.insert({axis, sign, row.rhs.value}).second) continue;
                    CaseEvent event = case_event(MovementCase::grind, 0, feet, option->boxes,
                                                 {{"beforeJump", 0}, {"jump", 1}});
                    event.clearance = clearance;
                    if (auto choice = named(context, MovementType::ceiling, std::move(event), true,
                                            concat({row}, under), std::nullopt, regions))
                        out.push_back(std::move(*choice));
                }
        }
    }
    return out;
}

}  // namespace

GenerationScene::GenerationScene(Scene scene_value)
    : scene(std::move(scene_value)),
      geometry(scene.collision_scene.value().solids),
      top_faces(scene_contact_options(scene, geometry, 1, 1)),
      owners(solid_owners(scene)) {}

namespace {

const GenerationScene& own_scene(const GenerationContext& context) {
    if (!context.scene) fail("The generator context has no scene");
    return *context.scene;
}

}  // namespace

const Scene& context_scene(const GenerationContext& context) {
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

std::vector<MovementChoice> generate_choices(MovementType kind, const GenerationContext& context) {
    if (kind == MovementType::normal) return normal_choices(context);
    if (kind == MovementType::stepping) return stepping_choices(context);
    if (kind == MovementType::ceiling) return ceiling_choices(context);
    fail("Unsupported movement generator: " + std::string(codec::enum_name(kind)));
}

}  // namespace pkc
