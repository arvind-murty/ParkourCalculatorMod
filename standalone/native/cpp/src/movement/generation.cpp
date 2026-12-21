// The open generators (normal, stepping and ceiling choices) and generate_choices.
#include "pkc/movement/generation.hpp"

#include <algorithm>
#include <map>
#include <optional>
#include <set>

#include "../schema.hpp"
#include "../program_records.hpp"
#include "pkc/canonical.hpp"
#include "pkc/heuristics/backward.hpp"
#include "pkc/heuristics/sides.hpp"
#include "pkc/heuristics/stepping.hpp"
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
                                    std::optional<std::string> support, const std::vector<RegionChoice>& regions,
                                    std::vector<ContactEvent> finite = {},
                                    std::optional<VerticalContact> landing = std::nullopt) {
    return named_choice(context, kind, context.state, std::move(event), jumping, rows, std::move(finite),
                        std::move(support), regions, std::move(landing));
}

// A case event at `input` on `plane` against `face`, with its anchors.
CaseEvent case_event(MovementCase movement_case, std::int64_t input, double plane, const std::string& face,
                     Anchors anchors) {
    CaseEvent event;
    event.movement_case = movement_case;
    event.input = input;
    event.plane = plane;
    event.face = face;
    event.anchors = std::move(anchors);
    return event;
}

using Rows = std::vector<ConstraintRow>;

template <class T>
std::vector<T> concat(std::vector<T> a, const std::vector<T>& b) {
    a.insert(a.end(), b.begin(), b.end());
    return a;
}

bool enabled(const GenerationContext& context, MovementCase c) { return !context.cases || context.cases->count(c); }

// The rows of each variant of a move onto `plane`: a no-jump move from the ground onto a lower face walks off its launch
// face, once per side it can leave by (that side's row, at the move's first state); a move with no side analysis, or
// no walk-off, is one variant without rows; none when no side can be left by.
std::vector<Rows> walk_off_variants(const GenerationContext& context, bool jumping, double plane,
                                    const std::vector<Region>& landing_regions, const GateLabel& gate_label) {
    if (!context.state.on_ground || jumping || plane >= context.state.position) return {Rows{}};
    const std::optional<Rows> sides = walk_off_sides(context, landing_regions, gate_label);
    if (!sides) return {Rows{}};
    std::vector<Rows> out;
    for (ConstraintRow row : *sides) {
        *row.t1 -= context.program->profile.duration;
        out.push_back({std::move(row)});
    }
    return out;
}

std::vector<MovementChoice> normal_choices(const GenerationContext& context) {
    std::vector<MovementChoice> out;
    for (const auto& [jumping, trace] : choice_approaches(context)) {
        for (const Face* listed : candidate_faces(context, landing_kind(context, jumping))) {
            context.budget();
            const Face& face = *listed;
            const std::string& name = face.name;
            if (!context.feet_allowed(name)) continue;
            const auto t = first_descent(trace, face.plane);
            if (!t) continue;
            // The backward rules skip a landing back on the launch face (hops on it are the take-off search's) and one
            // on the target's face, which reaches the anchor wherever its reachable part lies.
            const bool judged = !(context.launch && context.launch->face == name) &&
                                !(context.forward && context.forward->target_face == name);
            for (const ReachedOption& option :
                 reachable_option(context, face, *t, jumping, label(name, "landing"), judged)) {
                const ContactEvent event = contact_event(option.face, Axis::y, -1, *t, ContactRole::landing);
                for (Rows& sides :
                     walk_off_variants(context, jumping, face.plane, event.regions.value(), label(name, "landing"))) {
                    ChoiceParts parts;
                    VerticalContact landing;
                    landing.state = *t + 1;
                    landing.direction = -1;
                    landing.plane = face.plane;
                    parts.vertical = {landing};
                    parts.region_choices = region_choices(context, event);
                    parts.finite = {event};
                    parts.constraints = std::move(sides);
                    parts.support = name;
                    parts.landing_phase = LandingPhase::pre;
                    if (auto choice = event_choice(context, MovementType::normal, context.state, *t + 1, jumping,
                                                   std::move(parts))) {
                        choice->backward = option.measures;
                        choice->backward_verdict = option.backward;
                        out.push_back(std::move(*choice));
                    }
                }
            }
        }
    }
    return out;
}

// The edges of `face` facing (axis, sign) with a side exposed at feet height `y`.
std::vector<Edge> exposed_edges(const Face& face, Axis axis, std::int64_t sign, double y) {
    std::vector<Edge> out;
    for (const Edge& e : face.edges)
        if (e.axis == (axis == Axis::x ? 0 : 2) && e.sign == sign && exposed(face, e, y)) out.push_back(e);
    return out;
}

// The outside rows of every horizontal edge of `face`, exposed or not: the sides a decision point can face (O12).
Rows edge_rows(const Face& face) {
    Rows out;
    for (const Edge& e : face.edges)
        if (e.axis != 1) out.push_back(outside_row(e, 0));
    return out;
}

// The side an entry row crosses.
AxisSide entered_side(const ConstraintRow& row) {
    return axis_side(row.mode == ConstraintMode::x ? Axis::x : Axis::z, row.cmp == Comparison::less_equal ? -1 : 1);
}

// A stepping choice with its case, the rows its sides share (the move) and the side's own entry row.
struct Found {
    MovementChoice choice;
    Rows shared;
    MovementCase move_case;
    ConstraintRow row;
};

// side_variants (O12): each side's role at the decision point (heuristics/sides). A backward side becomes a backward
// variant (O10, held until its decision is exhausted). A move with more than one side and a forward one among them has
// its forward sides tagged forward and the others held: the frontier holds those until a forward is tight or fails. A
// move without a generated forward side is not tagged, so its held sides go out at once. A choice already backward (its
// position after) is held as such, never as a side. A side hit the decision's witness deferred
// (context.deferred_side) on one of `edged`'s edges is the sole faced side.
void side_variants(const GenerationContext& context, std::vector<Found>& found, const Face& edged,
                   std::vector<MovementChoice>& out) {
    if (context.decision_point) {
        const std::string& face = edged.name;
        const std::vector<double>& point = *context.decision_point;
        const std::set<Move>* allowed = context.forward ? &context.forward->allowed : nullptr;
        const Rows edges = edge_rows(edged);
        Rows hit;
        if (context.deferred_side)
            for (const Edge& e : edged.edges)
                if (e.axis != 1 && std::any_of(e.sides.begin(), e.sides.end(), [&](const Face* side) {
                        return side->name == *context.deferred_side;
                    }))
                    hit.push_back(outside_row(e, 0));
        std::map<std::pair<MovementCase, Rows>, std::vector<std::pair<Found*, bool>>> moves;  // each side, forward?
        for (Found& f : found) {
            if (f.choice.backward_verdict) continue;
            const SideRole role = side_role(f.row, edges, point, allowed, hit);
            if (role == SideRole::behind || role == SideRole::against_guide) {
                f.choice.backward_verdict =
                    BackwardVerdict{role == SideRole::behind ? BackwardReason::side_behind
                                                             : BackwardReason::entry_against_guide,
                                    entered_side(f.row), std::nullopt, std::nullopt, std::nullopt};
                continue;
            }
            moves[{f.move_case, f.shared}].emplace_back(&f, role == SideRole::forward);
        }
        for (const auto& [move, sides] : moves) {
            if (sides.size() < 2 ||
                std::none_of(sides.begin(), sides.end(), [](const auto& side) { return side.second; }))
                continue;
            const std::string key = digest(array({codec::encode(move.first), to_value(move.second)})).substr(0, 16);
            for (const auto& [f, forward] : sides)
                f->choice.side_variant = SideVariant{key, forward, f->row, move.first, face, entered_side(f->row)};
        }
    }
    for (Found& f : found) out.push_back(std::move(f.choice));
}

// The flight cases landing on `rectangles` of `lower` (those reachable alone at `landing`) and rising onto `faces`, each
// with `walk_off`, the side row of the walk-off onto `lower` (none when it is no walk-off or has no side analysis).
void flight_cases(const GenerationContext& context, bool jumping, const std::vector<const Face*>& faces,
                  const Face& lower, const std::vector<Region>& rectangles, std::int64_t landing, double y,
                  const Rows& walk_off, std::vector<MovementChoice>& out) {
    // The walk-off's side and the rectangles' bounding rows: the rows each case's sides share.
    const Rows lower_rows = concat(walk_off, top_choice(context, lower, rectangles, landing, kLandingRows).rows);
    // R7: each option meets each lower rectangle on the landing tick, with its rows there. It keeps the rectangles its
    // checks pass with (the rows holding the player on them, and the choice among them), and without any it goes.
    auto kept = [&](const auto& passes) -> std::optional<TopChoice> {
        std::vector<Region> in;
        for (const Region& r : rectangles)
            if (passes(top_choice(context, lower, {r}, landing, kLandingRows).rows)) in.push_back(r);
        if (in.empty()) return std::nullopt;
        return top_choice(context, lower, in, landing, kLandingRows);
    };
    for (const Face* listed : faces) {
        const Face& higher = *listed;  // named references, not structured bindings: the lambdas below capture them
        const std::string& name = higher.name;
        if (higher.plane <= lower.plane || !context.feet_allowed(name)) continue;
        std::set<std::pair<MovementCase, Rows>> made;
        std::vector<Found> found;
        std::map<std::pair<MovementCase, Rows>, bool> shared_validity;
        // Whether the case's shared rows name a choice. Reachability is left to each child's screen: its full program
        // has more rows, so it rejects whatever the shared rows would.
        auto shared_choice_valid = [&](const CaseEvent& event, const std::vector<ConstraintRow>& rows,
                                       std::optional<std::string> support) {
            const std::pair<MovementCase, Rows> key{event.movement_case, rows};
            auto cached = shared_validity.find(key);
            if (cached == shared_validity.end()) {
                const bool valid =  // no gate: no check
                    !context.gate || named(context, MovementType::stepping, event, jumping, rows, support, {});
                cached = shared_validity.emplace(key, valid).first;
            }
            return cached->second;
        };
        auto event_of = [&](MovementCase c, double plane) {
            CaseEvent event = case_event(c, landing, plane, name, {{"landing", landing}, {"grounded", landing + 1}});
            event.lower_height = lower.plane;
            event.higher_height = higher.plane;
            event.lower_face = lower.name;
            return event;
        };
        const double rise = higher.plane - y;
        if (enabled(context, MovementCase::blip) && 0 <= rise && rise <= f32(.6)) {
            for (const auto& [top, regions, top_backward, top_measures] :
                 after_choices(context, event_of(MovementCase::blip, higher.plane), jumping)) {
                // On the lower landing the player keeps clear of each exposed side of the higher face; a hit on it
                // before the blip is a wall hit followed by a blip. The sides whose rows reach are named, each on the
                // lower rectangles it reaches with.
                std::vector<std::pair<Rows, TopChoice>> options;
                const Rows& top_rows = top;  // a structured binding, which a lambda cannot capture
                for (Axis axis : {Axis::x, Axis::z})
                    for (std::int64_t sign : {-1, 1})
                        for (const Edge& edge : exposed_edges(higher, axis, sign, y)) {
                            Rows rows{outside_row(edge, landing, "blip:wall_avoid")};
                            if (std::optional<TopChoice> part = kept([&](const Rows& rectangle) {
                                    return rows_reachable(context, concat(concat(rectangle, rows), top_rows), jumping,
                                                          label(name, MovementCase::blip));
                                }))
                                options.emplace_back(std::move(rows), std::move(*part));
                        }
                if (options.empty() ||
                    !shared_choice_valid(event_of(MovementCase::blip, higher.plane), concat(lower_rows, top), name))
                    continue;
                for (const auto& [rows, part] : options) {
                    if (!made.insert({MovementCase::blip, concat(rows, top)}).second) continue;
                    if (auto choice = named(context, MovementType::stepping, event_of(MovementCase::blip, higher.plane),
                                            jumping, concat(concat(concat(walk_off, part.rows), rows), top), name,
                                            concat(part.regions, regions))) {
                        choice->backward = top_measures;
                        choice->backward_verdict = top_backward;
                        found.push_back({std::move(*choice), concat(lower_rows, top), MovementCase::blip, rows[0]});
                    }
                }
            }
        }
        // A corner blip (landing at most 0.6 below the higher top) and a corner blip-up (landing above it) keep the
        // landing height: the player ends beside the face, past its corner.
        for (const MovementCase c : {MovementCase::blip_up, MovementCase::corner_blip, MovementCase::corner_blip_up}) {
            const bool above = c == MovementCase::blip_up || c == MovementCase::corner_blip_up;
            if (!enabled(context, c) || !(above ? y > higher.plane : 0 <= rise && rise <= f32(.6))) continue;
            const CaseEvent shared = event_of(c, y);
            const std::vector<TopChoice> tops = after_choices(context, shared, jumping);
            // Each option's rows (its entry row first), region choices, position after's verdict and measures.
            std::vector<TopChoice> options;
            if (c == MovementCase::blip_up) {
                for (Axis axis : {Axis::x, Axis::z})
                    for (std::int64_t sign : {-1, 1})
                        for (const Edge& edge : exposed_edges(higher, axis, sign, y))
                            for (const TopChoice& top : tops)
                                options.push_back({concat({outside_row(edge, landing, "blip_up:outside")}, top.rows),
                                                   top.regions, top.backward, top.measures});
            } else {
                for (std::int64_t xdir : {-1, 1})
                    for (std::int64_t zdir : {-1, 1})
                        for (const Corner& corner : convex_corners(higher, xdir, zdir, y)) {
                            if (context.observe_corner_rows) context.observe_corner_rows();
                            Rows rows = corner_rows(corner, landing, landing + 1, xdir);  // the X edge's row first
                            TopChoice after = corner_after(context, shared, rows, jumping);
                            options.push_back({std::move(rows), {}, std::move(after.backward),
                                               std::move(after.measures)});
                        }
            }
            // Each option's rows must reach, and a corner's crossing (its own check), on the lower rectangles it keeps.
            std::vector<std::pair<TopChoice, TopChoice>> reached;  // each option and its lower part
            for (TopChoice& option : options)
                if (std::optional<TopChoice> part = kept([&](const Rows& rectangle) {
                        const Rows rows = concat(rectangle, option.rows);
                        return rows_reachable(context, rows, jumping, label(name, c)) &&
                               (c == MovementCase::blip_up ||
                                corner_crossing_reachable(context, rows, landing, jumping, label(name, c)));
                    }))
                    reached.emplace_back(std::move(option), std::move(*part));
            if (reached.empty()) continue;
            bool any = false;
            for (const TopChoice& top : tops)
                if (shared_choice_valid(shared, concat(lower_rows, top.rows), std::nullopt)) {
                    any = true;
                    break;
                }
            if (!any) continue;
            for (const auto& [option, part] : reached) {
                const auto& [constraint, regions, backward, measures] = option;
                if (!made.insert({c, constraint}).second) continue;
                if (auto choice = named(context, MovementType::stepping, event_of(c, y), jumping,
                                        concat(concat(walk_off, part.rows), constraint), std::nullopt,
                                        concat(part.regions, regions))) {
                    choice->backward = measures;
                    choice->backward_verdict = backward;
                    // A blip-up's sides share its top; a corner case's corners are the sides of one move.
                    const Rows shared_rows = c == MovementCase::blip_up
                                                 ? concat(lower_rows, Rows(constraint.begin() + 1, constraint.end()))
                                                 : lower_rows;
                    found.push_back({std::move(*choice), shared_rows, c, constraint.front()});
                }
            }
        }
        side_variants(context, found, higher, out);
    }
}

// The tops a step from `from` can rise onto: its step neighbours, screened as the launch face's table is (with a gate
// and a launch face); every top otherwise.
const std::vector<const Face*>& step_candidates(const GenerationContext& context, const Face& from) {
    return context.gate && context.launch ? from.step_neighbours : context_top_faces(context);
}

std::vector<MovementChoice> stepping_choices(const GenerationContext& context) {  // open_stepping_choices
    std::vector<MovementChoice> out;
    const double y0 = context.state.position;
    if (context.state.on_ground) {
        // Ground steps rise from the face the player stands on (or a pretend face over): the launch face, whose step
        // neighbours reach a step above a pretend face's feet too (less than a tick's fall above its plane).
        const std::vector<const Face*>& higher =
            context.launch ? step_candidates(context, context_geometry(context).face(context.launch->face))
                           : context_top_faces(context);
        for (const Face* listed : higher) {
            const Face& face = *listed;
            const std::string& name = face.name;
            if (!context.feet_allowed(name)) continue;
            const double rise = face.plane - y0;
            std::set<std::pair<MovementCase, Rows>> made;
            std::vector<Found> found;
            for (const auto& [c, jumping] :
                 {std::pair{MovementCase::normal_step, false}, {MovementCase::slab_boost, true}}) {
                if (!enabled(context, c) || !(0 < rise && rise <= f32(.6)) || (jumping && rise <= f32(.42)) ||
                    (!jumping && !context.run_tick_choices))
                    continue;
                const auto clearances = ceiling_clearances(context, y0, face.plane, jumping);
                const CaseEvent event = case_event(c, 0, face.plane, name,
                                                   {{jumping ? "beforeJump" : "beforeStep", 0},
                                                    {jumping ? "jump" : "hit", 1}});
                // A slab boost's jump tick ends at the top's height with its rise spent (vertical.cpp), so the one air
                // tick after it lands on the top: one move ending grounded there. Its landing tick is the jump tick,
                // where the case's own rows already hold it over the top, so the landing adds no reach check or
                // rectangle choice. A normal step ends grounded on its own tick.
                std::optional<VerticalContact> lands;
                if (jumping) {
                    lands.emplace();
                    lands->state = 2;
                    lands->direction = -1;
                    lands->plane = face.plane;
                }
                for (Axis axis : {Axis::x, Axis::z})
                    for (std::int64_t direction : {-1, 1})
                        for (const Edge& edge : exposed_edges(face, axis, -direction, y0))
                            for (const auto& [top, regions, top_backward, top_measures] :
                                 after_choices(context, event, jumping))
                                for (const auto& clear : clearances) {
                                    const auto rows = concat(concat({outside_row(edge, 0)}, clear), top);
                                    if (!made.insert({c, rows}).second ||
                                        !rows_reachable(context, rows, jumping, label(name, c)))
                                        continue;
                                    std::vector<ContactEvent> finite;
                                    if (lands) finite.push_back(contact_event(face, Axis::y, -1, 1, ContactRole::landing));
                                    if (auto choice = named(context, MovementType::stepping, event, jumping, rows, name,
                                                            regions, std::move(finite), lands)) {
                                        choice->backward = top_measures;
                                        choice->backward_verdict = top_backward;
                                        found.push_back({std::move(*choice), concat(clear, top), c, rows[0]});
                                    }
                                }
            }
            if (enabled(context, MovementCase::corner_jump_cancel) && f32(.42) < rise && rise <= f32(.6)) {
                const GateLabel reach_label = label(name, MovementCase::corner_jump_cancel);
                // Its zero rise is the step's, so a low ceiling over the take-off stops it as it stops a slab boost.
                const auto clearances = ceiling_clearances(context, y0, face.plane, true);
                for (std::int64_t xdir : {-1, 1})
                    for (std::int64_t zdir : {-1, 1}) {
                        // corner_rows enter across the X side facing -xdir; the Z side is only passed. The move ends
                        // in the air after its jump tick, so it needs nothing under that tick: its landing is the next
                        // move's.
                        for (const Corner& corner : convex_corners(face, xdir, zdir, y0))
                            for (const auto& clear : clearances) {
                                if (context.observe_corner_rows) context.observe_corner_rows();
                                const auto rows = concat(corner_rows(corner, 0, 1, xdir), clear);
                                // The rows must reach, and the corner's crossing (its own check).
                                if (!made.insert({MovementCase::corner_jump_cancel, rows}).second ||
                                    !rows_reachable(context, rows, true, reach_label) ||
                                    !corner_crossing_reachable(context, rows, 0, true, reach_label))
                                    continue;
                                CaseEvent event = case_event(MovementCase::corner_jump_cancel, 0,
                                                             context.state.position, name,
                                                             {{"beforeJump", 0}, {"jump", 1}});
                                event.higher_height = face.plane;
                                TopChoice after = corner_after(context, event, rows, true);
                                if (auto choice = named(context, MovementType::stepping, std::move(event), true,
                                                        rows, std::nullopt, {})) {
                                    choice->backward = std::move(after.measures);
                                    choice->backward_verdict = std::move(after.backward);
                                    // The corners are the sides of one move; the X edge's row is the entry.
                                    found.push_back(
                                        {std::move(*choice), clear, MovementCase::corner_jump_cancel, rows[0]});
                                }
                            }
                    }
            }
            side_variants(context, found, face, out);
        }
    }
    // Air steps land on a lower face of the launch face's table and rise onto one of its step neighbours.
    for (const auto& [jumping, trace] : choice_approaches(context)) {
        for (const Face* listed : candidate_faces(context, landing_kind(context, jumping))) {
            const Face& lower = *listed;
            context.budget();
            if (!context.feet_allowed(lower.name)) continue;
            const auto landing = first_descent(trace, lower.plane);
            if (!landing) continue;
            const std::vector<Rows> walk_offs =
                walk_off_variants(context, jumping, lower.plane, lower.regions, label(lower.name, "lower landing"));
            if (walk_offs.empty()) continue;
            const double y = trace.position[*landing];
            // The lower landing is not judged: the landing rules read where a flight case ends, its position after.
            for (const ReachedOption& part :
                 reachable_option(context, lower, *landing, jumping, label(lower.name, "lower landing")))
                for (const Rows& walk_off : walk_offs)
                    flight_cases(context, jumping, step_candidates(context, lower), lower, part.face.regions, *landing,
                                 y, walk_off, out);
        }
    }
    return out;
}

std::vector<MovementChoice> ceiling_choices(const GenerationContext& context) {  // open_ceiling_choices
    std::vector<MovementChoice> out;
    if (!context_scene(context).ceiling_hits.value_or(true)) return out;
    const std::vector<const Face*>& undersides = context_geometry(context).contact_faces(1, -1);
    for (const Face* listed : undersides) {
        const Face& option = *listed;
        context.budget();
        if (!candidate_option(context, option, FaceTableKind::ceiling)) continue;
        const double plane = option.plane;
        const std::string& owner = option.name;
        for (const auto& [jumping, trace] : choice_approaches(context)) {
            const std::optional<std::int64_t> hit = first_rise(trace, plane);
            if (!hit) continue;
            // R1 and R3 judge a ceiling hit's regions: an underside is never the launch face or the anchor.
            for (ReachedOption& reached :
                 reachable_option(context, option, *hit, jumping, label(owner, "ceiling"), true)) {
                ContactEvent event = contact_event(reached.face, Axis::y, 1, *hit, ContactRole::ceiling);
                ChoiceParts parts;
                VerticalContact contact;
                contact.state = *hit + 1;
                contact.plane = option.plane;
                contact.direction = 1;
                parts.vertical = {contact};
                parts.region_choices = region_choices(context, event);
                parts.finite = {std::move(event)};
                if (auto choice = event_choice(context, MovementType::ceiling, context.state, *hit + 1, jumping,
                                               std::move(parts))) {
                    choice->backward = std::move(reached.measures);
                    choice->backward_verdict = std::move(reached.backward);
                    out.push_back(std::move(*choice));
                }
            }
        }
    }
    if (!context.state.on_ground) return out;
    const double feet = context.state.position;
    for (const Face* listed : undersides) {
        const Face& underside = *listed;
        context.budget();
        if (!candidate_option(context, underside, FaceTableKind::ceiling)) continue;
        const double clearance = underside.plane - feet;
        const std::string& owner = underside.name;
        if (!(0 <= clearance && clearance < f32(.42))) continue;
        CaseEvent event = case_event(MovementCase::grind, 0, feet, owner, {{"beforeJump", 0}, {"jump", 1}});
        event.clearance = clearance;
        std::vector<Found> found;
        for (const TopChoice& part : after_choices(context, event, true)) {
            std::set<std::tuple<int, std::int64_t, double>> sides;
            for (Axis axis : {Axis::x, Axis::z})
                for (std::int64_t sign : {-1, 1})
                    for (const Edge& edge : exposed_edges(underside, axis, sign, underside.plane)) {
                        const ConstraintRow row = outside_row(edge, 0, "grind:outside");
                        const Rows rows = concat({row}, part.rows);
                        if (!sides.insert({edge.axis, edge.sign, row.rhs}).second ||
                            !rows_reachable(context, rows, true, label(owner, "grind")))
                            continue;
                        if (auto choice =
                                named(context, MovementType::ceiling, event, true, rows, std::nullopt, part.regions)) {
                            choice->backward = part.measures;
                            choice->backward_verdict = part.backward;
                            found.push_back({std::move(*choice), part.rows, MovementCase::grind, row});
                        }
                    }
        }
        // A player already under the ceiling faces none of its sides (the guide leg's exception, heuristics/sides),
        // unless the decision hit one and deferred it.
        side_variants(context, found, underside, out);
    }
    return out;
}

}  // namespace

GenerationScene::GenerationScene(Scene scene_value) : scene(std::move(scene_value)) {}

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
    return context.gate ? context.gate->geometry() : scene_geometry(own_scene(context).scene);
}
const std::vector<const Face*>& context_top_faces(const GenerationContext& context) {
    return context_geometry(context).contact_faces(1, 1);
}

std::vector<MovementChoice> generate_choices(MovementType kind, const GenerationContext& context) {
    if (kind != MovementType::normal && kind != MovementType::stepping && kind != MovementType::ceiling)
        fail("Unsupported movement generator: " + std::string(codec::enum_name(kind)));
    if (context.max_inputs < 1) return {};  // no input left: no move (the replays need one)
    if (kind == MovementType::normal) return normal_choices(context);
    if (kind == MovementType::stepping) return stepping_choices(context);
    return ceiling_choices(context);
}

}  // namespace pkc
