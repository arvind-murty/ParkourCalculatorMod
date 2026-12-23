// The open generators (normal, stepping and ceiling choices) and generate_choices.
#include "pkc/movement/generation.hpp"

#include <algorithm>
#include <cmath>
#include <map>
#include <optional>
#include <set>

#include "../schema.hpp"
#include "../program_records.hpp"
#include "pkc/canonical.hpp"
#include "pkc/constraints/contacts.hpp"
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
                                    std::optional<std::string> support, std::vector<ContactEvent> finite = {},
                                    std::optional<VerticalContact> landing = std::nullopt) {
    return named_choice(context, kind, context.state, std::move(event), jumping, rows, std::move(finite),
                        std::move(support), std::move(landing));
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
// face, once per way off it it can leave by (that way's rows, at the move's first state); a move with no launch face,
// or no walk-off, is one variant without rows; none when no way can be left by.
std::vector<Rows> walk_off_variants(const GenerationContext& context, bool jumping, double plane, const Region& landing,
                                    const GateLabel& gate_label) {
    if (!context.state.on_ground || jumping || plane >= context.state.position) return {Rows{}};
    const std::optional<std::vector<Rows>> ways = walk_off_sides(context, landing, gate_label);
    if (!ways) return {Rows{}};
    std::vector<Rows> out = *ways;
    for (Rows& rows : out)
        for (ConstraintRow& row : rows) {
            *row.t1 -= context.program->profile.duration;
            row.part = RowPart::variant;
        }
    return out;
}

// A run tick's rectangles: a no-jump landing on the top the player stands on (the program's terminal support, at its
// height) keeps the rectangle the program last held the player in there, a landing's or a case's position after; before
// either, on the start face, each rectangle holding the start point. None for every other
// landing, which offers each reachable rectangle. An interim until transfer-first generation places runs (owner,
// 2026-12-20: "we will deal with it in checkpoint 5. we will do (b) as an interim").
std::optional<std::vector<Region>> run_rectangles(const GenerationContext& context, bool jumping, const Face& face) {
    if (jumping || !context.state.on_ground || context.program->terminal_support != face.name ||
        std::fabs(face.plane - context.state.position) >= 1e-7)
        return std::nullopt;
    const Profile& profile = context.program->profile;
    std::optional<std::pair<std::int64_t, Region>> last;  // the latest state holding the player on the face
    const auto held = [&](std::int64_t state, const std::optional<Region>& rectangle) {
        if (rectangle && (!last || state >= last->first)) last = {{state, *rectangle}};
    };
    for (const ContactEvent& e : profile.contact_events)
        if (e.axis == Axis::y && e.direction == -1 && e.face == face.name)
            held(contact_region_offset(e), contact_rectangle(profile.position_constraints, profile.case_events, e));
    for (const CaseEvent& e : profile.case_events) {
        const Stepping s = stepping(e);
        if (s.after == After::top && s.face == face.name)
            held(s.state, named_rectangle(profile.position_constraints, s.state, region_rows(After::top)));
    }
    if (last) return std::vector<Region>{last->second};
    const SceneGeometry& geometry = context_geometry(context);
    const Scene& scene = context_scene(context);
    if (geometry.start_face(scene).name != face.name) return std::nullopt;
    const double x = scene.initial.position[0], z = scene.initial.position[2];
    std::vector<Region> holding;
    for (const Region& r : face.regions)
        if (r[0] <= x && x <= r[2] && r[1] <= z && z <= r[3]) holding.push_back(r);
    return holding;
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
            const std::optional<std::vector<Region>> run = run_rectangles(context, jumping, face);
            // Each reachable rectangle is its own choice, its rows holding the player there at the landing's state.
            for (const ReachedOption& option :
                 reachable_option(context, face, *t, jumping, label(name, "landing"), judged)) {
                if (run && std::find(run->begin(), run->end(), option.rectangle) == run->end()) continue;
                const ContactEvent event = contact_event(face, Axis::y, -1, *t, ContactRole::landing);
                for (Rows& sides :
                     walk_off_variants(context, jumping, face.plane, option.rectangle, label(name, "landing"))) {
                    ChoiceParts parts;
                    VerticalContact landing;
                    landing.state = *t + 1;
                    landing.direction = -1;
                    landing.plane = face.plane;
                    parts.vertical = {landing};
                    parts.finite = {event};
                    parts.constraints = concat(
                        with_part(finite_rows(1, option.rectangle, contact_region_offset(event)), RowPart::variant),
                        sides);
                    parts.support = name;
                    parts.landing_phase = LandingPhase::pre;
                    // The rectangle and the ways off each reach (reachable_option, walk_off_variants), and together.
                    if (auto choice = event_choice(context, MovementType::normal, context.state, *t + 1, jumping,
                                                   std::move(parts));
                        choice && choice_reachable(context, *choice, jumping, label(name, "landing"))) {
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

// The entries into `rectangle` (one of `face`'s regions) from off the face: per way off it (ways_off) sharing with the
// rectangle an edge whose side is exposed at feet height `y`, the way's rows at `state` named `name`, the shared edge's
// row first (the side entered, which side_variants reads). The edge and the rectangle are chosen together (user): a
// way and a rectangle sharing no edge are no entry. A rectangle shares at most one edge line with a way (it is convex).
std::vector<Rows> entries(const Face& face, const Region& rectangle, double y, std::int64_t state,
                          const std::string& name) {
    std::vector<Rows> out;
    for (const FaceSide& way : ways_off(face))
        for (const Edge* e : touched_edges(face, way.region)) {
            if (e->axis == 1 || !exposed(face, *e, y)) continue;
            const std::size_t k = e->axis == 0 ? 0 : 1, along = 1 - k;
            // The rectangle's side facing the edge's way lies on the edge's line, and the three overlap along it.
            if (std::fabs(rectangle[e->sign > 0 ? k + 2 : k] - e->coordinate) > kEdgeTolerance) continue;
            const double lo = std::max({e->lo, way.region[along], rectangle[along]}),
                         hi = std::min({e->hi, way.region[along + 2], rectangle[along + 2]});
            if (hi - lo <= kEdgeTolerance) continue;
            Rows rows = with_part(way_rows(way, state, name), RowPart::variant);
            const ConstraintMode mode = k == 0 ? ConstraintMode::x : ConstraintMode::z;
            const Comparison cmp = e->sign > 0 ? Comparison::greater_equal : Comparison::less_equal;
            std::stable_partition(rows.begin(), rows.end(),
                                  [&](const ConstraintRow& r) { return r.mode == mode && r.cmp == cmp; });
            out.push_back(std::move(rows));
            break;
        }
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

// The flight cases landing on `rectangle` of `lower` (reachable alone at `landing`) and rising onto `faces`, each with
// `walk_off`, the rows of the walk-off's way off its launch face (none when it is no walk-off or has no launch face).
void flight_cases(const GenerationContext& context, bool jumping, const std::vector<const Face*>& faces,
                  const Face& lower, const Region& rectangle, std::int64_t landing, double y, const Rows& walk_off,
                  std::vector<MovementChoice>& out) {
    // The rows holding the player on the lower rectangle on the landing tick.
    const Rows lower_part = with_part(rectangle_rows(rectangle, landing, kLandingRows), RowPart::variant);
    // The walk-off's way and the lower rectangle's rows: the rows each case's sides share.
    const Rows lower_rows = concat(walk_off, lower_part);
    // R7: each option below meets the lower rectangle on the landing tick, its reach checked with lower_part; the built
    // move, with the walk-off side's row, must reach together.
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
                    !context.gate || named(context, MovementType::stepping, event, jumping, rows, support);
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
            for (const auto& [top, top_backward, top_measures] :
                 after_choices(context, event_of(MovementCase::blip, higher.plane), jumping)) {
                // On the lower landing the player keeps clear of the higher face, in one of its ways into this top
                // rectangle; a hit on it before the blip is a wall hit followed by a blip. The ways whose rows reach
                // are named.
                std::vector<Rows> options;
                for (Rows& rows : entries(higher, rows_region(top), y, landing, "blip:wall_avoid"))
                    if (rows_reachable(context, concat(concat(lower_part, rows), top), jumping,
                                       label(name, MovementCase::blip)))
                        options.push_back(std::move(rows));
                if (options.empty() ||
                    !shared_choice_valid(event_of(MovementCase::blip, higher.plane), concat(lower_rows, top), name))
                    continue;
                for (const Rows& rows : options) {
                    if (!made.insert({MovementCase::blip, concat(rows, top)}).second) continue;
                    if (auto choice = named(context, MovementType::stepping, event_of(MovementCase::blip, higher.plane),
                                            jumping, concat(concat(lower_rows, rows), top), name);
                        choice && choice_reachable(context, *choice, jumping, label(name, MovementCase::blip))) {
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
            // Each option: its rows (its entry's first), position after's verdict and measures, and the rows the sides
            // of its move share (a blip-up's sides share its top; a corner case's corners are the sides of one move).
            struct Option {
                TopChoice choice;
                Rows shared;
            };
            std::vector<Option> options;
            if (c == MovementCase::blip_up) {
                for (const TopChoice& top : tops)
                    for (const Rows& entry : entries(higher, rows_region(top.rows), y, landing, "blip_up:outside"))
                        options.push_back({{concat(entry, top.rows), top.backward, top.measures},
                                           concat(lower_rows, top.rows)});
            } else {
                for (std::int64_t xdir : {-1, 1})
                    for (std::int64_t zdir : {-1, 1})
                        for (const Corner& corner : convex_corners(higher, xdir, zdir, y)) {
                            if (context.observe_corner_rows) context.observe_corner_rows();
                            // The X edge's row first.
                            Rows rows = with_part(corner_rows(corner, landing, landing + 1, xdir), RowPart::variant);
                            TopChoice after = corner_after(context, shared, rows, jumping);
                            options.push_back(
                                {{std::move(rows), std::move(after.backward), std::move(after.measures)}, lower_rows});
                        }
            }
            // Each option's rows must reach, and a corner's crossing (its own check), on the lower rectangle.
            std::vector<Option> reached;
            for (Option& option : options) {
                const Rows rows = concat(lower_part, option.choice.rows);
                if (rows_reachable(context, rows, jumping, label(name, c)) &&
                    (c == MovementCase::blip_up ||
                     corner_crossing_reachable(context, rows, landing, jumping, label(name, c))))
                    reached.push_back(std::move(option));
            }
            if (reached.empty()) continue;
            bool any = false;
            for (const TopChoice& top : tops)
                if (shared_choice_valid(shared, concat(lower_rows, top.rows), std::nullopt)) {
                    any = true;
                    break;
                }
            if (!any) continue;
            for (const Option& option : reached) {
                const auto& [constraint, backward, measures] = option.choice;
                if (!made.insert({c, constraint}).second) continue;
                if (auto choice = named(context, MovementType::stepping, event_of(c, y), jumping,
                                        concat(lower_rows, constraint), std::nullopt);
                    choice && choice_reachable(context, *choice, jumping, label(name, c))) {
                    choice->backward = measures;
                    choice->backward_verdict = backward;
                    found.push_back({std::move(*choice), option.shared, c, constraint.front()});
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
                const CaseEvent event = case_event(c, 0, face.plane, name,
                                                   {{jumping ? "beforeJump" : "beforeStep", 0},
                                                    {jumping ? "jump" : "hit", 1}});
                // Each top rectangle the move can land on, with its take-off's ways out from under every low ceiling
                // toward that rectangle. Neither depends on the entry edge.
                const std::vector<TopChoice> tops = after_choices(context, event, jumping);
                std::vector<std::vector<Rows>> clearances;
                for (const TopChoice& top : tops)
                    clearances.push_back(ceiling_clearances(context, y0, face.plane, jumping, rows_region(top.rows)));
                // A slab boost's jump tick ends at the top's height with its rise spent (vertical.cpp), so the one air
                // tick after it lands on the top: one move ending grounded there. Its landing tick is the jump tick,
                // where the case's own rows already hold it over the top: the landing and the position after are one
                // interaction, split by the position after's rectangles, and the landing contact adds no reach check
                // or rows. A normal step ends grounded on its own tick.
                std::optional<VerticalContact> lands;
                if (jumping) {
                    lands.emplace();
                    lands->state = 2;
                    lands->direction = -1;
                    lands->plane = face.plane;
                }
                // Each top rectangle with each way into it (entries), and each take-off clearance toward it.
                for (std::size_t t = 0; t < tops.size(); ++t) {
                    const auto& [top, top_backward, top_measures] = tops[t];
                    for (const Rows& entry : entries(face, rows_region(top), y0, 0, "case:outside"))
                        for (const auto& clear : clearances[t]) {
                            const auto rows = concat(concat(entry, clear), top);
                            if (!made.insert({c, rows}).second || !rows_reachable(context, rows, jumping, label(name, c)))
                                continue;
                            std::vector<ContactEvent> finite;
                            if (lands) finite.push_back(contact_event(face, Axis::y, -1, 1, ContactRole::landing));
                            if (auto choice = named(context, MovementType::stepping, event, jumping, rows, name,
                                                    std::move(finite), lands);
                                choice && choice_reachable(context, *choice, jumping, label(name, c))) {
                                choice->backward = top_measures;
                                choice->backward_verdict = top_backward;
                                found.push_back({std::move(*choice), concat(clear, top), c, rows[0]});
                            }
                        }
                }
            }
            if (enabled(context, MovementCase::corner_jump_cancel) && f32(.42) < rise && rise <= f32(.6)) {
                const GateLabel reach_label = label(name, MovementCase::corner_jump_cancel);
                CaseEvent corner_event = case_event(MovementCase::corner_jump_cancel, 0, context.state.position, name,
                                                    {{"beforeJump", 0}, {"jump", 1}});
                corner_event.higher_height = face.plane;
                // Its position after (past the corner, beside the Z edge's run), its open side closed by the reach there.
                const std::optional<SpaceBox> after_reach =
                    approach_state(context, stepping(corner_event).state, true);
                for (std::int64_t xdir : {-1, 1})
                    for (std::int64_t zdir : {-1, 1}) {
                        // corner_rows enter across the X side facing -xdir; the Z side is only passed. The move ends
                        // in the air after its jump tick, so it needs nothing under that tick: its landing is the next
                        // move's.
                        for (const Corner& corner : convex_corners(face, xdir, zdir, y0)) {
                            const Rows entry = with_part(corner_rows(corner, 0, 1, xdir), RowPart::variant);
                            const Rows past = after_rows(corner_event, entry);
                            // Its zero rise is the step's, so a low ceiling over the take-off stops it as it stops a
                            // slab boost: its take-off keeps out from under each, toward the position after.
                            const auto clearances =
                                ceiling_clearances(context, y0, face.plane, true,
                                                   after_reach ? rows_region(past, *after_reach) : rows_region(past));
                            for (const auto& clear : clearances) {
                                if (context.observe_corner_rows) context.observe_corner_rows();
                                const auto rows = concat(entry, clear);
                                // The rows must reach, and the corner's crossing (its own check).
                                if (!made.insert({MovementCase::corner_jump_cancel, rows}).second ||
                                    !rows_reachable(context, rows, true, reach_label) ||
                                    !corner_crossing_reachable(context, rows, 0, true, reach_label))
                                    continue;
                                CaseEvent event = corner_event;
                                TopChoice after = corner_after(context, event, rows, true);
                                if (auto choice = named(context, MovementType::stepping, std::move(event), true,
                                                        rows, std::nullopt);
                                    choice && choice_reachable(context, *choice, true, reach_label)) {
                                    choice->backward = std::move(after.measures);
                                    choice->backward_verdict = std::move(after.backward);
                                    // The corners are the sides of one move; the X edge's row is the entry.
                                    found.push_back(
                                        {std::move(*choice), clear, MovementCase::corner_jump_cancel, rows[0]});
                                }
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
            const double y = trace.position[*landing];
            // Each reachable lower rectangle is its own landing, with the walk-off onto it. The lower landing is not
            // judged: the landing rules read where a flight case ends, its position after.
            for (const ReachedOption& part :
                 reachable_option(context, lower, *landing, jumping, label(lower.name, "lower landing")))
                for (const Rows& walk_off : walk_off_variants(context, jumping, lower.plane, part.rectangle,
                                                              label(lower.name, "lower landing")))
                    flight_cases(context, jumping, step_candidates(context, lower), lower, part.rectangle, *landing,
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
            // Each reachable rectangle is its own hit; R1 and R3 judge each: an underside is never the launch face or
            // the anchor.
            for (ReachedOption& reached :
                 reachable_option(context, option, *hit, jumping, label(owner, "ceiling"), true)) {
                ContactEvent event = contact_event(option, Axis::y, 1, *hit, ContactRole::ceiling);
                ChoiceParts parts;
                VerticalContact contact;
                contact.state = *hit + 1;
                contact.plane = option.plane;
                contact.direction = 1;
                parts.vertical = {contact};
                parts.constraints =
                    with_part(finite_rows(1, reached.rectangle, contact_region_offset(event)), RowPart::variant);
                parts.finite = {std::move(event)};
                if (auto choice = event_choice(context, MovementType::ceiling, context.state, *hit + 1, jumping,
                                               std::move(parts));
                    choice && choice_reachable(context, *choice, jumping, label(owner, "ceiling"))) {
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
        // Each underside rectangle with each way into it from outside (entries; a way is one per side plane).
        for (const TopChoice& part : after_choices(context, event, true))
            for (const Rows& entry : entries(underside, rows_region(part.rows), underside.plane, 0, "grind:outside")) {
                const Rows rows = concat(entry, part.rows);
                if (!rows_reachable(context, rows, true, label(owner, "grind"))) continue;
                if (auto choice = named(context, MovementType::ceiling, event, true, rows, std::nullopt);
                    choice && choice_reachable(context, *choice, true, label(owner, "grind"))) {
                    choice->backward = part.measures;
                    choice->backward_verdict = part.backward;
                    found.push_back({std::move(*choice), part.rows, MovementCase::grind, entry[0]});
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
