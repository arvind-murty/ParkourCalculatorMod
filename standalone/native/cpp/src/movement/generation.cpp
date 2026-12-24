// The open generators (normal, stepping and ceiling choices) and generate_choices.
#include "pkc/movement/generation.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <map>
#include <optional>
#include <set>
#include <tuple>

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
#include "pkc/movement/transfer_table.hpp"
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

// The launch's transfer table, which every choice from a grounded state is read from (a grounded state is a transfer's
// state 0, so its rows apply with no tick shift): the gate's, one per launch; without a gate (unit tests only), one
// built into `own` from the context's own scene.
const TransferTable& transfers(const GenerationContext& context, std::optional<TransferTable>& own) {
    if (context.gate) return context.gate->transfers(context.launch);
    return own.emplace(transfer_table(context_scene(context), context_geometry(context), *context.launch));
}

// The table's airborne start of `kind` with no `via` face (a jump, a walk-off), if listed.
const AirborneStart* via_none(const TransferTable& table, StartKind kind) {
    for (const AirborneStart& start : table.starts)
        if (start.kind == kind && !start.via) return &start;
    return nullptr;
}

// The last input a choice can end on: the approach replay's horizon (approaches).
std::int64_t input_limit(const GenerationContext& context) { return std::min<std::int64_t>(context.max_inputs, 200); }

// A variant's rows outside its crossing span: the rows the sides of its move share (side_variants).
Rows outside_crossing(const TransferVariant& variant) {
    Rows out(variant.rows.begin(), variant.rows.begin() + static_cast<std::ptrdiff_t>(variant.crossing_begin));
    out.insert(out.end(), variant.rows.begin() + static_cast<std::ptrdiff_t>(variant.crossing_end), variant.rows.end());
    return out;
}

// The walk-off checks of one generator call: each start variant's reach under a label asked once, and a walk-off's
// launch_support_not_left logged once per label and first rectangle (its rows).
struct StartChecks {
    std::map<std::tuple<bool, std::string, std::string, std::size_t>, bool> reached;
    std::set<std::tuple<std::string, std::string, Rows>> logged;
};

// The start variants (indices into `start.variants`) a transfer through `ending` takes: the drop rule over its landing
// groups, forward with side, each nearest the walk-off state's reach midpoint first (leave_sets' order), then backward;
// every variant of the first group whose rows the approach reaches, under `gate_label`. A start with no crossing (a
// jump, a pretend launch's walk-off) has its one variant as side. With a gate, the start position cannot walk off its
// face on the first tick (no gate: no arrival check), and a walk-off from a supported launch with no way taken logs
// launch_support_not_left at the walk-off state's reach, once per `first` (the rows of the rectangle `ending` is judged
// by).
std::vector<std::size_t> taken_starts(const GenerationContext& context, const AirborneStart& start,
                                      const EndingVariant& ending, const Rows& first, bool jumping,
                                      const GateLabel& gate_label, StartChecks& checks) {
    const bool walk_off = start.kind == StartKind::walk_off && context.launch->supported;
    std::vector<std::size_t> out;
    const Scene& scene = context_scene(context);
    if (!(walk_off && context.gate && context.program->profile.duration == 0 &&
          context.launch->face == context_geometry(context).start_face(scene).name)) {
        std::vector<Rect> regions;
        for (const TransferVariant& v : start.variants) regions.push_back(v.way ? v.way->region : Rect{});
        const std::optional<SpaceBox> reach = walk_off ? approach_state(context, 0, jumping) : std::nullopt;
        auto ordered = [&](const std::vector<std::size_t>& set) {
            if (!reach) return set;
            const std::array<double, 2> midpoint{(0. + reach->x[0] + reach->x[1]) / 2,
                                                 (0. + reach->z[0] + reach->z[1]) / 2};
            return nearest_first(regions, set, midpoint);
        };
        std::vector<std::vector<std::size_t>> groups;
        std::vector<std::size_t> ahead = ordered(ending.forward);
        for (std::size_t i : ordered(ending.side)) ahead.push_back(i);
        if (!ahead.empty()) groups.push_back(ahead);
        if (!ending.backward.empty()) groups.push_back(ordered(ending.backward));
        out = open_ways(groups, [&](std::size_t i) {
            const auto [it, asked] = checks.reached.try_emplace({jumping, gate_label.owner, gate_label.role, i}, false);
            if (asked) it->second = rows_reachable(context, start.variants[i].rows, jumping, gate_label);
            return it->second;
        });
    }
    if (out.empty() && walk_off && context.gate &&
        checks.logged.insert({gate_label.owner, gate_label.role, first}).second) {
        const std::int64_t cut = context.program->profile.duration;
        ReachVerdict proof;
        proof.ruled_out = true;
        proof.reason = ProofReason::launch_support_not_left;
        proof.tick = cut;
        proof.face = context.launch->face;
        context.gate->exclusions.push_back({gate_label.owner, gate_label.role, {context.frame_id},
                                            rows_region({}, approach_state(context, 0, false).value()), cut, proof});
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

// The landing on `face` at tick `t` with `rows` (a transfer's start rows before its ending's), when its rows reach
// together, judged by `option`.
void add_landing(const GenerationContext& context, const Face& face, std::int64_t t, bool jumping, Rows rows,
                 const ReachedOption& option, std::vector<MovementChoice>& out) {
    ChoiceParts parts;
    VerticalContact landing;
    landing.state = t + 1;
    landing.direction = -1;
    landing.plane = face.plane;
    parts.vertical = {landing};
    parts.finite = {contact_event(face, Axis::y, -1, t, ContactRole::landing)};
    parts.constraints = std::move(rows);
    parts.support = face.name;
    parts.landing_phase = LandingPhase::pre;
    if (auto choice = event_choice(context, MovementType::normal, context.state, t + 1, jumping, std::move(parts));
        choice && choice_reachable(context, *choice, jumping, label(face.name, "landing"))) {
        choice->backward = option.measures;
        choice->backward_verdict = option.backward;
        out.push_back(std::move(*choice));
    }
}

// The backward rules skip a landing back on the launch face (hops on it are the take-off search's) and one on the
// target's face, which reaches the anchor wherever its reachable part lies.
bool landing_judged(const GenerationContext& context, const std::string& face) {
    return !(context.launch && context.launch->face == face) &&
           !(context.forward && context.forward->target_face == face);
}

// The run tick: a no-jump landing on the supported launch face the player stands on. It is no transfer (the table
// lists none), so it keeps its own rows: each rectangle reachable on its landing tick, held to run_rectangles'. An
// interim until transfer-first generation places runs (checkpoint 5).
void run_tick(const GenerationContext& context, std::vector<MovementChoice>& out) {
    if (!context.launch->supported) return;
    const Face& face = context_geometry(context).face(context.launch->face);
    if (!context.feet_allowed(face.name) || !candidate_option(context, face, FaceTableKind::walk_off)) return;
    for (const auto& [jumping, trace] : choice_approaches(context)) {
        if (jumping) continue;
        context.budget();
        const auto t = first_descent(trace, face.plane);
        if (!t) continue;
        const std::optional<std::vector<Region>> run = run_rectangles(context, false, face);
        for (const ReachedOption& option : reachable_option(context, face, *t, false, label(face.name, "landing"))) {
            if (run && std::find(run->begin(), run->end(), option.rectangle) == run->end()) continue;
            const ContactEvent event = contact_event(face, Axis::y, -1, *t, ContactRole::landing);
            add_landing(context, face, *t, false,
                        with_part(finite_rows(1, option.rectangle, contact_region_offset(event)), RowPart::variant),
                        option, out);
        }
    }
}

// Landings from a grounded state: the jump's and the walk-off's land endings of the launch's transfer table, each
// ending variant (a rectangle) when the face may hold the feet, its landing is within the input limit, its rectangle
// reaches (and is judged), and with each start variant its landing groups take; then the run tick.
std::vector<MovementChoice> ground_landings(const GenerationContext& context) {
    std::vector<MovementChoice> out;
    std::optional<TransferTable> own;
    const TransferTable& table = transfers(context, own);
    StartChecks checks;
    for (const bool jumping : {true, false}) {  // the approaches' order
        if (!jumping && !context.run_tick_choices) continue;
        if (const AirborneStart* start = via_none(table, jumping ? StartKind::jump : StartKind::walk_off))
            for (const FlightEnding& ending : start->endings) {
                if (ending.kind != EndingKind::land) continue;
                context.budget();
                const Face& face = context_geometry(context).face(ending.target.face);
                if (!context.feet_allowed(face.name) || ending.airtime > input_limit(context)) continue;
                const std::int64_t t = ending.airtime - 1;  // the landing tick
                const GateLabel landing_label = label(face.name, "landing");
                for (const EndingVariant& variant : ending.variants) {
                    // Its rows are the rectangle's finite rows on the landing tick, so this is their reach.
                    const std::optional<ReachedOption> option = reachable_rectangle(
                        context, variant.judged.value(), t, jumping, landing_label, landing_judged(context, face.name));
                    if (!option) continue;
                    for (std::size_t i :
                         taken_starts(context, *start, variant, variant.rows, jumping, landing_label, checks))
                        add_landing(context, face, t, jumping, concat(start->variants[i].rows, variant.rows), *option,
                                    out);
                }
            }
        if (!jumping) run_tick(context, out);
    }
    return out;
}

// Landings from a mid-air state: each reachable rectangle of each face of the launch's table its approach descends
// onto, judged.
std::vector<MovementChoice> air_landings(const GenerationContext& context) {
    std::vector<MovementChoice> out;
    for (const auto& [jumping, trace] : choice_approaches(context)) {
        for (const Face* listed : candidate_faces(context, landing_kind(context, jumping))) {
            context.budget();
            const Face& face = *listed;
            if (!context.feet_allowed(face.name)) continue;
            const auto t = first_descent(trace, face.plane);
            if (!t) continue;
            // Each reachable rectangle is its own choice, its rows holding the player there at the landing's state.
            for (const ReachedOption& option : reachable_option(context, face, *t, jumping, label(face.name, "landing"),
                                                                landing_judged(context, face.name))) {
                const ContactEvent event = contact_event(face, Axis::y, -1, *t, ContactRole::landing);
                add_landing(context, face, *t, jumping,
                            with_part(finite_rows(1, option.rectangle, contact_region_offset(event)), RowPart::variant),
                            option, out);
            }
        }
    }
    return out;
}

std::vector<MovementChoice> normal_choices(const GenerationContext& context) {
    return context.state.on_ground ? ground_landings(context) : air_landings(context);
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

// One crossing the side release judges: its entry row (the row keeping the player outside the edge it crosses, or a
// corner's X edge's), the case crossing it and the face whose edge it is.
struct Crossing {
    ConstraintRow row;
    MovementCase move_case;
    const Face* face;
};

// A generated choice with the rows its sides share (the move, outside every judged crossing) and its judged crossings
// in the move's order (a grind's or corner jump cancel's first, then a blip-family ending's).
struct Found {
    MovementChoice choice;
    Rows shared;
    std::vector<Crossing> crossings;
};

// side_variants (O12): each judged crossing's role at the decision point (heuristics/sides), against its own face's
// edges and the decision's deferred side hit on them; the move's role from them (move_role). A backward move becomes a
// backward variant (O10, held until its decision is exhausted). A move with more than one side and a forward one among
// them has its forward sides tagged forward and the others held: the frontier holds those until a forward is tight on
// any of its crossings or fails. A move without a generated forward side is not tagged, so its held sides go out at
// once. A choice already backward (its position after) is held as such, never as a side.
void side_variants(const GenerationContext& context, std::vector<Found>& found, std::vector<MovementChoice>& out) {
    if (context.decision_point) {
        const std::vector<double>& point = *context.decision_point;
        const std::set<Move>* allowed = context.forward ? &context.forward->allowed : nullptr;
        // Each face's edges and deferred hit rows, built once.
        std::map<std::string, std::pair<Rows, Rows>> faces;
        auto edges_of = [&](const Face& edged) -> const std::pair<Rows, Rows>& {
            auto [it, added] = faces.try_emplace(edged.name);
            if (added) {
                it->second.first = edge_rows(edged);
                if (context.deferred_side)
                    for (const Edge& e : edged.edges)
                        if (e.axis != 1 && std::any_of(e.sides.begin(), e.sides.end(), [&](const Face* side) {
                                return side->name == *context.deferred_side;
                            }))
                            it->second.second.push_back(outside_row(e, 0));
            }
            return it->second;
        };
        // Each move (its crossings' cases and shared rows): each side, forward?
        std::map<std::pair<std::vector<MovementCase>, Rows>, std::vector<std::pair<Found*, bool>>> moves;
        for (Found& f : found) {
            if (f.choice.backward_verdict) continue;
            std::vector<SideRole> roles;
            std::vector<MovementCase> cases;
            for (const Crossing& c : f.crossings) {
                const auto& [edges, hit] = edges_of(*c.face);
                roles.push_back(side_role(c.row, edges, point, allowed, hit));
                cases.push_back(c.move_case);
            }
            const MoveRole role = move_role(roles);
            if (role.role == SideRole::behind || role.role == SideRole::against_guide) {
                f.choice.backward_verdict =
                    BackwardVerdict{role.role == SideRole::behind ? BackwardReason::side_behind
                                                                  : BackwardReason::entry_against_guide,
                                    entered_side(f.crossings.at(role.crossing).row), std::nullopt, std::nullopt,
                                    std::nullopt};
                continue;
            }
            moves[{cases, f.shared}].emplace_back(&f, role.role == SideRole::forward);
        }
        for (const auto& [move, sides] : moves) {
            if (sides.size() < 2 ||
                std::none_of(sides.begin(), sides.end(), [](const auto& side) { return side.second; }))
                continue;
            Array key_parts;
            for (const MovementCase c : move.first) key_parts.push_back(codec::encode(c));
            key_parts.push_back(to_value(move.second));
            const std::string key = digest(array(std::move(key_parts))).substr(0, 16);
            for (const auto& [f, forward] : sides) {
                std::vector<SideCrossing> crossings;
                for (const Crossing& c : f->crossings)
                    crossings.push_back({c.row, c.move_case, c.face->name, entered_side(c.row)});
                f->choice.side_variant = SideVariant{key, forward, std::move(crossings)};
            }
        }
    }
    for (Found& f : found) out.push_back(std::move(f.choice));
}

// The flight cases from a mid-air state landing on `rectangle` of `lower` (reachable alone at `landing`) and rising
// onto `faces`.
void flight_cases(const GenerationContext& context, bool jumping, const std::vector<const Face*>& faces,
                  const Face& lower, const Region& rectangle, std::int64_t landing, double y,
                  std::vector<MovementChoice>& out) {
    // The rows holding the player on the lower rectangle on the landing tick: the rows each case's sides share.
    const Rows lower_rows = with_part(rectangle_rows(rectangle, landing, kLandingRows), RowPart::variant);
    // R7: each option below meets the lower rectangle on the landing tick, its reach checked with lower_rows; the built
    // move must reach together.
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
                for (EdgeEntry& entry : entries(higher, rows_region(top), y, landing, "blip:wall_avoid"))
                    if (rows_reachable(context, concat(concat(lower_rows, entry.rows), top), jumping,
                                       label(name, MovementCase::blip)))
                        options.push_back(std::move(entry.rows));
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
                        found.push_back(
                            {std::move(*choice), concat(lower_rows, top), {{rows[0], MovementCase::blip, &higher}}});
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
                    for (const EdgeEntry& entry : entries(higher, rows_region(top.rows), y, landing, "blip_up:outside"))
                        options.push_back({{concat(entry.rows, top.rows), top.backward, top.measures},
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
                const Rows rows = concat(lower_rows, option.choice.rows);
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
                    found.push_back({std::move(*choice), option.shared, {{constraint.front(), c, &higher}}});
                }
            }
        }
        side_variants(context, found, out);
    }
}

// The tops a step from `from` can rise onto: its step neighbours, screened as the launch face's table is (with a gate
// and a launch face); every top otherwise.
const std::vector<const Face*>& step_candidates(const GenerationContext& context, const Face& from) {
    return context.gate && context.launch ? from.step_neighbours : context_top_faces(context);
}

// The ground moves (steps and slab boosts) and corner jump cancels of the launch's transfer table, each variant's rows
// copied, its position after checked and judged, its rows' reach (a corner's crossing too) and the whole move's, its
// sides tagged.
void ground_steps(const GenerationContext& context, const TransferTable& table, std::vector<MovementChoice>& out) {
    const SceneGeometry& geometry = context_geometry(context);
    for (const GroundMove& move : table.ground) {
        const MovementCase c = move.kind == GroundKind::step ? MovementCase::normal_step : MovementCase::slab_boost;
        const bool jumping = c == MovementCase::slab_boost;
        const Face& face = geometry.face(move.target.face);
        const std::string& name = face.name;
        if (!enabled(context, c) || !context.feet_allowed(name) || (!jumping && !context.run_tick_choices)) continue;
        context.budget();
        const CaseEvent event = case_event(c, 0, face.plane, name,
                                           {{jumping ? "beforeJump" : "beforeStep", 0}, {jumping ? "jump" : "hit", 1}});
        // A slab boost's jump tick ends at the top's height with its rise spent (vertical.cpp), so the one air tick
        // after it lands on the top: one move ending grounded there. Its landing tick is the jump tick, where the
        // case's own rows already hold it over the top: the landing and the position after are one interaction, split
        // by the position after's rectangles, and the landing contact adds no reach check or rows. A normal step ends
        // grounded on its own tick. A low ceiling over the take-off is the repair's (the take-off check,
        // search/repair).
        std::optional<VerticalContact> lands;
        if (jumping) {
            lands.emplace();
            lands->state = 2;
            lands->direction = -1;
            lands->plane = face.plane;
        }
        std::map<Region, std::optional<ReachedOption>> after;  // each top rectangle's check, asked once
        std::vector<Found> found;
        for (const TransferVariant& variant : move.variants) {
            const auto [top, asked] = after.try_emplace(variant.judged.value());
            if (asked) top->second = after_rectangle(context, event, top->first, jumping);
            if (!top->second || !rows_reachable(context, variant.rows, jumping, label(name, c))) continue;
            std::vector<ContactEvent> finite;
            if (lands) finite.push_back(contact_event(face, Axis::y, -1, 1, ContactRole::landing));
            if (auto choice = named(context, MovementType::stepping, event, jumping, variant.rows, name,
                                    std::move(finite), lands);
                choice && choice_reachable(context, *choice, jumping, label(name, c))) {
                choice->backward = top->second->measures;
                choice->backward_verdict = top->second->backward;
                found.push_back({std::move(*choice), outside_crossing(variant),
                                 {{variant.rows.at(variant.crossing_begin), c, &face}}});
            }
        }
        side_variants(context, found, out);
    }
    if (!enabled(context, MovementCase::corner_jump_cancel)) return;
    for (const AirborneStart& start : table.starts) {
        if (start.kind != StartKind::corner_jump_cancel) continue;
        const Face& face = geometry.face(start.via.value());
        const std::string& name = face.name;
        if (!context.feet_allowed(name)) continue;
        context.budget();
        const GateLabel reach_label = label(name, MovementCase::corner_jump_cancel);
        CaseEvent corner_event = case_event(MovementCase::corner_jump_cancel, 0, context.state.position, name,
                                            {{"beforeJump", 0}, {"jump", 1}});
        corner_event.higher_height = face.plane;
        // Each corner, entered across its X side. The move ends in the air after its jump tick, so it needs nothing
        // under that tick: its landing is the next move's. Its zero rise is the step's, so a low ceiling over the
        // take-off stops it: the repair's (the take-off check, search/repair).
        std::vector<Found> found;
        for (const TransferVariant& variant : start.variants) {
            if (!rows_reachable(context, variant.rows, true, reach_label) ||
                !corner_crossing_reachable(context, variant.rows, 0, true, reach_label))
                continue;
            CaseEvent event = corner_event;
            TopChoice after = corner_after(context, event, variant.rows, true);
            if (auto choice =
                    named(context, MovementType::stepping, std::move(event), true, variant.rows, std::nullopt);
                choice && choice_reachable(context, *choice, true, reach_label)) {
                choice->backward = std::move(after.measures);
                choice->backward_verdict = std::move(after.backward);
                // The corners are the sides of one move (no shared rows); the X edge's row is the entry.
                found.push_back({std::move(*choice), outside_crossing(variant),
                                 {{variant.rows.at(variant.crossing_begin), MovementCase::corner_jump_cancel, &face}}});
            }
        }
        side_variants(context, found, out);
    }
}

// A blip-family ending's case.
MovementCase flight_case(EndingKind kind) {
    if (kind == EndingKind::blip) return MovementCase::blip;
    if (kind == EndingKind::blip_up) return MovementCase::blip_up;
    if (kind == EndingKind::corner_blip) return MovementCase::corner_blip;
    if (kind == EndingKind::corner_blip_up) return MovementCase::corner_blip_up;
    fail("A landing has no flight case");
}

// The blip-family endings of the jump's and the walk-off's starts in the launch's transfer table. Each ending variant
// (a lower rectangle, then a way into the higher top with that top's rectangle, or a corner) needs its lower rectangle
// to reach alone (not judged: the landing rules read where a flight case ends), a start variant its landing groups
// take, its position after (a top rectangle's check and verdict, or corner_after), its rows' reach (a corner's crossing
// too), the rows its sides share to name a choice, and the whole move to reach together; its sides are tagged per
// ending.
void ground_flight_cases(const GenerationContext& context, const TransferTable& table,
                         std::vector<MovementChoice>& out) {
    const SceneGeometry& geometry = context_geometry(context);
    StartChecks checks;
    for (const bool jumping : {true, false}) {  // the approaches' order
        if (!jumping && !context.run_tick_choices) continue;
        const AirborneStart* start = via_none(table, jumping ? StartKind::jump : StartKind::walk_off);
        if (!start) continue;
        for (const FlightEnding& ending : start->endings) {
            if (ending.kind == EndingKind::land) continue;
            const MovementCase c = flight_case(ending.kind);
            const Face& lower = geometry.face(ending.via.value());
            const Face& higher = geometry.face(ending.higher.value());
            if (!enabled(context, c) || !context.feet_allowed(lower.name) || !context.feet_allowed(higher.name) ||
                ending.airtime > input_limit(context))
                continue;
            context.budget();
            const std::int64_t landing = ending.airtime - 1;  // the lower landing's tick
            const bool corner = c == MovementCase::corner_blip || c == MovementCase::corner_blip_up;
            // A blip ends on the higher top; a blip-up and the corner cases keep the landing height (the player ends
            // beside the face, past its corner).
            CaseEvent event = case_event(c, landing, c == MovementCase::blip ? higher.plane : ending.height,
                                         higher.name, {{"landing", landing}, {"grounded", landing + 1}});
            event.lower_height = lower.plane;
            event.higher_height = higher.plane;
            event.lower_face = lower.name;
            const std::optional<std::string> support =
                c == MovementCase::blip ? std::optional<std::string>(higher.name) : std::nullopt;
            const GateLabel lower_label = label(lower.name, "lower landing"), case_label = label(higher.name, c);
            std::map<Rows, bool> lower_reached, shared_valid;  // each asked once
            std::map<Region, std::optional<ReachedOption>> after;
            std::vector<Found> found;
            for (const EndingVariant& variant : ending.variants) {
                const auto crossing = variant.rows.begin() + static_cast<std::ptrdiff_t>(variant.crossing_begin);
                const Rows lower_rows(variant.rows.begin(), crossing);
                const auto [reached, unasked] = lower_reached.try_emplace(lower_rows, false);
                if (unasked) reached->second = rows_reachable(context, lower_rows, jumping, lower_label);
                if (!reached->second) continue;
                const std::vector<std::size_t> starts =
                    taken_starts(context, *start, variant, lower_rows, jumping, lower_label, checks);
                if (starts.empty()) continue;
                TopChoice position;  // the position after's verdict and measures
                if (corner) {
                    position = corner_after(
                        context, event,
                        Rows(crossing, variant.rows.begin() + static_cast<std::ptrdiff_t>(variant.crossing_end)),
                        jumping);
                } else {
                    const auto [top, asked] = after.try_emplace(variant.judged.value());
                    if (asked) top->second = after_rectangle(context, event, top->first, jumping);
                    if (!top->second) continue;
                    position = {{}, top->second->backward, top->second->measures};
                }
                if (!rows_reachable(context, variant.rows, jumping, case_label) ||
                    (corner && !corner_crossing_reachable(context, variant.rows, landing, jumping, case_label)))
                    continue;
                for (std::size_t i : starts) {
                    const Rows& walk_off = start->variants[i].rows;  // the walk-off's way first
                    const Rows shared = concat(walk_off, outside_crossing(variant));
                    // Whether the shared rows name a choice. Reachability is left to each child's screen: its full
                    // program has more rows, so it rejects whatever the shared rows would.
                    const auto [valid, unnamed] = shared_valid.try_emplace(shared, false);
                    if (unnamed)
                        valid->second = !context.gate ||  // no gate: no check
                                        named(context, MovementType::stepping, event, jumping, shared, support);
                    if (!valid->second) continue;
                    if (auto choice = named(context, MovementType::stepping, event, jumping,
                                            concat(walk_off, variant.rows), support);
                        choice && choice_reachable(context, *choice, jumping, case_label)) {
                        choice->backward = position.measures;
                        choice->backward_verdict = position.backward;
                        found.push_back(
                            {std::move(*choice), shared, {{variant.rows.at(variant.crossing_begin), c, &higher}}});
                    }
                }
            }
            side_variants(context, found, out);
        }
    }
}

std::vector<MovementChoice> stepping_choices(const GenerationContext& context) {  // open_stepping_choices
    std::vector<MovementChoice> out;
    if (context.state.on_ground) {
        std::optional<TransferTable> own;
        const TransferTable& table = transfers(context, own);
        ground_steps(context, table, out);
        ground_flight_cases(context, table, out);
        return out;
    }
    // From a mid-air state, air steps land on a lower face of the launch face's table and rise onto one of its step
    // neighbours.
    for (const auto& [jumping, trace] : choice_approaches(context)) {
        for (const Face* listed : candidate_faces(context, landing_kind(context, jumping))) {
            const Face& lower = *listed;
            context.budget();
            if (!context.feet_allowed(lower.name)) continue;
            const auto landing = first_descent(trace, lower.plane);
            if (!landing) continue;
            const double y = trace.position[*landing];
            // Each reachable lower rectangle is its own landing. The lower landing is not judged: the landing rules
            // read where a flight case ends, its position after.
            for (const ReachedOption& part :
                 reachable_option(context, lower, *landing, jumping, label(lower.name, "lower landing")))
                flight_cases(context, jumping, step_candidates(context, lower), lower, part.rectangle, *landing, y,
                             out);
        }
    }
    return out;
}

// The ceiling hits and grinds of the launch's transfer table (both starts: their endings come from the mid-air state
// they end in), each variant's rows copied: a ceiling hit's rectangle when it reaches on its hit tick within the input
// limit (judged) and the move reaches together; a grind's way in with the underside rectangle it borders, its position
// after checked and judged, its rows' reach and the move's, its sides tagged. A player already under the ceiling faces
// none of its sides (the guide leg's exception, heuristics/sides), unless the decision hit one and deferred it.
void ground_ceilings(const GenerationContext& context, std::vector<MovementChoice>& out) {
    std::optional<TransferTable> own;
    const TransferTable& table = transfers(context, own);
    const SceneGeometry& geometry = context_geometry(context);
    const double feet = context.state.position;
    for (const AirborneStart& start : table.starts) {
        if (start.kind != StartKind::ceiling && start.kind != StartKind::grind) continue;
        context.budget();
        const Face& underside = geometry.face(start.via.value());
        const std::string& owner = underside.name;
        if (start.kind == StartKind::ceiling) {
            const std::int64_t hit = start.hit.value();
            if (hit + 1 > input_limit(context)) continue;
            for (const TransferVariant& variant : start.variants) {
                const std::optional<ReachedOption> reached =
                    reachable_rectangle(context, variant.judged.value(), hit, true, label(owner, "ceiling"), true);
                if (!reached) continue;
                ChoiceParts parts;
                VerticalContact contact;
                contact.state = hit + 1;
                contact.plane = underside.plane;
                contact.direction = 1;
                parts.vertical = {contact};
                parts.constraints = variant.rows;
                parts.finite = {contact_event(underside, Axis::y, 1, hit, ContactRole::ceiling)};
                if (auto choice =
                        event_choice(context, MovementType::ceiling, context.state, hit + 1, true, std::move(parts));
                    choice && choice_reachable(context, *choice, true, label(owner, "ceiling"))) {
                    choice->backward = reached->measures;
                    choice->backward_verdict = reached->backward;
                    out.push_back(std::move(*choice));
                }
            }
            continue;
        }
        CaseEvent event = case_event(MovementCase::grind, 0, feet, owner, {{"beforeJump", 0}, {"jump", 1}});
        event.clearance = underside.plane - feet;
        std::map<Region, std::optional<ReachedOption>> after;  // each underside rectangle's check, asked once
        std::vector<Found> found;
        for (const TransferVariant& variant : start.variants) {
            const auto [part, asked] = after.try_emplace(variant.judged.value());
            if (asked) part->second = after_rectangle(context, event, part->first, true);
            if (!part->second || !rows_reachable(context, variant.rows, true, label(owner, "grind"))) continue;
            if (auto choice = named(context, MovementType::ceiling, event, true, variant.rows, std::nullopt);
                choice && choice_reachable(context, *choice, true, label(owner, "grind"))) {
                choice->backward = part->second->measures;
                choice->backward_verdict = part->second->backward;
                found.push_back({std::move(*choice), outside_crossing(variant),
                                 {{variant.rows.at(variant.crossing_begin), MovementCase::grind, &underside}}});
            }
        }
        side_variants(context, found, out);
    }
}

std::vector<MovementChoice> ceiling_choices(const GenerationContext& context) {  // open_ceiling_choices
    std::vector<MovementChoice> out;
    if (!context_scene(context).ceiling_hits.value_or(true)) return out;
    if (context.state.on_ground) {
        ground_ceilings(context, out);
        return out;
    }
    // From a mid-air state: each underside of the launch face's table its approach rises into.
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
    // From a grounded state every choice reads the launch's transfer table; production always has a launch (it is unset
    // only after a ladder tick). From mid-air, no launch makes every top a candidate.
    if (!context.launch && context.state.on_ground) return {};
    if (kind == MovementType::normal) return normal_choices(context);
    if (kind == MovementType::stepping) return stepping_choices(context);
    return ceiling_choices(context);
}

}  // namespace pkc
