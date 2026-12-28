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

namespace pkc {
namespace {

GateLabel label(const std::string& owner, const std::string& role) { return {owner, role}; }
GateLabel label(const std::string& owner, MovementCase role) {
    return {owner, std::string(codec::enum_name(role))};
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
// state 0, so its rows apply with no tick shift): the gate's, one per launch; without a gate (any_start), one
// built into `own` from the context's own scene.
const TransferTable& transfers(const GenerationContext& context, std::optional<TransferTable>& own) {
    if (context.gate) return context.gate->transfers(context.launch);
    return own.emplace(transfer_table(context_scene(context), context_geometry(context), *context.launch));
}

// An airborne start as generation builds it into a whole transfer: its contact and case events (a ceiling hit's
// contact on its hit input, a grind's, corner jump cancel's or slab boost's case on the jump input; their vertical
// contacts are the table's, in the ending's trace), the movement type of a transfer that lands after it (its
// generator's: start_generator in search/node) and of one with a blip-family ending, whether it jumps, and, for a
// grind, corner jump cancel or slab boost, the face whose edge or corner it crosses (its judged crossing, kind 2) with
// its case.
struct StartParts {
    std::vector<ContactEvent> finite;
    std::vector<CaseEvent> cases;
    MovementType land_type = MovementType::normal, blip_type = MovementType::stepping;
    bool jumping = true;
    const Face* crossed = nullptr;
    MovementCase crossing_case = MovementCase::grind;
};

StartParts start_parts(const GenerationContext& context, const AirborneStart& start) {
    StartParts out;
    const SceneGeometry& geometry = context_geometry(context);
    const double feet = context.state.position;
    switch (start.kind) {
    case StartKind::jump: break;
    case StartKind::walk_off: out.jumping = false; break;
    case StartKind::ceiling: {
        const Face& underside = geometry.face(start.via.value());
        out.finite = {contact_event(underside, Axis::y, 1, start.hit.value(), ContactRole::ceiling)};
        out.land_type = out.blip_type = MovementType::ceiling;
        break;
    }
    case StartKind::grind: {
        const Face& underside = geometry.face(start.via.value());
        CaseEvent event = case_event(MovementCase::grind, 0, feet, underside.name, {{"beforeJump", 0}, {"jump", 1}});
        event.clearance = underside.plane - feet;
        event.type = MovementType::ceiling;
        out.cases = {std::move(event)};
        out.land_type = out.blip_type = MovementType::ceiling;
        out.crossed = &underside;
        out.crossing_case = MovementCase::grind;
        break;
    }
    case StartKind::corner_jump_cancel: {
        const Face& neighbour = geometry.face(start.via.value());
        CaseEvent event =
            case_event(MovementCase::corner_jump_cancel, 0, feet, neighbour.name, {{"beforeJump", 0}, {"jump", 1}});
        event.higher_height = neighbour.plane;
        event.type = MovementType::stepping;
        out.cases = {std::move(event)};
        out.land_type = out.blip_type = MovementType::stepping;
        out.crossed = &neighbour;
        out.crossing_case = MovementCase::corner_jump_cancel;
        break;
    }
    case StartKind::slab_boost: {
        const Face& neighbour = geometry.face(start.via.value());
        CaseEvent event = case_event(MovementCase::slab_boost, 0, neighbour.plane, neighbour.name,
                                     {{"beforeJump", 0}, {"jump", 1}});
        event.type = MovementType::stepping;
        out.cases = {std::move(event)};
        out.crossed = &neighbour;
        out.crossing_case = MovementCase::slab_boost;
        break;
    }
    }
    return out;
}

// Whether generation builds transfers through `start` in this context: a walk-off only with run-tick choices, a corner
// jump cancel or slab boost only when its case is enabled and the feet may pass its step neighbour.
bool start_enabled(const GenerationContext& context, const AirborneStart& start) {
    if (start.kind == StartKind::walk_off) return context.run_tick_choices;
    if (start.kind == StartKind::slab_boost)
        return enabled(context, MovementCase::slab_boost) && context.feet_allowed(start.via.value());
    if (start.kind == StartKind::corner_jump_cancel)
        return enabled(context, MovementCase::corner_jump_cancel) && context.feet_allowed(start.via.value());
    return true;
}

// The whole transfer through `start` and `ending`: the start's parts, then the ending's (its contact, case and rows,
// the rows already the start variant's then the ending variant's), as one choice of `type` along the ending's trace
// (the table's, shared by every variant).
std::optional<MovementChoice> whole_move(const GenerationContext& context, const StartParts& start, MovementType type,
                                         const FlightEnding& ending, ChoiceParts parts) {
    parts.finite.insert(parts.finite.begin(), start.finite.begin(), start.finite.end());
    parts.cases.insert(parts.cases.begin(), start.cases.begin(), start.cases.end());
    return traced_choice(type, context.state, ending.trace, std::move(parts));
}

// A variant's rows outside its crossing span: the rows the sides of its move share (side_variants).
Rows outside_crossing(const TransferVariant& variant) {
    Rows out(variant.rows.begin(), variant.rows.begin() + static_cast<std::ptrdiff_t>(variant.crossing_begin));
    out.insert(out.end(), variant.rows.begin() + static_cast<std::ptrdiff_t>(variant.crossing_end), variant.rows.end());
    return out;
}

// A ceiling hit's, grind's, corner jump cancel's or slab boost's start variant, checked once per generator call: its
// reach (a ceiling hit's rectangle on its hit input; a grind's or slab boost's way in and the rectangle on the next
// state; a cancel's corner rows and its crossing), and the landing rules' verdict and measures on the region it holds
// the player in at the start (the ceiling rectangle, the position under the underside, past the corner or over the
// boost's top: the move is judged at its start and at its end).
struct StartJudgement {
    bool reached = false;
    std::optional<BackwardVerdict> backward;
    std::vector<BackwardMeasures> measures;
};

// The start checks of one generator call: a jump's or walk-off's variant's reach under a label asked once, every other
// start variant's judgement once, and a walk-off's launch_support_not_left logged once per label and first rectangle
// (its rows).
struct StartChecks {
    std::map<std::tuple<bool, std::string, std::string, std::size_t>, bool> reached;
    std::map<std::pair<const AirborneStart*, std::size_t>, StartJudgement> judged;
    std::set<std::tuple<std::string, std::string, Rows>> logged;
};

// The judgement of `start`'s variant `i` (StartJudgement), asked once.
const StartJudgement& judge_start(const GenerationContext& context, const AirborneStart& start,
                                  const StartParts& parts, std::size_t i, StartChecks& checks) {
    const auto [it, unasked] = checks.judged.try_emplace({&start, i});
    if (!unasked) return it->second;
    StartJudgement& out = it->second;
    const TransferVariant& variant = start.variants.at(i);
    const std::string& via = start.via.value();
    if (start.kind == StartKind::ceiling) {
        // R1 and R3 judge each rectangle: an underside is never the launch face or the anchor.
        if (const std::optional<ReachedOption> reached = reachable_rectangle(
                context, variant.judged.value(), start.hit.value(), true, label(via, "ceiling"), true))
            out = {true, reached->backward, reached->measures};
    } else if (start.kind == StartKind::grind) {
        const std::optional<ReachedOption> under = after_rectangle(context, parts.cases.front(), *variant.judged, true);
        if (under && rows_reachable(context, variant.rows, true, label(via, "grind")))
            out = {true, under->backward, under->measures};
    } else if (start.kind == StartKind::slab_boost) {
        const std::optional<ReachedOption> over = after_rectangle(context, parts.cases.front(), *variant.judged, true);
        if (over && rows_reachable(context, variant.rows, true, label(via, MovementCase::slab_boost)))
            out = {true, over->backward, over->measures};
    } else if (start.kind == StartKind::corner_jump_cancel) {
        const GateLabel reach_label = label(via, MovementCase::corner_jump_cancel);
        if (rows_reachable(context, variant.rows, true, reach_label) &&
            corner_crossing_reachable(context, variant.rows, 0, true, reach_label)) {
            const TopChoice past = corner_after(context, parts.cases.front(), variant.rows, true);
            out = {true, past.backward, past.measures};
        }
    } else {
        fail("A jump or walk-off has no start judgement");
    }
    return out;
}

// The judgements of a whole move: its measures (the start's, then the end's) and its verdict (the start's when it is
// backward, else the end's).
void judge_move(MovementChoice& choice, const StartJudgement* start, const std::optional<BackwardVerdict>& end,
                const std::vector<BackwardMeasures>& end_measures) {
    choice.backward = start ? start->measures : std::vector<BackwardMeasures>{};
    choice.backward.insert(choice.backward.end(), end_measures.begin(), end_measures.end());
    choice.backward_verdict = start && start->backward ? start->backward : end;
}

double area(const Region& r) { return (r[2] - r[0]) * (r[3] - r[1]); }

// The pieces of rectangle `r` outside every rectangle of `taken` that are in reach at `state` (every one with no gate).
std::vector<Region> own_pieces(const GenerationContext& context, const Region& r, const std::vector<Region>& taken,
                               std::int64_t state, bool jumping) {
    std::vector<Region> pieces{r};
    for (const Region& other : taken) {
        std::vector<Region> left;
        for (const Region& piece : pieces)
            for (const Region& p : outside(piece, other)) left.push_back(p);
        pieces = std::move(left);
    }
    pieces.erase(std::remove_if(pieces.begin(), pieces.end(),
                                [&](const Region& p) { return !reachable_part(context, p, state, jumping); }),
                 pieces.end());
    return pieces;
}

// The rectangles of a face the program held the player in: the one it last held them in and the state it held them at,
// and every one it held them in since they arrived on the face (the current stay).
struct HeldRectangles {
    std::optional<Region> last;
    std::vector<Region> stay;
    std::int64_t last_state = 0;
};

// The rectangles of `face` the program held the player in, when the player stands on it (at its height; the program's
// terminal support, or for an empty program the start face). `last`: the latest landing's, run tick's or case position
// after's there, at `last_state`; before any, on the start face, the largest rectangle holding the start point (the
// player is at one point, so several holding it are duplicates there: duplicate_moves' rule), at state 0. `stay`: back
// from the latest, every landing there whose input started grounded (a run tick, or a crossing onto the face at the
// feet's height) and every level step's position after there, down to the arrival: a landing from the air or any other
// case's position after there, or the scene start, which no rows hold in a rectangle; a state on another face ends it
// too. None when the player stands elsewhere or never held on the face.
std::optional<HeldRectangles> held_rectangles(const GenerationContext& context, const Face& face) {
    const bool empty = context.program->profile.duration == 0;  // where the scene starts, on its start face
    if ((!empty && context.program->terminal_support != face.name) ||
        std::fabs(face.plane - context.state.position) >= 1e-7)
        return std::nullopt;
    const Profile& profile = context.program->profile;
    struct Stand {  // a state holding the player on a top: a landing's (its input's first state) or a case's after
        std::int64_t state = 0;
        bool after_case = false, arrival = false;
        std::string face;
        std::optional<Region> rectangle;  // on `face` only
    };
    std::vector<Stand> stands;
    for (const ContactEvent& e : profile.contact_events)
        if (e.axis == Axis::y && e.direction == -1 && e.face)
            stands.push_back({contact_region_offset(e), false, !profile.grounded.at(static_cast<std::size_t>(e.offset)),
                              *e.face,
                              e.face == face.name
                                  ? contact_rectangle(profile.position_constraints, profile.case_events, e)
                                  : std::nullopt});
    for (const CaseEvent& e : profile.case_events) {
        const Stepping s = stepping(e);
        const bool level = e.movement_case == MovementCase::normal_step &&
                           e.plane == profile.position.at(static_cast<std::size_t>(e.input));
        if (s.after == After::top && s.face)
            stands.push_back({s.state, true, !level, *s.face,
                              s.face == face.name
                                  ? named_rectangle(profile.position_constraints, s.state, region_rows(After::top))
                                  : std::nullopt});
    }
    // In state order; on one state a case's position after comes before the landing of the move after it.
    std::stable_sort(stands.begin(), stands.end(), [](const Stand& a, const Stand& b) {
        return a.state != b.state ? a.state < b.state : a.after_case && !b.after_case;
    });
    HeldRectangles out;
    for (const Stand& s : stands)
        if (s.rectangle) {
            out.last = s.rectangle;
            out.last_state = s.state;
        }
    bool arrived = false;
    for (auto it = stands.rbegin(); it != stands.rend() && !arrived; ++it) {
        arrived = it->face != face.name || it->arrival;
        if (it->rectangle) out.stay.push_back(*it->rectangle);
    }
    if (out.last) return out;
    const SceneGeometry& geometry = context_geometry(context);
    const Scene& scene = context_scene(context);
    if (geometry.start_face(scene).name != face.name) return std::nullopt;
    const double x = scene.initial.position[0], z = scene.initial.position[2];
    for (const Region& r : face.regions)
        if (r[0] <= x && x <= r[2] && r[1] <= z && z <= r[3] && (!out.last || area(r) > area(*out.last))) out.last = r;
    return out;
}

// The rectangles of `face` a run may still enter from the one it is in: those no state since they arrived on the face
// held, within `ticks` run ticks' reach of it.
std::vector<Region> new_rectangles(const HeldRectangles& held, const Face& face, int ticks) {
    std::vector<Region> out;
    for (const Region& r : face.regions)
        if (r != *held.last && std::find(held.stay.begin(), held.stay.end(), r) == held.stay.end() &&
            gap({*held.last}, {r}) <= ticks * reach_radius(Takeoff::walk_off, 1))
            out.push_back(r);
    return out;
}

// The rectangles of `face` that may hold the player at the state the next input starts from (the program's last), when
// they stand on it: a run tick's rows hold them there, and a walk-off leaves from there. The one the program last held
// them in (held_rectangles), never dropped for another, as leaving it is final; and when that was one tick before, so
// the tick between could carry them on, each rectangle of the face one run tick can carry them into from there (its gap
// to it within reach_radius of a run tick: an overlapping or touching one, or one across a gap narrower than that) that
// no state since they arrived on the face held, so a run enters each rectangle once and never goes back (owner,
// 2026-12-24: "we can cross from one rectangle to the next on any tick, but we cant go back"), and that has a place in
// reach outside the one they are in: until then crossing is only standing in the overlap. At the scene start or right
// after a case's position after, that state is the one last held, so no tick lies between and the player stays where it
// holds them.
std::optional<std::vector<Region>> next_rectangles(const GenerationContext& context, const Face& face) {
    const std::optional<HeldRectangles> held = held_rectangles(context, face);
    if (!held) return std::nullopt;
    std::vector<Region> out;
    if (!held->last) return out;
    out.push_back(*held->last);
    if (held->last_state + 1 != context.program->profile.duration) return out;
    for (const Region& r : new_rectangles(*held, face, 1))
        if (!own_pieces(context, r, {*held->last}, 0, false).empty()) out.push_back(r);
    return out;
}

// The start variants (indices into `start.variants`) a transfer through `ending` takes (kind 1, by the landing): the
// drop rule over its landing groups, forward with side, then backward (landing_sets); every variant of the first group
// that reaches. A walk-off's or jump's reach is its rows' under `gate_label`; any other start's is its judgement's. A
// walk-off from a supported launch orders each group nearest the walk-off state's reach midpoint first (leave_sets'
// order); with a gate its start position cannot walk off its face on the first tick (no gate: no arrival check), and
// with no way taken it logs launch_support_not_left at the walk-off state's reach, once per `first` (the rows of the
// rectangle `ending` is judged by). A start with no crossing (a jump, a ceiling hit, a pretend launch's walk-off) has
// every variant side.
std::vector<std::size_t> taken_starts(const GenerationContext& context, const AirborneStart& start,
                                      const StartParts& parts, const EndingVariant& ending, const Rows& first,
                                      const GateLabel& gate_label, StartChecks& checks) {
    const bool walk_off = start.kind == StartKind::walk_off && context.launch->supported;
    const bool own_reach = start.kind == StartKind::jump || start.kind == StartKind::walk_off;
    const bool jumping = parts.jumping;
    std::vector<std::size_t> out;
    const Scene& scene = context_scene(context);
    if (!(walk_off && context.gate && context.program->profile.duration == 0 &&
          context.launch->face == context_geometry(context).start_face(scene).name)) {
        std::vector<Rect> regions;
        for (const TransferVariant& v : start.variants) regions.push_back(v.way ? v.way->region : Rect{});
        std::optional<std::array<double, 2>> midpoint;
        // A walk-off is the last run tick's move off the face: it leaves from the rectangle the player stands in or
        // one that tick can cross into (next_rectangles), by the ways that rectangle borders, judged by the edges it
        // crosses from there (the table's variants per rectangle). A way two of them border is taken once, in its
        // best class (forward, then side, then backward): the player leaves from whichever gives it.
        std::vector<Region> launch_rectangles;
        if (walk_off) {
            if (const std::optional<SpaceBox> reach = approach_state(context, 0, jumping))
                midpoint = {{(0. + reach->x[0] + reach->x[1]) / 2, (0. + reach->z[0] + reach->z[1]) / 2}};
            const std::optional<std::vector<Region>> next =
                next_rectangles(context, context_geometry(context).face(context.launch->face));
            if (!next || next->empty()) fail("A walk-off from " + context.launch->face + " has no launch rectangle");
            launch_rectangles = *next;
        }
        std::vector<const Rows*> listed;  // the rows of the ways kept so far, best class first
        const auto from_launch = [&](const std::vector<std::size_t>& group) {
            if (!walk_off) return group;
            std::vector<std::size_t> kept;
            for (std::size_t i : group) {
                const TransferVariant& v = start.variants[i];
                if (std::find(launch_rectangles.begin(), launch_rectangles.end(), v.launch.value()) ==
                        launch_rectangles.end() ||
                    std::any_of(listed.begin(), listed.end(), [&](const Rows* rows) { return *rows == v.rows; }))
                    continue;
                listed.push_back(&v.rows);
                kept.push_back(i);
            }
            return kept;
        };
        const std::vector<std::size_t> forward = from_launch(ending.forward), side = from_launch(ending.side),
                                       backward = from_launch(ending.backward);
        out = open_ways(landing_sets(forward, side, backward, regions, midpoint),
                        [&](std::size_t i) {
                            if (!own_reach) return judge_start(context, start, parts, i, checks).reached;
                            const auto [it, asked] =
                                checks.reached.try_emplace({jumping, gate_label.owner, gate_label.role, i}, false);
                            if (asked)
                                it->second = rows_reachable(context, start.variants[i].rows, jumping, gate_label);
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

// A landing's parts: on `face` at tick `t` (its vertical contact on the next state is in the trace), with `rows`.
ChoiceParts landing_parts(const Face& face, std::int64_t t, Rows rows) {
    ChoiceParts parts;
    parts.finite = {contact_event(face, Axis::y, -1, t, ContactRole::landing)};
    parts.constraints = std::move(rows);
    parts.support = face.name;
    parts.landing_phase = LandingPhase::pre;
    return parts;
}

// The run tick: a no-jump landing on the supported launch face the player stands on, along the table's run-tick trace.
// It is no transfer, so it keeps its own rows: each rectangle reachable on its landing tick, held to next_rectangles',
// when its rows reach together. One into another rectangle than the player is in is only for its places outside that one
// (owner, 2026-12-26: "we should actually use constraints for the region of rectangle B non-overlapping with A").
void run_tick(const GenerationContext& context, const TransferTable& table, std::vector<MovementChoice>& out) {
    if (!context.launch->supported || !table.run_tick) return;
    const Face& face = context_geometry(context).face(context.launch->face);
    if (!context.feet_allowed(face.name) || !candidate_option(context, face, FaceTableKind::walk_off)) return;
    context.budget();
    const std::int64_t t = table.run_tick->ticks - 1;  // the landing tick
    const GateLabel landing_label = label(face.name, "landing");
    const std::optional<std::vector<Region>> run = next_rectangles(context, face);
    for (const ReachedOption& option : reachable_option(context, face, t, false, landing_label)) {
        if (run && std::find(run->begin(), run->end(), option.rectangle) == run->end()) continue;
        const ContactEvent event = contact_event(face, Axis::y, -1, t, ContactRole::landing);
        Rows rows = with_part(finite_rows(1, option.rectangle, contact_region_offset(event)), RowPart::variant);
        if (auto choice = traced_choice(MovementType::normal, context.state, table.run_tick,
                                        landing_parts(face, t, std::move(rows)));
            choice && choice_reachable(context, *choice, false, landing_label)) {
            judge_move(*choice, nullptr, option.backward, option.measures);
            if (const std::int64_t state = contact_region_offset(event); run && option.rectangle != run->front())
                choice->own_places = {{state, own_pieces(context, option.rectangle, {run->front()}, state, false)}};
            out.push_back(std::move(*choice));
        }
    }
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

// A move's rows split into those holding the player on a face's rectangle (a contact's, a case's landing's or its
// position after's; a corner's tangent rows share the underside's name but hold no rectangle) and every other row, and
// the summed area of its rectangles.
struct RectangleSplit {
    Rows others;
    std::map<std::int64_t, Region> held;  // by state
    double size = 0;
};

RectangleSplit split_rectangles(const Profile& profile) {
    std::set<std::int64_t> undersides;  // the states of the positions after under one
    for (const CaseEvent& e : profile.case_events)
        if (const Stepping s = stepping(e); s.after == After::underside) undersides.insert(s.state);
    std::map<std::int64_t, Rows> rectangles;
    RectangleSplit out;
    for (const ConstraintRow& r : profile.position_constraints) {
        const bool rectangle =
            r.name == kContactRows || r.name == kLandingRows || r.name == region_rows(After::top) ||
            (r.name == region_rows(After::underside) && undersides.count(r.t1.value()));
        (rectangle ? rectangles[r.t1.value()] : out.others).push_back(r);
    }
    for (const auto& [state, rows] : rectangles) out.size += area(out.held[state] = rows_region(rows));
    return out;
}

// One crossing the side release judges: its entry row (the row keeping the player outside the edge it crosses, or a
// corner's X edge's), the case crossing it and the face whose edge it is.
struct Crossing {
    ConstraintRow row;
    MovementCase move_case;
    const Face* face;
};

// A generated choice with the rows its sides share (the move, outside every judged crossing) and its judged crossings
// in the move's order (a grind's, corner jump cancel's or slab boost's, then a blip-family ending's); neither for a
// move with no judged crossing, which has no sides.
struct Found {
    MovementChoice choice;
    Rows shared;
    std::vector<Crossing> crossings;
};

// Drops the duplicates among one ending's or ground move's finished choices (duplicate_moves).
void drop_duplicates(const GenerationContext& context, bool jumping, std::vector<Found>& found) {
    if (found.size() < 2) return;
    std::vector<MovementChoice*> moves;
    for (Found& f : found) moves.push_back(&f.choice);
    const std::vector<bool> dropped = duplicate_moves(context, jumping, moves);
    std::vector<Found> kept;
    for (std::size_t i = 0; i < found.size(); ++i)
        if (!dropped[i]) kept.push_back(std::move(found[i]));
    found = std::move(kept);
}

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
            if (f.choice.backward_verdict || f.crossings.empty()) continue;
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

// Landings from a grounded state: the land endings of the launch's transfer table's starts of `kinds`, each built
// whole, start and ending as one program. Each ending variant (a rectangle) when the face may hold the feet and its
// rectangle reaches on its landing tick (and is judged); with each start
// variant its landing groups take (taken_starts, kind 1); the move's rows reaching together. The move is judged at its
// start (StartJudgement) and its end; then its duplicates are dropped (drop_duplicates) and a grind's or corner jump
// cancel's crossing is judged by the side release (kind 2).
void ground_landings(const GenerationContext& context, const TransferTable& table, const std::set<StartKind>& kinds,
                     std::vector<MovementChoice>& out) {
    StartChecks checks;
    for (const AirborneStart& start : table.starts) {
        if (!kinds.count(start.kind) || !start_enabled(context, start)) continue;
        const StartParts parts = start_parts(context, start);
        const bool judged = start.kind != StartKind::jump && start.kind != StartKind::walk_off;
        for (const FlightEnding& ending : start.endings) {
            if (ending.kind != EndingKind::land ||
                !context.wanted(start_class(start.kind), ending.target, ending.airtime))
                continue;
            context.budget();
            const Face& face = context_geometry(context).face(ending.target.face);
            if (!context.feet_allowed(face.name)) continue;
            const std::int64_t t = ending.airtime - 1;  // the landing tick
            const GateLabel landing_label = label(face.name, "landing");
            std::vector<Found> found;
            for (const EndingVariant& variant : ending.variants) {
                // Its rows are the rectangle's finite rows on the landing tick, so this is their reach.
                const std::optional<ReachedOption> option = reachable_rectangle(
                    context, variant.judged.value(), t, parts.jumping, landing_label, judged_face(context, face.name));
                if (!option) continue;
                for (std::size_t i :
                     taken_starts(context, start, parts, variant, variant.rows, landing_label, checks)) {
                    const TransferVariant& from = start.variants[i];
                    std::optional<MovementChoice> choice =
                        whole_move(context, parts, parts.land_type, ending,
                                   landing_parts(face, t, concat(from.rows, variant.rows)));
                    if (!choice || !choice_reachable(context, *choice, parts.jumping, landing_label)) continue;
                    judge_move(*choice, judged ? &judge_start(context, start, parts, i, checks) : nullptr,
                               option->backward, option->measures);
                    if (parts.crossed)
                        found.push_back({std::move(*choice), concat(outside_crossing(from), variant.rows),
                                         {{from.rows.at(from.crossing_begin), parts.crossing_case, parts.crossed}}});
                    else
                        found.push_back({std::move(*choice), {}, {}});
                }
            }
            drop_duplicates(context, parts.jumping, found);
            side_variants(context, found, out);
        }
    }
}

// A ground move's choices, by its variants that `taken` (null: every one): each one's rows copied, its position after
// checked and judged, its rows' reach and the whole move's, its duplicates dropped.
std::vector<Found> ground_move(const GenerationContext& context, const GroundMove& move,
                               const std::function<bool(const TransferVariant&)>& taken) {
    const MovementCase c = move.kind == GroundKind::slab_boost  ? MovementCase::slab_boost
                           : move.kind == GroundKind::step_over ? MovementCase::step_over
                                                                : MovementCase::normal_step;
    const bool jumping = c == MovementCase::slab_boost;
    const Face& face = context_geometry(context).face(move.target.face);
    const std::string& name = face.name;
    if (!enabled(context, c) || !context.feet_allowed(name) || (!jumping && !context.run_tick_choices)) return {};
    context.budget();
    CaseEvent event = case_event(c, 0, move.target.feet, name,
                                 {{jumping ? "beforeJump" : "beforeStep", 0}, {jumping ? "jump" : "hit", 1}});
    if (c == MovementCase::step_over) event.higher_height = face.plane;
    event.type = MovementType::stepping;
    // A slab boost's jump tick ends at the top's height with its rise spent (vertical.cpp), so the one air tick after it
    // lands on the top: one move ending grounded there (the table's trace has the landing). Its landing tick is the jump
    // tick, where the case's own rows already hold it over the top: the landing and the position after are one
    // interaction, split by the position after's rectangles, and the landing contact adds no reach check or rows. A
    // normal step ends grounded on its own tick. A low ceiling over the take-off is the repair's (the take-off check,
    // search/repair).
    std::map<Region, std::optional<ReachedOption>> after;  // each top rectangle's check, asked once
    std::vector<Found> found;
    for (const TransferVariant& variant : move.variants) {
        if (taken && !taken(variant)) continue;
        const auto [top, asked] = after.try_emplace(variant.judged.value());
        if (asked) top->second = after_rectangle(context, event, top->first, jumping);
        if (!top->second || !rows_reachable(context, variant.rows, jumping, label(name, c))) continue;
        ChoiceParts parts;
        if (jumping) {
            parts.finite = {contact_event(face, Axis::y, -1, 1, ContactRole::landing)};
            parts.landing_phase = LandingPhase::pre;
        }
        parts.cases = {event};
        parts.constraints = variant.rows;
        if (move.target.supported) parts.support = name;
        if (auto choice = traced_choice(MovementType::stepping, context.state, move.trace, std::move(parts));
            choice && choice_reachable(context, *choice, jumping, label(name, c))) {
            choice->backward = top->second->measures;
            choice->backward_verdict = top->second->backward;
            found.push_back({std::move(*choice), outside_crossing(variant),
                             {{variant.rows.at(variant.crossing_begin), c, &face}}});
        }
    }
    drop_duplicates(context, jumping, found);
    return found;
}

// The ground moves (steps and slab boosts) of the launch's transfer table, their sides tagged.
void ground_steps(const GenerationContext& context, const TransferTable& table, std::vector<MovementChoice>& out) {
    for (const GroundMove& move : table.ground) {
        if (!context.wanted(start_class(move), move.target, move.airtime)) continue;
        std::vector<Found> found = ground_move(context, move, nullptr);
        side_variants(context, found, out);
    }
}

// The run tick that steps back onto the launch face from off it: over a notch or gap of the face for one tick, onto
// another rectangle than the one the player left (owner, 2026-12-26: "a subset of run ticks and should only apply to
// stepping to a different rectangle of the face"), under the run tick's own rule: one no state since they arrived held,
// for its places outside the one left. Like a run tick it has no sides.
void run_step(const GenerationContext& context, const TransferTable& table, std::vector<MovementChoice>& out) {
    if (!table.run_step) return;
    const Face& face = context_geometry(context).face(context.launch->face);
    const std::optional<HeldRectangles> held = held_rectangles(context, face);
    // One tick over neither: the state the player was last held in is the one before this.
    if (!held || !held->last || held->last_state + 1 != context.program->profile.duration) return;
    // Left from where a run may stand, as a walk-off.
    const std::vector<Region> from = next_rectangles(context, face).value(), onto = new_rectangles(*held, face, 2);
    const auto taken = [&](const TransferVariant& v) {
        return std::find(from.begin(), from.end(), v.launch.value()) != from.end() &&
               std::find(onto.begin(), onto.end(), v.judged.value()) != onto.end();
    };
    for (Found& f : ground_move(context, *table.run_step, taken)) {
        const std::int64_t state = 1;  // the step's position after
        const Region rectangle =
            named_rectangle(f.choice.profile.position_constraints, state, region_rows(After::top)).value();
        std::vector<Region> places = own_pieces(context, rectangle, {*held->last}, state, false);
        if (places.empty()) continue;
        f.choice.own_places.push_back({state, std::move(places)});
        out.push_back(std::move(f.choice));
    }
}

// The jump's and walk-off's landings, then the run ticks.
std::vector<MovementChoice> normal_choices(const GenerationContext& context) {
    std::vector<MovementChoice> out;
    std::optional<TransferTable> own;
    const TransferTable& table = transfers(context, own);
    ground_landings(context, table, {StartKind::jump, StartKind::walk_off}, out);
    if (context.run_tick_choices && context.run_tick_wanted) {
        run_tick(context, table, out);
        run_step(context, table, out);
    }
    return out;
}

// A blip-family ending's case.
MovementCase flight_case(EndingKind kind) {
    if (kind == EndingKind::blip) return MovementCase::blip;
    if (kind == EndingKind::blip_up) return MovementCase::blip_up;
    if (kind == EndingKind::corner_blip) return MovementCase::corner_blip;
    if (kind == EndingKind::corner_blip_up) return MovementCase::corner_blip_up;
    fail("A landing has no flight case");
}

// The blip-family endings of the launch's transfer table's starts of `kinds`, each built whole, start and ending as one
// program. Each ending variant (a lower rectangle, then a way into the higher top with that top's rectangle, or a
// corner) needs its lower rectangle to reach alone (not judged: the move is judged at its start and its end, never in
// between), a start variant its landing groups take (kind 1), its position after (a top rectangle's check and verdict,
// or corner_after), its rows' reach (a corner's crossing too), the rows its sides share to name a choice, and the whole
// move to reach together. Its judged crossings (a grind's, corner jump cancel's or slab boost's, then the ending's) are
// tagged per ending (kind 2).
void ground_flight_cases(const GenerationContext& context, const TransferTable& table, const std::set<StartKind>& kinds,
                         std::vector<MovementChoice>& out) {
    const SceneGeometry& geometry = context_geometry(context);
    StartChecks checks;
    for (const AirborneStart& start_entry : table.starts) {
        if (!kinds.count(start_entry.kind) || !start_enabled(context, start_entry)) continue;
        const AirborneStart* start = &start_entry;
        const StartParts parts = start_parts(context, *start);
        const bool jumping = parts.jumping;
        const bool judged = start->kind != StartKind::jump && start->kind != StartKind::walk_off;
        for (const FlightEnding& ending : start->endings) {
            if (ending.kind == EndingKind::land ||
                !context.wanted(start_class(start->kind), ending.target, ending.airtime))
                continue;
            const MovementCase c = flight_case(ending.kind);
            const Face& lower = geometry.face(ending.via.value());
            const Face& higher = geometry.face(ending.higher.value());
            if (!enabled(context, c) || !context.feet_allowed(lower.name) || !context.feet_allowed(higher.name))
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
            event.type = MovementType::stepping;
            const std::optional<std::string> support =
                c == MovementCase::blip ? std::optional<std::string>(higher.name) : std::nullopt;
            // The whole move with `rows` (the start variant's, then the ending variant's).
            auto build = [&](Rows rows) {
                ChoiceParts ending_parts;
                ending_parts.cases = {event};
                ending_parts.constraints = std::move(rows);
                ending_parts.support = support;
                return whole_move(context, parts, parts.blip_type, ending, std::move(ending_parts));
            };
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
                    taken_starts(context, *start, parts, variant, lower_rows, lower_label, checks);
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
                    const TransferVariant& from = start->variants[i];  // the start's rows first
                    // The rows its sides share: the start variant's outside its judged crossing (all of a walk-off's
                    // way: it is no judged crossing), then the ending variant's outside its own.
                    const Rows shared = concat(parts.crossed ? outside_crossing(from) : from.rows,
                                               outside_crossing(variant));
                    // Whether the shared rows name a choice. Reachability is left to each child's screen: its full
                    // program has more rows, so it rejects whatever the shared rows would.
                    const auto [valid, unnamed] = shared_valid.try_emplace(shared, false);
                    if (unnamed) valid->second = !context.gate || build(shared);  // no gate: no check
                    if (!valid->second) continue;
                    std::optional<MovementChoice> choice = build(concat(from.rows, variant.rows));
                    if (!choice || !choice_reachable(context, *choice, jumping, case_label)) continue;
                    judge_move(*choice, judged ? &judge_start(context, *start, parts, i, checks) : nullptr,
                               position.backward, position.measures);
                    std::vector<Crossing> crossings;
                    if (parts.crossed)
                        crossings.push_back({from.rows.at(from.crossing_begin), parts.crossing_case, parts.crossed});
                    crossings.push_back({variant.rows.at(variant.crossing_begin), c, &higher});
                    found.push_back({std::move(*choice), shared, std::move(crossings)});
                }
            }
            drop_duplicates(context, jumping, found);
            side_variants(context, found, out);
        }
    }
}

std::vector<MovementChoice> stepping_choices(const GenerationContext& context) {  // open_stepping_choices
    std::vector<MovementChoice> out;
    std::optional<TransferTable> own;
    const TransferTable& table = transfers(context, own);
    ground_steps(context, table, out);
    ground_landings(context, table, {StartKind::corner_jump_cancel}, out);
    ground_flight_cases(
        context, table,
        {StartKind::jump, StartKind::corner_jump_cancel, StartKind::walk_off, StartKind::slab_boost}, out);
    return out;
}

std::vector<MovementChoice> ceiling_choices(const GenerationContext& context) {  // open_ceiling_choices
    std::vector<MovementChoice> out;
    if (!context_scene(context).ceiling_hits.value_or(true)) return out;
    // Ceiling hits and grinds, each built whole with its landing or blip-family ending.
    std::optional<TransferTable> own;
    const TransferTable& table = transfers(context, own);
    ground_landings(context, table, {StartKind::ceiling, StartKind::grind}, out);
    ground_flight_cases(context, table, {StartKind::ceiling, StartKind::grind}, out);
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

std::optional<Region> last_held_rectangle(const GenerationContext& context, const Face& face) {
    const std::optional<HeldRectangles> held = held_rectangles(context, face);
    if (!held) return std::nullopt;
    return held->last;
}

std::vector<bool> duplicate_moves(const GenerationContext& context, bool jumping,
                                  const std::vector<MovementChoice*>& moves) {
    if (!context.gate) return std::vector<bool>(moves.size(), false);
    std::vector<RectangleSplit> parts;
    for (const MovementChoice* move : moves) parts.push_back(split_rectangles(move->profile));
    const auto backward = [&](std::size_t i) { return moves[i]->backward_verdict.has_value(); };
    const auto before = [&](std::size_t i, std::size_t j) {
        return std::make_tuple(backward(i), -parts[i].size, i) < std::make_tuple(backward(j), -parts[j].size, j);
    };
    const auto inside = [&](std::size_t i, std::size_t j) {
        return covered(context, moves[i]->profile.position_constraints, moves[j]->profile.position_constraints,
                       jumping);
    };
    std::vector<bool> dropped(moves.size(), false);
    for (std::size_t i = 0; i < moves.size(); ++i)
        for (std::size_t j = 0; j < moves.size() && !dropped[i]; ++j)
            dropped[i] = i != j && !dropped[j] && parts[i].others == parts[j].others &&
                         (backward(i) || !backward(j)) && inside(i, j) && (before(j, i) || !inside(j, i));
    std::vector<std::size_t> order;
    for (std::size_t i = 0; i < moves.size(); ++i)
        if (!dropped[i]) order.push_back(i);
    std::sort(order.begin(), order.end(), before);
    for (std::size_t n = 0; n < order.size(); ++n) {
        const std::size_t i = order[n];
        std::map<std::int64_t, std::vector<Region>> others;  // by the one state each differs at
        for (std::size_t m = 0; m < n; ++m) {
            const std::size_t j = order[m];
            if (dropped[j] || parts[i].others != parts[j].others) continue;
            std::vector<std::int64_t> differ;
            for (const auto& [state, r] : parts[i].held)
                if (parts[j].held.at(state) != r) differ.push_back(state);
            if (differ.size() == 1) others[differ[0]].push_back(parts[j].held.at(differ[0]));
        }
        for (const auto& [state, taken] : others) {
            std::vector<Region> pieces = own_pieces(context, parts[i].held.at(state), taken, state, jumping);
            if (pieces.empty()) dropped[i] = true;
            moves[i]->own_places.push_back({state, std::move(pieces)});
        }
    }
    return dropped;
}

std::vector<MovementChoice> generate_choices(MovementType kind, const GenerationContext& context) {
    if (kind != MovementType::normal && kind != MovementType::stepping && kind != MovementType::ceiling)
        fail("Unsupported movement generator: " + std::string(codec::enum_name(kind)));
    if (!context.gate && !context.any_start) fail("Generation without a reachability gate needs any_start");
    // Every choice is built from a grounded state, from the launch's transfer table, and ends grounded (a ceiling hit,
    // grind or corner jump cancel is built whole), so nothing generates from mid-air: asking is a bug. Production
    // always has a launch (it is unset only after a ladder tick, which gives no choice).
    if (!context.state.on_ground) fail("Generation runs from grounded states; this one is in the air");
    if (!context.launch) return {};
    // The transfer table's traces start at rest on the launch's feet, at the vertical threshold; a decision in any
    // other state would move differently from them, so it is a bug (a landing always ends at rest, and a grounded
    // scene start must be at rest, prepare_scene).
    require_rest(context, context.launch->feet);
    if (kind == MovementType::normal) return normal_choices(context);
    if (kind == MovementType::stepping) return stepping_choices(context);
    return ceiling_choices(context);
}

}  // namespace pkc
