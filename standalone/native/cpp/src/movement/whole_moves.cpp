#include "whole_moves.hpp"

#include <utility>

#include "../schema.hpp"
#include "pkc/movement/cases.hpp"

namespace pkc {
namespace {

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

}  // namespace

StartParts start_parts(const SceneGeometry& geometry, double feet, const AirborneStart& start) {
    StartParts out;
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

std::optional<MovementChoice> whole_move(const ScalarState& initial, const StartParts& start, MovementType type,
                                         const FlightEnding& ending, ChoiceParts parts) {
    parts.finite.insert(parts.finite.begin(), start.finite.begin(), start.finite.end());
    parts.cases.insert(parts.cases.begin(), start.cases.begin(), start.cases.end());
    return traced_choice(type, initial, ending.trace, std::move(parts));
}

ChoiceParts landing_parts(const Face& face, std::int64_t t, std::vector<ConstraintRow> rows) {
    ChoiceParts parts;
    parts.finite = {contact_event(face, Axis::y, -1, t, ContactRole::landing)};
    parts.constraints = std::move(rows);
    parts.support = face.name;
    parts.landing_phase = LandingPhase::pre;
    return parts;
}

MovementCase flight_case(EndingKind kind) {
    if (kind == EndingKind::blip) return MovementCase::blip;
    if (kind == EndingKind::blip_up) return MovementCase::blip_up;
    if (kind == EndingKind::corner_blip) return MovementCase::corner_blip;
    if (kind == EndingKind::corner_blip_up) return MovementCase::corner_blip_up;
    fail("A landing has no flight case");
}

CaseEvent flight_event(const FlightEnding& ending, const Face& lower, const Face& higher) {
    const MovementCase c = flight_case(ending.kind);
    const std::int64_t landing = ending.airtime - 1;  // the lower landing's tick
    CaseEvent event = case_event(c, landing, c == MovementCase::blip ? higher.plane : ending.height, higher.name,
                                 {{"landing", landing}, {"grounded", landing + 1}});
    event.lower_height = lower.plane;
    event.higher_height = higher.plane;
    event.lower_face = lower.name;
    event.type = MovementType::stepping;
    return event;
}

ChoiceParts flight_parts(const CaseEvent& event, std::vector<ConstraintRow> rows) {
    ChoiceParts parts;
    parts.cases = {event};
    parts.constraints = std::move(rows);
    if (event.movement_case == MovementCase::blip) parts.support = event.face;
    return parts;
}

MovementCase ground_case(GroundKind kind) {
    return kind == GroundKind::slab_boost  ? MovementCase::slab_boost
           : kind == GroundKind::step_over ? MovementCase::step_over
                                           : MovementCase::normal_step;
}

CaseEvent ground_event(const GroundMove& move, const Face& face) {
    const MovementCase c = ground_case(move.kind);
    const bool jumping = c == MovementCase::slab_boost;
    CaseEvent event = case_event(c, 0, move.target.feet, face.name,
                                 {{jumping ? "beforeJump" : "beforeStep", 0}, {jumping ? "jump" : "hit", 1}});
    if (c == MovementCase::step_over) event.higher_height = face.plane;
    event.type = MovementType::stepping;
    return event;
}

ChoiceParts ground_parts(const GroundMove& move, const Face& face, const CaseEvent& event,
                         std::vector<ConstraintRow> rows) {
    ChoiceParts parts;
    // A slab boost's jump tick ends at the top's height with its rise spent (vertical.cpp), so the one air tick after it
    // lands on the top: one move ending grounded there (the table's trace has the landing). Its landing tick is the jump
    // tick, where the case's own rows already hold it over the top: the landing and the position after are one
    // interaction, split by the position after's rectangles, and the landing contact adds no reach check or rows. A
    // normal step ends grounded on its own tick.
    if (event.movement_case == MovementCase::slab_boost) {
        parts.finite = {contact_event(face, Axis::y, -1, 1, ContactRole::landing)};
        parts.landing_phase = LandingPhase::pre;
    }
    parts.cases = {event};
    parts.constraints = std::move(rows);
    if (move.target.supported) parts.support = face.name;
    return parts;
}

}  // namespace pkc
