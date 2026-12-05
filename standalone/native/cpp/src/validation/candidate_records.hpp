// The codec descriptions of a replayed candidate, shared by the replay and the numerical results, and of a
// vertical schedule check.
#pragma once

#include "pkc/validation/numerical.hpp"
#include "pkc/validation/vertical.hpp"
#include "../codec.hpp"
#include "../coefficient_records.hpp"
#include "../program_records.hpp"
#include "../scene/records.hpp"

namespace pkc::codec {

template <>
struct EnumNames<CandidateModel> {
    inline static constexpr std::array<std::pair<CandidateModel, std::string_view>, 1> values{{
        {CandidateModel::relaxed_disk, "relaxed_disk"}}};
};

PKC_RECORD(ReplayResume);
PKC_RECORD(ContactMiss);
PKC_RECORD(WrongSideContact);
PKC_RECORD(PatternMismatch);
PKC_RECORD(CapMismatch);

template <>
struct EnumNames<MovementMismatchReason> {
    inline static constexpr std::array<std::pair<MovementMismatchReason, std::string_view>, 2> values{{
        {MovementMismatchReason::ground_schedule, "ground_schedule"},
        {MovementMismatchReason::horizontal_collision_schedule, "horizontal_collision_schedule"}}};
};

PKC_RECORD(MovementMismatch);
PKC_RECORD(Candidate);
PKC_RECORD(VerticalCheck);

template <class R, class V>
void describe(R& r, V& v, ReplayResume*) {
    v.req("y", r.y);
    v.req("vy", r.vy);
    v.req("onGround", r.on_ground);
    v.req("previousHorizontalCollision", r.previous_horizontal_collision);
}

template <class R, class V>
void describe(R& m, V& v, ContactMiss*) {
    v.req("state", m.state);
    v.req("axis", m.axis);
    v.req("shortBy", m.short_by);
}

template <class R, class V>
void describe(R& w, V& v, WrongSideContact*) {
    v.req("state", w.state);
    v.req("axis", w.axis);
    v.req("violation", w.violation);
}

template <class R, class V>
void describe(R& m, V& v, PatternMismatch*) {
    v.req("tick", m.tick);
    v.req("axis", m.axis);
    v.req("incoming", m.incoming);
    v.req("branch", m.branch);
}

template <class R, class V>
void describe(R& m, V& v, CapMismatch*) {
    v.req("tick", m.tick);
    v.req("axis", m.axis);
    v.req("raw", m.raw);
    v.req("branch", m.branch);
}

template <class R, class V>
void describe(R& m, V& v, MovementMismatch*) {
    v.req("state", m.state);
    v.req("reason", m.reason);
}

template <class R, class V>
void describe(R& c, V& v, VerticalCheck*) {
    v.req("feasible", c.feasible);
    v.req("vertical", c.vertical);
    v.req("y", c.y);
    v.req("vy", c.vy);
    v.req("onGround", c.on_ground);
}

template <class R, class V>
void describe(R& c, V& v, Candidate*) {
    v.req("feasible", c.feasible);
    v.req("violation", c.violation);
    v.req("worstConstraint", c.worst_constraint);
    v.req("objective", c.objective);
    v.req("missedContacts", c.missed_contacts);
    v.req("wrongSideContacts", c.wrong_side_contacts);
    v.req("patternMismatches", c.pattern_mismatches);
    v.req("yaw", c.yaw);
    v.req("positions", c.positions);
    v.req("velocity", c.velocity);
    v.opt("movementMismatches", c.movement_mismatches);
    v.opt("horizontalCollision", c.horizontal_collision);
    v.opt("ladderPattern", c.ladder_pattern);
    v.opt("ladderPatternMismatches", c.ladder_pattern_mismatches);
    v.opt("y", c.y);
    v.opt("vy", c.vy);
    v.opt("onGround", c.on_ground);
    v.opt("verticalFailures", c.vertical_failures);
    v.opt("resume", c.resume);
    v.opt("controls", c.controls);
    v.opt("model", c.model);
    v.opt("rawMovement", c.raw_movement);
    v.opt("movement", c.movement);
    v.opt("friction", c.friction);
}

}  // namespace pkc::codec
