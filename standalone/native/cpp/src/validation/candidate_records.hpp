// The codec description of a replayed candidate, shared by the replay and the numerical results.
#pragma once

#include "pkc/validation/numerical.hpp"
#include "../codec.hpp"
#include "../program_records.hpp"

namespace pkc::codec {

PKC_RECORD(ReplayResume);
PKC_RECORD(Candidate);

template <class R, class V>
void describe(R& r, V& v, ReplayResume*) {
    v.req("y", r.y);
    v.req("vy", r.vy);
    v.req("onGround", r.on_ground);
    v.req("previousHorizontalCollision", r.previous_horizontal_collision);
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
