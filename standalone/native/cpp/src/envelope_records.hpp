// The field lists of the reachable envelopes and the reachability verdicts, shared by their JSON conversions.
#pragma once

#include "codec.hpp"
#include "numerics/records.hpp"
#include "pkc/envelopes.hpp"

namespace pkc::codec {

PKC_RECORD(SpaceBox);
PKC_RECORD(PhaseBoxes);
PKC_RECORD(ReachContradiction);
PKC_RECORD(Envelopes);
PKC_RECORD(RowRequirement);
PKC_RECORD(ReachVerdict);

template <class R, class V>
void describe(R& b, V& v, SpaceBox*) {
    v.req("X", b.x);
    v.req("Y", b.y);
    v.req("Z", b.z);
}

template <class R, class V>
void describe(R& p, V& v, PhaseBoxes*) {
    v.req("Y", p.y);
    v.req("X", p.x);
    v.req("Z", p.z);
}

template <class R, class V>
void describe(R& c, V& v, ReachContradiction*) {
    v.req("state", c.state);
    v.opt("axis", c.axis);
    v.opt("previousState", c.previous_state);
    v.req("reason", c.reason);
    v.opt("gap", c.gap);
    v.opt("travelUpperBound", c.travel_upper_bound);
}

template <class R, class V>
void describe(R& e, V& v, Envelopes*) {
    v.req("states", e.states);
    v.req("phases", e.phases);
    v.req("velocities", e.velocities);
    v.req("contradiction", e.contradiction);
    v.req("radii", e.radii);
    v.req("origin", e.origin);
    v.opt("model", e.model);
    v.opt("modelKey", e.model_key);
}

template <class R, class V>
void describe(R& r, V& v, RowRequirement*) {
    v.req("cmp", r.cmp);
    v.req("rhs", r.rhs);
}

template <class R, class V>
void describe(R& r, V& v, ReachVerdict*) {
    v.req("ruledOut", r.ruled_out);
    v.req("reason", r.reason);
    v.opt("state", r.state);
    v.opt("previousState", r.previous_state);
    v.opt("tick", r.tick);
    v.opt("phase", r.phase);
    v.opt("axis", r.axis);
    v.opt("reachable", r.reachable);
    v.opt("required", r.required);
    v.opt("gap", r.gap);
    v.opt("travelUpperBound", r.travel_upper_bound);
    v.opt("relaxation", r.relaxation);
    v.opt("status", r.status);
    v.opt("solids", r.solids);
    v.opt("alternatives", r.alternatives);
}

}  // namespace pkc::codec
