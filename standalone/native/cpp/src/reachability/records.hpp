// Codec descriptions of the reachability gate's records.
#pragma once

#include "pkc/reachability/service.hpp"
#include "pkc/reachability/viability.hpp"
#include "../codec.hpp"
#include "../envelope_records.hpp"
#include "../program_records.hpp"
#include "../screen_records.hpp"

namespace pkc::codec {

template <>
struct EnumNames<ViabilityReason> {
    inline static constexpr std::array<std::pair<ViabilityReason, std::string_view>, 7> values{{
        {ViabilityReason::descending_without_any_first_floor_contact, "descending_without_any_first_floor_contact"},
        {ViabilityReason::grounded_or_rising_continuation, "grounded_or_rising_continuation"},
        {ViabilityReason::mandatory_contacts_after_horizon, "mandatory_contacts_after_horizon"},
        {ViabilityReason::no_outstanding_contact_requirement, "no_outstanding_contact_requirement"},
        {ViabilityReason::possible_first_floor_contact, "possible_first_floor_contact"},
        {ViabilityReason::unknown_scalar_continuation, "unknown_scalar_continuation"},
        {ViabilityReason::unsupported_first_event_scope, "unsupported_first_event_scope"}}};
};

template <>
struct EnumNames<GuideReason> {
    inline static constexpr std::array<std::pair<GuideReason, std::string_view>, 4> values{{
        {GuideReason::behind_decision_point, "behind_decision_point"},
        {GuideReason::entry_against_guide, "entry_against_guide"},
        {GuideReason::closer, "closer"},
        {GuideReason::arrives_away, "arrives_away"}}};
};

template <>
struct EnumNames<GateExclusionReason> {
    inline static constexpr std::array<std::pair<GateExclusionReason, std::string_view>, 1> values{{
        {GateExclusionReason::joint_prerequisites_unreachable, "joint_prerequisites_unreachable"}}};
};

PKC_RECORD(GateMetrics);
PKC_RECORD(GuideProof);
PKC_RECORD(GateExclusion);
PKC_RECORD(FloorExclusion);
PKC_RECORD(Viability);

template <class R, class V>
void describe(R& m, V& v, GateMetrics*) {
    v.extra(m.counts);
}

template <class R, class V>
void describe(R& p, V& v, GuideProof*) {
    v.req("reason", p.reason);
    v.opt("side", p.side);
    v.opt("need", p.need);
    v.opt("margin", p.margin);
    v.opt("measures", p.measures);
}

template <class R, class V>
void describe(R& e, V& v, GateExclusion*) {
    v.opt("owner", e.owner);
    v.opt("role", e.role);
    v.opt("reason", e.reason);
    v.req("frame", e.frame);
    v.opt("horizontal", e.horizontal);
    v.req("input", e.input);
    v.req("proof", e.proof);
    v.opt("cases", e.cases);
}

template <class R, class V>
void describe(R& f, V& v, FloorExclusion*) {
    v.req("face", f.face);
    v.req("top", f.top);
    v.req("checkedInputs", f.checked_inputs);
    v.req("maxFeetY", f.max_feet_y);
    v.req("firstExclusion", f.first_exclusion);
}

template <class R, class V>
void describe(R& d, V& v, Viability*) {
    v.req("dead", d.dead);
    v.req("reason", d.reason);
    v.opt("remaining", d.remaining);
    v.opt("face", d.face);
    v.opt("input", d.input);
    v.opt("through", d.through);
    v.opt("enabledTypes", d.enabled_types);
    v.opt("floorExclusions", d.floor_exclusions);
    v.opt("justification", d.justification);
}

}  // namespace pkc::codec
