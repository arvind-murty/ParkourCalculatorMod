// The codec descriptions of the anchor policy, the guide plan, its point classifications and the time bounds.
#pragma once

#include "pkc/search/anchors/policy.hpp"
#include "pkc/search/bounds/remaining.hpp"
#include "../../codec.hpp"
#include "../../program_records.hpp"
#include "../../screen_records.hpp"

namespace pkc::codec {

template <>
struct EnumNames<TransferBoundStatus> {
    inline static constexpr std::array<std::pair<TransferBoundStatus, std::string_view>, 2> values{{
        {TransferBoundStatus::unknown, "unknown"}, {TransferBoundStatus::bounded, "bounded"}}};
};

template <>
struct EnumNames<CoverPhase> {
    inline static constexpr std::array<std::pair<CoverPhase, std::string_view>, 3> values{{
        {CoverPhase::pre_or_post, "pre_or_post"}, {CoverPhase::pre, "pre"}, {CoverPhase::post, "post"}}};
};

template <>
struct EnumNames<TransferBoundReason> {
    inline static constexpr std::array<std::pair<TransferBoundReason, std::string_view>, 6> values{{
        {TransferBoundReason::no_ordinary_profile, "no_ordinary_profile"},
        {TransferBoundReason::no_shortening_ceiling_height_window, "no_shortening_ceiling_height_window"},
        {TransferBoundReason::shortening_ceiling_not_excluded, "shortening_ceiling_not_excluded"},
        {TransferBoundReason::shortening_ceilings_unreachable, "shortening_ceilings_unreachable"},
        {TransferBoundReason::unknown_launch_enclosure, "unknown_launch_enclosure"},
        {TransferBoundReason::unknown_scalar_approach, "unknown_scalar_approach"}}};
};

template <>
struct EnumNames<TransferTermReason> {
    inline static constexpr std::array<std::pair<TransferTermReason, std::string_view>, 3> values{{
        {TransferTermReason::future_transfer, "future_transfer"},
        {TransferTermReason::grounded_source, "grounded_source"},
        {TransferTermReason::paid_transfer_inputs, "paid_transfer_inputs"}}};
};

template <>
struct EnumNames<RemainingReason> {
    inline static constexpr std::array<std::pair<RemainingReason, std::string_view>, 2> values{{
        {RemainingReason::partial_unknown_landing_enclosure, "partial_unknown_landing_enclosure"},
        {RemainingReason::relaxed_remaining_time, "relaxed_remaining_time"}}};
};

template <>
struct EnumNames<TransferAssumption> {
    inline static constexpr std::array<std::pair<TransferAssumption, std::string_view>, 1> values{{
        {TransferAssumption::hard_transfer_without_stepping, "hard_transfer_without_stepping"}}};
};

template <>
struct EnumNames<CeilingDomain> {
    inline static constexpr std::array<std::pair<CeilingDomain, std::string_view>, 1> values{{
        {CeilingDomain::disabled, "disabled"}}};
};

template <>
struct EnumNames<TransferStructureReason> {
    inline static constexpr std::array<std::pair<TransferStructureReason, std::string_view>, 6> values{{
        {TransferStructureReason::intermediate_support_between_anchors, "intermediate_support_between_anchors"},
        {TransferStructureReason::jump_after_target_arrival, "jump_after_target_arrival"},
        {TransferStructureReason::missing_transfer_jump, "missing_transfer_jump"},
        {TransferStructureReason::multiple_transfer_impulses, "multiple_transfer_impulses"},
        {TransferStructureReason::return_after_target_arrival, "return_after_target_arrival"},
        {TransferStructureReason::stepping_during_hard_transfer, "stepping_during_hard_transfer"}}};
};

PKC_RECORD(MotionBound);
PKC_RECORD(CeilingCheck);
PKC_RECORD(TransferBound);
PKC_RECORD(TransferTerm);
PKC_RECORD(CoverSegment);
PKC_RECORD(RemainingBound);
PKC_RECORD(TransferStructure);
PKC_RECORD(SearchCaps);

template <class R, class V>
void describe(R& c, V& v, SearchCaps*) {
    v.opt("maxJumps", c.max_jumps);
    v.opt("maxTotalRunTicks", c.max_total_run_ticks);
    v.opt("maxRunTicksPerJump", c.max_run_ticks_per_jump);
    v.opt("initialJumpInputs", c.initial_jump_inputs);
}

template <class R, class V>
void describe(R& t, V& v, TransferStructure*) {
    v.req("version", t.version);
    v.req("valid", t.valid);
    v.req("reason", t.reason);
    v.req("source", t.source);
    v.req("target", t.target);
    v.req("spanStart", t.span_start);
    v.req("preparationThrough", t.preparation_through);
    v.req("preparationJumps", t.preparation_jumps);
    v.req("transferJumps", t.transfer_jumps);
    v.req("arrival", t.arrival);
    v.req("transferSteppingInputs", t.transfer_stepping_inputs);
    v.req("assumption", t.assumption);
}

template <class R, class V>
void describe(R& t, V& v, TransferTerm*) {
    v.req("source", t.source);
    v.req("target", t.target);
    v.req("ticks", t.ticks);
    v.req("reason", t.reason);
    v.req("proof", t.proof);
}

template <class R, class V>
void describe(R& s, V& v, CoverSegment*) {
    v.req("source", s.source);
    v.req("target", s.target);
    v.req("distance", s.distance);
}

template <class R, class V>
void describe(R& b, V& v, RemainingBound*) {
    v.req("remainingTicks", b.remaining_ticks);
    v.req("horizontalTicks", b.horizontal_ticks);
    v.req("verticalTicks", b.vertical_ticks);
    v.req("transferTerms", b.transfer_terms);
    v.req("proofIds", b.proof_ids);
    v.req("reason", b.reason);
    v.req("distanceLowerBound", b.distance_lower_bound);
    v.req("movementUpperBound", b.movement_upper_bound);
    v.req("segments", b.segments);
    v.req("guideDistanceEstimate", b.guide_distance_estimate);
}

template <class R, class V>
void describe(R& c, V& v, CeilingCheck*) {
    v.req("face", c.face);
    v.req("input", c.input);
    v.req("status", c.status);
    v.req("proof", c.proof);
}

template <class R, class V>
void describe(R& t, V& v, TransferBound*) {
    v.req("version", t.version);
    v.req("source", t.source);
    v.req("target", t.target);
    v.req("sourcePlane", t.source_plane);
    v.req("sourceCover", t.source_cover);
    v.req("threshold", t.threshold);
    v.req("assumption", t.assumption);
    v.req("ticks", t.ticks);
    v.req("status", t.status);
    v.req("proofIds", t.proof_ids);
    v.req("ceilings", t.ceilings);
    v.opt("ordinaryTicks", t.ordinary_ticks);
    v.opt("ceilingDomain", t.ceiling_domain);
    v.opt("reason", t.reason);
    v.req("id", t.id);
}
PKC_RECORD(TurnaroundSettings);
PKC_RECORD(BackwardRules);

template <>
struct EnumNames<RuleMode> {
    inline static constexpr std::array<std::pair<RuleMode, std::string_view>, 3> values{{
        {RuleMode::off, "off"}, {RuleMode::count, "count"}, {RuleMode::on, "on"}}};
};

template <class R, class V>
void describe(R& m, V& v, MotionBound*) {
    v.opt("storedSpeedNorm", m.stored_speed_norm);
    v.opt("movementAfterSupportCheck", m.movement_after_support_check);
    v.opt("groundMagnitude", m.ground_magnitude);
}
PKC_RECORD(AnchorPolicy);
PKC_RECORD(GuideTurn);

template <class R, class V>
void describe(R& t, V& v, TurnaroundSettings*) {
    v.req("degrees", t.degrees);
    v.req("spatialMargin", t.spatial_margin);
}

template <class R, class V>
void describe(R& b, V& v, BackwardRules*) {
    v.req("closer", b.closer);
    v.opt("closerMargin", b.closer_margin);
    v.req("arrivesAway", b.arrives_away);
    v.opt("awayMargin", b.away_margin);
}

template <class R, class V>
void describe(R& p, V& v, AnchorPolicy*) {
    v.req("version", p.version);
    v.req("anchors", p.anchors);
    v.req("turnaround", p.turnaround);
    v.opt("backwardRules", p.backward_rules);
    v.req("solveEveryDecisionLevels", p.solve_every_decision_levels);
    v.req("feasibilityPolicy", p.feasibility_policy);
    v.req("observability", p.observability);
}
PKC_RECORD(EncounterGroup);
PKC_RECORD(GuidePlan);

template <class R, class V>
void describe(R& g, V& v, EncounterGroup*) {
    v.req("first", g.first);
    v.req("last", g.last);
    v.req("anchors", g.anchors);
    v.req("members", g.members);
    v.req("landings", g.landings);
}
PKC_RECORD(TurnDistance);
PKC_RECORD(GuideClassification);

template <class R, class V>
void describe(R& t, V& v, GuideTurn*) {
    v.req("version", t.version);
    v.req("index", t.index);
    v.req("anchor", t.anchor);
    v.req("S", t.s);
    v.req("E", t.e);
    v.req("N", t.n);
    v.req("angleDegrees", t.angle_degrees);
    v.req("normal", t.normal);
    v.req("offset", t.offset);
    v.req("margin", t.margin);
    v.req("units", t.units);
    v.req("footprint", t.footprint);
    v.req("spans", t.spans);
    v.req("id", t.id);
}

template <class R, class V>
void describe(R& g, V& v, GuidePlan*) {
    v.req("version", g.version);
    v.req("anchors", g.anchors);
    v.req("sets", g.sets);
    v.req("points", g.points);
    v.req("covers", g.covers);
    v.req("coverPhase", g.cover_phase);
    v.req("turns", g.turns);
    v.req("id", g.id);
    v.opt("groups", g.groups);
}

template <class R, class V>
void describe(R& d, V& v, TurnDistance*) {
    v.req("boundary", d.boundary);
    v.req("rawDistance", d.raw_distance);
    v.req("shiftedDistance", d.shifted_distance);
    v.req("inside", d.inside);
}

template <class R, class V>
void describe(R& c, V& v, GuideClassification*) {
    v.req("version", c.version);
    v.req("guide", c.guide);
    v.req("span", c.span);
    v.req("point", c.point);
    v.req("isTurnaround", c.is_turnaround);
    v.req("distances", c.distances);
}

}  // namespace pkc::codec
