// Codec descriptions of event-route sessions and their saved state.
#pragma once

#include <cstdint>
#include <optional>
#include <string>
#include <vector>

#include "pkc/search/anchors/policy.hpp"
#include "pkc/search/bounds/remaining.hpp"
#include "pkc/search/dfs_state.hpp"
#include "pkc/spatial/event_routes.hpp"
#include "../envelope_records.hpp"
#include "../screen_records.hpp"
#include "../reachability/records.hpp"
#include "application_internal.hpp"
#include "dfs_state_records.hpp"

namespace pkc {

namespace codec {

template <>
struct EnumNames<PostAlarm> {
    inline static constexpr std::array<std::pair<PostAlarm, std::string_view>, 2> values{{
        {PostAlarm::ipopt, "ipopt"}, {PostAlarm::pipeline, "pipeline"}}};
};

template <>
struct EnumNames<EventSearchKind> {
    inline static constexpr std::array<std::pair<EventSearchKind, std::string_view>, 1> values{{
        {EventSearchKind::event_route_search, "event_route_search"}}};
};

PKC_RECORD(CheckpointIdentity);
PKC_RECORD(CompilerSummary);
PKC_RECORD(GateSummary);
PKC_RECORD(RouteAllocation);
PKC_RECORD(SpanTurns);

template <>
struct EnumNames<WitnessReplayReason> {
    inline static constexpr std::array<std::pair<WitnessReplayReason, std::string_view>, 1> values{{
        {WitnessReplayReason::vertical_replay, "vertical_replay"}}};
};

PKC_RECORD(WitnessReplay);
PKC_RECORD(EventSearchState);
PKC_RECORD(SearchTask);

template <class R, class V>
void describe(R& t, V& v, SearchTask*) {
    v.req("scene", t.scene);
    v.req("goal", t.goal);
    v.req("caps", t.caps);
}

template <class R, class V>
void describe(R& c, V& v, CheckpointIdentity*) {
    v.req("initialJumpInputs", c.initial_jump_inputs);
    v.req("searchHorizon", c.search_horizon);
}

template <class R, class V>
void describe(R& c, V& v, CompilerSummary*) {
    v.req("calls", c.calls);
    v.req("elapsedSeconds", c.elapsed_seconds);
}

template <class R, class V>
void describe(R& g, V& v, GateSummary*) {
    v.req("checked", g.checked);
    v.req("excluded", g.excluded);
    v.req("exclusions", g.exclusions);
    v.req("metrics", g.metrics);
    v.req("relaxation", g.relaxation);
}

template <class R, class V>
void describe(R& a, V& v, RouteAllocation*) {
    v.req("calls", a.calls);
    v.req("expanded", a.expanded);
    v.req("termination", a.termination);
    v.req("beforeDepth", a.before_depth);
    v.req("afterDepth", a.after_depth);
    v.req("advanced", a.advanced);
}

template <class R, class V>
void describe(R& t, V& v, SpanTurns*) {
    v.req("ordinary", t.ordinary);
    v.req("turnaround", t.turnaround);
    v.req("outcomes", t.outcomes);
    v.req("solverSeconds", t.solver_seconds);
    v.req("rawDistances", t.raw_distances);
    v.req("shiftedDistances", t.shifted_distances);
    v.req("replayFlips", t.replay_flips);
    v.req("selected", t.selected);
    v.req("wrapperCalls", t.wrapper_calls);
    v.req("workerLaunches", t.worker_launches);
    v.req("feasibleSeedReturns", t.feasible_seed_returns);
}

template <class R, class V>
void describe(R& w, V& v, WitnessReplay*) {
    v.req("passed", w.passed);
    v.opt("reason", w.reason);
    v.opt("scalarFeasible", w.scalar_feasible);
    v.opt("supports", w.supports);
    v.opt("geometry", w.geometry);
    v.opt("exactHorizontalReplay", w.exact_horizontal_replay);
    v.opt("ticks", w.ticks);
    v.opt("threshold", w.threshold);
    v.opt("objective", w.objective);
    v.opt("objectiveHasY", w.objective_has_y);
    v.opt("model", w.model);
}

template <class R, class V, class D>
void describe_event_search_state(R& s, V& v, D& dfs) {
    v.req("schema", s.schema);
    v.req("kind", s.kind);
    v.req("context", s.context);
    v.req("domain", s.domain);
    v.req("graph", s.graph);
    v.req("dfs", dfs);
    v.req("initialRoots", s.initial_roots);
    v.req("task", s.task);
    v.req("best", s.best);
    v.req("sessions", s.sessions);
    v.req("allocations", s.allocations);
    v.opt("motion", s.motion);
    v.opt("anchorPolicy", s.anchor_policy);
    v.opt("guidePlan", s.guide_plan);
}

template <class R, class V>
void describe(R& s, V& v, EventSearchState*) {
    describe_event_search_state(s, v, s.dfs);
}

}  // namespace codec
}  // namespace pkc
