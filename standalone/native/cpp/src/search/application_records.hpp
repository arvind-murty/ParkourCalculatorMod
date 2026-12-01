// The event route search's saved state between sessions, and its codec descriptions.
#pragma once

#include <cstdint>
#include <optional>
#include <string>
#include <vector>

#include "pkc/search/anchors/policy.hpp"
#include "pkc/search/bounds/remaining.hpp"
#include "pkc/search/dfs_state.hpp"
#include "pkc/spatial/event_routes.hpp"
#include "../reachability/records.hpp"
#include "application_internal.hpp"
#include "dfs_state_records.hpp"

namespace pkc {

// One session's DFS run as the event search's route attempts record it.
struct RouteAllocation {
    std::int64_t calls = 0, expanded = 0;
    std::string termination;
    std::int64_t before_depth = -1, after_depth = -1;  // the deepest stack frame's index, -1 with none
    bool advanced = false;
};

// The event route search's state: the domain and event graph it searches, the request it solves, the last session's
// DFS state (absent before the first) and the sessions' allocations.
struct EventSearchState {
    std::int64_t schema = 2;
    std::string kind = "event_route_search", context;
    RouteDomain domain;
    EventGraph graph;
    Nullable<DfsState> dfs;
    Nullable<std::vector<Program>> initial_roots;
    Value effective_request;  // the request as given, which a resumed run solves again
    Nullable<Incumbent> best;
    std::int64_t sessions = 0;
    std::vector<RouteAllocation> allocations;
    std::optional<MotionBound> motion;
    std::optional<AnchorPolicy> anchor_policy;
    std::optional<GuidePlan> guide_plan;
};

namespace codec {

PKC_RECORD(CheckpointIdentity);
PKC_RECORD(CompilerSummary);
PKC_RECORD(GateSummary);
PKC_RECORD(InteractionProof);
PKC_RECORD(InteractionQuery);
PKC_RECORD(InteractionWindow);
PKC_RECORD(RouteAllocation);
PKC_RECORD(SpanTurns);
PKC_RECORD(WitnessReplay);
PKC_RECORD(EventSearchState);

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
void describe(R& w, V& v, InteractionWindow*) {
    v.req("tick", w.tick);
    v.req("phase", w.phase);
}

template <class R, class V>
void describe(R& q, V& v, InteractionQuery*) {
    v.req("box", q.box);
    v.req("role", q.role);
    v.opt("interior", q.interior);
    v.opt("owner", q.owner);
    v.req("windows", q.windows);
}

template <class R, class V>
void describe(R& p, V& v, InteractionProof*) {
    v.req("policy", p.policy);
    v.req("id", p.id);
    v.req("context", p.context);
    v.req("role", p.role);
    v.req("ruledOut", p.ruled_out);
    v.req("status", p.status);
    v.req("reason", p.reason);
    v.req("phases", p.phases);
    v.req("owner", p.owner);
    v.req("interior", p.interior);
    v.req("invalidation", p.invalidation);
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

template <class R, class V>
void describe(R& s, V& v, EventSearchState*) {
    v.req("schema", s.schema);
    v.req("kind", s.kind);
    v.req("context", s.context);
    v.req("domain", s.domain);
    v.req("graph", s.graph);
    v.req("dfs", s.dfs);
    v.req("initialRoots", s.initial_roots);
    v.req("effectiveRequest", s.effective_request);
    v.req("best", s.best);
    v.req("sessions", s.sessions);
    v.req("allocations", s.allocations);
    v.opt("motion", s.motion);
    v.opt("anchorPolicy", s.anchor_policy);
    v.opt("guidePlan", s.guide_plan);
}

}  // namespace codec
}  // namespace pkc
