// The codec descriptions of a node solve's result and its witness.
#pragma once

#include "pkc/search/ordered_route.hpp"
#include "../codec.hpp"
#include "../scene/records.hpp"
#include "../validation/candidate_records.hpp"

namespace pkc::codec {

PKC_RECORD(RouteBest);
PKC_RECORD(SolveResult);

template <class R, class V>
void describe(R& b, V& v, RouteBest*) {
    v.req("allocation", b.allocation);
    v.req("cost", b.cost);
    v.req("candidate", b.candidate);
    v.req("problemHash", b.problem_hash);
    v.req("plan", b.plan);
    v.opt("groundRunTicks", b.ground_run_ticks);
    v.opt("route", b.route);
}

template <class R, class V>
void describe(R& r, V& v, SolveResult*) {
    v.req("status", r.status);
    v.req("best", r.best);
    v.req("lowerBound", r.lower_bound);
    v.req("minimumProven", r.minimum_proven);
    v.req("unresolved", r.unresolved);
    v.req("unknownAttempts", r.unknown_attempts);
    v.req("attempts", r.attempts);
    v.req("backtracks", r.backtracks);
    v.req("unresolvedEqualCost", r.unresolved_equal_cost);
    v.req("termination", r.termination);
    v.req("elapsedSeconds", r.elapsed_seconds);
    v.req("searchPolicy", r.search_policy);
    v.req("source", r.source);
    v.req("validationLevel", r.validation_level);
    v.req("gameReplay", r.game_replay);
    v.opt("mandatoryGroundTicks", r.mandatory_ground_ticks);
}

}  // namespace pkc::codec
