// The anchor adapter's stage services for the search: one adapter's domain, event graph, anchor policy and guide
// plan.
#pragma once

#include <cstdint>
#include <functional>
#include <memory>
#include <string>
#include <vector>

#include "pkc/program.hpp"
#include "pkc/search/anchors/policy.hpp"
#include "pkc/spatial/event_routes.hpp"
#include "pkc/value.hpp"

namespace pkc {

class AnchorAdapter {
public:
    // data, graph, anchor_policy and guide_plan are the adapter's; policy_settings is semantic_settings(anchor_policy).
    AnchorAdapter(RouteDomain data, EventGraph graph, Value anchor_policy, Value guide_plan, Value policy_settings,
                  std::shared_ptr<AnchorScene> scene);

    using Candidate = std::function<Value(const Value& plan, const Value& candidate, const Value& vertical,
                                          const Value& scope)>;

    EventCursor initial_cursor(const std::vector<Program>& roots) const;
    std::int64_t group_end(std::int64_t index) const;
    // The next goals from `cursor`, as {requests, continuation, report}.
    Value next_goals(const EventCursor& cursor, const std::vector<Program>& parents, const Value& continuation,
                     const std::function<void()>& check) const;
    // for_goal(request, cursor)'s facts: {guide, scoreContext, cursor, objective, corridor}.
    Value stage(const Value& request, const EventCursor& cursor) const;
    // advance(cursor, child, observed_route(data, child's profile, witness, after=request's afterTick), request).
    EventCursor advance(const EventCursor& cursor, const Program& child, const Value& witness,
                        const Value& request) const;
    // The stage view for (request, cursor), bound to `program` (for_node(program) when node_query), as its
    // partial candidate check scoped to each call's scope.
    Candidate candidate(const Program& program, const Value& request, const EventCursor& cursor, bool node_query);

    // The counts the adapter's summary reports, from this adapter's candidate checks.
    std::int64_t event_audits() const { return event_audits_; }
    std::int64_t required_event_rejections() const { return required_event_rejections_; }

private:
    RouteDomain data_;
    EventGraph graph_;
    Value guide_plan_, policy_settings_;
    std::vector<std::string> anchors_;
    std::shared_ptr<AnchorScene> scene_;
    std::int64_t event_audits_ = 0, required_event_rejections_ = 0;
};

}  // namespace pkc
