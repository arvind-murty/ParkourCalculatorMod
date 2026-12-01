// The anchor adapter's stage services for the search: one adapter's domain, event graph, anchor policy and guide
// plan.
#pragma once

#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "pkc/program.hpp"
#include "pkc/search/anchors/policy.hpp"
#include "pkc/search/ordered_route.hpp"
#include "pkc/spatial/event_routes.hpp"
#include "pkc/value.hpp"

namespace pkc {

struct GoalConnector {
    std::vector<std::string> entry, exit;  // the cursor's and the event's attachments
};

// A next goal: reach the event's goal after tick after_tick.
struct GoalRequest {
    std::int64_t schema = 1;
    std::string id, event;
    GoalSpec goal;
    bool terminal = false;
    Array commitments, semantic_prefix;
    std::int64_t after_tick = 0;
    GoalConnector connector;
    std::optional<bool> local_setup_alias;  // a current-support hop the movement source already covers
};

struct GoalBatch {
    std::vector<GoalRequest> requests;
    Value continuation;
    std::int64_t expansions = 0, materializations = 0;
};

// The guide a stage searches: the guide points from its first pair through its group's target, and that target.
struct StageGuide {
    std::int64_t version = 1;
    std::string id;  // the guide plan's id and the stage's first pair
    std::vector<GuidePoint> points;
    GuidePoint target{};
    bool hard_constraints = false;
};

// The adapter view a solve runs under, part of its identity.
struct EventCorridor {
    std::string kind = "event_guidance";
    std::int64_t schema = 1;
    std::string domain_id, request, guide;
};

// A goal's stage: its guide, score context, progress objective and the corridor that names its adapter.
struct StageFacts {
    StageGuide guide;
    std::string score_context;  // digest of the request, guide, objective and policy settings
    Objective objective;
    EventCorridor corridor;
};

Value to_value(const GoalRequest& request);

class AnchorAdapter {
public:
    // data, graph, anchor_policy and guide_plan are the adapter's; policy_settings is semantic_settings(anchor_policy).
    AnchorAdapter(RouteDomain data, EventGraph graph, const AnchorPolicy& anchor_policy, GuidePlan guide_plan,
                  Value policy_settings,
                  std::shared_ptr<AnchorScene> scene);

    using Candidate = CandidateCheck;

    EventCursor initial_cursor(const std::vector<Program>& roots) const;
    std::int64_t group_end(std::int64_t index) const;
    // The next goals from `cursor`.
    GoalBatch next_goals(const EventCursor& cursor, const std::vector<Program>& parents, const Value& continuation,
                         const std::function<void()>& check) const;
    // for_goal(request, cursor)'s facts.
    StageFacts stage(const GoalRequest& request, const EventCursor& cursor) const;
    // advance(cursor, child, observed_route(data, child's profile, witness, after=request's afterTick), request).
    EventCursor advance(const EventCursor& cursor, const Program& child, const RouteBest& witness,
                        const GoalRequest& request) const;
    // The stage view for (request, cursor), bound to `program` (for_node(program) when node_query), as its
    // partial candidate check scoped to each call's scope.
    Candidate candidate(const Program& program, const GoalRequest& request, const EventCursor& cursor,
                        bool node_query);

    // The counts the adapter's summary reports, from this adapter's candidate checks.
    std::int64_t event_audits() const { return event_audits_; }
    std::int64_t required_event_rejections() const { return required_event_rejections_; }

private:
    RouteDomain data_;
    EventGraph graph_;
    GuidePlan guide_plan_;
    Value policy_settings_;
    std::vector<std::string> anchors_;
    std::shared_ptr<AnchorScene> scene_;
    std::int64_t event_audits_ = 0, required_event_rejections_ = 0;
};

}  // namespace pkc
