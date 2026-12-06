// The anchor adapter's stage services for the search: one task's scene, goal, anchor policy and guide plan.
#pragma once

#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "pkc/program.hpp"
#include "pkc/search/anchors/policy.hpp"
#include "pkc/search/goals.hpp"
#include "pkc/search/ordered_route.hpp"
#include "pkc/value.hpp"

namespace pkc {

// Where a frame stands on the anchors: the first anchor pair it searches, its encounter group's last pair, and the
// tick its span starts at.
struct AnchorCursor {
    std::int64_t schema = 2;
    std::int64_t anchor_index = 0, group_end = 0, span_start = 0;
};

// A next goal: a landing on the group end's anchor face (or the task's face for the finish) after tick after_tick.
struct GoalRequest {
    std::int64_t schema = 2;
    std::string id;
    FaceGoal goal;
    bool terminal = false;
    std::int64_t after_tick = 0;
};

struct GoalBatch {
    std::vector<GoalRequest> requests;
    bool exhausted = false;  // the cursor has no further goals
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

enum class CorridorKind { event_guidance };

// The adapter view a solve runs under, part of its identity: a stage's request and guide, or (schema 1, empty request
// and guide) the whole search's, which names the scene's face table by `faces`.
struct EventCorridor {
    CorridorKind kind = CorridorKind::event_guidance;
    std::int64_t schema = 2;
    std::optional<std::string> faces;
    std::string request, guide;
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
    AnchorAdapter(Scene scene, FaceGoal task, AnchorPolicy anchor_policy, GuidePlan guide_plan,
                  std::shared_ptr<AnchorScene> scene_reader);

    using Candidate = CandidateCheck;

    AnchorCursor initial_cursor(const std::vector<Program>& roots) const;
    std::int64_t group_end(std::int64_t index) const;
    // The next goals from `cursor`; none once `exhausted`.
    GoalBatch next_goals(const AnchorCursor& cursor, const std::vector<Program>& parents, bool exhausted,
                         const std::function<void()>& check) const;
    // Facts for the goal request and cursor.
    StageFacts stage(const GoalRequest& request, const AnchorCursor& cursor) const;
    // The cursor after `child` reached the cursor's group end.
    AnchorCursor advance(const AnchorCursor& cursor, const Program& child) const;
    // The stage view for (request, cursor), bound to `program` (for_node(program) when node_query), as its
    // partial candidate check scoped to each call's scope.
    Candidate candidate(const Program& program, const GoalRequest& request, const AnchorCursor& cursor,
                        bool node_query);

    // The counts the adapter's summary reports, from this adapter's candidate checks.
    std::int64_t event_audits() const { return event_audits_; }
    std::int64_t required_event_rejections() const { return required_event_rejections_; }

private:
    Scene scene_value_;
    FaceGoal task_;
    GuidePlan guide_plan_;
    AnchorPolicy anchor_policy_;
    std::shared_ptr<AnchorScene> scene_;
    std::int64_t event_audits_ = 0, required_event_rejections_ = 0;
};

}  // namespace pkc
