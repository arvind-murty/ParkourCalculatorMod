// The anchor adapter's stage services.
#include "pkc/search/anchors/adapter.hpp"

#include <algorithm>
#include <stdexcept>

#include "../../schema.hpp"
#include "../../value_ops.hpp"
#include "adapter_records.hpp"
#include "pkc/canonical.hpp"
#include "pkc/program.hpp"

namespace pkc {
namespace {

FilterVerdict audit_verdict(const Audit& a) {  // a failed audit's verdict
    FilterVerdict verdict;
    verdict.accepted = !a.reason;
    verdict.reason = std::optional<AnchorFilterReason>{a.reason};
    verdict.visits = VerdictVisits{1, std::optional<std::string>{a.visits.current}, a.visits.departed, a.visits.valid};
    verdict.reached = a.reached;
    verdict.ticks = a.ticks;
    verdict.alternatives.emplace();
    return verdict;
}

// An accepted verdict on the required events.
FilterVerdict events_verdict(bool required, bool task, EventValidation validation) {
    FilterVerdict verdict;
    verdict.accepted = true;
    verdict.required_events_satisfied = required;
    verdict.task_satisfied = task;
    verdict.validation = validation;
    verdict.alternatives.emplace();
    return verdict;
}

}  // namespace

Value to_value(const GoalRequest& request) { return codec::encode(request); }

AnchorAdapter::AnchorAdapter(Scene scene, FaceGoal task, AnchorPolicy anchor_policy, GuidePlan guide_plan,
                             std::shared_ptr<AnchorScene> scene_reader)
    : scene_value_(std::move(scene)),
      task_(std::move(task)),
      guide_plan_(std::move(guide_plan)),
      anchor_policy_(std::move(anchor_policy)),
      scene_(std::move(scene_reader)) {}

std::int64_t AnchorAdapter::group_end(std::int64_t index) const {
    // The last pair of the encounter group holding pair `index`; a frame searches the whole group.
    for (const EncounterGroup& g : guide_plan_.groups.value())
        if (g.first <= index && index <= g.last) return g.last;
    throw std::runtime_error("No encounter group holds pair " + std::to_string(index));
}

AnchorCursor AnchorAdapter::initial_cursor(const std::vector<Program>& roots) const {
    std::vector<Audit> checks;
    for (const Program& p : roots) checks.push_back(scene_->audit(p, anchor_policy_.anchors));
    bool same = true;
    for (const auto& a : checks) same = same && a.reached == checks.front().reached;
    if (std::any_of(checks.begin(), checks.end(), [](const Audit& a) { return a.reason.has_value(); }) || !same ||
        checks.empty())
        throw std::invalid_argument("Anchor roots violate ordered/no-return domain");
    AnchorCursor cursor;
    cursor.anchor_index = checks.front().reached;
    cursor.group_end = group_end(cursor.anchor_index);
    cursor.span_start = cursor.anchor_index ? checks.front().ticks.back() : 0;
    return cursor;
}

GoalBatch AnchorAdapter::next_goals(const AnchorCursor& cursor, const std::vector<Program>& parents,
                                    bool exhausted, const std::function<void()>& check) const {
    if (exhausted) return {{}, true, 0, 0};
    check();
    // One request per frame: a landing on the group's end anchor face, or on the task's face for the finish.
    const std::int64_t end = cursor.group_end;
    const bool terminal = end == static_cast<std::int64_t>(anchor_policy_.anchors.size());
    const std::string target = terminal ? task_.face : anchor_policy_.anchors[static_cast<std::size_t>(end)];
    std::int64_t after = parents.front().profile.duration;
    for (const Program& p : parents) after = std::min(after, p.profile.duration);
    GoalRequest request;
    request.id = "anchor-request:" + digest(array({codec::encode(cursor), text(target)}));
    request.goal = FaceGoal{GoalKind::landing, target};
    request.terminal = terminal;
    request.after_tick = after;
    GoalBatch batch;
    batch.requests.push_back(std::move(request));
    batch.exhausted = true;
    batch.materializations = 1;
    return batch;
}

// Contract: docs/design/ANCHOR_POLICY_DECISIONS.md#guide-recursion-and-objective
StageFacts AnchorAdapter::stage(const GoalRequest& request, const AnchorCursor& cursor) const {
    const std::int64_t span = cursor.anchor_index, end = cursor.group_end;
    const std::vector<GuidePoint>& points = guide_plan_.points;
    const auto size = static_cast<std::int64_t>(points.size());
    if (end + 1 >= size) throw std::out_of_range("The cursor's group ends past the guide points");
    const auto first = std::clamp<std::int64_t>(span, 0, size), last = std::clamp<std::int64_t>(end + 2, first, size);
    const std::string id = guide_plan_.id + ":" + std::to_string(span);
    StageGuide guide;
    guide.id = id;
    guide.points.assign(points.begin() + first, points.begin() + last);
    guide.target = points[static_cast<std::size_t>(end + 1)];
    const Objective objective = onward_objective(guide_plan_, end, scene_value_.objective);
    const std::string score_context =
        digest(object({{"request", to_value(request)}, {"guide", codec::encode(guide)},
                       {"objective", to_value(objective)}, {"policy", semantic_settings(anchor_policy_)}}));
    EventCorridor corridor;
    corridor.request = request.id;
    corridor.guide = id;
    return {std::move(guide), score_context, objective, std::move(corridor)};
}

AnchorCursor AnchorAdapter::advance(const AnchorCursor& cursor, const Program& child) const {
    AnchorCursor result;
    result.anchor_index = cursor.group_end + 1;
    result.group_end = group_end(result.anchor_index);
    result.span_start = child.profile.duration;
    return result;
}

AnchorAdapter::Candidate AnchorAdapter::candidate(const Program& program, const GoalRequest& request,
                                                   const AnchorCursor& cursor, bool node_query) {
    const auto anchors = static_cast<std::int64_t>(anchor_policy_.anchors.size());
    // A group-end arrival must have visited every anchor inside the group.
    const std::int64_t required = node_query ? cursor.anchor_index : std::min(cursor.group_end + 1, anchors);
    const Audit prior = scene_->audit(program, anchor_policy_.anchors, required);
    if (prior.reason || node_query) {
        const FilterVerdict verdict = prior.reason ? audit_verdict(prior)
                                                   : events_verdict(true, false,
                                                                    EventValidation::exact_node_prior_anchors_only);
        return [verdict](const Plan&, const pkc::Candidate&, const VerticalCheck&, const SolveScope&) {
            return verdict;
        };
    }
    // The required event: the program visits the goal face after the parents' end (its rows hold the position on
    // the face's regions).
    std::vector<ObservedVisit> visited;
    for (const auto& [tick, face] : scene_->visits(program))
        if (face == request.goal.face && tick > request.after_tick) visited.push_back({tick, face});
    const bool observed = !visited.empty();
    const bool terminal = request.terminal;
    return [this, visited, observed, terminal](const Plan&, const pkc::Candidate&, const VerticalCheck&,
                                               const SolveScope& scope) {
        if (scope.purpose == SolvePurpose::preliminary) {
            FilterVerdict verdict = events_verdict(false, false, EventValidation::preliminary_required_event_omitted);
            verdict.guide_classification = GuideCommitment::unknown;
            return verdict;
        }
        ++event_audits_;
        const bool required = observed;
        required_event_rejections_ += !required;
        FilterVerdict verdict;
        verdict.accepted = required;
        if (!required) verdict.reason = AnchorFilterReason::required_event_not_observed;
        verdict.required_events_satisfied = required;
        verdict.task_satisfied = required && terminal;
        verdict.guide_classification = GuideCommitment::uncommitted;
        verdict.observed_events = visited;
        verdict.alternatives.emplace();
        return verdict;
    };
}

}  // namespace pkc
