// The anchor adapter's stage services.
#include "pkc/search/anchors/adapter.hpp"

#include <algorithm>
#include <stdexcept>

#include "../../schema.hpp"
#include "../../value_ops.hpp"
#include "../../spatial/event_route_records.hpp"
#include "adapter_records.hpp"
#include "pkc/canonical.hpp"
#include "pkc/program.hpp"
#include "pkc/spatial/event_routes.hpp"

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

AnchorAdapter::AnchorAdapter(RouteDomain data, EventGraph graph, AnchorPolicy anchor_policy, GuidePlan guide_plan,
                             std::shared_ptr<AnchorScene> scene)
    : data_(std::move(data)),
      graph_(std::move(graph)),
      guide_plan_(std::move(guide_plan)),
      anchor_policy_(std::move(anchor_policy)),
      scene_(std::move(scene)) {}

std::int64_t AnchorAdapter::group_end(std::int64_t index) const {
    // The last pair of the encounter group holding pair `index`; a frame searches the whole group.
    for (const EncounterGroup& g : guide_plan_.groups.value())
        if (g.first <= index && index <= g.last) return g.last;
    throw std::runtime_error("No encounter group holds pair " + std::to_string(index));
}

EventCursor AnchorAdapter::initial_cursor(const std::vector<Program>& roots) const {
    EventCursor cursor = pkc::initial_cursor(data_, roots);
    std::vector<Audit> checks;
    for (const Program& p : roots) checks.push_back(scene_->audit(p, anchor_policy_.anchors));
    bool same = true;
    for (const auto& a : checks) same = same && a.reached == checks.front().reached;
    if (std::any_of(checks.begin(), checks.end(), [](const Audit& a) { return a.reason.has_value(); }) || !same ||
        checks.empty())
        throw std::invalid_argument("Anchor roots violate ordered/no-return domain");
    const std::int64_t index = checks.front().reached;
    cursor.anchor_index = index;
    cursor.group_end = group_end(index);
    cursor.span_start = index ? checks.front().ticks.back() : 0;
    return cursor;
}

GoalBatch AnchorAdapter::next_goals(const EventCursor& cursor, const std::vector<Program>& parents,
                                    bool exhausted, const std::function<void()>& check) const {
    if (exhausted) return {{}, true, 0, 0};
    check();
    const std::int64_t end = cursor.group_end.value();
    const bool terminal = end == static_cast<std::int64_t>(anchor_policy_.anchors.size());
    const std::string target = end < static_cast<std::int64_t>(anchor_policy_.anchors.size())
                                   ? anchor_policy_.anchors[static_cast<std::size_t>(end)]
                                   : data_.task.value().block;
    std::int64_t after = parents.front().profile.duration;
    for (const Program& p : parents) after = std::min(after, p.profile.duration);
    const Value cursor_value = to_value(cursor);
    GoalBatch batch;
    for (const RouteEvent& event : graph_.events) {
        if (event.terminal != terminal) continue;
        const std::vector<std::string> blocks = event.goal.landing_blocks();
        if (std::find(blocks.begin(), blocks.end(), target) == blocks.end()) continue;
        GoalRequest request;
        request.id = "anchor-request:" + digest(array({cursor_value, text(event.id), text(target)}));
        request.event = event.id;
        request.goal = event.goal;
        request.goal.block = target;
        request.goal.blocks = std::vector<std::string>{target};
        request.terminal = terminal;
        request.after_tick = after;
        request.connector = {cursor.attachments, event.attachments};
        batch.requests.push_back(std::move(request));
    }
    if (batch.requests.empty()) throw std::invalid_argument("Required anchor has no exposed contact event: " + target);
    batch.exhausted = true;
    batch.materializations = static_cast<std::int64_t>(batch.requests.size());
    return batch;
}

// Contract: docs/design/ANCHOR_POLICY_DECISIONS.md#guide-recursion-and-objective
StageFacts AnchorAdapter::stage(const GoalRequest& request, const EventCursor& cursor) const {
    const std::int64_t span = cursor.anchor_index.value(), end = cursor.group_end.value();
    const std::vector<GuidePoint>& points = guide_plan_.points;
    const auto size = static_cast<std::int64_t>(points.size());
    if (end + 1 >= size) throw std::out_of_range("The cursor's group ends past the guide points");
    const auto first = std::clamp<std::int64_t>(span, 0, size), last = std::clamp<std::int64_t>(end + 2, first, size);
    const std::string id = guide_plan_.id + ":" + std::to_string(span);
    StageGuide guide;
    guide.id = id;
    guide.points.assign(points.begin() + first, points.begin() + last);
    guide.target = points[static_cast<std::size_t>(end + 1)];
    const Objective objective = onward_objective(guide_plan_, end, data_.scene.objective);
    const std::string score_context =
        digest(object({{"request", to_value(request)}, {"guide", codec::encode(guide)},
                       {"objective", to_value(objective)}, {"policy", semantic_settings(anchor_policy_)}}));
    EventCorridor corridor;
    corridor.domain_id = data_.domain_id.value();
    corridor.request = request.id;
    corridor.guide = id;
    return {std::move(guide), score_context, objective, std::move(corridor)};
}

EventCursor AnchorAdapter::advance(const EventCursor& cursor, const Program& child, const RouteBest& witness,
                                   const GoalRequest& request) const {
    // The witness's selected passage alternatives, else its one selection.
    const std::vector<std::vector<Passage>> alternatives = witness.selected_interaction_alternatives.value_or(
        std::vector<std::vector<Passage>>{witness.selected_interactions.value_or(std::vector<Passage>{})});
    ObservedRoute observed = observed_route(data_, child.profile, alternatives, request.after_tick);
    EventCursor result = advance_cursor(data_, graph_, cursor, request.event, std::move(observed));
    const std::int64_t index = result.group_end.value() + 1;
    result.anchor_index = index;
    result.group_end = group_end(index);
    result.span_start = child.profile.duration;
    return result;
}

AnchorAdapter::Candidate AnchorAdapter::candidate(const Program& program, const GoalRequest& request,
                                                   const EventCursor& cursor, bool node_query) {
    const auto anchors = static_cast<std::int64_t>(anchor_policy_.anchors.size());
    // A group-end arrival must have visited every anchor inside the group.
    const std::int64_t required =
        node_query ? cursor.anchor_index.value() : std::min(cursor.group_end.value() + 1, anchors);
    const Audit prior = scene_->audit(program, anchor_policy_.anchors, required);
    if (prior.reason || node_query) {
        const FilterVerdict verdict = prior.reason ? audit_verdict(prior)
                                                   : events_verdict(true, false,
                                                                    EventValidation::exact_node_prior_anchors_only);
        return [verdict](const Plan&, const pkc::Candidate&, const VerticalCheck&, const SolveScope&) {
            return verdict;
        };
    }
    // The program's support episodes are the same for every candidate of the solve.
    const std::vector<std::string> names = request.goal.landing_blocks();
    std::vector<std::string> target_owners;
    std::vector<std::int64_t> solids;
    for (const Support& b : data_.scene.blocks) {
        if (std::find(names.begin(), names.end(), b.id) == names.end()) continue;
        target_owners.push_back(b.source_block ? *b.source_block : b.id);
        solids.push_back(b.solid_index.value());
    }
    const std::vector<SupportEpisode> episodes = support_episodes(data_, program.profile, target_owners);
    const std::int64_t after = request.after_tick;
    bool observed = false;
    std::vector<std::int64_t> states;  // the ticks a goal-surface check reads
    for (const SupportEpisode& e : episodes) {
        const bool touched = std::any_of(e.solids.begin(), e.solids.end(), [&](std::int64_t s) {
            return std::find(solids.begin(), solids.end(), s) != solids.end();
        });
        if (!touched || e.input < after) continue;
        observed = true;
        states.push_back(e.input + (e.kind == EpisodeKind::named_contact));
    }
    std::optional<SurfaceGroup> surface;
    if (request.goal.surface && observed) {
        for (const SurfaceGroup& s : data_.surfaces)
            if (s.id == *request.goal.surface) {
                surface = s;
                break;
            }
        if (!surface) throw std::runtime_error("The goal's surface is not in the domain");
    }
    const bool terminal = request.terminal;
    return [this, episodes, observed, states, surface, terminal](const Plan&, const pkc::Candidate& candidate,
                                                                 const VerticalCheck&, const SolveScope& scope) {
        if (scope.purpose == SolvePurpose::preliminary) {
            FilterVerdict verdict = events_verdict(false, false, EventValidation::preliminary_required_event_omitted);
            verdict.guide_classification = GuideCommitment::unknown;
            return verdict;
        }
        ++event_audits_;
        bool required = observed;
        if (required && surface) {
            const double height = surface->height.value;
            required = false;
            for (std::int64_t t : states) {
                const std::array<Num, 2>& p = candidate.positions.at(static_cast<std::size_t>(t));
                const double point[3] = {p[0].value, height, p[1].value};
                for (const NumBox& box : surface->cover) {
                    bool in = true;
                    for (std::size_t a = 0; a < 3; ++a)
                        in = in && box[a].value - 1e-7 <= point[a] && point[a] <= box[a + 3].value + 1e-7;
                    required = required || in;
                }
            }
        }
        required_event_rejections_ += !required;
        FilterVerdict verdict;
        verdict.accepted = required;
        verdict.reason = std::optional<AnchorFilterReason>{};
        if (!required) *verdict.reason = AnchorFilterReason::required_event_not_observed;
        verdict.required_events_satisfied = required;
        verdict.task_satisfied = required && terminal;
        verdict.guide_classification = GuideCommitment::uncommitted;
        verdict.observed_events = episodes;
        verdict.alternatives.emplace();
        return verdict;
    };
}

}  // namespace pkc
