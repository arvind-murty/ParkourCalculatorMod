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

Value audit_value(const Audit& a) {  // the audit as JSON
    Array departed, ticks;
    for (const auto& d : a.visits.departed) departed.push_back(text(d));
    for (std::int64_t t : a.ticks) ticks.push_back(integer_value(t));
    return object({{"accepted", boolean(!a.reason)}, {"reason", a.reason ? text(*a.reason) : Value{nullptr}},
                   {"visits", object({{"version", integer_value(1)},
                                      {"current", a.visits.current ? text(*a.visits.current) : Value{nullptr}},
                                      {"departed", array(std::move(departed))}, {"valid", boolean(a.visits.valid)}})},
                   {"reached", integer_value(a.reached)}, {"ticks", array(std::move(ticks))}});
}

Value goal_blocks(const Object& goal) {  // the goal's blocks, else its one block
    const Value& block = at(goal, "block");
    const Value* blocks = get(goal, "blocks");
    return blocks ? *blocks : array({block});
}

}  // namespace

Value to_value(const GoalRequest& request) { return codec::encode(request); }

AnchorAdapter::AnchorAdapter(RouteDomain data, EventGraph graph, Value anchor_policy, Value guide_plan,
                             Value policy_settings,
                             std::shared_ptr<AnchorScene> scene)
    : data_(std::move(data)),
      graph_(std::move(graph)),
      guide_plan_(std::move(guide_plan)),
      policy_settings_(std::move(policy_settings)),
      scene_(std::move(scene)) {
    for (const auto& a : items(at(fields(anchor_policy), "anchors"))) anchors_.push_back(as_text(a));
}

std::int64_t AnchorAdapter::group_end(std::int64_t index) const {
    // The last pair of the encounter group holding pair `index`; a frame searches the whole group.
    for (const auto& g : items(at(fields(guide_plan_), "groups"))) {
        const Object& group = fields(g);
        if (as_int(at(group, "first")) <= index && index <= as_int(at(group, "last"))) return as_int(at(group, "last"));
    }
    throw std::runtime_error("No encounter group holds pair " + std::to_string(index));
}

EventCursor AnchorAdapter::initial_cursor(const std::vector<Program>& roots) const {
    EventCursor cursor = pkc::initial_cursor(data_, roots);
    std::vector<Audit> checks;
    for (const Program& p : roots) checks.push_back(scene_->audit(p, anchors_));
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
                                    const Value& continuation, const std::function<void()>& check) const {
    if (!is_null(continuation) && is_truthy(at(fields(continuation), "exhausted"))) return {{}, continuation, 0, 0};
    check();
    const std::int64_t end = cursor.group_end.value();
    const bool terminal = end == static_cast<std::int64_t>(anchors_.size());
    const std::string target = end < static_cast<std::int64_t>(anchors_.size())
                                   ? anchors_[static_cast<std::size_t>(end)]
                                   : as_text(at(fields(data_.task), "block"));
    std::int64_t after = parents.front().profile.duration;
    for (const Program& p : parents) after = std::min(after, p.profile.duration);
    const Value cursor_value = to_value(cursor);
    GoalBatch batch;
    for (const RouteEvent& event : graph_.events) {
        if (event.terminal != terminal) continue;
        const Object& goal = fields(event.goal);
        if (as_text(at(goal, "kind")) != "landing" || !contains(items(goal_blocks(goal)), text(target))) continue;
        GoalRequest request;
        request.id = "anchor-request:" + digest(array({cursor_value, text(event.id), text(target)}));
        request.event = event.id;
        request.goal = object(with(with(goal, "block", text(target)), "blocks", array({text(target)})));
        request.terminal = terminal;
        request.after_tick = after;
        request.connector = {cursor.attachments, event.attachments};
        batch.requests.push_back(std::move(request));
    }
    if (batch.requests.empty()) throw std::invalid_argument("Required anchor has no exposed contact event: " + target);
    batch.continuation = object({{"exhausted", boolean(true)}});
    batch.materializations = static_cast<std::int64_t>(batch.requests.size());
    return batch;
}

StageFacts AnchorAdapter::stage(const GoalRequest& request, const EventCursor& cursor) const {
    const Object& plan = fields(guide_plan_);
    const std::int64_t span = cursor.anchor_index.value(), end = cursor.group_end.value();
    const Array& points = items(at(plan, "points"));
    const auto size = static_cast<std::int64_t>(points.size());
    if (end + 1 >= size) throw std::out_of_range("The cursor's group ends past the guide points");
    const auto first = std::clamp<std::int64_t>(span, 0, size), last = std::clamp<std::int64_t>(end + 2, first, size);
    const std::string id = as_text(at(plan, "id")) + ":" + std::to_string(span);
    const Value guide = object({{"version", integer_value(1)}, {"id", text(id)},
                                {"points", array(Array(points.begin() + first, points.begin() + last))},
                                {"target", points[static_cast<std::size_t>(end + 1)]},
                                {"hardConstraints", boolean(false)}});
    const Value objective = onward_objective(guide_plan_, end, to_value(data_.scene.objective));
    const Value score_context = text(digest(
        object({{"request", to_value(request)}, {"guide", guide}, {"objective", objective},
                {"policy", policy_settings_}})));
    const Value corridor = object({{"kind", text("event_guidance")}, {"schema", integer_value(1)},
                                   {"domainId", text(data_.domain_id.value())}, {"request", text(request.id)},
                                   {"guide", text(id)}});
    return {guide, score_context, objective, corridor};
}

EventCursor AnchorAdapter::advance(const EventCursor& cursor, const Program& child, const Value& witness,
                                   const GoalRequest& request) const {
    ObservedRoute observed = observed_route(data_, child.profile, witness, request.after_tick);
    EventCursor result = advance_cursor(data_, graph_, cursor, request.event, std::move(observed));
    const std::int64_t index = result.group_end.value() + 1;
    result.anchor_index = index;
    result.group_end = group_end(index);
    result.span_start = child.profile.duration;
    return result;
}

AnchorAdapter::Candidate AnchorAdapter::candidate(const Program& program, const GoalRequest& request,
                                                   const EventCursor& cursor, bool node_query) {
    const auto anchors = static_cast<std::int64_t>(anchors_.size());
    // A group-end arrival must have visited every anchor inside the group.
    const std::int64_t required =
        node_query ? cursor.anchor_index.value() : std::min(cursor.group_end.value() + 1, anchors);
    const Audit prior = scene_->audit(program, anchors_, required);
    if (prior.reason) {
        const Value verdict = object(with(fields(audit_value(prior)), "alternatives", array({})));
        return [verdict](const Value&, const Value&, const Value&, const Value&) { return verdict; };
    }
    if (node_query) {
        const Value verdict = object({{"accepted", boolean(true)}, {"requiredEventsSatisfied", boolean(true)},
                                      {"taskSatisfied", boolean(false)},
                                      {"validation", text("exact_node_prior_anchors_only")}, {"alternatives", array({})}});
        return [verdict](const Value&, const Value&, const Value&, const Value&) { return verdict; };
    }
    // EventGuideAdapter.candidate: the program's support episodes are the same for every candidate of the solve.
    const Object& goal = fields(request.goal);
    const Value blocks = goal_blocks(goal);
    const Array& names = items(blocks);
    std::vector<std::string> target_owners;
    std::vector<std::int64_t> solids;
    for (const Support& b : data_.scene.blocks) {
        if (!contains(names, text(b.id))) continue;
        target_owners.push_back(b.source_block ? *b.source_block : b.id);
        solids.push_back(b.solid_index.value());
    }
    const std::vector<SupportEpisode> episode_list = support_episodes(data_, program.profile, target_owners);
    const Value episodes = codec::encode(episode_list);
    const std::int64_t after = request.after_tick;
    bool observed = false;
    std::vector<std::int64_t> states;  // the ticks a goal-surface check reads
    for (const SupportEpisode& e : episode_list) {
        const bool touched = std::any_of(e.solids.begin(), e.solids.end(), [&](std::int64_t s) {
            return std::find(solids.begin(), solids.end(), s) != solids.end();
        });
        if (!touched || e.input < after) continue;
        observed = true;
        states.push_back(e.input + (e.kind == "named_contact"));
    }
    std::optional<SurfaceGroup> surface;
    if (const Value* id = get(goal, "surface"); id && observed) {
        for (const SurfaceGroup& s : data_.surfaces)
            if (s.id == as_text(*id)) {
                surface = s;
                break;
            }
        if (!surface) throw std::runtime_error("The goal's surface is not in the domain");
    }
    const Value terminal = boolean(request.terminal);
    return [this, episodes, observed, states, surface, terminal](const Value&, const Value& candidate, const Value&,
                                                                 const Value& scope) {
        if (is_truthy(scope) && json_equal(at(fields(scope), "purpose"), text("preliminary")))
            return object({{"accepted", boolean(true)}, {"requiredEventsSatisfied", boolean(false)},
                           {"taskSatisfied", boolean(false)}, {"guideClassification", text("unknown")},
                           {"validation", text("preliminary_required_event_omitted")}, {"alternatives", array({})}});
        ++event_audits_;
        bool required = observed;
        if (required && surface) {
            const double height = surface->height.value;
            const Array& positions = items(at(fields(candidate), "positions"));
            required = false;
            for (std::int64_t t : states) {
                const Array& p = items(positions[static_cast<std::size_t>(t)]);
                const double point[3] = {num(p[0]).value, height, num(p[1]).value};
                for (const NumBox& box : surface->cover) {
                    bool in = true;
                    for (std::size_t a = 0; a < 3; ++a)
                        in = in && box[a].value - 1e-7 <= point[a] && point[a] <= box[a + 3].value + 1e-7;
                    required = required || in;
                }
            }
        }
        required_event_rejections_ += !required;
        return object({{"accepted", boolean(required)},
                       {"reason", required ? Value{nullptr} : text("required_event_not_observed")},
                       {"requiredEventsSatisfied", boolean(required)},
                       {"taskSatisfied", required ? terminal : boolean(false)},
                       {"guideClassification", text("uncommitted")}, {"observedEvents", episodes},
                       {"alternatives", array({})}});
    };
}

}  // namespace pkc
