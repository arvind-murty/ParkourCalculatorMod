// The anchor adapter's stage services.
#include "pkc/search/anchors/adapter.hpp"

#include <algorithm>
#include <stdexcept>

#include "../../schema.hpp"
#include "../../value_ops.hpp"
#include "pkc/canonical.hpp"
#include "pkc/program.hpp"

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

}  // namespace

AnchorAdapter::AnchorAdapter(Value scene, Value task, Value anchor_policy, Value guide_plan, Value policy_settings,
                             std::shared_ptr<AnchorScene> anchors)
    : scene_value_(std::move(scene)),
      task_(std::move(task)),
      guide_plan_(std::move(guide_plan)),
      policy_settings_(std::move(policy_settings)),
      scene_(std::move(anchors)) {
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

Value AnchorAdapter::initial_cursor(const Array& roots) const {
    std::vector<Audit> checks;
    for (const auto& p : roots) checks.push_back(scene_->audit(program_from_value(p), anchors_));
    bool same = true;
    for (const auto& a : checks) same = same && a.reached == checks.front().reached;
    if (std::any_of(checks.begin(), checks.end(), [](const Audit& a) { return a.reason.has_value(); }) || !same ||
        checks.empty())
        throw std::invalid_argument("Anchor roots violate ordered/no-return domain");
    const std::int64_t index = checks.front().reached;
    return object({{"schema", integer_value(2)},
                   {"anchorIndex", integer_value(index)},
                   {"groupEnd", integer_value(group_end(index))},
                   {"spanStart", integer_value(index ? checks.front().ticks.back() : 0)}});
}

Value AnchorAdapter::next_goals(const Value& cursor_value, const Array& parents, const Value& continuation,
                                const std::function<void()>& check) const {
    if (!is_null(continuation) && is_truthy(at(fields(continuation), "exhausted")))
        return object({{"requests", array({})}, {"continuation", continuation},
                       {"report", object({{"expansions", integer_value(0)}, {"materializations", integer_value(0)}})}});
    check();
    // One request per frame: a landing on the group's end anchor face, or on the task's face for the finish.
    const Object& cursor = fields(cursor_value);
    const std::int64_t end = as_int(at(cursor, "groupEnd"));
    const bool terminal = end == static_cast<std::int64_t>(anchors_.size());
    const std::string target =
        terminal ? as_text(at(fields(task_), "face")) : anchors_[static_cast<std::size_t>(end)];
    Value after = at(fields(at(fields(parents.front()), "profile")), "duration");
    for (const auto& p : parents) {
        const Value& duration = at(fields(at(fields(p), "profile")), "duration");
        if (num(duration).value < num(after).value) after = duration;
    }
    const Value request = object(
        {{"schema", integer_value(2)},
         {"id", text("anchor-request:" + digest(array({cursor_value, text(target)})))},
         {"goal", object({{"kind", text("landing")}, {"face", text(target)}})},
         {"terminal", boolean(terminal)},
         {"afterTick", after}});
    return object({{"requests", array({request})}, {"continuation", object({{"exhausted", boolean(true)}})},
                   {"report", object({{"expansions", integer_value(0)}, {"materializations", integer_value(1)}})}});
}

// Contract: docs/design/ANCHOR_POLICY_DECISIONS.md#guide-recursion-and-objective
Value AnchorAdapter::stage(const Value& request, const Value& cursor_value) const {
    const Object& cursor = fields(cursor_value);
    const Object& plan = fields(guide_plan_);
    const std::int64_t span = as_int(at(cursor, "anchorIndex")), end = as_int(at(cursor, "groupEnd"));
    const Array& points = items(at(plan, "points"));
    const auto size = static_cast<std::int64_t>(points.size());
    if (end + 1 >= size) throw std::out_of_range("The cursor's group ends past the guide points");
    const auto first = std::clamp<std::int64_t>(span, 0, size), last = std::clamp<std::int64_t>(end + 2, first, size);
    const std::string id = as_text(at(plan, "id")) + ":" + std::to_string(span);
    const Value guide = object({{"version", integer_value(1)}, {"id", text(id)},
                                {"points", array(Array(points.begin() + first, points.begin() + last))},
                                {"target", points[static_cast<std::size_t>(end + 1)]},
                                {"hardConstraints", boolean(false)}});
    const Value objective = onward_objective(guide_plan_, end, at(fields(scene_value_), "objective"));
    const Value score_context = text(digest(
        object({{"request", request}, {"guide", guide}, {"objective", objective}, {"policy", policy_settings_}})));
    const Value corridor = object({{"kind", text("event_guidance")}, {"schema", integer_value(2)},
                                   {"request", at(fields(request), "id")},
                                   {"guide", text(id)}});
    return object({{"guide", guide}, {"scoreContext", score_context}, {"cursor", cursor_value},
                   {"objective", objective}, {"corridor", corridor}});
}

Value AnchorAdapter::advance(const Value& cursor, const Value& child, const Value& witness, const Value& request) const {
    const std::int64_t index = as_int(at(fields(cursor), "groupEnd")) + 1;
    return object({{"schema", integer_value(2)},
                   {"anchorIndex", integer_value(index)},
                   {"groupEnd", integer_value(group_end(index))},
                   {"spanStart", at(fields(at(fields(child), "profile")), "duration")}});
}

AnchorAdapter::Candidate AnchorAdapter::candidate(const Value& program, const Value& request_value,
                                                   const Value& cursor_value, bool node_query) {
    const Object& cursor = fields(cursor_value);
    const auto anchors = static_cast<std::int64_t>(anchors_.size());
    // A group-end arrival must have visited every anchor inside the group.
    const std::int64_t required =
        node_query ? as_int(at(cursor, "anchorIndex")) : std::min(as_int(at(cursor, "groupEnd")) + 1, anchors);
    const Audit prior = scene_->audit(program_from_value(program), anchors_, required);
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
    // The required event: the program visits the goal face after the parents' end (its rows hold the position on
    // the face's regions).
    const Object& request = fields(request_value);
    const std::string target = as_text(at(fields(at(request, "goal")), "face"));
    const double after = num(at(request, "afterTick")).value;
    Array visited;
    for (const auto& [tick, face] : scene_->visits(program_from_value(program)))
        if (face == target && static_cast<double>(tick) > after)
            visited.push_back(object({{"tick", integer_value(tick)}, {"face", text(face)}}));
    const bool observed = !visited.empty();
    const Value episodes = array(std::move(visited));
    const Value terminal = at(request, "terminal");
    return [this, episodes, observed, terminal](const Value&, const Value&, const Value&, const Value& scope) {
        if (is_truthy(scope) && json_equal(at(fields(scope), "purpose"), text("preliminary")))
            return object({{"accepted", boolean(true)}, {"requiredEventsSatisfied", boolean(false)},
                           {"taskSatisfied", boolean(false)}, {"guideClassification", text("unknown")},
                           {"validation", text("preliminary_required_event_omitted")}, {"alternatives", array({})}});
        ++event_audits_;
        const bool required = observed;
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
