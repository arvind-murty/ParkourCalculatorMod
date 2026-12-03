#include "pkc/observability/turns.hpp"

#include "../codec.hpp"
#include "../schema.hpp"
#include "../search/dfs_state_records.hpp"
#include "pkc/canonical.hpp"
#include "pkc/search/anchors/policy.hpp"
#include "pkc/search/comparison.hpp"

namespace pkc {

namespace {

// Whether `item` is in `rows`.
template <class T>
bool listed(const std::vector<T>& rows, const T& item) {
    const Value encoded = to_value(item);
    for (const T& row : rows)
        if (json_equal(to_value(row), encoded)) return true;
    return false;
}

}  // namespace

void observe(Observations& state, const GuidePlan& guides, const Program& program, std::int64_t span,
             std::int64_t start, const std::string& model, NodeStatus status, const Num& elapsed,
             ObservationKind kind, const std::optional<WorkSummary>& metrics, const QueryService& service) {
    if (!state.enabled) return;
    const SearchNotes& notes = program.notes;
    const std::optional<std::string> node =
        notes.decision_node && notes.decision_node->value && !notes.decision_node->value->empty()
            ? notes.decision_node->value
            : std::nullopt;
    const std::string ident =
        node ? *node : digest(array({text(model), integer_value(span), codec::encode(kind)}));
    if (!state.decisions.contains(ident)) {
        std::vector<Num> point;
        if (notes.decision_point && !notes.decision_point->empty()) {
            point = *notes.decision_point;
        } else {  // the start's X and Z
            const GuidePoint& start = guides.points.at(0);
            point = {start[0], start[2]};
        }
        GuideClassification label = classify(guides, span, point);
        const bool mode = notes.priority_turnaround ? *notes.priority_turnaround : label.is_turnaround;
        const ComparisonMode cmp_mode = mode ? ComparisonMode::turnaround : ComparisonMode::ordinary;
        const ComparisonLabel counted = comparison_label(program, start, std::nullopt, ident, cmp_mode);
        ObservationDecision event;
        event.id = ident;
        event.parent = notes.decision_parent.value_or(Nullable<std::string>{});
        event.depth = notes.decision_depth.value_or(0);
        event.last_solved_depth = notes.last_solved_depth.value_or(0);
        event.point_tick = notes.decision_point_tick.value_or(0);
        event.point_source = notes.decision_point_source.value_or("original_initial");
        event.version = label.version;
        event.guide = label.guide;
        event.span = label.span;
        event.point = std::move(label.point);
        event.is_turnaround = label.is_turnaround;
        event.distances = std::move(label.distances);
        event.key = priority_key(counted);
        event.counts = {counted.T, counted.J, counted.R, counted.A, counted.start};
        event.mode = cmp_mode;
        event.kind = kind;
        state.decisions.items.emplace_back(ident, std::move(event));
    }
    ObservationDecision& event = *state.decisions.find(ident);
    ObservationQuery query{model, status, elapsed, metrics.value_or(WorkSummary{}), service};
    if (!listed(event.queries, query)) event.queries.push_back(std::move(query));
}

void replay(Observations& state, const GuidePlan& guides, const std::string& ancestor, std::int64_t span,
            const std::vector<Num>& point, const std::string& model) {
    if (!state.enabled) return;
    ObservationDecision* event = state.decisions.find(ancestor);
    if (!event) return;
    GuideClassification label = classify(guides, span, point);
    ObservationReplay observation{model, point, std::move(label.distances),
                                  label.is_turnaround != event->is_turnaround};
    if (!listed(event->replays, observation)) event->replays.push_back(std::move(observation));
}

}  // namespace pkc
