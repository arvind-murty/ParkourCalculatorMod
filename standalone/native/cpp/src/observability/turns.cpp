#include "pkc/observability/turns.hpp"

#include <algorithm>
#include <tuple>

#include "../codec.hpp"
#include "../schema.hpp"
#include "../search/dfs_state_records.hpp"
#include "pkc/canonical.hpp"
#include "pkc/search/anchors/policy.hpp"
#include "pkc/search/comparison.hpp"

namespace pkc {

namespace {

bool same(const WorkSummary& a, const WorkSummary& b) {
    return std::tie(a.unique_complete_programs, a.units_by_type, a.first_proposal_seconds, a.first_accepted_seconds,
                    a.max_solver_calls, a.termination, a.counts) ==
           std::tie(b.unique_complete_programs, b.units_by_type, b.first_proposal_seconds, b.first_accepted_seconds,
                    b.max_solver_calls, b.termination, b.counts);
}

bool same(const ObservationQuery& a, const ObservationQuery& b) {
    const QueryService &s = a.service, &t = b.service;
    return a.model == b.model && a.status == b.status && a.elapsed_seconds == b.elapsed_seconds &&
           same(a.metrics, b.metrics) &&
           std::tie(s.latch_revision, s.hard_latched, s.run_deferral_enabled, s.tick_deferral_enabled,
                    s.comparison_policy) == std::tie(t.latch_revision, t.hard_latched, t.run_deferral_enabled,
                                                     t.tick_deferral_enabled, t.comparison_policy);
}

bool same(const ObservationReplay& a, const ObservationReplay& b) {
    return a.model == b.model && a.point == b.point && a.would_flip == b.would_flip &&
           std::equal(a.distances.begin(), a.distances.end(), b.distances.begin(), b.distances.end(),
                      [](const TurnDistance& x, const TurnDistance& y) {
                          return std::tie(x.boundary, x.raw_distance, x.shifted_distance, x.inside) ==
                                 std::tie(y.boundary, y.raw_distance, y.shifted_distance, y.inside);
                      });
}

// Whether `item` is in `rows`.
template <class T>
bool listed(const std::vector<T>& rows, const T& item) {
    return std::any_of(rows.begin(), rows.end(), [&](const T& row) { return same(row, item); });
}

}  // namespace

void observe(Observations& state, const GuidePlan& guides, const Program& program, std::int64_t span,
             std::int64_t start, const std::string& model, NodeStatus status, double elapsed,
             ObservationKind kind, const std::optional<WorkSummary>& metrics, const QueryService& service) {
    if (!state.enabled) return;
    const SearchNotes& notes = program.notes;
    const std::optional<std::string> node =
        notes.decision_node && *notes.decision_node && !(*notes.decision_node)->empty()
            ? *notes.decision_node
            : std::nullopt;
    const std::string ident =
        node ? *node : digest(array({text(model), integer_value(span), codec::encode(kind)}));
    if (!state.decisions.contains(ident)) {
        std::vector<double> point;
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
        event.parent = notes.decision_parent.value_or(std::optional<std::string>{});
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
            const std::vector<double>& point, const std::string& model) {
    if (!state.enabled) return;
    ObservationDecision* event = state.decisions.find(ancestor);
    if (!event) return;
    GuideClassification label = classify(guides, span, point);
    ObservationReplay observation{model, point, std::move(label.distances),
                                  label.is_turnaround != event->is_turnaround};
    if (!listed(event->replays, observation)) event->replays.push_back(std::move(observation));
}

}  // namespace pkc
