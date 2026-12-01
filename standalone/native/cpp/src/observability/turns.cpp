#include "pkc/observability/turns.hpp"

#include "../codec.hpp"
#include "../schema.hpp"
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

void observe(Observations& state, const Value& guides, const Program& program, std::int64_t span, std::int64_t start,
             const Value& model, const std::string& status, const Num& elapsed, const std::string& kind,
             const std::optional<WorkSummary>& metrics, const QueryService& service) {
    if (!state.enabled) return;
    const SearchNotes& notes = program.notes;
    const std::optional<std::string> node =
        notes.decision_node && notes.decision_node->value && !notes.decision_node->value->empty()
            ? notes.decision_node->value
            : std::nullopt;
    const std::string ident = node ? *node : digest(array({model, integer_value(span), text(kind)}));
    if (!state.decisions.contains(ident)) {
        Value point = notes.decision_point && !notes.decision_point->empty() ? numbers(*notes.decision_point) : kNull;
        if (is_null(point)) {
            const Array& first = items(items(at(fields(guides), "points")).at(0));
            Array every_other;
            for (std::size_t i = 0; i < first.size(); i += 2) every_other.push_back(first[i]);
            point = array(std::move(every_other));
        }
        const Value label_value = classify(guides, span, point);
        const Object& label = fields(label_value);
        const bool mode = notes.priority_turnaround ? *notes.priority_turnaround
                                                    : std::get<bool>(at(label, "isTurnaround").data);
        const Value counts_value =
            comparison_label(program, start, std::nullopt, ident, mode ? "turnaround" : "ordinary", {}, {});
        const Object& counts = fields(counts_value);
        Object kept;
        for (const char* key : {"T", "J", "R", "A", "start"}) kept.emplace_back(key, at(counts, key));
        ObservationDecision event;
        event.id = ident;
        event.parent = notes.decision_parent.value_or(Nullable<std::string>{});
        event.depth = notes.decision_depth.value_or(0);
        event.last_solved_depth = notes.last_solved_depth.value_or(0);
        event.point_tick = notes.decision_point_tick.value_or(0);
        event.point_source = notes.decision_point_source.value_or("original_initial");
        event.version = as_int(at(label, "version"));
        event.guide = at(label, "guide");
        event.span = as_int(at(label, "span"));
        event.point = at(label, "point");
        event.is_turnaround = std::get<bool>(at(label, "isTurnaround").data);
        event.distances = at(label, "distances");
        event.key = priority_key(counts_value);  // of the whole label, not the kept counts
        event.counts = object(std::move(kept));
        event.mode = mode ? "turnaround" : "ordinary";
        event.kind = kind;
        state.decisions.items.emplace_back(ident, std::move(event));
    }
    ObservationDecision& event = *state.decisions.find(ident);
    ObservationQuery query{model, status, elapsed, metrics.value_or(WorkSummary{}), service};
    if (!listed(event.queries, query)) event.queries.push_back(std::move(query));
}

void replay(Observations& state, const Value& guides, const std::string& ancestor, std::int64_t span,
            const Value& point, const Value& model) {
    if (!state.enabled) return;
    ObservationDecision* event = state.decisions.find(ancestor);
    if (!event) return;
    const Value label_value = classify(guides, span, point);
    const Object& label = fields(label_value);
    ObservationReplay observation{model, point, at(label, "distances"),
                                  std::get<bool>(at(label, "isTurnaround").data) != event->is_turnaround};
    if (!listed(event->replays, observation)) event->replays.push_back(std::move(observation));
}

}  // namespace pkc
