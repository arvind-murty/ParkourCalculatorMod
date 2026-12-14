#include "pkc/reachability/screen.hpp"

#include <algorithm>
#include <limits>
#include <string>
#include <utility>

#include "pkc/envelopes.hpp"
#include "../value_ops.hpp"

namespace pkc {

ConditionedEnvelopes condition_envelopes(const Envelopes& envelopes, const std::vector<ConstraintRow>& extra_rows) {
    std::vector<ConstraintRow> rows = extra_rows;
    for (auto& row : rows)
        if (!row.t1) row.t1 = row.offset;
    ReachVerdict proof = interaction_reachability(envelopes, {rows, {}, {}});
    Envelopes tightened = envelopes;
    if (!rows.empty() && envelopes.model) {
        Model conditioned = *envelopes.model;
        conditioned.walls.insert(conditioned.walls.end(), rows.begin(), rows.end());
        const std::vector<SpaceBox>& states = envelopes.states;
        const bool known = std::all_of(states.begin(), states.end(),
                                       [](const SpaceBox& s) { return s.y[0] == s.y[1]; });
        std::optional<std::vector<double>> y;
        if (known) {
            y.emplace();
            for (const auto& s : states) y->push_back(s.y[0]);
        }
        // The extra rows are new constraints on the program, as a child's are on its parent: the travel check starts
        // at the earliest state they bind and reaches kParentWindow states back (owner, 2026-12-14).
        std::int64_t parent = std::numeric_limits<std::int64_t>::max();
        for (const ConstraintRow& row : rows)
            parent = std::min({parent, *row.t1 - 1, row.t2.value_or(*row.t1) - 1});
        parent = std::max<std::int64_t>(0, parent);
        tightened = reachable_envelopes(conditioned, y, parent);
        tightened.model = std::move(conditioned);
    } else if (!rows.empty()) {
        // The old phase boxes remain a conservative superset without a motion model.
        for (const ConstraintRow& row : rows) {
            const ConstraintMode mode = row.mode;
            if ((mode != ConstraintMode::x && mode != ConstraintMode::z) || row.t2) continue;
            SpaceBox& state = tightened.states.at(static_cast<std::size_t>(row.t1.value()));
            Interval& range = mode == ConstraintMode::x ? state.x : state.z;
            const Comparison cmp = row.cmp;
            const double rhs = row.rhs;
            // max/min keep the first argument on ties.
            if (cmp == Comparison::greater_equal || cmp == Comparison::equal)
                if (rhs - kRowWidening > range[0]) range[0] = rhs - kRowWidening;
            if (cmp == Comparison::less_equal || cmp == Comparison::equal)
                if (rhs + kRowWidening < range[1]) range[1] = rhs + kRowWidening;
        }
    }
    ReachVerdict checked = proof.ruled_out ? std::move(proof) : interaction_reachability(tightened, {});
    return {std::move(tightened), std::move(checked)};
}

}  // namespace pkc
