#include "pkc/reachability/screen.hpp"

#include <algorithm>
#include <string>
#include <utility>

#include "pkc/envelopes.hpp"
#include "../value_ops.hpp"

namespace pkc {

ConditionedEnvelopes condition_envelopes(const Envelopes& envelopes, const std::vector<ConstraintRow>& extra_rows,
                                         bool refine, const Objective* objective) {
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
                                       [](const SpaceBox& s) { return s.y[0].value == s.y[1].value; });
        std::optional<std::vector<Num>> y;
        if (known) {
            y.emplace();
            for (const auto& s : states) y->push_back(s.y[0]);
        }
        tightened = reachable_envelopes(conditioned, y, std::nullopt);
        tightened.model = std::move(conditioned);
    } else if (!rows.empty()) {
        // The old phase boxes remain a conservative superset without a motion model.
        for (const ConstraintRow& row : rows) {
            const ConstraintMode mode = row.mode;
            if ((mode != ConstraintMode::x && mode != ConstraintMode::z) || row.t2) continue;
            SpaceBox& state = tightened.states.at(static_cast<std::size_t>(row.t1.value()));
            Interval& range = mode == ConstraintMode::x ? state.x : state.z;
            const Comparison cmp = row.cmp;
            const double rhs = row.rhs.value;
            // max/min keep the first argument on ties.
            if (cmp == Comparison::greater_equal || cmp == Comparison::equal)
                if (rhs - 1e-7 > range[0].value) range[0] = flt(rhs - 1e-7);
            if (cmp == Comparison::less_equal || cmp == Comparison::equal)
                if (rhs + 1e-7 < range[1].value) range[1] = flt(rhs + 1e-7);
        }
    }
    ReachVerdict checked =
        proof.ruled_out ? std::move(proof) : interaction_reachability(tightened, {}, refine, objective);
    return {std::move(tightened), std::move(checked)};
}

}  // namespace pkc
