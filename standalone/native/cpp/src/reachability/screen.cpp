#include "pkc/reachability/screen.hpp"

#include <algorithm>
#include <optional>
#include <string>

#include "pkc/envelopes.hpp"
#include "../value_ops.hpp"

namespace pkc {

namespace {

double bound(const Value& v) {
    double out = 0.;
    if (!numeric(v, out)) fail("expected a number");
    return out;
}

}  // namespace

Value condition_envelopes(const Value& envelopes_value, const std::vector<ConstraintRow>& extra_rows, bool refine,
                          const Value* objective) {
    const Object& envelopes = fields(envelopes_value);
    std::vector<ConstraintRow> rows = extra_rows;
    for (auto& row : rows)
        if (!row.t1) row.t1 = row.offset;
    const Value proof = interaction_reachability(envelopes_value, to_value(rows));
    const Value& model = get_or_null(envelopes, "model");
    Value tightened = envelopes_value;
    if (!rows.empty() && !is_null(model)) {
        Model conditioned = model_from_value(model);
        conditioned.walls.insert(conditioned.walls.end(), rows.begin(), rows.end());
        const Array& states = items(at(envelopes, "states"));
        const bool known = std::all_of(states.begin(), states.end(), [](const Value& s) {
            const Value* y = get(fields(s), "Y");
            return y && bound(items(*y)[0]) == bound(items(*y)[1]);
        });
        Array y;
        if (known)
            for (const auto& s : states) y.push_back(items(at(fields(s), "Y"))[0]);
        Object rebuilt =
            fields(reachable_envelopes(conditioned, known ? array(std::move(y)) : Value{nullptr}, std::nullopt));
        rebuilt.emplace_back("model", to_value(conditioned));
        tightened = object(std::move(rebuilt));
    } else if (!rows.empty()) {
        // The old phase boxes remain a conservative superset without a motion model.
        Object copy = envelopes;
        Array states = items(at(copy, "states"));
        for (const ConstraintRow& row : rows) {
            const std::string& mode = row.mode;
            if ((mode != "X" && mode != "Z") || row.t2) continue;
            const auto t = static_cast<std::size_t>(row.t1.value());
            Object state = fields(states.at(t));
            const Array& range = items(at(state, mode));
            Value lo = range[0], hi = range[1];
            const std::string& cmp = row.cmp;
            const double rhs = row.rhs.value;
            // max/min keep the first argument on ties.
            if (cmp == "GE" || cmp == "EQ")
                if (rhs - 1e-7 > bound(lo)) lo = real(rhs - 1e-7);
            if (cmp == "LE" || cmp == "EQ")
                if (rhs + 1e-7 < bound(hi)) hi = real(rhs + 1e-7);
            put(state, mode, array({lo, hi}));
            states[t] = object(std::move(state));
        }
        put(copy, "states", array(std::move(states)));
        tightened = object(std::move(copy));
    }
    const Value checked = is_truthy(at(fields(proof), "ruledOut"))
                              ? proof
                              : interaction_reachability(tightened, object({}), refine, objective);
    return object({{"envelopes", tightened}, {"proof", checked}});
}

}  // namespace pkc
