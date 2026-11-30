// File-local parts of continuation.cpp that the C++ tests reach.
#pragma once

#include <cmath>
#include <functional>
#include <optional>
#include <stdexcept>

#include "../schema.hpp"
#include "pkc/validation/numerical.hpp"
#include "pkc/value.hpp"

namespace pkc {

// The continuation's incumbent of `problem`, emitted on improvement; named apart from search/dfs_state.hpp's
// pkc::Incumbent.
class ContinuationIncumbent {
public:
    ContinuationIncumbent(const Value& problem, const std::function<void(const Value&)>& emit) : problem_(problem), emit_(emit) {}

    bool consider(const Value& yaw) {
        Value candidate;
        try {
            candidate = validate(problem_, yaw);
        } catch (const std::invalid_argument&) {
            return false;
        }
        const Object& checked = fields(candidate);
        if (!std::get<bool>(at(checked, "feasible").data)) return false;
        const double direction = as_text(at(fields(at(fields(problem_), "objective")), "sense")) == "MAX" ? 1 : -1;
        if (!best || direction * num(at(checked, "objective")).value >
                         direction * num(at(fields(*best), "objective")).value) {
            best = candidate;
            emit_(object({{"type", text("candidate")}, {"yaw", at(checked, "yaw")}}));
        }
        return true;
    }

    Value pattern() const {
        const double threshold = num(at(fields(problem_), "threshold")).value;
        const Array& velocity = items(at(fields(*best), "velocity"));
        Array rows;
        for (std::size_t t = 0; t + 1 < velocity.size(); ++t) {
            Array row;
            for (const auto& v : items(velocity[t])) {
                double value = num(v).value;
                row.push_back(integer_value(std::fabs(value) < threshold ? 0 : value > 0 ? 1 : -1));
            }
            rows.push_back(array(std::move(row)));
        }
        return array(std::move(rows));
    }

    std::optional<Value> best;

private:
    const Value& problem_;
    const std::function<void(const Value&)>& emit_;
};

}  // namespace pkc
