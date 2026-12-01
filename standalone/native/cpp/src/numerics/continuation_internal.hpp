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
    ContinuationIncumbent(const Problem& problem, const std::function<void(const Value&)>& emit) : problem_(problem), emit_(emit) {}

    bool consider(const Value& yaw) {
        Candidate candidate;
        try {
            candidate = validate(problem_, nums(yaw));
        } catch (const std::invalid_argument&) {
            return false;
        }
        if (!candidate.feasible) return false;
        const double direction = problem_.objective.sense == "MAX" ? 1 : -1;
        if (!best || direction * candidate.objective.value > direction * best->objective.value) {
            best = candidate;
            emit_(object({{"type", text("candidate")}, {"yaw", numbers(candidate.yaw)}}));
        }
        return true;
    }

    Value pattern() const {
        const double threshold = problem_.threshold.value;
        const std::vector<std::array<Num, 2>>& velocity = best->velocity;
        Array rows;
        for (std::size_t t = 0; t + 1 < velocity.size(); ++t) {
            Array row;
            for (const Num& v : velocity[t])
                row.push_back(integer_value(std::fabs(v.value) < threshold ? 0 : v.value > 0 ? 1 : -1));
            rows.push_back(array(std::move(row)));
        }
        return array(std::move(rows));
    }

    std::optional<Candidate> best;

private:
    const Problem& problem_;
    const std::function<void(const Value&)>& emit_;
};

}  // namespace pkc
