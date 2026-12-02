// File-local parts of continuation.cpp that the C++ tests reach.
#pragma once

#include <cmath>
#include <functional>
#include <optional>
#include <stdexcept>

#include "pkc/validation/numerical.hpp"

namespace pkc {

// The continuation's incumbent of `problem`, emitted on improvement; named apart from search/dfs_state.hpp's
// pkc::Incumbent.
class ContinuationIncumbent {
public:
    ContinuationIncumbent(const Problem& problem, const std::function<void(const std::vector<Num>&)>& emit)
        : problem_(problem), emit_(emit) {}

    bool consider(const std::vector<Num>& yaw) {
        Candidate candidate;
        try {
            candidate = validate(problem_, yaw);
        } catch (const std::invalid_argument&) {
            return false;
        }
        if (!candidate.feasible) return false;
        const double direction = problem_.objective.sense == ObjectiveSense::maximize ? 1 : -1;
        if (!best || direction * candidate.objective.value > direction * best->objective.value) {
            best = candidate;
            emit_(candidate.yaw);
        }
        return true;
    }

    std::vector<Branches> pattern() const {
        const double threshold = problem_.threshold.value;
        const std::vector<std::array<Num, 2>>& velocity = best->velocity;
        std::vector<Branches> rows;
        for (std::size_t t = 0; t + 1 < velocity.size(); ++t) {
            Branches row;
            for (std::size_t axis = 0; axis < row.size(); ++axis) {
                const Num& v = velocity[t][axis];
                row[axis] = std::fabs(v.value) < threshold ? 0 : v.value > 0 ? 1 : -1;
            }
            rows.push_back(row);
        }
        return rows;
    }

    std::optional<Candidate> best;

private:
    const Problem& problem_;
    const std::function<void(const std::vector<Num>&)>& emit_;
};

}  // namespace pkc
