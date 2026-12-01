// SearchWork (a search's call budget, deadline and counters) and ScopedWork (a node solve's budget inside its
// parent's), for the solve entry (search/application.hpp).
#pragma once

#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "pkc/ordered_map.hpp"
#include "pkc/program.hpp"

namespace pkc {

// Work-only mode (case setting `work_only`): no time limit decides an outcome, only work counts do. Process-wide
// because the disk screens and their decided cache are; solve_case sets it for the run's duration. A change empties the disk's decided cache, which holds verdicts under the limits in force.
bool work_only();
void set_work_only(bool enabled);

using WorkCounts = OrderedMap<std::int64_t>;  // work counters by name, in first-count order

// A work budget's summary: its counters and when it first proposed and accepted.
struct WorkSummary {
    std::int64_t unique_complete_programs = 0;
    OrderedMap<std::int64_t> units_by_type;
    Nullable<Num> first_proposal_seconds, first_accepted_seconds;
    Nullable<std::int64_t> max_solver_calls;
    Nullable<std::string> termination;
    WorkCounts counts;
};

class SearchWork {
public:
    explicit SearchWork(std::optional<std::int64_t> max_solver_calls = std::nullopt,
                        std::optional<double> deadline = std::nullopt);

    void check();  // the deadline, then the call budget: throws Timeout(termination) once either ends the work
    void proposal();
    void before_solve();
    void accepted();
    void count(const std::string& name, std::int64_t by = 1);  // counts[name] += by
    void update(const WorkCounts& counts);                     // adds each given counter
    std::int64_t counts(const std::string& name) const;        // counts[name], 0 when absent
    WorkSummary summary() const;

    std::optional<double> deadline;
    std::optional<std::string> termination;

private:
    std::optional<std::int64_t> max_solver_calls_;
    double started_;
    std::vector<std::pair<std::string, std::int64_t>> counts_;  // a Counter, in insertion order
    std::optional<double> first_proposal_, first_accepted_;
};

class ScopedWork {
public:
    ScopedWork(std::shared_ptr<SearchWork> parent, std::optional<double> deadline);

    std::optional<double> deadline() const;  // the earlier of the local and the parent's
    std::optional<std::string> termination() const;
    void check();
    void proposal();
    void before_solve();
    void accepted();

    std::shared_ptr<SearchWork> parent;
    SearchWork local;
};

}  // namespace pkc
