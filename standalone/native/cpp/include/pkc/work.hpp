// SearchWork (a search's call budget, deadline and counters) and ScopedWork (a node solve's budget inside its
// parent's), for the solve entry (search/application.hpp).
#pragma once

#include <cstdint>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "pkc/ordered_map.hpp"
#include "pkc/program.hpp"

namespace pkc {

// How a search, a route search, a repair or a generation run ended (numerics has its own NumericalTermination).
enum class Termination {
    cancelled,
    consumer_closed,
    constraint_generation_deadline,
    contact_search_exhausted,
    deadline,
    discovery_work_limit,
    error,
    exhausted,
    first_feasible,
    generation_suspended,
    geometry_check,
    geometry_deadline,
    geometry_error,
    lower_bound_reached,
    numerical_call_limit,
    numerical_unknown,
    prefix_limit,
    preliminary_scope_not_a_terminal_witness,
    running,
    search_exhausted,
    suspended,
    validated_incumbent,
    vertical_schedule
};

// How a search or a generation run ended, with the message of the budget that ended it when it named itself.
struct Ending {
    Termination termination = Termination::exhausted;
    std::optional<std::string> message;
};

// Thrown when work is cancelled or runs past a budget. A component's own budget names itself in `message`, which
// what() returns; otherwise what() is the termination's name.
struct Timeout : std::runtime_error {
    explicit Timeout(Termination termination, std::optional<std::string> message = std::nullopt);
    Termination termination;
    std::optional<std::string> message;
};

// Work-only mode (case setting `work_only`): no time limit decides an outcome, only work counts do. Process-wide
// because the disk screens and their decided cache are; solve_case sets it for the run's duration. A change empties the disk's decided cache, which holds verdicts under the limits in force.
bool work_only();
void set_work_only(bool enabled);

using WorkCounts = OrderedMap<std::int64_t>;  // work counters by name, in first-count order

// A work budget's summary: its counters and when it first proposed and accepted.
struct WorkSummary {
    std::int64_t unique_complete_programs = 0;
    OrderedMap<std::int64_t> units_by_type;
    std::optional<double> first_proposal_seconds, first_accepted_seconds;
    std::optional<std::int64_t> max_solver_calls;
    std::optional<Termination> termination;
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
    std::optional<Termination> termination;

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
    std::optional<Termination> termination() const;
    void check();
    void proposal();
    void before_solve();
    void accepted();

    std::shared_ptr<SearchWork> parent;
    SearchWork local;
};

}  // namespace pkc
