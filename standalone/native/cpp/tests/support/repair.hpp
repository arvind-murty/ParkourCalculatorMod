// The repair harness and its builders. RepairOptions::route_search and vertical_check stand in for the route search
// and the vertical schedule check.
#pragma once

#include <functional>
#include <memory>

#include "pkc/search/ordered_route.hpp"
#include "pkc/validation/vertical.hpp"
#include "pkc/value.hpp"
#include "pkc/work.hpp"
#include "value_ops.hpp"

namespace pkc::test {

// A route search's result from a test's partial JSON (status, termination, attempts, best with a partial plan and
// candidate), the fields it leaves out at their defaults.
SolveResult solve_result(const Value& stub);
RouteBest route_best(const Value& stub);
// A Route from a test's partial route JSON, the fields it leaves out at their defaults.
Route repair_route(const Value& stub);
Candidate candidate(const Value& stub);
// The gate timeline of the authored passages kept in historical evidence fixtures: each gate an absolute plan state,
// keyed by the passage's owner face.
Array authored_gate_timeline(const Array& passages);
// A saved repair state from a test's partial repairState JSON (the fields it leaves out at their defaults), or null
// for null.
std::shared_ptr<const RepairState> repair_state(const Value& saved);

}  // namespace pkc::test

namespace pkc::test::repair_resume {

Value route();
Value best(const Value& value);
Value outcome(const Value& value = integer_value(1));
VerticalCheck vertical();  // a feasible schedule on the ground at height 1 over the plan's two ticks

using Find = std::function<Value(const Value& request, const RouteSearch& search)>;
using Filter =
    std::function<FilterVerdict(const Plan& plan, const Candidate& candidate, const VerticalCheck& vertical)>;

Filter accepts(bool accepted);

// The optional arguments the tests give invoke.
struct Extra {
    std::shared_ptr<SearchWork> work;  // null: SearchWork(1)
    Value resume_state, repair_scope;
    std::function<void(const Value&)> on_progress;
    std::function<bool()> cancelled;
};

// Runs the repair loop on `request` with `find` as its route search and `filter_candidate` as its candidate check.
Value invoke(const Value& request, const Find& find, const Filter& filter_candidate, Extra extra = {});

}  // namespace pkc::test::repair_resume
