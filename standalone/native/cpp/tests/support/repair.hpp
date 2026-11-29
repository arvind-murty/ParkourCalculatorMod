// tests/support/repair_resume: RepairHarness and its builders. The Python's find_route and validate_vertical_schedule
// patches are RepairOptions::route_search and vertical_check.
#pragma once

#include <functional>
#include <memory>

#include "pkc/search/ordered_route.hpp"
#include "pkc/value.hpp"
#include "pkc/work.hpp"
#include "value_ops.hpp"

namespace pkc::test::repair_resume {

Value route();                                           // tests/support/repair_resume.route
Value best(const Value& value);                          // tests/support/repair_resume.best(value)
Value outcome(const Value& value = integer_value(1));    // tests/support/repair_resume.outcome(value)
Value vertical();                                        // tests/support/repair_resume.VERTICAL

using Find = std::function<Value(const Value& request, const RouteSearch& search)>;
using Filter = std::function<Value(const Value& plan, const Value& candidate, const Value& vertical)>;

Filter accepts(bool accepted);

// The keyword arguments the tests give RepairHarness.invoke.
struct Extra {
    std::shared_ptr<SearchWork> work;  // None: SearchWork(1)
    Value resume_state, repair_scope;
    std::function<void(const Value&)> on_progress;
    std::function<bool()> cancelled;  // cancel_event
};

// tests/support/repair_resume.RepairHarness.invoke(request, find, filter_candidate, **kwargs).
Value invoke(const Value& request, const Find& find, const Filter& filter_candidate, Extra extra = {});

}  // namespace pkc::test::repair_resume
