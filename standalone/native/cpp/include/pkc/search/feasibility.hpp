// Solve policies, node identity and candidate keys, choice classification and solve outcomes.
#pragma once

#include <cstdint>
#include <string>

#include "pkc/search/anchors/policy.hpp"
#include "pkc/search/ordered_route.hpp"
#include "pkc/program.hpp"
#include "pkc/value.hpp"

namespace pkc {

std::string node_identity(const Program& program, const std::optional<DecisionPolicy>& context);  // no repairState
std::string candidate_key(const Program& program);  // the program's search key without its repair state
bool meaningful_choice(const MovementChoice& choice);
NodeFeasibility outcome(const SolveResult& result, const std::string& model, const SolvePolicy& policy);
// The solve policy a partial policy `value` names over the defaults (null: the defaults). An invalid policy throws
// std::invalid_argument.
SolvePolicy policy_spec(const Value& value, bool first_witness);
// Whether a program with these notes is `interval` decision levels past its last solved one.
bool solve_due(const SearchNotes& notes, std::int64_t interval);

}  // namespace pkc
