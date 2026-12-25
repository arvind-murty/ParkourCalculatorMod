// Solve policies, node identity, choice classification and solve outcomes.
#pragma once

#include <cstdint>
#include <string>

#include "pkc/search/anchors/policy.hpp"
#include "pkc/search/ordered_route.hpp"
#include "pkc/program.hpp"
#include "pkc/value.hpp"

namespace pkc {

// The decision node of the program with this key (program_key) under a policy.
std::string node_identity(const std::string& program_key, const std::optional<DecisionPolicy>& context);
bool meaningful_choice(const MovementChoice& choice);
NodeFeasibility outcome(const SolveResult& result, const std::string& model, const SolvePolicy& policy);
// The solve policy a partial policy `value` names over the defaults (null: the defaults). An invalid policy throws
// std::invalid_argument.
SolvePolicy policy_spec(const Value& value, bool first_witness);
// Whether a program with these notes is `interval` decision levels past its last solved one.
bool solve_due(const SearchNotes& notes, std::int64_t interval);

}  // namespace pkc
