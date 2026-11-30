// Solve scope and identity.
#pragma once

#include <cstdint>
#include <string>
#include <tuple>

#include "pkc/scene/scene.hpp"
#include "pkc/value.hpp"

namespace pkc {

// The solve scope: `supplied`, or the program's solveScope when it is null. An invalid scope throws
// std::invalid_argument.
Value solve_scope(const Scene& scene, const Value& program, const Value& supplied);

std::string solve_identity(const Scene& scene, const Value& program, const Value& objective, const Value& scope,
                           const Value& route, const Value& coefficients);

// The plan, candidate and vertical schedule cut to their first `through` ticks.
std::tuple<Value, Value, Value> validation_prefix(const Value& plan, const Value& candidate, const Value& vertical,
                                                  std::int64_t through);

}  // namespace pkc
