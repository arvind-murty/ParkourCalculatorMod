// Solve scope and identity.
#pragma once

#include <cstdint>
#include <string>
#include <tuple>

#include "pkc/scene/route.hpp"
#include "pkc/scene/scene.hpp"
#include "pkc/search/ordered_route.hpp"
#include "pkc/validation/numerical.hpp"
#include "pkc/validation/vertical.hpp"

namespace pkc {

struct EvaluateOptions;

// The scope the program's solves model: its requested scope over the full program. An invalid scope throws
// std::invalid_argument.
SolveScope solve_scope(const Scene& scene, const Program& program);

std::string solve_identity(const Scene& scene, const Program& program, const Objective& objective,
                           const SolveScope& scope, const EvaluateOptions& options, const Coefficients& coefficients);

// The plan, candidate and vertical schedule cut to their first `through` ticks.
std::tuple<Plan, Candidate, VerticalCheck> validation_prefix(Plan plan, Candidate candidate, VerticalCheck vertical,
                                                             std::int64_t through);

}  // namespace pkc
