// Solve identity.
#pragma once

#include <string>

#include "pkc/scene/route.hpp"
#include "pkc/scene/scene.hpp"
#include "pkc/search/ordered_route.hpp"
#include "pkc/validation/numerical.hpp"

namespace pkc {

struct EvaluateOptions;

std::string solve_identity(const Scene& scene, const Program& program, const Objective& objective,
                           const EvaluateOptions& options, const Coefficients& coefficients);

}  // namespace pkc
