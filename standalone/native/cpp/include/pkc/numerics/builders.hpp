// Numerical requests from scheduled routes.
#pragma once

#include "pkc/numerics/model.hpp"
#include "pkc/scene/route.hpp"
#include "pkc/value.hpp"

namespace pkc {

// The prepared request for a scheduled plan; `parent` may be null.
Problem numerical_problem(const Route& route, const Plan& plan, const Value& coefficients, const Value* parent);

}  // namespace pkc
