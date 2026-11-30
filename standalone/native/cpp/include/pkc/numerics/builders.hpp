// Numerical requests from scheduled routes.
#pragma once

#include "pkc/scene/route.hpp"
#include "pkc/value.hpp"

namespace pkc {

// numerical_problem(route, plan, coefficients, parent): the prepared request for a
// scheduled plan; `parent` may be null.
Value numerical_problem(const Route& route, const Value& plan, const Value& coefficients, const Value* parent);

}  // namespace pkc
