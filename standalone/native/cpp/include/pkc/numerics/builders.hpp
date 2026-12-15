// Numerical requests from scheduled routes.
#pragma once

#include "pkc/validation/numerical.hpp"
#include "pkc/numerics/model.hpp"
#include "pkc/scene/route.hpp"
#include "pkc/value.hpp"

namespace pkc {

// The model of a scheduled plan's coefficients from `start`: the plan's ticks, walls and contacts, with no horizontal
// inertia threshold for now (owner); the vertical setup and the ladder ticks are the caller's.
Model plan_model(const Plan& plan, const Coefficients& coefficients, const SceneInitial& start);

// plan_model as a problem with prepare_problem's run settings, each wall's operation and the route's objective at the
// plan's last tick; the facings are the caller's.
Problem plan_problem(const Route& route, const Plan& plan, const Coefficients& coefficients, const SceneInitial& start);

// A route objective as the numerical objective scored at `tick`.
NumericalObjective numerical_objective(const Objective& objective, std::int64_t tick);

// The problem of a scheduled plan from the route's start, its vertical setup and ladder ticks, facing the initial
// guess; `parent` may be null.
Problem numerical_problem(const Route& route, const Plan& plan, const Coefficients& coefficients,
                          const Candidate* parent);

}  // namespace pkc
