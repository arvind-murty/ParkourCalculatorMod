// The numerical problem of a scheduled route.
#include "pkc/numerics/builders.hpp"

#include <algorithm>

#include "../schema.hpp"
#include "pkc/numerics/model.hpp"
#include "pkc/scene/route.hpp"

namespace pkc {

Model plan_model(const Route& route, const Plan& plan, const Coefficients& coefficients, const SceneInitial& start) {
    Model model;
    model.magnitude = coefficients.magnitude;
    model.friction = coefficients.friction;
    model.base = coefficients.base;
    model.movement = coefficients.movement;
    model.label = coefficients.label;
    model.ticks = plan.ticks;
    model.walls = plan.walls;
    model.contacts = plan.contacts;
    model.position = {start.position[0], start.position[2]};
    model.velocity = {start.velocity[0], start.velocity[2]};
    model.threshold = route.physics_threshold.value_or(.005);
    return model;
}

Problem plan_problem(const Route& route, const Plan& plan, const Coefficients& coefficients,
                     const SceneInitial& start) {
    Problem problem;
    static_cast<Model&>(problem) = plan_model(route, plan, coefficients, start);
    for (ConstraintRow& wall : problem.walls)
        if (!wall.op) wall.op = RowOperation::plus;
    problem.objective = numerical_objective(route.guide_objective.value_or(route.objective), plan.ticks);
    return problem;
}

NumericalObjective numerical_objective(const Objective& objective, std::int64_t tick) {
    NumericalObjective out;
    out.axis = objective.axis;
    out.sense = objective.sense;
    out.custom_yaw = objective.custom_yaw;
    out.tick = tick;
    if (objective.coast) {
        if (!objective.custom_yaw || *objective.coast < 0)
            fail("A coast objective needs customYaw and a coast factor of at least zero");
        out.type = NumericalObjectiveKind::coast;
        out.coast = objective.coast;
    }
    return out;
}

Problem numerical_problem(const Route& route, const Plan& plan, const Coefficients& coefficients,
                          const Candidate* parent) {
    Problem problem = plan_problem(route, plan, coefficients, route.initial);
    problem.vertical = plan.vertical;
    problem.ladder_ticks = plan.ladder_ticks;
    problem.yaw = initial_guess(route, plan, parent);
    if (!parent && route.warm_yaw && !route.warm_yaw->empty()) {
        // The repair branch's warm facings (docs/reference/NUMERICAL_SOLVER.md, push), kept apart from `yaw`.
        const std::vector<double>& yaw = *route.warm_yaw;
        const auto ticks = static_cast<std::size_t>(std::min<std::int64_t>(plan.ticks, yaw.size()));
        problem.warm_yaw.emplace(yaw.begin(), yaw.begin() + static_cast<std::ptrdiff_t>(ticks));
    }
    return problem;
}

}  // namespace pkc
