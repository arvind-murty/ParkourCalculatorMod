// The numerical problem of a scheduled route.
#include "pkc/numerics/builders.hpp"

#include <algorithm>

#include "../coefficient_records.hpp"
#include "../schema.hpp"
#include "pkc/numerics/model.hpp"
#include "pkc/scene/route.hpp"

namespace pkc {

Problem numerical_problem(const Route& route, const Plan& plan, const Coefficients& coefficients,
                          const Candidate* parent) {
    const std::array<Num, 3>& position = route.initial.position;
    const std::array<Num, 3>& velocity = route.initial.velocity;
    Object problem = fields(codec::encode(coefficients));  // the coefficients extended: existing keys keep their place
    if (plan.vertical) put(problem, "vertical", to_value(*plan.vertical));
    put(problem, "version", integer_value(1));
    put(problem, "ticks", integer_value(plan.ticks));
    put(problem, "position", array({value(position[0]), value(position[2])}));
    put(problem, "velocity", array({value(velocity[0]), value(velocity[2])}));
    put(problem, "yaw", initial_guess(route, plan, parent));
    put(problem, "threshold", route.physics_threshold ? value(*route.physics_threshold) : real(.005));
    put(problem, "walls", to_value(plan.walls));
    put(problem, "contacts", array(plan.contacts));
    const Value objective = to_value(route.guide_objective.value_or(route.objective));
    put(problem, "objective", object(with(fields(objective), "tick", integer_value(plan.ticks))));
    if (plan.ladder_ticks) put(problem, "ladderTicks", booleans(*plan.ladder_ticks));
    if (!parent && route.warm_yaw && !route.warm_yaw->empty()) {
        // The parent answer's facings, kept apart from `yaw`.
        const std::vector<Num>& yaw = *route.warm_yaw;
        const auto ticks = static_cast<std::size_t>(std::min<std::int64_t>(plan.ticks, yaw.size()));
        Array kept;
        for (std::size_t t = 0; t < ticks; ++t) kept.push_back(value(yaw[t]));
        put(problem, "warmYaw", array(std::move(kept)));
    }
    return prepare_problem(object(std::move(problem)));
}

}  // namespace pkc
