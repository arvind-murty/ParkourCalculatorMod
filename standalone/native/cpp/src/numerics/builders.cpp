// The numerical problem of a scheduled route.
#include "pkc/numerics/builders.hpp"

#include <algorithm>

#include "../schema.hpp"
#include "pkc/numerics/model.hpp"
#include "pkc/scene/route.hpp"

namespace pkc {

Value numerical_problem(const Route& route, const Value& plan_value, const Value& coefficients, const Value* parent) {
    const Object& plan = fields(plan_value);
    const std::array<Num, 3>& position = route.initial.position;
    const std::array<Num, 3>& velocity = route.initial.velocity;
    const Value* contacts = get(plan, "contacts");
    Object problem = fields(coefficients);  // the coefficients extended: existing keys keep their place
    put(problem, "version", integer_value(1));
    put(problem, "ticks", at(plan, "ticks"));
    put(problem, "position", array({value(position[0]), value(position[2])}));
    put(problem, "velocity", array({value(velocity[0]), value(velocity[2])}));
    put(problem, "yaw", initial_guess(route, plan_value, parent));
    put(problem, "threshold", route.physics_threshold ? value(*route.physics_threshold) : real(.005));
    put(problem, "walls", at(plan, "walls"));
    put(problem, "contacts", contacts ? *contacts : array({}));
    const Value objective = route.guide_objective ? *route.guide_objective : to_value(route.objective);
    put(problem, "objective", object(with(fields(objective), "tick", at(plan, "ticks"))));
    if (const Value* ladder = get(plan, "ladderTicks")) put(problem, "ladderTicks", *ladder);
    if ((!parent || is_null(*parent)) && route.warm_yaw && !route.warm_yaw->empty()) {
        // The parent answer's facings, kept apart from `yaw`.
        const std::vector<Num>& yaw = *route.warm_yaw;
        const auto ticks = static_cast<std::size_t>(std::min<std::int64_t>(as_int(at(plan, "ticks")), yaw.size()));
        Array kept;
        for (std::size_t t = 0; t < ticks; ++t) kept.push_back(value(yaw[t]));
        put(problem, "warmYaw", array(std::move(kept)));
    }
    return prepare_problem(object(std::move(problem)));
}

}  // namespace pkc
