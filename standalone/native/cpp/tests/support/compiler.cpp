#include "support/compiler.hpp"

#include <functional>
#include <stdexcept>

#include "pkc/coefficients.hpp"
#include "pkc/numerics/solver.hpp"
#include "pkc/scene/geometry.hpp"
#include "pkc/scene/static_collision.hpp"
#include "pkc/search/repair.hpp"
#include "scene/records.hpp"
#include "support/movement.hpp"
#include "support/values.hpp"
#include "validation/candidate_records.hpp"

namespace pkc::test {

std::chrono::steady_clock::time_point deadline_after(double seconds) {
    return std::chrono::steady_clock::now() +
           std::chrono::duration_cast<std::chrono::steady_clock::duration>(std::chrono::duration<double>(seconds));
}

void check_budget(std::chrono::steady_clock::time_point deadline) {
    if (std::chrono::steady_clock::now() > deadline) throw Timeout("Movement coefficient compilation exceeded the budget");
}

Coefficients compile(const Route& route, const Plan& plan, double seconds) {
    const auto deadline = deadline_after(seconds);
    const Coefficients result = compile_coefficients(coefficient_request(route, plan));
    check_budget(deadline);
    return result;
}

Value scene_check(const Value& scene, const Value& positions, const Value& movement, const Value& ground, double seconds,
                  const Value& contacts) {
    const auto deadline = deadline_after(seconds);
    const Value result = check_scene(object({{"action", text("sceneCheck")}, {"scene", scene}, {"positions", positions},
                                             {"movement", movement}, {"expectedGround", ground},
                                             {"contacts", is_truthy(contacts) ? contacts : array({})}}),
                                     seconds);
    check_budget(deadline);
    return result;
}

Value geometry_check(const Value& geometry, const Object& plan, const Object& candidate, const Object& vertical,
                     const SolveHooks& hooks, double seconds) {
    const VerticalCheck check =
        codec::from_value<VerticalCheck>(merged(object({{"feasible", boolean(true)}}), object(vertical)), "vertical");
    return to_value(check_geometry(codec::from_value<CollisionScene>(geometry, "geometry"),
                                   plan_from_value(object(plan)),
                                   candidate_from_value(object(candidate)), check, hooks, seconds));
}

Object evidence_plan(const Value& plan) { return with(fields(plan), "movementUnits", array({})); }

SolveHooks route_compiler() {
    const auto within = [](double seconds, const std::function<Value()>& call) {
        const auto deadline = std::chrono::steady_clock::now() + std::chrono::duration_cast<std::chrono::steady_clock::duration>(
                                                                      std::chrono::duration<double>(seconds));
        const Value result = call();
        if (std::chrono::steady_clock::now() > deadline) throw Timeout("Movement coefficient compilation exceeded the budget");
        return result;
    };
    SolveHooks h;
    h.compile = [](const CoefficientRequest& request, double seconds) {
        const auto deadline = deadline_after(seconds);
        const Coefficients result = compile_coefficients(request);
        check_budget(deadline);
        return result;
    };
    h.derive_footprints = [within](const Value& route, double seconds) {
        return within(seconds, [&] { return route_footprints(key(route, "blocks"), false); });
    };
    h.derive_standing_footprints = [within](const Value& route, double seconds) {
        return within(seconds, [&] { return route_footprints(key(route, "blocks"), true); });
    };
    h.check_scene = [](const CollisionScene& geometry, const SceneCheckRequest& request, double seconds) {
        const auto deadline = deadline_after(seconds);
        const SceneCheck result = check_scene(geometry, request, seconds);
        check_budget(deadline);
        return result;
    };
    h.solve = [](const Problem& problem, double seconds, bool stop_on_feasible,
                 const std::function<void(const Candidate&)>& on_incumbent) {
        return solve_numerical(problem, seconds, stop_on_feasible, worker(), {}, on_incumbent);
    };
    return h;
}

SolveHooks compiler() {
    SolveHooks h;
    h.check_scene = [](const CollisionScene& geometry, const SceneCheckRequest& request, double seconds) {
        return check_scene(geometry, request, seconds);
    };
    h.compile = [](const CoefficientRequest& request, double seconds) {
        const auto deadline = deadline_after(seconds);
        const Coefficients result = compile_coefficients(request);
        check_budget(deadline);
        return result;
    };
    // The numerical solve on the IPOPT worker built beside the tests.
    h.solve = [](const Problem& problem, double seconds, bool stop_on_feasible,
                 const std::function<void(const Candidate&)>& on_incumbent) {
        return solve_numerical(problem, seconds, stop_on_feasible, worker(), {}, on_incumbent);
    };
    return h;
}

}  // namespace pkc::test
