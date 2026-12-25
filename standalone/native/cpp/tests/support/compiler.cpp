#include "support/compiler.hpp"

#include <functional>
#include <optional>
#include <stdexcept>

#include "pkc/coefficients.hpp"
#include "pkc/numerics/solver.hpp"
#include "pkc/scene/geometry.hpp"
#include "pkc/scene/static_collision.hpp"
#include "pkc/search/repair.hpp"
#include "pkc/validation/vertical.hpp"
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
    if (std::chrono::steady_clock::now() > deadline)
        throw Timeout(Termination::deadline, "Movement coefficient compilation exceeded the budget");
}

Coefficients compile(const Route& route, const Plan& plan, double seconds) {
    const auto deadline = deadline_after(seconds);
    const Coefficients result = compile_coefficients(coefficient_request(route, plan));
    check_budget(deadline);
    return result;
}

SceneGeometry face_table(const Value& scene) {
    const Value& solids = key(scene, "solids");
    std::vector<std::string> ids;
    for (std::size_t i = 0; i < items(solids).size(); ++i) ids.push_back("s" + std::to_string(i));
    return SceneGeometry(codec::from_value<std::vector<Box>>(solids, "solids"), std::move(ids));
}

Value scene_check(const Value& scene, const Value& positions, const Value& movement, const Value& ground, double seconds,
                  const Value& contacts) {
    const auto deadline = deadline_after(seconds);
    const Value result = check_scene(face_table(scene),
                                     object({{"action", text("sceneCheck")}, {"scene", scene}, {"positions", positions},
                                             {"movement", movement}, {"expectedGround", ground},
                                             {"contacts", is_truthy(contacts) ? contacts : array({})}}),
                                     seconds);
    check_budget(deadline);
    return result;
}

Value geometry_check(const Value& geometry, const Object& plan, const Object& candidate, const Object& vertical,
                     const SolveHooks& hooks, double seconds, const SceneGeometry* faces) {
    const VerticalCheck check =
        codec::from_value<VerticalCheck>(merged(object({{"feasible", boolean(true)}}), object(vertical)), "vertical");
    const std::optional<SceneGeometry> own = faces ? std::nullopt : std::optional(face_table(geometry));
    return to_value(check_geometry(faces ? *faces : *own, codec::from_value<CollisionScene>(geometry, "geometry"),
                                   plan_from_value(object(plan)), candidate_from_value(object(candidate)), check, hooks,
                                   seconds));
}

Object evidence_plan(const Value& plan) {
    Object out = fields(plan);
    erase(out, "movementUnits");
    return out;
}

Route evidence_route(const Value& route) {
    Object current = fields(to_value(Route{}));
    for (const char* name : {"initial", "physicsThreshold"})
        if (const Value* saved = get(fields(route), name)) put(current, name, *saved);
    return route_from_value(object(std::move(current)));
}

VerticalCheck evidence_vertical_check(const Value& route_value, const Value& profile_value, const Plan& plan) {
    const Route route = evidence_route(route_value);
    Profile profile = evidence_profile(profile_value);
    if (profile.position.empty()) {
        profile.grounded = plan.grounded;
        profile.grounded.push_back(true);
        const VerticalCheck replayed = validate_vertical_schedule(route, profile, plan);
        profile.position = replayed.y;
        profile.velocity = replayed.vy;
    }
    return validate_vertical_schedule(route, profile, plan);
}

SolveHooks route_compiler() {
    SolveHooks h;
    h.compile = [](const CoefficientRequest& request, double seconds) {
        const auto deadline = deadline_after(seconds);
        const Coefficients result = compile_coefficients(request);
        check_budget(deadline);
        return result;
    };
    h.derive_footprints = [](const std::vector<RouteFace>& faces, double seconds) {
        const auto deadline = deadline_after(seconds);
        std::vector<Region> footprints = route_footprints(faces);
        check_budget(deadline);
        return footprints;
    };
    h.check_scene = [](const SceneGeometry& faces, const CollisionScene& geometry, const SceneCheckRequest& request,
                       double seconds) {
        const auto deadline = deadline_after(seconds);
        const SceneCheck result = check_scene(faces, geometry, request, seconds);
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
    h.check_scene = [](const SceneGeometry& faces, const CollisionScene& geometry, const SceneCheckRequest& request,
                       double seconds) {
        return check_scene(faces, geometry, request, seconds);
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

std::vector<std::string> solid_blocks(const Scene& scene) {  // as the engine builds them
    std::vector<std::string> out(scene.collision_scene.value().solids.size());
    for (const Support& b : scene.blocks) out.at(static_cast<std::size_t>(b.solid_index.value())) = b.id;
    return out;
}

}  // namespace pkc::test
