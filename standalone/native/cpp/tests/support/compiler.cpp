#include "support/compiler.hpp"

#include <functional>
#include <stdexcept>

#include "pkc/coefficients.hpp"
#include "pkc/numerics/solver.hpp"
#include "pkc/scene/geometry.hpp"
#include "pkc/scene/static_collision.hpp"
#include "support/values.hpp"

namespace pkc::test {

std::chrono::steady_clock::time_point deadline_after(double seconds) {
    return std::chrono::steady_clock::now() +
           std::chrono::duration_cast<std::chrono::steady_clock::duration>(std::chrono::duration<double>(seconds));
}

void check_budget(std::chrono::steady_clock::time_point deadline) {
    if (std::chrono::steady_clock::now() > deadline) throw Timeout("Movement coefficient compilation exceeded the budget");
}

Value coefficient_request(const Value& route, const Value& plan) {
    const Object& r = fields(route);
    const Object& p = fields(plan);
    Object message{{"grounded", at(p, "grounded")}, {"jump", at(p, "jump")}, {"inputs", at(r, "inputs")}};
    if (is_truthy(get_or_null(r, "sharedMovement"))) {
        put(message, "sharedMovement", boolean(true));
        const Value* contacts = get(p, "sceneContacts");
        put(message, "contacts", contacts ? *contacts : array({}));
        for (const char* name : {"sneak", "ladderTicks", "vertical"})
            if (const Value* v = get(p, name)) put(message, name, *v);
    }
    return object(message);
}

Value compile(const Value& route, const Value& plan, double seconds) {
    const auto deadline = deadline_after(seconds);
    const Value result = compile_coefficients(coefficient_request(route, plan));
    check_budget(deadline);
    return result;
}

SceneGeometry face_table(const Value& scene) {
    const Value& solids = key(scene, "solids");
    std::vector<std::string> ids;
    for (std::size_t i = 0; i < items(solids).size(); ++i) ids.push_back("s" + std::to_string(i));
    return SceneGeometry(solids, std::move(ids));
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

SolveHooks route_compiler() {
    const auto within = [](double seconds, const std::function<Value()>& call) {
        const auto deadline = std::chrono::steady_clock::now() + std::chrono::duration_cast<std::chrono::steady_clock::duration>(
                                                                      std::chrono::duration<double>(seconds));
        const Value result = call();
        if (std::chrono::steady_clock::now() > deadline) throw Timeout("Movement coefficient compilation exceeded the budget");
        return result;
    };
    SolveHooks h;
    h.compile = [within](const Value& route, const Value& plan, double seconds) {
        return within(seconds, [&] { return compile_coefficients(coefficient_request(route, plan)); });
    };
    h.derive_footprints = [within](const Value& route, double seconds) {
        return within(seconds, [&] { return route_footprints(key(route, "blocks"), false); });
    };
    h.check_scene = [within](const SceneGeometry& faces, const Value& geometry, const Value& positions,
                             const Value& movement, const Value& ground, double seconds, const Value& contacts,
                             const Object& contract) {
        for (const auto& [name, _] : contract)
            if (name != "sneak" && name != "ladderTicks" && name != "velocities" && name != "friction" &&
                name != "modeledFaces")
                throw std::invalid_argument("Unsupported scene contract");
        Object message{{"action", text("sceneCheck")}, {"scene", geometry},        {"positions", positions},
                       {"movement", movement},         {"expectedGround", ground},
                       {"contacts", is_truthy(contacts) ? contacts : array({})}};
        for (const auto& [name, v] : contract) put(message, name, v);
        return within(seconds, [&] { return check_scene(faces, object(message), seconds); });
    };
    h.solve = [](const Value& problem, double seconds, bool stop_on_feasible,
                 const std::function<void(const Value&)>& on_incumbent) {
        return solve_numerical(problem, seconds, stop_on_feasible, worker(), {}, on_incumbent);
    };
    return h;
}

SolveHooks compiler() {
    SolveHooks h;
    h.check_scene = [](const SceneGeometry& faces, const Value& geometry, const Value& positions, const Value& movement,
                       const Value& ground, double seconds, const Value& contacts, const Object& contract) {
        for (const auto& [name, _] : contract)
            if (name != "sneak" && name != "ladderTicks" && name != "velocities" && name != "friction" &&
                name != "modeledFaces")
                throw std::invalid_argument("Unsupported scene contract");
        Object message{{"action", text("sceneCheck")}, {"scene", geometry},        {"positions", positions},
                       {"movement", movement},         {"expectedGround", ground},
                       {"contacts", is_null(contacts) ? array({}) : contacts}};
        for (const auto& [name, v] : contract) put(message, name, v);
        return check_scene(faces, object(message), seconds);
    };
    h.compile = [](const Value& route, const Value& plan, double seconds) {
        const auto deadline = std::chrono::steady_clock::now() + std::chrono::duration_cast<std::chrono::steady_clock::duration>(
                                                                      std::chrono::duration<double>(seconds));
        const Value result = compile_coefficients(coefficient_request(route, plan));
        if (std::chrono::steady_clock::now() > deadline) throw Timeout("Movement coefficient compilation exceeded the budget");
        return result;
    };
    // The numerical solve on the IPOPT worker built beside the tests.
    h.solve = [](const Value& problem, double seconds, bool stop_on_feasible,
                 const std::function<void(const Value&)>& on_incumbent) {
        return solve_numerical(problem, seconds, stop_on_feasible, worker(), {}, on_incumbent);
    };
    return h;
}

Value solid_blocks(const Value& scene) {  // as the engine builds them
    Array out(items(key(key(scene, "collisionScene"), "solids")).size());
    for (const Value& b : items(key(scene, "blocks")))
        out.at(static_cast<std::size_t>(std::get<std::int64_t>(key(b, "solidIndex").data))) = key(b, "id");
    return array(std::move(out));
}

}  // namespace pkc::test
