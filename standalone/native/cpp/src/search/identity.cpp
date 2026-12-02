// Solve scope, solve identity and validation prefixes.
#include "pkc/search/identity.hpp"

#include <algorithm>
#include <set>
#include <string>
#include <vector>

#include "../coefficient_records.hpp"
#include "../schema.hpp"
#include "../value_ops.hpp"
#include "anchors/adapter_records.hpp"
#include "result_records.hpp"
#include "pkc/canonical.hpp"
#include "pkc/program.hpp"
#include "pkc/scene/geometry.hpp"
#include "pkc/search/engine.hpp"
#include "pkc/vertical.hpp"

namespace pkc {
namespace {

const double kHalfWidth = f32(0.6) / 2;  // half the player's width
const double kBodyHeight = f32(1.8);     // the player's height


}  // namespace

SolveScope solve_scope(const Scene& scene, const Program& program) {
    const ScopeRequest request = program.solve_scope.value_or(ScopeRequest{});
    SolveScope scope;
    scope.purpose = request.purpose.value_or("complete");
    if (scope.purpose != "preliminary" && scope.purpose != "complete")
        fail("Solve purpose must be preliminary or complete");
    const std::int64_t n = program.profile.duration;
    scope.through = request.through.value_or(n);
    if (!(0 < scope.through && scope.through <= n)) fail("Solve scope must cover a nonempty prefix of the program");
    std::set<std::string> names;
    for (const Support& b : scene.blocks) {
        names.insert(b.id);
        names.insert(b.source_block.value());
    }
    const std::vector<std::string> requested =
        request.modeled_blocks ? *request.modeled_blocks : std::vector<std::string>(names.begin(), names.end());
    for (const std::string& name : requested)
        if (!names.count(name)) fail("Unknown modeled block");
    const auto modeled = [&](const std::string& name) {
        return std::find(requested.begin(), requested.end(), name) != requested.end();
    };
    const std::vector<Box>& solids = scene.collision_scene.value().solids;
    for (const Support& block : scene.blocks)
        if (modeled(block.id) || modeled(block.source_block.value()))
            scope.solid_indices.push_back(block.solid_index.value());
    if (scope.purpose == "complete" && (scope.through != n || scope.solid_indices.size() != solids.size()))
        fail("Complete solves must model the full declared scene and horizon");
    for (const ContactEvent& event : program.profile.contact_events) {
        if (event.offset >= scope.through) continue;
        for (const Box& box : event.boxes.value())
            if (std::none_of(scope.solid_indices.begin(), scope.solid_indices.end(), [&](std::int64_t i) {
                    return same_box(solids.at(static_cast<std::size_t>(i)), box);
                }))
                fail("Selected contacts must belong to the modeled scene");
    }
    const std::set<std::string> sorted(requested.begin(), requested.end());
    scope.modeled_blocks.assign(sorted.begin(), sorted.end());
    return scope;
}

std::string solve_identity(const Scene& scene, const Program& program, const Objective& objective,
                           const SolveScope& scope, const EvaluateOptions& options, const Coefficients& coefficients) {
    const Value route = object({{"adapter", options.adapter_identity ? codec::encode(*options.adapter_identity) : kNull},
                                {"policy", codec::encode(options.policy)}, {"nodeQuery", boolean(options.node_query)}});
    return digest(object({{"version", integer_value(1)}, {"initial", to_value(scene.initial)},
                          {"geometry", to_value(scene.collision_scene.value())}, {"inputs", to_value(scene.inputs)},
                          {"program", text(program_physics_key(program))},
                          {"objective", to_value(objective)}, {"scope", codec::encode(scope)}, {"route", route},
                          {"body", array({real(kHalfWidth), real(kBodyHeight)})},
                          {"coefficients", codec::encode(coefficients)}}));
}

std::tuple<Plan, Candidate, VerticalCheck> validation_prefix(Plan plan, Candidate candidate, VerticalCheck vertical,
                                                             std::int64_t through) {
    if (through == plan.ticks) return {std::move(plan), std::move(candidate), std::move(vertical)};
    const auto cut = [](auto& list, std::int64_t n) {
        if (static_cast<std::int64_t>(list.size()) > n) list.resize(static_cast<std::size_t>(n));
    };
    plan.ticks = through;
    cut(plan.jump, through);
    cut(plan.grounded, through);
    if (plan.sneak) cut(*plan.sneak, through);
    if (plan.ladder_ticks) cut(*plan.ladder_ticks, through + 1);
    std::vector<SceneContact>& contacts = plan.scene_contacts;
    const auto later = [&](const SceneContact& c) { return c.state > through; };
    contacts.erase(std::remove_if(contacts.begin(), contacts.end(), later), contacts.end());
    std::vector<SupportCheck> checks;
    for (const SupportCheck& c : plan.support_checks)
        if (std::get<0>(c) < through) checks.push_back(c);
    plan.support_checks = std::move(checks);
    cut(candidate.positions, through + 1);
    cut(candidate.velocity, through + 1);
    cut(candidate.yaw, through);
    if (candidate.raw_movement) cut(*candidate.raw_movement, through);
    if (candidate.movement) {
        CompiledMovement& movement = *candidate.movement;
        cut(movement.horizontal_collision, through + 1);
        for (auto* per_tick : {&movement.ground, &movement.sprinting, &movement.air_sprinting}) cut(*per_tick, through);
        cut(movement.move_forward, through);
        cut(movement.move_strafe, through);
    }
    if (candidate.friction) cut(*candidate.friction, through);
    cut(vertical.y, through + 1);
    cut(vertical.vy, through + 1);
    cut(vertical.on_ground, through + 1);
    cut(vertical.vertical.jump_velocity, through);
    cut(vertical.vertical.sneak, through);
    std::vector<VerticalContact> kept;
    for (const VerticalContact& c : vertical.vertical.contacts)
        if (c.state <= through) kept.push_back(c);
    vertical.vertical.contacts = std::move(kept);
    return {std::move(plan), std::move(candidate), std::move(vertical)};
}

}  // namespace pkc
