// Solve scope, solve identity and validation prefixes.
#include "pkc/search/identity.hpp"

#include <algorithm>
#include <set>
#include <string>
#include <vector>

#include "../schema.hpp"
#include "../value_ops.hpp"
#include "pkc/canonical.hpp"
#include "pkc/program.hpp"
#include "pkc/vertical.hpp"

namespace pkc {
namespace {

const double kHalfWidth = f32(0.6) / 2;  // half the player's width
const double kBodyHeight = f32(1.8);     // the player's height

Array listed(const Object& object, const char* key) {
    const Value* value = get(object, key);
    return value ? items(*value) : Array{};
}

}  // namespace

Value solve_scope(const Scene& scene, const Value& program_value, const Value& supplied) {
    const Object& program = fields(program_value);
    const Value* saved = get(program, "solveScope");
    const Value source = !is_null(supplied) ? supplied : saved ? *saved : object({});
    const Object& value = fields(source);
    for (const auto& [key, unused] : value)
        if (key != "purpose" && key != "modeledBlocks" && key != "through") fail("Unknown solve scope field");
    const Value* purpose_value = get(value, "purpose");
    const Value purpose = purpose_value ? *purpose_value : text("complete");
    if (!json_equal(purpose, text("preliminary")) && !json_equal(purpose, text("complete")))
        fail("Solve purpose must be preliminary or complete");
    const Object& profile = fields(at(program, "profile"));
    const Value& n = at(profile, "duration");
    const Value* through_value = get(value, "through");
    const Value through = through_value ? *through_value : n;
    if (!std::holds_alternative<std::int64_t>(through.data) || !(0 < as_int(through) && as_int(through) <= as_int(n)))
        fail("Solve scope must cover a nonempty prefix of the program");
    std::set<std::string> names;
    for (const Support& b : scene.blocks) {
        names.insert(b.id);
        names.insert(b.source_block.value());
    }
    Array defaults;
    for (const auto& name : names) defaults.push_back(text(name));
    const Value* requested_value = get(value, "modeledBlocks");
    const Value requested = requested_value ? *requested_value : array(defaults);
    auto named = [&](const Value& name) {
        const auto* s = std::get_if<std::string>(&name.data);
        return s && names.count(*s);
    };
    if (!is_list(requested) || !std::all_of(items(requested).begin(), items(requested).end(), named))
        fail("Unknown modeled block");
    const std::vector<Box>& solids_list = scene.collision_scene.value().solids;
    Array solids;
    for (const Support& block : scene.blocks)
        if (contains(items(requested), text(block.id)) || contains(items(requested), text(block.source_block.value())))
            solids.push_back(integer_value(block.solid_index.value()));
    if (as_text(purpose) == "complete" && (as_int(through) != as_int(n) || solids.size() != solids_list.size()))
        fail("Complete solves must model the full declared scene and horizon");
    Array active;
    for (const auto& i : solids) active.push_back(to_value(solids_list.at(as_int(i))));
    for (const auto& e : listed(profile, "contactEvents")) {
        const Object& event = fields(e);
        if (as_int(at(event, "offset")) >= as_int(through)) continue;
        for (const auto& box : items(at(event, "boxes")))
            if (!contains(active, box)) fail("Selected contacts must belong to the modeled scene");
    }
    std::set<std::string> modeled;
    for (const auto& name : items(requested)) modeled.insert(as_text(name));
    Array modeled_blocks;
    for (const auto& name : modeled) modeled_blocks.push_back(text(name));
    return object({{"version", integer_value(1)}, {"purpose", purpose}, {"through", through},
                   {"solidIndices", array(std::move(solids))}, {"modeledBlocks", array(std::move(modeled_blocks))}});
}

std::string solve_identity(const Scene& scene, const Value& program, const Value& objective, const Value& scope,
                           const Value& route, const Value& coefficients) {
    return digest(object({{"version", integer_value(1)}, {"initial", to_value(scene.initial)},
                          {"geometry", to_value(scene.collision_scene.value())}, {"inputs", to_value(scene.inputs)},
                          {"program", text(program_physics_key(program_from_value(program)))},
                          {"objective", objective}, {"scope", scope}, {"route", route},
                          {"body", array({real(kHalfWidth), real(kBodyHeight)})}, {"coefficients", coefficients}}));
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
    std::vector<Value> contacts;
    for (const Value& e : plan.scene_contacts)
        if (as_int(at(fields(e), "offset")) < through) contacts.push_back(e);
    plan.scene_contacts = std::move(contacts);
    std::vector<SupportCheck> checks;
    for (const SupportCheck& c : plan.support_checks)
        if (std::get<0>(c) < through) checks.push_back(c);
    plan.support_checks = std::move(checks);
    cut(candidate.positions, through + 1);
    cut(candidate.velocity, through + 1);
    cut(candidate.yaw, through);
    if (candidate.raw_movement) cut(*candidate.raw_movement, through);
    if (candidate.movement) {
        Array movement = items(*candidate.movement);
        cut(movement, through);
        candidate.movement = array(std::move(movement));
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
