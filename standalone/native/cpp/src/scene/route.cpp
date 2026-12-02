// Routes and their schedules. A route is one movement program from a start support to a goal support. Routes stay
// JSON values whose key order and integer and real kinds (canonical digests tell 1 from 1.0) reach plans, so
// arithmetic on values that reach a plan uses Num.
#include "pkc/scene/route.hpp"

#include <algorithm>
#include <cmath>
#include <optional>
#include <set>
#include <tuple>

#include "../schema.hpp"
#include "pkc/constraints/avoidance.hpp"
#include "pkc/constraints/hit_events.hpp"
#include "pkc/movement/contact_combinations.hpp"
#include "pkc/movement/ladder/events.hpp"
#include "pkc/movement/units.hpp"
#include "pkc/scene/objectives.hpp"
#include "pkc/vertical.hpp"

namespace pkc {
namespace {

const double kHalfWidth = f32(0.6) / 2;  // HALF_WIDTH
const double kRadToDeg = 180.0 / M_PI;

bool is_bool(const Value& value) { return std::holds_alternative<bool>(value.data); }
bool is_text(const Value& value, std::initializer_list<const char*> allowed) {
    auto* s = std::get_if<std::string>(&value.data);
    return s && std::any_of(allowed.begin(), allowed.end(), [&](const char* a) { return *s == a; });
}

void check_rectangle(const Value* bounds, const char* shape, const char* bound, const char* empty) {
    if (!bounds || !is_list(*bounds) || items(*bounds).size() != 4) fail(shape);
    const Array& b = items(*bounds);
    for (const auto& v : b) number(v, bound);
    if (num(b[0]).value >= num(b[1]).value || num(b[2]).value >= num(b[3]).value) fail(empty);
}

Array listed(const Object& object, const char* key) {
    const Value* value = get(object, key);
    return value ? items(*value) : Array{};
}

}  // namespace

bool supports(const Object& block, double x, double z) {
    if (const Value* center = get(block, "centerBounds")) {
        const Array& b = items(*center);
        return num(b[0]).value < x && x < num(b[1]).value && num(b[2]).value < z && z < num(b[3]).value;
    }
    const Array& b = items(at(block, "bounds"));
    return x + kHalfWidth > num(b[0]).value && x - kHalfWidth < num(b[1]).value && z + kHalfWidth > num(b[2]).value &&
           z - kHalfWidth < num(b[3]).value;
}

std::array<Num, 4> center_bounds(const Object& block) {
    auto copied = [](const Value& value) {
        const Array& b = items(value);
        return std::array<Num, 4>{num(b[0]), num(b[1]), num(b[2]), num(b[3])};
    };
    if (const Value* derived = get(block, "_derivedFootprint")) return copied(*derived);
    if (const Value* center = get(block, "centerBounds")) return copied(*center);
    const Array& b = items(at(block, "bounds"));
    Num half = flt(kHalfWidth);
    return {sub(num(b[0]), half), add(num(b[1]), half), sub(num(b[2]), half), add(num(b[3]), half)};
}

Value prepare_support(const Value& block_value, std::size_t index) {
    if (!is_object(block_value)) fail("Invalid block");
    Object block = fields(block_value);
    const Value& id = get_or_insert(block, "id", text(std::to_string(index)));
    auto* id_text = std::get_if<std::string>(&id.data);
    if (!id_text || id_text->empty()) fail("Block IDs must be nonempty strings");
    if ((get(block, "bounds") != nullptr) == (get(block, "centerBounds") != nullptr))
        fail("Supply either collision bounds or an explicit center region");
    const Value* bounds = get(block, "bounds");
    check_rectangle(bounds ? bounds : get(block, "centerBounds"), "Block bounds must be [minX, maxX, minZ, maxZ]",
                    "block bound", "Block bounds are empty");
    number(get_or_null(block, "top"), "block top");
    return object(std::move(block));
}

Value prepare_initial(const Value& initial_value, const Object& start) {
    if (!is_object(initial_value)) fail("Supply an initial state");
    Object initial = fields(initial_value);
    for (const char* key : {"position", "velocity"}) {
        const Value& values = get_or_null(initial, key);
        if (!is_list(values) || items(values).size() != 3) fail(std::string("Initial ") + key + " must be [X,Y,Z]");
        for (const auto& v : items(values)) number(v, std::string("initial ") + key);
    }
    number(get_or_insert(initial, "yaw", real(0.0)), "initial yaw");
    const Array& position = items(at(initial, "position"));
    if (std::abs(sub(num(position[1]), num(get_or_null(start, "top"))).value) > 1e-7)
        fail("The initial feet height must equal the start block top");
    if (!supports(start, num(position[0]).value, num(position[2]).value))
        fail("The initial player must overlap the start block");
    return object(std::move(initial));
}

Value prepare_inputs(const Value& inputs_value) {
    if (!is_object(inputs_value)) fail("Invalid input policy");
    Object inputs = fields(inputs_value);
    for (auto [key, fallback] : {std::pair{"forward", f32(0.98)}, std::pair{"strafe", 0.0}})
        if (std::abs(number(get_or_insert(inputs, key, real(fallback)), key).value) > 1)
            fail("Movement inputs must be at the scaled moveFlying range");
    for (auto [key, fallback] : {std::pair{"sprint", true}, std::pair{"incomingSprint", false}, std::pair{"force45", false}})
        if (!is_bool(get_or_insert(inputs, key, boolean(fallback)))) fail(std::string(key) + " must be boolean");
    if (std::abs(num(at(inputs, "forward")).value - f32(0.98)) > 1e-7 || num(at(inputs, "strafe")).value != 0)
        fail("The first route family uses forward movement without strafe");
    return object(std::move(inputs));
}

Value prepare_route(const Value& request) {
    if (!is_object(request)) fail("Expected a version 2 program route");
    Object route = fields(request);
    const auto* version = std::get_if<std::int64_t>(&get_or_null(route, "version").data);
    if (!version || *version != 2) fail("Expected a version 2 program route");
    put(route, "objective", objective_spec(get(route, "objective")));
    if (const Value* required = get(route, "terminalSupportRequired"); required && !is_bool(*required))
        fail("terminalSupportRequired must be boolean");
    const Value* threshold = get(route, "physicsThreshold");
    if (number(threshold ? *threshold : real(.005), "physicsThreshold").value < 0)
        fail("physicsThreshold must be nonnegative");
    const Value& blocks_value = get_or_null(route, "blocks");
    if (!is_list(blocks_value) || items(blocks_value).size() != 2) fail("Supply a start block and a landing block");
    Array blocks;
    for (std::size_t i = 0; i < items(blocks_value).size(); ++i)
        blocks.push_back(prepare_support(items(blocks_value)[i], i));
    put(route, "blocks", array(blocks));
    const Value& profile_value = get_or_null(route, "profile");
    if (!is_object(profile_value)) fail("Supply the route's movement profile");
    const Object& profile = fields(profile_value);
    const std::int64_t duration = integer(get_or_null(profile, "duration"), "duration", 1, 200);
    // grounded holds every state, including the landing; jump holds every input.
    for (auto [key, size] : {std::pair{"grounded", duration + 1}, std::pair{"jump", duration}}) {
        const Value& flags = get_or_null(profile, key);
        if (!is_list(flags) || static_cast<std::int64_t>(items(flags).size()) != size)
            fail(std::string("The profile's ") + key + " flags do not match its duration");
    }
    if (!is_text(get_or_null(profile, "landingPhase"), {"pre", "post"})) fail("Landing phases must be pre or post");
    put(route, "initial", prepare_initial(get_or_null(route, "initial"), fields(blocks[0])));
    put(route, "inputs", prepare_inputs(get_or_insert(route, "inputs", object({}))));
    if (is_truthy(get_or_null(route, "obstacles"))) fail("Obstacle scenes require the integration replay adapter");
    for (const char* field : {"ladderTicks", "ladderPattern", "contacts", "vertical"})
        if (get(route, field))
            fail(std::string(field) + " needs a retiming adapter; it cannot be omitted from the compiled request");
    const Value constraints_value = get_or_insert(route, "constraints", array({}));
    if (!is_list(constraints_value)) fail("Constraints must be a list");
    for (const auto& row_value : items(constraints_value)) {
        if (!is_object(row_value)) fail("Invalid route constraint");
        const Object& row = fields(row_value);
        integer(get_or_null(row, "t1"), "constraint tick", 0, duration);
        if (!is_text(get_or_null(row, "mode"), {"X", "Z"})) fail("Only X/Z constraints are supported");
        if (!is_text(get_or_null(row, "cmp"), {"GE", "LE", "EQ"})) fail("Invalid route comparison");
        number(get_or_null(row, "rhs"), "constraint rhs");
    }
    validate_passages(route);
    validate_hits(route);
    validate_ladder_events(route);
    validate_contact_events(route);
    return object(std::move(route));
}

Array route_constraint_walls(const Object& route) {
    Array walls;
    for (const auto& row_value : items(at(route, "constraints"))) {
        const Object& row = fields(row_value);
        const Value* name = get(row, "name");
        walls.push_back(object({{"mode", at(row, "mode")}, {"t1", at(row, "t1")}, {"cmp", at(row, "cmp")},
                                {"rhs", at(row, "rhs")}, {"name", name ? *name : text("route")}}));
    }
    return walls;
}

Value schedule(const Value& route_value) {
    const Object& route = fields(route_value);
    // A route that skipped prepare_route (a saved one) gets the same refusal instead of a schedule without its events.
    for (const auto& [name, what] : {std::pair{"passages", "passages"}, {"hitEvents", "wall hits"},
                                     {"ladderEvents", "ladder events"}})
        if (is_truthy(get_or_null(route, name)))
            throw Unsupported(std::string("a route with ") + what +
                              " is not supported (deprecated; see docs/design/ROUTE_EVENT_EVALUATION.md)");
    const Array& blocks = items(at(route, "blocks"));
    const Object& profile = fields(at(route, "profile"));
    const std::int64_t ticks = as_int(at(profile, "duration"));
    const Array& listed_grounded = items(at(profile, "grounded"));
    const Array grounded(listed_grounded.begin(), listed_grounded.end() - 1);
    const Array& jump = items(at(profile, "jump"));
    std::vector<std::tuple<std::int64_t, std::int64_t, std::string>> supports_at = {{0, 0, "initial"}};
    const Value* required = get(route, "terminalSupportRequired");
    Array walls;
    const Num clearance = flt(kSolverMargin);
    {
        auto bounds = center_bounds(fields(blocks.at(0)));
        for (int a = 0; a < 2; ++a) {
            const char* axis = a == 0 ? "X" : "Z";
            Num lower = add(flt(std::nextafter(bounds[2 * a].value, INFINITY)), clearance);
            Num upper = sub(flt(std::nextafter(bounds[2 * a + 1].value, -INFINITY)), clearance);
            std::string name = std::string("initial:0:") + axis;
            walls.push_back(object({{"mode", text(axis)}, {"t1", integer_value(0)}, {"cmp", text("GE")},
                                    {"rhs", value(lower)}, {"name", text(name + ":lo")}}));
            walls.push_back(object({{"mode", text(axis)}, {"t1", integer_value(0)}, {"cmp", text("LE")},
                                    {"rhs", value(upper)}, {"name", text(name + ":hi")}}));
        }
    }
    // The final landing is checked but has no rows of its own: its contact or named case bounds its region.
    if (!required || is_truthy(*required))
        supports_at.emplace_back(as_text(at(profile, "landingPhase")) == "post" ? ticks : ticks - 1, 1, "landing");
    for (auto& wall : route_constraint_walls(route)) walls.push_back(std::move(wall));
    CompiledHits hits = compile_hits(route);
    walls.insert(walls.end(), hits.rows.begin(), hits.rows.end());
    Array contacts, scene_contacts = hits.scene_contacts;
    Object extra;
    const Array route_events = listed(route, "contactEvents");
    for (const auto& row : listed(profile, "positionConstraints")) walls.push_back(row);
    for (const auto& case_value : listed(profile, "caseEvents")) {
        const Object& c = fields(case_value);
        const Value& kind = at(c, "case");
        if (is_text(kind, {"normal_step", "slab_boost"})) {
            bool owned = std::any_of(route_events.begin(), route_events.end(), [&](const Value& e_value) {
                const Object& e = fields(e_value);
                if (!json_equal(get_or_null(e, "role"), text("step")) || !json_equal(at(e, "offset"), at(c, "input")) ||
                    !json_equal(at(e, "plane"), at(c, "plane")))
                    return false;
                const Array& event_boxes = items(at(e, "boxes"));
                for (const auto& b : items(at(c, "boxes")))
                    if (contains(event_boxes, b)) return true;
                return false;
            });
            if (owned) continue;
        }
        scene_contacts.push_back(object({{"state", integer_value(as_int(at(c, "input")) + 1)}, {"axis", integer_value(1)},
                                         {"direction", integer_value(-1)}, {"plane", at(c, "plane")},
                                         {"boxes", at(c, "boxes")}, {"movementCase", kind}}));
    }
    std::vector<bool> ladder(ticks + 1, false), sneak(ticks, false);
    if (const Value* flags = get(profile, "ladderTicks")) {
        ladder.clear();
        for (const auto& v : items(*flags)) ladder.push_back(is_truthy(v));
    }
    if (const Value* flags = get(profile, "sneak")) {
        sneak.clear();
        for (const auto& v : items(*flags)) sneak.push_back(is_truthy(v));
    }
    if (static_cast<std::int64_t>(ladder.size()) != ticks + 1 || static_cast<std::int64_t>(sneak.size()) != ticks)
        fail("Profile medium/input arrays have inconsistent lengths");
    auto any = [](const std::vector<bool>& flags) { return std::find(flags.begin(), flags.end(), true) != flags.end(); };
    if (any(ladder) || any(sneak)) {
        Array l, s;
        for (bool v : ladder) l.push_back(boolean(v));
        for (bool v : sneak) s.push_back(boolean(v));
        put(extra, "ladderTicks", array(std::move(l)));
        put(extra, "sneak", array(std::move(s)));
    }
    CompiledContacts compiled = compile_contact_events(route);
    walls.insert(walls.end(), compiled.rows.begin(), compiled.rows.end());
    contacts.insert(contacts.end(), compiled.horizontal.begin(), compiled.horizontal.end());
    scene_contacts.insert(scene_contacts.end(), compiled.scene.begin(), compiled.scene.end());
    Array merged_contacts = merge_contacts(contacts, false);
    Array merged_scene = merge_contacts(scene_contacts, true);
    if (!compiled.vertical.empty()) {
        Array vertical;
        for (const auto& c : compiled.vertical) vertical.push_back(object(with(fields(c), "axis", integer_value(1))));
        put(extra, "verticalContacts", array(merge_contacts(vertical, false)));
    }
    const Value* units = get(route, "movementUnits");
    put(extra, "movementUnits", units && !is_null(*units) ? *units : array(movement_program(ticks)));
    if (json_equal(get_or_null(profile, "composition"), text("movement_program")))
        put(extra, "movementComposition", boolean(true));
    Array support_checks;
    for (const auto& [tick, index, kind] : supports_at)
        support_checks.push_back(array({integer_value(tick), integer_value(index), text(kind)}));
    Object plan = {{"ticks", integer_value(ticks)},
                   {"grounded", array(grounded)},
                   {"jump", array(jump)},
                   {"supportChecks", array(std::move(support_checks))},
                   {"walls", array(std::move(walls))},
                   {"passageFailures", array({})},
                   {"contacts", array(std::move(merged_contacts))},
                   {"sceneContacts", array(std::move(merged_scene))}};
    for (auto& field : extra) plan.push_back(std::move(field));
    return object(std::move(plan));
}

Value initial_guess(const Value& route_value, const Value& plan_value, const Value* parent) {
    const Object& route = fields(route_value);
    const Object& plan = fields(plan_value);
    const Array& blocks = items(at(route, "blocks"));
    Value yaw = at(fields(at(route, "initial")), "yaw");
    const std::int64_t ticks = as_int(at(plan, "ticks"));
    Array result(ticks, yaw);
    const bool has_parent = parent && is_truthy(*parent);
    const Array* prior = has_parent ? &items(at(fields(at(fields(*parent), "candidate")), "yaw")) : nullptr;
    if (prior)
        for (std::size_t t = 0; t < std::min(prior->size(), result.size()); ++t) result[t] = (*prior)[t];
    // Face from the start's centre toward the goal's on every tick the parent did not fix.
    auto target = center_bounds(fields(blocks.at(1)));
    auto source = center_bounds(fields(blocks.at(0)));
    double dx = sub(sub(add(target[0], target[1]), source[0]), source[1]).value / 2;
    double dz = sub(sub(add(target[2], target[3]), source[2]), source[3]).value / 2;
    if (dx != 0 || dz != 0) {
        const Value facing = real(kRadToDeg * std::atan2(-dx, dz));
        for (std::int64_t t = prior ? static_cast<std::int64_t>(prior->size()) : 0; t < ticks; ++t) result[t] = facing;
    }
    if (is_truthy(at(fields(at(route, "inputs")), "force45"))) {
        const Array& jump = items(at(plan, "jump"));
        for (std::size_t t = 0; t < result.size(); ++t)
            if ((!prior || t >= prior->size()) && !is_truthy(jump[t])) result[t] = value(add(num(result[t]), whole(45)));
    }
    if (!parent || is_null(*parent))
        if (const Value* warm = get(route, "warmYaw"); warm && is_truthy(*warm))
            for (std::size_t t = 0; t < std::min(items(*warm).size(), result.size()); ++t) result[t] = items(*warm)[t];
    return array(std::move(result));
}

}  // namespace pkc
