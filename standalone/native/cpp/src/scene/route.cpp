// Routes and their schedules. A route is one movement program from a start support to a goal support.
#include "pkc/validation/numerical.hpp"
#include "pkc/scene/route.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <map>
#include <set>
#include <tuple>

#include "../schema.hpp"
#include "records.hpp"
#include "pkc/constraints/avoidance.hpp"
#include "pkc/constraints/hit_events.hpp"
#include "pkc/movement/contact_combinations.hpp"
#include "pkc/movement/ladder/events.hpp"
#include "pkc/scene/geometry.hpp"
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
    if (num(b[0]) >= num(b[1]) || num(b[2]) >= num(b[3])) fail(empty);
}

}  // namespace

bool supports(const RouteFace& face, double x, double z) {
    if (const auto& b = face.center_bounds) return (*b)[0] < x && x < (*b)[1] && (*b)[2] < z && z < (*b)[3];
    const Region& b = face.bounds.value();
    return x + kHalfWidth > b[0] && x - kHalfWidth < b[1] && z + kHalfWidth > b[2] && z - kHalfWidth < b[3];
}

Region center_bounds(const RouteFace& face) {
    if (face.derived_footprint) return *face.derived_footprint;
    if (face.center_bounds) return *face.center_bounds;
    const Region& b = face.bounds.value();
    return {b[0] - kHalfWidth, b[1] + kHalfWidth, b[2] - kHalfWidth, b[3] + kHalfWidth};
}

Route route_from_value(const Value& value) { return codec::from_value<Route>(value, "route"); }
Value to_value(const Route& route) { return codec::encode(route); }
Value to_value(const RouteFace& face) { return codec::encode(face); }
Value to_value(const Plan& plan) { return codec::encode(plan); }
Value to_value(const VerticalSetup& setup) { return codec::encode(setup); }
Plan plan_from_value(const Value& value) { return codec::from_value<Plan>(value, "plan"); }

std::vector<HorizontalContact> merge_contacts(const std::vector<HorizontalContact>& contacts) {
    std::map<std::pair<std::int64_t, std::int64_t>, const HorizontalContact*> merged;
    for (const HorizontalContact& c : contacts) {
        auto [found, inserted] = merged.try_emplace({c.state, c.axis}, &c);
        if (!inserted && (found->second->plane != c.plane ||
                          found->second->direction != c.direction))
            fail("Conflicting contacts on one input axis");
    }
    std::vector<HorizontalContact> result;
    for (const auto& [slot, c] : merged) result.push_back(*c);
    return result;
}

std::vector<SceneContact> merge_contacts(const std::vector<SceneContact>& contacts) {
    const auto same_region = [](const Region& a, const Region& b) {
        return std::equal(a.begin(), a.end(), b.begin(), [](double x, double y) { return x == y; });
    };
    std::map<std::pair<std::int64_t, std::int64_t>, SceneContact> merged;
    for (const SceneContact& c : contacts) {
        auto [found, inserted] = merged.try_emplace({c.state, c.axis}, c);
        if (inserted) continue;
        SceneContact& m = found->second;
        // Scene contacts on one face merge; a ladder ceiling event's names none and merges with any.
        if (m.plane != c.plane || m.direction != c.direction || m.step != c.step ||
            m.movement_case != c.movement_case || (m.face && c.face && *m.face != *c.face) ||
            (m.lower_face && c.lower_face && *m.lower_face != *c.lower_face))
            fail("Conflicting contacts on one input axis");
        if (!m.face) m.face = c.face;
        if (!m.lower_face) m.lower_face = c.lower_face;
        if (c.boxes) {  // ladder geometry's contacts only
            if (!m.boxes) m.boxes.emplace();
            for (const Box& box : *c.boxes)
                if (std::none_of(m.boxes->begin(), m.boxes->end(), [&](const Box& b) { return same_box(b, box); }))
                    m.boxes->push_back(box);
        }
        if (!c.regions) continue;
        if (!m.regions) m.regions.emplace();
        for (const Region& region : *c.regions)
            if (std::none_of(m.regions->begin(), m.regions->end(),
                             [&](const Region& r) { return same_region(r, region); }))
                m.regions->push_back(region);
    }
    std::vector<SceneContact> result;
    for (auto& [slot, c] : merged) result.push_back(std::move(c));
    return result;
}

void validate_route_start(const Route& route) {
    const auto& position = route.initial.position;
    const RouteFace& start = route.faces.at(0);
    if (std::abs(position[1] - start.top) > 1e-7)
        fail("The initial feet height must equal the start face's plane");
    if (!supports(start, position[0], position[2]))
        fail("The initial player must overlap the start face");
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
    const RouteFace block = codec::from_value<RouteFace>(object(start), "block");
    if (std::abs(num(position[1]) - block.top) > 1e-7) fail("The initial feet height must equal the start block top");
    if (!supports(block, num(position[0]), num(position[2]))) fail("The initial player must overlap the start block");
    return object(std::move(initial));
}

Value prepare_inputs(const Value& inputs_value) {
    if (!is_object(inputs_value)) fail("Invalid input policy");
    Object inputs = fields(inputs_value);
    for (auto [key, fallback] : {std::pair{"forward", f32(0.98)}, std::pair{"strafe", 0.0}})
        if (std::abs(number(get_or_insert(inputs, key, real(fallback)), key)) > 1)
            fail("Movement inputs must be at the scaled moveFlying range");
    for (auto [key, fallback] : {std::pair{"sprint", true}, std::pair{"incomingSprint", false}, std::pair{"force45", false}})
        if (!is_bool(get_or_insert(inputs, key, boolean(fallback)))) fail(std::string(key) + " must be boolean");
    if (std::abs(num(at(inputs, "forward")) - f32(0.98)) > 1e-7 || num(at(inputs, "strafe")) != 0)
        fail("The first route family uses forward movement without strafe");
    return object(std::move(inputs));
}

Route prepare_route(const Value& request) {
    if (!is_object(request)) fail("Expected a version 2 program route");
    Object route = fields(request);
    erase(route, "source");  // Original requests retain provenance outside the typed route and resume context.
    const auto* version = std::get_if<std::int64_t>(&get_or_null(route, "version").data);
    if (!version || *version != 2) fail("Expected a version 2 program route");
    put(route, "objective", objective_spec(get(route, "objective")));
    if (const Value* required = get(route, "terminalSupportRequired"); required && !is_bool(*required))
        fail("terminalSupportRequired must be boolean");
    const Value* threshold = get(route, "physicsThreshold");
    if (number(threshold ? *threshold : real(.005), "physicsThreshold") < 0)
        fail("physicsThreshold must be nonnegative");
    const Value& faces_value = get_or_null(route, "faces");
    if (!is_list(faces_value) || items(faces_value).size() != 2) fail("Supply a start face and a goal face");
    Array faces;
    for (std::size_t i = 0; i < items(faces_value).size(); ++i)
        faces.push_back(prepare_support(items(faces_value)[i], i));
    put(route, "faces", array(faces));
    const Value& profile_value = get_or_null(route, "profile");
    if (!is_object(profile_value)) fail("Supply the route's movement profile");
    const Object& profile = fields(profile_value);
    const std::int64_t duration = integer(get_or_null(profile, "duration"), "duration", 1,
                                          std::numeric_limits<std::int64_t>::max() - 1);
    // grounded holds every state, including the landing; jump holds every input.
    for (auto [key, size] : {std::pair{"grounded", duration + 1}, std::pair{"jump", duration}}) {
        const Value& flags = get_or_null(profile, key);
        if (!is_list(flags) || static_cast<std::int64_t>(items(flags).size()) != size)
            fail(std::string("The profile's ") + key + " flags do not match its duration");
    }
    if (!is_text(get_or_null(profile, "landingPhase"), {"pre", "post"})) fail("Landing phases must be pre or post");
    put(route, "initial", prepare_initial(get_or_null(route, "initial"), fields(faces[0])));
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
    Route prepared = route_from_value(object(std::move(route)));
    const bool shared = prepared.shared_movement.value_or(false);
    validate_ceiling_events(prepared.ceiling_events, duration, shared);
    validate_contact_events(prepared.profile.profile.contact_events, duration, shared);
    return prepared;
}

std::vector<ConstraintRow> route_constraint_walls(const Route& route) {
    std::vector<ConstraintRow> walls;
    for (const ConstraintRow& row : route.constraints)
        walls.push_back(ConstraintRow{row.cmp, row.mode, row.name.value_or("route"), row.rhs, row.t1});
    return walls;
}

Plan schedule(const Route& route) {
    if (!route.ladder_events.empty())
        throw Unsupported("a route with ladder events is not supported (deprecated; see "
                          "docs/design/ROUTE_EVENT_EVALUATION.md)");
    const Profile& profile = route.profile.profile;
    const std::int64_t ticks = profile.duration;
    Plan plan;
    plan.ticks = ticks;
    plan.grounded.assign(profile.grounded.begin(), profile.grounded.end() - 1);
    plan.jump = profile.jump;
    plan.support_checks = {{0, 0, SupportKind::initial}};
    std::vector<ConstraintRow>& walls = plan.walls;
    {
        const Region bounds = center_bounds(route.faces.at(0));
        for (int a = 0; a < 2; ++a) {
            const Axis axis = a == 0 ? Axis::x : Axis::z;
            const double lower = std::nextafter(bounds[2 * a], INFINITY) + kSolverMargin;
            const double upper = std::nextafter(bounds[2 * a + 1], -INFINITY) - kSolverMargin;
            const std::string name = "initial:0:" + std::string(codec::enum_name(axis));
            walls.push_back(ConstraintRow{Comparison::greater_equal, coordinate_mode(axis), name + ":lo", lower, 0});
            walls.push_back(ConstraintRow{Comparison::less_equal, coordinate_mode(axis), name + ":hi", upper, 0});
        }
    }
    // The final landing is checked but has no rows of its own: its contact or named case bounds its region.
    if (route.terminal_support_required.value_or(true))
        plan.support_checks.emplace_back(profile.landing_phase == LandingPhase::post ? ticks : ticks - 1, 1,
                                         SupportKind::landing);
    for (ConstraintRow& row : route_constraint_walls(route)) walls.push_back(std::move(row));
    CompiledHits hits = compile_hits(route);
    walls.insert(walls.end(), hits.rows.begin(), hits.rows.end());
    std::vector<SceneContact> scene_contacts = std::move(hits.scene_contacts);
    // The solve has no use for a row's key part: without it a cached plan cannot carry one program's parts to another.
    for (ConstraintRow row : profile.position_constraints) {
        row.part.reset();
        walls.push_back(std::move(row));
    }
    for (const CaseEvent& c : profile.case_events) {
        if (c.movement_case == MovementCase::normal_step || c.movement_case == MovementCase::slab_boost) {
            const auto owns = [&](const ContactEvent& e) {
                return e.role == ContactRole::step && e.offset == c.input && e.plane == c.plane && e.face == c.face;
            };
            if (std::any_of(profile.contact_events.begin(), profile.contact_events.end(), owns)) continue;
        }
        SceneContact& contact = scene_contacts.emplace_back();
        contact.state = c.input + 1;
        contact.axis = 1;
        contact.direction = -1;
        contact.plane = c.plane;
        contact.face = c.face;
        contact.movement_case = c.movement_case;
        contact.lower_face = c.lower_face;
    }
    if (static_cast<std::int64_t>(profile.ladder_ticks.size()) != ticks + 1 ||
        static_cast<std::int64_t>(profile.sneak.size()) != ticks)
        fail("Profile medium/input arrays have inconsistent lengths");
    auto any = [](const std::vector<bool>& flags) { return std::find(flags.begin(), flags.end(), true) != flags.end(); };
    if (any(profile.ladder_ticks) || any(profile.sneak)) {
        plan.ladder_ticks = profile.ladder_ticks;
        plan.sneak = profile.sneak;
    }
    plan.pressed_ticks = profile.pressed_ticks;
    CompiledContacts compiled = compile_contact_events(route);
    walls.insert(walls.end(), compiled.rows.begin(), compiled.rows.end());
    scene_contacts.insert(scene_contacts.end(), compiled.scene.begin(), compiled.scene.end());
    if (!compiled.vertical.empty()) plan.vertical_contacts = merge_vertical_contacts(compiled.vertical);
    plan.contacts = merge_contacts(compiled.horizontal);
    plan.scene_contacts = merge_contacts(scene_contacts);
    return plan;
}

std::vector<double> initial_guess(const Route& route, const Plan& plan, const Candidate* parent) {
    const std::vector<RouteFace>& faces = route.faces;
    double yaw = route.initial.yaw;
    const std::int64_t ticks = plan.ticks;
    std::vector<double> result(static_cast<std::size_t>(ticks), yaw);
    const std::vector<double>* prior = parent ? &parent->yaw : nullptr;
    if (prior) std::copy_n(prior->begin(), std::min(prior->size(), result.size()), result.begin());
    // Face from the start's centre toward the goal's on every tick the parent did not fix.
    const Region target = center_bounds(faces.at(1)), source = center_bounds(faces.at(0));
    const double dx = (target[0] + target[1] - source[0] - source[1]) / 2;
    const double dz = (target[2] + target[3] - source[2] - source[3]) / 2;
    if (dx != 0 || dz != 0) {
        const double facing = kRadToDeg * std::atan2(-dx, dz);
        for (std::int64_t t = prior ? static_cast<std::int64_t>(prior->size()) : 0; t < ticks; ++t) result[t] = facing;
    }
    if (route.inputs.force45) {
        for (std::size_t t = 0; t < result.size(); ++t)
            if ((!prior || t >= prior->size()) && !plan.jump[t]) result[t] = result[t] + 45.;
        if (plan.pressed_ticks)
            for (const PressedTick& p : *plan.pressed_ticks)
                if (const auto t = static_cast<std::size_t>(p.input); p.press == WeakerPress::no_sprint && (!prior || t >= prior->size()))
                    result[t] += plan.jump[t] ? 135. : 90.;  // S+A
    }
    if (!parent)
        if (const auto& warm = route.warm_yaw)
            std::copy_n(warm->begin(), std::min(warm->size(), result.size()), result.begin());
    return result;
}

}  // namespace pkc
