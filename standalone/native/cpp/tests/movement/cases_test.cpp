#include "pkc/movement/cases.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <functional>
#include <optional>
#include <map>
#include <memory>
#include <set>
#include <stdexcept>
#include <string>
#include <tuple>
#include <utility>
#include <vector>

#include <gtest/gtest.h>

#include "gate_internal.hpp"
#include "pkc/canonical.hpp"
#include "pkc/coefficients.hpp"
#include "pkc/constraints/contacts.hpp"
#include "pkc/movement/generation.hpp"
#include "pkc/movement/units.hpp"
#include "pkc/numerics/solver.hpp"
#include "pkc/program.hpp"
#include "pkc/reachability/service.hpp"
#include "pkc/scene/geometry.hpp"
#include "pkc/scene/normalize.hpp"
#include "pkc/scene/route.hpp"
#include "pkc/scene/static_collision.hpp"
#include "pkc/search/repair.hpp"
#include "pkc/search/anchors/policy.hpp"
#include "pkc/validation/vertical.hpp"
#include "pkc/vertical.hpp"
#include "scene/static_collision_internal.hpp"
#include "schema.hpp"
#include "support/compiler.hpp"
#include "support/movement.hpp"
#include "support/values.hpp"
#include "tools/executable.hpp"

namespace pkc {
namespace {

using test::json;
using test::key;
using test::py_eq;

const double kRestCarry = -kGravity * kYDrag;  // physics/vertical.REST_CARRY

using test::almost_equal;

// Python round(x, 6) for the rhs values these tests print.
double round6(double x) { return std::round(x * 1e6) / 1e6; }

// tests/support/stepping_cases.fixture.
Value fixture(const std::string& name) {
    static const std::map<std::string, std::string> files{{"corner_blip", "corner_blip_up"},
                                                          {"corner_blip_up", "corner_blip_up-low"}};
    const auto renamed = files.find(name);
    const Value data = test::fixture("movement/stepping/" + (renamed == files.end() ? name : renamed->second) + ".json");
    return name == "corner_blip" ? object(with(fields(data), "case", text("corner_blip"))) : data;
}

// movement/program.empty_program(initial, threshold=0.) for a scene's vector initial state; the native one is private
// to search/application.cpp, so the test builds the Python's dict.
Program empty_program(const Value& initial) {
    const Object& i = fields(initial);
    const Value* ground = get(i, "onGround");
    const Value* hit = get(i, "previousHorizontalCollision");
    const Value scalar = object({{"position", items(at(i, "position")).at(1)},
                                 {"velocity", items(at(i, "velocity")).at(1)},
                                 {"onGround", ground ? *ground : boolean(true)},
                                 {"previousHorizontalCollision", hit ? *hit : boolean(false)}});
    const Object& s = fields(scalar);
    Object profile = fields(json(R"({"duration": 0, "jump": [], "sneak": [], "ladderTicks": [false], "contacts": [],
        "contactEvents": [], "caseEvents": [], "positionConstraints": [], "generatedUnits": [],
        "composition": "movement_program", "landingPhase": "post"})"));
    put(profile, "position", array({at(s, "position")}));
    put(profile, "velocity", array({at(s, "velocity")}));
    put(profile, "grounded", array({at(s, "onGround")}));
    Object program = fields(json(R"({"ladderEvents": [], "movementUnits": [], "terminal": "open",
        "terminalSupport": null, "interactions": 0, "trace": null, "threshold": 0.0})"));
    put(program, "initial", scalar);
    put(program, "profile", object(profile));
    return program_from_value(object(program));
}

using test::context;

// The same context with interactionGate=None: no gate, the context's own scene.
GenerationContext ungated_context(const Program& program, const Value& scene) {
    GenerationContext c;
    c.program = std::make_shared<const Program>(program);
    c.state = boundary_state(program);
    c.max_inputs = 40;
    c.threshold = Num{0., false};
    c.scene = std::make_shared<const GenerationScene>(scene);
    return c;
}

bool has_case(const Program& p, const std::string& kind) {
    for (const CaseEvent& e : p.profile.case_events)
        if (e.movement_case == kind) return true;
    return false;
}

// tests/support/stepping_cases._case_programs: InteractionGate.check_program appends a run-off's selection to the
// program's walkOffs, so `landed` edits the program it checks.
std::vector<std::pair<Program, Program>> case_programs(const Value& scene, const std::string& kind) {
    InteractionGate gate(scene);
    const std::string& goal = as_text(key(scene, "goalBlock"));
    Program root = empty_program(key(scene, "initial"));
    root.terminal_support.value = as_text(key(scene, "startBlock"));
    auto landed = [&](Program& p) {
        if (!p.profile.grounded.back() || p.terminal_support.value != goal) return false;
        auto [proof, selection] = gate.check_program(std::make_shared<const Program>(p), kNull);
        if (!is_null(selection)) {
            Object v = fields(to_value(p));
            const Value* walk_offs = get(v, "walkOffs");
            Array all = walk_offs ? items(*walk_offs) : Array{};
            all.push_back(selection);
            put(v, "walkOffs", array(all));
            p = program_from_value(object(v));
        }
        return is_null(proof);
    };
    std::vector<std::pair<Program, Program>> result;
    GenerationContext first = context(root, gate);
    first.cases = std::set<std::string>{kind};
    for (const MovementChoice& choice : generate_choices(kind == "grind" ? "ceiling" : "stepping", first)) {
        std::optional<Program> c = append_choice(root, choice, 60);
        if (!c || !has_case(*c, kind)) continue;
        if (landed(*c)) {
            result.emplace_back(*c, *c);
            continue;
        }
        for (const MovementChoice& next : generate_choices("normal", context(*c, gate))) {
            std::optional<Program> p = append_choice(*c, next, 60);
            if (p && landed(*p)) result.emplace_back(*c, *p);
        }
    }
    return result;
}

std::int64_t hit_of(const Program& p, const std::string& kind) {
    for (const CaseEvent& e : p.profile.case_events)
        if (e.movement_case == kind) return e.anchors.at("hit");
    throw std::invalid_argument("StopIteration");
}

bool corner(const Program& p, const std::string& x_cmp, const std::string& z_cmp) {
    std::map<std::string, std::string> rows;
    for (const PositionConstraint& r : p.profile.position_constraints)
        if (r.name == std::string("case:outside")) rows[r.mode] = r.cmp;
    return rows == std::map<std::string, std::string>{{"X", x_cmp}, {"Z", z_cmp}};
}

// tests/support/stepping_cases.VARIANTS.
bool variant(const std::string& name, const Program& p) {
    if (name == "blip_up-jump") return p.profile.jump.at(hit_of(p, "blip_up"));
    if (name == "blip_up") return !p.profile.jump.at(hit_of(p, "blip_up"));
    if (name == "corner_blip") return !p.profile.jump.at(hit_of(p, "corner_blip")) && corner(p, "LE", "LE");
    if (name == "corner_blip_up") return !p.profile.jump.at(hit_of(p, "corner_blip_up")) && corner(p, "LE", "LE");
    if (name == "corner_jump_cancel") return corner(p, "LE", "GE");
    return true;
}

// tests/support/stepping_cases.fixture_program: the program of the fixture's named variant.
Program fixture_program(const std::string& name) {
    const Value data = fixture(name);
    const Value scene = prepare_scene(key(data, "request"));
    std::vector<Program> wanted;
    for (const auto& [c, p] : case_programs(scene, as_text(key(data, "case"))))
        if (variant(name, p)) wanted.push_back(p);
    const std::int64_t expected = as_int(key(data, "expectedTicks"));
    for (const Program& p : wanted)
        if (p.profile.duration == expected) return p;
    return wanted.at(0);
}

using test::rest_state;
using test::scalar_program;

using Row = std::tuple<std::string, std::string, double>;
using Side = std::vector<Row>;

// ExposureTests.sides (interactionGate=None).
std::vector<Side> sides(const Value& solids, const std::string& kind, const std::optional<Forward>& forward = std::nullopt) {
    Array blocks;
    for (std::size_t i = 0; i < items(solids).size(); ++i)
        blocks.push_back(object({{"id", text("b" + std::to_string(i))}, {"sourceBlock", text("b" + std::to_string(i))},
                                 {"solidIndex", integer_value(static_cast<std::int64_t>(i))},
                                 {"top", items(items(solids)[i]).at(4)}}));
    const Value scene = object({{"collisionScene", object({{"solids", solids}})}, {"blocks", array(blocks)}});
    GenerationContext c;
    c.program = std::make_shared<const Program>(scalar_program(rest_state()));
    c.state = ScalarState{true, Num{1., false}, false, Num{kRestCarry, false}};
    c.max_inputs = 10;
    c.threshold = Num{0., false};
    c.cases = std::set<std::string>{kind};
    c.forward = forward;
    c.scene = std::make_shared<const GenerationScene>(scene);
    std::vector<Side> found;
    for (const MovementChoice& choice : generate_choices("stepping", c)) {
        const Value profile = to_value(choice.profile);
        const Array& events = items(key(profile, "caseEvents"));
        if (events.size() != 1) throw std::invalid_argument("ValueError: expected one case event");
        if (!contains(items(key(events[0], "boxes")), items(solids).at(1))) continue;
        Side rows;
        for (const Value& r : items(key(profile, "positionConstraints"))) {
            const std::string& name = as_text(key(r, "name"));
            if (name == "case:outside" || name == "case:cross_x")
                rows.emplace_back(as_text(key(r, "mode")), as_text(key(r, "cmp")), round6(num(key(r, "rhs")).value));
        }
        std::sort(rows.begin(), rows.end());
        found.push_back(rows);
    }
    return found;
}

std::vector<Side> sorted(std::vector<Side> v) {
    std::sort(v.begin(), v.end());
    return v;
}

Forward forward_of(double x, double z, double dx, double dz) { return Forward{{x, z}, leg_class(dx, dz).allowed, Num{.3, false}}; }

// The Python test's step-height half went through case_profile(..., finish_at=1, jump_at_start=False), a form
// production never calls (native inlines only the production durations, node.cpp); the rule it reached is
// vertical_step's normal_step height check, asserted here directly.
TEST(SteppingCaseTests, ScalarNamedOutcomesAndRejectedControls) {
    const double jump_rise = f32(.42);
    // kind, y, vy, ground, jumps, plane, metadata, expected y, expected ground
    const Value cases = array({
        array({text("normal_step"), integer_value(1), real(kRestCarry), boolean(true), boolean(false), real(1.5),
               json("{}"), real(1.5), boolean(true)}),
        array({text("slab_boost"), integer_value(1), real(kRestCarry), boolean(true), boolean(true), real(1.5),
               json("{}"), real(1.5), boolean(false)}),
        json(R"(["blip", 1.2, -0.4, false, false, 1.5, {"lowerHeight": 1, "higherHeight": 1.5}, 1.5, true])"),
        json(R"(["blip_up", 1.6, -0.8, false, false, 1.6, {"lowerHeight": 1, "higherHeight": 1.5}, 1.6, true])"),
        json(R"(["corner_blip", 1.2, -0.4, false, false, 1.2, {"lowerHeight": 1, "higherHeight": 1.5}, 1.2, true])"),
        json(R"(["corner_blip_up", 1.2, -0.4, false, false, 1.2, {"lowerHeight": 1, "higherHeight": 1.125}, 1.2, true])"),
        array({text("corner_jump_cancel"), integer_value(1), real(kRestCarry), boolean(true), boolean(true),
               integer_value(1), json(R"({"higherHeight": 1.5})"), integer_value(1), boolean(false)}),
        array({text("grind"), integer_value(1), real(kRestCarry), boolean(true), boolean(true), integer_value(1),
               json(R"({"clearance": 0.1})"), integer_value(1), boolean(false)})});
    for (const Value& row : items(cases)) {
        const Array& c = items(row);
        const std::string kind = as_text(c[0]);
        const bool ground = py_truthy(c[3]);
        const std::vector<std::optional<Num>> jump{py_truthy(c[4]) ? std::optional<Num>(Num{jump_rise, false})
                                                                   : std::nullopt};
        auto step = [&](double plane_shift, Array* failures) {
            Object contact{{"state", integer_value(1)}, {"direction", integer_value(-1)},
                           {"plane", real(num(c[5]).value + plane_shift)}, {"case", text(kind)}};
            for (const auto& [k, v] : fields(c[6])) contact.emplace_back(k, v);
            return vertical_step(vertical_rows({object(contact)}), jump, {false}, Num{.005, false}, 0, num(c[1]),
                                 num(c[2]), false, ground, 0, failures);
        };
        Array failures;
        const StepResult result = step(0, &failures);
        EXPECT_TRUE(failures.empty()) << kind;
        EXPECT_EQ(result.proposed.value, num(c[7]).value) << kind;
        EXPECT_EQ(result.carry.value, 0.) << kind;
        EXPECT_EQ(result.ground, py_truthy(c[8])) << kind;
        Array shifted;
        step(1, &shifted);
        EXPECT_FALSE(shifted.empty()) << kind;
    }
    for (double height : {.1, .42, .5, f32(.6), .60001, .75, 1.25}) {
        const Value contact = object({{"state", integer_value(1)}, {"direction", integer_value(-1)},
                                      {"plane", real(1 + height)}, {"case", text("normal_step")}});
        Array failures;
        const StepResult result = vertical_step(vertical_rows({contact}), {std::nullopt}, {false}, Num{.005, false}, 0,
                                                Num{1., false}, Num{kRestCarry, false}, false, true, 0, &failures);
        if (height <= f32(.6)) {
            EXPECT_TRUE(failures.empty()) << height;
            EXPECT_EQ(result.proposed.value, 1 + height) << height;
            EXPECT_TRUE(result.ground) << height;
        } else {
            ASSERT_EQ(failures.size(), 1u) << height;
            EXPECT_TRUE(py_eq(json(R"({"state": 1, "reason": "invalid_movement_case", "case": "normal_step"})"),
                              failures[0])) << height;
        }
    }
}

TEST(SteppingCaseTests, HeightWindowsAndFreeHitTickAreRequired) {
    const double jump_rise = f32(.42);
    const Value cases = array({
        json(R"(["blip", 1.2, -0.1, 1.5, {"lowerHeight": 1}])"),
        json(R"(["blip_up", 1.5, -0.8, 1.5, {"lowerHeight": 1, "higherHeight": 1.5}])"),
        array({text("corner_jump_cancel"), integer_value(1), real(kRestCarry), integer_value(1),
               object({{"higherHeight", real(1 + jump_rise)}})}),
        array({text("grind"), integer_value(1), real(kRestCarry), integer_value(1), json(R"({"clearance": 0.42})")}),
        json(R"(["corner_blip", 1.2, -0.4, 1.2, {"lowerHeight": 1, "higherHeight": 1.9}])"),
        json(R"(["corner_blip_up", 1.2, -0.4, 1.2, {"lowerHeight": 1, "higherHeight": 1.2}])")});
    for (const Value& row : items(cases)) {
        const Array& c = items(row);
        const std::string kind = as_text(c[0]);
        const bool jumps = kind == "grind" || kind == "corner_jump_cancel";
        Object contact{{"state", integer_value(1)}, {"direction", integer_value(-1)}, {"plane", c[3]}, {"case", text(kind)}};
        for (const auto& [k, v] : fields(c[4])) contact.emplace_back(k, v);
        const std::vector<std::optional<Num>> jump{jumps ? std::optional<Num>(Num{jump_rise, false}) : std::nullopt};
        Array failures;
        vertical_step(vertical_rows({object(contact)}), jump, {false}, Num{.005, false}, 0, num(c[1]), num(c[2]), false,
                      jumps, 0, &failures);
        EXPECT_FALSE(failures.empty()) << kind;
    }
}

// tests/support/stepping_cases.fixture_names: every stepping fixture production still generates.
std::vector<std::string> fixture_names() {
    const std::set<std::string> retired{"blip-wall", "corner_blip_up", "corner_blip_up-low"};
    std::vector<std::string> out{"corner_blip", "corner_blip_up"};
    for (const auto& entry : std::filesystem::directory_iterator(std::string(PKC_TEST_FIXTURES) + "/movement/stepping"))
        if (entry.path().extension() == ".json" && !retired.count(entry.path().stem().string()))
            out.push_back(entry.path().stem().string());
    std::sort(out.begin(), out.end());
    return out;
}

Value tail(const Value& list, std::size_t from) {  // list[from:]
    const Array& all = items(list);
    return array(Array(all.begin() + static_cast<std::ptrdiff_t>(std::min(from, all.size())), all.end()));
}

Value head(const Value& list, std::size_t to) {  // list[:to]
    const Array& all = items(list);
    return array(Array(all.begin(), all.begin() + static_cast<std::ptrdiff_t>(std::min(to, all.size()))));
}

// Not ported: test_a_profile_without_landing_phase_compiles_with_pre_landing_timing. The typed Program requires
// landingPhase (src/program.cpp:173), so native compile_program has no 'pre' default (src/gate.cpp:45).

TEST(SteppingCaseTests, GeneratedUnitsRetimeAllCaseControlsConstraintsAndSceneContacts) {
    for (const std::string& name : fixture_names()) {
        SCOPED_TRACE(name);
        const Value data = fixture(name);
        const Value scene = prepare_scene(key(data, "request"));
        const Program program = fixture_program(name);
        const Value compiled = compile_program(scene, program, true);
        Object request = fields(key(compiled, "route"));
        put(request, "maxTotalRunTicks", integer_value(2));
        put(request, "runBounds", json("[[0, 2]]"));
        const Value route = prepare_route(object(request));
        const Value a = schedule(route, {0}), b = schedule(route, {2});
        const Value profile = to_value(program.profile);
        EXPECT_TRUE(py_eq(key(profile, "duration"), key(a, "ticks")));
        const Value grounded = key(profile, "grounded");
        EXPECT_TRUE(py_eq(head(grounded, items(grounded).size() - 1), tail(key(b, "grounded"), 2)));
        EXPECT_TRUE(py_eq(key(profile, "jump"), tail(key(b, "jump"), 2)));
        Array shifted;
        for (const Value& u : items(key(a, "movementUnits"))) shifted.push_back(shifted_unit(u, 2));
        EXPECT_TRUE(py_eq(tail(key(b, "movementUnits"), 1), array(shifted)));
        Array moved;
        for (const Value& c : items(key(a, "sceneContacts")))
            moved.push_back(object(with(fields(c), "state", integer_value(as_int(key(c, "state")) + 2))));
        EXPECT_TRUE(py_eq(key(b, "sceneContacts"), array(moved)));
        const Value profiles = key(compiled, "profiles");
        EXPECT_TRUE(py_truthy(key(validate_vertical_schedule(route, profiles, b), "feasible")));
        const Value partial = schedule(route, {2}, "run");
        EXPECT_TRUE(py_eq(json("2"), key(partial, "ticks")));
        EXPECT_TRUE(py_truthy(key(validate_vertical_schedule(route, profiles, partial), "feasible")));
        Array typed;
        for (const Value& u : items(key(a, "movementUnits"))) {
            const std::string type = as_text(key(u, "type"));
            if (type == "stepping" || type == "ceiling") typed.push_back(key(u, "case"));
        }
        EXPECT_TRUE(py_eq(array({key(data, "case")}), array(typed)));
        const Value* rows = get(fields(profile), "positionConstraints");
        for (const Value& row : rows ? items(*rows) : Array{}) {
            const Value wanted = object(with(fields(row), "t1", integer_value(as_int(key(row, "t1")) + 2)));
            bool found = false;
            for (const Value& wall : items(key(b, "walls"))) found = found || py_equal(wanted, wall);
            EXPECT_TRUE(found) << canonical_json(wanted);
        }
        Object broken = fields(route);
        Array vertical_profiles = items(at(broken, "verticalProfiles"));
        Object first = fields(vertical_profiles.at(0));
        Array units = items(at(first, "generatedUnits"));
        units.at(0) = object(with(fields(units.at(0)), "jumpInputs", json("[199]")));
        put(first, "generatedUnits", array(units));
        vertical_profiles.at(0) = object(first);
        put(broken, "verticalProfiles", array(vertical_profiles));
        EXPECT_THROW(prepare_route(object(broken)), std::invalid_argument);
    }
}

TEST(SteppingCaseTests, ElevatedGroundHandsOffToJumpOrGroundThenAir) {
    for (const std::string name : {"blip_up", "blip_up-jump", "corner_blip", "corner_blip_up"}) {
        SCOPED_TRACE(name);
        const Program program = fixture_program(name);
        const Profile& p = program.profile;
        std::optional<std::int64_t> found;
        for (const CaseEvent& e : p.case_events)
            if (e.movement_case == "blip_up" || e.movement_case == "corner_blip" || e.movement_case == "corner_blip_up") {
                found = e.anchors.at("hit");
                break;
            }
        ASSERT_TRUE(found);
        const std::size_t hit = static_cast<std::size_t>(*found);
        const bool jumping = name.size() >= 4 && name.compare(name.size() - 4, 4, "jump") == 0;
        EXPECT_TRUE(py_eq(value(p.position.at(hit - 1)), value(p.position.at(hit))));
        EXPECT_TRUE(p.grounded.at(hit));
        EXPECT_TRUE(py_eq(real(kRestCarry), value(p.velocity.at(hit))));
        EXPECT_TRUE(jumping ? p.jump.at(hit) : !p.jump.at(hit));
        EXPECT_FALSE(p.grounded.at(hit + 1));
        EXPECT_TRUE(almost_equal(p.position.at(hit + 1).value - p.position.at(hit).value, jumping ? f32(.42) : kRestCarry));
        ASSERT_FALSE(program.movement_units.empty());
        EXPECT_EQ("normal", program.movement_units.back().type);
    }
}

TEST(SteppingCaseTests, GrindAndCornerCancelShareYWithoutClaimingAWallHit) {
    const std::vector<Program> programs{fixture_program("grind"), fixture_program("corner_jump_cancel")};
    auto positions = [](const Program& p) { return key(to_value(p.profile), "position"); };
    EXPECT_TRUE(py_eq(positions(programs[1]), positions(programs[0])));
    for (const Program& p : programs) {
        const Value profile = to_value(p.profile);
        EXPECT_TRUE(py_eq(json("[1, 1, 1]"), key(profile, "position")));
        EXPECT_TRUE(py_eq(json("[true, false, true]"), key(profile, "grounded")));
        bool horizontal = false;
        for (const ContactEvent& e : p.profile.contact_events) horizontal = horizontal || e.axis != "Y";
        EXPECT_FALSE(horizontal);
    }
    EXPECT_EQ("ceiling", programs[0].movement_units.at(0).type);
    EXPECT_EQ("stepping", programs[1].movement_units.at(0).type);
}

TEST(SteppingCaseTests, LadderOwnershipSurvivesTypedAirOverlay) {
    const Array units = items(json(R"([
        {"type": "normal", "start": 0, "end": 2, "jumpInputs": [0], "groundedInputs": [0], "sneakInputs": []},
        {"type": "ladder_climb", "start": 2, "end": 5, "occupiedStates": [3, 5], "hitInputs": [2, 3]},
        {"type": "normal", "start": 5, "end": 8, "jumpInputs": [], "groundedInputs": [], "sneakInputs": []}])"));
    const Array templates = items(json(R"([{"type": "ceiling", "start": 1, "end": 2, "case": "ceiling_hit"},
                                          {"type": "ceiling", "start": 3, "end": 4, "case": "ceiling_hit"},
                                          {"type": "ceiling", "start": 6, "end": 7, "case": "ceiling_hit"}])"));
    const Array overlaid = overlay_program(units, templates);
    Array types;
    for (const Value& u : overlaid) types.push_back(key(u, "type"));
    EXPECT_TRUE(py_eq(json(R"(["normal", "ceiling", "ladder_climb", "normal", "ceiling", "normal"])"), array(types)));
    EXPECT_EQ((std::vector<bool>{false, false, true, true, false, false, false, false}), compile_units(8, overlaid).hit);
    EXPECT_TRUE(py_eq(json("[0]"), key(overlaid.at(0), "jumpInputs")));
    Array doubled = templates;
    doubled.push_back(templates[0]);
    EXPECT_THROW(overlay_program(units, doubled), std::invalid_argument);
}

TEST(SteppingCaseTests, CornerConstraintsHaveXApproachAndConsecutiveZEscape) {
    const Array box = items(json("[0.85, 1, 0, 1.15, 1.5, 0.55]"));
    for (std::int64_t direction : {-1, 1})
        for (std::int64_t escape : {-1, 1}) {
            const Array rows = corner_rows(box, 4, 5, direction, escape, {});
            ASSERT_GE(rows.size(), 2u);
            EXPECT_EQ("X", as_text(key(rows[0], "mode")));
            EXPECT_TRUE(py_eq(json("4"), key(rows[0], "t1")));
            EXPECT_EQ("Z", as_text(key(rows[1], "mode")));
            EXPECT_TRUE(py_eq(json("5"), key(rows[1], "t1")));
            EXPECT_EQ(direction > 0 ? "LE" : "GE", as_text(key(rows[0], "cmp")));
            EXPECT_EQ(escape > 0 ? "GE" : "LE", as_text(key(rows[1], "cmp")));
        }
}

using test::worker;
using test::coefficient_request;
using test::python_compiler;

// The module's solve(scene, program, compiler, seconds): compile_program, then solve_contact_branches with the scene's
// floor checks.
Value solve(const Value& scene, const Program& program, const SolveHooks& compiler, double seconds = 10) {
    const Value compiled = compile_program(scene, program, true);
    const Value profiles = key(compiled, "profiles");
    RepairOptions options;
    options.seconds = seconds;
    options.candidate_seconds = 1;
    options.retries = 0;
    options.geometry = key(scene, "collisionScene");
    const Array checks = floor_checks(scene, {as_text(key(scene, "startBlock")), as_text(key(scene, "goalBlock"))},
                                      items(profiles), nullptr);
    return solve_contact_branches(key(compiled, "route"), profiles, array(checks), compiler, options, nullptr);
}

// {'vertical': best['vertical'], 'y', 'vy', 'onGround' of best['candidate']}.
Object vertical_of(const Value& best) {
    const Value candidate = key(best, "candidate");
    return Object{{"vertical", key(best, "vertical")},
                  {"y", key(candidate, "y")},
                  {"vy", key(candidate, "vy")},
                  {"onGround", key(candidate, "onGround")}};
}

Value swap_box(const Value& box) {  // [box[2], box[1], box[0], box[5], box[4], box[3]]
    const Array& b = items(box);
    return array({b.at(2), b.at(1), b.at(0), b.at(5), b.at(4), b.at(3)});
}

Value reversed_rows(const Value& rows) {  // [row[::-1] for row in rows]
    Array out;
    for (const Value& row : items(rows)) {
        const Array& r = items(row);
        out.push_back(array(Array(r.rbegin(), r.rend())));
    }
    return array(out);
}

TEST(SteppingNumericalTests, FreshOriginalStateSolvesForEveryCase) {
    REQUIRE_WORKER();
    const SolveHooks compiler = python_compiler();
    for (const std::string& name : fixture_names()) {
        SCOPED_TRACE(name);
        const Value data = fixture(name);
        const Value scene = prepare_scene(key(data, "request"));
        const Program program = fixture_program(name);
        const Value result = solve(scene, program, compiler);
        if (!py_equal(text("feasible"), key(result, "status"))) {  // assertEqual ends the subTest
            ADD_FAILURE() << canonical_json(result);
            continue;
        }
        const Value best = key(result, "best");
        const Value candidate = key(best, "candidate");
        EXPECT_TRUE(py_truthy(key(key(best, "geometryCheck"), "feasible")));
        EXPECT_EQ(program.profile.duration, as_int(key(key(best, "plan"), "ticks")));
        const Object vertical = vertical_of(best);
        Object missing = fields(key(best, "plan"));
        Array kept;
        for (const Value& c : items(at(missing, "sceneContacts")))
            if (!py_truthy(get_or_null(fields(c), "movementCase"))) kept.push_back(c);
        put(missing, "sceneContacts", array(kept));
        EXPECT_FALSE(py_truthy(
            key(check_geometry(key(scene, "collisionScene"), missing, fields(candidate), vertical, compiler, 3), "feasible")));
        const std::string kind = as_text(key(data, "case"));
        if (kind == "grind" || kind == "corner_jump_cancel") {
            bool collided = false;
            for (const Value& c : items(key(key(candidate, "movement"), "horizontalCollision"))) collided = collided || py_truthy(c);
            EXPECT_FALSE(collided);
        }
        if (kind == "blip_up" || kind == "corner_blip" || kind == "corner_blip_up") {
            const std::size_t hit = static_cast<std::size_t>(hit_of(program, kind));
            const Array& y = items(key(candidate, "y"));
            EXPECT_TRUE(py_eq(y.at(hit - 1), y.at(hit)));
            EXPECT_TRUE(py_truthy(items(key(candidate, "onGround")).at(hit)));
        }
    }
}

TEST(SteppingNumericalTests, ZFacingCornerControlsDoNotInheritXFacingVerticalCancellation) {
    REQUIRE_WORKER();
    const SolveHooks compiler = python_compiler();
    for (const std::string name : {"corner_jump_cancel", "corner_blip", "corner_blip_up"}) {
        SCOPED_TRACE(name);
        const Value scene = prepare_scene(key(fixture(name), "request"));
        const Value result = solve(scene, fixture_program(name), compiler, 8);
        ASSERT_TRUE(py_eq(json(R"("feasible")"), key(result, "status"))) << canonical_json(result);
        const Value best = key(result, "best");
        Object candidate = fields(key(best, "candidate"));
        for (const char* name_ : {"positions", "velocity", "rawMovement"}) put(candidate, name_, reversed_rows(at(candidate, name_)));
        Object plan = fields(key(best, "plan"));
        Array contacts;
        for (const Value& c : items(at(plan, "sceneContacts"))) {
            Object contact = fields(c);
            Array boxes;
            for (const Value& box : items(at(contact, "boxes"))) boxes.push_back(swap_box(box));
            put(contact, "boxes", array(boxes));
            const std::int64_t axis = as_int(at(contact, "axis"));
            if (axis == 0 || axis == 2) put(contact, "axis", integer_value(2 - axis));
            contacts.push_back(object(contact));
        }
        put(plan, "sceneContacts", array(contacts));
        Object geometry = fields(key(scene, "collisionScene"));
        Array solids;
        for (const Value& box : items(at(geometry, "solids"))) solids.push_back(swap_box(box));
        put(geometry, "solids", array(solids));
        put(geometry, "bounds", swap_box(at(geometry, "bounds")));
        EXPECT_FALSE(py_truthy(key(check_geometry(object(geometry), plan, candidate, vertical_of(best), compiler, 3), "feasible")));
    }
}

TEST(SteppingNumericalTests, NormalStepSupportsBothHorizontalAxes) {
    REQUIRE_WORKER();
    const Value data = fixture("normal_step");
    Object request = fields(key(data, "request"));
    Object initial = fields(at(request, "initial"));
    for (const char* name : {"position", "velocity"}) {
        const Array& v = items(at(initial, name));
        put(initial, name, array(Array(v.rbegin(), v.rend())));
    }
    put(request, "initial", object(initial));
    Array blocks;
    for (const Value& b : items(at(request, "blocks"))) {
        Array boxes;
        for (const Value& box : items(key(b, "boxes"))) boxes.push_back(swap_box(box));
        blocks.push_back(object(with(fields(b), "boxes", array(boxes))));
    }
    put(request, "blocks", array(blocks));
    const Value scene = prepare_scene(object(request));
    const auto found = case_programs(scene, as_text(key(data, "case")));
    ASSERT_FALSE(found.empty());  // found[0]
    const Value result = solve(scene, found[0].second, python_compiler());
    ASSERT_TRUE(py_eq(json(R"("feasible")"), key(result, "status"))) << canonical_json(result);
    const Value best = key(result, "best");
    EXPECT_TRUE(py_eq(json("1"), key(key(best, "plan"), "ticks")));
    EXPECT_TRUE(py_truthy(key(key(best, "geometryCheck"), "feasible")));
}

TEST(SteppingNumericalTests, GrindContinuesThroughNormalAirToALowerFloor) {
    REQUIRE_WORKER();
    const Value data = fixture("grind");
    Object request = fields(key(data, "request"));
    Array blocks = items(at(request, "blocks"));
    const auto edit_box = [](const Value& block, std::size_t i, const Value& v) {  // block['boxes'][0][i] = v
        Array boxes = items(key(block, "boxes"));
        Array box = items(boxes.at(0));
        box.at(i) = v;
        boxes.at(0) = array(box);
        return object(with(fields(block), "boxes", array(boxes)));
    };
    ASSERT_FALSE(blocks.empty());
    blocks.front() = edit_box(blocks.front(), 3, real(.55));
    blocks.back() = edit_box(blocks.back(), 4, real(.5));
    put(request, "blocks", array(blocks));
    const Value scene = prepare_scene(object(request));
    const auto found = case_programs(scene, as_text(key(data, "case")));
    ASSERT_FALSE(found.empty());  // found[0]
    const Value result = solve(scene, found[0].second, python_compiler(), 8);
    ASSERT_TRUE(py_eq(json(R"("feasible")"), key(result, "status"))) << canonical_json(result);
    const Value best = key(result, "best");
    EXPECT_TRUE(py_truthy(key(key(best, "geometryCheck"), "feasible")));
    const Value y = key(key(best, "candidate"), "y");
    EXPECT_TRUE(py_eq(json("[1, 1]"), head(y, 2)));
    ASSERT_FALSE(items(y).empty());
    EXPECT_TRUE(py_eq(json("0.5"), items(y).back()));
    EXPECT_GT(as_int(key(key(best, "plan"), "ticks")), 2);
}

TEST(SteppingNumericalTests, OpenGenerationCoversTheCatalogueAndAllowsCompositeHeightGain) {
    for (const std::string name : {"blip", "blip_up", "corner_blip", "corner_blip_up", "corner_jump_cancel", "grind"}) {
        const Value data = fixture(name);
        EXPECT_FALSE(case_programs(prepare_scene(key(data, "request")), as_text(key(data, "case"))).empty()) << name;
    }
    const Value data = fixture("blip_up");
    const Value request = object(with(fields(key(data, "request")), "blocks", json(R"([
        {"id": "start", "boxes": [[-2, 1, -1, 1, 2, 1]]}, {"id": "lower", "boxes": [[2, 2, -1, 3, 2.5, 1]]},
        {"id": "higher", "boxes": [[3, 2.5, -1, 3.125, 2.625, 1]]}, {"id": "goal", "boxes": [[5, 2, -1, 6, 3.5, 1]]}])")));
    const Value scene = prepare_scene(request);
    const Program root = empty_program(key(scene, "initial"));
    std::set<std::string> cases;
    for (const MovementChoice& c : generate_choices("stepping", ungated_context(root, scene)))
        for (const CaseEvent& e : c.profile.case_events) cases.insert(e.movement_case);
    EXPECT_TRUE(cases.count("blip_up"));
}

TEST(SteppingNumericalTests, OpenGenerationOffersStepsAndJumpsOntoAStepUp) {
    REQUIRE_WORKER();
    const Value scene = prepare_scene(key(fixture("normal_step"), "request"));
    const Program root = empty_program(key(scene, "initial"));
    const GenerationContext context = ungated_context(root, scene);
    std::set<std::string> cases;
    for (const MovementChoice& c : generate_choices("stepping", context))
        for (const CaseEvent& e : c.profile.case_events) cases.insert(e.movement_case);
    EXPECT_TRUE(cases.count("normal_step") && cases.count("slab_boost"));
    bool jump_to_goal = false;
    for (const MovementChoice& c : generate_choices("normal", context))
        jump_to_goal = jump_to_goal || (c.terminal_support.value == std::optional<std::string>("goal") && c.profile.jump.at(0));
    EXPECT_TRUE(jump_to_goal);
    const Value result = solve(scene, fixture_program("normal_step"), python_compiler());
    ASSERT_TRUE(py_eq(json(R"("feasible")"), key(result, "status"))) << canonical_json(result);
    EXPECT_TRUE(py_eq(json("1"), key(key(key(result, "best"), "plan"), "ticks")));
}

// clears(solids, case): each stepping choice's ceiling_clear rows (interactionGate=None).
std::vector<Side> clears(const Value& solids, const std::string& kind) {
    Array blocks;
    for (std::size_t i = 0; i < items(solids).size(); ++i)
        blocks.push_back(object({{"id", text("b" + std::to_string(i))}, {"sourceBlock", text("b" + std::to_string(i))},
                                 {"solidIndex", integer_value(static_cast<std::int64_t>(i))},
                                 {"top", items(items(solids)[i]).at(4)}}));
    const Value scene = object({{"collisionScene", object({{"solids", solids}})}, {"blocks", array(blocks)}});
    GenerationContext c;
    c.program = std::make_shared<const Program>(scalar_program(rest_state()));
    c.state = ScalarState{true, Num{1., false}, false, Num{kRestCarry, false}};
    c.max_inputs = 10;
    c.threshold = Num{0., false};
    c.cases = std::set<std::string>{kind};
    c.scene = std::make_shared<const GenerationScene>(scene);
    std::vector<Side> found;
    for (const MovementChoice& choice : generate_choices("stepping", c)) {
        const Value profile = to_value(choice.profile);
        Side rows;
        for (const Value& r : items(key(profile, "positionConstraints")))
            if (as_text(key(r, "name")).rfind("ceiling_clear:", 0) == 0)
                rows.emplace_back(as_text(key(r, "mode")), as_text(key(r, "cmp")), round6(num(key(r, "rhs")).value));
        std::sort(rows.begin(), rows.end());
        found.push_back(rows);
    }
    return found;
}

TEST(ExposureTests, AStepOrSlabBoostTakesOffFromOutsideALowCeiling) {
    const Value start = json("[-2, 0, -2, 2, 1, 4]"), target = json("[2, 0, 0, 3, 1.5, 2]");
    // The ceiling's underside at 3 leaves feet 1.2 of room, below the 1.5 top.
    const Value low = json("[1, 3, 0, 2, 4, 1]");
    const std::vector<Side> sides = {{Row{"X", "GE", 2.3001}}, {Row{"X", "LE", .6999}}, {Row{"Z", "GE", 1.3001}},
                                     {Row{"Z", "LE", -.3001}}};
    for (const std::string kind : {"normal_step", "slab_boost", "corner_jump_cancel"}) {
        SCOPED_TRACE(kind);
        const std::vector<Side> found = clears(array({start, target, low}), kind);
        EXPECT_FALSE(found.empty());
        // Every choice keeps to one side of the ceiling; the sides beside the target's approach are offered.
        bool all = true;
        for (const Side& rows : found) all = all && std::find(sides.begin(), sides.end(), rows) != sides.end();
        EXPECT_TRUE(all);
        const std::set<Side> offered(found.begin(), found.end());
        EXPECT_TRUE(offered.count(sides[1]) && offered.count(sides[2]));
        // An underside at 3.3 leaves room for the 1.5 top: no clearance.
        const std::vector<Side> clear = clears(array({start, target, json("[1, 3.3, 0, 2, 4, 1]")}), kind);
        EXPECT_EQ((std::set<Side>{Side{}}), (std::set<Side>(clear.begin(), clear.end())));
    }
    // Minecraft's step rises from the take-off box: under the ceiling a slab boost stops short of the top and a corner
    // jump cancel stays blocked at the X face; beside the ceiling both work.
    const Value under = json(R"({"version": 1, "profile": "minecraft-1.8.9", "bounds": [-5, -1, -5, 6, 6, 6],
                                 "solids": [[-2, 0, -2, 2, 1, 4], [2, 0, 0, 3, 1.5, 2], [1, 3, 0, 2, 4, 1]]})");
    const StaticScene scene(&under);
    for (const auto& [z, top] : {std::pair{.5, false}, std::pair{1.5, true}}) {
        const Motion move = scene.move(scene.start_box({1.6, 1., z}), {.3, .42, 0.}, true, false);
        EXPECT_EQ(top, move.position[1] == 1.5) << z;
    }
    const Value corner_spec = json(R"({"version": 1, "profile": "minecraft-1.8.9", "bounds": [-5, -1, -5, 6, 6, 6],
                                       "solids": [[-2, 0, -2, 2, 1, 4], [2, 0, 0, 3, 1.5, 1], [1, 3, 0, 2, 4, 2]]})");
    const Value cleared_spec = json(R"({"version": 1, "profile": "minecraft-1.8.9", "bounds": [-5, -1, -5, 6, 6, 6],
                                        "solids": [[-2, 0, -2, 2, 1, 4], [2, 0, 0, 3, 1.5, 1], [1, 3.3, 0, 2, 4, 2]]})");
    const StaticScene corner_scene(&corner_spec), cleared(&cleared_spec);
    for (const auto& [s, cancelled] : {std::pair{&corner_scene, false}, std::pair{&cleared, true}}) {
        const Motion move = s->move(s->start_box({1.6, 1., 1.1}), {.3, .42, .25}, true, false);
        EXPECT_EQ((std::pair{cancelled, cancelled}), (std::pair{move.stepped, move.position[1] == 1.}));
    }
}

TEST(ExposureTests, ASideFlushAgainstANeighbourOffersNoStep) {
    // wall is flush with target's Z+ side at its height: one merged face, whose seam is no side.
    const Value start = json("[-2, 0, -2, 2, 1, 4]"), target = json("[2, 0, 0, 3, 1.5, 2]"), wall = json("[2, 0, 2, 3, 1.5, 3]");
    const std::vector<Side> open_sides = sides(array({start, target}), "normal_step");
    const std::vector<Side> flush = sides(array({start, target, wall}), "normal_step");
    const Side z_plus{{"Z", "GE", 2.3001}};
    EXPECT_NE(open_sides.end(), std::find(open_sides.begin(), open_sides.end(), z_plus));
    // The merged face's sides once each: target's X sides stand for wall's too, and its Z+ side is wall's far one.
    std::vector<Side> expected;
    for (const Side& side : open_sides)
        if (side != z_plus) expected.push_back(side);
    expected.push_back(Side{{"Z", "GE", 3.3001}});
    EXPECT_EQ(sorted(expected), sorted(flush));
}

TEST(ExposureTests, AnOrdinaryDecisionStepsAndCornersInOnlyByAllowedMoves) {
    const Value start = json("[-2, 0, -2, 2, 1, 4]"), target = json("[2, 0, 0, 3, 1.5, 2]");
    const Value solids = array({start, target});
    const Forward plus_x = forward_of(0., 1., 1., 0.);
    const Forward diagonal{plus_x.point, leg_class(.6, .8).allowed, plus_x.margin};
    const Side x_plus{{"X", "GE", 3.3001}}, z_plus{{"Z", "GE", 2.3001}};
    for (const std::string kind : {"normal_step", "slab_boost"}) {
        const std::vector<Side> steps = sides(solids, kind);
        EXPECT_EQ(4u, steps.size()) << kind;
        // +X: entering across the X+ side moves -X; the Z sides are sideways. +X+Z also drops the Z+ side.
        std::vector<Side> no_x, no_xz;
        for (const Side& s : steps) {
            if (s != x_plus) no_x.push_back(s);
            if (s != x_plus && s != z_plus) no_xz.push_back(s);
        }
        EXPECT_EQ(sorted(no_x), sorted(sides(solids, kind, plus_x))) << kind;
        EXPECT_EQ(sorted(no_xz), sorted(sides(solids, kind, diagonal))) << kind;
        // The target's top ends at x 3.3, 1.7 behind a decision point at x 5.
        EXPECT_TRUE(sides(solids, kind, Forward{{5., 1.}, plus_x.allowed, plus_x.margin}).empty()) << kind;
    }
    const std::vector<Side> corners = sides(solids, "corner_jump_cancel", plus_x);
    EXPECT_EQ(2u, corners.size());
    bool all = true;
    for (const Side& corner : corners)
        all = all && std::find(corner.begin(), corner.end(), Row{"X", "LE", 1.6999}) != corner.end();
    EXPECT_TRUE(all);
}

TEST(ExposureTests, ADepartedBlockGetsNoFeetCaseAndNoReachabilityQuery) {
    // The Python duck-typed Gate is a real gate whose query hook answers every query allowed and records its owner.
    auto run = [](const std::string& name, const std::string& block, bool reject) {
        const Value scene = prepare_scene(key(fixture(name), "request"));
        const Program program = empty_program(key(scene, "initial"));
        InteractionGate gate(scene);
        std::vector<std::string> owners;
        gate.answer_query = [&owners](const Object& label, bool) -> std::optional<Value> {
            owners.push_back(as_text(at(label, "owner")));
            return object({{"ruledOut", boolean(false)}});
        };
        GenerationContext c = context(program, gate);
        c.max_inputs = 20;
        if (reject) c.feet_allowed_fn = [block](const std::string& n) { return n != block; };
        std::optional<Box> solid;
        for (const Value& b : items(key(scene, "blocks")))
            if (as_text(key(b, "id")) == block) {
                const Value solids = key(key(scene, "collisionScene"), "solids");
                const Array& s = items(items(solids).at(static_cast<std::size_t>(as_int(key(b, "solidIndex")))));
                solid.emplace();
                for (std::size_t i = 0; i < 6; ++i) (*solid)[i] = num(s.at(i));
                break;
            }
        if (!solid) throw std::runtime_error("StopIteration: no block " + block);
        auto same = [&](const Box& box) {
            for (std::size_t i = 0; i < 6; ++i)
                if (box[i].value != (*solid)[i].value) return false;
            return true;
        };
        std::set<std::string> touched;
        for (const MovementChoice& choice : generate_choices("stepping", c))
            for (const CaseEvent& event : choice.profile.case_events) {
                std::vector<Box> boxes = event.boxes;
                if (event.lower_boxes) boxes.insert(boxes.end(), event.lower_boxes->begin(), event.lower_boxes->end());
                if (std::any_of(boxes.begin(), boxes.end(), same)) touched.insert(event.movement_case);
            }
        return std::make_pair(touched, owners);
    };
    const std::vector<std::tuple<std::string, std::string, std::set<std::string>>> rows{
        {"blip", "goal", {"normal_step", "slab_boost", "corner_jump_cancel", "blip", "corner_blip"}},
        // The blip-up's higher block lands 0.1 above its top, so its exposed corners give corner blip-ups too.
        {"blip_up", "higher", {"blip_up", "corner_blip_up"}},
        {"blip_up", "goal", {"blip_up", "corner_blip_up"}},
        {"corner_blip", "higher", {"blip", "corner_blip"}},
        {"corner_blip_up", "higher", {"blip_up", "corner_blip_up"}}};
    for (const auto& [name, block, cases] : rows) {
        EXPECT_EQ(cases, run(name, block, false).first) << name << " " << block;
        const auto [touched, owners] = run(name, block, true);
        EXPECT_EQ(std::set<std::string>{}, touched) << name << " " << block;
        EXPECT_EQ(owners.end(), std::find(owners.begin(), owners.end(), block)) << name << " " << block;
    }
    const Value scene = prepare_scene(key(fixture("grind"), "request"));
    GenerationContext grind = ungated_context(empty_program(key(scene, "initial")), scene);
    grind.max_inputs = 20;
    grind.feet_allowed_fn = [](const std::string&) { return false; };
    std::set<std::string> grinds;
    for (const MovementChoice& c : generate_choices("ceiling", grind))
        for (const CaseEvent& e : c.profile.case_events) grinds.insert(e.movement_case);
    EXPECT_EQ(std::set<std::string>{"grind"}, grinds);
}

TEST(ExposureTests, AFlushSeamIsNotACorner) {
    // wall is flush with target's Z+ side: the merged face's corners are its outline's, none at the seam.
    const Value start = json("[-2, 0, -2, 2, 1, 4]"), target = json("[2, 0, 0, 3, 1.5, 2]"), wall = json("[2, 0, 2, 3, 1.5, 3]");
    const std::vector<Side> open_corners = sides(array({start, target}), "corner_jump_cancel");
    const std::vector<Side> seam = sides(array({start, target, wall}), "corner_jump_cancel");
    auto rows = [](const std::vector<Side>& found) {
        std::set<Row> out;
        for (const Side& corner : found) out.insert(corner.begin(), corner.end());
        return out;
    };
    EXPECT_EQ((std::pair<std::size_t, std::size_t>{4, 4}), (std::pair<std::size_t, std::size_t>{open_corners.size(), seam.size()}));
    EXPECT_TRUE(rows(open_corners).count(Row{"Z", "GE", 2.3001}));
    EXPECT_FALSE(rows(seam).count(Row{"Z", "GE", 2.3001}));
    EXPECT_TRUE(rows(seam).count(Row{"Z", "GE", 3.3001}));
}

TEST(ExposureTests, CornerRowsSpanTheMergedSide) {
    const Value target = json("[2, 0, 0, 3, 1.5, 2]"), wall = json("[2, 0, 2, 3, 1.5, 3]");
    auto tangent = [](const Array& rows) {
        std::vector<std::pair<std::string, double>> found;
        for (const Value& r : rows) {
            if (as_text(key(r, "name")) == "case:finite" && as_text(key(r, "mode")) == "Z")
                found.emplace_back(as_text(key(r, "cmp")), round6(num(key(r, "rhs")).value));
        }
        std::sort(found.begin(), found.end());
        Array out;
        for (const auto& [cmp, rhs] : found) out.push_back(array({text(cmp), real(rhs)}));
        return array(out);
    };
    EXPECT_TRUE(py_eq(json(R"([["GE", -0.2999], ["LE", 2.2999]])"), tangent(corner_rows(items(target), 0, 1, 1, -1, {}))));
    EXPECT_TRUE(py_eq(json(R"([["GE", -0.2999], ["LE", 3.2999]])"),
                      tangent(corner_rows(items(target), 0, 1, 1, -1, {target, wall}))));
    EXPECT_TRUE(py_eq(array(corner_rows(items(target), 0, 1, 1, -1, {})),
                      array(corner_rows(items(target), 0, 1, 1, -1, {target}))));
}


// grind_options is inlined in the native ceiling generator, so the grind rows are read from its choices on the ground
// at feet 1. (interactionGate=None).
TEST(ExposureTests, AGrindUnderAMergedUndersideEntersEachSideOnce) {
    // Two ceiling boxes make one underside; their Z sides share planes, so each is one entry, not one per box.
    const Value solids = json("[[-3, 0, -3, 6, 1, 3], [0, 2.9, -2, 2, 4, 2], [2, 2.9, -2, 4, 4, 2]]");
    const std::vector<std::string> names{"floor", "c1", "c2"};
    Array blocks;
    for (std::size_t i = 0; i < names.size(); ++i)
        blocks.push_back(object({{"id", text(names[i])}, {"sourceBlock", text(names[i])},
                                 {"solidIndex", integer_value(static_cast<std::int64_t>(i))},
                                 {"top", items(items(solids)[i]).at(4)}}));
    const Value scene = object({{"collisionScene", object({{"solids", solids}})}, {"blocks", array(blocks)}});
    GenerationContext c;
    c.program = std::make_shared<const Program>(scalar_program(rest_state()));
    c.state = ScalarState{true, Num{1., false}, false, Num{kRestCarry, false}};
    c.scene = std::make_shared<const GenerationScene>(scene);
    std::vector<Row> rows;
    for (const MovementChoice& choice : generate_choices("ceiling", c)) {
        const Value profile = to_value(choice.profile);
        for (const Value& r : items(key(profile, "positionConstraints")))
            if (as_text(key(r, "name")) == "grind:outside")
                rows.emplace_back(as_text(key(r, "mode")), as_text(key(r, "cmp")), round6(num(key(r, "rhs")).value));
    }
    std::sort(rows.begin(), rows.end());
    EXPECT_EQ((std::vector<Row>{{"X", "GE", 4.3001}, {"X", "LE", -0.3001}, {"Z", "GE", 2.3001}, {"Z", "LE", -2.3001}}), rows);
}

// SideVariantTests.choices: the stepping choices of a side-variants fixture (interactionGate=None).
std::pair<Value, std::vector<MovementChoice>> side_choices(const std::string& name) {
    const Value raw = test::fixture("movement/side-variants/" + name + ".json");
    const Value meta = key(raw, "sideVariant");
    const Value scene = prepare_scene(key(raw, "request"));
    const Program program = empty_program(key(scene, "initial"));
    const Value* given = get(fields(meta), "decisionPoint");
    const Array& position = items(key(key(scene, "initial"), "position"));
    const Value point = given ? *given : array({position.at(0), position.at(2)});
    GenerationContext c = ungated_context(program, scene);
    c.decision_point = point;
    const Array& leg = items(key(meta, "leg"));
    c.forward = Forward{{num(items(point).at(0)).value, num(items(point).at(1)).value},
                        leg_class(num(leg.at(0)).value, num(leg.at(1)).value).allowed, Num{.3, false}};
    return {meta, generate_choices("stepping", c)};
}

std::string side_of(const MovementChoice& choice) {
    std::vector<const PositionConstraint*> rows;
    for (const PositionConstraint& r : choice.profile.position_constraints)
        if (r.name == std::string("case:outside")) rows.push_back(&r);
    if (rows.size() != 1) throw std::invalid_argument("ValueError: expected one case:outside row");
    return rows[0]->mode + (rows[0]->cmp == "LE" ? "-" : "+");
}

const std::string& last_case(const MovementChoice& choice) {
    if (choice.profile.case_events.empty()) throw std::out_of_range("IndexError: list index out of range");
    return choice.profile.case_events.back().movement_case;
}

std::set<std::string> strings(const Value* list) {
    std::set<std::string> out;
    if (list)
        for (const Value& v : items(*list)) out.insert(as_text(v));
    return out;
}

TEST(SideVariantTests, EveryFixtureTagsItsForwardAndHeldSides) {
    std::vector<std::string> names;
    for (const auto& entry : std::filesystem::directory_iterator(std::string(PKC_TEST_FIXTURES) + "/movement/side-variants"))
        if (entry.path().extension() == ".json") names.push_back(entry.path().stem().string());
    std::sort(names.begin(), names.end());
    EXPECT_EQ(18u, names.size());
    for (const std::string& name : names) {
        const auto [meta, choices] = side_choices(name);
        for (const std::string kind : {"normal_step", "slab_boost"}) {
            Object expected = fields(meta);
            if (const Value* by_case = get(fields(meta), "byCase"))
                if (const Value* override_ = get(fields(*by_case), kind))
                    for (const auto& [k, v] : fields(*override_)) put(expected, k, v);
            std::map<std::string, std::set<std::optional<bool>>> found;
            for (const MovementChoice& choice : choices) {
                if (last_case(choice) != kind) continue;
                std::optional<bool> tag;
                if (choice.side_variant && !is_null(*choice.side_variant))
                    tag = std::get<bool>(key(*choice.side_variant, "forward").data);
                found[side_of(choice)].insert(tag);
            }
            // forward-behind's forward side is dropped by O10, so it has no forward choice.
            std::set<std::string> forward;
            for (const std::string& s : strings(&at(expected, "forward")))
                if (found.count(s)) forward.insert(s);
            std::set<std::string> held = strings(&at(expected, "reserved"));
            const std::set<std::string> normal = strings(get(expected, "normal"));
            if (!forward.empty()) held.insert(normal.begin(), normal.end());
            std::set<std::string> untagged = forward.empty() ? normal : std::set<std::string>{};
            std::set<std::string> both = forward;
            both.insert(held.begin(), held.end());
            if (both.size() == 1) {
                // single-side: a move entered from one side only is not tagged.
                forward.clear();
                held.clear();
                untagged = both;
            }
            std::map<std::string, std::set<std::optional<bool>>> wanted;
            for (const std::string& s : forward) wanted[s] = {true};
            for (const std::string& s : held) wanted[s] = {false};
            for (const std::string& s : untagged) wanted[s] = {std::nullopt};
            EXPECT_EQ(wanted, found) << name << " " << kind;
        }
        for (const MovementChoice& choice : choices) {
            const std::string& kind = last_case(choice);
            if (kind != "normal_step" && kind != "slab_boost") EXPECT_FALSE(choice.side_variant.has_value()) << name;
        }
    }
}

TEST(SideVariantTests, MovesKeyOnTheRowsBesidesTheSide) {
    // forward-ceiling: each of the three ceiling-clearance sets is its own move with a Z- forward.
    std::vector<std::pair<Value, std::map<std::string, bool>>> moves;
    for (const MovementChoice& choice : side_choices("forward-ceiling").second) {
        if (last_case(choice) != "slab_boost") continue;
        const Value tag = choice.side_variant.value();
        auto found = std::find_if(moves.begin(), moves.end(), [&](const auto& m) { return py_equal(m.first, key(tag, "key")); });
        if (found == moves.end()) found = moves.insert(moves.end(), {key(tag, "key"), {}});
        found->second[side_of(choice)] = std::get<bool>(key(tag, "forward").data);
    }
    std::vector<std::map<std::string, bool>> values;
    for (const auto& m : moves) values.push_back(m.second);
    EXPECT_EQ((std::vector<std::map<std::string, bool>>(3, {{"X-", false}, {"X+", false}, {"Z-", true}})), values);
    // offset-members (targetA x 0..0.5 z 4..6, targetB x 0.5..1 z 5..7, decision point (0.5, 3)): one merged face,
    // each member's exposed sides in one move, both Z- sides forward.
    using Tagged = std::tuple<std::string, double, bool>;
    std::vector<std::pair<Value, std::set<Tagged>>> rows;
    for (const MovementChoice& choice : side_choices("offset-members").second) {
        if (last_case(choice) != "normal_step") continue;
        const Value tag = choice.side_variant.value();
        auto found = std::find_if(rows.begin(), rows.end(), [&](const auto& m) { return py_equal(m.first, key(tag, "key")); });
        if (found == rows.end()) found = rows.insert(rows.end(), {key(tag, "key"), {}});
        found->second.insert({side_of(choice), round6(num(key(key(tag, "row"), "rhs")).value),
                              std::get<bool>(key(tag, "forward").data)});
    }
    std::vector<std::set<Tagged>> row_values;
    for (const auto& r : rows) row_values.push_back(r.second);
    EXPECT_EQ((std::vector<std::set<Tagged>>{{{"X-", -0.3001, false}, {"X-", 0.1999, false}, {"X+", 0.8001, false},
                                             {"X+", 1.3001, false}, {"Z-", 3.6999, true}, {"Z-", 4.6999, true}}}),
              row_values);
}

}  // namespace
}  // namespace pkc
