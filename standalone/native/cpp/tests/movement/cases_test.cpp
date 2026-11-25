#include "pkc/movement/cases.hpp"

#include <algorithm>
#include <cmath>
#include <map>
#include <memory>
#include <set>
#include <stdexcept>
#include <string>
#include <tuple>
#include <utility>
#include <vector>

#include <gtest/gtest.h>

#include "pkc/movement/generation.hpp"
#include "pkc/movement/units.hpp"
#include "pkc/program.hpp"
#include "pkc/reachability/service.hpp"
#include "pkc/scene/normalize.hpp"
#include "pkc/vertical.hpp"
#include "schema.hpp"
#include "support/values.hpp"

namespace pkc {
namespace {

using test::json;
using test::key;
using test::py_eq;

const double kRestCarry = -kGravity * kYDrag;  // physics/vertical.REST_CARRY

// unittest assertAlmostEqual: round(first - second, 7) == 0.
bool almost_equal(double first, double second) { return std::round((first - second) * 1e7) == 0.; }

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

// tests/support/stepping_cases._context.
GenerationContext context(const Program& program, InteractionGate& gate) {
    GenerationContext c;
    c.program = std::make_shared<const Program>(program);
    c.state = boundary_state(program);
    c.max_inputs = 40;
    c.threshold = Num{0., false};
    c.gate = &gate;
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

}  // namespace
}  // namespace pkc
