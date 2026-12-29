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
#include "program_records.hpp"
#include "pkc/canonical.hpp"
#include "pkc/coefficients.hpp"
#include "pkc/heuristics/sides.hpp"
#include "pkc/heuristics/stepping.hpp"
#include "pkc/movement/generation.hpp"
#include "pkc/movement/normal.hpp"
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
#include "pkc/search/node.hpp"
#include "pkc/validation/vertical.hpp"
#include "pkc/vertical.hpp"
#include "scene/static_collision_internal.hpp"
#include "schema.hpp"
#include "support/compiler.hpp"
#include "support/generation.hpp"
#include "support/movement.hpp"
#include "support/search.hpp"
#include "support/spatial.hpp"
#include "support/values.hpp"
#include "tools/executable.hpp"
#include "validation/candidate_records.hpp"

namespace pkc {
namespace {

using test::ChoiceParts;
using test::event_choice;
using test::json;
using test::key;
using test::json_eq;

const double kRestCarry = -kGravity * kYDrag;  // the vertical carry at rest

using test::almost_equal;

// The rhs rounded to 6 decimals, as these tests compare it.
double round6(double x) { return std::round(x * 1e6) / 1e6; }

Value fixture(const std::string& name) {
    static const std::map<std::string, std::string> files{{"corner_blip", "corner_blip_up"},
                                                          {"corner_blip_up", "corner_blip_up-low"}};
    const auto renamed = files.find(name);
    const Value data = test::fixture("movement/stepping/" + (renamed == files.end() ? name : renamed->second) + ".json");
    return name == "corner_blip" ? object(with(fields(data), "case", text("corner_blip"))) : data;
}

// The empty program at a scene's vector initial state (threshold 0); the solve entry's own is private to
// search/application.cpp.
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
        "landingPhase": "post"})"));
    put(profile, "position", array({at(s, "position")}));
    put(profile, "velocity", array({at(s, "velocity")}));
    put(profile, "grounded", array({at(s, "onGround")}));
    Object program = fields(json(R"({"ladderEvents": [],
        "terminalSupport": null, "lastTick": null})"));
    put(program, "initial", scalar);
    put(program, "profile", object(profile));
    return program_from_value(object(program));
}

using test::context;

// The same context with no gate: the context's own scene.
GenerationContext ungated_context(const Program& program, const Scene& scene) {
    GenerationContext c;
    c.program = std::make_shared<const Program>(program);
    c.state = boundary_state(program);
    c.scene = std::make_shared<const GenerationScene>(scene);
    c.any_start = true;
    c.launch = AnchorScene(scene).launch_of(program);
    return c;
}

bool has_case(const Profile& profile, MovementCase kind) {
    for (const CaseEvent& e : profile.case_events)
        if (e.movement_case == kind) return true;
    return false;
}

// The case programs.
std::vector<std::pair<Program, Program>> case_programs(const Scene& scene, MovementCase kind) {
    InteractionGate gate(scene);
    const std::string& goal = scene.goal_block;
    Program root = empty_program(to_value(scene.initial));
    root.terminal_support = scene.start_block;
    auto landed = [&](const Program& p) {
        if (!p.profile.grounded.back() || p.terminal_support != goal) return false;
        return !gate.check_program(std::make_shared<const Program>(p));
    };
    std::vector<std::pair<Program, Program>> result;
    GenerationContext first = context(root, gate);
    first.cases = std::set<MovementCase>{kind};
    for (const MovementChoice& choice :
         generate_choices(kind == MovementCase::grind ? MovementType::ceiling : MovementType::stepping, first)) {
        std::optional<Program> c = append_choice(root, choice);
        if (!c || !has_case(c->profile, kind)) continue;
        if (landed(*c)) {
            result.emplace_back(*c, *c);
            continue;
        }
        for (const MovementChoice& next : generate_choices(MovementType::normal, context(*c, gate))) {
            std::optional<Program> p = append_choice(*c, next);
            if (p && landed(*p)) result.emplace_back(*c, *p);
        }
    }
    return result;
}

std::int64_t grounded_of(const Program& p, MovementCase kind) {
    for (const CaseEvent& e : p.profile.case_events)
        if (e.movement_case == kind) return e.anchors.at("grounded");
    throw std::invalid_argument("not found");
}

bool corner(const Program& p, const std::string& x_cmp, const std::string& z_cmp) {
    std::map<std::string, std::string> rows;
    for (const ConstraintRow& r : p.profile.position_constraints)
        if (r.name == std::string("case:outside")) rows[as_text(codec::encode(r.mode))] = as_text(codec::encode(r.cmp));
    return rows == std::map<std::string, std::string>{{"X", x_cmp}, {"Z", z_cmp}};
}

bool variant(const std::string& name, const Program& p) {
    if (name == "blip_up-jump") return p.profile.jump.at(grounded_of(p, MovementCase::blip_up));
    if (name == "blip_up") return !p.profile.jump.at(grounded_of(p, MovementCase::blip_up));
    if (name == "corner_blip") return !p.profile.jump.at(grounded_of(p, MovementCase::corner_blip)) && corner(p, "LE", "LE");
    if (name == "corner_blip_up")
        return !p.profile.jump.at(grounded_of(p, MovementCase::corner_blip_up)) && corner(p, "LE", "LE");
    if (name == "corner_jump_cancel") return corner(p, "LE", "GE");
    return true;
}

// The program of the fixture's named variant, in reach (test::in_reach: each rectangle is its own program).
Program fixture_program(const std::string& name) {
    const Value data = fixture(name);
    const Scene scene = prepare_scene(key(data, "request"));
    std::vector<Program> wanted;
    for (const auto& [c, p] : case_programs(scene, codec::from_value<MovementCase>(key(data, "case"), "case")))
        if (variant(name, p) && test::in_reach(scene, p)) wanted.push_back(p);
    const std::int64_t expected = as_int(key(data, "expectedTicks"));
    for (const Program& p : wanted)
        if (p.profile.duration == expected) return p;
    return wanted.at(0);
}

using test::rest_state;
using test::scalar_program;

using Row = std::tuple<std::string, std::string, double>;
using Side = std::vector<Row>;

using test::scene_of;

// The sides each choice of `kind` enters by (no gate): its other choices, or its backward variants (O10, O12). The
// decision point is the forward's, or `turnaround` (a decision with no forward).
std::vector<Side> sides(const Value& solids, MovementCase kind, const std::optional<Forward>& forward = std::nullopt,
                        bool backward = false, std::optional<std::array<double, 2>> turnaround = std::nullopt) {
    const Scene scene = scene_of(solids);
    GenerationContext c;
    c.program = std::make_shared<const Program>(scalar_program(rest_state()));
    c.state = ScalarState{true, 1., false, kRestCarry};
    c.cases = std::set<MovementCase>{kind};
    c.forward = forward;
    if (forward) turnaround = forward->point;
    if (turnaround) c.decision_point = std::vector<double>{(*turnaround)[0], (*turnaround)[1]};
    c.scene = std::make_shared<const GenerationScene>(scene);
    c.any_start = true;
    c.launch = test::launch_at(scene);
    std::vector<Side> found;
    const SceneGeometry& geometry = scene_geometry(scene);
    for (const MovementChoice& choice : generate_choices(MovementType::stepping, c)) {
        if (choice.backward_verdict.has_value() != backward) continue;
        const Value profile = to_value(choice.profile);
        const Array& events = items(key(profile, "caseEvents"));
        if (events.size() != 1) throw std::invalid_argument("expected one case event");
        const std::vector<std::int64_t>& members = geometry.face(as_text(key(events[0], "face"))).members;
        if (!std::binary_search(members.begin(), members.end(), 1)) continue;  // the target block's face
        Side rows;
        for (const Value& r : items(key(profile, "positionConstraints"))) {
            const std::string& name = as_text(key(r, "name"));
            if (name == "case:outside" || name == "case:cross_x")
                rows.emplace_back(as_text(key(r, "mode")), as_text(key(r, "cmp")), round6(num(key(r, "rhs"))));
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

Forward forward_of(double x, double z, double dx, double dz) {
    return Forward{{x, z}, leg_class(dx, dz).allowed};
}

// The step-height rule is vertical_step's normal_step height check, asserted here directly.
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
        const bool ground = is_truthy(c[3]);
        const std::vector<std::optional<double>> jump{is_truthy(c[4]) ? std::optional<double>(jump_rise)
                                                                   : std::nullopt};
        auto step = [&](double plane_shift, std::vector<VerticalFailure>* failures) {
            Object contact{{"state", integer_value(1)}, {"direction", integer_value(-1)},
                           {"plane", real(num(c[5]) + plane_shift)}, {"case", text(kind)}};
            for (const auto& [k, v] : fields(c[6])) contact.emplace_back(k, v);
            return vertical_step(vertical_rows(vertical_contacts_from_value(array({object(contact)}))), jump, {false},
                                 .005, 0, num(c[1]), num(c[2]), false, ground, 0, failures);
        };
        std::vector<VerticalFailure> failures;
        const StepResult result = step(0, &failures);
        EXPECT_TRUE(failures.empty()) << kind;
        EXPECT_EQ(result.proposed, num(c[7])) << kind;
        EXPECT_EQ(result.carry, 0.) << kind;
        EXPECT_EQ(result.ground, is_truthy(c[8])) << kind;
        std::vector<VerticalFailure> shifted;
        step(1, &shifted);
        EXPECT_FALSE(shifted.empty()) << kind;
    }
    for (double height : {-.01, 0., .1, .42, .5, f32(.6), .60001, .75, 1.25}) {  // 0: onto a top as high as the feet
        const Value contact = object({{"state", integer_value(1)}, {"direction", integer_value(-1)},
                                      {"plane", real(1 + height)}, {"case", text("normal_step")}});
        std::vector<VerticalFailure> failures;
        const StepResult result = vertical_step(vertical_rows(vertical_contacts_from_value(array({contact}))),
                                                {std::nullopt}, {false}, .005, 0, 1., kRestCarry, false,
                                                true, 0, &failures);
        if (0 <= height && height <= f32(.6)) {
            EXPECT_TRUE(failures.empty()) << height;
            EXPECT_EQ(result.proposed, 1 + height) << height;
            EXPECT_TRUE(result.ground) << height;
        } else {
            ASSERT_EQ(failures.size(), 1u) << height;
            EXPECT_TRUE(json_eq(json(R"({"state": 1, "reason": "invalid_movement_case", "case": "normal_step"})"),
                              codec::encode(failures[0]))) << height;
        }
    }
}

TEST(SteppingCaseTests, AStepOverNeedsATopWithinTheTicksDrop) {
    // Off the edge at height 1, the tick drops the feet 0.0784: onto a top lower by less the step ends at 1, grounded;
    // onto one at that depth or below, or not below the feet, there is no such step.
    for (const double lower : {0., .01, .0625, .078, kRestFall, .1}) {
        const Value contact =
            object({{"state", integer_value(1)}, {"direction", integer_value(-1)}, {"plane", integer_value(1)},
                    {"case", text("step_over")}, {"higherHeight", real(1 - lower)}});
        std::vector<VerticalFailure> failures;
        const StepResult result = vertical_step(vertical_rows(vertical_contacts_from_value(array({contact}))),
                                                {std::nullopt}, {false}, .005, 0, 1., kRestCarry, false, true, 0,
                                                &failures);
        EXPECT_EQ(0 < lower && lower < .0784, failures.empty()) << lower;
        if (!failures.empty()) continue;
        EXPECT_EQ(1., result.proposed) << lower;
        EXPECT_TRUE(result.ground) << lower;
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
        const std::vector<std::optional<double>> jump{jumps ? std::optional<double>(jump_rise) : std::nullopt};
        std::vector<VerticalFailure> failures;
        vertical_step(vertical_rows(vertical_contacts_from_value(array({object(contact)}))), jump, {false},
                      .005, 0, num(c[1]), num(c[2]), false, jumps, 0, &failures);
        EXPECT_FALSE(failures.empty()) << kind;
    }
}

// Every stepping fixture production still generates.
std::vector<std::string> fixture_names() {
    const std::set<std::string> retired{"blip-wall", "corner_blip_up", "corner_blip_up-low"};
    std::vector<std::string> out{"corner_blip", "corner_blip_up"};
    for (const auto& entry : std::filesystem::directory_iterator(std::string(PKC_TEST_FIXTURES) + "/movement/stepping"))
        if (entry.path().extension() == ".json" && !retired.count(entry.path().stem().string()))
            out.push_back(entry.path().stem().string());
    std::sort(out.begin(), out.end());
    return out;
}

Value head(const Value& list, std::size_t to) {  // list[:to]
    const Array& all = items(list);
    return array(Array(all.begin(), all.begin() + static_cast<std::ptrdiff_t>(std::min(to, all.size()))));
}

TEST(SteppingCaseTests, GeneratedUnitsCarryAllCaseControlsConstraintsAndSceneContacts) {
    for (const std::string& name : fixture_names()) {
        SCOPED_TRACE(name);
        const Value data = fixture(name);
        const Scene scene = prepare_scene(key(data, "request"));
        const Program program = fixture_program(name);
        const Route route = compile_program(scene, scene_geometry(scene), program, true);
        const Plan typed_plan = schedule(route);
        const Value plan = to_value(typed_plan);
        const Value profile = to_value(program.profile);
        EXPECT_TRUE(json_eq(key(profile, "duration"), key(plan, "ticks")));
        const Value grounded = key(profile, "grounded");
        EXPECT_TRUE(json_eq(head(grounded, items(grounded).size() - 1), key(plan, "grounded")));
        EXPECT_TRUE(json_eq(key(profile, "jump"), key(plan, "jump")));
        EXPECT_TRUE(validate_vertical_schedule(route, route.profile.profile, typed_plan).feasible);
        Array typed;
        for (const MovementUnit& u : profile_units(program.profile))
            if (u.type == MovementType::stepping || u.type == MovementType::ceiling)
                typed.push_back(codec::encode(u.movement_case));
        EXPECT_TRUE(json_eq(array({key(data, "case")}), array(typed)));
        // Every row reaches the solve, without its key part.
        for (ConstraintRow row : program.profile.position_constraints) {
            row.part.reset();
            EXPECT_TRUE(contains(items(key(plan, "walls")), to_value(row))) << canonical_json(to_value(row));
        }
        EXPECT_TRUE(program.profile.generated_units.empty());  // only a move keeps its units, or a ladder program
        Profile move = program.profile;
        move.generated_units = profile_units(move);
        EXPECT_NO_THROW(validate_units(move));
        Profile unlisted = move;
        for (MovementUnit& u : unlisted.generated_units) u.jump_inputs.emplace();
        if (std::find(move.jump.begin(), move.jump.end(), true) != move.jump.end()) {
            EXPECT_THROW(validate_units(unlisted), std::invalid_argument);
        }
        move.generated_units.at(0).jump_inputs = std::vector<std::int64_t>{199};
        EXPECT_THROW(validate_units(move), std::invalid_argument);
    }
}

TEST(SteppingCaseTests, ElevatedGroundHandsOffToJumpOrGroundThenAir) {
    for (const std::string name : {"blip_up", "blip_up-jump", "corner_blip", "corner_blip_up"}) {
        SCOPED_TRACE(name);
        const Program program = fixture_program(name);
        const Profile& p = program.profile;
        std::optional<std::int64_t> found;
        for (const CaseEvent& e : p.case_events)
            if (e.movement_case == MovementCase::blip_up || e.movement_case == MovementCase::corner_blip ||
                e.movement_case == MovementCase::corner_blip_up) {
                found = e.anchors.at("grounded");
                break;
            }
        ASSERT_TRUE(found);
        const std::size_t grounded = static_cast<std::size_t>(*found);
        const bool jumping = name.size() >= 4 && name.compare(name.size() - 4, 4, "jump") == 0;
        EXPECT_TRUE(json_eq(value(p.position.at(grounded - 1)), value(p.position.at(grounded))));
        EXPECT_TRUE(p.grounded.at(grounded));
        EXPECT_TRUE(json_eq(real(kRestCarry), value(p.velocity.at(grounded))));
        EXPECT_TRUE(jumping ? p.jump.at(grounded) : !p.jump.at(grounded));
        EXPECT_FALSE(p.grounded.at(grounded + 1));
        EXPECT_TRUE(almost_equal(p.position.at(grounded + 1) - p.position.at(grounded),
                                 jumping ? f32(.42) : kRestCarry));
        EXPECT_EQ(MovementType::normal, profile_units(p).back().type);
    }
}

TEST(SteppingCaseTests, ElevatedGroundsSceneContactNamesTheSearchsPretendFace) {
    // The scene check takes a retained-height step's pretend face from its case contact in the plan, the search from
    // the program's case event: the same face at the same height.
    for (const std::string name : {"blip_up", "blip_up-jump", "corner_blip", "corner_blip_up"}) {
        SCOPED_TRACE(name);
        const Scene scene = prepare_scene(key(fixture(name), "request"));
        const Program program = fixture_program(name);
        std::optional<std::int64_t> grounded;
        for (const CaseEvent& e : program.profile.case_events)
            if (e.movement_case == MovementCase::blip_up || e.movement_case == MovementCase::corner_blip ||
                e.movement_case == MovementCase::corner_blip_up)
                grounded = e.anchors.at("grounded");
        ASSERT_TRUE(grounded);
        InteractionGate gate(scene);
        const auto prepared = gate.prepared(std::make_shared<const Program>(program));
        ASSERT_TRUE(prepared);
        std::optional<Launch> contact;
        for (const SceneContact& c : prepared->result.plan.scene_contacts)
            if (c.state == *grounded && c.movement_case)
                contact = retained_launch(*c.movement_case, c.face, c.lower_face, c.plane);
        ASSERT_TRUE(contact);
        EXPECT_FALSE(contact->supported);
        // The case's own move, as generation ends it, before the landing that follows it.
        std::optional<Program> move;
        for (const auto& [c, p] : case_programs(scene, codec::from_value<MovementCase>(key(fixture(name), "case"), "case")))
            if (program_key(p) == program_key(program)) move = c;
        ASSERT_TRUE(move);
        EXPECT_EQ(AnchorScene(scene).launch_of(*move), contact);
    }
}

TEST(SteppingCaseTests, GrindAndCornerCancelShareYWithoutClaimingAWallHit) {
    const std::vector<Program> programs{fixture_program("grind"), fixture_program("corner_jump_cancel")};
    auto positions = [](const Program& p) { return key(to_value(p.profile), "position"); };
    EXPECT_TRUE(json_eq(positions(programs[1]), positions(programs[0])));
    for (const Program& p : programs) {
        const Value profile = to_value(p.profile);
        EXPECT_TRUE(json_eq(json("[1, 1, 1]"), key(profile, "position")));
        EXPECT_TRUE(json_eq(json("[true, false, true]"), key(profile, "grounded")));
        bool horizontal = false;
        for (const ContactEvent& e : p.profile.contact_events) horizontal = horizontal || e.axis != Axis::y;
        EXPECT_FALSE(horizontal);
    }
    EXPECT_EQ(MovementType::ceiling, profile_units(programs[0].profile).at(0).type);
    EXPECT_EQ(MovementType::stepping, profile_units(programs[1].profile).at(0).type);
}

TEST(SteppingCaseTests, LadderOwnershipSurvivesTypedAirOverlay) {
    const Array units = items(json(R"([
        {"type": "normal", "start": 0, "end": 2, "jumpInputs": [0], "groundedInputs": [0], "sneakInputs": []},
        {"type": "ladder_climb", "start": 2, "end": 5, "occupiedStates": [3, 5], "hitInputs": [2, 3]},
        {"type": "normal", "start": 5, "end": 8, "jumpInputs": [], "groundedInputs": [], "sneakInputs": []}])"));
    const Array templates = items(json(R"([{"type": "ceiling", "start": 1, "end": 2, "case": "ceiling_hit"},
                                          {"type": "ceiling", "start": 3, "end": 4, "case": "ceiling_hit"},
                                          {"type": "ceiling", "start": 6, "end": 7, "case": "ceiling_hit"}])"));
    const Array overlaid = test::overlay_program(units, templates);
    Array types;
    for (const Value& u : overlaid) types.push_back(key(u, "type"));
    EXPECT_TRUE(json_eq(json(R"(["normal", "ceiling", "ladder_climb", "normal", "ceiling", "normal"])"), array(types)));
    const std::vector<bool> expected_hits{false, false, true, true, false, false, false, false};
    EXPECT_EQ(expected_hits, test::compile_units(8, overlaid).hit);
    EXPECT_TRUE(json_eq(json("[0]"), key(overlaid.at(0), "jumpInputs")));
    Array doubled = templates;
    doubled.push_back(templates[0]);
    EXPECT_THROW(test::overlay_program(units, doubled), std::invalid_argument);
}

// The corner of a top face entered across its X edge facing -x_direction and passed at its Z edge facing z_escape.
Corner corner_of(const Face& face, std::int64_t x_direction, std::int64_t z_escape) {
    Corner corner;
    for (const Edge& e : edges(face)) {
        if (e.axis == 0 && e.sign == -x_direction) corner.x = e;
        if (e.axis == 2 && e.sign == z_escape) corner.z = e;
    }
    return corner;
}

TEST(SteppingCaseTests, CornerConstraintsHaveXApproachAndConsecutiveZEscape) {
    const SceneGeometry geometry(test::boxes_of(json("[[0.85, 1, 0, 1.15, 1.5, 0.55]]")), {"b"});
    for (std::int64_t direction : {-1, 1})
        for (std::int64_t escape : {-1, 1}) {
            const auto rows = corner_rows(corner_of(geometry.face("b"), direction, escape), 4, 5, direction);
            ASSERT_GE(rows.size(), 2u);
            EXPECT_EQ(ConstraintMode::x, rows[0].mode);
            EXPECT_EQ(std::optional<std::int64_t>(4), rows[0].t1);
            EXPECT_EQ(ConstraintMode::z, rows[1].mode);
            EXPECT_EQ(std::optional<std::int64_t>(5), rows[1].t1);
            EXPECT_EQ(direction > 0 ? "LE" : "GE", as_text(codec::encode(rows[0].cmp)));
            EXPECT_EQ(escape > 0 ? "GE" : "LE", as_text(codec::encode(rows[1].cmp)));
        }
}

using test::worker;
using test::face_table;
using test::node_solve;
using test::route_compiler;
using test::solid_blocks;

// The module's solve(scene, program, compiler, seconds): compile_program, then solve_contact_branches with no
// generator, so a hit ends its branch.
Value solve(const Scene& scene, const Program& program, const SolveHooks& compiler, double seconds = 10) {
    const Route route = compile_program(scene, scene_geometry(scene), program, true);
    RepairOptions options;
    options.seconds = seconds;
    options.candidate_seconds = 1;
    options.retries = 0;
    options.geometry = scene.collision_scene;
    options.faces = scene.geometry;
    return to_value(solve_contact_branches(route, compiler, options, nullptr));
}

// The best plan's vertical with the candidate's y, vy and onGround.
Object vertical_of(const Value& best) {
    const Value candidate = key(best, "candidate");
    return Object{{"vertical", key(key(best, "plan"), "vertical")},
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
    const SolveHooks compiler = route_compiler();
    for (const std::string& name : fixture_names()) {
        SCOPED_TRACE(name);
        const Value data = fixture(name);
        const Scene scene = prepare_scene(key(data, "request"));
        const Program program = fixture_program(name);
        // Solved as a search node solves it, so the repair tree repairs a contact the case does not plan.
        const ProgramSolve solved = node_solve(scene, program);
        if (solved.evaluation.status != NodeStatus::feasible) {  // the next fixture still runs
            ADD_FAILURE() << canonical_json(to_value(*solved.repair_state));
            continue;
        }
        const Value best = to_value(*solved.repair_state->accepted_result->best);
        const Value candidate = key(best, "candidate");
        EXPECT_TRUE(is_truthy(key(key(best, "geometryCheck"), "feasible")));
        EXPECT_EQ(program.profile.duration, as_int(key(key(best, "plan"), "ticks")));
        const Object vertical = vertical_of(best);
        Object missing = fields(key(best, "plan"));
        Array kept;
        for (const Value& c : items(at(missing, "sceneContacts")))
            if (!is_truthy(get_or_null(fields(c), "movementCase"))) kept.push_back(c);
        put(missing, "sceneContacts", array(kept));
        const SceneGeometry& faces = scene_geometry(scene);
        EXPECT_FALSE(is_truthy(key(test::geometry_check(to_value(scene.collision_scene.value()), missing,
                                                        fields(candidate), vertical, compiler, 3, &faces),
                                   "feasible")));
        const std::string kind = as_text(key(data, "case"));
        if (kind == "grind" || kind == "corner_jump_cancel") {
            bool collided = false;
            for (const Value& c : items(key(key(candidate, "movement"), "horizontalCollision"))) collided = collided || is_truthy(c);
            EXPECT_FALSE(collided);
        }
        if (kind == "blip_up" || kind == "corner_blip" || kind == "corner_blip_up") {
            const auto parsed_kind = codec::from_value<MovementCase>(text(kind), "case");
            const std::size_t grounded = static_cast<std::size_t>(grounded_of(program, parsed_kind));
            const Array& y = items(key(candidate, "y"));
            EXPECT_TRUE(json_eq(y.at(grounded - 1), y.at(grounded)));
            EXPECT_TRUE(is_truthy(items(key(candidate, "onGround")).at(grounded)));
        }
    }
}

TEST(SteppingNumericalTests, ZFacingCornerControlsDoNotInheritXFacingVerticalCancellation) {
    REQUIRE_WORKER();
    const SolveHooks compiler = route_compiler();
    for (const std::string name : {"corner_jump_cancel", "corner_blip", "corner_blip_up"}) {
        SCOPED_TRACE(name);
        const Scene scene = prepare_scene(key(fixture(name), "request"));
        // Solved as a search node solves it (as FreshOriginalStateSolvesForEveryCase), so the repair tree repairs a
        // contact the case does not plan.
        const ProgramSolve solved = node_solve(scene, fixture_program(name));
        ASSERT_EQ(NodeStatus::feasible, solved.evaluation.status) << canonical_json(to_value(*solved.repair_state));
        const Value best = to_value(*solved.repair_state->accepted_result->best);
        Object candidate = fields(key(best, "candidate"));
        for (const char* name_ : {"positions", "velocity", "rawMovement"}) put(candidate, name_, reversed_rows(at(candidate, name_)));
        Object plan = fields(key(best, "plan"));
        Array contacts;
        for (const Value& c : items(at(plan, "sceneContacts"))) {
            Object contact = fields(c);
            if (const Value* face = get(contact, "face")) {  // a side's name ends " X±" or " Z±"
                std::string name = as_text(*face);
                const std::size_t side = name.find_last_of("XZ");
                if (side != std::string::npos && side > 0 && name[side - 1] == ' ') name[side] = name[side] == 'X' ? 'Z' : 'X';
                put(contact, "face", text(name));
            }
            const std::int64_t axis = as_int(at(contact, "axis"));
            if (axis == 0 || axis == 2) put(contact, "axis", integer_value(2 - axis));
            contacts.push_back(object(contact));
        }
        put(plan, "sceneContacts", array(contacts));
        Object geometry = fields(to_value(scene.collision_scene.value()));
        Array solids;
        for (const Value& box : items(at(geometry, "solids"))) solids.push_back(swap_box(box));
        put(geometry, "solids", array(solids));
        put(geometry, "bounds", swap_box(at(geometry, "bounds")));
        const SceneGeometry swapped(test::boxes_of(array(solids)), solid_blocks(scene));
        EXPECT_FALSE(is_truthy(key(test::geometry_check(object(geometry), plan, candidate, vertical_of(best),
                                                        compiler, 3, &swapped),
                                   "feasible")));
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
    const Scene scene = prepare_scene(object(request));
    const auto found = case_programs(scene, codec::from_value<MovementCase>(key(data, "case"), "case"));
    ASSERT_FALSE(found.empty());  // found[0]
    const Value result = solve(scene, found[0].second, route_compiler());
    ASSERT_TRUE(json_eq(json(R"("feasible")"), key(result, "status"))) << canonical_json(result);
    const Value best = key(result, "best");
    EXPECT_TRUE(json_eq(json("1"), key(key(best, "plan"), "ticks")));
    EXPECT_TRUE(is_truthy(key(key(best, "geometryCheck"), "feasible")));
}

TEST(SteppingNumericalTests, GrindContinuesThroughNormalAirToALowerFloor) {
    REQUIRE_WORKER();
    const Value data = fixture("grind");
    Object request = fields(key(data, "request"));
    Array blocks = items(at(request, "blocks"));
    const auto edit_box = [](const Value& block, std::size_t i, const Value& v) {  // the first box's coordinate i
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
    const Scene scene = prepare_scene(object(request));
    const auto found = case_programs(scene, codec::from_value<MovementCase>(key(data, "case"), "case"));
    ASSERT_FALSE(found.empty());  // found[0]
    const Value result = solve(scene, found[0].second, route_compiler(), 8);
    ASSERT_TRUE(json_eq(json(R"("feasible")"), key(result, "status"))) << canonical_json(result);
    const Value best = key(result, "best");
    EXPECT_TRUE(is_truthy(key(key(best, "geometryCheck"), "feasible")));
    const Value y = key(key(best, "candidate"), "y");
    EXPECT_TRUE(json_eq(json("[1, 1]"), head(y, 2)));
    ASSERT_FALSE(items(y).empty());
    EXPECT_TRUE(json_eq(json("0.5"), items(y).back()));
    EXPECT_GT(as_int(key(key(best, "plan"), "ticks")), 2);
}

TEST(SteppingNumericalTests, OpenGenerationCoversTheCatalogueAndAllowsCompositeHeightGain) {
    for (const std::string name : {"blip", "blip_up", "corner_blip", "corner_blip_up", "corner_jump_cancel", "grind"}) {
        const Value data = fixture(name);
        EXPECT_FALSE(case_programs(prepare_scene(key(data, "request")),
                                   codec::from_value<MovementCase>(key(data, "case"), "case"))
                         .empty())
            << name;
    }
    const Value data = fixture("blip_up");
    const Value request = object(with(fields(key(data, "request")), "blocks", json(R"([
        {"id": "start", "boxes": [[-2, 1, -1, 1, 2, 1]]}, {"id": "lower", "boxes": [[2, 2, -1, 3, 2.5, 1]]},
        {"id": "higher", "boxes": [[3, 2.5, -1, 3.125, 2.625, 1]]}, {"id": "goal", "boxes": [[5, 2, -1, 6, 3.5, 1]]}])")));
    const Scene scene = prepare_scene(request);
    const Program root = empty_program(to_value(scene.initial));
    std::set<MovementCase> cases;
    for (const MovementChoice& c : generate_choices(MovementType::stepping, ungated_context(root, scene)))
        for (const CaseEvent& e : c.profile.case_events) cases.insert(e.movement_case);
    EXPECT_TRUE(cases.count(MovementCase::blip_up));
}

TEST(SteppingNumericalTests, OpenGenerationOffersStepsAndJumpsOntoAStepUp) {
    REQUIRE_WORKER();
    const Scene scene = prepare_scene(key(fixture("normal_step"), "request"));
    const Program root = empty_program(to_value(scene.initial));
    const GenerationContext context = ungated_context(root, scene);
    std::set<MovementCase> cases;
    for (const MovementChoice& c : generate_choices(MovementType::stepping, context))
        for (const CaseEvent& e : c.profile.case_events) cases.insert(e.movement_case);
    EXPECT_TRUE(cases.count(MovementCase::normal_step) && cases.count(MovementCase::slab_boost));
    bool jump_to_goal = false;
    for (const MovementChoice& c : generate_choices(MovementType::normal, context))
        jump_to_goal = jump_to_goal || (c.terminal_support == std::string("goal") && c.profile.jump.at(0));
    EXPECT_TRUE(jump_to_goal);
    const Value result = solve(scene, fixture_program("normal_step"), route_compiler());
    ASSERT_TRUE(json_eq(json(R"("feasible")"), key(result, "status"))) << canonical_json(result);
    EXPECT_TRUE(json_eq(json("1"), key(key(key(result, "best"), "plan"), "ticks")));
}

TEST(ExposureTests, AStepRisesFromItsTakeoffBox) {
    // Minecraft's step rises from the take-off box, so a ceiling over the take-off stops the step (the take-off check,
    // TakeoffCeilingTests): the ceiling's underside at 3 leaves feet 1.2 of room, below the 1.5 top. Under the ceiling
    // a slab boost stops short of the top and a corner jump cancel stays blocked at the X face; beside the ceiling both
    // work.
    const Value under = json(R"({"version": 1, "profile": "minecraft-1.8.9", "bounds": [-5, -1, -5, 6, 6, 6],
                                 "solids": [[-2, 0, -2, 2, 1, 4], [2, 0, 0, 3, 1.5, 2], [1, 3, 0, 2, 4, 1]]})");
    const SceneGeometry under_faces = face_table(under);
    const StaticScene scene(under_faces, &under);
    for (const auto& [z, top] : {std::pair{.5, false}, std::pair{1.5, true}}) {
        const Motion move = scene.move(scene.start({1.6, 1., z}, scene.every_face()), {.3, .42, 0.}, true, false,
                                       scene.every_face());
        EXPECT_EQ(top, move.position[1] == 1.5) << z;
    }
    const Value corner_spec = json(R"({"version": 1, "profile": "minecraft-1.8.9", "bounds": [-5, -1, -5, 6, 6, 6],
                                       "solids": [[-2, 0, -2, 2, 1, 4], [2, 0, 0, 3, 1.5, 1], [1, 3, 0, 2, 4, 2]]})");
    const Value cleared_spec = json(R"({"version": 1, "profile": "minecraft-1.8.9", "bounds": [-5, -1, -5, 6, 6, 6],
                                        "solids": [[-2, 0, -2, 2, 1, 4], [2, 0, 0, 3, 1.5, 1], [1, 3.3, 0, 2, 4, 2]]})");
    const SceneGeometry corner_faces = face_table(corner_spec), cleared_faces = face_table(cleared_spec);
    const StaticScene corner_scene(corner_faces, &corner_spec), cleared(cleared_faces, &cleared_spec);
    for (const auto& [s, cancelled] : {std::pair{&corner_scene, false}, std::pair{&cleared, true}}) {
        const Motion move = s->move(s->start({1.6, 1., 1.1}, s->every_face()), {.3, .42, .25}, true, false,
                                    s->every_face());
        EXPECT_EQ((std::pair{cancelled, cancelled}), (std::pair{move.stepped, move.position[1] == 1.}));
    }
}

TEST(ExposureTests, ASideFlushAgainstANeighbourOffersNoStep) {
    // wall is flush with target's Z+ side at its height: one merged face, whose seam is no side.
    const Value start = json("[-2, 0, -2, 2, 1, 4]"), target = json("[2, 0, 0, 3, 1.5, 2]"), wall = json("[2, 0, 2, 3, 1.5, 3]");
    const std::vector<Side> open_sides = sides(array({start, target}), MovementCase::normal_step);
    const std::vector<Side> flush = sides(array({start, target, wall}), MovementCase::normal_step);
    const Side z_plus{{"Z", "GE", 2.3001}};
    EXPECT_NE(open_sides.end(), std::find(open_sides.begin(), open_sides.end(), z_plus));
    // The merged face's sides once each: target's X sides stand for wall's too, and its Z+ side is wall's far one.
    std::vector<Side> expected;
    for (const Side& side : open_sides)
        if (side != z_plus) expected.push_back(side);
    expected.push_back(Side{{"Z", "GE", 3.3001}});
    EXPECT_EQ(sorted(expected), sorted(flush));
}

TEST(ExposureTests, AnOrdinaryDecisionHoldsSidesOppositeTheSidesItFacesAsBackward) {
    // The target's top spans x [1.7, 3.3], z [-0.3, 2.3] in player space.
    const Value start = json("[-2, 0, -2, 2, 1, 4]"), target = json("[2, 0, 0, 3, 1.5, 2]");
    const Value solids = array({start, target});
    const Forward plus_x = forward_of(0., 1., 1., 0.);
    const Forward diagonal{plus_x.point, leg_class(.6, .8).allowed};
    const Forward corner{{0., -2.}, plus_x.allowed};
    const Side x_plus{{"X", "GE", 3.3001}}, z_plus{{"Z", "GE", 2.3001}};
    for (const MovementCase kind : {MovementCase::normal_step, MovementCase::slab_boost}) {
        const std::vector<Side> steps = sides(solids, kind);
        EXPECT_EQ(4u, steps.size()) << codec::enum_name(kind);
        // At (0, 1) the decision point faces the X- side only: X+ is backward and the Z sides are held, whatever the
        // guide leg's class.
        std::vector<Side> no_x, no_xz;
        for (const Side& s : steps) {
            if (s != x_plus) no_x.push_back(s);
            if (s != x_plus && s != z_plus) no_xz.push_back(s);
        }
        for (const Forward& f : {plus_x, diagonal}) {
            EXPECT_EQ(sorted(no_x), sorted(sides(solids, kind, f))) << codec::enum_name(kind);
            EXPECT_EQ(std::vector<Side>{x_plus}, sides(solids, kind, f, true)) << codec::enum_name(kind);
        }
        // At (0, -2) it faces the X- and Z- sides: X+ and Z+ are backward.
        EXPECT_EQ(sorted(no_xz), sorted(sides(solids, kind, corner))) << codec::enum_name(kind);
        EXPECT_EQ(sorted({x_plus, z_plus}), sorted(sides(solids, kind, corner, true))) << codec::enum_name(kind);
        // A turnaround calls no side backward.
        EXPECT_EQ(sorted(steps), sorted(sides(solids, kind, std::nullopt, false, std::array<double, 2>{0., -2.})))
            << codec::enum_name(kind);
        // The target's top ends at x 3.3, 1.7 behind a decision point at x 5: no longer held for that (no landing
        // rules here); the point faces the X+ side, so only X- is backward.
        const Side x_minus{{"X", "LE", 1.6999}};
        std::vector<Side> no_x_minus;
        for (const Side& s : steps)
            if (s != x_minus) no_x_minus.push_back(s);
        const Forward past{{5., 1.}, plus_x.allowed};
        EXPECT_EQ(sorted(no_x_minus), sorted(sides(solids, kind, past))) << codec::enum_name(kind);
        EXPECT_EQ(std::vector<Side>{x_minus}, sides(solids, kind, past, true)) << codec::enum_name(kind);
    }
    const std::vector<Side> corners = sides(solids, MovementCase::corner_jump_cancel, plus_x);
    EXPECT_EQ(2u, corners.size());
    bool all = true;
    for (const Side& corner : corners)
        all = all && std::find(corner.begin(), corner.end(), Row{"X", "LE", 1.6999}) != corner.end();
    EXPECT_TRUE(all);
}

TEST(ExposureTests, ADepartedBlockGetsNoFeetCaseAndNoReachabilityQuery) {
    // A real gate whose query hook answers every query allowed and records its owner.
    auto run = [](const std::string& name, const std::string& block, bool reject) {
        const Scene scene = prepare_scene(key(fixture(name), "request"));
        const Program program = empty_program(to_value(scene.initial));
        InteractionGate gate(scene);
        std::vector<std::string> owners;
        gate.answer_query = [&owners](const GateLabel& label, bool) -> std::optional<ReachVerdict> {
            owners.push_back(label.owner);
            ReachVerdict out;
            out.ruled_out = false;
            return out;
        };
        GenerationContext c = context(program, gate);
        if (reject) c.feet_allowed_fn = [block](const std::string& n) { return n != block; };
        const std::string top = gate.geometry().block_top(block).name;
        std::set<MovementCase> touched;
        for (const MovementChoice& choice : generate_choices(MovementType::stepping, c))
            for (const CaseEvent& event : choice.profile.case_events)
                if (event.face == top || event.lower_face == top) touched.insert(event.movement_case);
        return std::make_pair(touched, owners);
    };
    const std::vector<std::tuple<std::string, std::string, std::set<MovementCase>>> rows{
        {"blip",
         "goal",
         {MovementCase::normal_step, MovementCase::slab_boost, MovementCase::corner_jump_cancel,
          MovementCase::blip, MovementCase::corner_blip}},
        // The blip-up's higher block lands 0.1 above its top, so its exposed corners give corner blip-ups too.
        {"blip_up", "higher", {MovementCase::blip_up, MovementCase::corner_blip_up}},
        {"blip_up", "goal", {MovementCase::blip_up, MovementCase::corner_blip_up}},
        {"corner_blip", "higher", {MovementCase::blip, MovementCase::corner_blip}},
        {"corner_blip_up", "higher", {MovementCase::blip_up, MovementCase::corner_blip_up}}};
    for (const auto& [name, block, cases] : rows) {
        EXPECT_EQ(cases, run(name, block, false).first) << name << " " << block;
        const auto [touched, owners] = run(name, block, true);
        EXPECT_EQ(std::set<MovementCase>{}, touched) << name << " " << block;
        EXPECT_EQ(owners.end(), std::find(owners.begin(), owners.end(), block)) << name << " " << block;
    }
    // A grind is under its underside, never on it: its whole move needs the feet only where it lands. With every top
    // allowed it is built; with none, its landing has nowhere to be.
    const Scene scene = prepare_scene(key(fixture("grind"), "request"));
    std::set<std::string> tops;
    for (const Face& f : scene_geometry(scene).faces(1, 1)) tops.insert(f.name);
    auto grinds = [&](const std::function<bool(const std::string&)>& feet) {
        GenerationContext grind = ungated_context(empty_program(to_value(scene.initial)), scene);
        grind.feet_allowed_fn = feet;
        std::set<MovementCase> out;
        for (const MovementChoice& c : generate_choices(MovementType::ceiling, grind))
            for (const CaseEvent& e : c.profile.case_events) out.insert(e.movement_case);
        return out;
    };
    EXPECT_EQ(std::set<MovementCase>{MovementCase::grind}, grinds([&](const std::string& n) { return tops.count(n); }));
    EXPECT_EQ(std::set<MovementCase>{}, grinds([](const std::string&) { return false; }));
}

TEST(ExposureTests, FeetKeptToAFaceSetKeepEveryChoiceOnTheSet) {
    // Feet allowed only on the faces a case uses: generation keeps, in order, exactly the free generation's choices
    // whose feet touch only those faces (landings, steps, the case's lower face; a grind's face is its underside).
    auto feet_faces = [](const MovementChoice& choice) {
        std::set<std::string> out;
        for (const ContactEvent& e : choice.profile.contact_events)
            if (e.face && (e.role == ContactRole::landing || e.role == ContactRole::step)) out.insert(*e.face);
        for (const CaseEvent& e : choice.profile.case_events) {
            if (e.lower_face) out.insert(*e.lower_face);
            if (e.face && e.movement_case != MovementCase::grind) out.insert(*e.face);
        }
        if (choice.terminal_support) out.insert(*choice.terminal_support);
        return out;
    };
    for (const std::string name : {"normal_step", "slab_boost", "blip", "blip_up", "corner_blip", "corner_blip_up",
                                   "corner_jump_cancel", "grind"}) {
        SCOPED_TRACE(name);
        const Value data = fixture(name);
        const Scene scene = prepare_scene(key(data, "request"));
        const MovementCase kind = codec::from_value<MovementCase>(key(data, "case"), "case");
        const MovementType type = kind == MovementCase::grind ? MovementType::ceiling : MovementType::stepping;
        const Program program = empty_program(to_value(scene.initial));
        InteractionGate gate(scene);
        const std::vector<MovementChoice> free = generate_choices(type, context(program, gate));
        std::set<std::string> allowed{gate.geometry().block_top(scene.start_block).name};
        for (const MovementChoice& c : free)
            if (has_case(c.profile, kind)) {
                const std::set<std::string> used = feet_faces(c);
                allowed.insert(used.begin(), used.end());
                break;
            }
        // A grind ends in the air under its underside: it puts the feet on no face, so only the start is allowed.
        GenerationContext kept = context(program, gate);
        kept.feet_allowed_fn = [&allowed](const std::string& n) { return allowed.count(n) > 0; };
        Array expected, found;
        for (const MovementChoice& c : free) {
            const std::set<std::string> used = feet_faces(c);
            if (std::includes(allowed.begin(), allowed.end(), used.begin(), used.end()))
                expected.push_back(codec::encode(c.profile));
        }
        for (const MovementChoice& c : generate_choices(type, kept)) found.push_back(codec::encode(c.profile));
        EXPECT_FALSE(expected.empty());
        EXPECT_EQ(expected.size(), found.size());
        EXPECT_TRUE(json_eq(array(expected), array(found)));
    }
}

// Every row a stepping case generates is one of its choices (entry edge, corner, lower or position-after rectangle): a
// variant row. Appending keeps the part; the solve's plan and the physics key drop it.
TEST(RowPartTests, EveryRowAStepGeneratesIsAVariantRow) {
    for (const std::string name : {"normal_step", "slab_boost", "blip", "blip_up", "corner_blip", "corner_blip_up",
                                   "corner_jump_cancel", "grind"}) {
        SCOPED_TRACE(name);
        const Value data = fixture(name);
        const Scene scene = prepare_scene(key(data, "request"));
        const MovementCase kind = codec::from_value<MovementCase>(key(data, "case"), "case");
        const MovementType type = kind == MovementCase::grind ? MovementType::ceiling : MovementType::stepping;
        InteractionGate gate(scene);
        bool generated = false;
        for (const MovementChoice& c : generate_choices(type, context(empty_program(to_value(scene.initial)), gate))) {
            generated = generated || has_case(c.profile, kind);
            for (const ConstraintRow& row : c.profile.position_constraints)
                EXPECT_EQ(std::optional<RowPart>(RowPart::variant), row.part);
        }
        EXPECT_TRUE(generated);
        const std::vector<std::pair<Program, Program>> programs = case_programs(scene, kind);
        ASSERT_FALSE(programs.empty());
        for (const auto& [move, program] : programs) {
            ASSERT_FALSE(program.profile.position_constraints.empty());
            Program bare = program;
            for (ConstraintRow& row : bare.profile.position_constraints) {
                EXPECT_EQ(std::optional<RowPart>(RowPart::variant), row.part);
                row.part.reset();
            }
            EXPECT_EQ(program_physics_key(bare), program_physics_key(program));
            const auto prepared = gate.prepared(std::make_shared<const Program>(program));
            ASSERT_TRUE(prepared);
            for (const ConstraintRow& wall : prepared->result.plan.walls) EXPECT_FALSE(wall.part);
        }
    }
}

// A step's choices of one move (its entry edges, corners, lower and position-after rectangles) are variants: they share
// a sibling key; and over every program, the program keys follow the content.
TEST(SiblingKeyTests, AStepsChoicesOfOneMoveAreSiblings) {
    std::map<std::string, std::size_t> largest;
    for (const std::string name : {"normal_step", "slab_boost", "blip", "blip_up", "corner_blip", "corner_blip_up",
                                   "corner_jump_cancel", "grind"}) {
        SCOPED_TRACE(name);
        const Value data = fixture(name);
        const Scene scene = prepare_scene(key(data, "request"));
        std::vector<Program> programs;
        for (const auto& [move, program] :
             case_programs(scene, codec::from_value<MovementCase>(key(data, "case"), "case")))
            programs.push_back(program);
        const AnchorScene anchors(scene);
        std::map<std::string, std::size_t> groups;
        for (const Program& p : programs) largest[name] = std::max(largest[name], ++groups[sibling_key(anchors, p)]);
        const std::vector<std::string> disagreements = test::key_disagreements(programs);
        EXPECT_TRUE(disagreements.empty()) << disagreements.front();
    }
    // Entry edges (blip, blip-up) and corners (corner blip, corner blip-up) of one move; the other fixtures record one.
    for (const char* name : {"blip", "blip_up", "corner_blip", "corner_blip_up"}) EXPECT_GE(largest[name], 2u) << name;
    // A corner jump cancel's corners onto the open target (AFlushSeamIsNotACorner's scene).
    const Value solids = array({json("[-2, 0, -2, 2, 1, 4]"), json("[2, 0, 0, 3, 1.5, 2]")});
    const std::vector<Program> corners = test::stepping_case_programs(solids, MovementCase::corner_jump_cancel);
    const AnchorScene anchors(test::scene_of(solids));
    std::map<std::string, std::size_t> groups;
    std::size_t corner_group = 0;
    for (const Program& p : corners) corner_group = std::max(corner_group, ++groups[sibling_key(anchors, p)]);
    EXPECT_GE(corner_group, 2u);
    const std::vector<std::string> disagreements = test::key_disagreements(corners);
    EXPECT_TRUE(disagreements.empty()) << disagreements.front();
}

TEST(ExposureTests, AFlushSeamIsNotACorner) {
    // wall is flush with target's Z+ side: the merged face's corners are its outline's, none at the seam.
    const Value start = json("[-2, 0, -2, 2, 1, 4]"), target = json("[2, 0, 0, 3, 1.5, 2]"), wall = json("[2, 0, 2, 3, 1.5, 3]");
    const std::vector<Side> open_corners = sides(array({start, target}), MovementCase::corner_jump_cancel);
    const std::vector<Side> seam = sides(array({start, target, wall}), MovementCase::corner_jump_cancel);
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
    const Box target = codec::from_value<Box>(json("[2, 0, 0, 3, 1.5, 2]"), "box"),
              wall = codec::from_value<Box>(json("[2, 0, 2, 3, 1.5, 3]"), "box");
    auto tangent = [](const std::vector<ConstraintRow>& rows) {
        std::vector<std::pair<std::string, double>> found;
        for (const ConstraintRow& r : rows) {
            if (r.name == std::string("case:finite") && r.mode == ConstraintMode::z)
                found.emplace_back(as_text(codec::encode(r.cmp)), round6(r.rhs));
        }
        std::sort(found.begin(), found.end());
        Array out;
        for (const auto& [cmp, rhs] : found) out.push_back(array({text(cmp), real(rhs)}));
        return array(out);
    };
    const SceneGeometry alone(std::vector<Box>{target}, {"target"}), merged(std::vector<Box>{target, wall}, {"target", "wall"});
    EXPECT_TRUE(json_eq(json(R"([["GE", -0.2999], ["LE", 2.2999]])"),
                        tangent(corner_rows(corner_of(alone.face("target"), 1, -1), 0, 1, 1))));
    EXPECT_TRUE(json_eq(json(R"([["GE", -0.2999], ["LE", 3.2999]])"),
                        tangent(corner_rows(corner_of(merged.face("target+wall"), 1, -1), 0, 1, 1))));
}


// grind_options is inlined in the native ceiling generator, so the grind rows are read from its choices on the ground
// at feet 1 (no gate).
TEST(ExposureTests, AGrindUnderAMergedUndersideEntersEachSideOnce) {
    // Two ceiling boxes make one underside; their Z sides share planes, so each is one entry, not one per box.
    const Value solids = json("[[-3, 0, -3, 6, 1, 3], [0, 2.9, -2, 2, 4, 2], [2, 2.9, -2, 4, 4, 2]]");
    const std::vector<std::string> names{"floor", "c1", "c2"};
    Scene scene = scene_of(solids);
    for (std::size_t i = 0; i < names.size(); ++i) scene.blocks[i].id = names[i];
    GenerationContext c;
    c.program = std::make_shared<const Program>(scalar_program(rest_state()));
    c.state = ScalarState{true, 1., false, kRestCarry};
    c.scene = std::make_shared<const GenerationScene>(scene);
    c.any_start = true;
    c.launch = test::launch_at(scene);
    std::vector<Row> rows;
    for (const MovementChoice& choice : generate_choices(MovementType::ceiling, c)) {
        const Value profile = to_value(choice.profile);
        for (const Value& r : items(key(profile, "positionConstraints")))
            if (as_text(key(r, "name")) == "grind:outside")
                rows.emplace_back(as_text(key(r, "mode")), as_text(key(r, "cmp")), round6(num(key(r, "rhs"))));
    }
    std::sort(rows.begin(), rows.end());
    EXPECT_EQ((std::vector<Row>{{"X", "GE", 4.3001}, {"X", "LE", -0.3001}, {"Z", "GE", 2.3001}, {"Z", "LE", -2.3001}}), rows);
}

// Each `kind` choice's rows named `entry` (sorted), by the rectangle its rows named `after` bound at its position after;
// repeats (lower rectangles, walk-offs) collapse.
using Entries = std::map<std::set<Row>, std::set<std::vector<Row>>>;
Entries entries_by_rectangle(const std::vector<MovementChoice>& choices, MovementCase kind, const std::string& entry,
                             const std::string& after) {
    Entries out;
    for (const MovementChoice& choice : choices) {
        if (!has_case(choice.profile, kind)) continue;
        const std::int64_t state = stepping(choice.profile.case_events.back()).state;
        std::vector<Row> rows;
        std::set<Row> rectangle;
        for (const ConstraintRow& r : choice.profile.position_constraints) {
            const Row row{as_text(codec::encode(r.mode)), as_text(codec::encode(r.cmp)), round6(r.rhs)};
            if (r.name == entry) rows.push_back(row);
            else if (r.name == after && r.t1 == state) rectangle.insert(row);
        }
        std::sort(rows.begin(), rows.end());
        out[rectangle].insert(rows);
    }
    return out;
}

// The rows bounding a rectangle [x0, z0, x1, z1] (as case:region or an underside's case:finite rows).
std::set<Row> rectangle_bounds(double x0, double z0, double x1, double z1) {
    return {{"X", "GE", x0}, {"X", "LE", x1}, {"Z", "GE", z0}, {"Z", "LE", z1}};
}

// The split L (top 1.5 or its underside twin at 1.1): rectangles x -.3..2.3 by z -2.3..2.3 and x -.3..4.3 by z -2.3..
// .3, notch x >= 2.3, z >= .3. Each entry is a way off the face sharing an edge with the rectangle it enters: the notch
// is one way of two rows, entered over the short arm's +x edge into the first rectangle and over the long arm's +z
// edge into the second; a way and a rectangle that share no edge (+z 2.3 and the long arm, +x 4.3 and the other) are
// no entry.
Entries split_l_entries() {
    return {{rectangle_bounds(-.2999, -2.2999, 2.2999, 2.2999),
             {{{"X", "LE", -.3001}}, {{"Z", "LE", -2.3001}}, {{"Z", "GE", 2.3001}},
              {{"X", "GE", 2.3001}, {"Z", "GE", .3001}}}},
            {rectangle_bounds(-.2999, -2.2999, 4.2999, .2999),
             {{{"X", "LE", -.3001}}, {{"Z", "LE", -2.3001}}, {{"X", "GE", 4.3001}},
              {{"X", "GE", 2.3001}, {"Z", "GE", .3001}}}}};
}

GenerationContext split_l_context(const Scene& scene) {
    GenerationContext c;
    c.program = std::make_shared<const Program>(scalar_program(rest_state()));
    c.state = ScalarState{true, 1., false, kRestCarry};
    c.scene = std::make_shared<const GenerationScene>(scene);
    c.any_start = true;
    c.launch = test::launch_at(scene);
    return c;
}

TEST(ExposureTests, EntriesAndCornersChangeOnlyAtSideHeights) {
    // A top at 2 with a lower block flush on one side and one flush with its top on another: which sides are open depends on
    // the feet's height.
    const Scene scene = scene_of(json("[[-3, 0, -3, 6, 1, 3], [0, 1, -2, 2, 2, 2], [2, 1, -2, 4, 1.5, 0], [0, 1.3, 2, 1, 2, 4]]"));
    std::size_t kinds = 0, asked = 0;
    for (const Face* face : scene_geometry(scene).contact_faces(1, 1)) {
        const SideHeights heights(*face);
        const auto open = [&](double y) {
            std::vector<std::vector<ConstraintRow>> out;
            for (const Region& r : face->regions)
                for (const EdgeEntry& e : entries(*face, r, y, 0, "in")) out.push_back(e.rows);
            for (const std::int64_t x : {-1, 1})
                for (const std::int64_t z : {-1, 1})
                    for (const Corner& c : convex_corners(*face, x, z, y)) out.push_back(corner_rows(c, 0, 1, x));
            return out;
        };
        std::set<double> bands;
        std::set<std::vector<std::vector<ConstraintRow>>> all;
        for (double y = face->plane - 1.2; y < face->plane + .3; y += .01) {
            EXPECT_EQ(open(y), open(heights.same_as(y))) << face->name << " at " << y;
            EXPECT_LE(heights.same_as(y), y);
            bands.insert(heights.same_as(y)), all.insert(open(y)), ++asked;
        }
        EXPECT_LT(bands.size(), 8u);
        kinds = std::max(kinds, all.size());
    }
    EXPECT_GT(asked, 300u);
    EXPECT_GE(kinds, 3u);
}

TEST(ExposureTests, ANotchEntryIsOneWayOnTheRectangleItBorders) {
    const Scene scene = scene_of(json("[[-3, 0, -3, 6, 1, 3], [0, 1, -2, 2, 1.5, 2], [2, 1, -2, 4, 1.5, 0]]"));
    const std::vector<MovementChoice> choices = generate_choices(MovementType::stepping, split_l_context(scene));
    for (const MovementCase kind : {MovementCase::normal_step, MovementCase::slab_boost}) {
        SCOPED_TRACE(codec::enum_name(kind));
        EXPECT_EQ(split_l_entries(), entries_by_rectangle(choices, kind, "case:outside", "case:region"));
    }
}

TEST(ExposureTests, ANotchEntryThroughARealGateKeepsTheWaysInReach) {
    // The split L through a real gate after one run tick from rest at (2.35, .35), in the notch at its inner corner: the
    // take-off's reach meets only the notch way, so each rectangle keeps only the notch entry (into the tall rectangle
    // over x 2.3, into the long one over z .3); without the gate every entry of both rectangles is offered.
    const Scene scene = prepare_scene(json(R"({"version": 1, "sceneModel": "collision_boxes",
        "geometryBounds": [-10, -8, -10, 20, 12, 10],
        "initial": {"position": [2.35, 1, 0.35], "velocity": [0, -0.0784000015258789, 0], "yaw": 0},
        "startBlock": "floor", "goalBlock": "tall", "maxWallHits": 0, "maxContactCombinations": 0,
        "blocks": [{"id": "floor", "boxes": [[-3, 0, -3, 6, 1, 3]]}, {"id": "tall", "boxes": [[0, 1, -2, 2, 1.5, 2]]},
                   {"id": "long", "boxes": [[2, 1, -2, 4, 1.5, 0]]}]})"));
    const Program program = test::generated(scene, {{false, "floor"}});
    const std::vector<Row> notch{{"X", "GE", 2.3001}, {"Z", "GE", .3001}};
    const Entries notch_only{{rectangle_bounds(-.2999, -2.2999, 2.2999, 2.2999), {notch}},
                             {rectangle_bounds(-.2999, -2.2999, 4.2999, .2999), {notch}}};
    for (const MovementCase kind : {MovementCase::normal_step, MovementCase::slab_boost}) {
        SCOPED_TRACE(std::string(codec::enum_name(kind)));
        InteractionGate gate(scene);
        GenerationContext c = test::context(program, gate);
        c.cases = std::set<MovementCase>{kind};
        EXPECT_EQ(notch_only,
                  entries_by_rectangle(generate_choices(MovementType::stepping, c), kind, "case:outside", "case:region"));
        GenerationContext open = c;
        open.gate = nullptr;
        open.scene = std::make_shared<const GenerationScene>(scene);
        open.any_start = true;
        EXPECT_EQ(split_l_entries(),
                  entries_by_rectangle(generate_choices(MovementType::stepping, open), kind, "case:outside", "case:region"));
    }
}

TEST(ExposureTests, AGrindEntersALNotchUnderTheRectangleItBorders) {
    const Scene scene = scene_of(json("[[-3, 0, -3, 6, 1, 3], [0, 2.9, -2, 2, 4, 2], [2, 2.9, -2, 4, 4, 0]]"));
    EXPECT_EQ(split_l_entries(), entries_by_rectangle(generate_choices(MovementType::ceiling, split_l_context(scene)),
                                                      MovementCase::grind, "grind:outside", "case:finite"));
}

TEST(GenerationReachTests, EachSteppingFixturesStartChoicesEndWhereTheyEnd) {
    // The stepping and ceiling choices from each stepping fixture's start, as "cases|inputs|support" (support "air"
    // when the choice ends airborne) with their counts, sorted. Each lower landing rectangle and position-after
    // rectangle is its own choice (the fixtures' lower faces are rings of overlapping rectangles), but for one that adds
    // no place in reach to another over the same edges (duplicate_moves). A blip or corner
    // blip side whose entry rows never meet its lower landing's rectangle is not one (rows_reachable), nor one whose
    // states cannot all be reached together (rows_together). A grind or corner jump cancel is built whole, so every
    // choice ends grounded: in these fixtures each lands on its jump tick on a face at the take-off height (start,
    // goal), and the cancel also blips onto obstacle from there.
    const std::map<std::string, std::string> expected{
        {"blip", R"(["blip|12|goal x2", "corner_blip|12|- x2"])"},
        {"blip_up", R"(["blip_up|15|- x6", "corner_blip_up|15|- x6"])"},
        {"corner_blip", R"(["blip|14|higher x4", "corner_blip|14|- x4"])"},
        {"corner_blip_up", R"(["blip_up|14|- x4", "corner_blip_up|14|- x4"])"},
        {"corner_jump_cancel", R"(["blip|12|obstacle x5", "corner_blip|12|- x3",
                                   "corner_jump_cancel+blip|2|obstacle x2", "corner_jump_cancel|2|goal x1",
                                   "corner_jump_cancel|2|start x1", "normal_step|1|obstacle x1",
                                   "slab_boost|2|obstacle x1"])"},
        {"grind", R"(["grind|2|goal x1", "grind|2|start x1"])"},
        {"normal_step", R"(["blip|12|goal x1", "corner_blip|12|- x2", "normal_step|1|goal x1", "slab_boost|2|goal x1"])"},
        {"slab_boost", R"(["blip|12|goal x1", "corner_blip|12|- x2", "normal_step|1|goal x1", "slab_boost|2|goal x1"])"}};
    for (const auto& [name, choices] : expected) {
        SCOPED_TRACE(name);
        const Scene scene = prepare_scene(key(test::stepping_fixture(name), "request"));
        InteractionGate gate(scene);
        const Program program = empty_program(to_value(scene.initial));
        std::map<std::string, int> counts;
        for (const MovementType type : {MovementType::stepping, MovementType::ceiling})
            for (const MovementChoice& choice : generate_choices(type, context(program, gate))) {
                const Profile& p = choice.profile;
                std::string cases;
                for (const CaseEvent& e : p.case_events)
                    cases += (cases.empty() ? "" : "+") + std::string(codec::enum_name(e.movement_case));
                ++counts[cases + "|" + std::to_string(p.grounded.size() - 1) + "|" +
                         (p.grounded.back() ? choice.terminal_support.value_or("-") : "air")];
            }
        Array found;
        for (const auto& [move, count] : counts) found.push_back(text(move + " x" + std::to_string(count)));
        EXPECT_TRUE(json_eq(json(choices), array(found))) << dumps(array(found), false, true);
    }
}

TEST(GenerationReachTests, EachSteppingCaseChecksItsFacesAtItsTicks) {
    // Where each case's generation checks reach (the face rows it writes, by state after the case's input), and which
    // gate roles queried on its face and lower face drop the case when ruled out.
    using Rows = std::set<std::pair<std::string, std::int64_t>>;
    struct Expected {
        Rows rows;
        std::set<std::string> roles, lower_roles;
    };
    // A case's own role labels the check of its option's rows (and a corner's crossing).
    const Rows blip{{"case:lower_landing", 0}, {"case:region", 1}};
    // A corner's `case:finite` rows are its edges' tangent rows, at input and input + 1.
    const Rows corner{{"case:lower_landing", 0}, {"case:finite", 0}, {"case:finite", 1}};
    const std::map<std::string, Expected> cases{
        {"normal_step", {{{"case:region", 1}}, {"normal_step", "top"}, {}}},
        {"slab_boost", {{{"case:region", 1}}, {"slab_boost", "top"}, {}}},
        {"blip", {blip, {"blip", "top"}, {"lower landing"}}},
        {"blip_up", {blip, {"blip_up", "top"}, {"lower landing"}}},
        {"corner_blip", {corner, {"corner_blip"}, {"lower landing"}}},
        {"corner_blip_up", {corner, {"corner_blip_up"}, {"lower landing"}}},
        {"corner_jump_cancel", {{{"case:finite", 0}, {"case:finite", 1}}, {"corner_jump_cancel"}, {}}},
        {"grind", {{{"case:finite", 1}}, {"grind"}, {}}}};
    for (const auto& entry : cases) {
        const std::string& name = entry.first;
        const Expected& expected = entry.second;
        SCOPED_TRACE(name);
        const Value data = test::stepping_fixture(name);
        const Scene scene = prepare_scene(key(data, "request"));
        const MovementCase kind = codec::from_value<MovementCase>(key(data, "case"), "case");
        const Program program = empty_program(to_value(scene.initial));
        // The case's choices with every query allowed except `rejected` (owner, role), and the queried labels.
        auto run = [&](const std::optional<std::pair<std::string, std::string>>& rejected) {
            InteractionGate gate(scene);
            std::vector<std::pair<std::string, std::string>> queried;
            gate.answer_query = [&](const GateLabel& label, bool) -> std::optional<ReachVerdict> {
                queried.emplace_back(label.owner, label.role);
                ReachVerdict out;
                out.ruled_out = rejected && rejected->first == label.owner && rejected->second == label.role;
                return out;
            };
            GenerationContext c = context(program, gate);
            c.cases = std::set<MovementCase>{kind};
            std::vector<MovementChoice> found;
            for (MovementChoice& choice :
                 generate_choices(name == "grind" ? MovementType::ceiling : MovementType::stepping, c))
                if (has_case(choice.profile, kind)) found.push_back(std::move(choice));
            return std::make_pair(found, queried);
        };
        const auto [found, queried] = run(std::nullopt);
        ASSERT_FALSE(found.empty());
        const CaseEvent& event = found.front().profile.case_events.back();
        for (const MovementChoice& choice : found) {
            const CaseEvent& e = choice.profile.case_events.back();
            Rows rows;
            for (const ConstraintRow& r : choice.profile.position_constraints)
                if (r.name && (*r.name == "case:region" || *r.name == "case:lower_landing" || *r.name == "case:finite"))
                    rows.insert({*r.name, *r.t1 - e.input});
            EXPECT_EQ(expected.rows, rows);
        }
        // Other generators' queries on the same faces (a higher top is also a landing) must not gate the case. Only the
        // case's own face pair counts: choices onto other faces are the child screen's to reject.
        auto on_event_faces = [&](const std::vector<MovementChoice>& choices) {
            return std::any_of(choices.begin(), choices.end(), [&](const MovementChoice& choice) {
                const CaseEvent& e = choice.profile.case_events.back();
                return e.face == event.face && e.lower_face == event.lower_face;
            });
        };
        std::set<std::string> gating, lower_gating;
        for (const auto& label : std::set<std::pair<std::string, std::string>>(queried.begin(), queried.end())) {
            const bool own = label.first == event.face, lower = label.first == event.lower_face;
            if ((own || lower) && !on_event_faces(run(label).first)) (own ? gating : lower_gating).insert(label.second);
        }
        EXPECT_EQ(expected.roles, gating);
        EXPECT_EQ(expected.lower_roles, lower_gating);
    }
}

TEST(GenerationReachTests, AGrindUnderASplitUndersideOffersEachRectangle) {
    // Two ceiling boxes make an L-shaped underside of two rectangles: each grind holds the player under one of them at
    // the grind's state, and every rectangle has its grinds.
    const Value solids = json("[[-3, 0, -3, 6, 1, 3], [0, 2.9, -2, 2, 4, 2], [2, 2.9, -2, 4, 4, 0]]");
    const Scene scene = scene_of(solids);
    GenerationContext c;
    c.program = std::make_shared<const Program>(scalar_program(rest_state()));
    c.state = ScalarState{true, 1., false, kRestCarry};
    c.scene = std::make_shared<const GenerationScene>(scene);
    c.any_start = true;
    c.launch = test::launch_at(scene);
    std::vector<const Face*> undersides;  // the ceiling's, not the floor's
    for (const Face* face : scene_geometry(scene).contact_faces(1, -1))
        if (face->plane > 1.) undersides.push_back(face);
    ASSERT_EQ(1u, undersides.size());
    const Face& underside = *undersides.front();
    ASSERT_EQ(2u, underside.regions.size());
    // A region's rows as (mode, cmp, rhs): x >= x0, x <= x1, z >= z0, z <= z1.
    auto bounds = [](double x0, double z0, double x1, double z1) {
        return std::set<Row>{{"X", "GE", x0}, {"X", "LE", x1}, {"Z", "GE", z0}, {"Z", "LE", z1}};
    };
    auto rows_of = [](const std::vector<ConstraintRow>& rows, std::int64_t state) {
        std::set<Row> out;
        for (const ConstraintRow& r : rows)
            if (r.name == std::string("case:finite") && r.t1 == state)
                out.insert({as_text(codec::encode(r.mode)), as_text(codec::encode(r.cmp)), r.rhs});
        return out;
    };
    std::set<std::set<Row>> each, held;
    for (const Region& r : underside.regions) each.insert(bounds(r[0], r[1], r[2], r[3]));
    for (const MovementChoice& choice : generate_choices(MovementType::ceiling, c)) {
        if (!has_case(choice.profile, MovementCase::grind)) continue;
        const std::set<Row> rows = rows_of(choice.profile.position_constraints, 1);
        EXPECT_EQ(1u, each.count(rows));
        held.insert(rows);
    }
    EXPECT_EQ(each, held);
}

TEST(GenerationReachTests, ASlabBoostOntoASplitTopOffersEachRectangleOnce) {
    // Two slab-high boxes make an L-shaped top of two rectangles. A slab boost's landing tick is its jump tick, where
    // the case's own rows hold it over the top: the landing and the position after are one interaction, split once by
    // the position after's rectangles. Each boost holds one rectangle there (the top's two whole arms, which overlap
    // where the arms meet), its landing contact adds no rows, and it still ends grounded on the top a tick later.
    const Value solids = json("[[-3, 0, -3, 6, 1, 3], [0, 1, -2, 2, 1.5, 2], [2, 1, -2, 4, 1.5, 0]]");
    const Scene scene = scene_of(solids);
    GenerationContext c;
    c.program = std::make_shared<const Program>(scalar_program(rest_state()));
    c.state = ScalarState{true, 1., false, kRestCarry};
    c.scene = std::make_shared<const GenerationScene>(scene);
    c.any_start = true;
    c.launch = test::launch_at(scene);
    const Face* top = nullptr;
    for (const Face* face : scene_geometry(scene).contact_faces(1, 1))
        if (face->plane == 1.5) top = face;
    ASSERT_NE(nullptr, top);
    ASSERT_EQ(2u, top->regions.size());
    std::set<std::set<Row>> each, held;
    for (const Region& r : top->regions)
        each.insert({{"X", "GE", r[0]}, {"X", "LE", r[2]}, {"Z", "GE", r[1]}, {"Z", "LE", r[3]}});
    for (const MovementChoice& choice : generate_choices(MovementType::stepping, c)) {
        if (!has_case(choice.profile, MovementCase::slab_boost)) continue;
        const Profile& p = choice.profile;
        EXPECT_EQ(2, p.duration);
        EXPECT_TRUE(p.grounded.back());
        EXPECT_EQ(top->name, choice.terminal_support.value_or(""));
        std::set<Row> rows;
        for (const ConstraintRow& r : p.position_constraints) {
            EXPECT_NE(std::optional<std::string>("contact:region"), r.name);
            if (r.t1 == 1 && r.name == std::string("case:region"))
                rows.insert({as_text(codec::encode(r.mode)), as_text(codec::encode(r.cmp)), r.rhs});
        }
        EXPECT_EQ(1u, each.count(rows));
        held.insert(rows);
        // The landing contact's rectangle is the position after's.
        ASSERT_EQ(1u, p.contact_events.size());
        EXPECT_FALSE(p.contact_events[0].regions);
        const std::optional<Region> r = contact_rectangle(p.position_constraints, p.case_events, p.contact_events[0]);
        ASSERT_TRUE(r);
        EXPECT_EQ(rows, (std::set<Row>{{"X", "GE", (*r)[0]}, {"X", "LE", (*r)[2]}, {"Z", "GE", (*r)[1]},
                                       {"Z", "LE", (*r)[3]}}));
    }
    EXPECT_EQ(each, held);
}

TEST(GenerationReachTests, LandingsAndCeilingsCheckEachRectangle) {
    // A landing and a ceiling hit query their face under their own role; ruling that role out drops them.
    struct Generator {
        const char* fixture;
        MovementType type;
        const char* role;
        ContactRole contact;
    };
    for (const Generator& g : {Generator{"blip", MovementType::normal, "landing", ContactRole::landing},
                               Generator{"grind", MovementType::ceiling, "ceiling", ContactRole::ceiling}}) {
        const char* name = g.fixture;
        const char* role = g.role;
        const MovementType type = g.type;
        const ContactRole contact = g.contact;
        SCOPED_TRACE(name);
        const Scene scene = prepare_scene(key(test::stepping_fixture(name), "request"));
        const Program program = empty_program(to_value(scene.initial));
        // The faces this generator's choices contact in `contact`'s role, with `rejected` ruled out, and the labels.
        auto run = [&](const std::optional<std::pair<std::string, std::string>>& rejected) {
            InteractionGate gate(scene);
            std::set<std::pair<std::string, std::string>> queried;
            gate.answer_query = [&](const GateLabel& label, bool) -> std::optional<ReachVerdict> {
                queried.emplace(label.owner, label.role);
                ReachVerdict out;
                out.ruled_out = rejected && rejected->first == label.owner && rejected->second == label.role;
                return out;
            };
            std::set<std::string> faces;
            for (const MovementChoice& choice : generate_choices(type, context(program, gate)))
                for (const ContactEvent& e : choice.profile.contact_events)
                    if (e.role == contact && e.face) faces.insert(*e.face);
            return std::make_pair(faces, queried);
        };
        const auto [faces, queried] = run(std::nullopt);
        ASSERT_FALSE(faces.empty());
        for (const std::string& face : faces) {
            EXPECT_TRUE(queried.count({face, role})) << face;
            EXPECT_FALSE(run(std::pair<std::string, std::string>{face, role}).first.count(face)) << face;
        }
    }
}

TEST(GenerationReachTests, EachSteppingCaseDropsOnlyDuplicatesAndOptionsTheScreenRejects) {
    // From each fixture's start, a real gate offers a subset of the options offered with no gate (each lower rectangle
    // its own option), and the program check rejects every option it drops but duplicates: those a kept option that
    // differs in rectangles alone allows every path in reach of. Any other drop is a flight case whose lower landing is
    // out of reach at its tick, or an option whose own rows (or corner crossing) miss the reach: the sides and corners
    // the player starts on the far side of, or whose states cannot all be reached together (rows_together: a blip-up's
    // or corner blip-up's position after out of reach of where its lower landing's rows hold the player).
    std::set<std::string> own_drops, duplicates;
    for (const std::string name : {"normal_step", "slab_boost", "blip", "blip_up", "corner_blip", "corner_blip_up",
                                   "corner_jump_cancel", "grind"}) {
        SCOPED_TRACE(name);
        const Value data = test::stepping_fixture(name);
        Value raw = key(data, "request");
        // From rest the faces behind the player are in reach too, which leaves these cases' own checks a drop.
        if (name == "blip_up" || name == "corner_blip" || name == "corner_blip_up")
            raw = test::replaced(raw, {"initial", "velocity"}, json("[0, -0.0784000015258789, 0]"));
        const Scene scene = prepare_scene(raw);
        const MovementCase kind = codec::from_value<MovementCase>(key(data, "case"), "case");
        const Program program = empty_program(to_value(scene.initial));
        const MovementType type = name == "grind" ? MovementType::ceiling : MovementType::stepping;
        // Each option of the case, by its rows.
        auto options = [&](const GenerationContext& c) {
            std::map<std::string, MovementChoice> out;
            for (MovementChoice& choice : generate_choices(type, c))
                if (has_case(choice.profile, kind))
                    out.emplace(canonical_json(to_value(choice.profile.position_constraints)), std::move(choice));
            return out;
        };
        InteractionGate gate(scene);
        GenerationContext gated = context(program, gate);
        gated.cases = std::set<MovementCase>{kind};
        GenerationContext ungated = gated;
        ungated.gate = nullptr;
        ungated.scene = std::make_shared<const GenerationScene>(scene);
        ungated.any_start = true;
        const auto all = options(ungated);
        const auto kept = options(gated);
        ASSERT_FALSE(kept.empty());
        for (const auto& [rows, choice] : kept) EXPECT_TRUE(all.count(rows));
        for (const auto& [rows, choice] : all) {
            if (kept.count(rows)) continue;
            const CaseEvent& e = choice.profile.case_events.back();
            SCOPED_TRACE("dropped at input " + std::to_string(e.input));
            std::optional<Program> child = append_choice(program, choice);
            ASSERT_TRUE(child.has_value());
            // A drop the program check would pass is a duplicate: a kept option on other rectangles allows its every path.
            if (!gate.check_program(std::make_shared<const Program>(std::move(*child))).has_value()) {
                bool allowed = false;
                for (const auto& [_, other] : kept)
                    allowed = allowed || test::allowed_by(gated, kind != MovementCase::normal_step, choice, other);
                EXPECT_TRUE(allowed);
                duplicates.insert(name);
                continue;
            }
            bool explained = false, own_drop = false;
            for (const GateExclusion& x : gate.exclusions) {
                // The lower face out of reach at the landing, or the walk-off check under the same label (at the
                // program's end) finding no way off the support.
                const bool lower = x.owner == e.lower_face && x.role == std::string("lower landing") &&
                                   (x.input == e.input || x.input == program.profile.duration);
                const bool own = x.owner == e.face && x.role == codec::enum_name(kind) &&
                                 (x.input == e.input || x.input == e.input + 1);
                explained = explained || lower || own;
                own_drop = own_drop || own;
            }
            // Or rows that bound no region at a state (a corner's entry off its lower rectangle): rows_reachable drops
            // those without asking the gate.
            for (std::int64_t s = 0; s <= choice.profile.duration && !explained; ++s) {
                const Region r = rows_region(tick_rows(choice.profile.position_constraints, s));
                if (r[0] > r[2] || r[1] > r[3]) explained = own_drop = true;
            }
            EXPECT_TRUE(explained);
            if (own_drop) own_drops.insert(name);
        }
    }
    EXPECT_EQ((std::set<std::string>{"blip", "blip_up", "corner_blip", "corner_blip_up", "corner_jump_cancel", "grind",
                                     "normal_step", "slab_boost"}),
              own_drops);
    // The flight cases with a side, over lower faces that are rings of overlapping rectangles.
    EXPECT_EQ((std::set<std::string>{"blip", "blip_up"}), duplicates);
}

TEST(GenerationReachTests, ACornerWhoseCrossingIsOutOfReachIsDropped) {
    // The corner_jump_cancel fixture started at x -3.5, z -3.25: a corner blip onto `obstacle` landing at 11 that
    // enters across its -x edge and leaves past its -z edge. Each tick's rows reach (straight +z at 11, straight +x at
    // 12), but the crossing between them is the face's corner, beyond the travel distance by then.
    Scene scene = prepare_scene(key(test::stepping_fixture("corner_jump_cancel"), "request"));
    scene.initial.position[0] -= 4.;
    scene.initial.position[2] -= 3.75;
    const Program program = empty_program(to_value(scene.initial));
    InteractionGate gate(scene);
    GenerationContext gated = context(program, gate);
    gated.cases = std::set<MovementCase>{MovementCase::corner_blip};
    GenerationContext ungated = gated;
    ungated.gate = nullptr;
    ungated.scene = std::make_shared<const GenerationScene>(scene);
    ungated.any_start = true;
    auto crosses = [](const MovementChoice& choice) {
        const CaseEvent& e = choice.profile.case_events.back();
        bool enters = false, leaves = false;
        for (const ConstraintRow& r : choice.profile.position_constraints) {
            enters = enters || (r.name == std::string("case:cross_x") && r.cmp == Comparison::greater_equal);
            leaves = leaves || (r.name == std::string("case:outside") && r.mode == ConstraintMode::z &&
                                r.cmp == Comparison::less_equal && r.t1 == e.input + 1);
        }
        return e.face == std::string("obstacle") && e.input == 11 && enters && leaves;
    };
    std::size_t found = 0;  // such options whose rows reach: only the crossing check drops them
    for (const MovementChoice& choice : generate_choices(MovementType::stepping, ungated)) {
        const bool jumping = !choice.profile.jump.empty() && choice.profile.jump.front();
        const GateLabel label{"obstacle", "corner_blip"};
        if (!crosses(choice) || !rows_reachable(gated, choice.profile.position_constraints, jumping, label)) continue;
        ++found;
        EXPECT_FALSE(corner_crossing_reachable(gated, choice.profile.position_constraints, 11, jumping, label));
    }
    EXPECT_GT(found, 0u);
    for (const MovementChoice& choice : generate_choices(MovementType::stepping, gated)) EXPECT_FALSE(crosses(choice));
}

TEST(GenerationReachTests, AFlightCaseKeepsTheLowerRectanglesItsSideMeets) {
    // `front`, `band` and `back` make one top at 1, U-shaped around `higher` (top 1.5, player space x -.3..2.3,
    // z -2.3..2.3): its largest rectangles are `left` in front of its -x side, `bottom` across its -z side (the whole
    // width, overlapping both arms) and `right` past its +x side. A program holds one lower rectangle. A rectangle
    // meets a side's outside row when it holds a point there, its edge included. From the start on bottom a blip can land
    // on the rectangles its side meets: by -x left and bottom, by +x bottom and right, by -z all three, by +z none, so it
    // isn't generated. Off a side one rectangle holds everything the others do there (left by -x, right by +x, bottom by
    // -z), so it alone is a program (duplicate_moves). A corner blip enters along an X side, within its run: by -x on
    // left only, by +x on right only.
    // With no gate (no reach) every side lands on each rectangle its rows hold with, the transfer table's combinations:
    // every gated landing and more, each of them holding.
    const Scene scene = prepare_scene(json(R"({"version": 1, "sceneModel": "collision_boxes",
        "geometryBounds": [-10, -8, -10, 20, 12, 10],
        "initial": {"position": [1, 1, -3.3], "velocity": [0, -0.0784000015258789, 0], "yaw": 0},
        "startBlock": "band", "goalBlock": "goal", "maxWallHits": 0, "maxContactCombinations": 0,
        "blocks": [{"id": "front", "boxes": [[-3, 0, -4, 0, 1, 2]]}, {"id": "band", "boxes": [[0, 0, -4, 2, 1, -2]]},
                   {"id": "back", "boxes": [[2, 0, -4, 5, 1, 2]]}, {"id": "higher", "boxes": [[0, 0, -2, 2, 1.5, 2]]},
                   {"id": "goal", "boxes": [[8, -1, -1, 9, 0, 1]]}]})"));
    const Face& lower = scene_geometry(scene).block_top("front");
    ASSERT_EQ(lower.name, scene_geometry(scene).block_top("back").name);
    ASSERT_EQ(3u, lower.regions.size());
    const Region &left = lower.regions[0], &bottom = lower.regions[1], &right = lower.regions[2];
    ASSERT_TRUE(left[0] == bottom[0] && bottom[2] == right[2] && left[2] < right[0] && bottom[3] < -2.3);
    // The rows bounding a rectangle.
    auto bounds = [](const Region& r) {
        return std::set<Row>{{"X", "GE", r[0]}, {"X", "LE", r[2]}, {"Z", "GE", r[1]}, {"Z", "LE", r[3]}};
    };
    const Program program = empty_program(to_value(scene.initial));
    // Each option's side (the mode and comparison of its row outside the side it lands by) and its lower landing's
    // rows: one lower rectangle per program.
    using Lands = std::set<std::tuple<std::string, std::string, std::set<Row>>>;
    auto lands = [&](const GenerationContext& c, MovementCase kind, const char* outside) {
        Lands out;
        for (const MovementChoice& choice : generate_choices(MovementType::stepping, c)) {
            if (!has_case(choice.profile, kind) || choice.profile.case_events.back().lower_face != lower.name) continue;
            EXPECT_TRUE(rows_bound_regions(choice.profile.position_constraints));
            const std::int64_t landing = choice.profile.case_events.back().input;
            std::string mode, cmp;
            std::set<Row> rows;
            for (const ConstraintRow& r : choice.profile.position_constraints) {
                const std::string m = as_text(codec::encode(r.mode)), k = as_text(codec::encode(r.cmp));
                if (r.name == std::string(outside) && r.t1 == landing && (kind == MovementCase::blip || m == "X"))
                    mode = m, cmp = k;
                if (r.name == std::string(kLandingRows)) rows.insert({m, k, r.rhs});
            }
            out.insert({mode, cmp, rows});
        }
        return out;
    };
    // Each side on each of `rectangles`.
    auto on = [&](const std::vector<std::pair<std::string, std::string>>& sides, const std::vector<Region>& rectangles) {
        Lands out;
        for (const auto& [mode, cmp] : sides)
            for (const Region& r : rectangles) out.insert({mode, cmp, bounds(r)});
        return out;
    };
    auto joined = [](Lands a, const Lands& b) {
        a.insert(b.begin(), b.end());
        return a;
    };
    InteractionGate gate(scene);
    GenerationContext gated = context(program, gate);
    GenerationContext ungated = gated;
    ungated.gate = nullptr;
    ungated.scene = std::make_shared<const GenerationScene>(scene);
    ungated.any_start = true;
    gated.cases = ungated.cases = std::set<MovementCase>{MovementCase::blip};
    const std::vector<Region> all{left, bottom, right};
    auto within = [](const Lands& part, const Lands& whole) {
        return std::includes(whole.begin(), whole.end(), part.begin(), part.end());
    };
    const Lands blips = lands(gated, MovementCase::blip, "blip:wall_avoid");
    EXPECT_EQ(joined(joined(on({{"X", "LE"}}, {left}), on({{"X", "GE"}}, {right})), on({{"Z", "LE"}}, {bottom})),
              blips);
    const Lands every = lands(ungated, MovementCase::blip, "blip:wall_avoid");
    EXPECT_TRUE(within(blips, every));
    EXPECT_TRUE(within(joined(joined(on({{"X", "LE"}}, {left, bottom}), on({{"X", "GE"}}, {bottom, right})),
                              on({{"Z", "LE"}}, all)),
                       every));
    gated.cases = ungated.cases = std::set<MovementCase>{MovementCase::corner_blip};
    const Lands corners = lands(gated, MovementCase::corner_blip, "case:outside");
    EXPECT_EQ(joined(on({{"X", "LE"}}, {left}), on({{"X", "GE"}}, {right})), corners);
    EXPECT_TRUE(within(corners, lands(ungated, MovementCase::corner_blip, "case:outside")));
}

TEST(GenerationReachTests, AFlightCaseEntersALNotchByTheRectangleItBorders) {
    // An L-shaped higher top (`goal` and `arm`, one block per box): a blip off the floor at 1 onto it at 1.5, and a
    // blip-up from a fall onto the floor at .25 beside a thin L at .375. Each side is a way off the L sharing an edge
    // with the rectangle the case enters (no gate): the notch is one way of two rows, and a way and a rectangle that
    // share no edge are no entry.
    auto scene_with = [](const std::string& initial, const std::string& blocks) {
        return prepare_scene(json(R"({"version": 1, "sceneModel": "collision_boxes",
            "geometryBounds": [-10, -8, -10, 20, 12, 10],
            "initial": {"position": )" + initial + R"(, "velocity": [0.25, -0.0784000015258789, 0], "yaw": -90},
            "startBlock": "start", "goalBlock": "goal", "maxWallHits": 0, "maxContactCombinations": 0,
            "blocks": )" + blocks + "}"));
    };
    auto entries = [](const Scene& scene, MovementCase kind, const std::string& entry) {
        GenerationContext c = ungated_context(empty_program(to_value(scene.initial)), scene);
        c.cases = std::set<MovementCase>{kind};
        return entries_by_rectangle(generate_choices(MovementType::stepping, c), kind, entry, "case:region");
    };
    // Rectangles x 2.7..x1 by z -2.3..2.3 and x 2.7..x2 by z -2.3..0.3; notch x >= x1, z >= .3.
    auto l_entries = [](double x1, double x2) {
        const double in = round6(x1 + .0001);
        return Entries{{rectangle_bounds(2.7001, -2.2999, round6(x1 - .0001), 2.2999),
                        {{{"X", "LE", 2.6999}}, {{"Z", "LE", -2.3001}}, {{"Z", "GE", 2.3001}},
                         {{"X", "GE", in}, {"Z", "GE", .3001}}}},
                       {rectangle_bounds(2.7001, -2.2999, round6(x2 - .0001), .2999),
                        {{{"X", "LE", 2.6999}}, {{"Z", "LE", -2.3001}}, {{"X", "GE", round6(x2 + .0001)}},
                         {{"X", "GE", in}, {"Z", "GE", .3001}}}}};
    };
    const Scene blip = scene_with("[0.5, 1, 0.5]", R"([{"id": "start", "boxes": [[-4, 0, -3, 7, 1, 3]]},
        {"id": "goal", "boxes": [[3, 1, -2, 5, 1.5, 0]]}, {"id": "arm", "boxes": [[3, 1, 0, 4, 1.5, 2]]}])");
    EXPECT_EQ(l_entries(4.3, 5.3), entries(blip, MovementCase::blip, "blip:wall_avoid"));
    const Scene blip_up = scene_with("[0.5, 2, 0.5]", R"([{"id": "start", "boxes": [[-2, 1, -1, 1, 2, 1]]},
        {"id": "goal", "boxes": [[-4, 0, -3, 7, 0.25, 3]]}, {"id": "higher", "boxes": [[3, 0.25, -2, 4, 0.375, 0]]},
        {"id": "arm", "boxes": [[3, 0.25, 0, 3.5, 0.375, 2]]}])");
    EXPECT_EQ(l_entries(3.8, 4.3), entries(blip_up, MovementCase::blip_up, "blip_up:outside"));
}

// Start (top 1, player space x -2.3..1.3, z -2.3..2.3), with slab half a block higher across its +x side and the
// player at (.6, z); `ledge` (none: nothing below) a top at start's height past slab's Z- edge. A pit's floor (top -4)
// lies far below everything, so a cancel past a corner still has a landing to end its transfer on (a start with no
// landing is no transfer).
Scene corner_scene(double z, const std::string& ledge = "") {
    return prepare_scene(json(R"({"version": 1, "sceneModel": "collision_boxes", "geometryBounds": [-10, -8, -10, 20, 12, 10],
        "initial": {"position": [0.6, 1, )" + std::to_string(z) + R"(], "velocity": [0, -0.0784000015258789, 0], "yaw": -90},
        "startBlock": "start", "goalBlock": "goal", "maxWallHits": 0, "maxContactCombinations": 0,
        "blocks": [{"id": "start", "boxes": [[-2, 0, -2, 1, 1, 2]]}, {"id": "slab", "boxes": [[1, 0, -2, 2, 1.5, 2]]},
                   {"id": "goal", "boxes": [[4, 1, -1, 5, 2, 1]]}, {"id": "pit", "boxes": [[-8, -5, -8, 8, -4, 8]]})" +
                         ledge + "]}"));
}

// The gated corner jump cancels from the scene's start, and whether each passes slab's Z- edge on its jump tick.
std::vector<std::pair<MovementChoice, bool>> gated_cancels(const Scene& scene, InteractionGate& gate) {
    GenerationContext c = context(empty_program(to_value(scene.initial)), gate);
    c.cases = std::set<MovementCase>{MovementCase::corner_jump_cancel};
    std::vector<std::pair<MovementChoice, bool>> out;
    for (MovementChoice& choice : generate_choices(MovementType::stepping, c)) {
        if (!has_case(choice.profile, MovementCase::corner_jump_cancel)) continue;
        bool z_minus = false;
        for (const ConstraintRow& r : choice.profile.position_constraints)
            z_minus = z_minus || (r.name == std::string("case:outside") && r.mode == ConstraintMode::z &&
                                  r.cmp == Comparison::less_equal && r.t1 == 1);
        out.emplace_back(std::move(choice), z_minus);
    }
    return out;
}

TEST(GenerationReachTests, ACornerJumpCancelNeedsNothingBelowItsJumpTick) {
    // Nothing lies below past slab's corners but the pit far below (Real11's corner take-offs): from z -2.1 the cancel
    // past the Z- edge is built whole, landing later, and none returns to start in two inputs: its rows put the jump
    // tick past the corner, off start's rectangle. From z 1.9 that jump tick is beyond reach, so only the corner's own
    // reach check drops it.
    const Scene near = corner_scene(-2.1);
    InteractionGate gate(near);
    std::size_t past = 0;
    for (const auto& [choice, z_minus] : gated_cancels(near, gate)) {
        EXPECT_TRUE(choice.profile.grounded.back());
        if (!z_minus) continue;
        ++past;
        EXPECT_LT(2, choice.profile.duration);
    }
    EXPECT_GT(past, 0u);
    const Scene far = corner_scene(1.9);
    InteractionGate far_gate(far);
    for (const auto& [choice, z_minus] : gated_cancels(far, far_gate)) EXPECT_FALSE(z_minus);
}

TEST(GenerationReachTests, ACornerJumpCancelLandsPastTheCornerOnItsJumpTick) {
    // `ledge` continues start's face past slab's Z- edge (one merged face): the gated cancel's jump tick is over it, so
    // its whole move lands with the jump tick as its landing tick, two inputs in all.
    const Scene scene = corner_scene(-2.1, R"(, {"id": "ledge", "boxes": [[0, 0, -4, 2, 1, -2]]})");
    InteractionGate gate(scene);
    std::size_t landed = 0;
    for (const auto& [choice, z_minus] : gated_cancels(scene, gate))
        if (z_minus && choice.profile.grounded.back() && choice.terminal_support &&
            choice.terminal_support->find("ledge") != std::string::npos && choice.profile.duration == 2)
            ++landed;
    EXPECT_GT(landed, 0u);
}

TEST(GenerationReachTests, RowsReachableChecksEachStateItConstrains) {
    const Scene scene = prepare_scene(key(test::stepping_fixture("normal_step"), "request"));
    const Program program = empty_program(to_value(scene.initial));
    auto row = [](ConstraintMode mode, double rhs, std::int64_t t1) {
        return ConstraintRow{Comparison::greater_equal, mode, "test", rhs, t1};
    };
    const GateLabel label{"face", "role"};
    {  // One query per state the horizontal single-state rows constrain; a ruled-out label fails; no gate passes.
        InteractionGate gate(scene);
        std::int64_t calls = 0;
        bool reject = false;
        gate.answer_query = [&](const GateLabel&, bool) -> std::optional<ReachVerdict> {
            ++calls;
            ReachVerdict out;
            out.ruled_out = reject;
            return out;
        };
        const GenerationContext c = context(program, gate);
        EXPECT_TRUE(rows_reachable(c, {row(ConstraintMode::x, 0., 0), row(ConstraintMode::z, 0., 1)}, false, label));
        EXPECT_EQ(2, calls);
        calls = 0;
        EXPECT_TRUE(rows_reachable(c, {row(ConstraintMode::x, 0., 1), row(ConstraintMode::z, 0., 1)}, false, label));
        EXPECT_EQ(1, calls);
        calls = 0;
        ConstraintRow span = row(ConstraintMode::x, 0., 1);
        span.t2 = 2;
        EXPECT_TRUE(rows_reachable(c, {row(ConstraintMode::y, 0., 1), span}, false, label));
        EXPECT_EQ(0, calls);
        // Rows that bound no region at a state cannot all hold, whatever the gate answers.
        ConstraintRow below = row(ConstraintMode::x, 0., 1);
        below.cmp = Comparison::less_equal;
        EXPECT_FALSE(rows_reachable(c, {row(ConstraintMode::x, 1., 1), below}, false, label));
        EXPECT_EQ(0, calls);
        reject = true;
        EXPECT_FALSE(rows_reachable(c, {row(ConstraintMode::x, 0., 1)}, false, label));
        GenerationContext ungated = c;
        ungated.gate = nullptr;
        EXPECT_TRUE(rows_reachable(ungated, {row(ConstraintMode::x, 0., 1)}, false, label));
    }
    {  // Rows far past the start at state 1, open on three sides: ruled out, the recorded box closed by the reach there.
        InteractionGate gate(scene);
        const GenerationContext c = context(program, gate);
        const double x0 = num(items(key(to_value(scene.initial), "position")).at(0)) + 100.;
        EXPECT_FALSE(rows_reachable(c, {row(ConstraintMode::x, x0, 1)}, false, label));
        const std::optional<SpaceBox> reach = approach_state(c, 1, false);
        ASSERT_TRUE(reach.has_value());
        ASSERT_FALSE(gate.exclusions.empty());
        EXPECT_EQ((Region{x0, reach->z[0], reach->x[1], reach->z[1]}), gate.exclusions.back().horizontal);
    }
    {  // A two-input move's rows within their reach alone, the far +x end at state 1 and the far -x end at state 2: one
       // input cannot move back across, so the built move is ruled out, logged at state 2 like a query, its box closed
       // by the reach there.
        InteractionGate gate(scene);
        const GenerationContext c = context(program, gate);
        const std::optional<SpaceBox> one = approach_state(c, 1, false), two = approach_state(c, 2, false);
        ASSERT_TRUE(one && two);
        ConstraintRow back = row(ConstraintMode::x, two->x[0] + 1e-3, 2);
        back.cmp = Comparison::less_equal;
        const std::vector<ConstraintRow> rows{row(ConstraintMode::x, one->x[1] - 1e-3, 1), back};
        EXPECT_TRUE(rows_reachable(c, rows, false, label));
        EXPECT_TRUE(gate.exclusions.empty());
        auto move = [&](std::vector<ConstraintRow> constraints) {
            ChoiceParts parts;
            parts.constraints = std::move(constraints);
            std::optional<MovementChoice> choice = event_choice(c, MovementType::normal, c.state, 2, false, parts);
            if (!choice) throw std::logic_error("no two-input move");
            return *choice;
        };
        EXPECT_TRUE(choice_reachable(c, move({rows[0]}), false, label));
        EXPECT_FALSE(choice_reachable(c, move(rows), false, label));
        ASSERT_EQ(1u, gate.exclusions.size());
        const GateExclusion& x = gate.exclusions.back();
        EXPECT_EQ("face", x.owner);
        EXPECT_EQ("role", x.role);
        EXPECT_EQ(2, x.input);
        EXPECT_EQ(ProofReason::interval_reach_contradiction, x.proof.reason);
        EXPECT_EQ((Region{two->x[0], two->z[0], two->x[0] + 1e-3, two->z[1]}), x.horizontal);
    }
}

// A stepping case's position after as generation judges it: each rectangle of its top or underside that reaches
// (after_rectangle), with its verdict and measures; a corner's one empty choice (corner_after judges it from its rows).
std::vector<TopChoice> after_choices(const GenerationContext& c, const CaseEvent& event, bool jumping) {
    const Stepping s = stepping(event);
    if (s.after == After::corner) return {TopChoice{}};
    std::vector<TopChoice> out;
    for (const Region& r : context_geometry(c).face(*s.face).regions)
        if (const std::optional<ReachedOption> part = after_rectangle(c, event, r, jumping))
            out.push_back({with_part(rectangle_rows(r, s.state, region_rows(s.after)), RowPart::variant),
                           part->backward, part->measures});
    return out;
}

// An ordinary decision at (at, at) whose guide allows only +x and +z moves, R1 on, aiming at a target at (target,
// target): far past every face (+x, +z), beside the target, R1 fires on every region a move ends in; far before them
// it does not, and only entries across +x and +z sides are backward, unless the target is even farther back (R1 then
// fires).
Forward judging_forward(double at, double target = 1000.) {
    Forward f{{at, at}, leg_class(1., 1.).allowed};
    f.target = {NumBox{target, 0., target, target + 1., 1., target + 1.}};
    f.rules = BackwardRules{RuleMode::on, RuleMode::off, .01, std::nullopt};
    return f;
}

// The case's choices from a stepping fixture's start at an ordinary decision at (at, at).
std::vector<MovementChoice> judged_choices(const Scene& scene, MovementType type, std::optional<MovementCase> kind,
                                           double at, double target = 1000.) {
    InteractionGate gate(scene);
    GenerationContext c = context(empty_program(to_value(scene.initial)), gate);
    if (kind) c.cases = std::set<MovementCase>{*kind};
    c.forward = judging_forward(at, target);
    c.decision_point = std::vector<double>{at, at};
    std::vector<MovementChoice> out;
    for (MovementChoice& choice : generate_choices(type, c))
        if (!kind || has_case(choice.profile, *kind)) out.push_back(std::move(choice));
    return out;
}

TEST(BackwardJudgeTests, EachSteppingCaseIsJudgedOnItsPositionAfter) {
    // R1 (O10) judges every case's position after, a corner's included; the side rule (O12) reads every case's entered
    // side (a corner's X side).
    const std::set<std::string> tops{"normal_step", "slab_boost", "blip", "blip_up", "grind"};
    for (const std::string name : {"normal_step", "slab_boost", "blip", "blip_up", "corner_blip", "corner_blip_up",
                                   "corner_jump_cancel", "grind"}) {
        SCOPED_TRACE(name);
        const Scene scene = prepare_scene(key(test::stepping_fixture(name), "request"));
        const MovementCase kind = codec::from_value<MovementCase>(key(test::stepping_fixture(name), "case"), "case");
        const MovementType type = name == "grind" ? MovementType::ceiling : MovementType::stepping;
        const std::vector<MovementChoice> past = judged_choices(scene, type, kind, 1000.);
        const std::vector<MovementChoice> before = judged_choices(scene, type, kind, -1000.);
        const std::vector<MovementChoice> away = judged_choices(scene, type, kind, -1000., -2000.);
        ASSERT_FALSE(past.empty());
        ASSERT_FALSE(before.empty());
        ASSERT_FALSE(away.empty());
        // Far past, beside the target: R1 fires on every case's position after.
        for (const MovementChoice& choice : past) {
            EXPECT_FALSE(choice.backward.empty());
            ASSERT_TRUE(choice.backward_verdict.has_value());
            EXPECT_EQ(BackwardReason::closer, choice.backward_verdict->reason);
        }
        // Far before, with the target farther back still: R1 fires on every position after, before any entry.
        for (const MovementChoice& choice : away) {
            ASSERT_TRUE(choice.backward_verdict.has_value());
            EXPECT_EQ(BackwardReason::closer, choice.backward_verdict->reason);
        }
        {  // The position after alone: a top's or underside's is judged; a corner's is one empty choice, judged with
           // its own rows by corner_after.
            InteractionGate gate(scene);
            GenerationContext c = context(empty_program(to_value(scene.initial)), gate);
            c.forward = judging_forward(1000.);
            const CaseEvent& event = past.front().profile.case_events.back();
            // Asked on the approach the case came from, as generation asks it.
            const bool jumping = name == "corner_jump_cancel" || past.front().profile.jump.at(0);
            std::size_t n = 0;
            for (const TopChoice& top : after_choices(c, event, jumping)) {
                ++n;
                EXPECT_EQ(tops.count(name) > 0, top.backward.has_value());
                EXPECT_EQ(tops.count(name) > 0, !top.measures.empty());
                if (!tops.count(name)) EXPECT_TRUE(top.rows.empty());
            }
            EXPECT_GT(n, 0u);
            if (!tops.count(name)) {
                const TopChoice corner = corner_after(c, event, past.front().profile.position_constraints, jumping);
                ASSERT_TRUE(corner.backward.has_value());
                EXPECT_EQ(BackwardReason::closer, corner.backward->reason);
                EXPECT_EQ(1u, corner.measures.size());
            }
        }
        // Far before: R1 does not fire. The decision point faces every face's -x and -z sides,
        // so an entry across a +x or +z side (its outside row GE) is backward for every case, and the other sides are
        // forward: tagged so when their move has several, never held.
        for (const MovementChoice& choice : before) {
            EXPECT_FALSE(choice.backward.empty());
            const CaseEvent& e = choice.profile.case_events.back();
            bool plus = false;
            for (const ConstraintRow& r : choice.profile.position_constraints)
                if (r.name && *r.t1 == e.input &&
                    (*r.name == "case:outside" || *r.name == "blip_up:outside" || *r.name == "grind:outside" ||
                     *r.name == "blip:wall_avoid"))
                    plus = plus || r.cmp == Comparison::greater_equal;
            EXPECT_EQ(plus, choice.backward_verdict.has_value());
            if (choice.backward_verdict) {
                EXPECT_EQ(BackwardReason::side_behind, choice.backward_verdict->reason);
                EXPECT_FALSE(choice.side_variant.has_value());
            }
            if (choice.side_variant) EXPECT_TRUE(choice.side_variant->forward);
        }
    }
}

TEST(BackwardJudgeTests, LandingsAndCeilingHitsCarryR1) {
    // Landings and ceiling hits carry R1's measures, and R1 fires on them with the target farther back than the
    // decision point, or beside it far past their faces.
    const Scene landing = prepare_scene(key(test::stepping_fixture("blip"), "request"));
    // A ceiling 0.8 above the feet over the floor (no gate): a jump hits it.
    const Scene ceiling = scene_of(json("[[-4, 0, -4, 4, 1, 4], [-1, 3.6, -1, 1, 4.6, 1]]"));
    auto hits = [&](double at, double target = 1000.) {
        GenerationContext c;
        c.program = std::make_shared<const Program>(scalar_program(rest_state()));
        c.state = ScalarState{true, 1., false, kRestCarry};
        c.scene = std::make_shared<const GenerationScene>(ceiling);
        c.any_start = true;
        c.launch = test::launch_at(ceiling);
        c.forward = judging_forward(at, target);
        std::vector<MovementChoice> out;
        for (MovementChoice& choice : generate_choices(MovementType::ceiling, c))
            if (!has_case(choice.profile, MovementCase::grind)) out.push_back(std::move(choice));
        return out;
    };
    // A landing back on the launch face (the start's) is a hop, which the landing rules never judge.
    const std::string launch = scene_geometry(landing).start_face(landing).name;
    auto away = [&](std::vector<MovementChoice> all) {
        all.erase(std::remove_if(all.begin(), all.end(),
                                 [&](const MovementChoice& c) { return c.terminal_support == launch; }),
                  all.end());
        return all;
    };
    const std::vector<MovementChoice> landings =
        away(judged_choices(landing, MovementType::normal, std::nullopt, -1000.));
    ASSERT_FALSE(landings.empty());
    ASSERT_FALSE(hits(-1000.).empty());
    for (const MovementChoice& choice : landings) EXPECT_FALSE(choice.backward.empty());
    for (const MovementChoice& choice : hits(-1000.)) {
        EXPECT_FALSE(choice.backward.empty());
        EXPECT_FALSE(choice.backward_verdict.has_value());
    }
    for (const MovementChoice& choice : hits(-1000., -2000.)) {
        ASSERT_TRUE(choice.backward_verdict.has_value());
        EXPECT_EQ(BackwardReason::closer, choice.backward_verdict->reason);
    }
    std::vector<MovementChoice> past = away(judged_choices(landing, MovementType::normal, std::nullopt, 1000.));
    for (MovementChoice& choice : hits(1000.)) past.push_back(std::move(choice));
    ASSERT_FALSE(past.empty());
    for (const MovementChoice& choice : past) {
        ASSERT_TRUE(choice.backward_verdict.has_value());
        EXPECT_EQ(BackwardReason::closer, choice.backward_verdict->reason);
    }
}

TEST(BackwardJudgeTests, R1SkipsTheAnchorAndTheLaunchFaceAndAnUnboundedCorner) {
    // A stepping top that is the decision's anchor or the launch face carries no R1 measures and no R1 verdict; a
    // corner's position after is not judged without a known reach (no gate).
    const Scene scene = prepare_scene(key(test::stepping_fixture("normal_step"), "request"));
    const std::vector<MovementChoice> choices =
        judged_choices(scene, MovementType::stepping, MovementCase::normal_step, -1000., -2000.);
    ASSERT_FALSE(choices.empty());
    const CaseEvent& event = choices.front().profile.case_events.back();
    for (const bool anchor : {true, false}) {
        SCOPED_TRACE(anchor ? "anchor" : "launch face");
        InteractionGate gate(scene);
        GenerationContext c = context(empty_program(to_value(scene.initial)), gate);
        c.forward = judging_forward(-1000., -2000.);
        if (anchor) c.forward->target_face = event.face.value();
        else c.launch = gate.geometry().launch_on(event.face.value());
        const std::vector<TopChoice> tops = after_choices(c, event, false);
        ASSERT_FALSE(tops.empty());
        for (const TopChoice& top : tops) {
            EXPECT_TRUE(top.measures.empty());
            EXPECT_FALSE(top.backward.has_value());
        }
    }
    const Value data = test::stepping_fixture("corner_jump_cancel");
    const Scene corner_scene = prepare_scene(key(data, "request"));
    const std::vector<MovementChoice> corners =
        judged_choices(corner_scene, MovementType::stepping, MovementCase::corner_jump_cancel, 1000.);
    ASSERT_FALSE(corners.empty());
    GenerationContext ungated = ungated_context(empty_program(to_value(corner_scene.initial)), corner_scene);
    ungated.forward = judging_forward(1000.);
    const TopChoice unbounded = corner_after(ungated, corners.front().profile.case_events.back(),
                                             corners.front().profile.position_constraints, true);
    EXPECT_FALSE(unbounded.backward.has_value());
    EXPECT_TRUE(unbounded.measures.empty());
}

// The stepping choices of a side-variants fixture's `raw` (its request and sideVariant; no gate).
std::pair<Value, std::vector<MovementChoice>> side_choices_of(const Value& raw) {
    const Value meta = key(raw, "sideVariant");
    const Scene scene = prepare_scene(key(raw, "request"));
    const Program program = empty_program(to_value(scene.initial));
    const Value* given = get(fields(meta), "decisionPoint");
    const Array position = items(key(to_value(scene.initial), "position"));
    const Value point = given ? *given : array({position.at(0), position.at(2)});
    GenerationContext c = ungated_context(program, scene);
    c.decision_point = nums(point);
    const Array& leg = items(key(meta, "leg"));
    c.forward = Forward{{num(items(point).at(0)), num(items(point).at(1))},
                        leg_class(num(leg.at(0)), num(leg.at(1))).allowed};
    return {meta, generate_choices(MovementType::stepping, c)};
}

std::pair<Value, std::vector<MovementChoice>> side_choices(const std::string& name) {
    return side_choices_of(test::fixture("movement/side-variants/" + name + ".json"));
}

// The side a choice enters by: its side variant's row, else its first `case:outside` row (a way's rows put the edge it
// shares with its rectangle first; a notch way has two).
std::string side_of(const MovementChoice& choice) {
    const ConstraintRow* row = choice.side_variant ? &choice.side_variant->crossings.at(0).row : nullptr;
    for (const ConstraintRow& r : choice.profile.position_constraints)
        if (!row && r.name == std::string("case:outside")) row = &r;
    if (!row) throw std::invalid_argument("expected a case:outside row");
    return std::string(codec::enum_name(row->mode)) + (row->cmp == Comparison::less_equal ? "-" : "+");
}

MovementCase last_case(const MovementChoice& choice) {
    if (choice.profile.case_events.empty()) throw std::out_of_range("empty list");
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
        for (const MovementCase kind : {MovementCase::normal_step, MovementCase::slab_boost}) {
            const std::string kind_name(codec::enum_name(kind));
            Object expected = fields(meta);
            if (const Value* by_case = get(fields(meta), "byCase"))
                if (const Value* override_ = get(fields(*by_case), kind_name))
                    for (const auto& [k, v] : fields(*override_)) put(expected, k, v);
            std::map<std::string, std::set<std::optional<bool>>> found;
            for (const MovementChoice& choice : choices) {
                if (last_case(choice) != kind) continue;
                if (choice.backward_verdict) {  // a backward variant (O10) is held as such, never as a side
                    EXPECT_FALSE(choice.side_variant.has_value()) << name << " " << kind_name;
                    continue;
                }
                std::optional<bool> tag;
                if (choice.side_variant) tag = choice.side_variant->forward;
                found[side_of(choice)].insert(tag);
            }
            // A forward side whose move is backward on its position after (O10) has no forward choice.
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
            EXPECT_EQ(wanted, found) << name << " " << kind_name;
        }
    }
}

TEST(SideVariantTests, AMovesRoleIsItsCrossingsCombined) {
    // A move judged at one crossing has that crossing's role. At two (a corner jump cancel's corner, then a blip-family
    // ending's entry): the first backward one (behind or against the guide) decides, by its index; else forward only
    // when both are forward; else held.
    const std::vector<SideRole> all{SideRole::forward, SideRole::held, SideRole::behind, SideRole::against_guide};
    auto backward = [](SideRole r) { return r == SideRole::behind || r == SideRole::against_guide; };
    for (const SideRole a : all) {
        const MoveRole one = move_role({a});
        EXPECT_EQ(a, one.role);
        EXPECT_EQ(0u, one.crossing);
        for (const SideRole b : all) {
            const MoveRole two = move_role({a, b});
            if (backward(a)) {
                EXPECT_EQ(a, two.role);
                EXPECT_EQ(0u, two.crossing);
            } else if (backward(b)) {
                EXPECT_EQ(b, two.role);
                EXPECT_EQ(1u, two.crossing);
            } else {
                EXPECT_EQ(a == SideRole::forward && b == SideRole::forward ? SideRole::forward : SideRole::held,
                          two.role);
            }
        }
    }
}

TEST(SideVariantTests, ASideRoleFollowsTheSidesTheDecisionPointFaces) {
    // A face spanning x [0, 2], z [0, 2]: each side's outside row, plus a second X- edge at x 1 (a notch).
    auto row = [](ConstraintMode mode, Comparison cmp, double rhs) {
        return ConstraintRow{cmp, mode, std::string("case:outside"), rhs, 0};
    };
    const ConstraintRow x_minus = row(ConstraintMode::x, Comparison::less_equal, 0.),
                        x_plus = row(ConstraintMode::x, Comparison::greater_equal, 2.),
                        z_minus = row(ConstraintMode::z, Comparison::less_equal, 0.),
                        z_plus = row(ConstraintMode::z, Comparison::greater_equal, 2.),
                        notch = row(ConstraintMode::x, Comparison::less_equal, 1.);
    const std::vector<ConstraintRow> edges{x_minus, x_plus, z_minus, z_plus};
    const std::set<Move> axis = leg_class(1., 0.).allowed, diagonal = leg_class(1., 1.).allowed;
    auto roles = [&](const std::vector<ConstraintRow>& face, std::vector<double> point, const std::set<Move>* allowed) {
        std::vector<SideRole> out;
        for (const ConstraintRow& side : face) out.push_back(side_role(side, face, point, allowed));
        return out;
    };
    using R = SideRole;
    // Facing X- only: X+ opposite is backward, the Z sides are held; a turnaround holds X+ instead.
    EXPECT_EQ((std::vector<R>{R::forward, R::behind, R::held, R::held}), roles(edges, {-1., 1.}, &axis));
    EXPECT_EQ((std::vector<R>{R::forward, R::behind, R::held, R::held}), roles(edges, {-1., 1.}, &diagonal));
    EXPECT_EQ((std::vector<R>{R::forward, R::held, R::held, R::held}), roles(edges, {-1., 1.}, nullptr));
    // Facing X- and Z-: X+ and Z+ are backward.
    EXPECT_EQ((std::vector<R>{R::forward, R::behind, R::forward, R::behind}), roles(edges, {-1., -1.}, &axis));
    // Facing only the notch's X- edge: the outer X- edge, facing the same way, is held.
    std::vector<ConstraintRow> notched = edges;
    notched.push_back(notch);
    EXPECT_EQ((std::vector<R>{R::held, R::behind, R::held, R::held, R::forward}), roles(notched, {.5, 1.}, &axis));
    // Inside the face's span (a grind under its ceiling): the guide leg decides. Along +x the X+ entry (moving -x)
    // is backward; on the +x+z diagonal the X+ and Z+ entries are; a turnaround holds every side.
    EXPECT_EQ((std::vector<R>{R::held, R::against_guide, R::held, R::held}), roles(edges, {1., 1.}, &axis));
    EXPECT_EQ((std::vector<R>{R::held, R::against_guide, R::held, R::against_guide}), roles(edges, {1., 1.}, &diagonal));
    EXPECT_EQ((std::vector<R>{R::held, R::held, R::held, R::held}), roles(edges, {1., 1.}, nullptr));
    // Within 0.001 inside the X- side still faces it; farther inside faces no side.
    EXPECT_EQ((std::vector<R>{R::forward, R::behind, R::held, R::held}), roles(edges, {.001, 1.}, &axis));
    EXPECT_EQ((std::vector<R>{R::held, R::against_guide, R::held, R::held}), roles(edges, {.0011, 1.}, &axis));
    // A hit X- side the decision deferred is the one faced, wherever the point is; a turnaround holds X+ instead.
    auto hit_roles = [&](const std::vector<ConstraintRow>& face, std::vector<double> point,
                         const std::set<Move>* allowed, const std::vector<ConstraintRow>& hit) {
        std::vector<SideRole> out;
        for (const ConstraintRow& side : face) out.push_back(side_role(side, face, point, allowed, hit));
        return out;
    };
    for (const std::vector<double>& point : {std::vector<double>{.5, 1.}, {3., 3.}})
        EXPECT_EQ((std::vector<R>{R::forward, R::behind, R::held, R::held}), hit_roles(edges, point, &axis, {x_minus}));
    EXPECT_EQ((std::vector<R>{R::forward, R::held, R::held, R::held}), hit_roles(edges, {.5, 1.}, nullptr, {x_minus}));
    // A hit notch edge: the outer X- edge, facing the same way, is held.
    EXPECT_EQ((std::vector<R>{R::held, R::behind, R::held, R::held, R::forward}),
              hit_roles(notched, {1.5, 1.}, &axis, {notch}));
}

// The side a stepping choice enters by ("X-", ...): its case's own entry row, a corner's X one.
std::string entry_side(const MovementChoice& choice) {
    const ConstraintRow *entry = nullptr, *outside = nullptr;
    std::size_t outsides = 0;
    for (const ConstraintRow& r : choice.profile.position_constraints) {
        const std::string name = r.name.value_or("");
        if (name == "blip:wall_avoid" || name == "blip_up:outside" || name == "grind:outside") entry = &r;
        if (name == "case:outside") {
            ++outsides;
            if (!outside || r.mode == ConstraintMode::x) outside = &r;
        }
    }
    if (!entry) entry = outside;  // one case:outside row, or a corner's X and Z rows
    if (!entry || (entry == outside && outsides > 2)) throw std::invalid_argument("no entry row");
    return std::string(codec::enum_name(entry->mode)) + (entry->cmp == Comparison::less_equal ? "-" : "+");
}

// A stepping fixture's case at an ordinary decision `inside` the face it steps onto, past one of the sides it enters
// by, at the middle of that side's edge, guided across that side into the face (no landing rules).
struct SideProbe {
    std::string side, opposite;
    std::string deferred;  // a side face on the side's edge
    std::map<std::string, std::set<std::string>> outcomes;  // by entered side: forward, held, untagged or the reason
    std::size_t queued = 0;                                  // choices not held as backward
    GenerationContext context;                               // the decision's
    std::vector<MovementChoice> tagged;                      // the case's choices with a side tag
    // A grind or corner jump cancel is built whole: its sides are siblings per ending variant, so `queued`, over every
    // ending, does not say whether a faced side has a sibling (EveryMovesJudgementsAreItsHelpersCombined does).
    bool whole = false;
};

SideProbe side_probe(const std::string& name, double inside, bool deferred = false) {
    const Value data = test::stepping_fixture(name);
    const Scene scene = prepare_scene(key(data, "request"));
    const MovementCase kind = codec::from_value<MovementCase>(key(data, "case"), "case");
    const MovementType type = name == "grind" ? MovementType::ceiling : MovementType::stepping;
    GenerationContext c = ungated_context(empty_program(to_value(scene.initial)), scene);
    c.cases = std::set<MovementCase>{kind};
    std::vector<MovementChoice> all = generate_choices(type, c);
    const auto first = std::find_if(all.begin(), all.end(), [&](const MovementChoice& m) {
        return has_case(m.profile, kind);
    });
    if (first == all.end()) throw std::invalid_argument("no choice");
    SideProbe out;
    out.whole = kind == MovementCase::grind || kind == MovementCase::corner_jump_cancel;
    out.side = entry_side(*first);
    const std::string face_name = first->profile.case_events.back().face.value();
    const Face& face = context_geometry(c).face(face_name);
    const int axis = out.side[0] == 'X' ? 0 : 2;
    const std::int64_t sign = out.side[1] == '-' ? -1 : 1;
    out.opposite = std::string(1, out.side[0]) + (sign < 0 ? "+" : "-");
    const Edge* edge = nullptr;
    for (const Edge& e : face.edges)
        if (e.axis == axis && e.sign == sign && !e.sides.empty() &&
            (!edge || sign * e.coordinate > sign * edge->coordinate))
            edge = &e;
    if (!edge) throw std::invalid_argument("no edge with a side face");
    out.deferred = edge->sides.front()->name;
    const double across = edge->coordinate - static_cast<double>(sign) * inside, along = (edge->lo + edge->hi) / 2;
    const std::array<double, 2> point = axis == 0 ? std::array<double, 2>{across, along}
                                                  : std::array<double, 2>{along, across};
    const double heading = -static_cast<double>(sign);
    c.forward = Forward{point, (axis == 0 ? leg_class(heading, 0.) : leg_class(0., heading)).allowed};
    c.decision_point = std::vector<double>{point[0], point[1]};
    if (deferred) c.deferred_side = out.deferred;
    out.context = c;
    for (const MovementChoice& choice : generate_choices(type, c)) {
        if (!has_case(choice.profile, kind) || choice.profile.case_events.back().face != face_name) continue;
        if (choice.side_variant) out.tagged.push_back(choice);
        // A walk-off's ways split its moves (each way's rows are shared by its sides only), so the roles are read on
        // the moves with no walk-off way.
        if (std::any_of(choice.profile.position_constraints.begin(), choice.profile.position_constraints.end(),
                        [](const ConstraintRow& r) { return r.name.value_or("").rfind("walk_off:", 0) == 0; }))
            continue;
        std::string outcome = "untagged";
        if (choice.backward_verdict) outcome = std::string(codec::enum_name(choice.backward_verdict->reason));
        else if (choice.side_variant) outcome = choice.side_variant->forward ? "forward" : "held";
        out.outcomes[entry_side(choice)].insert(outcome);
        if (!choice.backward_verdict) ++out.queued;
    }
    return out;
}

// The probe's side is the one faced: forward (tagged when its move has another choice queued, a corner case's other
// corner on that side included), the adjacent sides held and the opposite side backward. An adjacent side whose move
// has no forward side (on a lower rectangle the faced side's entry cannot hold with) is untagged.
void expect_faced(const SideProbe& probe) {
    ASSERT_TRUE(probe.outcomes.count(probe.side));
    for (const auto& [side, outcomes] : probe.outcomes) {
        if (side != probe.side && side != probe.opposite) {
            EXPECT_TRUE(outcomes.count("held")) << side;
            for (const std::string& outcome : outcomes) EXPECT_TRUE(outcome == "held" || outcome == "untagged") << side;
            continue;
        }
        if (side == probe.side && probe.whole) {
            for (const std::string& outcome : outcomes)
                EXPECT_TRUE(outcome == "forward" || outcome == "untagged") << side << " " << outcome;
            continue;
        }
        const std::string wanted = side == probe.side ? (probe.queued > 1 ? "forward" : "untagged") : "side_behind";
        EXPECT_EQ(std::set<std::string>{wanted}, outcomes) << side;
    }
}

// No side is faced: the guide leg, across the probe's side into the face, decides (heuristics/sides).
void expect_none_faced(const SideProbe& probe) {
    ASSERT_TRUE(probe.outcomes.count(probe.side));
    for (const auto& [side, outcomes] : probe.outcomes)
        EXPECT_EQ(std::set<std::string>{side == probe.opposite ? "entry_against_guide" : "untagged"}, outcomes) << side;
}

const char* const kSteppingCaseNames[] = {"normal_step", "slab_boost", "blip", "blip_up", "corner_blip",
                                          "corner_blip_up", "corner_jump_cancel", "grind"};

// The split L's step and slab boost entries ranked at decision point (x, z) heading -x, the decision's witness having
// hit and deferred `deferred` (a side face) if given: per case, each (rectangle, sorted entry rows) with its role
// (forward, held, untagged or backward) and, for a side variant, its entered row.
using Role = std::pair<std::string, std::optional<Row>>;
using Roles = std::map<std::pair<std::set<Row>, std::vector<Row>>, Role>;
std::map<MovementCase, Roles> split_l_roles(double x, double z, const std::optional<std::string>& deferred = {}) {
    const Scene scene = scene_of(json("[[-3, 0, -3, 6, 1, 3], [0, 1, -2, 2, 1.5, 2], [2, 1, -2, 4, 1.5, 0]]"));
    GenerationContext c = split_l_context(scene);
    c.forward = Forward{{x, z}, leg_class(-1., 0.).allowed};
    c.decision_point = std::vector<double>{x, z};
    c.deferred_side = deferred;
    const auto row_of = [](const ConstraintRow& r) {
        return Row{as_text(codec::encode(r.mode)), as_text(codec::encode(r.cmp)), round6(r.rhs)};
    };
    std::map<MovementCase, Roles> out;
    for (const MovementChoice& choice : generate_choices(MovementType::stepping, c)) {
        const MovementCase kind = last_case(choice);
        if (kind != MovementCase::normal_step && kind != MovementCase::slab_boost) continue;
        std::vector<Row> entry;
        std::set<Row> rectangle;
        for (const ConstraintRow& r : choice.profile.position_constraints) {
            if (r.name == std::string("case:outside")) entry.push_back(row_of(r));
            else if (r.name == std::string("case:region")) rectangle.insert(row_of(r));
        }
        // The row of the edge entered comes first in the program (the profiling trace names the side by it).
        if (choice.side_variant) EXPECT_EQ(row_of(choice.side_variant->crossings.at(0).row), entry.at(0));
        std::sort(entry.begin(), entry.end());
        Role role{"untagged", std::nullopt};
        if (choice.backward_verdict) role = {"backward", std::nullopt};
        else if (choice.side_variant)
            role = {choice.side_variant->forward ? "forward" : "held",
                    row_of(choice.side_variant->crossings.at(0).row)};
        EXPECT_TRUE(out[kind].emplace(std::pair{rectangle, entry}, role).second);
    }
    return out;
}

const std::set<Row> kSplitLTall = rectangle_bounds(-.2999, -2.2999, 2.2999, 2.2999),
                    kSplitLLong = rectangle_bounds(-.2999, -2.2999, 4.2999, .2999);
const std::vector<Row> kSplitLNotch{{"X", "GE", 2.3001}, {"Z", "GE", .3001}};

TEST(SideVariantTests, ANotchEntryIsRankedByTheEdgeItsRectangleBorders) {
    // The split L's entries from a decision point at (5, 0), past the long arm's +x end, heading -x. The notch entry is
    // entered over the edge it shares with its rectangle: over the short arm's +x edge, which the point faces, it is
    // forward; over the long arm's +z edge (z .3, the point at z 0), adjacent to the faced +x, it is held.
    const Row x_minus{"X", "LE", -.3001}, z_minus{"Z", "LE", -2.3001}, z_plus{"Z", "GE", 2.3001},
        x_plus{"X", "GE", 4.3001};
    const Roles expected{{{kSplitLTall, kSplitLNotch}, {"forward", kSplitLNotch[0]}},
                         {{kSplitLTall, {z_minus}}, {"held", z_minus}},
                         {{kSplitLTall, {z_plus}}, {"held", z_plus}},
                         {{kSplitLTall, {x_minus}}, {"backward", std::nullopt}},
                         {{kSplitLLong, {x_plus}}, {"forward", x_plus}},
                         {{kSplitLLong, kSplitLNotch}, {"held", kSplitLNotch[1]}},
                         {{kSplitLLong, {z_minus}}, {"held", z_minus}},
                         {{kSplitLLong, {x_minus}}, {"backward", std::nullopt}}};
    const std::map<MovementCase, Roles> roles = split_l_roles(5., 0.);
    for (const MovementCase kind : {MovementCase::normal_step, MovementCase::slab_boost}) {
        SCOPED_TRACE(codec::enum_name(kind));
        EXPECT_EQ(expected, roles.at(kind));
    }
}

TEST(SideVariantTests, ANotchEntryOverTheSideItsDecisionHitIsForward) {
    // The decision's witness hit the short arm's +x side (the notch's x 2.3 edge) and deferred it; its point is 0.5
    // inside that edge, on the face. That side is the one faced: the notch entry crossing it (into the tall rectangle)
    // is forward, matched by its entered row; the notch entry into the long rectangle crosses the +z edge instead,
    // adjacent, and the long rectangle's move has no forward side, so its sides are untagged. The -x sides oppose it.
    const Scene scene = scene_of(json("[[-3, 0, -3, 6, 1, 3], [0, 1, -2, 2, 1.5, 2], [2, 1, -2, 4, 1.5, 0]]"));
    const Face* top = nullptr;
    for (const Face* face : scene_geometry(scene).contact_faces(1, 1))
        if (face->plane == 1.5) top = face;
    ASSERT_NE(nullptr, top);
    const Edge* notch_x = nullptr;
    for (const Edge& e : top->edges)
        if (e.axis == 0 && e.sign > 0 && std::fabs(e.coordinate - 2.3) < 1e-6) notch_x = &e;
    ASSERT_TRUE(notch_x && !notch_x->sides.empty());
    const Row x_minus{"X", "LE", -.3001}, z_minus{"Z", "LE", -2.3001}, z_plus{"Z", "GE", 2.3001},
        x_plus{"X", "GE", 4.3001};
    const Roles expected{{{kSplitLTall, kSplitLNotch}, {"forward", kSplitLNotch[0]}},
                         {{kSplitLTall, {z_minus}}, {"held", z_minus}},
                         {{kSplitLTall, {z_plus}}, {"held", z_plus}},
                         {{kSplitLTall, {x_minus}}, {"backward", std::nullopt}},
                         {{kSplitLLong, {x_plus}}, {"untagged", std::nullopt}},
                         {{kSplitLLong, kSplitLNotch}, {"untagged", std::nullopt}},
                         {{kSplitLLong, {z_minus}}, {"untagged", std::nullopt}},
                         {{kSplitLLong, {x_minus}}, {"backward", std::nullopt}}};
    const std::map<MovementCase, Roles> roles =
        split_l_roles(2.3 - .5, (notch_x->lo + notch_x->hi) / 2, notch_x->sides.front()->name);
    for (const MovementCase kind : {MovementCase::normal_step, MovementCase::slab_boost}) {
        SCOPED_TRACE(codec::enum_name(kind));
        EXPECT_EQ(expected, roles.at(kind));
    }
}

TEST(SideVariantTests, EachSteppingCaseFacesASideItIsJustInside) {
    // 0.0005 inside a side's edge still faces it (kFacedTolerance); 0.008 inside faces no side.
    for (const std::string name : kSteppingCaseNames) {
        SCOPED_TRACE(name);
        expect_faced(side_probe(name, .0005));
        expect_none_faced(side_probe(name, .008));
    }
}

TEST(SideVariantTests, EachSteppingCaseFacesTheSideItsDecisionHitAndDeferred) {
    // The decision's witness hit the side and deferred the clip (a grind's: the ceiling block's side), so its unclipped
    // decision point is 0.008 inside the face, or anywhere: that side is the one faced.
    for (const std::string name : kSteppingCaseNames) {
        SCOPED_TRACE(name);
        expect_faced(side_probe(name, .008, true));
        expect_faced(side_probe(name, .5, true));
    }
}

TEST(SideVariantTests, EachSideTagIsItsWayInsFirstRowAndItsMovesOtherRows) {
    // Every side tag of a case built from the ground, against the helpers that write its way in, rebuilt from the
    // choice's own case event: entries into its position after's rectangle at the height it enters at (the feet's, a
    // grind's underside, a flight case's landing tick's), or a convex corner of the face crossed over its tick and the
    // next. The tag's row is that way's first row; its key is the case and the choice's other rows (the rows its sides
    // share); its role is side_role's at the decision point. A flight case's way in sits after its lower rectangle's
    // rows, so this checks where its crossing lies in the move.
    for (const std::string name : kSteppingCaseNames) {
        SCOPED_TRACE(name);
        const SideProbe probe = side_probe(name, .0005);
        const GenerationContext& c = probe.context;
        std::set<bool> roles;
        for (const MovementChoice& choice : probe.tagged) {
            const SideVariant& tag = *choice.side_variant;
            const CaseEvent& e = choice.profile.case_events.back();
            const MovementCase kind = e.movement_case;
            const Face& face = context_geometry(c).face(e.face.value());
            const std::vector<ConstraintRow>& rows = choice.profile.position_constraints;
            const bool flight = kind == MovementCase::blip || kind == MovementCase::blip_up ||
                                kind == MovementCase::corner_blip || kind == MovementCase::corner_blip_up;
            const std::int64_t at = flight ? e.input : 0;  // the tick the way in is crossed on
            const double y = kind == MovementCase::grind ? face.plane : choice.profile.position.at(at);
            std::vector<std::vector<ConstraintRow>> ways;
            if (kind == MovementCase::corner_blip || kind == MovementCase::corner_blip_up ||
                kind == MovementCase::corner_jump_cancel) {
                for (std::int64_t xdir : {-1, 1})
                    for (std::int64_t zdir : {-1, 1})
                        for (const Corner& corner : convex_corners(face, xdir, zdir, y))
                            ways.push_back(with_part(corner_rows(corner, at, at + 1, xdir), RowPart::variant));
            } else {
                const Stepping s = stepping(e);
                const std::optional<Region> after = named_rectangle(rows, s.state, region_rows(s.after));
                ASSERT_TRUE(after.has_value());
                const std::string entry = kind == MovementCase::grind     ? "grind:outside"
                                          : kind == MovementCase::blip    ? "blip:wall_avoid"
                                          : kind == MovementCase::blip_up ? "blip_up:outside"
                                                                          : "case:outside";
                for (const EdgeEntry& way : entries(face, *after, y, at, entry)) ways.push_back(way.rows);
            }
            // The one way whose rows the choice holds, in order.
            std::vector<std::vector<ConstraintRow>::const_iterator> held;
            for (const std::vector<ConstraintRow>& way : ways)
                if (auto it = std::search(rows.begin(), rows.end(), way.begin(), way.end()); it != rows.end())
                    held.push_back(it);
            ASSERT_EQ(1u, held.size());
            const std::vector<ConstraintRow>* way = nullptr;
            for (const std::vector<ConstraintRow>& w : ways)
                if (std::search(rows.begin(), rows.end(), w.begin(), w.end()) == held[0]) way = &w;
            std::vector<ConstraintRow> others(rows.begin(), held[0]);
            others.insert(others.end(), held[0] + static_cast<std::ptrdiff_t>(way->size()), rows.end());
            // One judged crossing: the entry into the face the move ends on.
            ASSERT_EQ(1u, tag.crossings.size());
            const SideCrossing& crossing = tag.crossings.front();
            EXPECT_EQ(way->front(), crossing.row);
            EXPECT_EQ(digest(array({codec::encode(kind), to_value(others)})).substr(0, 16), tag.key);
            EXPECT_EQ(kind, crossing.movement_case);
            EXPECT_EQ(face.name, crossing.face);
            EXPECT_EQ(axis_side(crossing.row.mode == ConstraintMode::x ? Axis::x : Axis::z,
                                crossing.row.cmp == Comparison::less_equal ? -1 : 1),
                      crossing.side);
            std::vector<ConstraintRow> edges;
            for (const Edge& edge : face.edges)
                if (edge.axis != 1) edges.push_back(outside_row(edge, 0));
            EXPECT_EQ(side_role(crossing.row, edges, *c.decision_point, &c.forward->allowed) == SideRole::forward,
                      tag.forward);
            roles.insert(tag.forward);
        }
        // Every case is covered with its faced side, and an entry case with a held side too (a corner case enters by
        // its X edge only: the corners off the faced side are behind, not held). A corner jump cancel's whole move here
        // lands on its jump tick, each landing rectangle with one corner: no move of it has a sibling, so none is
        // tagged.
        if (name == std::string("corner_jump_cancel")) {
            EXPECT_TRUE(roles.empty());
            continue;
        }
        EXPECT_TRUE(roles.count(true));
        const bool corner_case = name == std::string("corner_blip") || name == std::string("corner_blip_up") ||
                                 name == std::string("corner_jump_cancel");
        EXPECT_EQ(!corner_case, roles.count(false) > 0);
    }
}

// A stepping fixture's case (gated) at an ordinary decision 3 outside the side its first choice enters by and 0.5 past
// the face's far edge on the other axis, heading diagonally into the face and on along that axis, R1 on: the position
// after lies behind the decision point on the other axis yet nearer the target.
struct BehindProbe {
    std::string side;                                        // the side the first choice enters by
    std::map<std::string, std::set<std::string>> outcomes;  // by entered side: forward, held, untagged or the reason
    std::vector<double> closer;                              // every R1 measure
};

BehindProbe behind_probe(const std::string& name) {
    const Value data = test::stepping_fixture(name);
    const Scene scene = prepare_scene(key(data, "request"));
    const MovementCase kind = codec::from_value<MovementCase>(key(data, "case"), "case");
    const MovementType type = name == "grind" ? MovementType::ceiling : MovementType::stepping;
    InteractionGate gate(scene);
    GenerationContext c = context(empty_program(to_value(scene.initial)), gate);
    c.cases = std::set<MovementCase>{kind};
    const std::vector<MovementChoice> all = generate_choices(type, c);
    const auto first = std::find_if(all.begin(), all.end(), [&](const MovementChoice& m) {
        return has_case(m.profile, kind);
    });
    if (first == all.end()) throw std::invalid_argument("no choice");
    BehindProbe out;
    out.side = entry_side(*first);
    const std::string face_name = first->profile.case_events.back().face.value();
    constexpr double inf = std::numeric_limits<double>::infinity();
    // The [x, z] extent of the face, and of the lower face a corner blip's position after lies on.
    std::array<double, 2> lo{inf, inf}, hi{-inf, -inf};
    std::vector<std::string> faces{face_name};
    if (name == "corner_blip" || name == "corner_blip_up")
        faces.push_back(first->profile.case_events.back().lower_face.value());
    for (const std::string& f : faces)
        for (const Region& r : context_geometry(c).face(f).regions)
            for (const int i : {0, 1}) {
                lo[i] = std::min(lo[i], r[i]);
                hi[i] = std::max(hi[i], r[i + 2]);
            }
    const int across = out.side[0] == 'X' ? 0 : 1, along = 1 - across;
    const double sign = out.side[1] == '-' ? -1. : 1.;
    std::array<double, 2> point{}, heading{};
    point[across] = sign < 0 ? lo[across] - 3. : hi[across] + 3.;
    point[along] = hi[along] + .5;
    heading[across] = -sign * 1000.;
    heading[along] = 500.;
    const std::array<double, 2> target{point[0] + heading[0], point[1] + heading[1]};
    c.forward = Forward{point, leg_class(heading[0], heading[1]).allowed,
                        {NumBox{target[0], 0., target[1], target[0] + 1., 1., target[1] + 1.}}, "",
                        BackwardRules{RuleMode::on, RuleMode::off, .01, std::nullopt}};
    c.decision_point = std::vector<double>{point[0], point[1]};
    for (const MovementChoice& choice : generate_choices(type, c)) {
        if (!has_case(choice.profile, kind) || choice.profile.case_events.back().face != face_name) continue;
        std::string outcome = "untagged";
        if (choice.backward_verdict) outcome = std::string(codec::enum_name(choice.backward_verdict->reason));
        else if (choice.side_variant) outcome = choice.side_variant->forward ? "forward" : "held";
        out.outcomes[entry_side(choice)].insert(outcome);
        for (const BackwardMeasures& m : choice.backward)
            if (m.closer) out.closer.push_back(*m.closer);
    }
    return out;
}

TEST(BackwardJudgeTests, EachSteppingCaseBehindTheDecisionPointButNearerTheTargetIsNotHeld) {
    // A position after behind the decision point against the heading is not held for it (O10 judges only how a move
    // ends against the target, and R1 is silent here): a choice entered by a side the decision point faces is queued;
    // only the side rule (O12) holds the others.
    for (const std::string name : kSteppingCaseNames) {
        SCOPED_TRACE(name);
        const BehindProbe probe = behind_probe(name);
        ASSERT_TRUE(probe.outcomes.count(probe.side));
        for (const std::string& outcome : probe.outcomes.at(probe.side))
            EXPECT_TRUE(outcome == "forward" || outcome == "untagged") << outcome;
        for (const auto& [side, outcomes] : probe.outcomes)
            for (const std::string& outcome : outcomes)
                EXPECT_TRUE(outcome == "forward" || outcome == "untagged" || outcome == "held" ||
                            outcome == "side_behind")
                    << side << " " << outcome;
        ASSERT_FALSE(probe.closer.empty());
        for (const double m : probe.closer) EXPECT_LT(m, .01);
    }
}

TEST(BackwardJudgeTests, AFlightCasesLowerLandingIsNotJudged) {
    // A decision 1 past the lower face's +x and +z edges, heading +x+z: its lower landing, 1 behind on x, is unjudged on
    // every reachable rectangle (the landing rules read the position after).
    for (const std::string name : {"blip", "blip_up", "corner_blip", "corner_blip_up"}) {
        SCOPED_TRACE(name);
        const Value data = test::stepping_fixture(name);
        const Scene scene = prepare_scene(key(data, "request"));
        const MovementCase kind = codec::from_value<MovementCase>(key(data, "case"), "case");
        InteractionGate gate(scene);
        GenerationContext c = context(empty_program(to_value(scene.initial)), gate);
        c.cases = std::set<MovementCase>{kind};
        const std::vector<MovementChoice> all = generate_choices(MovementType::stepping, c);
        const auto first = std::find_if(all.begin(), all.end(), [&](const MovementChoice& m) {
            return has_case(m.profile, kind);
        });
        ASSERT_NE(all.end(), first);
        const Face& lower = context_geometry(c).face(first->profile.case_events.back().lower_face.value());
        std::optional<std::int64_t> landing;
        for (const ConstraintRow& r : first->profile.position_constraints)
            if (r.name == std::string(kLandingRows)) landing = r.t1;
        ASSERT_TRUE(landing.has_value());
        double x = -std::numeric_limits<double>::infinity(), z = x;
        for (const Region& r : lower.regions) {
            x = std::max(x, r[2]);
            z = std::max(z, r[3]);
        }
        c.forward = Forward{{x + 1., z + 1.}, leg_class(1., 1.).allowed};
        const std::vector<ReachedOption> tops =
            reachable_option(c, lower, *landing, first->profile.jump.at(0), {lower.name, "lower landing"});
        ASSERT_FALSE(tops.empty());
        for (const ReachedOption& top : tops) {
            EXPECT_FALSE(top.backward.has_value());
            EXPECT_TRUE(top.measures.empty());
        }
    }
}

TEST(SideVariantTests, MovesKeyOnTheRowsBesidesTheSide) {
    // offset-members (targetA x 0..0.5 z 4..6, targetB x 0.5..1 z 5..7, decision point (0.5, 3)): one merged face of
    // four rectangles (player space A x -.3...8 z 3.7..6.3, B x .2..1.3 z 4.7..7.3, their overlap's wide x -.3..1.3
    // z 4.7..6.3 and tall x .2...8 z 3.7..7.3), each the position after of its own moves: per rectangle, one move of
    // the ways sharing an edge with it (its Z+ side behind the point, backward), its Z- side forward. A notch way
    // (x >= .8, z <= 4.7 or x <= .2, z >= 6.3) is entered over the edge it shares with the rectangle.
    using Tagged = std::tuple<std::string, double, bool>;
    std::vector<std::pair<std::string, std::set<Tagged>>> rows;
    std::set<Region> rectangles;
    for (const MovementChoice& choice : side_choices("offset-members").second) {
        if (last_case(choice) != MovementCase::normal_step || choice.backward_verdict) continue;
        const SideVariant& tag = choice.side_variant.value();
        auto found = std::find_if(rows.begin(), rows.end(), [&](const auto& m) { return m.first == tag.key; });
        if (found == rows.end()) found = rows.insert(rows.end(), {tag.key, {}});
        found->second.insert({side_of(choice), round6(tag.crossings.at(0).row.rhs), tag.forward});
        rectangles.insert(named_rectangle(choice.profile.position_constraints, 1, "case:region").value());
    }
    EXPECT_EQ(4u, rectangles.size());
    EXPECT_EQ(rectangles.size(), rows.size());
    std::set<std::set<Tagged>> moves_by_rectangle;
    for (const auto& r : rows) moves_by_rectangle.insert(r.second);
    EXPECT_EQ((std::set<std::set<Tagged>>{
                  {{"X-", -0.3001, false}, {"X+", 0.8001, false}, {"Z-", 3.6999, true}},    // A
                  {{"X-", 0.1999, false}, {"X+", 1.3001, false}, {"Z-", 4.6999, true}},     // B
                  {{"X-", -0.3001, false}, {"X+", 1.3001, false}, {"Z-", 4.6999, true}},    // wide
                  {{"X-", 0.1999, false}, {"X+", 0.8001, false}, {"Z-", 3.6999, true}}}),  // tall
              moves_by_rectangle);
}

}  // namespace
}  // namespace pkc
