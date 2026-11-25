#include "pkc/movement/ladder/ceiling.hpp"

#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <functional>
#include <iterator>
#include <map>
#include <memory>
#include <optional>
#include <set>
#include <stdexcept>
#include <string>
#include <tuple>
#include <vector>

#include <gtest/gtest.h>

#include "pkc/canonical.hpp"
#include "pkc/io/store.hpp"
#include "pkc/movement/cases.hpp"
#include "pkc/movement/contact_profiles.hpp"
#include "pkc/movement/contacts.hpp"
#include "pkc/movement/ladder/choices.hpp"
#include "pkc/movement/ladder/schedules.hpp"
#include "pkc/movement/units.hpp"
#include "pkc/movement/vertical_profiles.hpp"
#include "pkc/numerics/model.hpp"
#include "pkc/program.hpp"
#include "pkc/scene/ladders.hpp"
#include "pkc/scene/normalize.hpp"
#include "pkc/scene/static_collision.hpp"
#include "pkc/search/repair.hpp"
#include "pkc/validation/numerical.hpp"
#include "pkc/vertical.hpp"
#include "schema.hpp"
#include "gate_internal.hpp"
#include "pkc/coefficients.hpp"
#include "pkc/constraints/contacts.hpp"
#include "pkc/movement/generation.hpp"
#include "pkc/numerics/solver.hpp"
#include "tools/executable.hpp"
#include "support/values.hpp"

namespace pkc {
namespace {

using test::json;
using test::key;
using test::py_eq;

const double kRestCarry = -kGravity * kYDrag;  // physics/vertical.REST_CARRY
const std::string kStandalone = std::string(PKC_TEST_FIXTURES) + "/../..";

bool almost_equal(double first, double second) { return std::round((first - second) * 1e7) == 0.; }  // places=7
double number(const Value& v) { return num(v).value; }
bool is(const Value& v, const char* expected) { return py_equal(v, text(expected)); }

// tests/support/paths.AUTONOMY_DATA / relative: fixtures/ under tests/fixtures/movement, experiments/ under research.
std::string recorded(const std::string& relative) {
    if (relative.rfind("fixtures/", 0) == 0) return kStandalone + "/tests/fixtures/movement/" + relative.substr(9);
    if (relative.rfind("experiments/", 0) == 0) return kStandalone + "/research/" + relative.substr(12);
    throw std::invalid_argument("Unrecognized recorded fixture location: " + relative);
}

std::string file_sha256(const std::string& path) {
    std::ifstream in(path, std::ios::binary);
    if (!in) throw std::runtime_error("cannot read " + path);
    const std::string bytes((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
    return sha256_hex(bytes);
}

// copy.deepcopy(value) with value[path...] = replacement; a segment of digits indexes a list.
Value replaced(const Value& root, const std::vector<std::string>& path, std::size_t depth, const Value& replacement) {
    if (depth == path.size()) return replacement;
    if (is_list(root)) {
        Array out = items(root);
        Value& slot = out.at(std::stoul(path[depth]));
        slot = replaced(slot, path, depth + 1, replacement);
        return array(out);
    }
    Object out = fields(root);
    put(out, path[depth], replaced(at(out, path[depth]), path, depth + 1, replacement));
    return object(out);
}
Value replaced(const Value& root, const std::vector<std::string>& path, const Value& replacement) {
    return replaced(root, path, 0, replacement);
}

Array flags(const std::vector<bool>& values) {
    Array out;
    for (const bool v : values) out.push_back(boolean(v));
    return out;
}

// movement/ceiling_profiles.ceiling_options(solids, members) and ceiling_contact(option, tick).
std::vector<FaceOption> ceiling_options(const Array& solids, const std::vector<std::int64_t>& members) {
    return solid_contact_options(solids, 1, -1, real(kSolverMargin), members);
}
Value ceiling_contact(const FaceOption& option, std::int64_t tick) { return contact_event(option, "Y", 1, tick, "ceiling"); }

// movement/vertical_profiles.trace_ladder_schedule with its keyword defaults.
struct TraceArgs {
    Value jump, target_top, contacts, occupied_y_bounds;
    Value min_landing_state = integer_value(0);
    bool stop_on_landing = true;
    Value threshold = real(.005);
};
Value trace(const Value& initial, const Value& ladder, const Value& sneak, const Value& hit, const TraceArgs& a = {}) {
    return trace_ladder_schedule(initial, ladder, sneak, hit, a.jump, a.target_top, a.min_landing_state, a.contacts,
                                 a.occupied_y_bounds, a.stop_on_landing, a.threshold);
}

// movement/program.empty_program(initial) (threshold .005, so no threshold key); the native one is private to
// search/application.cpp, so the test builds the Python's dict.
Program empty_program(const Value& initial) {
    const Object& i = fields(initial);
    const bool vector = is_list(at(i, "position"));
    const Value* ground = get(i, "onGround");
    const Value* hit = get(i, "previousHorizontalCollision");
    const Value position = vector ? items(at(i, "position")).at(1) : at(i, "position");
    const Value velocity = vector ? items(at(i, "velocity")).at(1) : at(i, "velocity");
    const Value scalar = object({{"position", position}, {"velocity", velocity},
                                 {"onGround", ground ? *ground : boolean(vector)},
                                 {"previousHorizontalCollision", hit ? *hit : boolean(false)}});
    const Object& s = fields(scalar);
    Object profile = fields(json(R"({"duration": 0, "jump": [], "sneak": [], "ladderTicks": [false], "contacts": [],
        "contactEvents": [], "caseEvents": [], "positionConstraints": [], "generatedUnits": [],
        "composition": "movement_program", "landingPhase": "post"})"));
    put(profile, "position", array({at(s, "position")}));
    put(profile, "velocity", array({at(s, "velocity")}));
    put(profile, "grounded", array({at(s, "onGround")}));
    Object program = fields(json(R"({"ladderEvents": [], "movementUnits": [], "terminal": "open",
        "terminalSupport": null, "interactions": 0, "trace": null})"));
    put(program, "initial", scalar);
    put(program, "profile", object(profile));
    return program_from_value(object(program));
}

// tests/support/archived_events.current_events (copied from search/anchors/policy_test.cpp): archived contact and case
// events get `boxes` (and contacts `surface`/`regions`), profiles their `duration` name; returned as a converted copy.
Value current_events(const Value& node) {
    if (is_list(node)) {
        Array out;
        for (const Value& item : items(node)) out.push_back(current_events(item));
        return array(out);
    }
    if (!is_object(node)) return node;
    Object o = fields(node);
    if (get(o, "airtime") && !get(o, "postExitTicks")) {
        const Value airtime = at(o, "airtime");
        erase(o, "airtime");
        put(o, "duration", airtime);
    }
    if (get(o, "box") && ((get(o, "axis") && get(o, "direction") && get(o, "offset")) || get(o, "case"))) {
        const Value box = at(o, "box");
        erase(o, "box");
        put(o, "boxes", array({box}));
        if (!get(o, "case")) {
            const int axis = static_cast<int>(std::string("XYZ").find(as_text(at(o, "axis"))));
            put(o, "surface", kNull);
            put(o, "regions", array({expanded_face(items(box), axis, flt(kSolverMargin))}));
        }
    }
    if (const Value* rows = get(o, "positionConstraints"); rows && is_list(*rows)) {
        bool landing = false;
        for (const Value& r : items(*rows))
            landing = landing || (is_object(r) && py_equal(get_or_null(fields(r), "name"), text("normal:landing")));
        if (landing) {
            const Value* owner_list = get(o, "constraintOwners");
            Array kept_rows, kept_owners;
            for (std::size_t i = 0; i < items(*rows).size(); ++i) {
                const Value& r = items(*rows)[i];
                if (py_equal(get_or_null(fields(r), "name"), text("normal:landing"))) continue;
                kept_rows.push_back(r);
                kept_owners.push_back(owner_list ? items(*owner_list).at(i) : integer_value(0));
            }
            put(o, "positionConstraints", array(kept_rows));
            if (owner_list) put(o, "constraintOwners", array(kept_owners));
        }
    }
    for (auto& [name, item] : o) item = current_events(item);
    return object(std::move(o));
}

std::string worker() {
    return (std::filesystem::path(executable_path("")).parent_path().parent_path() / "pkc_numerics_worker").string();
}

// The IPOPT worker stands in for PKC_IPOPT_PYTHON: without it the solve tests skip, as the Python ones do.
#define REQUIRE_WORKER() \
    if (!std::filesystem::exists(worker())) GTEST_SKIP() << "No pkc_numerics_worker for the IPOPT integration tests"

// bridge/compiler.coefficient_request(route, plan).
Value coefficient_request(const Value& route, const Value& plan) {
    const Object& r = fields(route);
    const Object& p = fields(plan);
    Object message{{"grounded", at(p, "grounded")}, {"jump", at(p, "jump")}, {"inputs", at(r, "inputs")}};
    if (py_truthy(get_or_null(r, "sharedMovement"))) {
        put(message, "sharedMovement", boolean(true));
        const Value* contacts = get(p, "sceneContacts");
        put(message, "contacts", contacts ? *contacts : array({}));
        for (const char* name : {"sneak", "ladderTicks", "vertical"})
            if (const Value* v = get(p, name)) put(message, name, *v);
    }
    return object(message);
}

// PythonCompiler under the native core: check_scene (as validation/scene.check_geometry calls it), compile and solve.
SolveHooks compiler() {
    SolveHooks h;
    h.check_scene = [](const Value& geometry, const Value& positions, const Value& movement, const Value& ground,
                       double seconds, const Value& contacts, const Object& contract) {
        for (const auto& [name, _] : contract)
            if (name != "sneak" && name != "ladderTicks" && name != "velocities" && name != "friction")
                throw std::invalid_argument("Unsupported scene contract");
        Object message{{"action", text("sceneCheck")}, {"scene", geometry},        {"positions", positions},
                       {"movement", movement},         {"expectedGround", ground},
                       {"contacts", is_null(contacts) ? array({}) : contacts}};
        for (const auto& [name, v] : contract) put(message, name, v);
        return check_scene(object(message), seconds);
    };
    h.compile = [](const Value& route, const Value& plan, double seconds) {
        const auto deadline = std::chrono::steady_clock::now() + std::chrono::duration_cast<std::chrono::steady_clock::duration>(
                                                                      std::chrono::duration<double>(seconds));
        const Value result = compile_coefficients(coefficient_request(route, plan));
        if (std::chrono::steady_clock::now() > deadline) throw Timeout("Movement coefficient compilation exceeded the budget");
        return result;
    };
    // numerics.solver.solve with python_executable=PKC_IPOPT_PYTHON: the IPOPT worker built beside the tests.
    h.solve = [](const Value& problem, double seconds, bool stop_on_feasible,
                 const std::function<void(const Value&)>& on_incumbent) {
        return solve_numerical(problem, seconds, stop_on_feasible, worker(), {}, on_incumbent);
    };
    return h;
}

// search/repair.solve_contact_branches(route, profiles, checks, compiler, seconds=..., candidate_seconds=...,
// retries=1, geometry=..., motion_bound=..., python_executable=PKC_IPOPT_PYTHON). motion_bound is read only by the
// wall-hit options, which max_wall_hits=0 turns off (search/repair.py:116), so the native options have no field for it.
Value solve_branches(const Value& compiled, const Value& checks, const Value& geometry, double seconds,
                     double candidate_seconds) {
    RepairOptions options;
    options.seconds = seconds;
    options.candidate_seconds = candidate_seconds;
    options.retries = 1;
    options.geometry = geometry;
    return solve_contact_branches(key(compiled, "route"), key(compiled, "profiles"), checks, compiler(), options, nullptr);
}

struct ClimbingCase {
    Value scene, event, choice;
};

ClimbingCase climbing_case(bool beginning = false, bool ending = false) {
    const Value request = read_json(recorded("fixtures/ladder-climbing-ceiling.json"));
    const Value scene = prepare_scene(request);
    const Value regions = ladder_regions(key(request, "climbableCells"));
    const Value column = items(regions).at(0);
    const Value& solids = key(key(scene, "collisionScene"), "solids");
    const Value walls = climb_walls(column, solids);
    std::optional<Value> wall;
    for (const Value& w : items(walls))
        if (!wall && is(key(w, "axis"), "X") && py_equal(key(w, "direction"), integer_value(1))) wall = w;
    if (!wall) throw std::runtime_error("StopIteration: no +X climb wall");
    const std::vector<bool> hits{!beginning, true, !ending, false};
    const FaceOption option = ceiling_options(items(solids), {2}).at(0);
    Array finite;
    for (const std::int64_t t : beginning ? std::vector<std::int64_t>{0} : std::vector<std::int64_t>{0, 1})
        finite.push_back(ceiling_contact(option, t));
    Array contacts;
    for (const Value& e : finite)
        contacts.push_back(object({{"state", integer_value(as_int(key(e, "offset")) + 1)}, {"plane", key(e, "plane")},
                                   {"direction", integer_value(1)}}));
    TraceArgs args;
    args.jump = array({real(f32(.42)), kNull, kNull, kNull});
    args.contacts = array(contacts);
    args.stop_on_landing = false;
    const Value schedule_trace =
        trace(object({{"position", integer_value(2)}, {"velocity", real(kRestCarry)}, {"onGround", boolean(true)}}),
              array(flags({true, true, true, true, false})), array(flags({false, false, false, false})), array(flags(hits)),
              args);
    Array stops;
    for (std::int64_t t = 0; t < 3; ++t)
        if (!hits[t]) stops.push_back(integer_value(t));
    const Value schedule = object({{"ticks", integer_value(4)},
                                   {"entryState", integer_value(0)},
                                   {"exitState", integer_value(4)},
                                   {"exitKind", text("side")},
                                   {"hit", array(flags(hits))},
                                   {"sneak", array(flags({false, false, false, false}))},
                                   {"ladderTicks", array(flags({true, true, true, true, false}))},
                                   {"climbWindow", json("[0, 3]")},
                                   {"beginningStop", boolean(beginning)},
                                   {"endStop", boolean(ending)},
                                   {"stopInputs", array(stops)},
                                   {"trace", schedule_trace},
                                   {"contactEvents", array(finite)}});
    const Value channels = entry_channels(column, *wall);
    const Value faces = exit_faces(column, json("[0.5, 2]"));
    std::optional<Value> exit_face;
    for (const Value& f : items(faces))
        if (!exit_face && is(key(f, "axis"), "Z") && py_equal(key(f, "direction"), integer_value(1))) exit_face = f;
    if (!exit_face) throw std::runtime_error("StopIteration: no +Z exit face");
    const Value event = object({{"schedule", schedule}, {"column", column}, {"wall", *wall},
                                {"entryFace", items(channels).at(0)}, {"exitFace", *exit_face}});
    const Value choice = ladder_event_choice(event);
    if (is_null(choice)) throw std::runtime_error("The climbing ceiling schedule was rejected");
    return {scene, event, choice};
}

// The module's complete_case: the climbing choice appended to an empty program, then the first open 'normal' choice
// that lands on the goal, generated with interactionGate=None (a null gate reading the scene).
struct CompleteCase {
    Value scene, event;
    Program program;
};
CompleteCase complete_case(bool beginning = false, bool ending = false) {
    const ClimbingCase c = climbing_case(beginning, ending);
    std::optional<Program> program = append_choice(empty_program(key(c.scene, "initial")), choice_from_value(c.choice));
    if (!program) throw std::runtime_error("append_choice returned None");
    GenerationContext context;
    context.program = std::make_shared<const Program>(*program);
    context.state = boundary_state(*program);
    context.max_inputs = 30;
    context.scene = std::make_shared<const GenerationScene>(c.scene);
    std::optional<MovementChoice> finish;
    for (MovementChoice& choice : generate_choices("normal", context))
        if (!finish && choice.terminal_support.value == std::string("goal")) finish = std::move(choice);
    if (!finish) throw std::runtime_error("StopIteration");
    std::optional<Program> complete = append_choice(*program, *finish);
    if (!complete) throw std::runtime_error("append_choice returned None");
    return {c.scene, c.event, *complete};
}

// ---- LadderCeilingTests

TEST(LadderCeilingTests, OwnershipIsIdempotentFiniteAndDoesNotRewriteControlsOrPhysics) {
    for (const bool beginning : {false, true})
        for (const bool ending : {false, true}) {
            SCOPED_TRACE(std::string("beginning=") + (beginning ? "1" : "0") + " ending=" + (ending ? "1" : "0"));
            const ClimbingCase c = climbing_case(beginning, ending);
            const Value original = key(c.event, "schedule");
            const Value owned = own_schedule_ceilings(original, text("ladder"));
            EXPECT_TRUE(py_eq(original, key(c.event, "schedule")));  // passes by construction: Values are immutable
            EXPECT_TRUE(py_eq(owned, own_schedule_ceilings(owned, text("ladder"))));
            for (const char* name : {"trace", "hit", "sneak", "stopInputs", "climbWindow"})
                EXPECT_TRUE(py_eq(key(owned, name), key(original, name))) << name;
            const Value profile = key(c.choice, "profile");
            const auto [contacts, units] = own_ceiling_contacts(items(key(profile, "contactEvents")),
                                                                items(key(c.choice, "units")));
            const auto again = own_ceiling_contacts(contacts, units);
            EXPECT_TRUE(py_eq(array({array(contacts), array(units)}), array({array(again.first), array(again.second)})));
            Array ceilings;
            for (const Value& contact : contacts)
                if (is(key(contact, "axis"), "Y")) ceilings.push_back(contact);
            EXPECT_EQ(beginning ? 1u : 2u, ceilings.size());
            bool owned_ceilings = true;
            for (const Value& contact : ceilings)
                owned_ceilings = owned_ceilings && is(key(contact, "role"), "ceiling") &&
                                 is(key(contact, "effect"), "ladder_ceiling");
            EXPECT_TRUE(owned_ceilings);
            std::size_t effects = 0;
            for (const Value& u : units)
                if (const Value* e = get(fields(u), "effects")) effects += items(*e).size();
            EXPECT_EQ(ceilings.size(), effects);
            bool climbing = true;
            for (const Value& u : units) climbing = climbing && is(key(u, "type"), "ladder_climb");
            EXPECT_TRUE(climbing);
        }
}

TEST(LadderCeilingTests, OnlyClimbingSuccessorsAreAcceptedAndStopsStayInsideClimbing) {
    const Value contact = ceiling_contact(pkc::ceiling_options(items(json("[[-1, 4, -1, 1, 5, 1]]"))).at(0), 0);
    const Value first = json(R"({"type": "ladder_climb", "start": 0, "end": 1, "hitInputs": [], "stopInputs": [0]})");
    const std::vector<std::optional<std::string>> kinds{"normal", "stepping", "ceiling", "ladder_fall", std::nullopt};
    for (const auto& kind : kinds) {
        SCOPED_TRACE(kind ? *kind : "None");
        Array units{first};
        if (kind)
            units.push_back(object({{"type", text(*kind)}, {"start", integer_value(1)}, {"end", integer_value(2)}}));
        EXPECT_THROW(own_ceiling_contacts({contact}, units), std::invalid_argument);
    }
    Object longer = fields(first);
    put(longer, "end", integer_value(2));
    put(longer, "stopInputs", json("[0, 1]"));
    const auto [contacts, units] = own_ceiling_contacts({contact}, {object(longer)});
    EXPECT_TRUE(py_eq(text("ladder_climb"), key(contacts.at(0), "successorType")));
    EXPECT_TRUE(py_eq(json("[]"), key(units.at(0), "hitInputs")));
    EXPECT_TRUE(py_eq(json("[0, 1]"), key(units.at(0), "stopInputs")));
    EXPECT_THROW(own_ceiling_contacts(contacts, {json(R"({"type": "normal", "start": 0, "end": 2})")}),
                 std::invalid_argument);
}

TEST(LadderCeilingTests, ActualClipAndUnclippedEndpointStopsProduceDistinctHeights) {
    std::vector<std::tuple<bool, bool, Value>> traces;
    for (const bool b : {false, true})
        for (const bool e : {false, true}) traces.emplace_back(b, e, key(key(climbing_case(b, e).event, "schedule"), "trace"));
    const auto trace_of = [&](bool b, bool e) -> const Value& {
        for (const auto& [tb, te, t] : traces)
            if (tb == b && te == e) return t;
        throw std::out_of_range("KeyError");
    };
    const double plane = 4 - f32(1.8);
    const double carry1 = (kClimbCarry - .08) * f32(.98);
    const double carry2 = (carry1 - .08) * f32(.98);
    for (const auto& [beginning, ending, t] : traces) {
        SCOPED_TRACE(std::string("beginning=") + (beginning ? "1" : "0") + " ending=" + (ending ? "1" : "0"));
        const double low = beginning ? plane + kRestCarry : plane;
        const double y3 = low + kClimbCarry;
        const std::vector<double> expected{2, plane, low, y3, y3 + (ending ? carry1 : kClimbCarry)};
        const Array& position = items(key(t, "position"));
        for (std::size_t i = 0; i < std::min(position.size(), expected.size()); ++i)
            EXPECT_TRUE(almost_equal(number(position[i]), expected[i])) << i;
        const Array& velocity = items(key(t, "velocity"));
        EXPECT_TRUE(py_eq(real(beginning ? kRestCarry : kClimbCarry), velocity.at(1)));
        EXPECT_TRUE(py_eq(real(kClimbCarry), velocity.at(2)));
        EXPECT_TRUE(py_eq(real(ending ? carry1 : kClimbCarry), velocity.at(3)));
        EXPECT_TRUE(py_eq(real(ending ? carry2 : carry1), velocity.at(4)));
        EXPECT_TRUE(py_eq(array(flags({!beginning, true, !ending, false})), key(t, "climbRefreshed")));
        bool sneaking = false;
        for (const Value& s : items(key(t, "sneak"))) sneaking = sneaking || py_truthy(s);
        EXPECT_FALSE(sneaking);
    }
    const auto last = [](const Value& t) {
        const Array& p = items(key(t, "position"));
        if (p.empty()) throw std::out_of_range("IndexError");
        return number(p.back());
    };
    EXPECT_LT(last(trace_of(false, true)), last(trace_of(false, false)));
    EXPECT_LT(last(trace_of(true, false)), last(trace_of(false, false)));
}

TEST(LadderCeilingTests, RepeatedPredictionIncludesPrefixesAndRejectsLastClimbInput) {
    const Value schedule = key(climbing_case().event, "schedule");
    const Value box = json("[-1, 4, -1, 1, 5, 1]");
    const auto offsets = [](const Array& sequences) {
        Array out;
        for (const Value& sequence : sequences) {
            Array row;
            for (const Value& c : items(sequence)) row.push_back(key(c, "offset"));
            out.push_back(array(row));
        }
        return array(out);
    };
    const Array sequences = predict_ceiling_sequences(fields(schedule), pkc::ceiling_options({box}).at(0), 0, std::nullopt);
    EXPECT_TRUE(py_eq(json("[[0, 1, 2], [0], [0, 1]]"), offsets(sequences)));
    EXPECT_TRUE(py_eq(json("[[1, 2], [1]]"),
                      offsets(predict_ceiling_sequences(fields(schedule), pkc::ceiling_options({box}).at(0), 1, 3))));
    bool before_last = true;
    for (const Value& s : sequences)
        for (const Value& c : items(s)) before_last = before_last && !py_equal(key(c, "offset"), integer_value(3));
    EXPECT_TRUE(before_last);
    const Value generated = contact_variants({box}, 4, {schedule, schedule}, 0, std::nullopt, {}, 32, 1, {});
    std::vector<std::string> signatures;
    for (const Value& s : items(key(generated, "variants"))) signatures.push_back(contact_signature(items(s)));
    EXPECT_EQ(signatures.size(), std::set<std::string>(signatures.begin(), signatures.end()).size());
    bool three_ceilings = false;
    for (const Value& s : items(key(generated, "variants"))) {
        bool all_y = true;
        for (const Value& c : items(s)) all_y = all_y && is(key(c, "axis"), "Y");
        three_ceilings = three_ceilings || (items(s).size() == 3 && all_y);
    }
    EXPECT_TRUE(three_ceilings);
}

TEST(LadderCeilingTests, NeutralCeilingProviderPreservesProvenanceAndExistingNormalContacts) {
    const Value box = json("[-1, 4, -1, 1, 5, 1]");
    const Array shared = ceiling_opportunities({box}, 2);
    const Array old = contact_opportunities({box}, 2, std::nullopt, true, false);
    EXPECT_TRUE(py_eq(array(old), array(shared)));
    const Value edited = replaced(shared.at(0), {"boxes", "0", "0"}, integer_value(-2));
    EXPECT_TRUE(py_eq(integer_value(-1), items(box).at(0)));  // passes by construction: Values are immutable
    const Value plain = old.at(0);
    EXPECT_TRUE(py_eq(array({plain}),
                      array(own_ceiling_contacts({plain}, {json(R"({"type": "normal", "start": 0, "end": 2})")}).first)));
    (void)edited;
}

TEST(LadderCeilingTests, RegenerationOwnsTheChangedExitAndRejectsDirectFallSuccessor) {
    const Value request = json(R"({"version": 1, "initial": {"position": 0.8, "velocity": )" +
                               float_repr(kClimbCarry) + R"(, "onGround": false},
        "region": {"minY": 0, "maxY": 1}, "entries": [{"family": "front", "firstCandidateState": 0}],
        "finishAtExit": true, "entryDelay": 0, "exitKinds": ["top"], "maxInputs": 5,
        "maxSchedules": 1000, "maxSkeletons": 2000, "maxMaskWork": 30000})");  // tests/support/movement_contacts.small_request
    const Value generated = generate_ladder_schedules(request);
    const Value baseline = key(generated, "schedules");
    const Value box = array({integer_value(-1), real(.95 + f32(1.8)), integer_value(-1), integer_value(2), real(3.5),
                             integer_value(2)});
    const Value mixed = mixed_schedule_pool(request, {box}, items(baseline), 16, 3, {});
    std::optional<Value> found;
    for (const Value& s : items(key(mixed, "schedules"))) {
        if (found || !py_equal(key(s, "exitState"), integer_value(3))) continue;
        bool sneaking = false;
        for (const Value& v : items(key(s, "sneak"))) sneaking = sneaking || py_truthy(v);
        if (sneaking) continue;
        Array labels;
        for (const Value& e : items(key(s, "contactEvents"))) labels.push_back(array({key(e, "offset"), key(e, "axis")}));
        if (py_equal(array(labels), json(R"([[1, "Y"]])"))) found = s;
    }
    ASSERT_TRUE(found) << "StopIteration";
    const Value schedule = *found;
    EXPECT_TRUE(py_eq(integer_value(1), key(items(key(schedule, "ladderCeilingEvents")).at(0), "offset")));
    EXPECT_TRUE(py_eq(text("ladder_climb"), key(items(key(schedule, "ladderCeilingEvents")).at(0), "successorType")));
    EXPECT_TRUE(py_eq(real(kClimbCarry), items(key(key(schedule, "trace"), "velocity")).at(2)));
    const Array phases = ladder_units(fields(schedule), kNull);
    bool climbing = false;
    for (const Value& u : phases)
        climbing = climbing || (is(key(u, "type"), "ladder_climb") && as_int(key(u, "start")) <= 2 &&
                                2 < as_int(key(u, "end")));
    EXPECT_TRUE(climbing);
    Array events = items(key(schedule, "contactEvents"));
    events.push_back(ceiling_contact(pkc::ceiling_options({box}).at(0), 2));
    const Value changed = object(with(fields(schedule), "contactEvents", array(events)));
    EXPECT_THROW(own_schedule_ceilings(changed, kNull), std::invalid_argument);
}

TEST(LadderCeilingTests, SecondLadderContactEffectsAndScheduleOffsetsAgreeAfterRetiming) {
    const Value evidence = current_events(read_json(recorded("experiments/contact-combinations/appended-ladder-ceiling.json")));
    const Value route = key(evidence, "route");
    Program program = empty_program(key(route, "initial"));
    std::int64_t cut = 0;
    for (const Value& source : items(key(route, "ladderEvents"))) {
        Array contacts;
        const std::int64_t exit = as_int(key(key(source, "schedule"), "exitState"));
        for (const Value& c : items(key(route, "contactEvents")))
            if (cut <= as_int(key(c, "offset")) && as_int(key(c, "offset")) < exit) contacts.push_back(c);
        const Value event = replaced(source, {"schedule", "contactEvents"}, array(contacts));
        const Value choice = ladder_event_choice(event, cut);
        EXPECT_FALSE(is_null(choice));
        const Value local_events = key(key(items(key(choice, "ladderEvents")).at(0), "schedule"), "ladderCeilingEvents");
        std::optional<Program> next = append_choice(program, choice_from_value(choice));
        ASSERT_TRUE(next.has_value());  // assertIsNotNone(program)
        program = std::move(*next);
        ASSERT_FALSE(program.ladder_events.empty());
        const Value global_events = key(key(program.ladder_events.back(), "schedule"), "ladderCeilingEvents");
        Array shifted, global;
        for (const Value& e : items(local_events)) shifted.push_back(integer_value(as_int(key(e, "offset")) + cut));
        for (const Value& e : items(global_events)) global.push_back(key(e, "offset"));
        EXPECT_TRUE(py_eq(array(shifted), array(global)));
        cut = program.profile.duration;
    }
    const Value p = to_value(program);
    Array owned;
    for (const Value& c : items(key(key(p, "profile"), "contactEvents")))
        if (py_equal(get_or_null(fields(c), "effect"), text("ladder_ceiling"))) owned.push_back(c);
    Array owned_offsets;
    for (const Value& c : owned) owned_offsets.push_back(key(c, "offset"));
    EXPECT_TRUE(py_eq(json("[20]"), array(owned_offsets)));
    Array effects;
    for (const Value& u : items(key(p, "movementUnits")))
        if (const Value* e = get(fields(u), "effects"))
            for (const Value& effect : items(*e))
                if (is(key(effect, "type"), "ladder_ceiling")) effects.push_back(effect);
    Array starts;
    for (const Value& e : effects) starts.push_back(key(e, "start"));
    EXPECT_TRUE(py_eq(json("[20]"), array(starts)));
    EXPECT_TRUE(py_eq(key(owned.at(0), "ownerRegion"), key(effects.at(0), "region")));
    const Value shifted = shifted_unit(effects.at(0), 7);
    EXPECT_TRUE(py_eq(integer_value(27), key(shifted, "start")));
    EXPECT_TRUE(py_eq(json(R"({"hit": 28, "nextClimb": 28})"), key(shifted, "anchors")));
}

// ---- LadderCeilingNumericalTests (Python skips them without PKC_IPOPT_PYTHON; this one runs no IPOPT)

TEST(LadderCeilingNumericalTests, SavedExamplesMatchFixtureAndPassScalarAndSharedSceneAcceptance) {
    for (const char* name : {"continuous", "beginning-stop", "end-stop", "both-stops"}) {
        SCOPED_TRACE(name);
        const Value evidence = read_json(recorded(std::string("experiments/ladder-climbing-ceiling/") + name + ".json"));
        EXPECT_EQ(as_text(key(evidence, "fixtureSha256")), file_sha256(recorded(as_text(key(evidence, "fixture")))));
        const Value problem = prepare_problem(key(evidence, "problem"));
        const Value candidate = key(evidence, "candidate");
        const Value checked = validate(problem, key(candidate, "yaw"));
        EXPECT_TRUE(py_truthy(key(checked, "feasible")));
        for (const char* field : {"positions", "velocity", "y", "vy", "onGround"})
            EXPECT_TRUE(py_eq(key(checked, field), key(candidate, field))) << field;
        const Object vertical{{"vertical", key(problem, "vertical")}, {"y", key(checked, "y")},
                              {"vy", key(checked, "vy")}, {"onGround", key(checked, "onGround")}};
        EXPECT_TRUE(py_truthy(key(check_geometry(key(evidence, "geometry"), fields(key(evidence, "plan")), fields(candidate),
                                                 vertical, compiler(), 5),
                                  "feasible")));
        EXPECT_TRUE(py_eq(integer_value(py_truthy(key(evidence, "endStop")) ? 10 : 12), key(key(evidence, "plan"), "ticks")));
    }
}

// Disabled: native compile_program rejects ladder events (src/gate.cpp, "native gate preparation does not support
// ladder events"); deferred item N1 ports them, and its Python test stays in the suite until then.
TEST(LadderCeilingNumericalTests, DISABLED_FreshJointSolvesForClimbingAndEachEndpointStopCombination) {
    REQUIRE_WORKER();
    std::map<std::pair<bool, bool>, Value> results;
    for (const bool beginning : {false, true})
        for (const bool ending : {false, true}) {
            SCOPED_TRACE(std::string("beginning=") + (beginning ? "1" : "0") + " ending=" + (ending ? "1" : "0"));
            const CompleteCase c = complete_case(beginning, ending);
            const Value compiled = compile_program(c.scene, c.program, true);
            const Value checks = array(floor_checks(c.scene, {"start", "goal"}, items(key(compiled, "profiles")), nullptr));
            const Value geometry = key(c.scene, "collisionScene");
            const Value result = solve_branches(compiled, checks, geometry, 15, 2);
            EXPECT_TRUE(py_eq(text("feasible"), key(result, "status"))) << canonical_json(get_or_null(fields(result), "termination"));
            const Value best = key(result, "best");
            results[{beginning, ending}] = best;
            EXPECT_TRUE(py_truthy(key(key(best, "geometryCheck"), "feasible")));
            const Value& plan = key(best, "plan");
            const Value& candidate = key(best, "candidate");
            EXPECT_TRUE(py_eq(integer_value(ending ? 10 : 12), key(plan, "ticks")));
            const Array& position = items(key(key(c.scene, "initial"), "position"));
            const Array& velocity = items(key(key(c.scene, "initial"), "velocity"));
            EXPECT_TRUE(py_eq(array({position.at(0), position.at(2)}), items(key(candidate, "positions")).at(0)));
            EXPECT_TRUE(py_eq(array({velocity.at(0), velocity.at(2)}), items(key(candidate, "velocity")).at(0)));
            const Array& y = items(key(candidate, "y"));
            EXPECT_TRUE(py_eq(key(key(key(c.event, "schedule"), "trace"), "position"),
                              array(Array(y.begin(), y.begin() + std::min<std::ptrdiff_t>(5, y.size())))));
            bool sneaking = false;
            for (const Value& v : items(key(plan, "sneak"))) sneaking = sneaking || py_truthy(v);
            EXPECT_FALSE(sneaking);
            EXPECT_TRUE(py_truthy(key(candidate, "feasible")));
            const Object vertical{{"vertical", key(best, "vertical")}, {"y", key(candidate, "y")},
                                  {"vy", key(candidate, "vy")}, {"onGround", key(candidate, "onGround")}};
            for (const std::string mutation : {"missing", "mistimed", "wrong_box", "extra"}) {
                Array contacts = items(key(plan, "sceneContacts"));
                std::optional<std::size_t> selected;  // ceilings[0]
                for (std::size_t i = 0; i < contacts.size() && !selected; ++i)
                    if (py_equal(key(contacts[i], "axis"), integer_value(1)) && py_equal(key(contacts[i], "direction"), integer_value(1)))
                        selected = i;
                if (!selected) throw std::out_of_range("IndexError: ceilings[0]");
                const Value chosen = contacts[*selected];
                if (mutation == "missing") {
                    contacts.erase(contacts.begin() + static_cast<std::ptrdiff_t>(*selected));
                } else if (mutation == "mistimed") {
                    contacts[*selected] = object(with(fields(chosen), "state", integer_value(as_int(key(chosen, "state")) + 1)));
                } else if (mutation == "wrong_box") {
                    Array boxes;
                    for (const Value& box : items(key(chosen, "boxes"))) {
                        Array moved;
                        for (std::size_t i = 0; i < items(box).size(); ++i)
                            moved.push_back(i == 0 || i == 3 ? value(add(num(items(box)[i]), whole(20))) : items(box)[i]);
                        boxes.push_back(array(moved));
                    }
                    contacts[*selected] = object(with(fields(chosen), "boxes", array(boxes)));
                } else {
                    contacts.push_back(object(with(fields(chosen), "state", integer_value(3))));
                }
                const Object broken = with(fields(plan), "sceneContacts", array(contacts));
                const Value checked = check_geometry(geometry, broken, fields(candidate), vertical, compiler(), 5);
                EXPECT_FALSE(py_truthy(key(checked, "feasible"))) << mutation;
            }
        }
    const auto y4 = [&](bool beginning, bool ending) {
        return num(items(key(key(results.at({beginning, ending}), "candidate"), "y")).at(4)).value;
    };
    EXPECT_LT(y4(false, true), y4(false, false));
}

}  // namespace
}  // namespace pkc
