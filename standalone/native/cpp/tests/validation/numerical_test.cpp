#include "pkc/validation/numerical.hpp"

#include <algorithm>
#include <chrono>
#include <fstream>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include <gtest/gtest.h>

#include "pkc/canonical.hpp"
#include "pkc/movement/contact_combinations.hpp"
#include "pkc/numerics/model.hpp"
#include "pkc/scene/route.hpp"
#include "pkc/scene/static_collision.hpp"
#include "pkc/search/repair.hpp"
#include "schema.hpp"
#include "search/repair_internal.hpp"
#include "support/values.hpp"

namespace pkc {
namespace {

using test::json;
using test::key;
using test::py_eq;

std::string read_bytes(const std::string& path) {
    std::ifstream in(path, std::ios::binary);
    if (!in) throw std::runtime_error("cannot read " + path);
    std::ostringstream out;
    out << in.rdbuf();
    return out.str();
}

// tests/support/paths.AUTONOMY_DATA: 'fixtures/...' is tests/fixtures/movement, 'experiments/...' is research.
std::string movement_fixture(const std::string& name) { return std::string(PKC_TEST_FIXTURES) + "/movement/" + name; }
std::string experiment(const std::string& name) { return std::string(PKC_TEST_FIXTURES) + "/../../research/" + name; }
Value read_json(const std::string& path) { return loads(read_bytes(path)); }

std::vector<std::int64_t> ints(const Value& list) {
    std::vector<std::int64_t> out;
    for (const Value& v : items(list)) out.push_back(as_int(v));
    return out;
}

double number_at(const Value& list, std::size_t i) { return num(items(list).at(i)).value; }

// tests/support/archived_events.current_events: archived contact and case events get `boxes` (contacts also `surface`
// and `regions`), profiles their `duration`, earlier floors their `region`, and landing rows leave positionConstraints.
Value current_events(const Value& input, const Value& clearance = kNull) {
    if (is_list(input)) {
        Array out;
        for (const Value& item : items(input)) out.push_back(current_events(item, clearance));
        return array(out);
    }
    if (!is_object(input)) return input;
    Object v = fields(input);
    if (get(v, "airtime") && !get(v, "postExitTicks")) {
        const Value airtime = at(v, "airtime");
        erase(v, "airtime");
        put(v, "duration", airtime);
    }
    if (get(v, "box") && ((get(v, "axis") && get(v, "direction") && get(v, "offset")) || get(v, "case"))) {
        const Value box = at(v, "box");
        erase(v, "box");
        put(v, "boxes", array({box}));
        if (!get(v, "case")) {
            const std::string axis = as_text(at(v, "axis"));
            const int index = axis == "X" ? 0 : axis == "Y" ? 1 : axis == "Z" ? 2 : throw std::invalid_argument("axis");
            put(v, "surface", kNull);
            put(v, "regions", array({expanded_face(items(box), index, is_null(clearance) ? flt(kSolverMargin) : num(clearance))}));
        }
    }
    const Value& reason = get_or_null(v, "reason");
    const Value* block = get(v, "block");
    if ((py_equal(reason, text("earlier_floor")) || py_equal(reason, text("unplanned_stair"))) && !get(v, "region") &&
        block && is_object(*block) &&
        (get(fields(*block), "bounds") || get(fields(*block), "centerBounds") || get(fields(*block), "_derivedFootprint"))) {
        const auto bounds = center_bounds(fields(*block));
        put(v, "region", array({value(bounds[0]), value(bounds[2]), value(bounds[1]), value(bounds[3])}));
    }
    if (const Value* rows = get(v, "positionConstraints"); rows && is_list(*rows)) {
        bool landing = false;
        for (const Value& r : items(*rows)) landing = landing || py_equal(get_or_null(fields(r), "name"), text("normal:landing"));
        if (landing) {
            Array owners;
            if (const Value* o = get(v, "constraintOwners")) owners = items(*o);
            else owners.assign(items(*rows).size(), integer_value(0));
            Array kept_rows, kept_owners;
            for (std::size_t i = 0; i < std::min(items(*rows).size(), owners.size()); ++i)
                if (!py_equal(get_or_null(fields(items(*rows)[i]), "name"), text("normal:landing"))) {
                    kept_rows.push_back(items(*rows)[i]);
                    kept_owners.push_back(owners[i]);
                }
            const bool has_owners = get(v, "constraintOwners") != nullptr;
            put(v, "positionConstraints", array(kept_rows));
            if (has_owners) put(v, "constraintOwners", array(kept_owners));
        }
    }
    for (auto& [name, item] : v) item = current_events(item, clearance);
    return object(v);
}

bool block_supports(const Value& route, std::int64_t block, const Value& position, const std::string& kind) {
    const Value blocks = key(route, "blocks");
    return supports(fields(items(blocks).at(static_cast<std::size_t>(block))), number_at(position, 0), number_at(position, 1),
                    kind);
}

// PythonCompiler.check_scene under PKC_NATIVE_CORE, with _exchange's budget check, as check_geometry calls it.
SolveHooks python_compiler() {
    SolveHooks h;
    h.check_scene = [](const Value& geometry, const Value& positions, const Value& movement, const Value& ground,
                       double seconds, const Value& contacts, const Object& contract) {
        for (const auto& [name, _] : contract)
            if (name != "sneak" && name != "ladderTicks" && name != "velocities" && name != "friction")
                throw std::invalid_argument("Unsupported scene contract");
        const auto deadline = std::chrono::steady_clock::now() + std::chrono::duration_cast<std::chrono::steady_clock::duration>(
                                                                      std::chrono::duration<double>(seconds));
        Object message{{"action", text("sceneCheck")}, {"scene", geometry},        {"positions", positions},
                       {"movement", movement},         {"expectedGround", ground},
                       {"contacts", py_truthy(contacts) ? contacts : array({})}};
        for (const auto& [name, v] : contract) put(message, name, v);
        const Value result = check_scene(object(message), seconds);
        if (std::chrono::steady_clock::now() > deadline) throw Timeout("Movement coefficient compilation exceeded the budget");
        return result;
    };
    return h;
}

// {key: checked[key] for key in ('y', 'vy', 'onGround')} plus vertical=request['vertical'].
Object vertical_of(const Value& checked, const Value& request) {
    return Object{{"y", key(checked, "y")},
                  {"vy", key(checked, "vy")},
                  {"onGround", key(checked, "onGround")},
                  {"vertical", key(request, "vertical")}};
}

Value grounded_and_landing(const Value& plan) {  // plan['grounded'] + [True]
    Array grounded = items(key(plan, "grounded"));
    grounded.push_back(boolean(true));
    return array(grounded);
}

TEST(BlockRouteWitnessTests, SavedInterleavingReplaysWithSharedCollisionChecks) {
    const std::string folder = experiment("interleaved-blockages/");
    const Value summary = read_json(folder + "summary.json");
    const Value result = current_events(read_json(folder + "result.json"));
    const Value request = prepare_problem(read_json(folder + "request.json"));
    EXPECT_EQ(as_text(key(summary, "fixtureSha256")), sha256_hex(read_bytes(movement_fixture(as_text(key(summary, "fixture"))))));
    EXPECT_EQ(as_text(key(summary, "fullProblemHash")), fingerprint(request));
    const Value best = key(result, "best");
    const Value plan = schedule(key(best, "route"), ints(key(best, "allocation")));
    const Value timeline = array(gate_timeline(items(key(best, "passages")), items(key(plan, "events"))));
    EXPECT_TRUE(py_eq(key(summary, "blockageTimeline"), timeline));
    const Array& events = items(timeline);
    EXPECT_GT(events.size(), 3u);
    std::vector<std::size_t> wall;
    for (std::size_t i = 0; i < events.size(); ++i)
        if (py_equal(key(events[i], "blockId"), text("wall"))) wall.push_back(i);
    ASSERT_FALSE(wall.empty());
    bool ceiling = false;
    for (std::size_t i = wall.front() + 1; i < wall.back(); ++i)
        ceiling = ceiling || py_equal(key(events[i], "blockId"), text("ceiling"));
    EXPECT_TRUE(ceiling);
    const Value checked = validate(request, key(request, "yaw"));
    EXPECT_TRUE(py_truthy(key(checked, "feasible"))) << canonical_json(checked);
    const Object vertical = vertical_of(checked, request);
    const Value geometry = key(key(result, "scene"), "collisionScene");
    EXPECT_TRUE(py_truthy(key(check_geometry(geometry, fields(plan), fields(checked), vertical, python_compiler(), 3), "feasible")));
}

TEST(BlockRouteWitnessTests, SavedObstacleRoutesPassNumericalAndSharedSweptCollisionChecks) {
    const std::string artifacts = experiment("obstacle-avoidance/");
    const Value summaries = read_json(artifacts + "summary.json");
    const SolveHooks compiler = python_compiler();
    for (const auto& [label, summary] : fields(summaries)) {
        SCOPED_TRACE(label);
        const std::string fixture = movement_fixture(as_text(key(summary, "fixture")));
        EXPECT_EQ(as_text(key(summary, "fixtureSha256")), sha256_hex(read_bytes(fixture)));
        const Value result = current_events(read_json(artifacts + label + "-result.json"));
        EXPECT_TRUE(py_eq(key(summary, "status"), key(result, "status")));
        if (as_text(key(summary, "status")) == "unknown") {
            EXPECT_TRUE(is_null(key(result, "best")));
            continue;
        }
        const Value request = prepare_problem(read_json(artifacts + label + "-request.json"));
        EXPECT_EQ(as_text(key(summary, "fullProblemHash")), fingerprint(request));
        const Value best = key(result, "best");
        const Value yaw = key(key(best, "candidate"), "yaw");
        const Value checked = validate(request, yaw);
        EXPECT_TRUE(py_truthy(key(checked, "feasible"))) << canonical_json(checked);
        const Value plan = schedule(key(best, "route"), ints(key(best, "allocation")));
        const Value rebuilt = validate(prepare_problem(object(with(fields(request), "walls", key(plan, "walls")))), yaw);
        EXPECT_TRUE(py_truthy(key(rebuilt, "feasible"))) << canonical_json(rebuilt);
        EXPECT_TRUE(py_eq(key(summary, "ticks"), key(plan, "ticks")));
        EXPECT_TRUE(py_eq(grounded_and_landing(plan), key(checked, "onGround")));
        EXPECT_TRUE(py_eq(json("[]"), array(contact_conflicts(items(key(best, "contactChecks")), fields(plan), fields(checked)))));
        const Value route = key(best, "route");
        const Value positions = key(checked, "positions");
        for (const Value& check : items(key(plan, "supportChecks"))) {
            const Array& row = items(check);
            EXPECT_TRUE(block_supports(route, as_int(row.at(1)), items(positions).at(static_cast<std::size_t>(as_int(row.at(0)))),
                                       as_text(row.at(2))));
        }
        for (const Value& check : items(key(plan, "exitChecks"))) {
            const Array& row = items(check);
            EXPECT_FALSE(block_supports(route, as_int(row.at(1)), items(positions).at(static_cast<std::size_t>(as_int(row.at(0)))),
                                        "run"));
        }
        const Object vertical = vertical_of(checked, request);
        const Value geometry =
            check_geometry(key(key(result, "scene"), "collisionScene"), fields(plan), fields(checked), vertical, compiler, 3);
        EXPECT_TRUE(py_truthy(key(geometry, "feasible"))) << canonical_json(geometry);
    }
}

TEST(BlockRouteWitnessTests, SavedRunoffsValidateNoJumpPhysicsAndActualSourceExits) {
    const std::string artifacts = experiment("runoff-profiles/");
    const Value summaries = read_json(artifacts + "summary.json");
    for (const auto& [label, summary] : fields(summaries)) {
        SCOPED_TRACE(label);
        const Value request = prepare_problem(read_json(artifacts + label + "-request.json"));
        const Value result = current_events(read_json(artifacts + label + "-result.json"));
        const std::string fixture = movement_fixture(as_text(key(summary, "fixture")));
        EXPECT_EQ(as_text(key(summary, "fixtureSha256")), sha256_hex(read_bytes(fixture)));
        EXPECT_EQ(as_text(key(summary, "fullProblemHash")), fingerprint(request));
        const Value best = key(result, "best");
        const Value candidate = key(best, "candidate");
        const Value checked = validate(request, key(candidate, "yaw"));
        EXPECT_TRUE(py_truthy(key(checked, "feasible"))) << canonical_json(checked);
        const Value plan = key(best, "plan");
        EXPECT_TRUE(py_eq(grounded_and_landing(plan), key(checked, "onGround")));
        EXPECT_TRUE(py_eq(key(candidate, "y"), key(checked, "y")));
        EXPECT_TRUE(py_eq(json("[]"), array(contact_conflicts(items(key(best, "contactChecks")), fields(plan), fields(checked)))));
        const Value route = key(best, "route");
        const Value positions = key(checked, "positions");
        for (const Value& check : items(key(plan, "supportChecks"))) {
            const Array& row = items(check);
            EXPECT_TRUE(block_supports(route, as_int(row.at(1)), items(positions).at(static_cast<std::size_t>(as_int(row.at(0)))),
                                       as_text(row.at(2))));
        }
        for (const Value& check : items(key(plan, "exitChecks"))) {
            const Array& row = items(check);
            EXPECT_FALSE(block_supports(route, as_int(row.at(1)), items(positions).at(static_cast<std::size_t>(as_int(row.at(0)))),
                                        "run"));
        }
        Array jump_inputs;
        const Array& jump = items(key(plan, "jump"));
        for (std::size_t i = 0; i < jump.size(); ++i)
            if (py_truthy(jump[i])) jump_inputs.push_back(integer_value(static_cast<std::int64_t>(i)));
        EXPECT_TRUE(py_eq(key(summary, "jumpInputs"), array(jump_inputs)));
        EXPECT_TRUE(py_eq(key(summary, "ticks"), key(plan, "ticks")));
        EXPECT_TRUE(py_eq(key(summary, "airtimes"), key(route, "airtimes")));
        Array kinds;
        for (const Value& p : items(key(best, "profiles"))) kinds.push_back(key(p, "profileKind"));
        EXPECT_TRUE(py_eq(key(summary, "profileKinds"), array(kinds)));
        const Array& events = items(key(plan, "events"));
        const Array& profiles = items(key(best, "profiles"));
        const Array& jump_velocity = items(key(key(request, "vertical"), "jumpVelocity"));
        for (std::size_t i = 0; i < std::min(events.size(), profiles.size()); ++i) {
            if (as_text(key(profiles[i], "profileKind")) != "run_off") continue;
            const std::size_t from = std::min<std::size_t>(as_int(key(events[i], "jump")), jump_velocity.size());
            const std::size_t to = std::min<std::size_t>(as_int(key(events[i], "landing")), jump_velocity.size());
            bool none = true;
            for (std::size_t t = from; t < to; ++t) none = none && is_null(jump_velocity[t]);
            EXPECT_TRUE(none);
        }
    }
}

TEST(BlockRouteWitnessTests, SavedHeightAndStairRoutesIncludeValidRetimedYContacts) {
    const std::string artifacts = experiment("height-and-stairs/");
    const Value summaries = read_json(artifacts + "summary.json");
    for (const auto& [label, summary] : fields(summaries)) {
        SCOPED_TRACE(label);
        const Value request = prepare_problem(read_json(artifacts + label + "-request.json"));
        const Value result = current_events(read_json(artifacts + label + "-result.json"));
        const std::string fixture = movement_fixture(as_text(key(summary, "fixture")));
        EXPECT_EQ(as_text(key(summary, "fixtureSha256")), sha256_hex(read_bytes(fixture)));
        EXPECT_EQ(as_text(key(summary, "fullProblemHash")), fingerprint(request));
        const Value best = key(result, "best");
        const Value candidate = key(best, "candidate");
        const Value checked = validate(request, key(candidate, "yaw"));
        EXPECT_TRUE(py_truthy(key(checked, "feasible"))) << canonical_json(checked);
        const Value plan = key(best, "plan");
        EXPECT_TRUE(py_eq(grounded_and_landing(plan), key(checked, "onGround")));
        EXPECT_TRUE(py_eq(key(candidate, "y"), key(checked, "y")));
        EXPECT_TRUE(py_eq(json("[]"), array(contact_conflicts(items(key(best, "contactChecks")), fields(plan), fields(checked)))));
        const Value route = key(best, "route");
        const Value positions = key(checked, "positions");
        for (const Value& check : items(key(plan, "supportChecks"))) {
            const Array& row = items(check);
            EXPECT_TRUE(block_supports(route, as_int(row.at(1)), items(positions).at(static_cast<std::size_t>(as_int(row.at(0)))),
                                       as_text(row.at(2))));
        }
        EXPECT_TRUE(py_eq(key(summary, "airtimes"), key(route, "airtimes")));
        Array kinds;
        for (const Value& p : items(key(best, "profiles"))) kinds.push_back(key(p, "profileKind"));
        EXPECT_TRUE(py_eq(key(summary, "profileKinds"), array(kinds)));
    }
}

TEST(BlockRouteWitnessTests, SavedRoutesValidateHorizontallyVerticallyAndOnActualSupports) {
    const std::string artifacts = experiment("block-route-search/");
    const Value summaries = read_json(artifacts + "summary.json");
    for (const auto& [label, summary] : fields(summaries)) {
        SCOPED_TRACE(label);
        const Value request = prepare_problem(read_json(artifacts + label + "-request.json"));
        const Value result = current_events(read_json(artifacts + label + "-result.json"));
        const Value vertical = read_json(artifacts + label + "-vertical.json");
        const std::string fixture = movement_fixture(as_text(key(summary, "fixture")));
        EXPECT_EQ(as_text(key(summary, "fixtureSha256")), sha256_hex(read_bytes(fixture)));
        const Value best = key(result, "best");
        EXPECT_EQ(as_text(key(best, "problemHash")), fingerprint(request));
        const Value full = prepare_problem(object(with(fields(request), "vertical", vertical)));
        EXPECT_EQ(as_text(key(summary, "withVerticalHash")), fingerprint(full));
        const Value candidate = key(best, "candidate");
        const Value checked = validate(full, key(candidate, "yaw"));
        EXPECT_TRUE(py_truthy(key(checked, "feasible"))) << canonical_json(checked);
        const Value plan = key(best, "plan");
        Array grounded = items(key(plan, "grounded"));
        grounded.push_back(boolean(true));
        EXPECT_TRUE(py_eq(array(grounded), key(checked, "onGround")));
        const Value block_ids = key(best, "blockIds");
        const Value scene = key(result, "scene");
        ASSERT_FALSE(items(block_ids).empty());
        EXPECT_TRUE(py_eq(key(scene, "startBlock"), items(block_ids).front()));
        EXPECT_TRUE(py_eq(key(scene, "goalBlock"), items(block_ids).back()));
        bool f_wall = false;
        for (const Value& w : items(key(request, "walls"))) f_wall = f_wall || py_equal(key(w, "mode"), text("F"));
        EXPECT_FALSE(f_wall);
        const Value route = key(best, "route");
        const Value inputs = key(route, "inputs");
        EXPECT_TRUE(py_truthy(key(inputs, "force45")));
        const Value positions = key(checked, "positions");
        for (const Value& check : items(key(plan, "supportChecks"))) {
            const Array& row = items(check);
            EXPECT_TRUE(block_supports(route, as_int(row.at(1)), items(positions).at(static_cast<std::size_t>(as_int(row.at(0)))),
                                       as_text(row.at(2))));
        }
    }
}

TEST(FullRouteWitnessTests, FullLinkcraft0To16SolutionIsIndependentlyValid) {
    const std::string artifacts = experiment("linkcraft11-j0-j16/");
    const Value request = prepare_problem(read_json(artifacts + "request.json"));
    const Value saved = read_json(artifacts + "solution.json");
    const Value summary = read_json(artifacts + "summary.json");
    const Value route = prepare_route(read_json(movement_fixture("linkcraft11-j0-j16.json")));
    const Value candidate = key(saved, "candidate");
    const Value result = validate(request, key(candidate, "yaw"));
    EXPECT_TRUE(py_truthy(key(result, "feasible"))) << canonical_json(result);
    EXPECT_LE(num(key(result, "violation")).value, 1e-7);
    EXPECT_TRUE(py_eq(json("130"), key(request, "ticks")));
    const Value walls = key(request, "walls");
    EXPECT_EQ(166u, items(walls).size());
    bool xz = true;
    for (const Value& w : items(walls)) xz = xz && (py_equal(key(w, "mode"), text("X")) || py_equal(key(w, "mode"), text("Z")));
    EXPECT_TRUE(xz);
    EXPECT_EQ(as_text(key(saved, "problemHash")), fingerprint(request));
    const Value plan = schedule(route, ints(key(summary, "allocation")));
    const Value positions = key(result, "positions");
    for (const Value& check : items(key(plan, "supportChecks"))) {
        const Array& row = items(check);
        EXPECT_TRUE(block_supports(route, as_int(row.at(1)), items(positions).at(static_cast<std::size_t>(as_int(row.at(0)))),
                                   as_text(row.at(2))))
            << canonical_json(check);
    }
    for (const Value& check : items(key(plan, "exitChecks"))) {
        const Array& row = items(check);
        EXPECT_FALSE(block_supports(route, as_int(row.at(1)), items(positions).at(static_cast<std::size_t>(as_int(row.at(0)))),
                                    "run"));
    }
    EXPECT_TRUE(py_eq(json("12"), key(summary, "groundRunTicks")));
    EXPECT_FALSE(py_truthy(key(summary, "minimumProven")));
}

}  // namespace
}  // namespace pkc
