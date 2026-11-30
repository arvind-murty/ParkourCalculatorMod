#include "pkc/validation/numerical.hpp"

#include <algorithm>
#include <chrono>
#include <fstream>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include <cmath>

#include <gtest/gtest.h>

#include "pkc/canonical.hpp"
#include "pkc/movement/contact_combinations.hpp"
#include "pkc/numerics/model.hpp"
#include "pkc/scene/route.hpp"
#include "pkc/scene/static_collision.hpp"
#include "pkc/search/repair.hpp"
#include "schema.hpp"
#include "search/repair_internal.hpp"
#include "support/compiler.hpp"
#include "support/values.hpp"

namespace pkc {
namespace {

using test::json;
using test::key;
using test::json_eq;
using test::number;

using test::read_bytes;

// Recorded paths: movement fixtures under tests/fixtures/movement, experiment files under tests/fixtures.
std::string movement_fixture(const std::string& name) { return std::string(PKC_TEST_FIXTURES) + "/movement/" + name; }
std::string experiment(const std::string& name) { return std::string(PKC_TEST_FIXTURES) + "/" + name; }
Value read_json(const std::string& path) { return loads(read_bytes(path)); }

std::vector<std::int64_t> ints(const Value& list) {
    std::vector<std::int64_t> out;
    for (const Value& v : items(list)) out.push_back(as_int(v));
    return out;
}

double number_at(const Value& list, std::size_t i) { return num(items(list).at(i)).value; }

// Archived contact and case events get `boxes` (contacts also `surface`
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
    if ((json_equal(reason, text("earlier_floor")) || json_equal(reason, text("unplanned_stair"))) && !get(v, "region") &&
        block && is_object(*block) &&
        (get(fields(*block), "bounds") || get(fields(*block), "centerBounds") || get(fields(*block), "_derivedFootprint"))) {
        const auto bounds = center_bounds(fields(*block));
        put(v, "region", array({value(bounds[0]), value(bounds[2]), value(bounds[1]), value(bounds[3])}));
    }
    if (const Value* rows = get(v, "positionConstraints"); rows && is_list(*rows)) {
        bool landing = false;
        for (const Value& r : items(*rows)) landing = landing || json_equal(get_or_null(fields(r), "name"), text("normal:landing"));
        if (landing) {
            Array owners;
            if (const Value* o = get(v, "constraintOwners")) owners = items(*o);
            else owners.assign(items(*rows).size(), integer_value(0));
            Array kept_rows, kept_owners;
            for (std::size_t i = 0; i < std::min(items(*rows).size(), owners.size()); ++i)
                if (!json_equal(get_or_null(fields(items(*rows)[i]), "name"), text("normal:landing"))) {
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

using test::route_compiler;

// The checked y, vy and onGround with the request's vertical.
Object vertical_of(const Value& checked, const Value& request) {
    return Object{{"y", key(checked, "y")},
                  {"vy", key(checked, "vy")},
                  {"onGround", key(checked, "onGround")},
                  {"vertical", key(request, "vertical")}};
}

Value grounded_and_landing(const Value& plan) {  // the plan's grounded flags plus a grounded landing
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
    // schedule refuses the saved route's authored passages (deprecated); they only added walls, not events.
    const Value plan = schedule(object(with(fields(key(best, "route")), "passages", array({}))), ints(key(best, "allocation")));
    EXPECT_TRUE(json_eq(key(key(best, "plan"), "events"), key(plan, "events")));
    const Value timeline = array(gate_timeline(items(key(best, "passages")), items(key(plan, "events"))));
    EXPECT_TRUE(json_eq(key(summary, "blockageTimeline"), timeline));
    const Array& events = items(timeline);
    EXPECT_GT(events.size(), 3u);
    std::vector<std::size_t> wall;
    for (std::size_t i = 0; i < events.size(); ++i)
        if (json_equal(key(events[i], "blockId"), text("wall"))) wall.push_back(i);
    ASSERT_FALSE(wall.empty());
    bool ceiling = false;
    for (std::size_t i = wall.front() + 1; i < wall.back(); ++i)
        ceiling = ceiling || json_equal(key(events[i], "blockId"), text("ceiling"));
    EXPECT_TRUE(ceiling);
    const Value checked = validate(request, key(request, "yaw"));
    EXPECT_TRUE(is_truthy(key(checked, "feasible"))) << canonical_json(checked);
    const Object vertical = vertical_of(checked, request);
    const Value geometry = key(key(result, "scene"), "collisionScene");
    EXPECT_TRUE(is_truthy(key(check_geometry(geometry, fields(plan), fields(checked), vertical, route_compiler(), 3), "feasible")));
}

TEST(BlockRouteWitnessTests, SavedObstacleRoutesPassNumericalAndSharedSweptCollisionChecks) {
    const std::string artifacts = experiment("obstacle-avoidance/");
    const Value summaries = read_json(artifacts + "summary.json");
    const SolveHooks compiler = route_compiler();
    for (const auto& [label, summary] : fields(summaries)) {
        SCOPED_TRACE(label);
        const std::string fixture = movement_fixture(as_text(key(summary, "fixture")));
        EXPECT_EQ(as_text(key(summary, "fixtureSha256")), sha256_hex(read_bytes(fixture)));
        const Value result = current_events(read_json(artifacts + label + "-result.json"));
        EXPECT_TRUE(json_eq(key(summary, "status"), key(result, "status")));
        if (as_text(key(summary, "status")) == "unknown") {
            EXPECT_TRUE(is_null(key(result, "best")));
            continue;
        }
        const Value request = prepare_problem(read_json(artifacts + label + "-request.json"));
        EXPECT_EQ(as_text(key(summary, "fullProblemHash")), fingerprint(request));
        const Value best = key(result, "best");
        const Value yaw = key(key(best, "candidate"), "yaw");
        const Value checked = validate(request, yaw);
        EXPECT_TRUE(is_truthy(key(checked, "feasible"))) << canonical_json(checked);
        // schedule refuses the saved route's authored passages (deprecated): they only added the blockage walls, so the
        // plan is rebuilt without them and the yaw is checked against its walls plus the saved plan's blockage rows.
        const Value saved = key(best, "plan");
        const Value plan = schedule(object(with(fields(key(best, "route")), "passages", array({}))), ints(key(best, "allocation")));
        EXPECT_TRUE(json_eq(key(saved, "events"), key(plan, "events")));
        EXPECT_TRUE(json_eq(key(saved, "ticks"), key(plan, "ticks")));
        Array walls = items(key(plan, "walls"));
        std::size_t blockage = 0;
        for (const Value& wall : items(key(saved, "walls")))
            if (as_text(key(wall, "name")).rfind("blockage:", 0) == 0) {
                walls.push_back(wall);
                ++blockage;
            }
        EXPECT_EQ(is_truthy(get_or_null(fields(key(best, "route")), "passages")), blockage > 0);
        EXPECT_EQ(items(key(saved, "walls")).size(), items(key(plan, "walls")).size() + blockage);
        const Value rebuilt = validate(prepare_problem(object(with(fields(request), "walls", array(walls)))), yaw);
        EXPECT_TRUE(is_truthy(key(rebuilt, "feasible"))) << canonical_json(rebuilt);
        EXPECT_TRUE(json_eq(key(summary, "ticks"), key(plan, "ticks")));
        EXPECT_TRUE(json_eq(grounded_and_landing(plan), key(checked, "onGround")));
        EXPECT_TRUE(json_eq(json("[]"), array(contact_conflicts(items(key(best, "contactChecks")), fields(plan), fields(checked)))));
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
        EXPECT_TRUE(is_truthy(key(geometry, "feasible"))) << canonical_json(geometry);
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
        EXPECT_TRUE(is_truthy(key(checked, "feasible"))) << canonical_json(checked);
        const Value plan = key(best, "plan");
        EXPECT_TRUE(json_eq(grounded_and_landing(plan), key(checked, "onGround")));
        EXPECT_TRUE(json_eq(key(candidate, "y"), key(checked, "y")));
        EXPECT_TRUE(json_eq(json("[]"), array(contact_conflicts(items(key(best, "contactChecks")), fields(plan), fields(checked)))));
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
            if (is_truthy(jump[i])) jump_inputs.push_back(integer_value(static_cast<std::int64_t>(i)));
        EXPECT_TRUE(json_eq(key(summary, "jumpInputs"), array(jump_inputs)));
        EXPECT_TRUE(json_eq(key(summary, "ticks"), key(plan, "ticks")));
        EXPECT_TRUE(json_eq(key(summary, "airtimes"), key(route, "airtimes")));
        Array kinds;
        for (const Value& p : items(key(best, "profiles"))) kinds.push_back(key(p, "profileKind"));
        EXPECT_TRUE(json_eq(key(summary, "profileKinds"), array(kinds)));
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
        EXPECT_TRUE(is_truthy(key(checked, "feasible"))) << canonical_json(checked);
        const Value plan = key(best, "plan");
        EXPECT_TRUE(json_eq(grounded_and_landing(plan), key(checked, "onGround")));
        EXPECT_TRUE(json_eq(key(candidate, "y"), key(checked, "y")));
        EXPECT_TRUE(json_eq(json("[]"), array(contact_conflicts(items(key(best, "contactChecks")), fields(plan), fields(checked)))));
        const Value route = key(best, "route");
        const Value positions = key(checked, "positions");
        for (const Value& check : items(key(plan, "supportChecks"))) {
            const Array& row = items(check);
            EXPECT_TRUE(block_supports(route, as_int(row.at(1)), items(positions).at(static_cast<std::size_t>(as_int(row.at(0)))),
                                       as_text(row.at(2))));
        }
        EXPECT_TRUE(json_eq(key(summary, "airtimes"), key(route, "airtimes")));
        Array kinds;
        for (const Value& p : items(key(best, "profiles"))) kinds.push_back(key(p, "profileKind"));
        EXPECT_TRUE(json_eq(key(summary, "profileKinds"), array(kinds)));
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
        EXPECT_TRUE(is_truthy(key(checked, "feasible"))) << canonical_json(checked);
        const Value plan = key(best, "plan");
        Array grounded = items(key(plan, "grounded"));
        grounded.push_back(boolean(true));
        EXPECT_TRUE(json_eq(array(grounded), key(checked, "onGround")));
        const Value block_ids = key(best, "blockIds");
        const Value scene = key(result, "scene");
        ASSERT_FALSE(items(block_ids).empty());
        EXPECT_TRUE(json_eq(key(scene, "startBlock"), items(block_ids).front()));
        EXPECT_TRUE(json_eq(key(scene, "goalBlock"), items(block_ids).back()));
        bool f_wall = false;
        for (const Value& w : items(key(request, "walls"))) f_wall = f_wall || json_equal(key(w, "mode"), text("F"));
        EXPECT_FALSE(f_wall);
        const Value route = key(best, "route");
        const Value inputs = key(route, "inputs");
        EXPECT_TRUE(is_truthy(key(inputs, "force45")));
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
    EXPECT_TRUE(is_truthy(key(result, "feasible"))) << canonical_json(result);
    EXPECT_LE(num(key(result, "violation")).value, 1e-7);
    EXPECT_TRUE(json_eq(json("130"), key(request, "ticks")));
    const Value walls = key(request, "walls");
    EXPECT_EQ(166u, items(walls).size());
    bool xz = true;
    for (const Value& w : items(walls)) xz = xz && (json_equal(key(w, "mode"), text("X")) || json_equal(key(w, "mode"), text("Z")));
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
    EXPECT_TRUE(json_eq(json("12"), key(summary, "groundRunTicks")));
    EXPECT_FALSE(is_truthy(key(summary, "minimumProven")));
}

// wall_slacks reads each wall at validate's replay with validate's own residual: a wall whose rhs is its left side
// there has zero slack in every mode, and no saved wall is violated by more than validate's worst violation.
TEST(WallSlackTests, SlacksAreTheReplayedResidualsWithTheirComparisonSign) {
    const std::string folder = experiment("interleaved-blockages/");
    const Value request = prepare_problem(read_json(folder + "request.json"));
    const Value checked = validate(request, key(request, "yaw"));
    const Array& positions = items(key(checked, "positions"));
    const Array& yaw = items(key(checked, "yaw"));
    const Value at3 = items(positions.at(3)).at(0), at5 = items(positions.at(5)).at(1);
    const double dxz = std::fabs(number(items(positions.at(3)).at(0)) - number(items(positions.at(5)).at(0))) -
                       std::fabs(number(items(positions.at(3)).at(1)) - number(items(positions.at(5)).at(1)));
    Array walls = items(key(request, "walls"));
    const std::size_t saved = walls.size();
    walls.push_back(json(R"({"mode": "X", "t1": 3, "cmp": "GE", "op": "PLUS"})"));
    walls.push_back(json(R"({"mode": "Z", "t1": 5, "cmp": "LE", "op": "PLUS"})"));
    walls.push_back(json(R"({"mode": "F", "t1": 2, "cmp": "EQ", "op": "PLUS"})"));
    walls.push_back(json(R"({"mode": "DXZ", "t1": 3, "t2": 5, "cmp": "GE", "op": "PLUS"})"));
    const Value rhs[] = {at3, at5, yaw.at(2), real(dxz)};
    for (std::size_t i = 0; i < 4; ++i) walls[saved + i] = object(with(fields(walls[saved + i]), "rhs", rhs[i]));
    const Value slacks = wall_slacks(object(with(fields(request), "walls", array(walls))), key(checked, "positions"),
                                     key(checked, "yaw"));
    ASSERT_EQ(walls.size(), items(slacks).size());
    for (std::size_t i = 0; i < 4; ++i) EXPECT_EQ(0., number(items(slacks).at(saved + i))) << i;
    const double violation = number(key(checked, "violation"));
    for (std::size_t i = 0; i < saved; ++i) EXPECT_GE(number(items(slacks).at(i)), -violation) << i;
}

}  // namespace
}  // namespace pkc
