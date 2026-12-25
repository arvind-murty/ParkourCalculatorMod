#include "pkc/numerics/model.hpp"

#include <cmath>
#include <string>

#include <gtest/gtest.h>

#include "pkc/validation/numerical.hpp"
#include "pkc/vertical.hpp"
#include "schema.hpp"
#include "support/numerics.hpp"
#include "support/values.hpp"
#include "validation/numerical_internal.hpp"

namespace pkc {
namespace {

using test::json;
using test::key;
using test::problem;
using test::json_eq;
using test::repeated;

const double kRestCarry = -kGravity * kYDrag;  // the vertical carry at rest

// A copy of the object with `changes` set.
Value updated(const Value& row, std::initializer_list<std::pair<const char*, Value>> changes) {
    Object out = fields(row);
    for (const auto& [name, v] : changes) put(out, name, v);
    return object(out);
}

Value check(const Object& request, const Value& yaw) {
    return to_value(validate(prepare_problem(object(request)), nums(yaw)));
}

using test::number;
const Value& at2(const Value& rows, std::size_t i, std::size_t j) { return items(items(rows)[i])[j]; }
using test::almost_equal;

// ---- ModelTests

TEST(ModelTests, ExternalProvenanceDoesNotEnterTheProblemOrFingerprint) {
    Object request = problem();
    const Problem original = prepare_problem(object(request));
    put(request, "source", json(R"({"startTick": 136, "description": "capture"})"));
    const Problem imported = prepare_problem(object(request));
    EXPECT_TRUE(json_eq(to_value(original), to_value(imported)));
    EXPECT_EQ(fingerprint(original), fingerprint(imported));
    EXPECT_TRUE(get(request, "source"));
    put(request, "unknownSetting", boolean(true));
    EXPECT_THROW(prepare_problem(object(request)), std::invalid_argument);
}

TEST(ModelTests, ContinuousCarryAndInertiaAreDistinct) {
    Object request = problem();
    put(request, "velocity", json("[0.004, 0.2]"));
    const Value free = check(request, json("[0, 0]"));
    put(request, "threshold", real(0.005));
    const Value zeroed = check(request, json("[0, 0]"));
    EXPECT_TRUE(almost_equal(number(at2(key(free, "positions"), 2, 0)), 0.006));
    EXPECT_TRUE(json_eq(integer_value(0), at2(key(zeroed, "positions"), 2, 0)));
    EXPECT_TRUE(json_eq(at2(key(free, "positions"), 2, 1), at2(key(zeroed, "positions"), 2, 1)));
}

TEST(ModelTests, ContactResetsOnlyNormalVelocity) {
    Object request = problem();
    put(request, "contacts", json(R"([{"state": 1, "axis": 0, "plane": 0.05, "direction": 1}])"));
    const Value result = check(request, json("[0, 0]"));
    EXPECT_TRUE(is_truthy(key(result, "feasible")));
    EXPECT_TRUE(json_eq(real(0.05), at2(key(result, "positions"), 1, 0)));
    EXPECT_TRUE(json_eq(real(0.05), at2(key(result, "positions"), 2, 0)));
    EXPECT_TRUE(json_eq(integer_value(0), at2(key(result, "velocity"), 1, 0)));
    EXPECT_TRUE(almost_equal(number(at2(key(result, "positions"), 2, 1)), 0.3));
}

TEST(ModelTests, SubtoleranceMissedContactNeverResetsVelocity) {
    Object request = problem();
    put(request, "contacts", json(R"([{"state": 1, "axis": 0, "plane": 0.100000001, "direction": 1}])"));
    const Value result = check(request, json("[0, 0]"));
    EXPECT_FALSE(is_truthy(key(result, "feasible")));
    EXPECT_EQ(1u, items(key(result, "missedContacts")).size());
    EXPECT_TRUE(almost_equal(number(at2(key(result, "velocity"), 1, 0)), 0.05));
    EXPECT_TRUE(almost_equal(number(at2(key(result, "positions"), 2, 0)), 0.15));
}

TEST(ModelTests, ContactFromWrongSideIsRejected) {
    Object request = problem();
    put(request, "position", json("[0.2, 0.0]"));
    put(request, "contacts", json(R"([{"state": 1, "axis": 0, "plane": 0.1, "direction": 1}])"));
    const Value result = check(request, json("[0, 0]"));
    EXPECT_FALSE(is_truthy(key(result, "feasible")));
    EXPECT_EQ(1u, items(key(result, "wrongSideContacts")).size());
}

TEST(ModelTests, FixedPatternIsCheckedAgainstAutomaticThreshold) {
    Object request = problem();
    put(request, "threshold", real(0.005));
    put(request, "velocity", json("[0.004, 0.2]"));
    put(request, "inertiaPattern", json("[[0, 1], [0, 1]]"));
    EXPECT_TRUE(is_truthy(key(check(request, json("[0, 0]")), "feasible")));
    put(request, "inertiaPattern", json("[[1, 1], [0, 1]]"));
    const Value result = check(request, json("[0, 0]"));
    EXPECT_FALSE(is_truthy(key(result, "feasible")));
    EXPECT_TRUE(json_eq(integer_value(0), key(items(key(result, "patternMismatches"))[0], "tick")));
}

TEST(ModelTests, FacingRelativeAndCrossAxisRows) {
    Object request = problem();
    put(request, "walls", json(R"([{"mode": "F", "t1": 0, "cmp": "EQ", "rhs": 179},
                                   {"mode": "F", "t1": 1, "t2": 0, "op": "MINUS", "cmp": "EQ", "rhs": 2},
                                   {"mode": "Z", "t1": 2, "t2": 0, "op": "MINUS", "cmp": "EQ", "rhs": 0.3},
                                   {"mode": "DXZ", "t1": 2, "t2": 0, "cmp": "LE", "rhs": -0.1},
                                   {"mode": "DZX", "t1": 2, "t2": 0, "cmp": "GE", "rhs": 0.1}])"));
    EXPECT_TRUE(is_truthy(key(check(request, json("[179, -179]")), "feasible")));
    EXPECT_FALSE(is_truthy(key(check(request, json("[179, -178]")), "feasible")));
    EXPECT_EQ(180, wrap(-180));
}

TEST(ModelTests, SumOfWorldPositionsKeepsBothOffsets) {
    Object request = problem();
    put(request, "position", json("[10, 0.0]"));
    put(request, "walls", json(R"([{"mode": "X", "t1": 2, "t2": 0, "op": "PLUS", "cmp": "EQ", "rhs": 20.15}])"));
    EXPECT_TRUE(is_truthy(key(check(request, json("[0, 0]")), "feasible")));
}

TEST(ModelTests, CustomMotionObjectiveUsesDisplacement) {
    Object request = problem();
    put(request, "objective", updated(at(request, "objective"), {{"customYaw", integer_value(-90)},
                                                                 {"type", text("MOTION")}}));
    const Value result = check(request, json("[0, 0]"));
    EXPECT_TRUE(almost_equal(number(key(result, "objective")), 0.05));
}

// wall_slacks reads each wall at validate's replay with validate's own residual: a wall whose rhs is its left side
// there has zero slack in every mode, and a wall the replay satisfies (violates) by d has slack d (-d).
TEST(ModelTests, WallSlacksAreTheReplayedResidualsWithTheirComparisonSign) {
    const Problem request = prepare_problem(object(problem()));
    const Candidate checked = validate(request, {10., -20.});
    const auto& p = checked.positions;
    const auto row = [](ConstraintMode mode, Comparison cmp, std::int64_t t1, std::optional<std::int64_t> t2,
                        double rhs) {
        ConstraintRow r;
        r.mode = mode;
        r.cmp = cmp;
        r.t1 = t1;
        r.t2 = t2;
        r.op = RowOperation::plus;
        r.rhs = rhs;
        return r;
    };
    const double dxz = std::fabs(p[1][0] - p[2][0]) - std::fabs(p[1][1] - p[2][1]);
    Problem walled = request;
    walled.walls = {row(ConstraintMode::x, Comparison::greater_equal, 1, {}, p[1][0]),
                    row(ConstraintMode::z, Comparison::less_equal, 2, {}, p[2][1]),
                    row(ConstraintMode::facing, Comparison::equal, 1, {}, checked.yaw[1]),
                    row(ConstraintMode::dxz, Comparison::greater_equal, 1, 2, dxz),
                    row(ConstraintMode::x, Comparison::greater_equal, 2, {}, p[2][0] - 0.5),
                    row(ConstraintMode::x, Comparison::less_equal, 2, {}, p[2][0] - 0.5),
                    row(ConstraintMode::z, Comparison::equal, 2, {}, p[2][1] + 0.25)};
    const std::vector<double> slacks = wall_slacks(walled, p, checked.yaw);
    ASSERT_EQ(walled.walls.size(), slacks.size());
    for (std::size_t i = 0; i < 4; ++i) EXPECT_EQ(0., slacks[i]) << i;
    EXPECT_TRUE(almost_equal(slacks[4], 0.5));
    EXPECT_TRUE(almost_equal(slacks[5], -0.5));
    EXPECT_TRUE(almost_equal(slacks[6], -0.25));
}

TEST(ModelTests, CoastObjectiveProjectsPositionPlusCoastedVelocity) {
    Object request = problem();
    const Value coast = updated(at(request, "objective"), {{"customYaw", integer_value(-90)},
                                                           {"type", text("COAST")}, {"coast", real(2.)}});
    put(request, "objective", coast);
    // x2 = 0.1 + 0.05 and vx2 = 0.025 (friction 0.5, no acceleration): 0.15 + 2 * 0.025.
    EXPECT_TRUE(almost_equal(number(key(check(request, json("[0, 0]")), "objective")), 0.2));
    put(request, "objective", updated(coast, {{"coast", real(-1.)}}));
    EXPECT_THROW(prepare_problem(object(request)), std::invalid_argument);
    put(request, "objective", updated(coast, {{"customYaw", kNull}}));
    EXPECT_THROW(prepare_problem(object(request)), std::invalid_argument);
}

TEST(ModelTests, NonfiniteAndWrongSizeCandidatesAreRejected) {
    const Problem request = prepare_problem(object(problem()));
    const Value yaws[] = {json("[0]"), array({integer_value(0), real(NAN)}), array({integer_value(0), real(INFINITY)}),
                          json("[0, true]")};
    for (std::size_t i = 0; i < 4; ++i) {
        const Value& yaw = yaws[i];
        SCOPED_TRACE("yaw " + std::to_string(i));
        EXPECT_THROW(to_value(validate(request, nums(yaw))), std::invalid_argument);
    }
}

TEST(ModelTests, MalformedRequestsFailBeforeStartingWorker) {
    const std::pair<const char*, Value> mutations[] = {
        {"ticks", boolean(true)},           {"magnitude", json("[-1, 0]")},       {"friction", json("[1.1, 0.5]")},
        {"threshold", real(-0.1)},          {"walls", text("wrong")},             {"contacts", json("[null]")},
        {"seconds", real(INFINITY)},        {"fallbackYaw", json("[0]")},
        {"fallbackYaw", array({integer_value(0), real(NAN)})},                    {"warmYaw", json("[]")},
        {"warmYaw", json("[0, 0, 0]")}};
    for (const auto& [name, value] : mutations) {
        SCOPED_TRACE(name);
        Object request = problem();
        put(request, name, value);
        EXPECT_THROW(prepare_problem(object(request)), std::invalid_argument);
    }
}

TEST(ModelTests, PrepareCopiesRequestAndHashExcludesExecutionSettings) {
    const Value original = object(problem());
    const Value snapshot = object(problem());
    const Problem ready = prepare_problem(original);
    EXPECT_TRUE(json_eq(snapshot, original));
    Object other = fields(to_value(ready));
    const Value settings = json(R"({"seconds": 8, "yaw": [20, 30], "fallbackYaw": [10, 15],
                                     "stopOnFeasible": true, "warmYaw": [20], "objectiveMode": "constant_zero",
                                     "maxIterations": 7})");
    for (const auto& [name, value] : fields(settings)) put(other, name, value);
    EXPECT_EQ(fingerprint(ready), fingerprint(prepare_problem(object(other))));
    const Value physical = json(R"({"threshold": 0.005, "startYaw": 1.0, "velocity": [0.5, 0.25],
                                     "walls": [{"mode": "X", "t1": 1, "cmp": "LE", "rhs": 9.0}],
                                     "objective": {"tick": 1, "axis": "Z", "sense": "MIN"}})");
    for (const auto& [name, value] : fields(physical)) {
        SCOPED_TRACE(name);
        EXPECT_NE(fingerprint(ready), fingerprint(prepare_problem(object(with(other, name, value)))));
    }
}

// ---- LadderModelTests

Value vertical(std::int64_t ticks) {
    return object({{"profile", text("minecraft-1.8.9")}, {"position", real(0.0)}, {"velocity", real(0.1)},
                   {"onGround", boolean(false)}, {"previousHorizontalCollision", boolean(false)},
                   {"threshold", real(0.005)}, {"jumpVelocity", array(repeated(ticks, kNull))},
                   {"sneak", array(repeated(ticks, boolean(false)))}, {"contacts", json("[]")}});
}

TEST(LadderModelTests, EntryIsUncappedAndClimbIsCarriedToNextMovement) {
    Object request = problem();
    put(request, "position", json("[0, 2.01]"));
    put(request, "velocity", json("[0.3, -0.8]"));
    put(request, "friction", json("[0.91, 0.91]"));
    put(request, "ladderTicks", json("[false, true, true]"));
    put(request, "vertical", vertical(2));
    put(request, "contacts", json(R"([{"state": 1, "axis": 1, "plane": 1.425, "direction": -1}])"));
    const Value result = check(request, json("[0, 0]"));
    EXPECT_TRUE(is_truthy(key(result, "feasible")));
    EXPECT_TRUE(almost_equal(number(at2(key(result, "positions"), 1, 0)), 0.3));
    EXPECT_TRUE(almost_equal(number(at2(key(result, "positions"), 2, 0)) - number(at2(key(result, "positions"), 1, 0)),
                             kCap));
    EXPECT_TRUE(almost_equal(number(items(key(result, "y"))[1]), 0.1));
    EXPECT_TRUE(json_eq(real(kClimbCarry), items(key(result, "vy"))[1]));
    EXPECT_TRUE(almost_equal(number(items(key(result, "y"))[2]), 0.1 + kClimbCarry));
    EXPECT_TRUE(almost_equal(number(items(key(result, "vy"))[2]), (kClimbCarry - 0.08) * kYDrag));
    EXPECT_TRUE(json_eq(json("[false, true, false]"), key(result, "horizontalCollision")));
}

TEST(LadderModelTests, MissingWallDoesNotGrantClimbCarry) {
    Object request = problem(1);
    put(request, "velocity", json("[0.1, 0]"));
    put(request, "ladderTicks", json("[false, true]"));
    put(request, "vertical", vertical(1));
    put(request, "contacts", json(R"([{"state": 1, "axis": 0, "plane": 0.2, "direction": 1}])"));
    const Value result = check(request, json("[0]"));
    EXPECT_FALSE(is_truthy(key(result, "feasible")));
    EXPECT_TRUE(json_eq(json("[false, false]"), key(result, "horizontalCollision")));
    EXPECT_TRUE(almost_equal(number(items(key(result, "vy"))[1]), (0.1 - 0.08) * kYDrag));
}

TEST(LadderModelTests, CapPrecedesWallReachAndCutsStoredVelocity) {
    Object request = problem(1);
    put(request, "velocity", json("[0.4, -0.4]"));
    put(request, "ladderTicks", json("[true, true]"));
    put(request, "friction", json("[0.5]"));
    Value result = check(request, json("[0]"));
    EXPECT_TRUE(json_eq(array({real(kCap), real(-kCap)}), items(key(result, "positions"))[1]));
    EXPECT_TRUE(json_eq(array({real(kCap * 0.5), real(-kCap * 0.5)}), items(key(result, "velocity"))[1]));
    put(request, "contacts", json(R"([{"state": 1, "axis": 0, "plane": 0.2, "direction": 1}])"));
    result = check(request, json("[0]"));
    EXPECT_FALSE(is_truthy(key(result, "feasible")));
    EXPECT_EQ(1u, items(key(result, "missedContacts")).size());
}

TEST(LadderModelTests, CapIsAfterInertiaAndAcceleration) {
    Object request = problem(1);
    put(request, "velocity", json("[0.004, 0]"));
    put(request, "threshold", real(0.005));
    put(request, "magnitude", json("[0.3]"));
    put(request, "base", json("[0]"));
    put(request, "ladderTicks", json("[true, false]"));
    Value result = check(request, json("[0]"));
    EXPECT_TRUE(json_eq(real(kCap), at2(key(result, "positions"), 1, 0)));
    EXPECT_TRUE(json_eq(integer_value(1), at2(key(result, "ladderPattern"), 0, 0)));
    result = check(request, json("[180]"));
    EXPECT_TRUE(json_eq(real(-kCap), at2(key(result, "positions"), 1, 0)));
}

TEST(LadderModelTests, ExplicitCapBranchesAndContinuousBoundary) {
    Object request = problem(1);
    put(request, "velocity", array({real(kCap), integer_value(0)}));
    put(request, "ladderTicks", json("[true, true]"));
    for (const char* pattern : {"[[0, 0]]", "[[1, 0]]"}) {
        put(request, "ladderPattern", json(pattern));
        EXPECT_TRUE(is_truthy(key(check(request, json("[0]")), "feasible"))) << pattern;
    }
    put(request, "ladderPattern", json("[[-1, 0]]"));
    EXPECT_FALSE(is_truthy(key(check(request, json("[0]")), "feasible")));
}

TEST(LadderModelTests, SneakFloorJumpAndCeilingOrder) {
    Object request = problem(1);
    put(request, "ladderTicks", json("[true, true]"));
    put(request, "vertical", updated(vertical(1), {{"velocity", real(-0.5)}, {"sneak", json("[true]")}}));
    Value result = check(request, json("[0]"));
    EXPECT_TRUE(json_eq(json("[0, 0]"), key(result, "y")));
    EXPECT_TRUE(json_eq(real(kRestCarry), items(key(result, "vy"))[1]));
    put(request, "vertical", updated(at(request, "vertical"), {{"sneak", json("[false]")}}));
    EXPECT_TRUE(almost_equal(number(items(key(check(request, json("[0]")), "y"))[1]), -0.15));
    put(request, "vertical",
        updated(at(request, "vertical"), {{"velocity", real(-0.1)},
                                          {"jumpVelocity", json("[0.42]")},
                                          {"onGround", boolean(true)},
                                          {"contacts", json(R"([{"state": 1, "plane": 0.2, "direction": 1}])")}}));
    result = check(request, json("[0]"));
    EXPECT_TRUE(is_truthy(key(result, "feasible")));
    EXPECT_TRUE(json_eq(real(0.2), items(key(result, "y"))[1]));
    EXPECT_TRUE(json_eq(real(kRestCarry), items(key(result, "vy"))[1]));
}

TEST(LadderModelTests, PrescribedStepAndReferenceAreChecked) {
    Object request = problem(1);
    auto with_plane = [](const Value& v, double plane) {
        Array contacts = items(key(v, "contacts"));
        contacts[0] = updated(contacts[0], {{"plane", real(plane)}});
        return updated(v, {{"contacts", array(contacts)}});
    };
    put(request, "vertical",
        updated(vertical(1), {{"velocity", real(kRestCarry)},
                              {"onGround", boolean(true)},
                              {"contacts", json(R"([{"state": 1, "plane": 0.5, "direction": -1, "step": true}])")},
                              {"referencePosition", json("[0, 0.5]")},
                              {"referenceVelocity", array({real(kRestCarry), real(kRestCarry)})}}));
    EXPECT_TRUE(is_truthy(key(check(request, json("[0]")), "feasible")));
    put(request, "vertical", with_plane(at(request, "vertical"), 0.7));
    EXPECT_FALSE(is_truthy(key(check(request, json("[0]")), "feasible")));
    put(request, "vertical",
        updated(at(request, "vertical"), {{"jumpVelocity", json("[0.42]")}, {"referencePosition", json("[0, 0.5]")}}));
    put(request, "vertical", with_plane(at(request, "vertical"), 0.5));
    const Value result = check(request, json("[0]"));
    EXPECT_TRUE(is_truthy(key(result, "feasible")));
    EXPECT_FALSE(is_truthy(items(key(result, "onGround"))[1]));
}

TEST(LadderModelTests, ResumePreservesClimbCarryAndPreviousCollision) {
    Object request = problem(3);
    put(request, "velocity", json("[0.3, 0]"));
    put(request, "ladderTicks", json("[false, true, true, false]"));
    put(request, "vertical", vertical(3));
    put(request, "contacts", json(R"([{"state": 1, "axis": 0, "plane": 0.2, "direction": 1}])"));
    const Value full = check(request, json("[0, 0, 0]"));
    auto tail_of = [](const Value& list) {
        const Array& all = items(list);
        return array(Array(all.begin() + 1, all.end()));
    };
    Object sliced = problem(2);
    put(sliced, "position", items(key(full, "positions"))[1]);
    put(sliced, "velocity", items(key(full, "velocity"))[1]);
    put(sliced, "ladderTicks", tail_of(at(request, "ladderTicks")));
    put(sliced, "vertical",
        updated(vertical(2), {{"position", items(key(full, "y"))[1]},
                              {"velocity", items(key(full, "vy"))[1]},
                              {"previousHorizontalCollision", items(key(full, "horizontalCollision"))[1]}}));
    const Value tail = check(sliced, json("[0, 0]"));
    EXPECT_TRUE(json_eq(tail_of(key(full, "y")), key(tail, "y")));
    EXPECT_TRUE(json_eq(tail_of(key(full, "vy")), key(tail, "vy")));
    EXPECT_TRUE(json_eq(tail_of(key(full, "horizontalCollision")), key(tail, "horizontalCollision")));
}

TEST(LadderModelTests, MalformedLadderAndVerticalFieldsAreRejected) {
    for (const auto& [field, value] : {std::pair{"ladderTicks", "[false, true]"}, {"ladderTicks", "[false, 1, false]"},
                                       {"ladderPattern", "[[0, 0], [0, 0]]"}, {"vertical", "{}"}}) {
        SCOPED_TRACE(std::string(field) + "=" + value);
        Object request = problem();
        put(request, field, json(value));
        EXPECT_THROW(prepare_problem(object(request)), std::invalid_argument);
    }
}

// ---- MovementTests

Value movement(std::int64_t ticks) {
    return object({{"profile", text("minecraft-1.8.9")}, {"compiler", text("mod-input-state-v1")},
                   {"horizontalCollision", array(repeated(ticks + 1, boolean(false)))},
                   {"ground", array(repeated(ticks, boolean(false)))},
                   {"sprinting", array(repeated(ticks, boolean(false)))},
                   {"airSprinting", array(repeated(ticks, boolean(false)))},
                   {"moveForward", array(repeated(ticks, real(0.0)))},
                   {"moveStrafe", array(repeated(ticks, real(0.0)))}});
}

Value collision_at(const Value& m, std::size_t tick) {
    Array hits = items(key(m, "horizontalCollision"));
    hits[tick] = boolean(true);
    return updated(m, {{"horizontalCollision", array(hits)}});
}

TEST(MovementTests, BoundaryTouchCannotClaimTheCompiledWallHit) {
    Object request = problem(1);
    put(request, "velocity", json("[0.1, 0]"));
    put(request, "movement", movement(1));
    put(request, "contacts", json(R"([{"state": 1, "axis": 0, "plane": 0.1, "direction": 1}])"));
    put(request, "movement", collision_at(at(request, "movement"), 1));
    Value result = check(request, json("[0]"));
    EXPECT_FALSE(is_truthy(key(result, "feasible")));
    EXPECT_TRUE(json_eq(json("[]"), key(result, "missedContacts")));
    EXPECT_TRUE(json_eq(json(R"([{"state": 1, "reason": "horizontal_collision_schedule"}])"),
                      key(result, "movementMismatches")));
    put(request, "contacts", json(R"([{"state": 1, "axis": 0, "plane": 0.05, "direction": 1}])"));
    result = check(request, json("[0]"));
    EXPECT_TRUE(is_truthy(key(result, "feasible")));
    EXPECT_TRUE(json_eq(json("[]"), key(result, "movementMismatches")));
}

TEST(MovementTests, GroundChangesCannotSilentlyKeepOldAcceleration) {
    Object request = problem(2);
    put(request, "movement", updated(movement(2), {{"ground", json("[true, true]")}}));
    put(request, "vertical", json(R"({"profile": "minecraft-1.8.9", "position": 1.0, "velocity": 0,
                                      "onGround": true, "previousHorizontalCollision": false,
                                      "sneak": [false, false], "jumpVelocity": [null, null]})"));
    const Value result = check(request, json("[0, 0]"));
    EXPECT_FALSE(is_truthy(key(result, "feasible")));
    EXPECT_TRUE(contains(items(key(result, "movementMismatches")), json(R"({"state": 1, "reason": "ground_schedule"})")));
}

TEST(MovementTests, CollisionAssumptionsMustMatchDeclaredSchedule) {
    Object request = problem(2);
    put(request, "movement", collision_at(movement(2), 1));
    try {
        prepare_problem(object(request));
        ADD_FAILURE() << "no std::invalid_argument";
    } catch (const std::invalid_argument& error) {
        EXPECT_NE(std::string::npos, std::string(error.what()).find("collision schedule")) << error.what();
    }
}

TEST(MovementTests, MalformedMovementMetadataIsRejected) {
    Object original = problem(2);
    put(original, "movement", movement(2));
    const std::pair<const char*, Value> changes[] = {
        {"profile", text("minecraft-1.12.2")}, {"compiler", text("invented")},
        {"ground", json("[false]")},           {"sprinting", json("[false, 0]")},
        {"moveForward", array({integer_value(0), real(NAN)})}, {"horizontalCollision", json("[]")}};
    for (const auto& [name, value] : changes) {
        SCOPED_TRACE(name);
        Object request = original;
        put(request, "movement", updated(at(original, "movement"), {{name, value}}));
        EXPECT_THROW(prepare_problem(object(request)), std::invalid_argument);
    }
}

}  // namespace
}  // namespace pkc
