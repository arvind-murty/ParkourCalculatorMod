#include "pkc/numerics/constraints.hpp"

#include <cmath>
#include <optional>
#include <string>
#include <vector>

#include <gtest/gtest.h>

#include "pkc/numerics/model.hpp"
#include "numerics/records.hpp"
#include "pkc/validation/numerical.hpp"
#include "schema.hpp"
#include "support/random.hpp"
#include "support/numerics.hpp"
#include "support/values.hpp"

namespace pkc {
namespace {

using test::json;
using test::key;
using test::problem;
using test::json_eq;
using test::repeated;

ConstraintRow wall(const std::string& mode, std::int64_t t1, Comparison cmp, double rhs) {
    return ConstraintRow{cmp, codec::from_value<ConstraintMode>(text(mode), "mode"), std::nullopt, Num{rhs, false}, t1};
}

ConstraintRow relative(const std::string& mode, std::int64_t t1, std::int64_t t2, std::optional<RowOperation> op,
                       Comparison cmp, double rhs) {
    ConstraintRow row = wall(mode, t1, cmp, rhs);
    row.t2 = t2;
    row.op = op;
    return row;
}

double position(const Value& validated, std::size_t t, std::size_t axis) {
    return num(items(items(key(validated, "positions"))[t])[axis]).value;
}

TEST(NumericalConstraintTests, StrongestBoundsPreserveAllSourceIndicesWithoutMutation) {
    std::vector<ConstraintRow> walls;
    const double ge[] = {1., 3., 2., 3.};
    for (std::int64_t i = 0; i < 4; ++i) {
        walls.push_back(wall("X", 2, Comparison::greater_equal, ge[i]));
        walls.back().name = std::to_string(i);
    }
    for (double v : {9., 7., 8.}) walls.push_back(wall("X", 2, Comparison::less_equal, v));
    const Value original = to_value(walls);
    const ReducedWalls reduced = reduce_walls(walls);
    Array rhs;
    for (const ConstraintRow& r : reduced.walls) rhs.push_back(value(r.rhs));
    EXPECT_TRUE(json_eq(json("[3.0, 7.0]"), array(rhs)));
    EXPECT_EQ((std::vector<std::int64_t>{1, 5}), reduced.audit.representatives);
    EXPECT_EQ((std::vector<std::vector<std::int64_t>>{{0, 1, 2, 3}, {4, 5, 6}}), reduced.audit.source_indices);
    EXPECT_TRUE(json_eq(original, to_value(walls)));
}

TEST(NumericalConstraintTests, OnlyExactFacingRelativeAndCrossAxisDuplicatesMerge) {
    std::vector<ConstraintRow> walls;
    for (double v : {170., -170.}) walls.push_back(wall("F", 1, Comparison::greater_equal, v));
    for (double v : {1., 2.}) walls.push_back(relative("X", 2, 0, RowOperation::minus, Comparison::less_equal, v));
    for (double v : {1., 2.}) walls.push_back(relative("DXZ", 2, 0, std::nullopt, Comparison::greater_equal, v));
    std::vector<ConstraintRow> all = walls;
    for (ConstraintRow row : walls) {
        row.name = "different provenance";
        all.push_back(std::move(row));
    }
    const ReducedWalls reduced = reduce_walls(all);
    EXPECT_TRUE(json_eq(to_value(walls), to_value(reduced.walls)));
    std::vector<std::vector<std::int64_t>> indices;
    for (std::int64_t i = 0; i < 6; ++i) indices.push_back({i, i + 6});
    EXPECT_EQ(indices, reduced.audit.source_indices);
}

TEST(NumericalConstraintTests, ContradictionsEqualitiesDistinctTicksAndAxesSurvive) {
    std::vector<ConstraintRow> walls;
    for (const auto& [cmp, v] : {std::pair{Comparison::greater_equal, 3.}, {Comparison::less_equal, 2.},
                                 {Comparison::equal, 1.}, {Comparison::equal, 2.}})
        walls.push_back(wall("X", 2, cmp, v));
    walls.push_back(wall("Z", 2, Comparison::greater_equal, 3.));
    walls.push_back(wall("X", 1, Comparison::greater_equal, 3.));
    EXPECT_TRUE(json_eq(to_value(walls), to_value(reduce_walls(walls).walls)));
}

TEST(NumericalConstraintTests, OperatorDefaultsAndFloatPrecision) {
    const ConstraintRow row = relative("Z", 2, 0, std::nullopt, Comparison::less_equal, 1.);
    std::vector<ConstraintRow> walls(4, row);
    walls[1].op = RowOperation::plus;
    walls[2].op = RowOperation::minus;
    walls[3].rhs = Num{std::nextafter(1., 2.), false};
    EXPECT_EQ(3u, reduce_walls(walls).walls.size());
}

TEST(NumericalConstraintTests, ReductionPreservesAcceptanceOnTranslatedRandomTrajectories) {
    test::Random rng(12661);
    auto uniform = [&](double lo, double hi) { return rng.uniform(lo, hi); };
    auto random_yaw = [&](std::size_t n) {
        Array yaw;
        for (std::size_t i = 0; i < n; ++i) yaw.push_back(real(uniform(-180, 180)));
        return yaw;
    };
    for (int sample = 0; sample < 30; ++sample) {
        Object request = problem(5);
        const double x = uniform(-1000, 1000), z = uniform(-1000, 1000);
        put(request, "position", array({real(x), real(z)}));
        put(request, "magnitude", array(repeated(5, real(.1))));
        put(request, "velocity", json("[0.1, -0.1]"));
        put(request, "base", array(repeated(5, real(0.))));
        Array start = {real(-90.)};
        for (const Value& v : random_yaw(4)) start.push_back(v);
        const Value known = to_value(validate(prepare_problem(object(request)), nums(array(start))));
        std::vector<ConstraintRow> walls;
        const char* modes[] = {"X", "Z"};
        for (std::size_t axis = 0; axis < 2; ++axis)
            for (std::size_t t : {0, 2, 5}) {
                const double v = position(known, t, axis);
                for (const auto& [cmp, offset] :
                     {std::pair{Comparison::greater_equal, -.02}, {Comparison::greater_equal, -.1},
                      {Comparison::less_equal, .02}, {Comparison::less_equal, .1}, {Comparison::less_equal, .02}})
                    walls.push_back(wall(modes[axis], static_cast<std::int64_t>(t), cmp, v + offset));
            }
        walls.push_back(wall("F", 0, Comparison::greater_equal, 170.));
        walls.push_back(wall("F", 0, Comparison::greater_equal, -170.));
        walls.push_back(relative("X", 4, 1, RowOperation::minus, Comparison::greater_equal,
                                 position(known, 4, 0) - position(known, 1, 0) - .02));
        walls.push_back(relative("DZX", 5, 0, std::nullopt, Comparison::less_equal,
                                 std::fabs(position(known, 5, 1) - position(known, 0, 1)) -
                                     std::fabs(position(known, 5, 0) - position(known, 0, 0)) + .02));
        put(request, "walls", to_value(walls));
        const Problem original = prepare_problem(object(request));
        const std::string digest = fingerprint(original);
        Problem reduced = original;
        reduced.walls = reduce_walls(original.walls).walls;
        EXPECT_TRUE(is_truthy(key(to_value(validate(original, nums(key(known, "yaw")))), "feasible")));
        std::vector<Value> yaws = {key(known, "yaw")};
        for (int i = 0; i < 10; ++i) yaws.push_back(array(random_yaw(5)));
        for (const Value& yaw : yaws)
            EXPECT_EQ(validate(original, nums(yaw)).feasible, validate(reduced, nums(yaw)).feasible);
        EXPECT_EQ(digest, fingerprint(original));
    }
}

}  // namespace
}  // namespace pkc
