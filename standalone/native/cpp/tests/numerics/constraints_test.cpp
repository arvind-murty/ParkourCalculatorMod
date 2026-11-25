#include "pkc/numerics/constraints.hpp"

#include <cmath>
#include <random>
#include <string>

#include <gtest/gtest.h>

#include "pkc/numerics/model.hpp"
#include "pkc/validation/numerical.hpp"
#include "schema.hpp"
#include "support/values.hpp"

namespace pkc {
namespace {

using test::json;
using test::key;
using test::py_eq;

Array repeated(std::int64_t n, const Value& item) { return Array(static_cast<std::size_t>(n), item); }

Object problem(std::int64_t ticks = 2) {
    return {{"version", integer_value(1)},
            {"ticks", integer_value(ticks)},
            {"position", json("[0.0, 0.0]")},
            {"velocity", json("[0.1, 0.2]")},
            {"magnitude", array(repeated(ticks, real(0.0)))},
            {"friction", array(repeated(ticks, real(0.5)))},
            {"base", array(repeated(ticks, real(M_PI / 2)))},
            {"yaw", array(repeated(ticks, real(0.0)))},
            {"threshold", real(0.0)},
            {"contacts", json("[]")},
            {"walls", json("[]")},
            {"objective", object({{"axis", text("X")}, {"sense", text("MAX")}, {"tick", integer_value(ticks)}})},
            {"seconds", real(2.0)}};
}

Value wall(const std::string& mode, std::int64_t t1, const std::string& cmp, double rhs) {
    return object({{"mode", text(mode)}, {"t1", integer_value(t1)}, {"cmp", text(cmp)}, {"rhs", real(rhs)}});
}

Value relative(const std::string& mode, std::int64_t t1, std::int64_t t2, const std::string& op,
               const std::string& cmp, double rhs) {
    Object row = {{"mode", text(mode)}, {"t1", integer_value(t1)}, {"t2", integer_value(t2)}};
    if (!op.empty()) row.emplace_back("op", text(op));
    row.emplace_back("cmp", text(cmp));
    row.emplace_back("rhs", real(rhs));
    return object(row);
}

double position(const Value& validated, std::size_t t, std::size_t axis) {
    return num(items(items(key(validated, "positions"))[t])[axis]).value;
}

TEST(NumericalConstraintTests, StrongestBoundsPreserveAllSourceIndicesWithoutMutation) {
    Array walls;
    const double ge[] = {1., 3., 2., 3.};
    for (std::int64_t i = 0; i < 4; ++i)
        walls.push_back(object(with(with(fields(wall("X", 2, "GE", ge[i])), "name", text(std::to_string(i))), "owner",
                                    integer_value(i))));
    for (double v : {9., 7., 8.}) walls.push_back(wall("X", 2, "LE", v));
    const Value original = array(walls);
    const Value reduced = reduce_walls(array(walls));
    Array rhs;
    for (const Value& r : items(key(reduced, "walls"))) rhs.push_back(key(r, "rhs"));
    EXPECT_TRUE(py_eq(json("[3.0, 7.0]"), array(rhs)));
    EXPECT_TRUE(py_eq(json("[1, 5]"), key(key(reduced, "audit"), "representatives")));
    EXPECT_TRUE(py_eq(json("[[0, 1, 2, 3], [4, 5, 6]]"), key(key(reduced, "audit"), "sourceIndices")));
    EXPECT_TRUE(py_eq(original, array(walls)));
}

TEST(NumericalConstraintTests, OnlyExactFacingRelativeAndCrossAxisDuplicatesMerge) {
    Array walls;
    for (double v : {170., -170.}) walls.push_back(wall("F", 1, "GE", v));
    for (double v : {1., 2.}) walls.push_back(relative("X", 2, 0, "MINUS", "LE", v));
    for (double v : {1., 2.}) walls.push_back(relative("DXZ", 2, 0, "", "GE", v));
    Array all = walls;
    for (const Value& row : walls) all.push_back(object(with(fields(row), "name", text("different provenance"))));
    const Value reduced = reduce_walls(array(all));
    EXPECT_TRUE(py_eq(array(walls), key(reduced, "walls")));
    Array indices;
    for (std::int64_t i = 0; i < 6; ++i) indices.push_back(array({integer_value(i), integer_value(i + 6)}));
    EXPECT_TRUE(py_eq(array(indices), key(key(reduced, "audit"), "sourceIndices")));
}

TEST(NumericalConstraintTests, ContradictionsEqualitiesDistinctTicksAndAxesSurvive) {
    Array walls;
    for (const auto& [cmp, v] : {std::pair{"GE", 3.}, {"LE", 2.}, {"EQ", 1.}, {"EQ", 2.}})
        walls.push_back(wall("X", 2, cmp, v));
    walls.push_back(wall("Z", 2, "GE", 3.));
    walls.push_back(wall("X", 1, "GE", 3.));
    EXPECT_TRUE(py_eq(array(walls), key(reduce_walls(array(walls)), "walls")));
}

TEST(NumericalConstraintTests, OperatorDefaultsAndFloatPrecision) {
    const Value row = relative("Z", 2, 0, "", "LE", 1.);
    const Array walls = {row, object(with(fields(row), "op", text("PLUS"))),
                         object(with(fields(row), "op", text("MINUS"))),
                         object(with(fields(row), "rhs", real(std::nextafter(1., 2.))))};
    EXPECT_EQ(3u, items(key(reduce_walls(array(walls)), "walls")).size());
}

TEST(NumericalConstraintTests, ReductionPreservesAcceptanceOnTranslatedRandomTrajectories) {
    std::mt19937 rng(12661);
    auto uniform = [&](double lo, double hi) { return std::uniform_real_distribution<double>(lo, hi)(rng); };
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
        const Value known = validate(prepare_problem(object(request)), array(start));
        Array walls;
        const char* modes[] = {"X", "Z"};
        for (std::size_t axis = 0; axis < 2; ++axis)
            for (std::size_t t : {0, 2, 5}) {
                const double v = position(known, t, axis);
                for (const auto& [cmp, offset] :
                     {std::pair{"GE", -.02}, {"GE", -.1}, {"LE", .02}, {"LE", .1}, {"LE", .02}})
                    walls.push_back(wall(modes[axis], static_cast<std::int64_t>(t), cmp, v + offset));
            }
        walls.push_back(wall("F", 0, "GE", 170.));
        walls.push_back(wall("F", 0, "GE", -170.));
        walls.push_back(relative("X", 4, 1, "MINUS", "GE", position(known, 4, 0) - position(known, 1, 0) - .02));
        walls.push_back(relative("DZX", 5, 0, "", "LE",
                                 std::fabs(position(known, 5, 1) - position(known, 0, 1)) -
                                     std::fabs(position(known, 5, 0) - position(known, 0, 0)) + .02));
        put(request, "walls", array(walls));
        const Value original = prepare_problem(object(request));
        const std::string digest = fingerprint(original);
        const Value reduced = prepare_problem(
            object(with(fields(original), "walls", key(reduce_walls(key(original, "walls")), "walls"))));
        EXPECT_TRUE(py_truthy(key(validate(original, key(known, "yaw")), "feasible")));
        std::vector<Value> yaws = {key(known, "yaw")};
        for (int i = 0; i < 10; ++i) yaws.push_back(array(random_yaw(5)));
        for (const Value& yaw : yaws)
            EXPECT_TRUE(py_eq(key(validate(original, yaw), "feasible"), key(validate(reduced, yaw), "feasible")));
        EXPECT_EQ(digest, fingerprint(original));
    }
}

}  // namespace
}  // namespace pkc
