#include "pkc/spatial/regions.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <map>
#include <string>
#include <vector>

#include <gtest/gtest.h>

#include "pkc/scene/geometry.hpp"
#include "pkc/spatial/cells.hpp"
#include "schema.hpp"
#include "support/py_random.hpp"
#include "support/values.hpp"

namespace pkc {
namespace {

using test::json;
using test::key;
using test::py_eq;

// tests/support/cell_geometry.scene_for.
Value scene_for(const Array& solids, const Value& bounds = json("[-5, -5, -5, 6, 6, 6]")) {
    Array blocks;
    for (std::size_t i = 0; i < solids.size(); ++i)
        blocks.push_back(object({{"id", text(std::to_string(i))}, {"sourceBlock", text(std::to_string(i))},
                                 {"solidIndex", integer_value(static_cast<std::int64_t>(i))}}));
    return object({{"collisionScene", object({{"bounds", bounds}, {"solids", array(solids)}})}, {"blocks", array(blocks)}});
}

// tests/support/route_regions.task_scene.
Value task_scene(const Value& solids_value, const std::vector<std::string>& owners = {},
                 const Value& bounds = json("[-5, -5, -5, 6, 6, 6]")) {
    const Array& solids = items(solids_value);
    const Value base = scene_for(solids, bounds);
    Object scene = fields(base);
    Array blocks;
    for (std::size_t i = 0; i < solids.size(); ++i) {
        Object block = fields(items(at(scene, "blocks")).at(i));
        if (i < owners.size()) put(block, "sourceBlock", text(owners[i]));
        const Array& box = items(solids[i]);
        put(block, "top", box.at(4));
        put(block, "bounds", array({box.at(0), box.at(3), box.at(2), box.at(5)}));
        blocks.push_back(object(block));
    }
    put(scene, "blocks", array(blocks));
    put(scene, "initial", json(R"({"position": [0.5, 1, 0.5]})"));
    put(scene, "startBlock", text("0"));
    put(scene, "goalBlock", text(std::to_string(solids.size() - 1)));
    return object(scene);
}

NumBox box_of(const Value& row) {
    NumBox out;
    for (std::size_t a = 0; a < 6; ++a) out[a] = num(items(row).at(a));
    return out;
}

Value value_of(const NumBox& box) {
    Array out;
    for (const Num& v : box) out.push_back(value(v));
    return array(out);
}

std::vector<NumBox> boxes_of(const Value& rows) {
    std::vector<NumBox> out;
    for (const Value& row : items(rows)) out.push_back(box_of(row));
    return out;
}

Value cover_value(const std::vector<NumBox>& cover) {
    Array out;
    for (const NumBox& b : cover) out.push_back(value_of(b));
    return array(out);
}

Value cover(const Value& boxes) { return cover_value(canonical_cover(boxes_of(boxes))); }

// spatial/cells.contains(box, point).
bool contains_point(const NumBox& box, const std::array<double, 3>& point) {
    for (int a = 0; a < 3; ++a)
        if (!(box[a].value <= point[a] && point[a] <= box[a + 3].value)) return false;
    return true;
}

bool any_contains(const Value& boxes, const std::array<double, 3>& point) {
    for (const Value& b : items(boxes))
        if (contains_point(box_of(b), point)) return true;
    return false;
}

struct Cell {
    NumBox bounds;
    int dimension;
};

std::vector<Cell> cells(const Value& d) {
    std::vector<Cell> out;
    for (const Value& row : items(key(d, "cells")))
        out.push_back({box_of(items(row).at(0)), static_cast<int>(std::get<std::int64_t>(items(row).at(1).data))});
    return out;
}

// tests/support/cell_geometry.locate: the ids of the cells containing the point.
std::vector<std::size_t> locate(const Value& d, const std::array<double, 3>& point) {
    std::vector<std::size_t> out;
    const std::vector<Cell> all = cells(d);
    for (std::size_t i = 0; i < all.size(); ++i)
        if (contains_point(all[i].bounds, point)) out.push_back(i);
    return out;
}

Value decomposed(const Value& scene, bool refine_support = true) {
    return decompose(scene, 20000, std::nullopt, refine_support);
}

TEST(RouteRegionTests, CanonicalUnionDiscardsEncodingSeamsButKeepsHoleAndConcavity) {
    const Value whole = json("[[0, 1, 0, 2, 1, 1]]"), split = json("[[0, 1, 0, 1.3, 1, 1], [1, 1, 0, 2, 1, 1]]");
    EXPECT_TRUE(py_eq(cover(whole), cover(split)));
    const Value lshape = json("[[0, 1, 0, 1, 1, 3], [1, 1, 0, 3, 1, 1]]");
    const Value l_cover = cover(lshape);
    EXPECT_FALSE(any_contains(l_cover, {2, 1, 2}));
    const Value ring = json("[[0, 1, 0, 3, 1, 1], [0, 1, 2, 3, 1, 3], [0, 1, 1, 1, 1, 2], [2, 1, 1, 3, 1, 2]]");
    EXPECT_FALSE(any_contains(cover(ring), {1.5, 1, 1.5}));
    const Value reversed = array(Array(items(lshape).rbegin(), items(lshape).rend()));
    EXPECT_TRUE(py_eq(l_cover, cover(reversed)));
}

TEST(RouteRegionTests, LinesPointsAndSliversAreDroppedButExactDoublesKept) {
    const Value boxes = array({json("[0, 1, 0, 1, 1, 1]"), json("[1, 1, 0, 2, 1, 0]"), json("[3, 1, 0, 3, 1, 0]"),
                               array({integer_value(5), integer_value(1), integer_value(0), real(5 + 1e-15),
                                      integer_value(1), integer_value(1)})});
    const Value c = cover(boxes);
    EXPECT_TRUE(py_eq(json("[[0, 1, 0, 1, 1, 1]]"), c));
    EXPECT_TRUE(py_eq(c, cover(c)));
    EXPECT_FALSE(py_eq(cover(json("[[0, 1, 0, 1, 1, 1]]")),
                       cover(array({array({integer_value(0), integer_value(1), integer_value(0),
                                           real(1.000000000000001), integer_value(1), integer_value(1)})}))));
}

TEST(RouteRegionTests, SupportBesideAFlushWallIsOneRectangle) {
    // Real11's B5 under B6: the zero-width line where the player's box meets
    // B5's top beside B6's east face is not a second landing rectangle.
    const Value scene = task_scene(json("[[730, 0, -1096, 731, 6, -1095], [730, 0, -1095, 731, 20, -1094]]"), {},
                                   json("[720, -5, -1105, 740, 30, -1085]"));
    const Value supports = support_components(decomposed(scene));
    std::vector<Value> low;
    for (const Value& s : items(supports))
        if (py_eq(json("6"), items(s).at(2))) low.push_back(s);
    ASSERT_EQ(1u, low.size());
    EXPECT_EQ(1u, items(items(low[0]).at(3)).size());
}

TEST(RouteRegionTests, LocalRefinementPreservesFreeVolumeBoundariesAndResidualAir) {
    const Value scene = task_scene(json("[[0, 0, 0, 1, 1, 1], [2, 0, 1, 3, 2, 2]]"));
    const Value before = decomposed(scene, false), after = decomposed(scene);
    auto volume = [](const Value& d) {
        double total = 0;
        for (const Cell& c : cells(d))
            if (c.dimension == 3)
                total += (c.bounds[3].value - c.bounds[0].value) * (c.bounds[4].value - c.bounds[1].value) *
                         (c.bounds[5].value - c.bounds[2].value);
        return total;
    };
    // assertAlmostEqual: round(a - b, 7) == 0.
    EXPECT_LT(std::abs(volume(before) - volume(after)), 0.5e-7);
    const std::vector<Cell> before_cells = cells(before), after_cells = cells(after);
    EXPECT_GT(after_cells.size(), before_cells.size());
    const NumBox bounds = box_of(key(before, "bounds"));
    test::PyRandom rng(18);
    std::vector<std::array<double, 3>> points;
    for (int i = 0; i < 1000; ++i) {
        std::array<double, 3> point;
        for (int a = 0; a < 3; ++a) point[a] = rng.uniform(bounds[a].value, bounds[a + 3].value);
        points.push_back(point);
    }
    for (const Cell& c : before_cells)
        for (int x = 0; x < 2; ++x)
            for (int y = 0; y < 2; ++y)
                for (int z = 0; z < 2; ++z)
                    points.push_back({c.bounds[0 + 3 * x].value, c.bounds[1 + 3 * y].value, c.bounds[2 + 3 * z].value});
    for (const auto& point : points)
        EXPECT_EQ(locate(before, point).empty(), locate(after, point).empty())
            << point[0] << ", " << point[1] << ", " << point[2];
    std::map<std::int64_t, std::vector<std::int64_t>> parent_cells;
    for (const Value& row : items(key(after, "parents"))) {
        std::vector<std::int64_t> ids;
        for (const Value& id : items(items(row).at(1))) ids.push_back(as_int(id));
        parent_cells[as_int(items(row).at(0))] = ids;
    }
    for (std::size_t id = 0; id < after_cells.size(); ++id) {
        const std::vector<std::int64_t>& parents = parent_cells.at(static_cast<std::int64_t>(id));
        EXPECT_FALSE(parents.empty());
        for (std::int64_t p : parents) {
            const auto overlap = intersection(after_cells[id].bounds, before_cells.at(static_cast<std::size_t>(p)).bounds);
            EXPECT_TRUE(overlap && py_eq(value_of(after_cells[id].bounds), value_of(*overlap)));
        }
    }
    for (std::size_t i = 0; i < after_cells.size(); ++i)
        for (std::size_t j = i + 1; j < after_cells.size(); ++j) {
            const auto overlap = intersection(after_cells[i].bounds, after_cells[j].bounds);
            EXPECT_TRUE(!overlap || dimension(*overlap) < 3);
        }
    // Above-footprint pieces and broad residual cells both survive.
    const Value collision = key(scene, "collisionScene");
    const NumBox support_box = expanded_box(box_of(items(key(collision, "solids")).at(0)));
    EXPECT_TRUE(std::any_of(after_cells.begin(), after_cells.end(), [&](const Cell& c) {
        return c.bounds[0].value == support_box[0].value && c.bounds[3].value == support_box[3].value &&
               c.bounds[1].value == 1;
    }));
    EXPECT_FALSE(locate(after, {4, 3, 4}).empty());
}

TEST(RouteRegionTests, ExposedComponentKeysSurviveSameOwnerBoxSplit) {
    const Value whole = task_scene(json("[[0, 0, 0, 2, 1, 1]]"), {"floor"});
    const Value split = task_scene(json("[[0, 0, 0, 1, 1, 1], [1, 0, 0, 2, 1, 1]]"), {"floor", "floor"});
    const Value a = support_components(decomposed(whole)), b = support_components(decomposed(split));
    auto key_cover = [](const Value& supports) {
        Array out;
        for (const Value& s : items(supports)) out.push_back(array({items(s).at(0), items(s).at(3)}));
        return array(out);
    };
    EXPECT_TRUE(py_eq(key_cover(a), key_cover(b)));
    ASSERT_FALSE(items(b).empty());
    EXPECT_TRUE(py_eq(json("[0, 1]"), items(items(b).at(0)).at(5)));
}

TEST(RouteRegionTests, CoveredTopNotSupportAndDisconnectedSameOwnerStaysSeparate) {
    const Value scene = task_scene(json("[[0, 0, 0, 2, 1, 2], [0, 1, 0, 1, 3, 1], [4, 0, 0, 5, 1, 1]]"),
                                   {"floor", "obstacle", "floor"}, json("[-5, -5, -5, 8, 7, 6]"));
    const Value surfaces = support_components(decomposed(scene));
    std::vector<Value> floors;
    for (const Value& s : items(surfaces))
        if (as_text(items(s).at(1)) == "floor") floors.push_back(s);
    EXPECT_EQ(2u, floors.size());
    EXPECT_FALSE(std::any_of(floors.begin(), floors.end(),
                             [](const Value& s) { return any_contains(items(s).at(3), {.5, 1, .5}); }));
    EXPECT_TRUE(std::any_of(floors.begin(), floors.end(),
                            [](const Value& s) { return any_contains(items(s).at(3), {1.8, 1, 1.8}); }));
}

}  // namespace
}  // namespace pkc
