#include "pkc/spatial/cells.hpp"

#include <algorithm>
#include <map>
#include <set>
#include <string>
#include <vector>

#include <gtest/gtest.h>

#include "pkc/scene/geometry.hpp"
#include "pkc/scene/static_collision.hpp"
#include "pkc/vertical.hpp"
#include "schema.hpp"
#include "support/random.hpp"
#include "support/spatial.hpp"
#include "support/values.hpp"

namespace pkc {
namespace {

using test::json;
using test::key;
using test::json_eq;

const double kBodyHeight = f32(1.8);     // the player's height
const double kHalfWidth = f32(0.6) / 2;  // half the player's width

using test::scene_for;
using test::decomposed;
using test::box_of;
using test::value_of;
using test::contains_point;
using test::Cell;
using test::cells;
using test::locate;

// Cell id -> adjacent cell ids, from the portals.
std::map<std::int64_t, std::vector<std::int64_t>> neighbors(const Decomposition& d) {
    std::map<std::int64_t, std::vector<std::int64_t>> out;
    for (std::size_t i = 0; i < d.cells.size(); ++i) out[static_cast<std::int64_t>(i)];
    for (const Portal& portal : d.portals) {
        const auto [a, b] = portal.cells;
        out[a].push_back(b);
        out[b].push_back(a);
    }
    return out;
}

Value solids_value(const std::vector<std::vector<double>>& solids) {
    Array out;
    for (const auto& s : solids) {
        Array row;
        for (double v : s) row.push_back(v == static_cast<std::int64_t>(v) ? integer_value(static_cast<std::int64_t>(v)) : real(v));
        out.push_back(array(row));
    }
    return array(out);
}

TEST(CellGeometryTests, RandomPointsAndDisjointInteriorsMatchObstacleUnion) {
    const Value solids = json("[[-1, 0, -1, 1, 1, 1], [0, 0, 0, 2, 2, 2], [0.2, 0.2, 0.2, 0.4, 0.4, 0.4]]");
    const Decomposition d = decomposed(scene_for(items(solids)));
    const NumBox& bounds = d.bounds;
    std::vector<NumBox> expanded;
    for (const Value& s : items(solids)) expanded.push_back(expanded_box(box_of(s)));
    test::Random rng(42);
    for (int i = 0; i < 1500; ++i) {
        std::array<double, 3> point;
        for (int a = 0; a < 3; ++a) point[a] = rng.uniform(bounds[a].value, bounds[a + 3].value);
        const bool occupied = std::any_of(expanded.begin(), expanded.end(), [&](const NumBox& b) {
            for (int a = 0; a < 3; ++a)
                if (!(b[a].value < point[a] && point[a] < b[a + 3].value)) return false;
            return true;
        });
        EXPECT_EQ(!occupied, !locate(d, point).empty());
    }
    std::vector<Cell> volumes;
    for (const Cell& c : cells(d))
        if (c.dimension == 3) volumes.push_back(c);
    for (std::size_t i = 0; i < volumes.size(); ++i)
        for (std::size_t j = i + 1; j < volumes.size(); ++j) {
            const auto overlap = intersection(volumes[i].bounds, volumes[j].bounds);
            EXPECT_TRUE(!overlap || dimension(*overlap) < 3);
        }
}

TEST(CellGeometryTests, ContactBoundaryBetweenFloorAndExactBodyHeightCeilingSurvives) {
    const Decomposition d =
        decomposed(scene_for(items(solids_value({{-3, -1, -3, 3, 0, 3}, {-3, kBodyHeight, -3, 3, 3, 3}}))));
    EXPECT_FALSE(locate(d, {0, 0, 0}).empty());
    EXPECT_TRUE(locate(d, {0, -.001, 0}).empty());
    EXPECT_TRUE(locate(d, {0, .001, 0}).empty());
    const std::vector<Cell> all = cells(d);
    EXPECT_TRUE(std::any_of(all.begin(), all.end(),
                            [](const Cell& c) { return c.dimension == 2 && contains_point(c.bounds, {0, 0, 0}); }));
    std::set<ContactPatchKind> kinds;
    for (const ContactPatch& p : d.contacts)
        if (contains_point(p.bounds, {0, 0, 0})) kinds.insert(p.kind);
    EXPECT_EQ((std::set<ContactPatchKind>{ContactPatchKind::support, ContactPatchKind::ceiling}), kinds);
}

TEST(CellGeometryTests, PartialPortalsAndPhysicalContactProvenance) {
    const Decomposition d = decomposed(scene_for(items(json("[[0, 0, 0, 1, 1, 1], [2, 0, 1, 3, 2, 2]]"))));
    const std::vector<Cell> all = cells(d);
    bool partial = false;
    for (const Portal& portal : d.portals) {
        const Cell &a = all.at(portal.cells[0]), &b = all.at(portal.cells[1]);
        const auto overlap = intersection(a.bounds, b.bounds);
        ASSERT_TRUE(overlap.has_value());
        EXPECT_TRUE(json_eq(value_of(*overlap), value_of(portal.bounds)));
        const int portal_dimension = dimension(portal.bounds);
        EXPECT_GE(portal_dimension, std::min(a.dimension, b.dimension) - 1);
        partial = partial || (portal_dimension == 2 && !json_eq(value_of(portal.bounds), value_of(a.bounds)));
    }
    EXPECT_TRUE(partial);
    for (const ContactPatch& p : d.contacts) {
        EXPECT_EQ(std::to_string(p.solid), p.owner);
        EXPECT_EQ(p.bounds[p.axis].value, p.bounds[p.axis + 3].value);
    }
}

TEST(CellGeometryTests, SplitAndReorderedSolidsPreserveFreeSpaceOnFacesAndVolume) {
    const Value whole = json("[[0, 0, 0, 2, 1, 1]]"), split = json("[[1, 0, 0, 2, 1, 1], [0, 0, 0, 1, 1, 1]]");
    const Decomposition a = decomposed(scene_for(items(whole))), b = decomposed(scene_for(items(split)));
    std::vector<NumBox> expanded;
    for (const Value& s : items(split)) expanded.push_back(expanded_box(box_of(s)));
    for (const Value& s : items(whole)) expanded.push_back(expanded_box(box_of(s)));
    std::array<std::vector<double>, 3> axes;
    for (int i = 0; i < 3; ++i) {
        std::set<double> values{-5, 6, 0, .5, 1, 1.5, 2};
        for (const NumBox& v : expanded) values.insert({v[i].value, v[i + 3].value});
        axes[i].assign(values.begin(), values.end());
    }
    for (double x : axes[0])
        for (double y : axes[1])
            for (double z : axes[2])
                EXPECT_EQ(locate(a, {x, y, z}).empty(), locate(b, {x, y, z}).empty()) << x << ", " << y << ", " << z;
    Array reversed(items(split).rbegin(), items(split).rend());
    const Decomposition c = decomposed(scene_for(reversed));
    Array b_bounds, c_bounds;
    for (const Cell& v : cells(b)) b_bounds.push_back(value_of(v.bounds));
    for (const Cell& v : cells(c)) c_bounds.push_back(value_of(v.bounds));
    EXPECT_TRUE(json_eq(array(b_bounds), array(c_bounds)));
}

TEST(CellGeometryTests, CornerOnlyFreeConnectionHasAnIncidenceRoute) {
    const double h = kHalfWidth;
    const Decomposition d =
        decomposed(scene_for(items(solids_value({{h, 0, h, 3 - h, 10, 3 - h}, {-3 + h, 0, -3 + h, -h, 10, -h}})),
                             json("[-3, 0, -3, 3, 10, 3]")));
    std::vector<std::int64_t> pending;
    for (std::size_t i : locate(d, {-1, 1, 1})) pending.push_back(static_cast<std::int64_t>(i));
    std::set<std::int64_t> target, seen(pending.begin(), pending.end());
    for (std::size_t i : locate(d, {1, 1, -1})) target.insert(static_cast<std::int64_t>(i));
    const auto adjacent = neighbors(d);
    while (!pending.empty()) {
        const std::int64_t cell = pending.back();
        pending.pop_back();
        for (std::int64_t neighbor : adjacent.at(cell))
            if (seen.insert(neighbor).second) pending.push_back(neighbor);
    }
    EXPECT_TRUE(std::any_of(target.begin(), target.end(), [&](std::int64_t t) { return seen.count(t) > 0; }));
    EXPECT_FALSE(locate(d, {0, 1, 0}).empty());
}

TEST(CellGeometryTests, GeometryLimitAndDeadlineDoNotSilentlyTruncate) {
    const Scene scene = scene_for(items(json("[[0, 0, 0, 1, 1, 1]]")));
    EXPECT_THROW(decompose(scene, 1, std::nullopt, true), std::invalid_argument);
    EXPECT_THROW(decompose(scene, 20000, -1.0, true), Timeout);  // a deadline already past
}

}  // namespace
}  // namespace pkc
