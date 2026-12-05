#include "pkc/spatial/surfaces.hpp"

#include <algorithm>
#include <cmath>
#include <map>
#include <string>
#include <utility>
#include <vector>

#include <gtest/gtest.h>

#include "pkc/canonical.hpp"
#include "pkc/io/store.hpp"
#include "schema.hpp"
#include "pkc/scene/normalize.hpp"
#include "pkc/scene/geometry.hpp"
#include "schema.hpp"
#include "support/random.hpp"
#include "support/spatial.hpp"
#include "support/values.hpp"

namespace pkc {
namespace {

using test::json;
using test::json_eq;

const Value& b5() { static const Value v = json("[730, 0, -1096, 731, 6, -1095]"); return v; }
const Value& b6() { static const Value v = json("[730, 0, -1095, 731, 20, -1094]"); return v; }
const Value& b7() { static const Value v = json("[729, 0, -1095, 730, 7, -1093]"); return v; }

using test::box_of;

Value expanded(const Value& solid) {
    Array out;
    for (const Num& v : expanded_box(box_of(solid))) out.push_back(value(v));
    return array(out);
}

const Value& at_index(const Value& row, std::size_t i) { return items(row).at(i); }

using Ids = std::vector<std::int64_t>;

// SceneGeometry.clusters(indices): each cluster's members.
std::vector<Ids> clusters(const SceneGeometry& geometry, const Ids& indices) { return geometry.cluster_groups(indices); }

// The cluster members active in [y_lo, y_hi], which sides() uses to pick its boxes.
Ids active(const SceneGeometry& geometry, const Ids& members, double y_lo, double y_hi) {
    Ids out;
    for (std::size_t k = 0; k < members.size(); ++k) {
        const NumBox& b = geometry.boxes().at(static_cast<std::size_t>(members[k]));
        if (b[1].value < y_hi && y_lo < b[4].value) out.push_back(static_cast<std::int64_t>(k));
    }
    return out;
}

// Whether region `a` lies inside `b`, both (x_lo, z_lo, x_hi, z_hi); the solver's own is private to encounters.cpp.
bool nested(const Value& a, const Value& b) {
    auto contains = [](const Value& outer, const Value& inner) {
        auto v = [](const Value& r, std::size_t i) {
            double out = 0;
            if (!numeric(items(r).at(i), out)) throw std::invalid_argument("region bound is not a number");
            return out;
        };
        return v(outer, 0) <= v(inner, 0) && v(outer, 1) <= v(inner, 1) && v(inner, 2) <= v(outer, 2) &&
               v(inner, 3) <= v(outer, 3);
    };
    return contains(a, b) || contains(b, a);
}

// The test's sides(geometry, cluster, y): {side bounds: sorted union of its owners}, as (bounds, owners) pairs.
std::vector<std::pair<Value, Value>> sides(const SceneGeometry& geometry, const Ids& members, double y) {
    std::vector<std::pair<Value, Value>> out;
    const Value rows = geometry.sides(members, active(geometry, members, y, y));
    for (const Value& s : items(rows)) {
        Ids owners;
        for (const Value& group : items(at_index(s, 1)))
            for (const Value& o : items(group)) owners.push_back(as_int(o));
        std::sort(owners.begin(), owners.end());
        owners.erase(std::unique(owners.begin(), owners.end()), owners.end());
        Array listed;
        for (auto o : owners) listed.push_back(integer_value(o));
        out.emplace_back(at_index(s, 0), array(listed));
    }
    return out;
}

// Map equality on (key, value) pairs whose keys are distinct.
testing::AssertionResult map_eq(const std::vector<std::pair<Value, Value>>& expected,
                                 const std::vector<std::pair<Value, Value>>& actual) {
    if (expected.size() != actual.size())
        return testing::AssertionFailure() << expected.size() << " entries expected, got " << actual.size();
    for (const auto& entry : expected) {
        const Value &k = entry.first, &v = entry.second;
        auto found = std::find_if(actual.begin(), actual.end(), [&](const auto& e) { return bool(json_eq(k, e.first)); });
        if (found == actual.end()) return testing::AssertionFailure() << "missing key " << canonical_json(k);
        if (auto same = json_eq(v, found->second); !same) return same << " at key " << canonical_json(k);
    }
    return testing::AssertionSuccess();
}

Value bound(const char* axis, std::int64_t direction, const Value& plane) {
    return array({text(axis), integer_value(direction), plane});
}

const Value& at_side(const std::vector<std::pair<Value, Value>>& rows, const Value& bounds) {
    for (const auto& [k, v] : rows)
        if (json_eq(bounds, k)) return v;
    throw std::out_of_range("side bounds");
}

std::vector<std::pair<Value, Value>> by_bounds(const Value& rows) {
    std::vector<std::pair<Value, Value>> out;
    for (const Value& s : items(rows)) out.emplace_back(at_index(s, 0), s);
    return out;
}

bool interior(const NumBox& box, double x, double z) {
    return box[0].value < x && x < box[3].value && box[2].value < z && z < box[5].value;
}

bool within(const Rect& region, double x, double z) {
    return region[0].value <= x && x <= region[2].value && region[1].value <= z && z <= region[3].value;
}

TEST(ClusterTests, Real11FlushBlocksFormOneClusterWithSharedSides) {
    const SceneGeometry geometry(array({b5(), b6(), b7()}));
    const std::vector<Ids> all = clusters(geometry, {0, 1, 2});
    ASSERT_EQ(1u, all.size());
    const Ids& cluster = all[0];
    EXPECT_EQ((Ids{0, 1, 2}), cluster);
    const Value e6 = expanded(b6()), e7 = expanded(b7());
    auto e = [](const Value& b, std::size_t i) { return items(b).at(i); };
    EXPECT_TRUE(map_eq({{array({bound("Z", -1, e(e6, 2))}), json("[1, 2]")},
                         {array({bound("X", 1, e(e6, 3))}), json("[1]")},
                         {array({bound("X", -1, e(e7, 0))}), json("[2]")},
                         {array({bound("Z", 1, e(e7, 5))}), json("[2]")},
                         {array({bound("X", 1, e(e7, 3)), bound("Z", 1, e(e6, 5))}), json("[1, 2]")}},
                        sides(geometry, cluster, 6.5)));
    EXPECT_TRUE(map_eq({{array({bound("Z", -1, e(e6, 2))}), json("[1]")},
                         {array({bound("X", 1, e(e6, 3))}), json("[1]")},
                         {array({bound("X", -1, e(e6, 0))}), json("[1]")},
                         {array({bound("Z", 1, e(e6, 5))}), json("[1]")}},
                        sides(geometry, cluster, 7.5)));
}

TEST(ClusterTests, LowerAndUpperSidesOnOneSideAreNested) {
    const SceneGeometry geometry(array({b6(), b7()}));
    const std::vector<Ids> all = clusters(geometry, {0, 1});
    ASSERT_EQ(1u, all.size());
    const Ids& cluster = all[0];
    const auto low = by_bounds(geometry.sides(cluster, {0, 1}));
    const auto high = by_bounds(geometry.sides(cluster, {0}));
    const Value& west_low = at_side(low, array({bound("X", -1, items(expanded(b7())).at(0))}));
    const Value& west_high = at_side(high, array({bound("X", -1, items(expanded(b6())).at(0))}));
    EXPECT_TRUE(nested(at_index(west_low, 2), at_index(west_high, 2)));
    for (const auto& entry : low) {
        const Value& side = entry.second;
        EXPECT_TRUE(std::any_of(high.begin(), high.end(),
                                [&](const auto& other) { return nested(at_index(side, 2), at_index(other.second, 2)); }));
    }
}

TEST(ClusterTests, RingEnclosesOneBoundedPocket) {
    const Value ring_value = json("[[0, 0, 0, 3, 1, 1], [0, 0, 2, 3, 1, 3], [0, 0, 0, 1, 1, 3], [2, 0, 0, 3, 1, 3]]");
    std::vector<NumBox> ring;
    for (const Value& b : items(ring_value)) ring.push_back(box_of(b));
    const std::vector<Rect> rects = free_rectangles(ring);
    EXPECT_TRUE(std::any_of(rects.begin(), rects.end(), [](const Rect& r) {
        return r[0].value == 1 && r[1].value == 1 && r[2].value == 2 && r[3].value == 2;
    }));
    EXPECT_EQ(1, std::count_if(rects.begin(), rects.end(), [](const Rect& r) {
                  return std::all_of(r.begin(), r.end(), [](const Num& v) { return std::isfinite(v.value); });
              }));
}

TEST(ClusterTests, BlocksARealGapApartAreSeparateClusters) {
    const SceneGeometry apart(json("[[0, 0, 0, 1, 2, 1], [1.612, 0, 0, 2.612, 2, 1]]"));
    EXPECT_EQ((std::vector<Ids>{{0}, {1}}), clusters(apart, {0, 1}));
    const SceneGeometry close(json("[[0, 0, 0, 1, 2, 1], [1.5, 0, 0, 2.5, 2, 1]]"));
    EXPECT_EQ((std::vector<Ids>{{0, 1}}), clusters(close, {0, 1}));
}

TEST(ClusterTests, OutOfScopeSolidsAreIgnored) {
    const SceneGeometry geometry(array({b5(), b6(), b7()}));
    EXPECT_EQ((std::vector<Ids>{{1}}), clusters(geometry, {1}));
}

TEST(ClusterTests, RandomUnionsAreCoveredExactlyByMaximalSides) {
    test::Random rng(7);
    auto overlaps = [](const NumBox& b, const std::array<double, 4>& r) {
        return b[0].value < r[2] && r[0] < b[3].value && b[2].value < r[3] && r[1] < b[5].value;
    };
    for (int iteration = 0; iteration < 60; ++iteration) {
        std::vector<NumBox> boxes;
        const std::int64_t count = rng.randint(1, 5);
        for (std::int64_t i = 0; i < count; ++i) {
            const double x = static_cast<double>(rng.randint(0, 6)) / 2;
            const double z = static_cast<double>(rng.randint(0, 6)) / 2;
            const double dx = static_cast<double>(rng.randint(1, 4)) / 2;
            const double dz = static_cast<double>(rng.randint(1, 4)) / 2;
            boxes.push_back({flt(x), whole(0), flt(z), flt(x + dx), whole(1), flt(z + dz)});
        }
        const std::vector<Rect> rects = free_rectangles(boxes);
        for (int i = 0; i < 300; ++i) {
            const double x = rng.uniform(-1, 6);
            const double z = rng.uniform(-1, 6);
            const bool free = std::none_of(boxes.begin(), boxes.end(), [&](const NumBox& b) { return interior(b, x, z); });
            EXPECT_EQ(free, std::any_of(rects.begin(), rects.end(), [&](const Rect& r) { return within(r, x, z); }))
                << "iteration " << iteration << " point " << x << ", " << z;
        }
        for (const Rect& rect : rects) {
            const std::array<double, 4> r{rect[0].value, rect[1].value, rect[2].value, rect[3].value};
            EXPECT_FALSE(std::any_of(boxes.begin(), boxes.end(), [&](const NumBox& b) { return overlaps(b, r); }))
                << "iteration " << iteration;
            for (const auto& [i, step] : std::vector<std::pair<int, double>>{{0, -1e-6}, {1, -1e-6}, {2, 1e-6}, {3, 1e-6}}) {
                if (std::isinf(r[i])) continue;
                std::array<double, 4> grown = r;
                grown[i] += step;
                EXPECT_TRUE(std::any_of(boxes.begin(), boxes.end(), [&](const NumBox& b) { return overlaps(b, grown); }))
                    << "iteration " << iteration << " side " << i;
            }
        }
    }
}

TEST(ClusterTests, ClustersMatchThePairwiseDefinitionWithNearGaps) {
    test::Random rng(13);
    const std::vector<double> offsets{0, 0, .005, .007};
    for (int iteration = 0; iteration < 40; ++iteration) {
        Array solids;
        const std::int64_t count = rng.randint(2, 25);
        for (std::int64_t i = 0; i < count; ++i) {
            const std::int64_t xi = rng.randint(-4, 4);
            const double x = 2.6 * static_cast<double>(xi) + rng.choice(offsets);
            const double z = 2.6 * static_cast<double>(rng.randint(-4, 4));
            const std::int64_t y0 = rng.randint(0, 2);
            const std::int64_t y1 = rng.randint(3, 4);
            solids.push_back(array({real(x), integer_value(y0), real(z), real(x + 2), integer_value(y1), real(z + 2)}));
        }
        const SceneGeometry geometry(array(solids));
        const std::int64_t k = rng.randint(1, static_cast<std::int64_t>(solids.size()));
        Ids indices;
        for (std::size_t i : rng.sample(solids.size(), static_cast<std::size_t>(k)))
            indices.push_back(static_cast<std::int64_t>(i));
        std::sort(indices.begin(), indices.end());
        const std::vector<NumBox>& boxes = geometry.boxes();
        std::map<std::int64_t, std::int64_t> parent;
        for (auto i : indices) parent[i] = i;
        auto root = [&](std::int64_t i) {
            while (parent.at(i) != i) i = parent.at(i);
            return i;
        };
        for (std::size_t a = 0; a < indices.size(); ++a)
            for (std::size_t b = a + 1; b < indices.size(); ++b) {
                const NumBox &ba = boxes.at(static_cast<std::size_t>(indices[a])),
                             &bb = boxes.at(static_cast<std::size_t>(indices[b]));
                bool near = true;
                for (int axis = 0; axis < 3; ++axis)
                    near = near && std::max(ba[axis].value, bb[axis].value) -
                                           std::min(ba[axis + 3].value, bb[axis + 3].value) < .006;
                if (near) parent[root(indices[b])] = root(indices[a]);
            }
        std::vector<std::int64_t> roots;
        std::map<std::int64_t, Ids> groups;
        for (auto i : indices) {
            const std::int64_t r = root(i);
            if (!groups.count(r)) roots.push_back(r);
            groups[r].push_back(i);
        }
        std::vector<Ids> expected;
        for (auto r : roots) expected.push_back(groups[r]);
        std::sort(expected.begin(), expected.end());
        EXPECT_EQ(expected, clusters(geometry, indices)) << canonical_json(array(solids));
    }
}

TEST(ClusterTests, NearMatchesAScanOnCellBordersAndLongBoxes) {
    test::Random rng(11);
    const std::vector<std::int64_t> sizes{1, 1, 3, 13};
    for (int iteration = 0; iteration < 40; ++iteration) {
        Array solids;
        const std::int64_t count = rng.randint(1, 30);
        for (std::int64_t i = 0; i < count; ++i) {
            const std::int64_t x = rng.randint(-20, 20);
            const std::int64_t z = rng.randint(-20, 20);
            const std::int64_t y = rng.randint(0, 5);
            const std::int64_t dx = rng.choice(sizes);
            const std::int64_t dz = rng.choice(sizes);
            solids.push_back(array({integer_value(x), integer_value(y), integer_value(z), integer_value(x + dx),
                                    integer_value(6), integer_value(z + dz)}));
        }
        const SceneGeometry geometry(array(solids));
        // Every element of a choice's list is drawn before the choice itself.
        auto corner = [&]() {
            const double a = rng.uniform(-30, 30);
            const double b = 4. * static_cast<double>(rng.randint(-8, 8));
            const double c = static_cast<double>(rng.randint(-25, 25)) - .3;
            return rng.choice(std::vector<double>{a, b, c});
        };
        auto extent = [&]() {
            const double c = rng.uniform(0, 20);
            return rng.choice(std::vector<double>{0., 4., c});
        };
        for (int i = 0; i < 50; ++i) {
            const double x0 = corner();
            const double z0 = corner();
            const double x1 = x0 + extent();
            const double z1 = z0 + extent();
            Ids expected;
            for (std::size_t j = 0; j < geometry.boxes().size(); ++j) {
                const NumBox& b = geometry.boxes()[j];
                if (b[0].value <= x1 && x0 <= b[3].value && b[2].value <= z1 && z0 <= b[5].value)
                    expected.push_back(static_cast<std::int64_t>(j));
            }
            EXPECT_EQ(expected, geometry.near(x0, z0, x1, z1)) << canonical_json(array(solids));
        }
    }
}

// The face table names blocks "b0", "b1", ... for the solids in order.
SceneGeometry named(const Value& solids) {
    std::vector<std::string> ids;
    for (std::size_t i = 0; i < items(solids).size(); ++i) ids.push_back("b" + std::to_string(i));
    return SceneGeometry(solids, ids);
}

std::vector<std::string> names(const SceneGeometry& geometry, int axis, std::int64_t sign) {
    std::vector<std::string> out;
    for (const Face& f : geometry.faces(axis, sign)) out.push_back(f.name);
    return out;
}

double rect_at(const Value& rect, std::size_t i) { return num(items(rect).at(i)).value; }

TEST(FaceTableTests, ATopCutFullyAcrossIsTwoNumberedFacesWithExactClipEdges) {
    const SceneGeometry geometry = named(json("[[0, 0, 0, 3, 1, 1], [1, 1, -1, 2, 2, 2]]"));
    EXPECT_EQ((std::vector<std::string>{"b0#1", "b0#2", "b1"}), names(geometry, 1, 1));
    const Face &left = geometry.face("b0#1"), &right = geometry.face("b0#2");
    EXPECT_EQ(Ids{0}, left.members);
    EXPECT_EQ(Ids{0}, right.members);
    EXPECT_NE(left.id, right.id);
    ASSERT_EQ(1u, left.regions.size());
    ASSERT_EQ(1u, right.regions.size());
    // The neighbour's expanded edges clip the cover exactly; every region edge, a clipped one included, keeps the solver
    // clearance inside the cover.
    EXPECT_EQ(0.699999988079071, rect_at(left.cover[0], 2));
    EXPECT_EQ(2.300000011920929, rect_at(right.cover[0], 0));
    EXPECT_EQ(0.699999988079071 - kSolverMargin, rect_at(left.regions[0], 2));
    EXPECT_EQ(2.300000011920929 + kSolverMargin, rect_at(right.regions[0], 0));
    EXPECT_LT(rect_at(left.cover[0], 0), rect_at(left.regions[0], 0));
    EXPECT_EQ(&left, geometry.face_by_id(left.id));
    EXPECT_EQ(2u, geometry.faces_of(0, 1, 1).size());
    // b0 crosses b1's expanded underside, so it too is cut in two.
    EXPECT_EQ((std::vector<std::string>{"b0 under", "b1 under#1", "b1 under#2"}), names(geometry, 1, -1));
    EXPECT_EQ(nullptr, geometry.find_face("b0"));
}

TEST(FaceTableTests, ANotchKeepsOneFaceOfSeveralRegions) {
    const SceneGeometry geometry = named(json("[[0, 0, 0, 3, 1, 1], [1, 1, 0, 2, 2, 0.5]]"));
    const std::vector<const Face*> tops = geometry.faces_of(0, 1, 1);
    ASSERT_EQ(1u, tops.size());
    EXPECT_EQ("b0", tops[0]->name);
    EXPECT_EQ(3u, tops[0]->regions.size());
}

TEST(FaceTableTests, FlushNeighboursShareATopAndSidesAreNamedByTheirNormal) {
    const SceneGeometry geometry = named(json("[[0, 0, 0, 3, 1, 1], [3, 0, 0, 4, 1, 1]]"));
    EXPECT_EQ((std::vector<std::string>{"b0+b1"}), names(geometry, 1, 1));
    EXPECT_EQ((Ids{0, 1}), geometry.face("b0+b1").members);
    EXPECT_EQ((std::vector<std::string>{"b0+b1 under"}), names(geometry, 1, -1));
    EXPECT_EQ((std::vector<std::string>{"b1 X+"}), names(geometry, 0, 1));  // b0's X+ side is buried
    EXPECT_EQ((std::vector<std::string>{"b0 X-"}), names(geometry, 0, -1));
    EXPECT_EQ((std::vector<std::string>{"b0+b1 Z-"}), names(geometry, 2, -1));
    // A side's vertical extent (its first tangent, Y) is not eroded; its horizontal one is.
    const Face& side = geometry.face("b1 X+");
    ASSERT_EQ(1u, side.regions.size());
    EXPECT_EQ(rect_at(side.cover[0], 0), rect_at(side.regions[0], 0));
    EXPECT_EQ(rect_at(side.cover[0], 2), rect_at(side.regions[0], 2));
    EXPECT_LT(rect_at(side.cover[0], 1), rect_at(side.regions[0], 1));
}

// Covers drop pieces narrower than half the minimum free width (0.006); a 0.00605 strip stays, and the clearance on its
// free edge leaves less than that to stand on.
TEST(FaceTableTests, AFaceTooNarrowToStandInsideIsKeptWithoutRegions) {
    const SceneGeometry geometry = named(json("[[0, 0, 0, 1, 1, 1], [0.00605, 0, -1, 3, 3, 2]]"));
    const std::vector<const Face*> tops = geometry.faces_of(0, 1, 1);
    ASSERT_EQ(1u, tops.size());
    EXPECT_FALSE(tops[0]->cover.empty());
    EXPECT_TRUE(tops[0]->regions.empty());
    for (const Face& f : geometry.contact_faces(1, 1)) EXPECT_NE("b0", f.name);
}

// The table is contact_options over every solid: its faces with regions are the rows at the solver clearance, and every
// face's cover is the row at clearance 0; two instances name alike.
void expect_table_matches_contact_options(const Value& solids, const std::vector<std::string>& ids) {
    const SceneGeometry geometry(solids, ids), again(solids, ids);
    Ids all(items(solids).size());
    for (std::size_t i = 0; i < all.size(); ++i) all[i] = static_cast<std::int64_t>(i);
    for (int axis = 0; axis < 3; ++axis)
        for (std::int64_t sign : {-1, 1}) {
            SCOPED_TRACE(axis * 10 + sign);
            const Value cleared = geometry.contact_options(axis, sign, real(kSolverMargin), all);
            const Value exact = geometry.contact_options(axis, sign, integer_value(0), all);
            const std::vector<Face>& contact = geometry.contact_faces(axis, sign);
            const std::vector<Face>& faces = geometry.faces(axis, sign);
            ASSERT_EQ(items(cleared).size(), contact.size());
            for (std::size_t k = 0; k < contact.size(); ++k) {
                const Array& row = items(items(cleared)[k]);
                EXPECT_EQ(as_text(row[0]), contact[k].id);
                EXPECT_TRUE(json_eq(row[1], contact[k].plane));
                EXPECT_TRUE(json_eq(row[3], array(contact[k].regions)));
            }
            ASSERT_EQ(items(exact).size(), faces.size());
            for (std::size_t k = 0; k < faces.size(); ++k) {
                const Array& row = items(items(exact)[k]);
                EXPECT_EQ(as_text(row[0]), faces[k].id);
                EXPECT_TRUE(json_eq(row[3], array(faces[k].cover)));
                EXPECT_EQ(faces[k].name, again.faces(axis, sign)[k].name);
            }
        }
}

TEST(FaceTableTests, TheTableIsContactOptionsOverEverySolid) {
    for (const char* solids : {"[[0, 0, 0, 3, 1, 1], [1, 1, -1, 2, 2, 2]]", "[[0, 0, 0, 3, 1, 1], [1, 1, 0, 2, 2, 0.5]]",
                               "[[0, 0, 0, 3, 1, 1], [3, 0, 0, 4, 1, 1]]"}) {
        SCOPED_TRACE(solids);
        const Value value = json(solids);
        expect_table_matches_contact_options(value, {"b0", "b1"});
    }
    for (const char* name : {"physical-anchors.json", "extended-anchors.json"}) {
        SCOPED_TRACE(name);
        const Value fixture = read_json(std::string(PKC_TEST_FIXTURES) + "/../../cases/real11/" + name);
        const Value scene = prepare_scene(at(fields(fixture), "request"));
        std::vector<std::string> ids(items(at(fields(at(fields(scene), "collisionScene")), "solids")).size());
        for (const Value& b : items(at(fields(scene), "blocks")))
            ids.at(static_cast<std::size_t>(as_int(at(fields(b), "solidIndex")))) = as_text(at(fields(b), "id"));
        expect_table_matches_contact_options(at(fields(at(fields(scene), "collisionScene")), "solids"), ids);
        const SceneGeometry geometry = scene_geometry(scene);
        for (const Value& f : items(geometry.faces_value()))
            EXPECT_EQ(&geometry.face(as_text(at(fields(f), "name"))), geometry.face_by_id(as_text(at(fields(f), "id"))));
    }
}


}  // namespace
}  // namespace pkc
