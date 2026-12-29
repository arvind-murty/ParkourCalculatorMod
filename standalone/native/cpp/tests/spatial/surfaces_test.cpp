#include "pkc/spatial/surfaces.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <map>
#include <string>
#include <tuple>
#include <utility>
#include <vector>

#include <gtest/gtest.h>

#include "pkc/canonical.hpp"
#include "pkc/io/store.hpp"
#include "pkc/scene/normalize.hpp"
#include "pkc/scene/geometry.hpp"
#include "pkc/spatial/regions.hpp"
#include "pkc/vertical.hpp"
#include "schema.hpp"
#include "support/generation.hpp"
#include "support/spatial.hpp"
#include "support/values.hpp"

namespace pkc {
namespace {

using test::faces_of;
using test::json;
using test::json_eq;
using test::bound_text;
using test::key;
using test::named;
using test::way_text;

using Ids = std::vector<std::int64_t>;

std::vector<std::string> names(const SceneGeometry& geometry, int axis, std::int64_t sign) {
    std::vector<std::string> out;
    for (const Face& f : geometry.faces(axis, sign)) out.push_back(f.name);
    return out;
}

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
    EXPECT_EQ(0.699999988079071, left.cover[0][2]);
    EXPECT_EQ(2.300000011920929, right.cover[0][0]);
    EXPECT_EQ(0.699999988079071 - kSolverMargin, left.regions[0][2]);
    EXPECT_EQ(2.300000011920929 + kSolverMargin, right.regions[0][0]);
    EXPECT_LT(left.cover[0][0], left.regions[0][0]);
    EXPECT_EQ(&left, geometry.face_by_id(left.id));
    EXPECT_EQ(2u, faces_of(geometry, 0, 1, 1).size());
    // b0 crosses b1's expanded underside, so it too is cut in two.
    EXPECT_EQ((std::vector<std::string>{"b0 under", "b1 under#1", "b1 under#2"}), names(geometry, 1, -1));
    EXPECT_EQ(nullptr, geometry.find_face("b0"));
}

TEST(FaceTableTests, ANotchKeepsOneFaceOfSeveralRegions) {
    const SceneGeometry geometry = named(json("[[0, 0, 0, 3, 1, 1], [1, 1, 0, 2, 2, 0.5]]"));
    const std::vector<const Face*> tops = faces_of(geometry, 0, 1, 1);
    ASSERT_EQ(1u, tops.size());
    EXPECT_EQ("b0", tops[0]->name);
    EXPECT_EQ(3u, tops[0]->regions.size());
    // The U around the notch (x 0.7-2.3, z to 0.8) as its maximal rectangles: two arms and the strip joining them,
    // overlapping in the corners; the edges along the notch are closed, the block's own edges open.
    const Face& top = *tops[0];
    ASSERT_EQ(3u, top.cover.size());
    for (std::size_t k = 0; k < 3; ++k) {
        const bool strip = top.cover[k][1] > 0;  // the strip starts at z 0.8, the arms at the block's -0.3
        EXPECT_EQ(strip, top.closed[k][1]) << k;  // z0: the notch's edge for the strip, the block's for an arm
        EXPECT_FALSE(top.closed[k][3]) << k;      // z1: the block's own edge
    }
    // A point on the line where an arm meets the strip is strictly inside the strip (split into disjoint strips along
    // that line, it was strictly inside neither).
    const double seam = 1 - f32(.6) / 2;
    EXPECT_TRUE(overlaps(top, {seam, 1., seam, 1.}));
    EXPECT_FALSE(overlaps(top, {1.5, .5, 1.5, .5}));  // inside the notch
}

// A cover edge another block hides is closed and a member's own edge open: floor A x 0-1, floor B x 1-2, wall W on B.
TEST(FaceTableTests, HiddenCoverEdgesAreClosedAndOwnEdgesOpen) {
    const SceneGeometry geometry(test::boxes_of(json("[[0, 0, 0, 1, 1, 1], [1, 0, 0, 2, 1, 1], [1, 1, 0, 2, 3, 1]]")),
                                 {"A", "B", "W"});
    const double edge = 1 - f32(.6) / 2;  // W's expanded X- plane
    // W's X- face starts at height 1, where A hides it: feet at 1 meet it, feet at 3 (its own top) do not.
    const Face& wall = geometry.face("W X-");
    EXPECT_TRUE(overlaps(wall, {1., .5, 1., .5}));
    EXPECT_FALSE(overlaps(wall, {3., .5, 3., .5}));
    // A's top ends at W's plane, where W hides it: a point against W stands on it; past B's far edge nothing does.
    const Face& floor = geometry.face("A");
    EXPECT_TRUE(overlaps(floor, {edge, .5, edge, .5}));
    EXPECT_FALSE(overlaps(floor, {-f32(.6) / 2, .5, -f32(.6) / 2, .5}));  // A's own -x edge
    EXPECT_EQ(0u, cover_rectangle(floor, edge, .5));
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
    EXPECT_EQ(side.cover[0][0], side.regions[0][0]);
    EXPECT_EQ(side.cover[0][2], side.regions[0][2]);
    EXPECT_LT(side.cover[0][1], side.regions[0][1]);
}

// Covers drop pieces narrower than half the minimum free width (0.006); a 0.00605 strip stays, and the clearance on its
// free edge leaves less than that to stand on.
TEST(FaceTableTests, AFaceTooNarrowToStandInsideIsKeptWithoutRegions) {
    const SceneGeometry geometry = named(json("[[0, 0, 0, 1, 1, 1], [0.00605, 0, -1, 3, 3, 2]]"));
    const std::vector<const Face*> tops = faces_of(geometry, 0, 1, 1);
    ASSERT_EQ(1u, tops.size());
    EXPECT_FALSE(tops[0]->cover.empty());
    EXPECT_TRUE(tops[0]->regions.empty());
    for (const Face* f : geometry.contact_faces(1, 1)) EXPECT_NE("b0", f->name);
}

using Ways = std::vector<std::vector<std::string>>;

// Each way's bounds as text, ways sorted: their order is not a decision.
Ways way_texts(const std::vector<FaceSide>& ways) {
    Ways out;
    for (const FaceSide& s : ways) out.push_back(way_text(s));
    std::sort(out.begin(), out.end());
    return out;
}

Ways sorted(Ways ways) {
    for (auto& w : ways) std::sort(w.begin(), w.end());
    std::sort(ways.begin(), ways.end());
    return ways;
}

TEST(FaceSideTests, ASideFacesSidesAreItsOwnItsEndsAndEachGapInTheCoverGiven) {
    // Tall b0 and b2 with low b1 between them along z (x 0-1) are one X+ face. Over its whole cover its sides are its
    // own (x >= 1.3) and past its two ends; over the cover at feet above b1 (b0's and b2's parts) there is also the
    // gap between them, one side bounded on both ends.
    const SceneGeometry geometry = named(json("[[0, 0, 0, 1, 4, 1], [0, 0, 1, 1, 1, 3], [0, 0, 3, 1, 4, 4]]"));
    const Face& face = geometry.face("b0+b1+b2 X+");
    auto sides = [&](double feet) {
        std::vector<Rect> cover;  // an X face's rectangles are [y0, z0, y1, z1]
        for (const Rect& r : face.cover)
            if (r[0] < feet && feet < r[2]) cover.push_back(r);
        std::vector<std::vector<std::string>> out;
        for (const FaceSide& s : face_sides(face, cover)) {
            std::vector<std::string> bounds;
            for (const SideBound& b : s.bounds) bounds.push_back(bound_text(b));
            out.push_back(bounds);
        }
        return out;
    };
    using Sides = std::vector<std::vector<std::string>>;
    EXPECT_EQ((Sides{{"X >= 1.3000"}, {"Z <= -0.3000"}, {"Z >= 4.3000"}}), sides(.5));
    EXPECT_EQ((Sides{{"X >= 1.3000"}, {"Z <= -0.3000"}, {"Z <= 2.7000", "Z >= 1.3000"}, {"Z >= 4.3000"}}), sides(1.42));
}

using Openings = std::vector<std::vector<std::string>>;

Openings openings_at(const Face& face, double feet) {
    Openings out;
    for (const FaceSide& s : openings(face, feet, feet)) {
        out.emplace_back();
        for (const SideBound& b : s.bounds) out.back().push_back(bound_text(b));
    }
    return out;
}

TEST(OpeningTests, AClosedEndIsNoOpening) {
    // Block b0 (top 1.0) stands flush in front of tall b1; overhead b2 (feet above 0.7), floor b3 (top 0.5) and tall b4
    // carry the wall on. Below b0's top b0 hides b1's part, so the wall starts at -0.7, closed; at its top and above it
    // starts at b1's own end. At feet 0.54, under b2 and over b3, only b4 is left. The same wall facing z.
    const char* const facing_x = "[[-1, 0, -2, 0, 1, -1], [0, 0, -2, 1, 3, -1], [0, 2.5, -1, 1, 4, 3], "
                                 "[0, 0, -1, 1, 0.5, 3], [0, 0, 3, 1, 3, 4]]";
    const char* const facing_z = "[[-2, 0, -1, -1, 1, 0], [-2, 0, 0, -1, 3, 1], [-1, 2.5, 0, 3, 4, 1], "
                                 "[-1, 0, 0, 3, 0.5, 1], [3, 0, 0, 4, 3, 1]]";
    for (const bool x : {true, false}) {
        SCOPED_TRACE(x);
        const SceneGeometry geometry = named(json(x ? facing_x : facing_z));
        const Face& wall = geometry.face(x ? "b1+b2+b3+b4 X-" : "b1+b2+b3+b4 Z-");
        const std::string along = x ? "Z" : "X";
        const std::vector<std::string> far{along + " >= 4.3000"};
        EXPECT_EQ((Openings{far}), openings_at(wall, .92));
        EXPECT_EQ((Openings{{along + " <= -2.3000"}, far}), openings_at(wall, 1.));
        EXPECT_EQ((Openings{{along + " <= -2.3000"}, far}), openings_at(wall, 1.5));
        EXPECT_EQ((Openings{{along + " <= 2.7000"}, far}), openings_at(wall, .54));
        EXPECT_EQ(Openings{}, openings_at(wall, 5.));
    }
}

TEST(OpeningTests, AGapIsClosedOnlyWhenBothItsWallsAre) {
    // Tall b0 and b2 with low b1 between them, and b3 in front of the gap over b1: across all of it, or beside b0 only.
    const auto wall = [](const char* b3) {
        const SceneGeometry geometry =
            named(json("[[0, 0, 0, 1, 4, 1], [0, 0, 1, 1, 1, 3], [0, 0, 3, 1, 4, 4], " + std::string(b3) + "]"));
        return openings_at(geometry.face("b0+b1+b2 X-"), 1.42);
    };
    const std::vector<std::string> low{"Z <= -0.3000"}, high{"Z >= 4.3000"};
    EXPECT_EQ((Openings{low, high}), wall("[-1, 1.5, 1, 0, 4, 3]"));
    EXPECT_EQ((Openings{low, {"Z <= 2.7000", "Z >= 0.7000"}, high}), wall("[-1, 1.5, 1, 0, 4, 1.5]"));
}

TEST(WaysOffTests, AConvexTopHasItsFourSides) {
    const SceneGeometry geometry = named(json("[[0, 0, 0, 1, 1, 1]]"));
    const Face& top = geometry.face("b0");
    const Ways expected = sorted({{"X <= -0.3000"}, {"X >= 1.3000"}, {"Z <= -0.3000"}, {"Z >= 1.3000"}});
    EXPECT_EQ(expected, way_texts(ways_off(top)));
    EXPECT_EQ(expected, way_texts(face_sides(top, top.cover)));
}

TEST(WaysOffTests, ANotchIsOneWayBoundedOnEverySide) {
    // L: cover x -.3..3.3 by z -.3..1.3 and x -.3..1.3 by z -.3..3.3; the notch past both inner edges is one way.
    const SceneGeometry l = named(json("[[0, 0, 0, 3, 1, 1], [0, 0, 1, 1, 1, 3]]"));
    const Face& ell = l.face("b0+b1");
    EXPECT_EQ(sorted({{"X <= -0.3000"}, {"Z <= -0.3000"}, {"X >= 3.3000"}, {"Z >= 3.3000"},
                      {"X >= 1.3000", "Z >= 1.3000"}}),
              way_texts(ways_off(ell)));
    // U with a one-block gap: arms x -.3..1.3 and 1.7..3.3; the 0.4-wide notch is bounded on both sides.
    const SceneGeometry u = named(json("[[0, 0, 0, 3, 1, 1], [0, 0, 1, 1, 1, 3], [2, 0, 1, 3, 1, 3]]"));
    const Face& you = u.face("b0+b1+b2");
    EXPECT_EQ(sorted({{"X <= -0.3000"}, {"Z <= -0.3000"}, {"X >= 3.3000"}, {"Z >= 3.3000"},
                      {"X <= 1.7000", "X >= 1.3000", "Z >= 1.3000"}}),
              way_texts(ways_off(you)));
}

TEST(MissingFloorTests, AnLsNotchHasALowWallPerInnerEdge) {
    // L: cover x -.3..3.3 by z -.3..1.3 and x -.3..1.3 by z -.3..3.3. The notch's edges face the floor at x 1.3 and z 1.3.
    const SceneGeometry geometry = named(json("[[0, 0, 0, 3, 1, 1], [0, 0, 1, 1, 1, 3]]"));
    const SceneGeometry::MissingFloor* missing = geometry.missing_floor("b0+b1");
    ASSERT_TRUE(missing);
    ASSERT_EQ(2u, missing->edges.size());
    const Face& x = geometry.face("b0+b1 floor X-#1");
    EXPECT_TRUE(x.floor_edge);
    EXPECT_NEAR(1.3, x.plane, 1e-6);
    EXPECT_EQ(-1, x.sign);
    // The low end has floor round it (z below 1.3), the high one is the top's own end.
    EXPECT_EQ((Openings{{"Z <= 1.3000"}}), openings_at(x, 1.));
    EXPECT_EQ((Openings{{"X <= 1.3000"}}), openings_at(geometry.face("b0+b1 floor Z-#1"), 1.));
    // Feet off the top don't meet it.
    EXPECT_TRUE(openings_at(x, 1.42).empty());
    EXPECT_TRUE(openings_at(x, .9).empty());
    // Landing in the notch: back onto either arm.
    ASSERT_EQ(1u, missing->tops.size());
    EXPECT_EQ(sorted({{"X <= 1.3000"}, {"Z <= 1.3000"}}), way_texts(ways_off(missing->tops.front())));
    // No list, reach table or id knows them.
    for (const Face& f : geometry.all_faces()) EXPECT_FALSE(f.floor_edge) << f.name;
}

TEST(MissingFloorTests, APlainTopHasNone) {
    EXPECT_FALSE(named(json("[[0, 0, 0, 3, 1, 1]]")).missing_floor("b0"));
}

TEST(WaysOffTests, AClosedEdgeIsNoWay) {
    // A taller neighbour clips a corner (cover less x >= .7, z <= .8): both clipped edges are closed at the plane.
    const SceneGeometry corner = named(json("[[0, 0, 0, 1, 1, 1], [1, 0, 0, 2, 3, 0.5]]"));
    const Face& low = corner.face("b0");
    EXPECT_EQ(sorted({{"X <= -0.3000"}, {"Z <= -0.3000"}, {"X >= 1.3000"}, {"Z >= 1.3000"}}),
              way_texts(ways_off(low)));
    // A whole side clipped (cover x -.3..0.7): no way past it.
    const SceneGeometry side = named(json("[[0, 0, 0, 1, 1, 1], [1, 0, -1, 2, 3, 2]]"));
    const Face& clipped = side.face("b0");
    EXPECT_EQ(sorted({{"X <= -0.3000"}, {"Z <= -0.3000"}, {"Z >= 1.3000"}}), way_texts(ways_off(clipped)));
}

TEST(WaysOffTests, AWayEndsWhereAWallBeginsAlongItsEdge) {
    // A taller block a player's width past the top's +x side (touching it in player space, not clipping it) for z .5..2
    // closes the +x edge for z .2..1.3 at the top's plane: the +x way ends at z .2.
    const SceneGeometry beside = named(json("[[0, 0, 0, 1, 1, 1], [1.6, 0, 0.5, 2.6, 3, 2]]"));
    EXPECT_EQ(sorted({{"X <= -0.3000"}, {"Z <= -0.3000"}, {"Z >= 1.3000"}, {"X >= 1.3000", "Z <= 0.2000"}}),
              way_texts(ways_off(beside.face("b0"))));
    // A ceiling (block y 3..4; its underside, cover x -.3..1.7 by z -.3..2.3 once clipped) with a pillar under its +x
    // edge for z -.3..1.3 and a block beside it (y 2..3) clipping the rest: both stand at the ceiling's plane, so no +x
    // way.
    const SceneGeometry pillar = named(json("[[0, 3, 0, 2, 4, 2], [2, 0, 0, 3, 4, 1], [2, 2, 1, 3, 3, 2]]"));
    const Face& ceiling = pillar.face("b0 under");
    EXPECT_EQ(sorted({{"X <= -0.3000"}, {"Z <= -0.3000"}, {"Z >= 2.3000"}}), way_texts(ways_off(ceiling)));
    // The pillar along the whole edge: no way past it.
    const SceneGeometry full = named(json("[[0, 3, 0, 2, 4, 2], [2, 0, 0, 3, 4, 2]]"));
    const Face& walled = full.face("b0 under");
    EXPECT_EQ(sorted({{"X <= -0.3000"}, {"Z <= -0.3000"}, {"Z >= 2.3000"}}), way_texts(ways_off(walled)));
}

TEST(WaysOffTests, EveryWayIsOffTheFaceAndEveryOpenEdgeHasAWay) {
    // Reads only the cover, `overlaps`, `blocked` and `open_parts`, not how the ways are built.
    const double margin = kSolverMargin;
    auto inside = [&](const Rect& r, double x, double z) {
        return x >= r[0] + margin && x <= r[2] - margin && z >= r[1] + margin && z <= r[3] - margin;
    };
    // Centres just past an edge at `n` points along [lo, hi], ends inset.
    auto past = [&](const Edge& e, double lo, double hi, int n) {
        std::vector<std::array<double, 2>> out;
        for (int i = 0; i < n; ++i) {
            const double along = lo + 2 * margin + (hi - lo - 4 * margin) * i / (n - 1.);
            const double across = e.coordinate + static_cast<double>(e.sign) * 2 * margin;
            out.push_back(e.axis == 0 ? std::array<double, 2>{across, along} : std::array<double, 2>{along, across});
        }
        return out;
    };
    std::size_t samples = 0, walled = 0;
    auto check = [&](const std::string& solids, const Face& face) {
        const std::string at = solids + " " + face.name;
        const double y = face.plane;
        const std::vector<FaceSide> ways = ways_off(face);
        EXPECT_EQ(way_texts(ways), way_texts(face.ways)) << at;  // the table's
        Rect span = face.cover.at(0);
        for (const Rect& r : face.cover)
            span = {std::min(span[0], r[0]), std::min(span[1], r[1]), std::max(span[2], r[2]), std::max(span[3], r[3])};
        // Soundness: every centre inside a way (its rows, with the solver's clearance) is off the face.
        for (double x = span[0] - 1.5 + .0137; x < span[2] + 1.5; x += .05)
            for (double z = span[1] - 1.5 + .0137; z < span[3] + 1.5; z += .05)
                for (const FaceSide& way : ways)
                    if (inside(way.region, x, z)) {
                        ++samples;
                        EXPECT_FALSE(overlaps(face, {x, z, x, z})) << at << " at " << x << ", " << z;
                    }
        // Completeness: just past every open part of every edge lies in some way.
        std::vector<std::pair<const Edge*, std::array<double, 2>>> open;
        for (const Edge& e : face.edges)
            for (const auto& [lo, hi] : open_parts(e, y))
                for (const auto& p : past(e, lo, hi, 20)) {
                    open.emplace_back(&e, p);
                    EXPECT_TRUE(std::any_of(ways.begin(), ways.end(),
                                            [&](const FaceSide& w) { return inside(w.region, p[0], p[1]); }))
                        << at << " at " << p[0] << ", " << p[1];
                }
        // Walls: a way holding a centre just past a walled stretch also holds one just past an open part of
        // another edge (it is entered there, as a notch with one walled side is).
        for (const Edge& e : face.edges)
            for (const auto& [lo, hi] : blocked(e, y))
                for (const auto& p : past(e, lo, hi, 10))
                    for (const FaceSide& way : ways)
                        if (inside(way.region, p[0], p[1])) {
                            ++walled;
                            EXPECT_TRUE(std::any_of(open.begin(), open.end(), [&](const auto& o) {
                                return o.first != &e && inside(way.region, o.second[0], o.second[1]);
                            })) << at << " walled at " << p[0] << ", " << p[1];
                        }
    };
    // Tops: cells empty, low (top 1) or tall (top 3); each low top.
    std::size_t tops = 0;
    for (const std::string& solids : test::grid_layouts({{0, 1}, {0, 3}})) {
        const SceneGeometry geometry = named(json(solids));
        for (const Face& face : geometry.faces(1, 1))
            if (face.plane == 1.) {
                ++tops;
                check(solids, face);
            }
    }
    // Ceilings: cells empty, ceiling (y 3..4), pillar (y 0..4) or beam (y 2..3), both clipping a ceiling; each
    // ceiling's underside.
    std::size_t ceilings = 0;
    for (const std::string& solids : test::grid_layouts({{3, 4}, {0, 4}, {2, 3}})) {
        const SceneGeometry geometry = named(json(solids));
        for (const Face& face : geometry.faces(1, -1))
            if (face.plane > 1. && face.plane < 1.5) {
                ++ceilings;
                check(solids, face);
            }
    }
    EXPECT_GE(tops, 665u);  // every layout with a low cell (729 - 2^6 without one) has a low top
    EXPECT_GE(ceilings, 3367u);  // likewise every layout with a ceiling cell (4096 - 3^6)
    EXPECT_GT(samples, 0u);
    EXPECT_GT(walled, 0u);
}

TEST(WaysOffTests, ANotchWalledOnOneEdgeIsEnteredByTheOther) {
    // An L top (cover x -.3..3.3 by z -.3..1.3 and x -.3..1.3 by z -.3..3.3; notch x >= 1.3, z >= 1.3) with a taller
    // block in the notch touching both its edges (x 1.3..2.7 by z 1.3..3.3 in player space): the notch's x edge is closed
    // end to end, its z edge for x 1.3..2.7, so the notch stays one way, entered by the z edge's open part x 2.7..3.3.
    const SceneGeometry geometry = named(json("[[0, 0, 0, 3, 1, 1], [0, 0, 1, 1, 1, 3], [1.6, 0, 1.6, 2.4, 3, 3]]"));
    EXPECT_EQ(sorted({{"X <= -0.3000"}, {"Z <= -0.3000"}, {"X >= 3.3000"}, {"Z >= 3.3000"},
                      {"X >= 2.7000", "Z >= 1.3000"}}),
              way_texts(ways_off(geometry.face("b0+b1"))));
}

// A face's cover rectangles shrunk by the solver clearance on a top's tangents, sorted.
std::vector<Rect> shrunk(const std::vector<Rect>& cover) {
    std::vector<Rect> out;
    for (const Rect& c : cover)
        out.push_back({c[0] + kSolverMargin, c[1] + kSolverMargin, c[2] - kSolverMargin, c[3] - kSolverMargin});
    std::sort(out.begin(), out.end());
    return out;
}

// The table is contact_options over every solid: its faces with regions are the rows at the solver clearance, and every
// face's cover (its maximal rectangles), sorted, is the row at clearance 0; two instances name alike.
void expect_table_matches_contact_options(const std::vector<Box>& solids, const std::vector<std::string>& ids) {
    const SceneGeometry geometry(solids, ids), again(solids, ids);
    Ids all(solids.size());
    for (std::size_t i = 0; i < all.size(); ++i) all[i] = static_cast<std::int64_t>(i);
    for (int axis = 0; axis < 3; ++axis)
        for (std::int64_t sign : {-1, 1}) {
            SCOPED_TRACE(axis * 10 + sign);
            const std::vector<ContactOption> cleared = geometry.contact_options(axis, sign, kSolverMargin, all);
            const std::vector<ContactOption> exact = geometry.contact_options(axis, sign, 0., all);
            const std::vector<const Face*>& contact = geometry.contact_faces(axis, sign);
            const std::vector<Face>& faces = geometry.faces(axis, sign);
            ASSERT_EQ(cleared.size(), contact.size());
            for (std::size_t k = 0; k < contact.size(); ++k) {
                EXPECT_EQ(cleared[k].surface, contact[k]->id);
                EXPECT_EQ(cleared[k].plane, contact[k]->plane);
                EXPECT_EQ(cleared[k].regions, contact[k]->regions);
            }
            ASSERT_EQ(exact.size(), faces.size());
            for (std::size_t k = 0; k < faces.size(); ++k) {
                EXPECT_EQ(exact[k].surface, faces[k].id);
                std::vector<Rect> cover = faces[k].cover;
                std::sort(cover.begin(), cover.end());
                EXPECT_EQ(exact[k].regions, cover);
                EXPECT_EQ(faces[k].name, again.faces(axis, sign)[k].name);
            }
        }
}

TEST(FaceTableTests, TheTableIsContactOptionsOverEverySolid) {
    for (const char* solids : {"[[0, 0, 0, 3, 1, 1], [1, 1, -1, 2, 2, 2]]", "[[0, 0, 0, 3, 1, 1], [1, 1, 0, 2, 2, 0.5]]",
                               "[[0, 0, 0, 3, 1, 1], [3, 0, 0, 4, 1, 1]]"}) {
        SCOPED_TRACE(solids);
        expect_table_matches_contact_options(test::boxes_of(json(solids)), {"b0", "b1"});
    }
    for (const char* name : {"physical-anchors.json", "extended-anchors.json"}) {
        SCOPED_TRACE(name);
        const Value fixture = read_json(std::string(PKC_TEST_FIXTURES) + "/../../cases/real11/" + name);
        const Scene scene = prepare_scene(at(fields(fixture), "request"));
        const std::vector<Box>& solids = scene.collision_scene.value().solids;
        std::vector<std::string> ids(solids.size());
        for (const Support& b : scene.blocks) ids.at(static_cast<std::size_t>(b.solid_index.value())) = b.id;
        expect_table_matches_contact_options(solids, ids);
        const SceneGeometry& geometry = scene_geometry(scene);
        for (const Face& f : geometry.all_faces()) EXPECT_EQ(&geometry.face(f.name), geometry.face_by_id(f.id));
    }
}

TEST(FaceTableTests, AnLShapedTopsRegionsAreItsTwoWholeArms) {
    // b0 along x and b1 along z share one L-shaped top. Its placement options are its two maximal rectangles shrunk,
    // overlapping in the corner, not a strip cut of their union: the strip cut would keep one arm whole and the other's
    // part past it.
    const SceneGeometry geometry = named(json("[[0, 0, 0, 3, 1, 1], [0, 0, 1, 1, 1, 3]]"));
    const std::vector<const Face*> tops = faces_of(geometry, 0, 1, 1);
    ASSERT_EQ(1u, tops.size());
    const Face& top = *tops[0];
    ASSERT_EQ(2u, top.cover.size());
    EXPECT_EQ(shrunk(top.cover), top.regions);
    const Rect &a = top.regions[0], &b = top.regions[1];
    EXPECT_TRUE(std::max(a[0], b[0]) < std::min(a[2], b[2]) && std::max(a[1], b[1]) < std::min(a[3], b[3]));
    // A rectangular top is unchanged: its one rectangle shrunk, which is also its strip cut.
    const SceneGeometry flat = named(json("[[0, 0, 0, 3, 1, 1]]"));
    const Face& one = *faces_of(flat, 0, 1, 1).at(0);
    ASSERT_EQ(1u, one.regions.size());
    EXPECT_EQ(shrunk(one.cover), one.regions);
    const Rect& r = one.regions[0];
    const std::vector<NumBox> strip = canonical_cover({{r[0], 0., r[1], r[2], 0., r[3]}});
    ASSERT_EQ(1u, strip.size());
    EXPECT_EQ((Rect{strip[0][0], strip[0][2], strip[0][3], strip[0][5]}), r);
}

// ---- Edges, sides and walls of a face

// Each edge as "X+ 1.3 [-0.3, 1.3]" (four decimals).
std::vector<std::string> edge_texts(const Face& face) {
    std::vector<std::string> out;
    for (const Edge& e : edges(face)) {
        char text[96];
        std::snprintf(text, sizeof text, "%s%s %.4f [%.4f, %.4f]", e.axis == 0 ? "X" : "Z", e.sign > 0 ? "+" : "-",
                      e.coordinate, e.lo, e.hi);
        out.push_back(text);
    }
    return out;
}

const Edge& edge_of(const std::vector<Edge>& all, int axis, std::int64_t sign, double coordinate) {
    for (const Edge& e : all)
        if (e.axis == axis && e.sign == sign && std::fabs(e.coordinate - coordinate) < 1e-6) return e;
    throw std::out_of_range("no such edge");
}

std::vector<std::string> side_names(const Edge& edge) {
    std::vector<std::string> out;
    for (const Face* f : edge.sides) out.push_back(f->name);
    return out;
}

TEST(FaceEdgeTests, ASingleTopANotchedTopAndAnLShapedMergedTop) {
    EXPECT_EQ((std::vector<std::string>{"X- -0.3000 [-0.3000, 1.3000]", "X+ 1.3000 [-0.3000, 1.3000]",
                                        "Z- -0.3000 [-0.3000, 1.3000]", "Z+ 1.3000 [-0.3000, 1.3000]"}),
              edge_texts(named(json("[[0, 0, 0, 1, 1, 1]]")).face("b0")));
    // b1 cuts a notch x 0.7..2.3, z to 0.8 into b0's -z edge.
    EXPECT_EQ((std::vector<std::string>{"X- -0.3000 [-0.3000, 1.3000]", "X- 2.3000 [-0.3000, 0.8000]",
                                        "X+ 0.7000 [-0.3000, 0.8000]", "X+ 3.3000 [-0.3000, 1.3000]",
                                        "Z- -0.3000 [-0.3000, 0.7000]", "Z- -0.3000 [2.3000, 3.3000]",
                                        "Z- 0.8000 [0.7000, 2.3000]", "Z+ 1.3000 [-0.3000, 3.3000]"}),
              edge_texts(named(json("[[0, 0, 0, 3, 1, 1], [1, 1, 0, 2, 2, 0.5]]")).face("b0")));
    EXPECT_EQ(6u, edges(named(json("[[0, 0, 0, 2, 1, 1], [0, 0, 1, 1, 1, 2]]")).face("b0+b1")).size());
}

TEST(FaceEdgeTests, SidesFollowTheEdgeAndASeamIsNone) {
    const SceneGeometry flush = named(json("[[0, 0, 0, 3, 1, 1], [3, 0, 0, 4, 1, 1]]"));
    const Face& top = flush.face("b0+b1");
    const std::vector<Edge>& all = top.edges;
    EXPECT_EQ(4u, all.size());  // no edge at the seam
    EXPECT_EQ(std::vector<std::string>{"b1 X+"}, side_names(edge_of(all, 0, 1, 4.3)));
    EXPECT_EQ(std::vector<std::string>{"b0+b1 Z-"}, side_names(edge_of(all, 2, -1, -0.3)));
    // A taller neighbour cuts A's top: its edge beside the neighbour is no side but a wall, and the merged X+ side
    // reaches A's top only along A's edge.
    const SceneGeometry cut(test::boxes_of(json("[[0, 0, 0, 2, 1, 1], [1, 0, 1, 2, 2, 2]]")), {"A", "C"});
    const Face& a = cut.face("A");
    const std::vector<Edge>& a_edges = a.edges;
    const Edge& east = edge_of(a_edges, 0, 1, 2.3);
    EXPECT_NEAR(0.7, east.hi, 1e-6);
    EXPECT_EQ(std::vector<std::string>{"A+C X+"}, side_names(east));
    const Edge& notch = edge_of(a_edges, 0, 1, 0.7);
    EXPECT_TRUE(side_names(notch).empty());
    // An underside's sides.
    const SceneGeometry roof = named(json("[[0, 3, 0, 1, 4, 1]]"));
    const Face& under = roof.face("b0 under");
    EXPECT_EQ(std::vector<std::string>{"b0 X-"}, side_names(edge_of(under.edges, 0, -1, -0.3)));
}

TEST(FaceEdgeTests, WallsAtTheFeetBlockAnEdge) {
    auto covered = [](const Edge& e, double y) {
        const auto parts = blocked(e, y);
        return parts.size() == 1 && parts[0][0] <= e.lo + 1e-6 && parts[0][1] >= e.hi - 1e-6;
    };
    // A block resting on the launch top along its +z edge: its side is hidden below the top's plane (a closed edge),
    // and still walls the edge at the feet.
    const SceneGeometry resting(test::boxes_of(json("[[0, 0, 0, 3, 1, 3], [0, 1, 2, 3, 2, 3]]")), {"A", "C"});
    EXPECT_TRUE(covered(edge_of(resting.face("A").edges, 2, 1, 1.7), 1.));
    // A taller neighbour on the edge's line walls it; one the player fits beneath does not; a lone top's edge is open.
    const SceneGeometry tall(test::boxes_of(json("[[0, 0, 0, 1, 1, 1], [1.6, 0, 0, 2.6, 3, 1]]")), {"A", "T"});
    EXPECT_TRUE(covered(edge_of(tall.face("A").edges, 0, 1, 1.3), 1.));
    const SceneGeometry high(test::boxes_of(json("[[0, 0, 0, 1, 1, 1], [1.6, 2.9, 0, 2.6, 3.5, 1]]")), {"A", "D"});
    EXPECT_TRUE(blocked(edge_of(high.face("A").edges, 0, 1, 1.3), 1.).empty());
    const SceneGeometry lone = named(json("[[0, 0, 0, 1, 1, 1]]"));
    EXPECT_TRUE(blocked(edge_of(lone.face("b0").edges, 0, 1, 1.3), 1.).empty());
    // Physical-anchors' b7 top, cut at a corner by the taller b6: both edges of the cut are walled at its plane, so
    // neither is a way off it.
    const SceneGeometry real(test::boxes_of(json("[[730, 0, -1095, 731, 20, -1094], [729, 0, -1095, 730, 7, -1093]]")),
                             {"b6", "b7"});
    const Face& b7 = real.face("b7");
    EXPECT_TRUE(covered(edge_of(b7.edges, 0, 1, 729.7), 7.));
    EXPECT_TRUE(covered(edge_of(b7.edges, 2, -1, -1093.7), 7.));
}

TEST(FaceEdgeTests, AFaceTouchesItsOwnSidesAndANeighboursFaces) {
    const SceneGeometry geometry = named(json("[[0, 0, 0, 1, 1, 1], [1, 0, 0, 2, 2, 1]]"));
    std::vector<std::string> touched;
    for (const Face* f : geometry.face("b0").touching) touched.push_back(f->name);
    std::sort(touched.begin(), touched.end());
    // b0's own sides (the Z sides merged with b1's) and b1's X- side above b0's top; b1's top is a block higher.
    EXPECT_EQ((std::vector<std::string>{"b0 X-", "b0+b1 Z+", "b0+b1 Z-", "b1 X-"}), touched);
}

// The stored properties against a scan of the whole table, as the table computed them per call before it stored them.
std::vector<const Face*> scanned_along(const SceneGeometry& g, const Edge& edge, std::int64_t sign) {
    std::vector<const Face*> out;
    for (const Face& side : g.faces(edge.axis, sign)) {
        if (std::fabs(side.plane - edge.coordinate) > kEdgeTolerance) continue;
        for (std::size_t k = 0; k < side.cover.size(); ++k) {
            const auto [y0, y1, h0, h1] = side_extent(side, k);
            if (std::min(h1, edge.hi) - std::max(h0, edge.lo) > kEdgeTolerance) {
                out.push_back(&side);
                break;
            }
        }
    }
    return out;
}

std::vector<const Face*> scanned_touching(const SceneGeometry& g, const Face& face) {
    const double gap = .006;  // half the narrowest free gap the table keeps (.012)
    auto sheets = [](const Face& f) {
        static const int kTangent[3][2] = {{1, 2}, {0, 2}, {0, 1}};
        std::vector<std::array<double, 6>> out;
        for (const Rect& r : f.cover) {
            std::array<double, 6> s{};
            s[f.axis] = s[f.axis + 3] = f.plane;
            s[kTangent[f.axis][0]] = r[0];
            s[kTangent[f.axis][1]] = r[1];
            s[kTangent[f.axis][0] + 3] = r[2];
            s[kTangent[f.axis][1] + 3] = r[3];
            out.push_back(s);
        }
        return out;
    };
    std::vector<const Face*> out;
    for (const Face& other : g.all_faces()) {
        const Face& stored = g.face(other.name);
        if (&stored == &face) continue;
        bool touches = false;
        for (const auto& a : sheets(face))
            for (const auto& b : sheets(stored)) {
                bool near = true;
                for (int k = 0; k < 3; ++k) near = near && std::max(a[k], b[k]) - std::min(a[k + 3], b[k + 3]) < gap;
                touches = touches || near;
            }
        if (touches) out.push_back(&stored);
    }
    return out;
}

void expect_stored_properties(const SceneGeometry& g) {
    for (const Face& listed : g.all_faces()) {
        const Face& face = g.face(listed.name);
        SCOPED_TRACE(face.name);
        EXPECT_EQ(scanned_touching(g, face), face.touching);
        if (face.axis != 1) {
            EXPECT_TRUE(face.edges.empty());
            continue;
        }
        const std::vector<Edge> plain = edges(face);
        ASSERT_EQ(plain.size(), face.edges.size());
        for (std::size_t i = 0; i < plain.size(); ++i) {
            const Edge& e = face.edges[i];
            EXPECT_EQ(std::make_tuple(plain[i].axis, plain[i].sign, plain[i].coordinate, plain[i].lo, plain[i].hi),
                      std::make_tuple(e.axis, e.sign, e.coordinate, e.lo, e.hi));
            EXPECT_EQ(scanned_along(g, e, e.sign), e.sides);
            EXPECT_EQ(scanned_along(g, e, -e.sign), e.walls);
        }
    }
}

TEST(FaceEdgeTests, StoredPropertiesMatchAScanOfTheTable) {
    const Scene real11 = prepare_scene(key(test::standalone_json("cases/real11/extended-anchors.json"), "request"));
    expect_stored_properties(scene_geometry(real11));
    test::Random rng(20261118);
    for (int index = 0; index < 20; ++index) {
        SCOPED_TRACE(index);
        const Scene scene = prepare_scene(test::random_box_request(rng));
        expect_stored_properties(scene_geometry(scene));
    }
}

}  // namespace
}  // namespace pkc
