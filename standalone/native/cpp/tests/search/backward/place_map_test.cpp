#include "pkc/search/backward/place_map.hpp"

#include <algorithm>
#include <vector>

#include <gtest/gtest.h>

#include "support/backward.hpp"

namespace pkc::backward {
namespace {

using test::course;
using test::face_place;
using test::stairs;

PlaceMap map_of(const Scene& scene) { return PlaceMap(scene, "start", "goal", [] {}); }

// The fewest ticks from each place to the goal by the moves themselves.
std::vector<std::int64_t> by_moves(const PlaceMoves& all) {
    std::vector<std::int64_t> out(all.places.size(), kNever);
    out[static_cast<std::size_t>(all.goal)] = 0;
    for (bool falls = true; falls;) {
        falls = false;
        for (const PlaceMove& m : all.moves)
            if (const std::int64_t ticks = out[static_cast<std::size_t>(m.to)] + m.ticks; ticks < out[static_cast<std::size_t>(m.from)])
                out[static_cast<std::size_t>(m.from)] = ticks, falls = true;
    }
    return out;
}

TEST(PlaceMapTests, ThePlacesAndTheirTicksAreTheMovesOwn) {
    int pretend = 0;
    for (const Scene& scene : {stairs(), course({{"start", {-3, 0, -2, 2, 1, 2}}, {"post", {3, 0, -12, 3.5, 5, 2.5}}, {"aside", {2.5, 0, 3.5, 4, 1, 6}},
                                                 {"goal", {4.5, 0, -2, 7, 1, 2}}})}) {
        const PlaceMap map = map_of(scene);
        const PlaceMoves all = test::every_move(scene, {"start", "goal"});
        const std::vector<std::int64_t> ticks = by_moves(all);
        for (std::size_t i = 0; i < all.places.size(); ++i) {
            const Place& p = all.places[i];
            ASSERT_TRUE(map.has(p.launch)) << p.name();
            EXPECT_EQ(ticks[i], map.to_go(p.launch)) << p.name();  // the distances are short here
            pretend += p.pretend();
        }
        EXPECT_FALSE(map.has({"goal", 40., false}));
    }
    EXPECT_GT(pretend, 0);
}

TEST(PlaceMapTests, AMoveTheMapDoesntKnowContradictsIt) {
    // What the lister asks of every move, and stops at: one to a place that isn't there, or with fewer ticks than any the map has. The distance
    // of a long floor is no contradiction: by the moves alone a run across it takes no tick.
    const Scene scene = course({{"start", {-19, 0, -1, -18, 1, 1}}, {"floor", {-17, -3, -2, 30, -2, 2}}, {"goal", {31, -3, -1, 33, -1.5, 1}}}, {-18.5, 0.});
    const PlaceMap map = map_of(scene);
    const PlaceMoves all = test::every_move(scene, {"start", "goal"});
    EXPECT_FALSE(all.moves.empty());
    for (const PlaceMove& m : all.moves) EXPECT_EQ("", map.contradicts(all.place(m.from).launch, all.place(m.to).launch, m.ticks)) << m.name;
    const Launch start{"start", 1., true}, goal{"goal", -1.5, true};
    EXPECT_NE("", map.contradicts(start, goal, 1));
    EXPECT_NE("", map.contradicts(start, {"floor", 40., false}, 5));
    EXPECT_NE("", map.contradicts({"floor", 40., false}, goal, 5));
}

TEST(PlaceMapTests, ADistanceTakesItsTicks) {
    // The drop onto the long floor and the jump off it take few ticks, but nobody crosses the floor in so few.
    const std::vector<std::pair<std::string, std::array<double, 6>>> blocks{
        {"start", {-19, 0, -1, -18, 1, 1}}, {"floor", {-17, -3, -2, 30, -2, 2}}, {"goal", {31, -3, -1, 33, -1.5, 1}}};
    const Scene scene = course(blocks, {-18.5, 0.});
    const PlaceMap map = map_of(scene);
    const std::int64_t start = map.to_go({"start", 1., true}), floor = map.to_go({"floor", -2., true});
    EXPECT_LT(floor, 15);       // from its near end
    EXPECT_GT(start, 80);       // 49 blocks at 0.5525 a tick, less a block to spare
    EXPECT_LE(start, 49 / .5525);
    // A start that is faster than anyone arrives gets farther before it slows down.
    const PlaceMap fast = map_of(course(blocks, {-18.5, 0.}, {2., 0.}));
    EXPECT_LT(fast.to_go({"start", 1., true}), start);
    EXPECT_LE(fast.to_go({"floor", -2., true}), floor);
}

TEST(PlaceMapTests, NoWayToTheGoalIsNever) {
    const Scene scene = course({{"start", {-2, 0, -2, 2, 1, 2}}, {"near", {4, 0, -2, 6, 1, 2}}, {"goal", {20, 0, -2, 22, 1, 2}}});
    const PlaceMap map = map_of(scene);
    EXPECT_EQ(kNever, map.to_go({"start", 1., true}));
    EXPECT_EQ(kNever, map.to_go({"near", 1., true}));
    EXPECT_EQ(0, map.to_go({"goal", 1., true}));
}

}  // namespace
}  // namespace pkc::backward
