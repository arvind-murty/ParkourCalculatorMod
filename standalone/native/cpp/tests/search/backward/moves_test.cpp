#include "pkc/search/backward/moves.hpp"

#include <algorithm>
#include <cmath>
#include <optional>
#include <set>
#include <string>
#include <vector>

#include <gtest/gtest.h>

#include "support/backward.hpp"
#include "support/random_courses.hpp"

namespace pkc::backward {
namespace {

using test::course;
using test::face_place;
using test::stairs;

std::vector<const PlaceMove*> between(const PlaceMoves& all, int from, int to) {
    std::vector<const PlaceMove*> out;
    for (const PlaceMove& m : all.moves)
        if (m.from == from && m.to == to) out.push_back(&m);
    return out;
}

TEST(BackwardMovesTests, APretendFaceIsAPlaceOfItsOwn) {
    // Each height over a face is a place of its own beside the face, and at most one comes in a row.
    const PlaceMoves all = test::every_move(stairs(), {"start", "goal"});
    std::set<Launch> known;
    std::set<double> heights;
    for (const Place& p : all.places) {
        EXPECT_TRUE(known.insert(p.launch).second) << p.name();
        if (!p.pretend()) continue;
        for (const Arrival& a : p.arrivals) EXPECT_EQ(p.launch.feet, append_choice(*a.program, *a.front).value().profile.position.back());
        EXPECT_NE(p.launch.face, p.name());
        if (p.launch.face == "low") heights.insert(p.launch.feet);
    }
    EXPECT_GT(heights.size(), 1u);  // a drop from `high` and a jump from `start` end at different heights
    EXPECT_GT(*heights.begin(), 1.);
    EXPECT_EQ(1u, known.count({"low", 1., true}));
}

TEST(BackwardMovesTests, APretendFaceIsLeftOnTheNextInput) {
    // Nothing is under the feet there, so no run tick and no move that comes back to it.
    const PlaceMoves all = test::every_move(stairs(), {"start", "goal"});
    int off = 0;
    for (const PlaceMove& m : all.moves) {
        if (!all.place(m.from).pretend()) continue;
        ++off;
        EXPECT_FALSE(m.run) << m.name;
        EXPECT_NE(m.from, m.to) << m.name;
        EXPECT_FALSE(all.place(m.to).pretend()) << m.name;
    }
    EXPECT_GT(off, 0);
}

TEST(BackwardMovesTests, OnlyThePlacesAskedForHaveMoves) {
    const Scene scene = stairs();
    const PlaceMap map(scene, "start", "goal", [] {});
    MoveLister lister(scene, {"start", "goal"}, map, [] {});
    const PlaceMoves& all = lister.all();
    ASSERT_EQ(2u, all.places.size());
    EXPECT_FALSE(lister.listed(all.start));
    EXPECT_TRUE(lister.listed(all.goal));  // nothing leaves it
    const std::set<int> gained = lister.list(all.start);
    EXPECT_TRUE(lister.listed(all.start));
    for (std::size_t place = 0; place < all.places.size(); ++place) {
        EXPECT_EQ(static_cast<int>(place) == all.start, !all.out_of[place].empty());
        // Each place found has a way to arrive now, but the goal, which no move leaves.
        EXPECT_EQ(static_cast<int>(place) != all.goal, gained.count(static_cast<int>(place)) == 1);
        EXPECT_EQ(map.to_go(all.places[place].launch), all.places[place].to_go);
    }
    const std::size_t moves = all.moves.size(), places = all.places.size();
    EXPECT_TRUE(lister.list(all.start).empty());  // made once
    EXPECT_EQ(moves, all.moves.size());
    // Later places and moves come behind the others, and in the end it doesn't matter in which order they were asked for.
    const int low = face_place(all, "low");
    EXPECT_FALSE(lister.list(low).empty());
    EXPECT_GT(all.moves.size(), moves);
    EXPECT_EQ(low, face_place(all, "low"));
    for (std::size_t place = places; place-- > 0;) lister.list(static_cast<int>(place));
    for (std::size_t place = 0; place < all.places.size(); ++place) lister.list(static_cast<int>(place));
    const PlaceMoves whole = test::every_move(scene, {"start", "goal"});
    EXPECT_EQ(whole.moves.size(), all.moves.size());
    std::multiset<std::pair<Launch, std::string>> one, other;
    for (const PlaceMove& m : all.moves) one.insert({all.place(m.from).launch, m.name});
    for (const PlaceMove& m : whole.moves) other.insert({whole.place(m.from).launch, m.name});
    EXPECT_EQ(other, one);
}

TEST(BackwardMovesTests, APretendFaceOverTheGoalIsTheGoal) {
    // The same moves off the start face lead onto `low` and over it: to places of their own, or all to the goal when it is one.
    const auto onto_low = [](const PlaceMoves& all, bool pretend) {
        std::vector<std::string> names;
        for (const int id : all.out_of[static_cast<std::size_t>(all.start)])
            if (const Place& to = all.place(all.move(id).to); to.launch.face == "low" && (to.pretend() || !pretend)) names.push_back(all.move(id).name);
        return names;
    };
    const PlaceMoves past = test::every_move(stairs(), {"start", "low", "goal"}), there = test::every_move(stairs(), {"start", "low"});
    EXPECT_FALSE(onto_low(past, true).empty());
    EXPECT_TRUE(onto_low(there, true).empty());
    EXPECT_EQ(onto_low(past, false), onto_low(there, false));
}

// The start face is an L of two overlapping rectangles: x 0 to 6 by z 0 to 1, and x 0 to 1 by z 0 to 6 (plus the half-width).
Scene corner(double x, double z) {
    return course({{"start", {0, 0, 0, 6, 1, 1}}, {"arm", {0, 0, 1, 1, 1, 6}}, {"goal", {2, 0, 7, 4, 1, 9}}}, {x, z});
}
PlaceMoves corner_moves(double x, double z) {
    const Scene scene = corner(x, z);
    return test::every_move(scene, {scene_geometry(scene).start_face(scene).name, "goal"});
}

TEST(BackwardMovesTests, ARunTickIsOfferedInEveryRectangle) {
    // Wherever the player starts, the moves are the same: a place is asked in each of its rectangles.
    const PlaceMoves first = corner_moves(5., .5), second = corner_moves(.5, .5);
    ASSERT_EQ(first.moves.size(), second.moves.size());
    for (std::size_t i = 0; i < first.moves.size(); ++i) EXPECT_EQ(first.moves[i].name, second.moves[i].name);
    // One rectangle reaches x 6.3, the other z 6.3: the run tick holds both.
    const std::vector<const PlaceMove*> runs = between(first, first.start, first.start);
    const auto run = std::find_if(runs.begin(), runs.end(), [](const PlaceMove* m) { return m->run && m->choice->profile.case_events.empty(); });
    ASSERT_NE(runs.end(), run);
    std::array<double, 2> high{-kOpen, -kOpen};
    for (const Limit& l : (*run)->limits)
        if (l.high < kOpen) high[static_cast<std::size_t>(l.axis)] = std::max(high[static_cast<std::size_t>(l.axis)], l.high);
    EXPECT_NEAR(6.3, high[0], 1e-3);  // less the rows' margin
    EXPECT_NEAR(6.3, high[1], 1e-3);
}

TEST(BackwardMovesTests, MovesAlikeButForTheirRectanglesAreOne) {
    const PlaceMoves all = corner_moves(5., .5);
    int plain_runs = 0;
    for (const PlaceMove* m : between(all, all.start, all.start)) plain_runs += m->run && m->choice->profile.case_events.empty();
    EXPECT_EQ(1, plain_runs);
    // One move's box is held in its program too, for the repair.
    for (const PlaceMove& m : all.moves) EXPECT_TRUE(m.choice->own_places.empty());
}

TEST(BackwardMovesTests, AnAnchorPassedOnTheWayIsReached) {
    // The blip lands on `low` and ends over `high`: `low` counts as reached though the move doesn't end there.
    const PlaceMoves all = test::every_move(stairs(), {"start", "low", "goal"});
    int passes = 0;
    for (const PlaceMove& m : all.moves) {
        if (m.from != all.start || all.place(m.to).launch.face != "high" || m.visits.size() < 2) continue;
        ASSERT_EQ("low", m.visits.front().face);
        ++passes;
        EXPECT_EQ(1, anchor_after(all, m, 0));
        EXPECT_EQ((std::vector<PlaceState>{{all.start, 0}}), states_before(all, m, {m.to, 1}));
        const int id = static_cast<int>(&m - all.moves.data());
        const auto& listed = all.passing.at(1);
        const auto own = std::find_if(listed.begin(), listed.end(), [&](const Passing& p) { return p.move == id; });
        ASSERT_NE(listed.end(), own);
        EXPECT_EQ(0, own->before);
        EXPECT_EQ(1, own->after);
        EXPECT_EQ(m.visits.front().tick, own->tick);
    }
    EXPECT_GT(passes, 0);
}

TEST(BackwardMovesTests, AMoveOutOfTheAnchorsOrderIsNone) {
    const PlaceMoves all = test::every_move(stairs(), {"start", "low", "high", "goal"});
    const int low = face_place(all, "low"), high = face_place(all, "high");
    const std::vector<const PlaceMove*> skips = between(all, low, all.goal), back = between(all, low, all.start), on = between(all, low, high);
    ASSERT_FALSE(skips.empty());
    ASSERT_FALSE(back.empty());
    ASSERT_FALSE(on.empty());
    for (const PlaceMove* m : skips) EXPECT_FALSE(anchor_after(all, *m, 1)) << "it misses high";
    for (const PlaceMove* m : back) EXPECT_FALSE(anchor_after(all, *m, 1)) << "the start was left already";
    EXPECT_EQ(2, anchor_after(all, *on.front(), 1));
    EXPECT_FALSE(anchor_after(all, *on.front(), 0)) << "standing on low, low is the last one reached";
    EXPECT_TRUE(states_before(all, *skips.front(), {all.goal, 3}).empty());
}

TEST(BackwardMovesTests, EveryArrivalGivesAStart) {
    const PlaceMoves all = test::every_move(stairs(), {"start", "goal"});
    for (std::size_t i = 0; i < all.places.size(); ++i) {
        const Place& p = all.places[i];
        if (static_cast<int>(i) == all.goal) {
            EXPECT_TRUE(p.arrivals.empty());
            continue;
        }
        EXPECT_EQ(all.into[i].empty(), p.arrivals.empty()) << p.name();
        bool others = false;
        for (const Arrival& a : p.arrivals) {
            others = others || !a.run;
            EXPECT_NE(others, a.run) << "run ticks first, on " << p.name();
            for (std::size_t side = 0; side < 4; ++side) EXPECT_TRUE(std::isfinite(a.stood[side])) << p.name();
            // The tick in front ends at the place, or the program begins there.
            const std::optional<Program> program = a.front ? append_choice(*a.program, *a.front) : *a.program;
            ASSERT_TRUE(program);
            EXPECT_TRUE(program->profile.grounded.back());
            EXPECT_EQ(p.launch.feet, program->profile.position.back()) << p.name();
        }
    }
    // A landing is one way onto `low`, a run tick another.
    const std::vector<Arrival>& low = all.place(face_place(all, "low")).arrivals;
    EXPECT_TRUE(low.front().run);
    EXPECT_TRUE(std::any_of(low.begin(), low.end(), [](const Arrival& a) { return !a.run && !a.movement_case && a.front; }));
}

TEST(BackwardMovesTests, APlaceIsNamedWhenItsWaysToArriveChange) {
    // Also when a new way takes the place of others it allows all of: their number may stay the same.
    const test::RandomCourse random = test::random_course(100012);
    const Scene scene = random.scene();
    const std::vector<std::string> faces = random.faces(scene);
    const PlaceMap map(scene, faces.front(), faces.back(), [] {});
    MoveLister lister(scene, faces, map, [] {});
    const PlaceMoves& all = lister.all();
    const auto ways = [&] {
        std::vector<std::vector<int>> out;
        for (const Place& p : all.places) {
            out.emplace_back();
            for (const Arrival& a : p.arrivals) out.back().push_back(a.number);
        }
        return out;
    };
    int as_many = 0;
    for (std::size_t place = 0; place < all.places.size(); ++place) {
        std::vector<std::vector<int>> before = ways();
        const std::set<int> gained = lister.list(static_cast<int>(place));
        const std::vector<std::vector<int>> after = ways();
        before.resize(after.size());
        for (std::size_t p = 0; p < after.size(); ++p) {
            if (before[p] == after[p]) continue;
            EXPECT_TRUE(gained.count(static_cast<int>(p))) << all.places[p].name();
            as_many += before[p].size() == after[p].size();
        }
    }
    EXPECT_GT(as_many, 0);
}

TEST(BackwardMovesTests, ThePlayersOwnStartIsOnePlaceAndOneSpeed) {
    const std::vector<std::pair<std::string, std::array<double, 6>>> blocks{{"start", {-2, 0, -2, 2, 1, 2}}, {"goal", {4, 0, -2, 6, 1, 2}}};
    const PlaceMoves still = test::every_move(course(blocks, {.5, .25}), {"start", "goal"});
    EXPECT_EQ((Rect{.5, .25, .5, .25}), still.player_start.begin);
    EXPECT_EQ((Rect{.5, .25, .5, .25}), still.player_start.stood);
    EXPECT_EQ(0., still.player_speed);
    const PlaceMoves moving = test::every_move(course(blocks, {.5, .25}, {.1, 0.}), {"start", "goal"});
    const Arrival& own = moving.player_start;
    EXPECT_NEAR(.1, (own.begin[0] - own.stood[0]) * own.keeps, 1e-12);
    EXPECT_EQ(.1, moving.player_speed);
    // A start with speed is one more way to begin on the start face; one at rest is slower than others there.
    const std::vector<Arrival>& ways = moving.place(moving.start).arrivals;
    EXPECT_EQ(still.place(still.start).arrivals.size() + 1, ways.size());
    EXPECT_EQ(1, std::count_if(ways.begin(), ways.end(), [&](const Arrival& a) { return a.stood == own.stood; }));
}

TEST(BackwardMovesTests, ARowInWordsCountsItsRunTicksTogether) {
    const PlaceMoves all = test::every_move(stairs(), {"start", "goal"});
    const auto id_of = [&](const PlaceMove* m) { return static_cast<int>(m - all.moves.data()); };
    int run = -1, jump = -1;
    for (const PlaceMove* m : between(all, all.start, all.start))
        if (m->run && run < 0) run = id_of(m);
    for (const PlaceMove* m : between(all, all.start, face_place(all, "low")))
        if (m->name == "jump" && jump < 0) jump = id_of(m);
    ASSERT_GE(run, 0);
    ASSERT_GE(jump, 0);
    EXPECT_EQ("run 2, jump>low", in_words(all, {run, run, jump}));
    EXPECT_EQ("run 1, jump>low, ...", in_words(all, {run, jump, jump}, 1));
}

}  // namespace
}  // namespace pkc::backward
