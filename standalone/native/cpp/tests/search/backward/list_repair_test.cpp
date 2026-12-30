#include "pkc/search/backward/list_repair.hpp"

#include <algorithm>
#include <cmath>
#include <functional>
#include <optional>
#include <string>
#include <vector>

#include <gtest/gtest.h>

#include "pkc/search/backward/limits.hpp"
#include "pkc/search/repair.hpp"
#include "pkc/work.hpp"
#include "support/backward.hpp"

namespace pkc::backward {
namespace {

using test::course;
using test::face_place;
using test::moves_between;

struct Course {
    Scene scene;
    PlaceMoves all;
    ListSolver solver;
    explicit Course(Scene from, const std::vector<std::string>& anchors = {"start", "goal"})
        : scene(std::move(from)), all(test::every_move(scene, anchors)), solver(scene, all) {}

    int jump(int from, int to) const {
        for (const int id : moves_between(all, from, to))
            if (all.move(id).made->name == "jump") return id;
        throw std::out_of_range("no jump from " + all.place(from).name() + " to " + all.place(to).name());
    }
    RepairedList repair(const ListRepair& list, const std::function<void()>& check = [] {}) { return repair_list(scene, all, solver, list, check); }
};

// A jump over a gap with a post in it, four tall and `wide` blocks to each side of z 0.
Course gap_with_post(double wide) {
    return Course(course({{"start", {-3, 0, -2, 2, 1, 2}}, {"post", {3, 0, -wide, 3.5, 5, wide}}, {"goal", {4.5, 0, -2, 7, 1, 2}}}));
}

TEST(BackwardRepairTests, AListThatAlwaysHitsIsDropped) {
    // The post is wider than any jump goes round.
    Course c = gap_with_post(12.);
    const ListRepair list{{c.jump(c.all.start, c.all.goal)}, {c.all.start, .4}};
    ASSERT_TRUE(c.solver.possible(list.moves, list.begin));
    const RepairedList repaired = c.repair(list);
    EXPECT_EQ(Verdict::hits, repaired.verdict);
    EXPECT_FALSE(repaired.path);
    EXPECT_GT(repaired.checks, 0);
}

TEST(BackwardRepairTests, AListThatGetsRoundAWallIsClear) {
    Course c = gap_with_post(.5);
    const ListRepair list{{c.jump(c.all.start, c.all.goal)}, {c.all.start, .4}};
    const RepairedList repaired = c.repair(list);
    ASSERT_EQ(Verdict::clear, repaired.verdict);
    // Beside the post, half a player away from it, wherever the path passes it.
    for (const auto& q : repaired.path->positions)
        if (q[0] > 2.7 + 1e-3 && q[0] < 3.8 - 1e-3) EXPECT_GE(std::fabs(q[1]), .8 - 1e-3);
}

TEST(BackwardRepairTests, ALongerListBeginsWithTheShorterOnesWay) {
    Course c = gap_with_post(.5);
    const int jump = c.jump(c.all.start, c.all.goal);
    const RepairedList shorter = c.repair({{jump}, {c.all.start, .4}});
    ASSERT_EQ(Verdict::clear, shorter.verdict);
    ASSERT_FALSE(shorter.way.empty());
    ListRepair list{{test::run_tick(c.all, c.all.start), jump}, {c.all.start, .4}};
    const RepairedList scratch = c.repair(list);
    ASSERT_EQ(Verdict::clear, scratch.verdict);
    EXPECT_GT(scratch.checks, 1);
    list.way = shorter.way;
    const RepairedList reused = c.repair(list);
    ASSERT_EQ(Verdict::clear, reused.verdict);
    EXPECT_EQ(1, reused.checks);
    // Its own way holds the shorter one's rows on the same ticks before the end.
    ASSERT_EQ(shorter.way.size(), reused.way.size());
    for (std::size_t i = 0; i < shorter.way.size(); ++i) EXPECT_TRUE(shorter.way[i] == reused.way[i]);
}

TEST(BackwardRepairTests, AWayThatDoesNotFitSettlesNothing) {
    // No path keeps to this way, so the list is repaired as without one.
    ConstraintRow row;
    row.cmp = Comparison::greater_equal, row.rhs = 100., row.t1 = -1;
    for (const double wide : {.5, 12.}) {
        Course c = gap_with_post(wide);
        ListRepair list{{c.jump(c.all.start, c.all.goal)}, {c.all.start, .4}};
        const RepairedList scratch = c.repair(list);
        list.way = {row};
        const RepairedList reused = c.repair(list);
        EXPECT_EQ(wide < 1. ? Verdict::clear : Verdict::hits, reused.verdict);
        EXPECT_EQ(scratch.verdict, reused.verdict);
        EXPECT_EQ(scratch.checks, reused.checks);
    }
}

TEST(BackwardRepairTests, OutOfTriesIsUndecided) {
    // Never dropped: with more tries the same list is clear, or known to hit.
    for (const double wide : {.5, 12.}) {
        Course c = gap_with_post(wide);
        ListRepair list{{c.jump(c.all.start, c.all.goal)}, {c.all.start, .4}};
        list.begin.players_start = true;  // one start, in the middle of the post
        list.begin.speed = players_begin(c.all).speed;
        list.moves.insert(list.moves.begin(), 6, test::run_tick(c.all, c.all.start));
        ASSERT_NE(Verdict::undecided, c.repair(list).verdict) << wide;
        list.tries = 1;
        EXPECT_EQ(Verdict::undecided, c.repair(list).verdict) << wide;
    }
}

// `middle` has a post on it, four tall, across all but a narrow way along each side.
Course post_on_the_way() {
    return Course(course({{"start", {-2, 0, -2, 2, 1, 2}}, {"middle", {4, 0, -2, 9, 1, 2}}, {"post", {6.9, 1, -1.5, 7.1, 5, 1.5}}, {"goal", {10.5, 0, -2, 13, 1, 2}}}));
}

TEST(BackwardRepairTests, AStartBehindTheWallNeedsNoWayAround) {
    // From the middle of `middle`'s z the post can't be passed, but the list may begin past it or beside it.
    Course c = post_on_the_way();
    const int middle = face_place(c.all, "middle");
    const RepairedList repaired = c.repair({{c.jump(middle, c.all.goal)}, {middle, .3}});
    ASSERT_EQ(Verdict::clear, repaired.verdict);
    const std::array<double, 2>& begin = repaired.path->positions.front();
    EXPECT_TRUE(begin[0] >= 7.4 - 1e-3 || std::fabs(begin[1]) >= 1.8 - 1e-3) << begin[0] << ' ' << begin[1];
}

TEST(BackwardRepairTests, AHitTheNextMoveCouldAvoidIsLeftToIt) {
    // From in front of the post the jump hits it. On which side of it the player stands is the business of the move that
    // brings them here, so the hit waits.
    Course c = post_on_the_way();
    const int middle = face_place(c.all, "middle");
    ListRepair list{{c.jump(middle, c.all.goal)}, {middle, .4}};
    ConstraintRow in_front;
    in_front.mode = ConstraintMode::x, in_front.cmp = Comparison::less_equal, in_front.rhs = 6.5, in_front.t1 = -c.all.move(list.moves[0]).ticks;
    list.way = {in_front};
    list.unfinished = true;
    const RepairedList waits = c.repair(list);
    EXPECT_EQ(Verdict::clear, waits.verdict);
    EXPECT_GT(waits.waited, 0);
    // A lone move or a whole route has nothing in front that could avoid it.
    list.unfinished = false;
    EXPECT_EQ(0, c.repair(list).waited);
}

TEST(BackwardRepairTests, AListThatOnlyHasToTouchTheGoalMayBlipThere) {
    // The goal is a strip in front of a higher block, too far off to come down on it slowly: every jump meets the block as it
    // lands and steps up. That is no landing, but the player was there.
    Course c(course({{"start", {-3, 0, -2, 2, 1, 2}}, {"goal", {6.9, 0, -2, 7, 1, 2}}, {"behind", {7, 0, -2, 9, 1.5, 2}}}));
    ListRepair list{{c.jump(c.all.start, c.all.goal)}, {c.all.start, .4}};
    ASSERT_TRUE(c.solver.possible(list.moves, list.begin));
    EXPECT_EQ(Verdict::hits, c.repair(list).verdict);
    list.touch_ends = true;
    EXPECT_EQ(Verdict::clear, c.repair(list).verdict);
    EXPECT_TRUE(moves_that_hit_alone(c.scene, c.all, list.moves, c.solver, [] {}).count(list.moves[0]));
    EXPECT_TRUE(moves_that_hit_alone(c.scene, c.all, list.moves, c.solver, [] {}, true).empty());
    // A wall on the way is still one.
    Course wall = gap_with_post(12.);
    list.moves = {wall.jump(wall.all.start, wall.all.goal)};
    EXPECT_EQ(Verdict::hits, wall.repair(list).verdict);
}

TEST(BackwardRepairTests, AHitWaitsOnlyWhenTheStartingSideIsUnclear) {
    // The post stands past the end of the face the list begins on: whoever comes, they come from in front of it.
    Course c = gap_with_post(12.);
    ListRepair list{{c.jump(c.all.start, c.all.goal)}, {c.all.start, .4}};
    list.unfinished = true;
    const RepairedList repaired = c.repair(list);
    EXPECT_EQ(Verdict::hits, repaired.verdict);
    EXPECT_EQ(0, repaired.waited);
}

// Two jumps, the second over a gap with a post in it, `wide` blocks to each side of z 0, with run ticks between them.
struct SecondJump : Course {
    ListRepair list;
    SecondJump(double wide, std::size_t runs)
        : Course(course({{"start", {-3, 0, -.5, 2, 1, .5}}, {"middle", {4, 0, -.5, 7, 1, .5}}, {"post", {8, 0, -wide, 8.5, 5, wide}}, {"goal", {9.5, 0, -2, 12, 1, 2}}})) {
        const int middle = face_place(all, "middle");
        list.moves = {jump(all.start, middle)};
        list.moves.insert(list.moves.end(), runs, test::run_tick(all, middle));
        list.moves.push_back(jump(middle, all.goal));
        list.begin = {all.start, .4};
        list.unfinished = true;
    }
};

TEST(BackwardRepairTests, OneWayHoldsForEveryTickInsideTheWall) {
    // Beside the post, then behind it for as long as the path was inside: one solve past the first hit.
    SecondJump c(.3, 4);
    int solves = 0;
    const RepairedList repaired = c.repair(c.list, [&] { ++solves; });
    ASSERT_EQ(Verdict::clear, repaired.verdict);
    EXPECT_EQ(2, solves);
    std::vector<std::int64_t> beside, behind;
    for (const ConstraintRow& row : repaired.way) {
        const bool x = row.mode == ConstraintMode::x;
        (x ? behind : beside).push_back(*row.t1);
        if (x) EXPECT_EQ(Comparison::greater_equal, row.cmp);
        EXPECT_NEAR(x ? 8.8 : .6, std::fabs(row.rhs), 2e-4);
    }
    // A tick beside is held by its z before and after, a tick behind by its x after.
    ASSERT_GT(behind.size(), 1u);
    for (std::size_t i = 1; i < behind.size(); ++i) EXPECT_EQ(behind[i - 1] + 1, behind[i]);
    EXPECT_EQ((std::vector<std::int64_t>{behind.front() - 2, behind.front() - 1}), beside);
}

TEST(BackwardRepairTests, ARunTickIsPastALowBlockWhereItEnds) {
    // Runs toward +x into a block on the start face, a jump behind them. Past its +z end each tick is held by its z after alone
    // when the player could step onto the block, else by its z before too.
    const auto held = [](double top, bool ceiling) {  // the states held beyond that end
        std::vector<std::pair<std::string, std::array<double, 6>>> blocks{
            {"start", {-2, 0, -2, 4, 1, 2}}, {"block", {2, 1, -2, 3, top, .2}}, {"goal", {5.5, 0, -2, 9, 1, 4}}};
        if (ceiling) blocks.push_back({"ceiling", {2, 2.9, -2, 3, 3.5, .2}});
        const Scene scene = course(blocks, {1., .3});
        const std::string face = scene_geometry(scene).start_face(scene).name;
        Course c(scene, {face, "goal"});
        ListRepair list{std::vector<int>(9, test::run_tick(c.all, c.all.start)), players_begin(c.all)};
        list.moves.push_back(c.jump(c.all.start, c.all.goal));
        list.unfinished = true;
        const RepairedList repaired = c.repair(list);
        EXPECT_EQ(Verdict::clear, repaired.verdict) << top << ceiling;
        std::vector<std::int64_t> out;
        for (const ConstraintRow& row : repaired.way) {
            EXPECT_EQ(ConstraintMode::z, row.mode);
            EXPECT_NEAR(.5, row.rhs, 2e-4);
            out.push_back(*row.t1);
        }
        return out;
    };
    const std::vector<std::int64_t> low = held(1.5, false);
    ASSERT_EQ(1u, low.size());
    const std::vector<std::int64_t> both{low[0] - 1, low[0]};
    EXPECT_EQ(both, held(1.7, false));  // too high to step onto
    EXPECT_EQ(both, held(1.5, true));   // no room to step up
}

TEST(BackwardRepairTests, TheSidesOfAWallLoseNoListTheCornersGetPast) {
    // As a whole route the list tries the generator's ways, each corner on every tick.
    for (const double wide : {.3, .8, 1.2, 1.6, 1.8, 2.5})
        for (const std::size_t runs : {0, 2, 4}) {
            SecondJump c(wide, runs);
            const Verdict sides = c.repair(c.list).verdict;
            c.list.unfinished = false;
            EXPECT_EQ(c.repair(c.list).verdict, sides) << wide << ' ' << runs;
            EXPECT_EQ(wide < 1.7 ? Verdict::clear : Verdict::hits, sides) << wide << ' ' << runs;
        }
}

TEST(BackwardRepairTests, InTheFirstJumpAWayHoldsForTheHitsTickOnly) {
    // The ticks after it may be left to the move in front.
    Course c = gap_with_post(.5);
    ListRepair list{std::vector<int>(6, test::run_tick(c.all, c.all.start)), players_begin(c.all)};
    list.moves.push_back(c.jump(c.all.start, c.all.goal));
    list.unfinished = true;
    const RepairedList repaired = c.repair(list);
    ASSERT_EQ(Verdict::clear, repaired.verdict);
    ASSERT_EQ(2u, repaired.way.size());
    for (const ConstraintRow& row : repaired.way) EXPECT_EQ(ConstraintMode::z, row.mode);
    EXPECT_EQ(*repaired.way[0].t1 + 1, *repaired.way[1].t1);
}

TEST(BackwardRepairTests, TheWayThatMovesThePathLeastComesFirst) {
    // The post reaches a little past the middle on one side and far on the other.
    for (const bool mirrored : {false, true}) {
        const double low = mirrored ? -.2 : -1., high = mirrored ? 1. : .2;
        Course c(course({{"start", {-3, 0, -2, 2, 1, 2}}, {"post", {3, 0, low, 3.5, 5, high}}, {"goal", {4.5, 0, -2, 7, 1, 2}}}));
        ListRepair list{std::vector<int>(6, test::run_tick(c.all, c.all.start)), players_begin(c.all)};
        list.moves.push_back(c.jump(c.all.start, c.all.goal));
        list.unfinished = true;
        const RepairedList repaired = c.repair(list);
        ASSERT_EQ(Verdict::clear, repaired.verdict);
        ASSERT_FALSE(repaired.way.empty());
        EXPECT_EQ(ConstraintMode::z, repaired.way.back().mode);
        EXPECT_EQ(mirrored ? Comparison::less_equal : Comparison::greater_equal, repaired.way.back().cmp);
    }
}

TEST(BackwardRepairTests, ARunGoesPastMissingFloorAtAnyTick) {
    // The start face is an L. Its two rectangles share one run tick, held to the box around them, so the shortest way from one
    // end to the other cuts the corner where there is no floor.
    const Scene scene = course({{"start", {0, 0, 0, 6, 1, 1}}, {"arm", {0, 0, 1, 1, 1, 6}}, {"goal", {0, 0, 8.5, 1, 1, 10}}}, {4.5, .5});
    const std::string face = scene_geometry(scene).start_face(scene).name;
    Course c(scene, {face, "goal"});
    ListRepair list{std::vector<int>(34, test::run_tick(c.all, c.all.start)), players_begin(c.all)};
    list.moves.push_back(c.jump(c.all.start, c.all.goal));
    const Arrival& own = c.all.player_start;
    const std::optional<Path> straight = c.solver.solve(list.moves, own, list.begin.speed);
    ASSERT_TRUE(straight);
    const auto no_floor = [&](const Path& path) {
        ListProgram program = c.solver.program(list.moves, own, path).value();
        return missing_floor(scene_geometry(c.scene), program.program.profile, own.over, candidate_of(program, own, path)).has_value();
    };
    ASSERT_TRUE(no_floor(*straight));
    const RepairedList repaired = c.repair(list);
    ASSERT_EQ(Verdict::clear, repaired.verdict);
    EXPECT_FALSE(no_floor(*repaired.path));
}

TEST(BackwardRepairTests, AListIsOnAnySideOfMissingFloorWhereItsTicksStart) {
    // A post near the start top's end leaves no floor from x 5.075 to 5.925 and z 0.075 to 0.925. The goal is `far` behind
    // it in -z and further along in +x: beginning in front of the post is away from the goal, and a way past it still.
    const auto past = [](double far) {
        Course c(course({{"start", {0, 0, 0, 6, 1, 1}}, {"post", {5.375, 1, .375, 5.625, 2.5, .625}}, {"goal", {6, 0, -far - 1, 7, 1, -far}}}, {1., .5}));
        ListRepair list{std::vector<int>(3, test::run_tick(c.all, c.all.start)), {c.all.start, .3}};
        list.moves.push_back(c.jump(c.all.start, c.all.goal));
        list.unfinished = true;
        int solves = 0;
        const RepairedList repaired = c.repair(list, [&] { ++solves; });
        EXPECT_EQ(Verdict::clear, repaired.verdict);
        EXPECT_EQ(2, solves);
        return repaired.way;
    };
    const std::vector<ConstraintRow> front = past(3.5);
    ASSERT_EQ(1u, front.size());
    EXPECT_EQ(ConstraintMode::x, front[0].mode);
    EXPECT_EQ(Comparison::less_equal, front[0].cmp);
    EXPECT_NEAR(5.075, front[0].rhs, 2e-4);
    // Over the missing part at two starts: in front of it at the first, beside it at the second.
    const std::vector<ConstraintRow> both = past(4.);
    ASSERT_EQ(2u, both.size());
    EXPECT_EQ(ConstraintMode::x, both[0].mode);
    EXPECT_EQ(ConstraintMode::z, both[1].mode);
    EXPECT_EQ(*both[0].t1 + 1, *both[1].t1);
}

TEST(BackwardRepairTests, AStepAcrossTheInsideCornerOfATopEndsOnItsFloor) {
    // The start face is an L without floor where x and z are above 1.3. A step from it onto itself starts a tick over that
    // corner and comes back up on either arm. The goal is `far` out in both x and z: the jump there is shortest from over
    // the corner, and too long from the arms when the goal is far.
    for (const double far : {3., 5.5}) {
        const Scene scene = course({{"start", {0, 0, 0, 6, 1, 1}}, {"arm", {0, 0, 1, 1, 1, 6}}, {"goal", {far, 0, far, far + 1, 1, far + 1}}}, {4.5, .5});
        Course c(scene, {scene_geometry(scene).start_face(scene).name, "goal"});
        int steps = 0;
        for (const int id : moves_between(c.all, c.all.start, c.all.start)) {
            if (c.all.move(id).made->name != "step") continue;
            ++steps;
            ListRepair list{{id, c.jump(c.all.start, c.all.goal)}, {c.all.start, .4}};
            list.unfinished = true;
            ASSERT_TRUE(c.solver.possible(list.moves, list.begin)) << far;
            const RepairedList repaired = c.repair(list);
            ASSERT_EQ(far < 4. ? Verdict::clear : Verdict::hits, repaired.verdict) << far;
            if (repaired.path) {
                const std::array<double, 2>&from = repaired.path->positions.at(0), &to = repaired.path->positions.at(1);
                EXPECT_GT(std::min(from[0], from[1]), 1.3);
                EXPECT_LT(std::min(to[0], to[1]), 1.3);
            }
            // The step alone too, though no tick starts where it ends.
            const RepairedList alone = c.repair({{id}, {c.all.start, .4}});
            ASSERT_EQ(Verdict::clear, alone.verdict);
            EXPECT_LT(std::min(alone.path->positions.back()[0], alone.path->positions.back()[1]), 1.3);
        }
        EXPECT_EQ(1, steps);
    }
}

TEST(BackwardRepairTests, ABlipWhoseFirstPathEndsOverMissingFloorGetsAnotherOne) {
    // `high` is above `low`, with a thin arm towards the start: no floor where x < 6.3 and z > 0.4. The jump comes from far down
    // in z and lands on `low` at z 0.2 or more, so past the arm's X- edge it goes on over that corner. The replay stops a blip that
    // ends there on the lower top, which no way leads past.
    const Scene scene = course({{"start", {2, 0, -6, 4, 1, -3}}, {"low", {4, 0, .5, 12, .5, 6}}, {"high", {6.6, .5, .1, 9, 1, 3}}, {"arm", {6, .5, 0, 9, 1, .1}}, {"goal", {12, 0, 0, 14, 1, 2}}}, {3., -4.});
    Course c(scene);
    const Face& high = scene_geometry(c.scene).block_top("high");
    const auto over = [&](const std::array<double, 2>& at) {
        return std::any_of(high.regions.begin(), high.regions.end(), [&](const Rect& r) { return r[0] - 1e-6 <= at[0] && at[0] <= r[2] + 1e-6 && r[1] - 1e-6 <= at[1] && at[1] <= r[3] + 1e-6; });
    };
    int first_ends_over_none = 0;
    for (std::size_t id = 0; id < c.all.moves.size(); ++id) {
        const PlaceMove& m = c.all.moves[id];
        if (m.made->name != "blip" || c.all.place(m.to).launch.face != high.name) continue;
        const std::vector<Arrival>& arrivals = c.all.place(m.from).arrivals;
        const auto from = std::find_if(arrivals.begin(), arrivals.end(), [&](const Arrival& a) { return c.solver.solve({static_cast<int>(id)}, a, kFastest).has_value(); });
        if (from == arrivals.end() || over(c.solver.solve({static_cast<int>(id)}, *from, kFastest)->positions.back())) continue;
        ++first_ends_over_none;
        const RepairedList repaired = c.repair({{static_cast<int>(id)}, {m.from, kFastest}});
        ASSERT_EQ(Verdict::clear, repaired.verdict) << in_words(c.all, {static_cast<int>(id)});
        EXPECT_TRUE(over(repaired.path->positions.back()));
    }
    EXPECT_GT(first_ends_over_none, 0);
}

TEST(BackwardRepairTests, ALevelStepBackOverTheTopGoesThroughTheGap) {
    // Two tops of one height, 0.2 apart in player space. Some of the steps leave the first over its X- or X+ edge and come
    // back in x on the next tick, while the feet are below both tops: from in front of the second top (z 0.5) only the gap
    // lets them. The steps onto it over its X- and X+ edges don't come from there.
    Course c(course({{"start", {0, 0, -2, 1, 1, 0}}, {"low", {0, 0, 0, 1, .5, .8}}, {"far", {0, 0, .8, 1, 1, 3}}, {"goal", {0, 0, 5, 1, 1, 7}}}, {.5, -1.}));
    const int far = face_place(c.all, "far");
    int steps = 0;
    for (const int id : moves_between(c.all, c.all.start, far)) {
        const std::vector<ConstraintRow>& rows = c.all.move(id).made->choice->profile.position_constraints;
        const bool from_in_front = std::any_of(rows.begin(), rows.end(), [](const ConstraintRow& r) {
            return r.name == "case:outside" && r.mode == ConstraintMode::z && r.cmp == Comparison::less_equal && r.rhs < .5;
        });
        if (c.all.move(id).made->name != "step" || !from_in_front) continue;
        ListRepair list{{id, test::run_tick(c.all, far)}, {c.all.start, .3}};
        if (!c.solver.possible(list.moves, list.begin)) continue;  // whatever it hits
        ++steps;
        list.unfinished = true;
        ConstraintRow in_front;
        in_front.mode = ConstraintMode::z, in_front.cmp = Comparison::less_equal, in_front.rhs = .49, in_front.t1 = -c.all.move(id).ticks - 1;
        list.way = {in_front};
        list.way_tries = list.tries;
        const RepairedList repaired = c.repair(list);
        ASSERT_EQ(Verdict::clear, repaired.verdict);
        const std::array<double, 2>& leaves = repaired.path->positions.front();
        EXPECT_TRUE(leaves[1] > .3 && leaves[1] < .5) << leaves[0] << ' ' << leaves[1];
    }
    EXPECT_EQ(3, steps);  // off the first over its X-, X+ and Z+ edges
}

TEST(BackwardRepairTests, RunningOutOfTimeIsNoVerdict) {
    // Whichever solve the run's limit falls on, it passes through.
    Course c = gap_with_post(.5);
    ListRepair list{std::vector<int>(6, test::run_tick(c.all, c.all.start)), players_begin(c.all)};
    list.moves.push_back(c.jump(c.all.start, c.all.goal));
    int solves = 0;
    const RepairedList whole = c.repair(list, [&] { ++solves; });
    ASSERT_NE(Verdict::undecided, whole.verdict);
    ASSERT_GT(solves, 1);
    for (int most = 0; most < solves; ++most) {
        int left = most;
        EXPECT_THROW(c.repair(list, [&] { if (!left--) throw Timeout(Termination::deadline); }), Timeout) << most;
    }
}

TEST(BackwardRepairTests, AWholeRouteIsClearOnlyAtFullStrength) {
    Course c = gap_with_post(.5);
    ListRepair list{std::vector<int>(6, test::run_tick(c.all, c.all.start)), players_begin(c.all)};
    list.moves.push_back(c.jump(c.all.start, c.all.goal));
    int asked = 0;
    list.at_full_strength = [&](const Path&, const std::vector<ConstraintRow>&) { return ++asked, std::optional<Path>(); };
    EXPECT_NE(Verdict::clear, c.repair(list).verdict);
    EXPECT_GT(asked, 0);
    list.at_full_strength = [&](const Path& relaxed, const std::vector<ConstraintRow>&) { return std::optional<Path>(relaxed); };
    EXPECT_EQ(Verdict::clear, c.repair(list).verdict);
}

}  // namespace
}  // namespace pkc::backward
