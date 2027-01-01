#include "pkc/search/backward/list_repair.hpp"

#include <algorithm>
#include <cmath>
#include <functional>
#include <optional>
#include <random>
#include <string>
#include <vector>

#include <gtest/gtest.h>

#include "pkc/search/backward/limits.hpp"
#include "pkc/search/repair.hpp"
#include "pkc/work.hpp"
#include "support/backward.hpp"
#include "support/backward_checks.hpp"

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
            if (all.move(id).name == "jump") return id;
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

TEST(BackwardRepairTests, UndecidedRepairsAreCountedWithTheListsThatHaveThem) {
    const Scene scene = course({{"start", {-3, 0, -2, 2, 1, 2}}, {"post", {3, 0, -12, 3.5, 5, 12}}, {"goal", {4.5, 0, -2, 7, 1, 2}}});
    const PlaceMap map(scene, "start", "goal", [] {});
    MoveLister lister(scene, {"start", "goal"}, map, [] {});
    const PlaceMoves& all = lister.all();
    lister.list(all.start);
    const int run = test::run_tick(all, all.start);
    int jump = -1;
    for (const int id : moves_between(all, all.start, all.goal))
        if (all.move(id).name == "jump") jump = id;
    ASSERT_GE(jump, 0);
    const int with_hit = lister.with_hit(jump, PlaceMove::Hit{3, 0, 1, 2.7, -12.3, 12.3, "post"}), other = lister.with_hit(jump, PlaceMove::Hit{4, 0, 1, 2.7, -12.3, 12.3, "post"});
    RepairedList open;
    open.verdict = Verdict::undecided, open.undecided_by = "out_of_tries", open.tries = 7;
    UndecidedRepairs undecided;
    undecided.add(all, {run, with_hit}, open);
    undecided.add(all, {run, other}, open);  // the same moves, another hit
    undecided.add(all, {jump}, open);
    RepairedList clear;
    clear.verdict = Verdict::clear;
    undecided.add(all, {run}, clear);
    ASSERT_EQ(2u, undecided.all().size());
    const UndecidedRepairs::Cost& both = undecided.all().at({"out_of_tries", {run, jump}});
    EXPECT_EQ(2, both.repairs);
    EXPECT_EQ(14, both.solves);
    // In a list its moves are there in a row, with that hit.
    EXPECT_EQ(std::vector<UndecidedRepairs::Cost*>{const_cast<UndecidedRepairs::Cost*>(&both)}, undecided.in({run, run, with_hit}));
    EXPECT_EQ(1u, undecided.in({run, with_hit, run, other}).size());  // once for both
    EXPECT_TRUE(undecided.in({with_hit, run}).empty());
    EXPECT_TRUE(undecided.in({run}).empty());
    EXPECT_EQ(7, undecided.in({run, jump}).at(0)->solves);
    undecided.in({run, run, with_hit}).at(0)->lists = 3;
    UndecidedRepairs sum;
    sum.add(undecided), sum.add(undecided);
    EXPECT_EQ(4, sum.all().at({"out_of_tries", {run, jump}}).repairs);
    EXPECT_EQ(6, sum.all().at({"out_of_tries", {run, jump}}).lists);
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

TEST(BackwardRepairTests, ThePathWithoutRowsIsSolvedOnce) {
    // Nothing is in the way, so the first path is clear. A way no path fits is out without a solve, and the pass after it has
    // the first path already.
    Course c(course({{"start", {-3, 0, -2, 2, 1, 2}}, {"goal", {4.5, 0, -2, 7, 1, 2}}}));
    ListRepair list{{c.jump(c.all.start, c.all.goal)}, {c.all.start, .4}};
    list.arrival = &c.all.place(c.all.start).arrivals.front();
    const auto solves = [&] {
        const std::int64_t before = c.solver.solves();
        EXPECT_EQ(Verdict::clear, c.repair(list).verdict);
        return c.solver.solves() - before;
    };
    EXPECT_EQ(1, solves());
    ConstraintRow row;
    row.cmp = Comparison::greater_equal, row.rhs = 100., row.t1 = -1;
    list.way = {row};
    EXPECT_EQ(1, solves());
}

TEST(BackwardRepairTests, PathsHandedOnAreNotSolvedAgain) {
    // From behind the post the first arrivals may be impossible and the first possible one may hit, so the repair goes on to
    // arrivals nobody asked yet. It ends the same, with as many solves fewer as paths it was handed.
    for (const double wide : {.5, 12.}) {
        Course c = gap_with_post(wide);
        ListRepair list{{c.jump(c.all.start, c.all.goal)}, {c.all.start, .4}};
        std::int64_t before = c.solver.solves();
        ASSERT_TRUE(c.solver.possible(list.moves, list.begin, &list.first_paths));
        const std::int64_t asked = c.solver.solves() - before;
        ASSERT_FALSE(list.first_paths.empty());
        EXPECT_TRUE(list.first_paths.back());
        EXPECT_TRUE(std::none_of(list.first_paths.begin(), list.first_paths.end() - 1, [](const auto& path) { return path.has_value(); }));

        before = c.solver.solves();
        const RepairedList handed = c.repair(list);
        const std::int64_t with = c.solver.solves() - before;
        list.first_paths.clear();
        before = c.solver.solves();
        const RepairedList afresh = c.repair(list);
        EXPECT_EQ(asked, c.solver.solves() - before - with) << wide;
        EXPECT_EQ(afresh.verdict, handed.verdict) << wide;
        EXPECT_EQ(afresh.checks, handed.checks) << wide;
        EXPECT_EQ(afresh.way, handed.way) << wide;
        ASSERT_EQ(afresh.path.has_value(), handed.path.has_value()) << wide;
        if (afresh.path) EXPECT_EQ(afresh.path->positions, handed.path->positions);
    }
}

TEST(BackwardRepairTests, AWayThatFailsLeavesNothingBehind) {
    // The way holds the player in front of the post's middle where they pass it, so its one try hits. The repair from scratch
    // checks its paths with the same program and has to end as if there had been no way.
    Course c = gap_with_post(.5);
    ListRepair list{{c.jump(c.all.start, c.all.goal)}, {c.all.start, .4}};
    list.arrival = &c.all.place(c.all.start).arrivals.front();
    const RepairedList alone = c.repair(list);
    ASSERT_EQ(Verdict::clear, alone.verdict);
    ConstraintRow above, below;
    above.mode = below.mode = ConstraintMode::z, above.t1 = below.t1 = -8;
    above.cmp = Comparison::greater_equal, above.rhs = -.1;
    below.cmp = Comparison::less_equal, below.rhs = .1;
    list.way = {above, below};
    list.way_tries = 1;
    const RepairedList after = c.repair(list);
    ASSERT_EQ(Verdict::clear, after.verdict);
    EXPECT_EQ(alone.checks + 1, after.checks);  // the way's own path was checked, and hit
    EXPECT_EQ(alone.tries, after.tries);
    EXPECT_EQ(alone.path->positions, after.path->positions);
    EXPECT_EQ(alone.way, after.way);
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

TEST(BackwardRepairTests, SteppingUpAsItLandsIsNoLanding) {
    // The goal is a strip in front of a higher block, too far off to come down on it slowly: every jump meets the block as it
    // lands and steps up.
    Course c(course({{"start", {-3, 0, -2, 2, 1, 2}}, {"goal", {6.9, 0, -2, 7, 1, 2}}, {"behind", {7, 0, -2, 9, 1.5, 2}}}));
    ListRepair list{{c.jump(c.all.start, c.all.goal)}, {c.all.start, .4}};
    ASSERT_TRUE(c.solver.possible(list.moves, list.begin));
    EXPECT_EQ(Verdict::hits, c.repair(list).verdict);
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

TEST(BackwardRepairTests, AWayHoldsForTheHitsTickOnly) {
    // A tick beside the post is held by its z before and after, one in front or behind by its x after. What the path does on
    // the ticks after it is for the next hit to say, so no order of sides is left out.
    SecondJump c(.3, 4);
    int solves = 0;
    const RepairedList repaired = c.repair(c.list, [&] { ++solves; });
    ASSERT_EQ(Verdict::clear, repaired.verdict);
    ASSERT_FALSE(repaired.way.empty());
    EXPECT_LE(repaired.way.size(), 2u * static_cast<std::size_t>(solves - 1));
    for (std::size_t i = 0; i < repaired.way.size(); ++i) {
        const ConstraintRow& row = repaired.way[i];
        if (row.mode == ConstraintMode::x) {
            EXPECT_NEAR(row.cmp == Comparison::less_equal ? 7.7 : 8.8, row.rhs, 2e-4);
            continue;
        }
        EXPECT_NEAR(.6, std::fabs(row.rhs), 2e-4);
        ASSERT_LT(i + 1, repaired.way.size());
        EXPECT_EQ(ConstraintMode::z, repaired.way[i + 1].mode);
        EXPECT_EQ(*row.t1 + 1, *repaired.way[++i].t1);
    }
}

TEST(BackwardRepairTests, AMoveAloneLeavesNoHitToTheNextMove) {
    // A jump that meets the underside of `beyond` and goes on from the air. Every one hits a side near its end, where the next
    // move goes on from. That one changes nothing about the ticks before it.
    Course c(course({{"start", {-4, 0, -2, -2, 1, 1}}, {"low", {0, 0, 0, 1, 1, 1}}, {"goal", {1, .5, -1, 2, 1.5, 2}}, {"under", {0, 3.25, 0, 1.5, 4.25, 1}}, {"beyond", {1, 3.5, 0, 2, 6.25, 2}}}, {-3., 0.}));
    int jumps = 0;
    for (std::size_t id = 0; id < c.all.moves.size(); ++id) {
        const PlaceMove& m = c.all.moves[id];
        const int move = static_cast<int>(id);
        if (in_words(c.all, {move}) != "jump under beyond" || !c.solver.possible({move}, {m.from, kFastest})) continue;
        ++jumps;
        EXPECT_EQ(1u, test::hitting_alone(c.scene, c.all, {move}, c.solver).count(move));
    }
    EXPECT_GT(jumps, 0);
}

TEST(BackwardRepairTests, AMoveAloneHasEnoughTriesToBeSettled) {
    // A jump round a wall and on under a low ceiling, which hits one or the other on every way: several hundred solves show it.
    // Left undecided, it would be in every list that goes through here.
    Course c(course({{"start", {-1.5, 0, -1, 1, 1, 1}}, {"p0", {4.5, 0, .25, 5.5, 1, .75}}, {"p1", {8, 0, -.25, 9.5, 1, .25}}, {"wall", {6.75, 0, -1.5, 7, 4, .5}}, {"above", {7.5, 3, -2, 8.5, 4, 2}}, {"goal", {13, 0, -1.25, 13.5, 1, -.75}}}));
    const int jump = c.jump(face_place(c.all, "p0"), face_place(c.all, "p1"));
    int solves = 0;
    EXPECT_EQ(1u, test::hitting_alone(c.scene, c.all, {jump}, c.solver, [&] { ++solves; }).count(jump));
    EXPECT_GT(solves, 400);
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

TEST(BackwardRepairTests, WhatElseIsHitAtTheSameTickIsPassedToo) {
    // A wall of two blocks is one face, and a gap round posts one missing part of several rectangles. A way past one of them
    // can end in another at the same tick, which is a new hit though it goes by the same name.
    const Scene wall = course({{"start", {-3, 0, -.5, 2, 1, .5}}, {"goal", {6.25, 0, -2.5, 7.25, 1, -1.5}}, {"post0", {3.5, 1, -1, 3.75, 4, -.75}}, {"post1", {3.5, 1, -.75, 4, 4, 1.75}}}, {-2.5, 0.});
    const Scene gap = course({{"start", {-3, 0, -.75, 2, 1, .75}}, {"goal", {5, 0, 1, 6, 1, 2}}, {"post0", {-.75, 1, -2.75, .5, 2.5, -.25}}, {"post1", {-.75, 1, -1.5, .5, 2.5, .25}},
                              {"post2", {-1.25, 1, -1.5, -.75, 2.5, -1}}, {"post3", {1, 1, -1.5, 2.5, 2.5, .5}}}, {-2.5, 0.});
    for (const Scene& scene : {wall, gap}) {
        Course c(scene, {scene_geometry(scene).start_face(scene).name, "goal"});
        EXPECT_EQ(Verdict::clear, c.repair({{c.jump(c.all.start, c.all.goal)}, {c.all.start, .3}}).verdict);
    }
}

TEST(BackwardRepairTests, ACornerUnderACeilingIsStillCutBesideIt) {
    // The jump begins behind a run tick past the corner of a half block. A ceiling over part of the way leaves the first path
    // no room to walk past it, and beside the ceiling there is.
    Course c(course({{"start", {-3, 0, -1, 2, 1, 1}}, {"goal", {5.25, 0, -1, 6.25, 1, 0}}, {"block", {1.5, 1, -1.25, 2.5, 1.5, 1}}, {"ceiling", {1.25, 2.9, -.75, 2, 3.5, 1.5}}}, {-2.5, 0.}));
    EXPECT_EQ(Verdict::clear, c.repair({{c.jump(c.all.start, c.all.goal)}, {c.all.start, .3}}).verdict);
}

TEST(BackwardRepairTests, ATickPastOneLowCornerIsPassedBesideTheBlockItEndsOn) {
    // Two half blocks at the edges of the start. A run tick that cuts the corner of one can end on the other, and the replay
    // names only the one it stepped at.
    Course c(course({{"start", {0, 0, 0, 1, 1, 1}}, {"goal", {-4, 0, -4, -3, 1, -3}}, {"low0", {-.25, 1, -.625, .25, 1.5, -.375}}, {"low1", {-.625, 1, .125, -.375, 1.5, .75}}}, {.5, .5}));
    int jumps = 0;
    for (std::size_t id = 0; id < c.all.moves.size(); ++id) {
        const ListRepair list{{static_cast<int>(id)}, {c.all.moves[id].from, kFastest}};
        if (c.all.moves[id].name != "jump" || c.all.moves[id].to != c.all.goal || !c.solver.possible(list.moves, list.begin)) continue;
        ++jumps;
        EXPECT_EQ(Verdict::clear, c.repair(list).verdict) << in_words(c.all, list.moves) << " from " << c.all.place(list.begin.place).name();
    }
    EXPECT_GT(jumps, 0);
}

TEST(BackwardRepairTests, ACeilingIsPassedBesideWhereTheHeadMeetsIt) {
    // A ceiling over the gap, too low to jump under: only a jump beside it gets over.
    for (const double wide : {.5, 12.}) {
        Course c(course({{"start", {-3, 0, -2, 2, 1, 2}}, {"ceiling", {2.5, 3.5, -wide, 3.5, 4, wide}}, {"goal", {4.5, 0, -2, 7, 1, 2}}}));
        const RepairedList repaired = c.repair({{c.jump(c.all.start, c.all.goal)}, {c.all.start, .4}});
        ASSERT_EQ(wide < 1. ? Verdict::clear : Verdict::hits, repaired.verdict) << wide;
        for (const ConstraintRow& row : repaired.way) EXPECT_NEAR(wide + .3, std::fabs(row.rhs), 2e-4);
    }
    // Between four of them, only a way that says nothing of the ticks before and after gets through.
    Course c(course({{"start", {-3, 0, -.25, 2, 1, .25}}, {"goal", {4.5, 0, 1, 5.5, 1, 2}}, {"over0", {1.5, 3.3, -1.25, 2, 3.8, -.5}}, {"over1", {3.5, 3.8, 0, 5, 4.3, 1.25}},
                     {"over2", {1, 2.9, -3, 1.75, 3.4, -2.5}}, {"over3", {2.75, 3.7, -.75, 3.5, 4.2, 1.5}}}, {-2.5, 0.}));
    EXPECT_EQ(Verdict::clear, c.repair({{c.jump(c.all.start, c.all.goal)}, {c.all.start, .3}}).verdict);
}

TEST(BackwardRepairTests, AStepsTickIsPastWhatItMeetsAboveItsFeet) {
    // A grind under `under` from a height kept over `low`, then a blip onto the goal. While the grind's tick steps it also
    // meets `beyond`, whose bottom is above the feet, so it ends in front of that one's near side: its X- one, and its X+ one on
    // the course the other way round.
    for (const bool turned : {false, true}) {
        std::vector<std::pair<std::string, std::array<double, 6>>> blocks{{"start", {-4, 0, -2, -2, 1, 1}}, {"low", {0, 0, 0, .75, .75, 1}}, {"goal", {.75, .5, 0, 1.75, 1.25, 2}},
                                                                          {"under", {-.5, 3.25, 0, .5, 4.25, 1}}, {"beyond", {.75, 3.75, 0, 1.75, 6.25, 2}}};
        if (turned)
            for (auto& [name, box] : blocks) box = {-box[3], box[1], box[2], -box[0], box[4], box[5]};
        Course c(course(blocks, {turned ? 3. : -3., 0.}));
        int grinds = 0;
        for (std::size_t id = 0; id < c.all.moves.size(); ++id) {
            const PlaceMove& m = c.all.moves[id];
            ListRepair list{{static_cast<int>(id)}, {m.from, kFastest}};
            if (m.name != "grind+blip" || m.to != c.all.goal || !c.all.place(m.from).pretend() || !c.solver.possible(list.moves, list.begin)) continue;
            int hits = 0;
            list.observe_ways = [&](const Arrival&, const std::vector<Limit>&, const std::vector<std::vector<Limit>>&) { ++hits; };
            ++grinds;
            EXPECT_EQ(Verdict::clear, c.repair(list).verdict) << in_words(c.all, list.moves) << turned;
            EXPECT_GT(hits, 0) << turned;
        }
        EXPECT_GT(grinds, 0) << turned;
    }
}

TEST(BackwardRepairTests, AStepUpMeetsWhatItStepsOntoInTime) {
    // Up two stairs, the second behind the first: a boost onto one, and a step on from its flight. The first path meets the
    // lower stair's side alone, and steps onto the higher one all the same.
    Course c(course({{"start", {0, 0, 0, 1, 1, 1}}, {"one", {0, 0, -2, 1, 1.5, -1}}, {"goal", {-.5, 0, -3, 1, 2, -2}}}, {.5, .5}));
    const int one = face_place(c.all, "one");
    int pairs = 0;
    for (const int boost : moves_between(c.all, c.all.start, one))
        for (const int step : moves_between(c.all, one, c.all.goal)) {
            const ListRepair list{{boost, step}, {c.all.start, kFastest}};
            if (c.all.move(boost).name != "boost" || c.all.move(step).name != "step" || !c.solver.possible(list.moves, list.begin)) continue;
            ++pairs;
            EXPECT_EQ(Verdict::clear, c.repair(list).verdict) << in_words(c.all, list.moves);
        }
    EXPECT_GT(pairs, 0);
}

TEST(BackwardRepairTests, AStepStartsClearOfABlockThatLeavesNoRoomToRise) {
    // Up onto a low trapdoor under a block, beside another one with a top trapdoor over it, from x 1.3 back in player space. That
    // one's underside is .0125 above the head: a step that starts under it, or beside it and passes it, isn't lifted far enough
    // (Minecraft 1.8.9 stops the first tick here on the floor, at z .7).
    Course c(course({{"start", {-1, 0, -1, 3, 1, 1}}, {"low", {0, 1, 1, 2, 1.1875, 2}}, {"top", {0, 2.8125, 1, 1, 3, 2}}, {"over", {1, 3, 1, 2, 4, 2}}, {"goal", {5, 0, 0, 7, 1, 2}}},
                    {1.25, .65}, {.1, .05}));
    int found = 0;
    for (const int step : moves_between(c.all, c.all.start, face_place(c.all, "low"))) {
        const Begin begin = players_begin(c.all);
        if (c.all.move(step).name != "step" || !c.solver.possible({step}, begin)) continue;
        ++found;
        EXPECT_EQ(Verdict::hits, c.repair({{step}, begin}).verdict);
        const RepairedList behind = c.repair({{test::run_tick(c.all, c.all.start), step}, begin});
        ASSERT_EQ(Verdict::clear, behind.verdict) << behind.undecided_by;
        EXPECT_GE(behind.path->positions.at(1)[0], 1.3);
    }
    EXPECT_GT(found, 0);
}

TEST(BackwardRepairTests, ATickThatStepsMayStartPastASideItIsOutsideOf) {
    // A grind off the start face lands on the part of `low` behind the wall. On its first tick the path starts in front of the wall's
    // X- side, or past its Z+ one: a way past the hit starts that tick on the other side of either. No verdict shows when these are
    // missing.
    Course c(course({{"start", {-1.5, 0, -1, 1, 1, 1}}, {"wall", {1.75, 0, -1, 2, 4, .5}}, {"ceiling", {2, 3, -2, 3, 4, 2}}, {"low", {1.5, 0, -.25, 3, .5, .25}},
                     {"goal", {5, 0, -.25, 7, 1, .25}}}));
    bool past_x = false, before_z = false;
    for (const int grind : c.all.out_of[static_cast<std::size_t>(c.all.start)]) {
        if (c.all.move(grind).name != "grind") continue;
        ListRepair list{{grind}, {c.all.start, kFastest}};
        list.observe_ways = [&](const Arrival&, const std::vector<Limit>&, const std::vector<std::vector<Limit>>& ways) {
            for (const std::vector<Limit>& way : ways) {
                if (way.size() != 1 || way.front().state != 0) continue;
                past_x |= way.front().axis == 0 && std::fabs(way.front().low - 1.45) < 1e-3;
                before_z |= way.front().axis == 1 && std::fabs(way.front().high - .8) < 1e-3;
            }
        };
        c.repair(list);
    }
    EXPECT_TRUE(past_x);
    EXPECT_TRUE(before_z);
}

TEST(BackwardRepairTests, NothingAlwaysHitsThatIsClearFromAnotherPath) {
    // The repair begun from random other paths, on courses made to be tight: whatever it gets past the scene, it does from
    // the first path too.
    const std::vector<Scene> scenes{
        course({{"start", {-3, 0, -1, 2, 1, 1}}, {"goal", {5.25, 0, -1, 6.25, 1, 0}}, {"block", {1.5, 1, -1.25, 2.5, 1.5, 1}}, {"ceiling", {1.25, 2.9, -.75, 2, 3.5, 1.5}}}, {-2.5, 0.}),
        course({{"start", {-3, 0, -.5, 2, 1, .5}}, {"goal", {5.5, 0, 0, 6.5, 1, 1}}, {"post0", {3.5, 1, -1.25, 5, 4, 1.25}}, {"post1", {.75, 1, -.5, 2, 4, .25}}, {"post2", {3.25, 1, .25, 4, 4, 1.5}}}, {-2.5, 0.}),
        course({{"start", {-3, 0, -2, 2, 1, 2}}, {"post", {1.5, 1, -.5, 2, 4, .5}}, {"ceiling", {2.5, 3.5, -1.5, 3.5, 4, 1.}}, {"goal", {5, 0, -1, 6, 1, 1}}}, {-2.5, 0.})};
    std::mt19937 random(7);
    const auto part = [&] { return static_cast<double>(random() % 1000) / 1000.; };
    int clear = 0;
    for (const Scene& scene : scenes) {
        Course c(scene, {scene_geometry(scene).start_face(scene).name, "goal"});
        for (const std::size_t runs : {0, 1, 3}) {
            ListRepair list{std::vector<int>(runs, test::run_tick(c.all, c.all.start)), {c.all.start, .3}};
            list.moves.push_back(c.jump(c.all.start, c.all.goal));
            const Verdict verdict = c.repair(list).verdict;
            const std::int64_t ticks = static_cast<std::int64_t>(runs) + c.all.move(list.moves.back()).ticks;
            for (int i = 0; i < 30; ++i) {
                ConstraintRow row;
                row.mode = random() % 2 ? ConstraintMode::z : ConstraintMode::x;
                row.cmp = random() % 2 ? Comparison::less_equal : Comparison::greater_equal;
                row.t1 = -static_cast<std::int64_t>(random() % static_cast<unsigned>(ticks));
                row.rhs = row.mode == ConstraintMode::z ? 4. * part() - 2. : 6. * part();
                ListRepair other = list;
                other.way = {row}, other.way_tries = 60, other.tries = 0;
                if (c.repair(other).verdict != Verdict::clear) continue;
                ++clear;
                EXPECT_NE(Verdict::hits, verdict) << in_words(c.all, list.moves);
            }
        }
    }
    EXPECT_GT(clear, 0);
}

TEST(BackwardRepairTests, AListGetsRoundAnyPostItsJumpReachesTheEndOf) {
    for (const double wide : {.3, .8, 1.2, 1.6, 1.8, 2.5})
        for (const std::size_t runs : {0, 2, 4})
            for (const bool unfinished : {false, true}) {
                SecondJump c(wide, runs);
                c.list.unfinished = unfinished;
                EXPECT_EQ(wide < 1.7 ? Verdict::clear : Verdict::hits, c.repair(c.list).verdict) << wide << ' ' << runs;
            }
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
    for (const double far : {3.5, 4.}) {
        Course c(course({{"start", {0, 0, 0, 6, 1, 1}}, {"post", {5.375, 1, .375, 5.625, 2.5, .625}}, {"goal", {6, 0, -far - 1, 7, 1, -far}}}, {1., .5}));
        ListRepair list{std::vector<int>(3, test::run_tick(c.all, c.all.start)), {c.all.start, .3}};
        list.moves.push_back(c.jump(c.all.start, c.all.goal));
        list.unfinished = true;
        int solves = 0;
        const RepairedList repaired = c.repair(list, [&] { ++solves; });
        EXPECT_EQ(Verdict::clear, repaired.verdict) << far;
        EXPECT_EQ(2, solves) << far;
        ASSERT_EQ(1u, repaired.way.size()) << far;
        EXPECT_EQ(ConstraintMode::x, repaired.way[0].mode);
        EXPECT_EQ(Comparison::less_equal, repaired.way[0].cmp);
        EXPECT_NEAR(5.075, repaired.way[0].rhs, 2e-4);
    }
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
            if (c.all.move(id).name != "step") continue;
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
        if (m.name != "blip" || c.all.place(m.to).launch.face != high.name) continue;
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
    // back in x on the next tick, while the feet are below both tops: from between the two (z 0.3 to 0.5) the gap lets them.
    // The steps onto the second over its X- and X+ edges don't come from there.
    Course c(course({{"start", {0, 0, -2, 1, 1, 0}}, {"low", {0, 0, 0, 1, .5, .8}}, {"far", {0, 0, .8, 1, 1, 3}}, {"goal", {0, 0, 5, 1, 1, 7}}}, {.5, -1.}));
    const int far = face_place(c.all, "far");
    int steps = 0;
    for (const int id : moves_between(c.all, c.all.start, far)) {
        const std::vector<ConstraintRow>& rows = c.all.move(id).choice->profile.position_constraints;
        const bool from_in_front = std::any_of(rows.begin(), rows.end(), [](const ConstraintRow& r) {
            return r.name == "case:outside" && r.mode == ConstraintMode::z && r.cmp == Comparison::less_equal && r.rhs < .5;
        });
        if (c.all.move(id).name != "step" || !from_in_front) continue;
        ListRepair list{{id, test::run_tick(c.all, far)}, {c.all.start, .3}};
        if (!c.solver.possible(list.moves, list.begin)) continue;  // whatever it hits
        ++steps;
        list.unfinished = true;
        ConstraintRow in_front;
        in_front.mode = ConstraintMode::z, in_front.cmp = Comparison::less_equal, in_front.rhs = .49, in_front.t1 = -c.all.move(id).ticks - 1;
        ConstraintRow behind = in_front;  // else the first top's side makes them step across
        behind.cmp = Comparison::greater_equal, behind.rhs = .31;
        list.way = {in_front, behind};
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

TEST(BackwardRepairTests, MovesAlwaysHitWhenEveryWayPastIsProvenImpossible) {
    // From the player's own start, and from anywhere, where the tick in front may push as it likes.
    Course c = gap_with_post(.5);
    const int run = test::run_tick(c.all, c.all.start), jump = c.jump(c.all.start, c.all.goal);
    for (const bool players : {true, false}) {
        ListRepair list{std::vector<int>(players ? 6 : 1, run), players ? players_begin(c.all) : Begin{c.all.start, kFastest}};
        list.moves.push_back(jump);
        list.unfinished = !players;
        const RepairedList plain = c.repair(list);
        ASSERT_EQ(Verdict::clear, plain.verdict);
        // The path without limits hits the post, and each question after it is of a way past. One ruled out leaves the others.
        for (const std::pair<int, int> ruled_out : {std::pair{0, 0}, std::pair{1, 2}, std::pair{1, 1000}}) {
            int asked = 0;
            list.proof = [&](const TickProblem& ticks, const std::vector<double>& full) {
                EXPECT_EQ(ticks.radius.size(), full.size());
                EXPECT_EQ(players, full.front() > 0.);
                EXPECT_GT(full.back(), 0.);
                const int nth = asked++;
                if (nth < ruled_out.first || nth >= ruled_out.second) return test::weakened_pushes(1.)(ticks, full);
                return FullStrengthPushes{FullStrengthVerdict::impossible, {}};
            };
            const RepairedList repaired = c.repair(list);
            EXPECT_EQ(ruled_out.second == 1000 ? Verdict::hits : Verdict::clear, repaired.verdict) << ruled_out.second;
            EXPECT_GT(asked, ruled_out.second == 2 ? 2 : 1);
        }
        list.proof = [](const TickProblem&, const std::vector<double>&) { return FullStrengthPushes{}; };  // undecided: any path will do
        EXPECT_EQ(Verdict::clear, c.repair(list).verdict);
    }
}

}  // namespace
}  // namespace pkc::backward
