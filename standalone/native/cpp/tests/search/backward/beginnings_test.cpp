#include "pkc/search/backward/beginnings.hpp"

#include <map>
#include <numeric>
#include <set>
#include <string>
#include <utility>
#include <vector>

#include <gtest/gtest.h>

#include "support/backward.hpp"

namespace pkc::backward {
namespace {

using test::course;
using test::stairs;

// A course with what the search has before its first list.
struct Prepared {
    Scene scene;
    PlaceMoves all;
    ListSolver solver;
    std::set<int> hits;
    ImpossibleRuns impossible;
    EarliestTicks earliest;
    Prepared(Scene from, const std::vector<std::string>& anchors)
        : scene(std::move(from)), all(test::every_move(scene, anchors)), solver(scene, all), hits(moves_that_hit_alone(scene, all, every(), solver, [] {})),
          impossible(all, solver), earliest(all, solver, impossible, [] {}) {
        impossible.start_over(fastest_arrivals(all, hits, [] {}), hits);
        earliest.make(50);
    }
    Beginnings beginnings() { return Beginnings(all, solver, hits, earliest, [] {}); }
    std::vector<int> every() const {
        std::vector<int> out(all.moves.size());
        std::iota(out.begin(), out.end(), 0);
        return out;
    }
};

struct Row {
    std::vector<int> moves;
    std::int64_t before, ticks;  // when its last move begins and ends
    PlaceState at;
};

// Every possible row of moves from the player's own start whose last move begins before `until`.
std::vector<Row> every_row(Prepared& c, std::int64_t until) {
    std::vector<Row> rows{{{}, -1, 0, {c.all.start, 0}}};
    for (std::size_t i = 0; i < rows.size(); ++i) {
        if (rows[i].ticks >= until) continue;
        for (const int id : c.all.out_of[static_cast<std::size_t>(rows[i].at.place)]) {
            const auto reached = anchor_after(c.all, c.all.move(id), rows[i].at.reached);
            if (!reached || c.hits.count(id)) continue;
            Row next{rows[i].moves, rows[i].ticks, rows[i].ticks + c.all.move(id).ticks, {c.all.move(id).to, *reached}};
            next.moves.push_back(id);
            if (c.solver.possible(next.moves, players_begin(c.all))) rows.push_back(std::move(next));
        }
    }
    return rows;
}

std::set<std::vector<int>> possible_answers(Beginnings& beginnings, const Beginnings::Request& request, std::int64_t cut) {
    std::set<std::vector<int>> out;
    for (const int row : beginnings.answers(request, cut))
        if (beginnings.possible(row)) EXPECT_TRUE(out.insert(beginnings.moves(row)).second);
    return out;
}

TEST(BeginningsTests, ARequestIsAnsweredByEveryRowThatCrossesTheCut) {
    for (const auto& anchors : {std::vector<std::string>{"start", "goal"}, {"start", "low", "goal"}}) {
        Prepared c(stairs(), anchors);
        constexpr std::int64_t kUntil = 16;
        std::map<std::pair<PlaceState, std::int64_t>, std::vector<Row>> ending;
        for (Row& row : every_row(c, kUntil)) ending[{row.at, row.ticks}].push_back(std::move(row));
        int found = 0;
        Beginnings beginnings = c.beginnings();
        for (const std::int64_t cut : {1, 5, 12, 16})
            for (const auto& [where, rows] : ending) {
                const Beginnings::Request request{where.first, where.second};
                std::set<std::vector<int>> expected;
                for (const Row& row : rows)
                    if (row.before >= 0 && row.before < cut && row.ticks >= cut) expected.insert(row.moves);
                beginnings.ask(request, cut);
                ASSERT_TRUE(beginnings.make(INT64_MAX));
                EXPECT_EQ(expected, possible_answers(beginnings, request, cut)) << where.first.place << ' ' << where.first.reached << " at " << where.second << ", cut " << cut;
                found += static_cast<int>(expected.size());
            }
        EXPECT_GT(found, 100);
    }
}

TEST(BeginningsTests, OnlyRowsOfUseAreSolvedAndOnlyOnce) {
    Prepared c(stairs(), {"start", "goal"});
    const PlaceState goal{c.all.goal, 1};
    const std::int64_t soon = c.earliest.at(goal) + 3;  // a few ticks to spend on the way
    Beginnings beginnings = c.beginnings();
    ASSERT_TRUE(beginnings.make(INT64_MAX));
    EXPECT_EQ(0, beginnings.solved());  // nothing asked
    const std::int64_t cut = soon - 1;
    beginnings.ask({goal, soon}, cut);
    ASSERT_TRUE(beginnings.make(INT64_MAX));
    const std::int64_t first = beginnings.solved();
    EXPECT_GT(first, 0);
    beginnings.ask({goal, soon}, cut);
    ASSERT_TRUE(beginnings.make(INT64_MAX));
    EXPECT_EQ(first, beginnings.solved());
    beginnings.ask({goal, soon + 3}, cut);  // and more of them
    ASSERT_TRUE(beginnings.make(INT64_MAX));
    EXPECT_GT(beginnings.solved(), first);
}

// Thousands of lists begin on the same place at the same tick.
TEST(BeginningsTests, TheSameRequestTakesWorkOnlyOnce) {
    Prepared c(stairs(), {"start", "goal"});
    const Beginnings::Request request{{c.all.goal, 1}, c.earliest.at({c.all.goal, 1}) + 3};
    int checks = 0;
    Beginnings beginnings(c.all, c.solver, c.hits, c.earliest, [&] { ++checks; });
    for (int i = 0; i < 3; ++i) beginnings.ask(request, request.tick - 1);
    EXPECT_EQ(1, checks);
    beginnings.ask(request, request.tick - 2);
    EXPECT_EQ(2, checks);
    beginnings.forget_requests();
    beginnings.ask(request, request.tick - 1);
    EXPECT_EQ(3, checks);
    ASSERT_TRUE(beginnings.make(INT64_MAX));
    EXPECT_FALSE(possible_answers(beginnings, request, request.tick - 1).empty());
}

TEST(BeginningsTests, WhatWasCutShortIsMadeWhenAskedAgain) {
    Prepared c(stairs(), {"start", "goal"});
    const PlaceState goal{c.all.goal, 1};
    const std::int64_t tick = c.earliest.at(goal) + 6, cut = tick - 1;
    Beginnings whole = c.beginnings(), stopped = c.beginnings();
    whole.ask({goal, tick}, cut);
    ASSERT_TRUE(whole.make(INT64_MAX));
    ASSERT_GT(whole.solved(), 3);
    stopped.ask({goal, tick}, cut);
    EXPECT_FALSE(stopped.make(1));
    stopped.forget_requests();
    ASSERT_TRUE(stopped.make(INT64_MAX));
    EXPECT_LT(stopped.solved(), whole.solved());
    stopped.ask({goal, tick}, cut);
    ASSERT_TRUE(stopped.make(INT64_MAX));
    EXPECT_EQ(whole.solved(), stopped.solved());
    EXPECT_EQ(possible_answers(whole, {goal, tick}, cut), possible_answers(stopped, {goal, tick}, cut));
}

TEST(BeginningsTests, ARowGoesOnOnceItsPlaceHasMovesAndItsOwnIsNoLongerRuledOut) {
    Prepared c(stairs(), {"start", "goal"});
    const PlaceState goal{c.all.goal, 1};
    const std::int64_t tick = c.earliest.at(goal) + 6, cut = tick - 1;
    Beginnings all_along = c.beginnings(), later = c.beginnings();
    all_along.ask({goal, tick}, cut);
    ASSERT_TRUE(all_along.make(INT64_MAX));
    const std::set<std::vector<int>> expected = possible_answers(all_along, {goal, tick}, cut);
    ASSERT_FALSE(expected.empty());

    // One route's first move is ruled out for now, and `low` isn't listed yet.
    const int first = expected.begin()->front(), low = test::face_place(c.all, "low");
    ASSERT_TRUE(c.hits.insert(first).second);
    std::vector<int> off_low;
    c.all.out_of[static_cast<std::size_t>(low)].swap(off_low);
    ASSERT_FALSE(off_low.empty());
    later.ask({goal, tick}, cut);
    ASSERT_TRUE(later.make(INT64_MAX));
    EXPECT_LT(possible_answers(later, {goal, tick}, cut).size(), expected.size());

    c.hits.erase(first);
    c.all.out_of[static_cast<std::size_t>(low)].swap(off_low);
    later.forget_requests();
    later.ask({goal, tick}, cut);
    ASSERT_TRUE(later.make(INT64_MAX));
    EXPECT_EQ(expected, possible_answers(later, {goal, tick}, cut));
}

}  // namespace
}  // namespace pkc::backward
