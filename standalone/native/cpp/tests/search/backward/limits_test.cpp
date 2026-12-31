#include "pkc/search/backward/limits.hpp"

#include <algorithm>
#include <cmath>
#include <numeric>
#include <optional>
#include <set>
#include <vector>

#include <gtest/gtest.h>

#include "support/backward.hpp"

namespace pkc::backward {
namespace {

using test::course;
using test::face_place;
using test::moves_between;
using test::stairs;

void nothing() {}

struct Limits {
    Scene scene;
    PlaceMoves all;
    ListSolver solver;
    FailingRuns impossible;
    explicit Limits(Scene from, const std::vector<std::string>& anchors = {"start", "goal"})
        : scene(std::move(from)), all(test::every_move(scene, anchors)), solver(scene, all),
          impossible(all, solver) {
        impossible.start_over(test::fastest(all), {});
    }
};

// Every row of moves from the player's start of at most `ticks` ticks that is possible, whatever it hits, in the anchors'
// order; at most `most` of them.
std::vector<std::vector<int>> possible_rows(Limits& c, std::int64_t ticks, std::size_t most) {
    struct Row {
        std::vector<int> moves;
        std::int64_t ticks;
        PlaceState at;
    };
    std::vector<Row> rows{{{}, 0, {c.all.start, 0}}};
    std::vector<std::vector<int>> out;
    for (std::size_t i = 0; i < rows.size() && out.size() < most; ++i)
        for (const int id : c.all.out_of[static_cast<std::size_t>(rows[i].at.place)]) {
            Row next = rows[i];
            next.moves.push_back(id);
            next.ticks += c.all.move(id).ticks;
            const std::optional<int> reached = anchor_after(c.all, c.all.move(id), next.at.reached);
            if (!reached || next.ticks > ticks || !c.solver.possible(next.moves, players_begin(c.all))) continue;
            next.at = {c.all.move(id).to, *reached};
            out.push_back(next.moves);
            rows.push_back(std::move(next));
        }
    return out;
}

TEST(BackwardLimitsTests, NothingArrivesFasterThanTheLimit) {
    Limits c(stairs());
    int checked = 0, close = 0;
    for (const std::vector<int>& row : possible_rows(c, 30, 400)) {
        const std::optional<ListEnd> end = c.solver.end_of(row, players_begin(c.all));
        const int place = c.all.move(row.back()).to;
        if (place == c.all.goal) continue;
        const double speed = std::hypot(end->speed[0], end->speed[1]);
        EXPECT_LE(speed, c.impossible.fastest(place) + 1e-9) << in_words(c.all, row);
        ++checked;
        close += speed > c.impossible.fastest(place) / 2;
    }
    EXPECT_GT(checked, 50);
    EXPECT_GT(close, 0);
    EXPECT_LT(c.impossible.fastest(face_place(c.all, "low")), kFastest);
}

// As fastest_arrivals, but every way to arrive is tried by itself. `most_alike`: the most ways to arrive on a place whose tick
// keeps the same.
std::vector<double> fastest_one_by_one(const PlaceMoves& all, std::size_t& most_alike) {
    constexpr int kDirections = 16;
    const double kPi = std::acos(-1.);
    std::vector<double> out(all.places.size(), kFastest);
    for (const Place& p : all.places)
        for (const Arrival& a : p.arrivals)
            most_alike = std::max(most_alike, static_cast<std::size_t>(std::count_if(p.arrivals.begin(), p.arrivals.end(), [&](const Arrival& b) { return a.keeps == b.keeps; })));
    for (int round = 0; round < 12; ++round) {
        std::vector<double> next(out.size(), -1.);
        next[static_cast<std::size_t>(all.start)] = all.player_speed;
        for (std::size_t i = 0; i < all.moves.size(); ++i) {
            const auto from = static_cast<std::size_t>(all.moves[i].from), to = static_cast<std::size_t>(all.moves[i].to);
            next[to] = std::max(next[to], 0.);
            for (const Arrival& arrival : all.places[from].arrivals)
                for (int d = 0; d < kDirections; ++d) {
                    ListProblem problem = list_problem(all, {static_cast<int>(i)}, arrival, out[from]);
                    TickProblem& p = problem.ticks;
                    p.pull.resize(p.radius.size());
                    double carry = 1.;
                    for (std::size_t t = p.radius.size(); t-- > 0;) {
                        carry *= p.friction[t];
                        p.pull[t] = {std::cos(2 * kPi * d / kDirections) * carry, std::sin(2 * kPi * d / kDirections) * carry};
                    }
                    const TickAnswer answer = solve_list(problem, arrival);
                    EXPECT_NE(TickVerdict::undecided, answer.verdict);
                    double gives = 0.;
                    for (std::size_t t = 0; t < answer.pushes.size(); ++t) gives += p.pull[t][0] * answer.pushes[t][0] + p.pull[t][1] * answer.pushes[t][1];
                    if (answer.verdict == TickVerdict::feasible) next[to] = std::max(next[to], gives);
                }
        }
        double change = 0.;
        for (std::size_t p = 0; p < out.size(); ++p) {
            if (next[p] < 0.) continue;
            const double most = std::min(out[p], next[p] / std::cos(kPi / kDirections) + 1e-6);
            change = std::max(change, out[p] - most);
            out[p] = most;
        }
        if (change < 1e-3) break;
    }
    return out;
}

TEST(BackwardLimitsTests, GroupedWaysToArriveGiveWhatEachGivesByItself) {
    // Two faces with half a block between them, split up by posts: many ways step up from one to the other.
    const Scene posts = course({{"start", {-2, 0, -3, 1, 1, 3}},
                                {"high", {1, 0, -3, 2, 1.5, 3}},
                                {"post1", {.5, 1, -1.5, 1.5, 4, -1.25}},
                                {"post2", {.5, 1, 1.25, 1.5, 4, 1.5}},
                                {"goal", {4, 0, -1, 5, 1, 1}}});
    for (const Scene& scene : {stairs(), posts}) {
        const PlaceMoves all = test::every_move(scene, {"start", "goal"});
        std::size_t alike = 0;
        const std::vector<double> each = fastest_one_by_one(all, alike), grouped = test::fastest(all);
        EXPECT_GT(alike, 3u);
        ASSERT_EQ(each.size(), grouped.size());
        for (std::size_t p = 0; p < each.size(); ++p) EXPECT_NEAR(each[p], grouped[p], 1e-5) << all.places[p].name();
        EXPECT_LT(*std::min_element(grouped.begin(), grouped.end()), kFastest - .1);  // not all at the cap
    }
}

TEST(BackwardLimitsTests, SpeedsSolvedBeforeMoreMovesWereListedStillHold) {
    // A course listed one place at a time, so places gain ways to arrive. What was solved before gives what solving all again does.
    const Scene scene = stairs();
    const PlaceMap map(scene, "start", "goal", nothing);
    MoveLister lister(scene, {"start", "goal"}, map, nothing);
    const PlaceMoves& all = lister.all();
    SolvedSpeeds solved;
    std::size_t spared = 0;
    for (std::size_t place = 0; place < all.places.size(); ++place) {
        lister.list(static_cast<int>(place));
        SolvedSpeeds none;
        const std::size_t before = solved.most.size();
        EXPECT_EQ(fastest_arrivals(all, {}, nothing, none), fastest_arrivals(all, {}, nothing, solved)) << place;
        spared += none.most.size() - (solved.most.size() - before);
    }
    EXPECT_GT(spared, 0u);
}

TEST(BackwardLimitsTests, NoEarliestTickIsLaterThanASolvedRoutes) {
    // With few rows and with many; the more rows, the later the ticks.
    for (const std::vector<std::string>& anchors : {std::vector<std::string>{"start", "goal"}, {"start", "high", "goal"}}) {
        Limits c(stairs(), anchors);
        const std::vector<std::vector<int>> rows = possible_rows(c, 40, 400);
        EarliestTicks earliest(c.all, c.solver, c.impossible, nothing);
        std::int64_t before = 0;
        for (const std::int64_t count : {1, 10, 100, 2000}) {
            earliest.make(count);
            for (const std::vector<int>& row : rows) {
                PlaceState at{c.all.start, 0};
                std::int64_t tick = 0;
                for (const int id : row) {
                    ASSERT_LE(earliest.at(at), tick) << count << ": " << in_words(c.all, row);
                    ASSERT_LE(earliest.begins(at, id), tick) << count << ": " << in_words(c.all, row);
                    at = {c.all.move(id).to, *anchor_after(c.all, c.all.move(id), at.reached)};
                    tick += c.all.move(id).ticks;
                }
                ASSERT_LE(earliest.at(at), tick) << count << ": " << in_words(c.all, row);
            }
            const std::int64_t goal = earliest.at({c.all.goal, static_cast<int>(anchors.size()) - 1});
            EXPECT_GE(goal, before);
            before = goal;
        }
        EXPECT_GT(before, 10);
    }
}

TEST(BackwardLimitsTests, ABigStartFaceHidesNothingBehindIt) {
    // There are far more rows about the start face than are made, but the ones made are aimed at the faces behind it: each
    // face's tick is the least of any possible row's.
    Limits c(course({{"start", {-10, 0, -10, 2, 1, 10}}, {"low", {5.5, 0, -1, 7, 1, 1}}, {"goal", {10, 0, -1, 12, 1, 1}}}));
    EarliestTicks earliest(c.all, c.solver, c.impossible, nothing);
    earliest.make(200);
    const PlaceState low{face_place(c.all, "low"), 0}, goal{c.all.goal, 1};
    std::int64_t own_ticks = kNever;
    for (const int id : moves_between(c.all, c.all.start, low.place)) own_ticks = std::min(own_ticks, c.all.move(id).ticks);
    EXPECT_GT(earliest.at(low), own_ticks);  // it takes a run-up
    std::int64_t first = kNever;
    for (const std::vector<int>& row : possible_rows(c, earliest.at(low), 100000)) {
        std::int64_t ticks = 0;
        for (const int id : row) ticks += c.all.move(id).ticks;
        if (c.all.move(row.back()).to == low.place) first = std::min(first, ticks);
    }
    EXPECT_EQ(first, earliest.at(low));
    // Rows are kept: once one ends on every face as soon as any can, there is nothing left to solve.
    const std::int64_t at_goal = earliest.at(goal), solved = earliest.solved();
    earliest.make(200);
    EXPECT_EQ(solved, earliest.solved());
    EXPECT_EQ(at_goal, earliest.at(goal));
}

MoveListPtr list_of(const std::vector<int>& moves) {
    MoveListPtr out = std::make_shared<const MoveList>();
    for (auto id = moves.rbegin(); id != moves.rend(); ++id) out = longer(*id, out, 0);
    return out;
}

TEST(BackwardLimitsTests, AReasonHoldsForEveryListThatBeginsAlike) {
    Limits c(stairs());
    EarliestTicks earliest(c.all, c.solver, c.impossible, nothing);
    earliest.make(200);
    Reasons reasons(c.all, earliest);
    const int low = face_place(c.all, "low"), run = test::run_tick(c.all, low);
    const int jump = moves_between(c.all, low, c.all.goal).at(0), other = moves_between(c.all, low, face_place(c.all, "high")).at(0);
    const PlaceState on_low{low, 0};
    const auto of = [&](const std::vector<int>& moves, std::int64_t tick = kNever - 1) {
        return moves.empty() ? reasons.of(on_low, -1, list_of({}).get(), tick) : reasons.of(on_low, moves[0], list_of({moves.begin() + 1, moves.end()}).get(), tick);
    };
    // Nothing is known but the earliest ticks, those of the place first.
    EXPECT_EQ(earliest.at(on_low), of({}).tick);
    EXPECT_EQ(std::max(earliest.at(on_low), earliest.begins(on_low, jump)), of({jump}).tick);
    // What needed two moves holds for what begins with both.
    reasons.add(on_low, list_of({run, jump, jump}).get(), {80, 2, false});
    EXPECT_EQ(80, of({run, jump}).tick);
    EXPECT_EQ(80, of({run, jump, other}).tick);
    EXPECT_EQ(2u, of({run, jump, other}).moves);
    EXPECT_LT(of({run}).tick, 80);
    EXPECT_LT(of({run, other}).tick, 80);
    EXPECT_LT(reasons.of({c.all.start, 0}, test::run_tick(c.all, c.all.start), list_of({jump}).get(), kNever - 1).tick, 80);
    // The fewest moves that say enough answer, though more say more. An earlier tick says nothing new.
    reasons.add(on_low, list_of({}).get(), {60, 0, false});
    EXPECT_EQ(60, of({run, jump}, 59).tick);
    EXPECT_EQ(0u, of({run, jump}, 59).moves);
    EXPECT_EQ(80, of({run, jump}, 60).tick);
    EXPECT_EQ(60, of({}).tick);
    reasons.add(on_low, list_of({}).get(), {50, 0, false});
    EXPECT_EQ(60, of({}).tick);
}

TEST(BackwardLimitsTests, AReasonIsCutWhenTheLimitRises) {
    // Within a limit of 40 a list may have failed only because a move past it was left out. A route that is on `low` by then and
    // makes 40 knew all its moves.
    Limits c(stairs());
    EarliestTicks earliest(c.all, c.solver, c.impossible, nothing);
    earliest.make(200);
    Reasons reasons(c.all, earliest);
    const int low = face_place(c.all, "low"), high = face_place(c.all, "high");
    const std::int64_t to_go = c.all.place(low).to_go;
    ASSERT_GT(to_go, 0);
    const auto of = [&](int place) { return reasons.of({place, 0}, -1, list_of({}).get(), kNever - 1); };
    const auto none = list_of({});
    reasons.add({low, 0}, none.get(), {kNever, 0, true});
    EXPECT_TRUE(of(low).later);
    reasons.limit_rose(40, false);
    EXPECT_EQ(41 - to_go, of(low).tick);
    // One that says no more than that stays, and what failed for good does until some place gains a way to arrive.
    reasons.limit_rose(60, false);
    EXPECT_EQ(41 - to_go, of(low).tick);
    reasons.add({high, 0}, none.get(), {kNever, 0, false});
    reasons.limit_rose(60, false);
    EXPECT_EQ(kNever, of(high).tick);
    EXPECT_FALSE(of(high).later);
    reasons.limit_rose(60, true);
    EXPECT_EQ(61 - c.all.place(high).to_go, of(high).tick);
}

TEST(BackwardLimitsTests, AnImpossibleRunIsLearnedFromTheWholeRowOnly) {
    // The last move alone may only say yes, so whatever is remembered is impossible as a row of its own, from the fastest
    // arrival there, and nothing shorter in it is.
    Limits c(course({{"start", {-1, 0, -1, 1, 1, 1}}, {"near", {4, 0, -1, 5, 1, 1}}, {"aside", {5, 0, 4, 6, 1, 6}}, {"goal", {9, 0, -1, 10, 1, 1}}}));
    EarliestTicks(c.all, c.solver, c.impossible, nothing).make(500);
    ASSERT_FALSE(c.impossible.runs().empty());
    for (const std::vector<int>& run : c.impossible.runs()) {
        const Begin begin{c.all.move(run.front()).from, c.impossible.fastest(c.all.move(run.front()).from)};
        EXPECT_FALSE(c.solver.possible(run, begin)) << in_words(c.all, run);
        if (run.size() > 1) EXPECT_TRUE(c.solver.possible({run.begin() + 1, run.end()}, {c.all.move(run[1]).from, c.impossible.fastest(c.all.move(run[1]).from)}));
    }
}

TEST(BackwardLimitsTests, APossibleEndingIsAskedAgainOnlyForASlowerStart) {
    // The far jump is possible at the fastest, and not from standing still.
    Limits c(stairs());
    const int low = face_place(c.all, "low"), jump = moves_between(c.all, low, c.all.goal).front();
    ASSERT_TRUE(c.solver.possible({jump}, {low, kFastest}));
    ASSERT_FALSE(c.solver.possible({jump}, {low, 0.}));
    FailingRuns known(c.all, c.solver);
    const auto solves = [&](double speed) {
        known.start_over(std::vector<double>(c.all.places.size(), speed), {});
        const std::int64_t before = c.solver.solves();
        known.learn_ending({jump});
        return c.solver.solves() - before;
    };
    EXPECT_GT(solves(kFastest - .01), 0);
    EXPECT_EQ(0, solves(kFastest - .01));
    EXPECT_EQ(0, solves(kFastest));
    EXPECT_TRUE(known.runs().empty());
    EXPECT_GT(solves(0.), 0);
    EXPECT_EQ((std::set<std::vector<int>>{{jump}}), known.runs());
}

TEST(BackwardLimitsTests, AListIsKnownImpossibleByTheRunItBeginsOrEndsWith) {
    Limits c(stairs());
    const int run = test::run_tick(c.all, c.all.start);
    // Standing still on the start face for one tick and then the far jump: not enough speed for the goal.
    FailingRuns known(c.all, c.solver);
    known.start_over(std::vector<double>(c.all.places.size(), 0.), {});
    const std::vector<int> jumps = moves_between(c.all, face_place(c.all, "low"), c.all.goal);
    ASSERT_FALSE(jumps.empty());
    const int jump = jumps.front(), before = moves_between(c.all, c.all.start, face_place(c.all, "low")).front();
    const Begin slow{face_place(c.all, "low"), 0.};
    ASSERT_FALSE(c.solver.possible({jump}, slow));
    const auto impossible = [&](const std::vector<int>& moves) { return !c.solver.possible(moves, slow); };
    EXPECT_EQ(1u, known.learn_beginning({jump, run}, impossible));
    EXPECT_EQ((std::set<std::vector<int>>{{jump}}), known.runs());
    const auto none = std::make_shared<const MoveList>();
    EXPECT_TRUE(known.begins_failing(jump, none.get()));
    EXPECT_TRUE(known.ends_failing(jump, longer(before, none, 0).get()));
    EXPECT_FALSE(known.begins_failing(before, none.get()));
    // A move ruled out is one too. Both are forgotten when their place gains a way to arrive, and only then.
    known.start_over({}, {before});
    known.learn_beginning({jump, run}, impossible);
    EXPECT_TRUE(known.begins_failing(before, none.get()));
    known.forget({face_place(c.all, "high")});
    EXPECT_TRUE(known.begins_failing(before, none.get()));
    known.forget({c.all.start});
    EXPECT_FALSE(known.begins_failing(before, none.get()));
}

TEST(BackwardLimitsTests, EveryKnownRunIsFoundAndNoOther) {
    // Against a look through all the runs, also once some are forgotten.
    // Nobody arrives anywhere with any speed, so many rows are impossible; some of up to four moves are learned.
    Limits c(stairs());
    FailingRuns known(c.all, c.solver);
    known.start_over(std::vector<double>(c.all.places.size(), 0.), {});
    std::vector<std::vector<int>> rows;
    for (std::size_t id = 0; id < c.all.moves.size(); ++id) rows.push_back({static_cast<int>(id)});
    for (std::size_t i = 0; i < rows.size() && rows[i].size() < 4; ++i) {
        const std::vector<int>& out = c.all.out_of[static_cast<std::size_t>(c.all.move(rows[i].back()).to)];
        for (std::size_t k = i % 7; k < out.size(); k += 7) {
            std::vector<int> row = rows[i];
            row.push_back(out[k]);
            rows.push_back(std::move(row));
        }
    }
    for (std::size_t i = 0; i < rows.size(); i += 5) {
        const Begin begin{c.all.move(rows[i].front()).from, 0.};
        if (c.solver.possible(rows[i], begin)) continue;
        if (i % 2) known.learn_beginning(rows[i], [&](const std::vector<int>& run) { return !c.solver.possible(run, begin); });
        else known.learn_ending(rows[i]);
    }
    const auto list = [](auto from, auto to) { return list_of({from, to}); };  // `from` is its last one put on
    const auto check = [&] {
        const auto& runs = known.runs();
        int found = 0;
        for (const std::vector<int>& row : rows) {
            std::size_t begins = 0, ends = 0;  // the shortest one's length
            for (auto k = static_cast<std::ptrdiff_t>(row.size()); k > 0; --k) {
                if (runs.count(std::vector<int>(row.begin(), row.begin() + k))) begins = static_cast<std::size_t>(k);
                if (runs.count(std::vector<int>(row.end() - k, row.end()))) ends = static_cast<std::size_t>(k);
            }
            EXPECT_EQ(begins, known.begins_failing(row.front(), list(row.begin() + 1, row.end()).get()));
            EXPECT_EQ(ends, known.ends_failing(row.back(), list(row.rbegin() + 1, row.rend()).get()));
            found += (begins > 0) + (ends > 0);
        }
        return found;
    };
    const auto long_ones = [&] { return std::count_if(known.runs().begin(), known.runs().end(), [](const std::vector<int>& run) { return run.size() > 1; }); };
    const int found = check();
    const auto before = known.runs().size();
    ASSERT_GT(long_ones(), 10);
    known.forget({c.all.start});
    EXPECT_LT(known.runs().size(), before);
    EXPECT_GT(long_ones(), 0);
    EXPECT_LT(check(), found);
}

TEST(BackwardLimitsTests, EveryRouteWithinTheLimitHasItsMovesListed) {
    // Moves are listed off the places a route within the limit may use, until there is no other: whatever row gets to the goal
    // in time, by the moves listed all at once, finds all of its own there. Few rows only list more. `far` and `off` are aside.
    const std::vector<std::pair<std::string, std::array<double, 6>>> blocks{
        {"start", {-2, 0, -2, 2, 1, 2}}, {"low", {4, 0, -2, 5, 1, 2}}, {"high", {5, 0, -2, 7, 1.5, 2}}, {"goal", {9, 0, -2, 11, 1.5, 2}},
        {"off", {-6, 0, -2, -4, 1, 2}}, {"far", {-10, 0, -2, -8, 1, 2}}};
    std::size_t fewest = 1000;
    int routes = 0;
    for (const std::vector<std::string>& anchors : {std::vector<std::string>{"start", "goal"}, {"start", "high", "goal"}})
        for (const std::int64_t rows : {3, 300}) {
            Limits whole(course(blocks), anchors);
            const std::vector<std::vector<int>> all_rows = possible_rows(whole, 34, 4000);
            const PlaceMap map(whole.scene, "start", "goal", nothing);
            MoveLister lister(whole.scene, anchors, map, nothing);
            const PlaceMoves& all = lister.all();
            ListSolver solver(whole.scene, all);
            FailingRuns impossible(all, solver);
            EarliestTicks earliest(all, solver, impossible, nothing);
            std::size_t before = 0;
            for (const std::int64_t limit : {20, 26, 34}) {
                earliest.limit(limit);
                for (bool more = true; more;) {
                    more = false;
                    earliest.make(rows);
                    for (int place = 0; place < static_cast<int>(all.places.size()); ++place) {
                        if (lister.listed(place) || earliest.at(place) >= kNever) continue;
                        const std::set<int> gained = lister.list(place);
                        impossible.forget(gained), earliest.listed(place), earliest.arrives_anew(gained);
                        more = true;
                    }
                }
                std::set<Launch> listed;
                for (int place = 0; place < static_cast<int>(all.places.size()); ++place)
                    if (lister.listed(place)) listed.insert(all.place(place).launch);
                EXPECT_GE(listed.size(), before);
                before = listed.size();
                fewest = std::min(fewest, before);
                for (const std::vector<int>& row : all_rows) {
                    std::int64_t ticks = 0;
                    for (const int id : row) ticks += whole.all.move(id).ticks;
                    if (whole.all.move(row.back()).to != whole.all.goal || ticks > limit) continue;
                    ++routes;
                    for (const int id : row)
                        ASSERT_TRUE(listed.count(whole.all.place(whole.all.move(id).from).launch)) << limit << ": " << in_words(whole.all, row);
                }
            }
        }
    EXPECT_GT(routes, 0);
    Limits whole(course(blocks));
    EXPECT_LT(fewest, whole.all.places.size());
}

TEST(BackwardLimitsTests, WhatCantBeOnARouteWithinTheLimitNeverComes) {
    Limits c(stairs());
    EarliestTicks earliest(c.all, c.solver, c.impossible, nothing);
    earliest.make(300);
    const std::int64_t goal = earliest.at(c.all.goal);
    ASSERT_LT(goal, kNever);
    const std::vector<bool> any = earliest.moves_within();
    earliest.limit(goal);
    earliest.make(300);
    EXPECT_EQ(goal, earliest.at(c.all.goal));
    const std::vector<bool> within = earliest.moves_within();
    EXPECT_LT(std::count(within.begin(), within.end(), true), std::count(any.begin(), any.end(), true));
    earliest.limit(goal - 1);
    earliest.make(300);
    EXPECT_EQ(kNever, earliest.at(c.all.goal));
    // It may come later, unless every move onto it is ruled out.
    EXPECT_TRUE(earliest.ever(c.all.goal));
    const std::vector<int>& onto = c.all.into[static_cast<std::size_t>(c.all.goal)];
    c.impossible.start_over({}, {onto.begin(), onto.end()});
    EXPECT_FALSE(earliest.ever(c.all.goal));
}

TEST(BackwardLimitsTests, AMoveFoundToHitAsARowComesToItLosesNoOtherRow) {
    // Some moves are found to hit only as a row comes to them. No tick is later than a row without them has it, and no such move
    // ever begins. When they are judged again and hit no more, no tick is later than any row has it.
    int came_back = 0;
    for (const std::vector<std::string>& anchors : {std::vector<std::string>{"start", "goal"}, {"start", "high", "goal"}}) {
        Limits c(stairs(), anchors);
        const std::vector<std::vector<int>> rows = possible_rows(c, 24, 3000);
        std::set<int> every_place;
        for (int place = 0; place < static_cast<int>(c.all.places.size()); ++place) every_place.insert(place);
        for (int part = 0; part < 4; ++part) {
            std::set<int> hits;
            for (int id = part; id < static_cast<int>(c.all.moves.size()); id += 4)
                if (!c.all.move(id).run) hits.insert(id);
            FailingRuns impossible(c.all, c.solver);
            EarliestTicks earliest(c.all, c.solver, impossible, nothing, [&](int move) { return hits.count(move) > 0; });
            const auto none_too_late = [&] {
                for (const std::vector<int>& row : rows) {
                    PlaceState at{c.all.start, 0};
                    std::int64_t tick = 0;
                    if (std::any_of(row.begin(), row.end(), [&](int id) { return hits.count(id) > 0; })) continue;
                    for (const int id : row) {
                        ASSERT_LE(earliest.begins(at, id), tick) << part << ": " << in_words(c.all, row);
                        at = {c.all.move(id).to, *anchor_after(c.all, c.all.move(id), at.reached)};
                        tick += c.all.move(id).ticks;
                    }
                    ASSERT_LE(earliest.at(at), tick) << part << ": " << in_words(c.all, row);
                }
            };
            earliest.make(300);
            none_too_late();
            std::vector<int> ruled_out;
            for (const int id : hits)
                if (impossible.known(id)) {
                    ruled_out.push_back(id);
                    for (int reached = 0; reached + 1 < static_cast<int>(anchors.size()); ++reached) EXPECT_EQ(kNever, earliest.begins({c.all.move(id).from, reached}, id));
                }
            hits.clear();
            impossible.forget(every_place);
            earliest.arrives_anew(every_place);
            earliest.make(600);
            none_too_late();
            for (const int id : ruled_out) came_back += earliest.begins({c.all.move(id).from, 0}, id) < kNever;
        }
    }
    EXPECT_GT(came_back, 0);
}

TEST(BackwardLimitsTests, OnlyMovesThatHitAloneAreLeftOut) {
    // A post across the whole way from `start` to `goal`; `aside` leads round it.
    Limits c(course({{"start", {-3, 0, -2, 2, 1, 2}}, {"post", {3, 0, -14, 3.5, 5, 5}}, {"aside", {2.5, 0, 5.5, 4.5, 1, 8}}, {"goal", {4.5, 0, -2, 7, 1, 2}}}));
    std::vector<int> every(c.all.moves.size());
    std::iota(every.begin(), every.end(), 0);
    const std::set<int> hits = test::hitting_alone(c.scene, c.all, every, c.solver);
    EXPECT_TRUE(hits.count(moves_between(c.all, c.all.start, c.all.goal).front()));
    for (const int id : c.all.out_of[static_cast<std::size_t>(c.all.start)])
        if (c.all.move(id).run) EXPECT_FALSE(hits.count(id));
    const std::vector<int> round = moves_between(c.all, face_place(c.all, "aside"), c.all.goal);
    EXPECT_TRUE(std::any_of(round.begin(), round.end(), [&](int id) { return !hits.count(id); }));
}

TEST(BackwardLimitsTests, AMoveIsTriedAloneOnceForEachWayToArrive) {
    // A post across the way, and a course asked for one place at a time: the ways to arrive on a place grow. What is asked again
    // is what was never tried, and the answers are those of a search that knows none.
    const Scene scene = course({{"start", {-3, 0, -2, 2, 1, 2}}, {"post", {3, 0, -14, 3.5, 5, 5}}, {"aside", {2.5, 0, 5.5, 4.5, 1, 8}}, {"goal", {4.5, 0, -2, 7, 1, 2}}});
    const PlaceMap map(scene, "start", "goal", nothing);
    MoveLister lister(scene, {"start", "goal"}, map, nothing);
    const PlaceMoves& all = lister.all();
    ListSolver solver(scene, all);
    TriedAlone tried;
    std::vector<int> every;
    int again = 0, spared = 0;
    for (std::size_t place = 0; place < all.places.size(); ++place) {
        lister.list(static_cast<int>(place));
        every.resize(all.moves.size());
        std::iota(every.begin(), every.end(), 0);
        int asked = 0, alone = 0;
        const std::set<int> hits = moves_that_hit_alone(scene, all, every, solver, [&] { ++asked; }, tried);
        EXPECT_EQ(test::hitting_alone(scene, all, every, solver, [&] { ++alone; }), hits) << place;
        EXPECT_LE(asked, alone);
        spared += alone - asked;
        moves_that_hit_alone(scene, all, every, solver, [&] { ++again; }, tried);
    }
    EXPECT_EQ(0, again);
    EXPECT_GT(spared, 0);
}

TEST(BackwardLimitsTests, AnUndecidedMoveIsNotTriedAgain) {
    // Its tries are for all of its ways together, and one undecided way keeps it.
    Limits c(stairs());
    const int id = c.all.out_of[static_cast<std::size_t>(c.all.start)].front();
    const std::vector<Arrival>& arrivals = c.all.place(c.all.start).arrivals;
    ASSERT_FALSE(arrivals.empty());
    TriedAlone tried;
    const int all = tried.tries_left(id);
    tried.add(id, arrivals.front(), Verdict::undecided, all);
    EXPECT_EQ(0, tried.tries_left(id));
    int asked = 0;
    EXPECT_TRUE(moves_that_hit_alone(c.scene, c.all, {id}, c.solver, [&] { ++asked; }, tried).empty());
    EXPECT_EQ(0, asked);
}

}  // namespace
}  // namespace pkc::backward
