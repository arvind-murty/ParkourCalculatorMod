#include "pkc/search/backward/search.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <functional>
#include <optional>
#include <set>
#include <sstream>
#include <string>
#include <tuple>
#include <utility>
#include <vector>

#include <gtest/gtest.h>

#include "pkc/numerics/disk.hpp"
#include "pkc/work.hpp"
#include "support/backward.hpp"

namespace pkc::backward {
namespace {

using test::course;
using test::stairs;

// Stands in for the full-strength solve: the relaxed one, so every clear route works.
NumericalResult relaxed(const Problem& problem) {
    RelaxedServices services;
    services.full = [](const Problem&, double, bool, const std::function<void(const Candidate&)>&) { return NumericalResult{}; };
    services.answer = [](const std::string&, const std::string&) -> const NumericalResult* { return nullptr; };
    services.remember = [](const std::string&, const std::string&, const NumericalResult&) {};
    return relaxed_dispatch(problem, INFINITY, false, DispatchMode::solve, {}, services);
}
BackwardServices services() { return {relaxed, [] {}, [] {}, {}}; }

// From `start` past a post that is too wide to jump round, over `aside` to `goal`.
Scene detour() {
    return course({{"start", {-3, 0, -2, 2, 1, 2}}, {"post", {3, 0, -12, 3.5, 5, 2.5}}, {"aside", {2.5, 0, 3.5, 4, 1, 6}}, {"goal", {4.5, 0, -2, 7, 1, 2}}});
}

BackwardResult search(const Scene& scene, const BackwardOptions& options = {}, const BackwardEvents& events = {},
                      const BackwardServices& with = services()) {
    return search_backward(scene, {"start", "goal"}, options, with, events);
}

TEST(BackwardSearchTests, TheFirstRouteThatWorksHasTheFewestTicks) {
    // Against every row of moves from the player's own start with fewer ticks: each one is impossible or always hits.
    int faster_that_hit = 0;
    for (const Scene& scene : {stairs(), detour()}) {
        const BackwardResult result = search(scene);
        ASSERT_TRUE(result.route);
        EXPECT_EQ(result.route->ticks, result.route->program.profile.duration);
        EXPECT_TRUE(result.open.empty());
        const PlaceMoves all = test::every_move(scene, {"start", "goal"});
        ListSolver solver(scene, all);
        struct Row {
            std::vector<int> moves;
            std::int64_t ticks;
            int at;
        };
        std::vector<Row> rows{{{}, 0, all.start}};
        for (std::size_t i = 0; i < rows.size(); ++i)
            for (const int id : all.out_of[static_cast<std::size_t>(rows[i].at)]) {
                Row next{rows[i].moves, rows[i].ticks + all.move(id).ticks, all.move(id).to};
                next.moves.push_back(id);
                if (next.ticks >= result.route->ticks || !solver.possible(next.moves, players_begin(all))) continue;
                if (next.at == all.goal) {
                    ++faster_that_hit;
                    EXPECT_EQ(Verdict::hits, repair_list(scene, all, solver, {next.moves, players_begin(all)}, [] {}).verdict) << in_words(all, next.moves);
                } else {
                    rows.push_back(std::move(next));
                }
            }
        EXPECT_GT(rows.size(), 10u);
    }
    EXPECT_GT(faster_that_hit, 0);  // the straight jumps past the post
}

TEST(BackwardSearchTests, EveryLimitOffGivesTheSameTicks) {
    for (const Scene& scene : {stairs(), detour()}) {
        const std::int64_t ticks = search(scene).route.value().ticks;
        const auto without = [&](bool BackwardOptions::*limit) {
            BackwardOptions options;
            options.*limit = false;
            return search(scene, options).route.value().ticks;
        };
        EXPECT_EQ(ticks, without(&BackwardOptions::drop_moves_that_hit_alone));
        EXPECT_EQ(ticks, without(&BackwardOptions::lower_arrivals));
        EXPECT_EQ(ticks, without(&BackwardOptions::learn_failing));
        EXPECT_EQ(ticks, without(&BackwardOptions::time_first_moves));
        EXPECT_EQ(ticks, without(&BackwardOptions::repair_lists));
        EXPECT_EQ(ticks, without(&BackwardOptions::meet_beginnings));
    }
}

// A move in full, as its number depends on when it was listed.
std::string in_full(const PlaceMoves& all, int id) {
    const PlaceMove& m = all.move(id);
    std::ostringstream out;
    out.precision(17);
    out << all.place(m.from).name() << " > " << all.place(m.to).name() << ": " << m.made->name << ' ' << m.ticks;
    for (std::size_t t = 0; t < static_cast<std::size_t>(m.ticks); ++t) out << (m.made->choice->profile.jump.at(t) ? 'J' : '-');
    for (const Limit& l : m.made->limits) out << ' ' << l.axis << ' ' << l.state << ' ' << l.low << ' ' << l.high;
    return out.str();
}

TEST(BackwardSearchTests, MeetingTheBeginningsLeavesNoRouteOut) {
    // Every whole route up to some total, with none accepted: the same ones, each once, as when lists are made longer all the
    // way back. With less to spare the cut goes later more slowly and has to go back.
    const Scene hops = course({{"start", {-2, 0, -1, 2, 1, 1}}, {"a", {4, 0, -1, 6, 1, 1}}, {"b", {8, 0, -1, 10, 1, 1}}, {"goal", {12, 0, -1, 14, 1, 1}}});
    int goes_back = 0, leaps = 0;
    for (const auto& [scene, anchors, last] : std::vector<std::tuple<Scene, std::vector<std::string>, std::int64_t>>{
             {stairs(), {"start", "goal"}, 31},
             {detour(), {"start", "goal"}, 27},
             {detour(), {"start", "aside", "goal"}, 31},
             {hops, {"start", "goal"}, 41},
             {hops, {"start", "a", "b", "goal"}, 41}}) {
        const auto routes = [&](bool meet, std::int64_t free) {
            BackwardOptions options;
            options.meet_beginnings = meet;
            options.free_solves = free;
            options.repair_lists = false;  // so no list is dropped for its hits
            std::vector<std::vector<int>> whole;
            std::int64_t total = 0, cut = 0;
            BackwardEvents events;
            events.chose_cut = [&](std::int64_t of, std::int64_t next) {
                goes_back += next < cut, leaps += next - cut > of - total && total > 0;
                total = of, cut = next;
            };
            events.judged = [&](PlaceState, std::int64_t of, std::int64_t ticks, const std::vector<int>& moves, const std::string& verdict, const RepairedList*) {
                total = std::max(total, of);
                if (verdict.rfind("whole", 0) == 0 && ticks <= last) whole.push_back(moves);
            };
            BackwardServices none_works = services();
            none_works.full_strength = [](const Problem&) { return NumericalResult{}; };
            none_works.check = [&] { if (total > last) throw Timeout(Termination::deadline, "far enough"); };
            const BackwardResult result = search_backward(scene, anchors, options, none_works, events);
            EXPECT_EQ(meet, result.counts.pairs > 0);
            std::set<std::vector<std::string>> out;
            for (const std::vector<int>& moves : whole) {
                std::vector<std::string> route;
                for (const int id : moves) route.push_back(in_full(result.moves, id));
                EXPECT_TRUE(out.insert(route).second) << in_words(result.moves, moves);
            }
            return out;
        };
        const std::set<std::vector<std::string>> all_the_way = routes(false, 0);
        EXPECT_GT(all_the_way.size(), 3u);
        for (const std::int64_t free : {0, 20, 200, 5000}) EXPECT_EQ(all_the_way, routes(true, free)) << anchors.size() << " anchors, " << free;
    }
    EXPECT_GT(goes_back, 0);
    EXPECT_GT(leaps, 0);
}

// A row of four jumps with a turn, a wall on the straight way and a wide step aside. Every route goes over `a` and `b`.
Scene hops() {
    return course({{"start", {-2, 0, -1, 2, 1, 1}}, {"a", {4, 0, -1, 6, 1, 1}}, {"b", {8, 0, 1, 10, 1, 3}}, {"post", {11, 0, -1, 11.5, 5, 2.4}},
                   {"c", {12, 0, 1, 14, 1, 5}}, {"goal", {16, 0, -1, 18, 1, 1}}});
}

// Solves to faces from the first total on, or not at all. With hardly any rows the earliest ticks are far too early, so there
// are many totals before one has a route.
BackwardOptions with_faces(bool on) {
    BackwardOptions options;
    options.solve_to_faces = on;
    options.before_faces = 0;
    options.first_rows = options.most_rows = 1;
    return options;
}

TEST(BackwardSearchTests, SolvingToFacesOnTheWayLosesNoRoute) {
    // The same ticks with them and without, whichever faces are anchors, and what is known of a face is what a search of its
    // own finds, or less where it was stopped.
    int reached = 0, stopped = 0;
    for (const auto& [scene, anchors] : std::vector<std::pair<Scene, std::vector<std::string>>>{{stairs(), {"start", "goal"}},
                                                                                                {detour(), {"start", "goal"}},
                                                                                                {hops(), {"start", "goal"}},
                                                                                                {hops(), {"start", "b", "goal"}},
                                                                                                {hops(), {"start", "a", "b", "c", "goal"}}}) {
        const BackwardResult without = search_backward(scene, anchors, with_faces(false), services());
        const BackwardResult with = search_backward(scene, anchors, with_faces(true), services());
        EXPECT_TRUE(without.faces.empty());
        ASSERT_TRUE(without.route && with.route);
        EXPECT_EQ(without.route->ticks, with.route->ticks);
        for (const SearchedFace& face : with.faces) {
            SCOPED_TRACE(face.face + " behind " + std::to_string(face.behind));
            Scene there = scene;
            there.goal_face = face.face;
            std::vector<std::string> up_to(anchors.begin(), anchors.begin() + face.behind + 1);
            up_to.push_back(face.face);
            const std::int64_t ticks = search_backward(there, up_to, with_faces(false), services()).route.value().ticks;
            if (face.reached) EXPECT_EQ(ticks, face.tick);
            else EXPECT_LE(face.tick, ticks);
            ++(face.reached ? reached : stopped);
        }
    }
    EXPECT_GT(reached, 0);
    EXPECT_GT(stopped, 0);
}

TEST(BackwardSearchTests, AFaceIsReachedByABlipOverIt) {
    // Past the wall there is so little of `low` left that the first ones to come down on it meet `high` and step up. Standing on
    // it takes a tick more, and is what a course that ends there asks for. The first whole routes fail, so that the search goes
    // on until it knows `low`.
    const Scene scene = course({{"start", {-1.5, 0, -1, 1, 1, 1}}, {"low", {3, .5, .25, 4.5, 1, .75}}, {"high", {4.5, .5, .25, 6, 1.5, .75}},
                                {"wall", {3.25, .5, -1, 3.5, 4.5, 1}}, {"goal", {9, 1, 2.25, 10, 2, 2.75}}});
    BackwardServices late = services();
    late.full_strength = [](const Problem& p) { return p.ticks > 30 && p.ticks < 37 ? NumericalResult{} : relaxed(p); };
    const BackwardResult result = search(scene, with_faces(true), {}, late);
    ASSERT_TRUE(result.route);
    EXPECT_EQ(37, result.route->ticks);
    const auto low = std::find_if(result.faces.begin(), result.faces.end(), [](const SearchedFace& f) { return f.face == "low#2"; });
    ASSERT_NE(result.faces.end(), low);
    EXPECT_TRUE(low->reached);
    Scene there = scene;
    there.goal_face = low->face;
    const BackwardResult stood = search_backward(there, {"start", low->face}, with_faces(false), services());
    ASSERT_TRUE(stood.route);
    EXPECT_EQ(low->tick + 1, stood.route->ticks);
}

TEST(BackwardSearchTests, AKnownRouteToAFaceIsOnlyTriedSooner) {
    // The way to `aside` is known to take 16 ticks. No whole route of up to 28 works, so each one has to come up: the same
    // ones, each once, as when none is tried behind a known way first.
    std::vector<std::set<std::vector<std::string>>> tried;
    for (const bool known : {false, true}) {
        BackwardOptions options = with_faces(true);
        options.known_routes_first = known;
        BackwardServices late = services();
        late.full_strength = [](const Problem& p) { return p.ticks > 20 && p.ticks < 29 ? NumericalResult{} : relaxed(p); };
        std::vector<std::vector<int>> whole;
        BackwardEvents events;
        events.judged = [&](PlaceState, std::int64_t, std::int64_t ticks, const std::vector<int>& moves, const std::string& verdict, const RepairedList*) {
            if (verdict.rfind("whole", 0) == 0 && ticks < 29) whole.push_back(moves);
        };
        const BackwardResult result = search(detour(), options, events, late);
        ASSERT_TRUE(result.route);
        EXPECT_EQ(29, result.route->ticks);
        tried.emplace_back();
        for (const std::vector<int>& moves : whole) {
            std::vector<std::string> route;
            for (const int id : moves) route.push_back(in_full(result.moves, id));
            EXPECT_TRUE(tried.back().insert(route).second) << in_words(result.moves, moves);
        }
    }
    EXPECT_GT(tried[0].size(), 3u);
    EXPECT_EQ(tried[0], tried[1]);
}

TEST(BackwardSearchTests, ARouteLikeAFailedOneIsNotSolvedAgain) {
    // With a little less than the game's push at full strength, routes of too few ticks fail. Those that open like one that
    // failed are left open without a solve of their own. The answer and the open routes are the same.
    const Scene scene = course({{"start", {-1.5, 0, -1, 1, 1, 1}}, {"p0", {4, .5, -2.75, 5.5, 1.5, -1.25}}, {"p1", {8.5, .5, -3.75, 10.5, 1.5, -2.25}},
                                {"p2", {13, 1, -2, 13.5, 2, -1}}, {"aside", {11.5, 1, .5, 13.5, 2, 1.5}}, {"goal", {16, .5, -2.5, 17.5, 1.5, -1.5}}});
    std::array<int, 2> solves{};
    std::array<BackwardResult, 2> results;
    for (const bool spare : {false, true}) {
        BackwardOptions options = with_faces(false);  // those get their work by the solves
        options.spare_like_failed = spare;
        BackwardServices weaker = services();
        weaker.full_strength = [&](Problem p) {
            ++solves[spare];
            for (double& push : p.magnitude) push *= .97;
            return relaxed(p);
        };
        results[spare] = search_backward(scene, {"start", "p0", "p1", "p2", "goal"}, options, weaker);
        ASSERT_TRUE(results[spare].route);
    }
    EXPECT_EQ(0, results[0].counts.routes_spared);
    EXPECT_GT(results[1].counts.routes_spared, 0);
    EXPECT_LT(solves[1], solves[0]);
    EXPECT_EQ(results[0].route->ticks, results[1].route->ticks);
    const auto open = [](const BackwardResult& result) {
        std::set<std::vector<int>> out;
        for (const OpenRoute& route : result.open) out.insert(route.moves);
        return out;
    };
    EXPECT_EQ(open(results[0]), open(results[1]));
}

TEST(BackwardSearchTests, ARouteThatGetsFartherAnotherWayRoundTheWallsIsSolved) {
    // Walls stand in the first and the third gap. The shortest route's opening gets farther than on the way round the wall
    // that its repair finds first. Taken as far as that way only, it was left out for one that had failed.
    const Scene scene = course({{"start", {-1.5, 0, -1, 1, 1, 1}}, {"p0", {3.5, 0, .75, 5, 1, 2.25}}, {"wall0", {2.25, 0, -.5, 2.5, 4, 2}}, {"p1", {7, 0, .75, 9, 1, 2.25}},
                                {"p2", {12, .5, -.25, 13.5, 1.5, 1.25}}, {"wall2", {10.75, .5, -1.5, 11, 4.5, .5}}, {"goal", {15.5, .5, -1, 16.5, 1.5, 0}}});
    BackwardServices weaker = services();
    weaker.full_strength = [](Problem p) {
        for (double& push : p.magnitude) push *= .97;
        return relaxed(p);
    };
    BackwardOptions options;
    options.before_faces = 0;
    const BackwardResult result = search_backward(scene, {"start", "p1", "p2", "goal"}, options, weaker);
    options.spare_like_failed = false;
    const BackwardResult all_solved = search_backward(scene, {"start", "p1", "p2", "goal"}, options, weaker);
    ASSERT_TRUE(result.route && all_solved.route);
    EXPECT_EQ(all_solved.route->ticks, result.route->ticks);
    for (const OpenRoute& left_out : result.open) EXPECT_NE(all_solved.route->moves, left_out.moves);
}

TEST(BackwardSearchTests, WhatAlwaysHitsIsRememberedForListsThatBeginAlike) {
    // Jumps into the post always hit, whatever comes behind them. Without a memory each list that begins so is repaired itself.
    std::array<int, 2> hits{};
    for (const bool learn : {false, true}) {
        BackwardOptions options;
        options.learn_failing = learn;
        options.drop_moves_that_hit_alone = false;
        std::vector<std::vector<int>> hit;
        BackwardEvents events;
        events.judged = [&](PlaceState, std::int64_t, std::int64_t, const std::vector<int>& moves, const std::string& verdict, const RepairedList*) {
            if (verdict != "hits") return;
            ++hits[learn];
            if (learn)
                for (const std::vector<int>& before : hit)
                    EXPECT_FALSE(before.size() <= moves.size() && std::equal(before.begin(), before.end(), moves.begin()));
            hit.push_back(moves);
        };
        EXPECT_EQ(search(detour()).route.value().ticks, search(detour(), options, events).route.value().ticks);
    }
    EXPECT_GT(hits[1], 0);
    EXPECT_LT(hits[1], hits[0]);
}

TEST(BackwardSearchTests, NoListIsJudgedAgainThatStaysOrWithoutANewWayToBeginIt) {
    // With hardly any rows at first the earliest ticks are far too early, so the search starts over with more on the way, and
    // it does for each greater limit. A list that stays, stays. One ruled out may only be judged again within a greater limit,
    // as more moves may bring a new or a faster way to begin it.
    BackwardOptions few;
    few.first_rows = 1;
    int more = 0, limits = 0, again = 0;
    std::set<std::pair<PlaceState, std::vector<int>>> stays, out, whole;
    BackwardEvents events;
    events.made_rows = [&](const EarliestTicks&, const FailingRuns&, std::int64_t rows) {
        if (rows > few.first_rows) ++more;
        else ++limits, again += static_cast<int>(out.size()), out.clear();
    };
    events.judged = [&](PlaceState state, std::int64_t, std::int64_t, const std::vector<int>& moves, const std::string& verdict, const RepairedList*) {
        const std::pair<PlaceState, std::vector<int>> list{state, moves};
        if (verdict.rfind("whole", 0) == 0) {
            EXPECT_TRUE(whole.insert(list).second);
            return;
        }
        EXPECT_FALSE(stays.count(list));
        EXPECT_TRUE((verdict == "clear" || verdict == "undecided" ? stays : out).insert(list).second);
    };
    const BackwardResult result = search(detour(), few, events);
    EXPECT_GT(more, 0);
    EXPECT_GT(limits, 1);
    EXPECT_GT(again, 0);
    EXPECT_EQ(search(detour()).route.value().ticks, result.route.value().ticks);
}

TEST(BackwardSearchTests, NoMoreRowsAreMadeOnceTheyDontMakeTheGoalLater) {
    // 16 rows already bring the goal as late as any number does. No route is good enough, so the lists go on for a while.
    BackwardOptions options;
    options.first_rows = 16;
    options.meet_beginnings = false;
    int lists = 0, more = 0;
    std::int64_t last = 0, before = 0;  // the goal's earliest tick with the last rows, and with those before
    BackwardEvents events;
    events.judged = [&](PlaceState, std::int64_t, std::int64_t, const std::vector<int>&, const std::string&, const RepairedList*) { ++lists; };
    events.made_rows = [&](const EarliestTicks& earliest, const FailingRuns&, std::int64_t rows) {
        more += rows > options.first_rows;
        if (rows > 4 * options.first_rows) EXPECT_GT(last, before) << rows;
        before = last, last = earliest.at(PlaceState{1, 1});  // the goal, right after the start
    };
    BackwardServices with = services();
    with.allowed = [](const Program&) { return false; };
    with.check = [&] {
        if (lists > 100) throw Timeout(Termination::deadline, "enough");
    };
    const BackwardResult result = search(detour(), options, events, with);
    EXPECT_EQ("goal", result.moves.place(1).launch.face);
    EXPECT_GT(more, 0);
}

TEST(BackwardSearchTests, NoMovesAreListedWhereNoRouteGoes) {
    // The way behind the start leads on and on, but it is out of the way of any route of so few ticks.
    std::vector<std::pair<std::string, std::array<double, 6>>> blocks{
        {"start", {-2, 0, -2, 2, 1, 2}}, {"low", {4, 0, -2, 5, 1, 2}}, {"high", {5, 0, -2, 7, 1.5, 2}}, {"goal", {9, 0, -2, 11, 1.5, 2}}};
    const std::int64_t ticks = search(course(blocks)).route.value().ticks;
    for (int i = 0; i < 4; ++i) blocks.push_back({"behind" + std::to_string(i), {-7. - 4 * i, 0, -2, -5. - 4 * i, 1, 2}});
    const Scene scene = course(blocks);
    const BackwardResult result = search(scene);
    EXPECT_EQ(ticks, result.route.value().ticks);
    const auto off = [&](const PlaceMoves& all, const std::string& face) {
        std::size_t moves = 0;
        for (std::size_t place = 0; place < all.places.size(); ++place)
            if (all.places[place].launch.face == face) moves += all.out_of[place].size();
        return moves;
    };
    EXPECT_GT(off(test::every_move(scene, {"start", "goal"}), "behind3"), 0u);
    EXPECT_EQ(0u, off(result.moves, "behind3"));
    EXPECT_GT(off(result.moves, "low"), 0u);
}

TEST(BackwardSearchTests, ARouteNotProvenDoesNotEndTheSearch) {
    // The full-strength solve is local, so its "no" is no proof: the route is reported and the search goes on.
    int asked = 0;
    BackwardServices first_fails = services();
    first_fails.full_strength = [&](const Problem& p) { return asked++ ? relaxed(p) : NumericalResult{}; };
    const BackwardResult result = search(stairs(), {}, {}, first_fails);
    ASSERT_TRUE(result.route);
    ASSERT_EQ(1u, result.open.size());
    EXPECT_FALSE(result.open.front().undecided);
    EXPECT_LE(result.open.front().ticks, result.route->ticks);
    EXPECT_NE(result.open.front().moves, result.route->moves);
}

TEST(BackwardSearchTests, AFullStrengthPathThatHitsIsRepairedOn) {
    // The solve at full strength can pass a wall on another line than the relaxed one. Here the first answer ignores the
    // repair's rows and hits the post: the loop goes on from it to a way that is clear.
    const Scene scene = course({{"start", {-3, 0, -2, 2, 1, 2}}, {"post", {3, 0, -.5, 3.5, 5, .5}}, {"goal", {4.5, 0, -2, 7, 1, 2}}});
    std::size_t own_rows = 0;
    int asked = 0;
    BackwardServices strays = services();
    strays.full_strength = [&](const Problem& p) {
        if (asked++) return relaxed(p);
        Problem without = p;
        without.walls.erase(std::remove_if(without.walls.begin(), without.walls.end(),
                                           [](const ConstraintRow& row) { return row.name && row.name->rfind("avoid", 0) == 0; }),
                            without.walls.end());
        own_rows = p.walls.size() - without.walls.size();
        return relaxed(without);
    };
    const BackwardResult result = search(scene, {}, {}, strays);
    ASSERT_GT(own_rows, 0u);  // the first clear way needed the repair
    ASSERT_TRUE(result.route);
    EXPECT_GT(asked, 1);
    for (const auto& q : result.route->candidate.positions)
        if (q[0] > 2.7 + 1e-3 && q[0] < 3.8 - 1e-3) EXPECT_GE(std::fabs(q[1]), .8 - 1e-3);
}

TEST(BackwardSearchTests, AWallInLineWithTheGoalsOwnSideIsPassed) {
    // The side of a wall on the way lines up with the side of a block the route lands on, so both are one face. The way past
    // goes round the wall alone: round the whole face nobody lands there. Both when the whole route is repaired as an
    // unfinished list and at full strength.
    const Scene over_the_step = course({{"start", {-1.5, 0, -1, 1, 1, 1}}, {"middle", {3, 0, 1.25, 3.5, 1, 2.75}}, {"wall", {4.75, -.5, 3, 5, 3.5, 4.5}},
                                        {"ceiling", {5, 3, 2, 5.5, 4, 6}}, {"low", {5.5, -.5, 3.5, 6, 0, 4.5}}, {"goal", {6, -.5, 3.5, 8, .5, 4.5}}});
    const Scene off_a_notch = course({{"start", {-1.5, 0, -1, 1, 1, 1}}, {"arm", {-1.5, 0, 1, -.5, 1, 3}}, {"aside", {3.1, -.5, -2, 4.1, .5, -1}},
                                      {"middle", {4.7, -1, -2.25, 6.2, 0, .25}}, {"middle_arm", {4.7, -1, .25, 5.7, 0, .75}}, {"goal", {6.8, -1.5, -1.25, 8.8, -.5, .25}}});
    const BackwardResult first = search(over_the_step), second = search_backward(off_a_notch, {"arm+start", "goal"}, {}, services());
    ASSERT_TRUE(first.route && second.route);
    EXPECT_EQ(29, first.route->ticks);
    EXPECT_EQ(25, second.route->ticks);
}

TEST(BackwardSearchTests, AGoalReachedByAStepIsStoodOn) {
    // The goal is a slab on `ledge`, and a post before its near end leaves a corner of it without floor. The shortest way up
    // from the ledge ends over that corner, and the replay alone doesn't mind.
    const Scene scene = course({{"start", {0, 0, -1, 1, 1, 0}}, {"ledge", {1, -1, -11, 2, 0, -5}}, {"goal", {1, 0, -11, 2, .5, -6}}, {"post", {1.375, 0, -5.625, 1.625, 1.5, -5.375}}}, {.5, -.5});
    const BackwardResult result = search(scene);
    ASSERT_TRUE(result.route);
    const std::array<double, 2>& end = result.route->candidate.positions.back();
    const Face& goal = scene_geometry(scene).block_top("goal");
    EXPECT_TRUE(std::any_of(goal.regions.begin(), goal.regions.end(), [&](const Rect& r) {
        return r[0] - 1e-6 <= end[0] && end[0] <= r[2] + 1e-6 && r[1] - 1e-6 <= end[1] && end[1] <= r[3] + 1e-6;
    })) << end[0] << ' ' << end[1];
}

TEST(BackwardSearchTests, NothingLeftIsNoRoute) {
    // Too far for any jump.
    const BackwardResult result = search(course({{"start", {-2, 0, -2, 2, 1, 2}}, {"goal", {20, 0, -2, 22, 1, 2}}}));
    EXPECT_FALSE(result.route);
    EXPECT_TRUE(result.open.empty());
    EXPECT_EQ(0, result.counts.taken);
    // In reach, but every way hits.
    const BackwardResult walled = search(course({{"start", {-3, 0, -2, 2, 1, 2}}, {"post", {3, 0, -14, 3.5, 5, 14}}, {"goal", {4.5, 0, -2, 7, 1, 2}}}));
    EXPECT_FALSE(walled.route);
    EXPECT_TRUE(walled.open.empty());
}

TEST(BackwardSearchTests, ItStopsWhenTheWorkIsUsedUp) {
    // Wherever the run's limit falls: while the moves are listed, in the rest of the setup, while a list is repaired or
    // between two of them. It gives back what it had.
    int asked = 0, listing = 0;
    const Scene scene = detour();
    CourseMoves moves(scene, "start");
    PlaceMap(moves, "goal", [&] { ++listing; });  // nothing is listed before it
    ASSERT_GT(listing, 1);
    BackwardServices counting = services();
    counting.check = counting.before_solve = [&] { ++asked; };
    const BackwardResult whole = search(detour(), {}, {}, counting);
    ASSERT_TRUE(whole.route);
    EXPECT_EQ(Termination::first_feasible, whole.ending.termination);
    std::int64_t judged = 0;
    for (const int most : {0, listing - 1, listing, asked / 4, asked / 2, asked - 1}) {
        SCOPED_TRACE(std::to_string(most) + " of " + std::to_string(asked));
        int left = most;
        BackwardServices limited = services();
        limited.check = limited.before_solve = [&] { if (!left--) throw Timeout(Termination::deadline, "a test's"); };
        const BackwardResult stopped = search(detour(), {}, {}, limited);
        EXPECT_FALSE(stopped.route);
        EXPECT_EQ(Termination::deadline, stopped.ending.termination);
        EXPECT_EQ("a test's", stopped.ending.message);
        EXPECT_LE(stopped.total, whole.route->ticks);
        EXPECT_GE(stopped.counts.taken, judged);
        EXPECT_EQ(most < listing, stopped.moves.places.empty());
        EXPECT_NO_THROW(to_value(stopped));  // its report
        judged = stopped.counts.taken;
    }
    EXPECT_GT(judged, 0);
}

TEST(BackwardSearchTests, SearchesToFacesShareTheRunsWork) {
    int asked = 0;
    BackwardServices counting = services();
    counting.check = counting.before_solve = [&] { ++asked; };
    const BackwardResult whole = search(detour(), with_faces(true), {}, counting);
    ASSERT_TRUE(whole.route);
    ASSERT_EQ(1u, whole.faces.size());
    int on_the_way = 0;  // stopped with a tick of the face known, but no route to it
    for (int part = 1; part < 40; ++part) {
        const int most = asked * part / 40;
        SCOPED_TRACE(std::to_string(most) + " of " + std::to_string(asked));
        int left = most;
        BackwardServices limited = services();
        limited.check = limited.before_solve = [&] {
            ASSERT_GE(left, 0) << "asked again after the end";
            if (!left--) throw Timeout(Termination::deadline, "a test's");
        };
        const BackwardResult stopped = search(detour(), with_faces(true), {}, limited);
        EXPECT_FALSE(stopped.route);
        EXPECT_EQ(Termination::deadline, stopped.ending.termination);
        for (const SearchedFace& face : stopped.faces) {
            EXPECT_LE(face.tick, whole.faces.front().tick);
            on_the_way += !face.reached;
        }
    }
    EXPECT_GT(on_the_way, 0);
}

TEST(BackwardSearchTests, ARouteTheCaseDoesNotAllowIsPassedOver) {
    // A case may name the inputs the first jump may come on (initialJumpInputs).
    const auto first_jump = [](const Program& program) {
        return std::find(program.profile.jump.begin(), program.profile.jump.end(), true) - program.profile.jump.begin();
    };
    const BackwardResult any = search(stairs());
    const auto fastest = first_jump(any.route.value().program);
    BackwardServices later = services();
    later.allowed = [&](const Program& program) { return first_jump(program) == fastest + 3; };
    const BackwardResult result = search(stairs(), {}, {}, later);
    ASSERT_TRUE(result.route);
    EXPECT_EQ(fastest + 3, first_jump(result.route->program));
    EXPECT_GE(result.route->ticks, any.route->ticks);
    EXPECT_GT(result.counts.routes_not_allowed, 0);
}

TEST(BackwardSearchTests, EveryListJudgedIsCountedOnItsPlace) {
    const BackwardResult result = search(detour());
    PlaceCounts sum;
    for (const PlaceCounts& c : result.by_place)
        sum.clear += c.clear, sum.impossible += c.impossible, sum.hits += c.hits, sum.undecided += c.undecided;
    EXPECT_EQ(result.counts.impossible + result.counts.known_impossible, sum.impossible);
    EXPECT_EQ(result.counts.hits, sum.hits);
    EXPECT_EQ(result.counts.undecided, sum.undecided);
    EXPECT_EQ(result.counts.taken, sum.clear + sum.impossible + sum.hits + sum.undecided);
    EXPECT_EQ(result.moves.places.size(), result.by_place.size());
    ASSERT_EQ(2u, result.earliest.size());
    EXPECT_LE(result.earliest.back(), result.route->ticks);
}

TEST(BackwardSearchTests, TwoRunsAreTheSame) {
    const auto run = [](const BackwardOptions& options) {
        std::vector<std::string> out;
        BackwardEvents events;
        events.judged = [&](PlaceState state, std::int64_t total, std::int64_t, const std::vector<int>& moves, const std::string& verdict, const RepairedList*) {
            std::string line = std::to_string(state.place) + " " + std::to_string(total) + " " + verdict;
            for (const int id : moves) line += " " + std::to_string(id);
            out.push_back(line);
        };
        const BackwardResult result = search(detour(), options, events);
        for (const SearchedFace& face : result.faces) out.push_back(face.face + " " + std::to_string(face.tick) + " " + std::to_string(face.solves));
        return out;
    };
    EXPECT_EQ(run({}), run({}));
    EXPECT_EQ(run(with_faces(true)), run(with_faces(true)));
}

}  // namespace
}  // namespace pkc::backward
