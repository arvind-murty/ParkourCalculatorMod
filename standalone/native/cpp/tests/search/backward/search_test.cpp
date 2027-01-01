#include "pkc/search/backward/search.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <functional>
#include <optional>
#include <set>
#include <sstream>
#include <stdexcept>
#include <string>
#include <tuple>
#include <utility>
#include <vector>

#include <gtest/gtest.h>

#include "pkc/numerics/disk.hpp"
#include "pkc/work.hpp"
#include "support/backward.hpp"
#include "support/backward_checks.hpp"

namespace pkc::backward {
namespace {

using test::course;
using test::stairs;

// Stands in for the full-strength solve: the relaxed one, so every clear route works.
const std::function<FullStrengthProof(const Problem&)> relaxed = test::weakened(1.);
BackwardServices services() { return {relaxed, [] {}, [] {}, {}}; }

// From `start` past a post that is too wide to jump round, over `aside` to `goal`.
Scene detour() {
    return course({{"start", {-3, 0, -2, 2, 1, 2}}, {"post", {3, 0, -12, 3.5, 5, 2.5}}, {"aside", {2.5, 0, 3.5, 4, 1, 6}}, {"goal", {4.5, 0, -2, 7, 1, 2}}});
}

// Three of them in a row, by turns on either side.
Scene detours() {
    return course({{"start", {-3, 0, -2, 2, 1, 2}}, {"post", {3, 0, -12, 3.5, 5, 2.5}}, {"aside", {2.5, 0, 3.5, 4, 1, 6}}, {"middle", {4.5, 0, -2, 7, 1, 2}},
                   {"post2", {8, 0, -2.5, 8.5, 5, 12}}, {"aside2", {7.5, 0, -6, 9, 1, -3.5}}, {"next", {9.5, 0, -2, 12, 1, 2}},
                   {"post3", {13, 0, -12, 13.5, 5, 2.5}}, {"aside3", {12.5, 0, 3.5, 14, 1, 6}}, {"goal", {14.5, 0, -2, 17, 1, 2}}});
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
        EXPECT_EQ(ticks, without(&BackwardOptions::remember_reasons));
        EXPECT_EQ(ticks, without(&BackwardOptions::time_first_moves));
        EXPECT_EQ(ticks, without(&BackwardOptions::repair_lists));
    }
}

// A move in full, as its number depends on when it was listed.
std::string in_full(const PlaceMoves& all, int id) {
    const PlaceMove& m = all.move(id);
    std::ostringstream out;
    out.precision(17);
    out << all.place(m.from).name() << " > " << all.place(m.to).name() << ": " << m.name << ' ' << m.ticks;
    for (std::size_t t = 0; t < static_cast<std::size_t>(m.ticks); ++t) out << (m.choice->profile.jump.at(t) ? 'J' : '-');
    for (const Limit& l : m.limits) out << ' ' << l.axis << ' ' << l.state << ' ' << l.low << ' ' << l.high;
    return out.str();
}

// Every whole route of at most `last` ticks that the search comes to, each once, when none that ends on the goal works.
std::set<std::vector<std::string>> all_routes(const Scene& scene, const std::vector<std::string>& anchors, const BackwardOptions& options, std::int64_t last,
                                              BackwardResult& result) {
    std::vector<std::vector<int>> whole;
    std::int64_t total = 0;
    BackwardEvents events;
    events.judged = [&](PlaceState, std::int64_t of, std::int64_t ticks, const std::vector<int>& moves, const std::string& verdict, const RepairedList*) {
        total = std::max(total, of);
        if (verdict.rfind("whole", 0) == 0 && ticks <= last) whole.push_back(moves);
    };
    const Rect goal = scene_geometry(scene).block_top("goal").regions.front();
    BackwardServices none_works = services();
    none_works.full_strength = [&](const Problem& p) {
        const FullStrengthProof out = relaxed(p);
        return out.path && out.path->positions.back()[0] > goal[0] - 1e-6 ? FullStrengthProof{} : out;
    };
    none_works.check = [&] { if (total > last) throw Timeout(Termination::deadline, "far enough"); };
    result = search_backward(scene, anchors, options, none_works, events);
    std::set<std::vector<std::string>> out;
    for (const std::vector<int>& moves : whole) {
        std::vector<std::string> route;
        for (const int id : moves) route.push_back(in_full(result.moves, id));
        EXPECT_TRUE(out.insert(route).second) << in_words(result.moves, moves);
    }
    return out;
}

TEST(BackwardSearchTests, NothingRememberedLeavesARouteOut) {
    // The same routes whether a reason holds for all lists that begin alike or only for the one it was found for, and with what
    // is learned on the way to faces.
    const Scene hops = course({{"start", {-2, 0, -1, 2, 1, 1}}, {"a", {4, 0, -1, 6, 1, 1}}, {"b", {8, 0, -1, 10, 1, 1}}, {"goal", {12, 0, -1, 14, 1, 1}}});
    std::array<std::int64_t, 2> judged{};
    int reached = 0;
    for (const auto& [scene, anchors, last] : std::vector<std::tuple<Scene, std::vector<std::string>, std::int64_t>>{
             {stairs(), {"start", "goal"}, 31},
             {detour(), {"start", "goal"}, 27},
             {detour(), {"start", "aside", "goal"}, 31},
             {hops, {"start", "goal"}, 41},
             {hops, {"start", "a", "b", "goal"}, 41}}) {
        BackwardOptions options;
        options.solve_to_faces = false;
        options.repair_lists = false;  // so no list is dropped for its hits
        std::set<std::vector<std::string>> routes;
        for (const bool remember : {false, true}) {
            options.remember_reasons = remember;
            BackwardResult result;
            const std::set<std::vector<std::string>> found = all_routes(scene, anchors, options, last, result);
            if (remember) EXPECT_EQ(routes, found) << anchors.size() << " anchors";
            routes = found;
            judged[remember] += result.counts.taken;
        }
        EXPECT_GT(routes.size(), 3u);
        if (last < 41) continue;  // a way to a face that hits a wall is out for the routes behind it too
        options.solve_to_faces = true;
        options.rows = 1;  // so there is more to learn
        for (const std::int64_t before : {0, 1, 2, 5, 20}) {
            options.before_faces = before;
            BackwardResult result;
            EXPECT_EQ(routes, all_routes(scene, anchors, options, last, result)) << anchors.size() << " anchors, after " << before;
            for (const SearchedFace& face : result.faces) reached += face.reached;
        }
    }
    EXPECT_LT(judged[1], judged[0]);
    EXPECT_GT(reached, 0);
}

// A row of four jumps with a turn, a wall on the straight way and a wide step aside. Every route goes over `a` and `b`.
Scene hops() {
    return course({{"start", {-2, 0, -1, 2, 1, 1}}, {"a", {4, 0, -1, 6, 1, 1}}, {"b", {8, 0, 1, 10, 1, 3}}, {"post", {11, 0, -1, 11.5, 5, 2.4}},
                   {"c", {12, 0, 1, 14, 1, 5}}, {"goal", {16, 0, -1, 18, 1, 1}}});
}

TEST(BackwardSearchTests, WhateverIsRememberedTheTicksStayTheSame) {
    // Hardly any rows make the earliest ticks far too early, so there are many totals and limits before one has a route, and much
    // is remembered from one to the next. Whichever faces are anchors.
    for (const auto& [scene, anchors] : std::vector<std::pair<Scene, std::vector<std::string>>>{{stairs(), {"start", "goal"}},
                                                                                                {detour(), {"start", "goal"}},
                                                                                                {hops(), {"start", "goal"}},
                                                                                                {hops(), {"start", "b", "goal"}},
                                                                                                {hops(), {"start", "a", "b", "c", "goal"}}}) {
        BackwardOptions few;
        few.rows = 1;
        const std::int64_t ticks = search_backward(scene, anchors, few, services()).route.value().ticks;
        EXPECT_EQ(ticks, search_backward(scene, anchors, {}, services()).route.value().ticks);
        few.remember_reasons = few.learn_failing = false;
        EXPECT_EQ(ticks, search_backward(scene, anchors, few, services()).route.value().ticks);
    }
}

// Solves to faces from the first total on, or not at all. With hardly any rows the earliest ticks are far too early, so there
// are many totals before one has a route.
BackwardOptions with_faces(bool on) {
    BackwardOptions options;
    options.solve_to_faces = on;
    options.before_faces = 0;
    options.rows = 1;
    return options;
}

TEST(BackwardSearchTests, SolvingToFacesOnTheWayLosesNoRoute) {
    // The same ticks with them and without, whichever faces are anchors, and what is known of a face is what a search that ends
    // there finds.
    int reached = 0;
    for (const auto& [scene, anchors] : std::vector<std::pair<Scene, std::vector<std::string>>>{{stairs(), {"start", "goal"}},
                                                                                                {detour(), {"start", "goal"}},
                                                                                                {hops(), {"start", "goal"}},
                                                                                                {hops(), {"start", "b", "goal"}},
                                                                                                {hops(), {"start", "a", "b", "c", "goal"}},
                                                                                                {detours(), {"start", "goal"}},
                                                                                                {detours(), {"start", "middle", "goal"}}}) {
        const BackwardResult without = search_backward(scene, anchors, with_faces(false), services());
        const BackwardResult with = search_backward(scene, anchors, with_faces(true), services());
        EXPECT_TRUE(without.faces.empty());
        ASSERT_TRUE(without.route && with.route);
        EXPECT_EQ(without.route->ticks, with.route->ticks);
        EXPECT_TRUE(with.open.empty());
        for (const SearchedFace& face : with.faces) {
            SCOPED_TRACE(face.face + " behind " + std::to_string(face.behind));
            Scene there = scene;
            there.goal_face = face.face;
            std::vector<std::string> up_to(anchors.begin(), anchors.begin() + face.behind + 1);
            up_to.push_back(face.face);
            const std::int64_t ticks = search_backward(there, up_to, with_faces(false), services()).route.value().ticks;
            if (face.reached) EXPECT_EQ(ticks, face.tick);
            else EXPECT_LE(face.tick, ticks);
            reached += face.reached;
        }
    }
    EXPECT_GT(reached, 0);
}

TEST(BackwardSearchTests, ASearchToAFaceSolvesToThoseInsideItsStretch) {
    // The first face is on every way to the later ones, so their searches ask for it too, and then need fewer lists of their own.
    std::array<std::map<std::string, std::int64_t>, 2> lists;
    std::array<std::int64_t, 2> ticks{};
    for (const bool inside : {false, true}) {
        BackwardOptions options = with_faces(true);
        options.before_faces = 10, options.solve_inside_faces = inside;
        const BackwardResult result = search_backward(detours(), {"start", "goal"}, options, services());
        ASSERT_TRUE(result.route);
        ticks[inside] = result.route->ticks;
        for (const SearchedFace& face : result.faces) lists[inside][face.face] = face.lists;
    }
    EXPECT_EQ(ticks[0], ticks[1]);
    EXPECT_GT(lists[1].at("aside"), lists[0].at("aside"));
    EXPECT_LT(lists[1].at("aside2"), lists[0].at("aside2"));
}

TEST(BackwardSearchTests, SolvingToFacesSharesTheRunsWork) {
    // Wherever the run's limit falls, also on the way to a face. What it had of the course is still there.
    int asked = 0;
    BackwardServices counting = services();
    counting.check = counting.before_solve = [&] { ++asked; };
    const BackwardResult whole = search(detour(), with_faces(true), {}, counting);
    ASSERT_TRUE(whole.route);
    ASSERT_EQ(1u, whole.faces.size());
    std::int64_t judged = 0;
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
        EXPECT_GE(stopped.counts.taken, judged);
        judged = stopped.counts.taken;
        for (const SearchedFace& face : stopped.faces) EXPECT_LE(face.tick, whole.faces.front().tick);
    }
    EXPECT_GT(judged, 0);
}

TEST(BackwardSearchTests, RoutesThatFailAtFullStrengthDontHideOneThatWorks) {
    // Walls stand in the first and the third gap, and with a little less than the game's push routes of the fewest ticks fail,
    // though one like them, whose opening gets farther another way round its wall, works.
    const Scene scene = course({{"start", {-1.5, 0, -1, 1, 1, 1}}, {"p0", {3.5, 0, .75, 5, 1, 2.25}}, {"wall0", {2.25, 0, -.5, 2.5, 4, 2}}, {"p1", {7, 0, .75, 9, 1, 2.25}},
                                {"p2", {12, .5, -.25, 13.5, 1.5, 1.25}}, {"wall2", {10.75, .5, -1.5, 11, 4.5, .5}}, {"goal", {15.5, .5, -1, 16.5, 1.5, 0}}});
    BackwardServices weaker = services();
    weaker.full_strength = test::weakened(.97);
    const BackwardResult result = search_backward(scene, {"start", "p1", "p2", "goal"}, {}, weaker);
    const BackwardResult plain = search_backward(scene, {"start", "p1", "p2", "goal"}, test::plain_search(), weaker);
    ASSERT_TRUE(result.route && plain.route);
    EXPECT_GT(result.counts.routes_impossible, 0);
    EXPECT_EQ(plain.route->ticks, result.route->ticks);

    // The moves they fail by are learned, and spare the routes that share them.
    weaker.pushes = test::weakened_pushes(.97);
    const BackwardResult learned = search_backward(scene, {"start", "p1", "p2", "goal"}, {}, weaker);
    ASSERT_TRUE(learned.route);
    EXPECT_EQ(plain.route->ticks, learned.route->ticks);
    EXPECT_LT(learned.counts.routes_impossible, result.counts.routes_impossible);
}

TEST(BackwardSearchTests, MovesImpossibleAtFullStrengthSpareTheOtherRoutesWithThem) {
    // With a little less than the game's push the jump over the wide gap needs more room to run up than `near` has, though the lists
    // pass. Many routes come to it, by other moves in front, and only the way over `aside` works.
    const Scene scene = course({{"start", {-3, 0, -1, 1, 1, 1}}, {"near", {3.5, 0, -1, 4.5, 1, 1}}, {"aside", {3.5, 0, 3, 8, 1, 4}},
                                {"far", {9.5, 0, -1, 10.5, 1, 1}}, {"goal", {12.5, 0, -1, 13.5, 1, 1}}});
    BackwardServices weaker = services();
    weaker.full_strength = test::weakened(.97), weaker.pushes = test::weakened_pushes(.97);
    std::array<BackwardResult, 2> results;
    std::array<std::vector<std::vector<int>>, 2> failed;  // whole routes
    for (const bool learn : {false, true}) {
        BackwardOptions options;
        options.learn_full_strength = learn;
        BackwardEvents events;
        events.judged = [&](PlaceState, std::int64_t, std::int64_t, const std::vector<int>& moves, const std::string& verdict, const RepairedList*) {
            if (verdict.rfind("whole", 0) == 0) failed[learn].push_back(moves);
        };
        results[learn] = search(scene, options, events, weaker);
        ASSERT_TRUE(results[learn].route);
    }
    EXPECT_EQ(results[0].route->ticks, results[1].route->ticks);
    EXPECT_EQ(0, results[0].counts.runs_at_full_strength);
    EXPECT_GT(results[1].counts.runs_at_full_strength, 0);
    EXPECT_LT(4 * results[1].counts.routes_impossible, results[0].counts.routes_impossible);
    // It asks about no route the other one doesn't.
    for (const std::vector<int>& moves : failed[1]) {
        const std::string words = in_words(results[1].moves, moves);
        EXPECT_TRUE(std::any_of(failed[0].begin(), failed[0].end(), [&](const auto& other) { return in_words(results[0].moves, other) == words; })) << words;
    }
}

// The game's own full strength.
BackwardServices at_full_strength() {
    BackwardServices out = services();
    out.full_strength = [](const Problem& p) { return prove_full_strength(p, [] {}); };
    out.pushes = [](const TickProblem& ticks, const std::vector<double>& full) { return prove_full_strength(ticks, full, [] {}); };
    return out;
}

TEST(BackwardSearchTests, AWeakerPressSavesTicksWhereAFullPushIsTooMuch) {
    // Up onto a block right beside the start, and up over one to a goal a little on: a sprint jump goes too far, so without weaker
    // keys the player runs up the other way first. Upstream's search takes 9 and 10 ticks too, by a wall hit. From small random scenes.
    struct Case {
        Scene scene;
        std::vector<std::string> faces;
        std::int64_t without, with;
    };
    const Scene beside = course({{"start", {0, -2, 0, 1, 1, 1}}, {"goal", {-1, -.5, 0, 0, 2.5, 1}}, {"other", {-1, -1, -4, 0, 2, -3}}, {"step", {0, 1.5, -1, 1, 2, 0}}},
                                {.32536951298168415, .48429899102778623}, {.19803891603646862, -.019575997392025535});
    const Scene over_one = course({{"start", {0, -2, 0, 1, 1, 1}}, {"up", {-1, -1, 0, 0, 2, 1}}, {"goal", {-1, 2, 2, 0, 2.5, 3}}, {"other", {3, 1.5, 2, 4, 2, 3}}},
                                  {.5389941351185723, .6977578832973552}, {.0004486216771275109, -.0018000268598831672});
    for (const Case& c : {Case{beside, {"start", "goal"}, 10, 9}, Case{over_one, {"start", "goal"}, 11, 10}}) {
        BackwardOptions options;
        options.weaker_presses = options.wall_hits = false;
        const BackwardResult without = search_backward(c.scene, c.faces, options, at_full_strength());
        ASSERT_TRUE(without.route);
        EXPECT_EQ(c.without, without.route->ticks);
        EXPECT_EQ(0, without.counts.runs_pressed);
        options.weaker_presses = true;
        for (const bool all_ticks : {false, true})
            for (const bool learn : {false, true})
                for (const bool wall_hits : {false, true}) {
                    options.press_short_ticks = !all_ticks, options.learn_full_strength = learn, options.wall_hits = wall_hits;
                    const BackwardResult with = search_backward(c.scene, c.faces, options, at_full_strength());
                    ASSERT_TRUE(with.route);
                    EXPECT_EQ(c.with, with.route->ticks) << all_ticks << learn << wall_hits;
                    EXPECT_TRUE(test::replays(c.scene, *with.route));
                    if (wall_hits) continue;
                    const std::vector<int>& moves = with.route->moves;
                    EXPECT_TRUE(std::any_of(moves.begin(), moves.end(), [&](int id) { return !with.moves.move(id).presses.empty(); }));
                }
    }
}

TEST(BackwardSearchTests, AWallHitSavesATickWhereNoPressDoes) {
    // The first jump goes too far, and no weaker keys make up for it: the player jumps against the side of `up` at once. The relaxed
    // solve passes the same moves without the hit, so only full strength tells. Upstream's search takes 27 ticks too. From a small
    // random scene.
    const Scene scene = course({{"start", {0, .5, 0, 1, 1, 1}}, {"up", {-1, 1.5, -1, 0, 2, 0}}, {"post", {-1, 0, 3, 0, 3, 4}}, {"goal", {-1, 3, 5, 0, 4, 6}}},
                               {.37895709083340556, .2097405621869166}, {.15415975626610223, -.03703329234935535});
    for (const bool wall_hits : {false, true})
        for (const bool presses : {false, true})
            for (const bool learn : {false, true}) {
                BackwardOptions options;
                options.wall_hits = wall_hits, options.weaker_presses = presses, options.learn_full_strength = learn;
                const BackwardResult result = search_backward(scene, {"start", "goal"}, options, at_full_strength());
                ASSERT_TRUE(result.route);
                EXPECT_EQ(wall_hits && presses ? 27 : 28, result.route->ticks) << wall_hits << presses << learn;
                EXPECT_TRUE(test::replays(scene, *result.route));
                EXPECT_EQ(wall_hits && presses, result.counts.full_hits > 0);
            }
    const BackwardResult by_default = search_backward(scene, {"start", "goal"}, {}, at_full_strength());  // both are on
    ASSERT_TRUE(by_default.route);
    EXPECT_EQ(27, by_default.route->ticks);
}

TEST(BackwardSearchTests, MovesThatFailWithAHitSayNothingOfThoseWithout) {
    // Full strength is stood in for by one that lets nobody hit a wall on their Z+ side with more than 13 ticks to come, so the search
    // learns moves with such a hit that are impossible from anywhere. Lists of the same moves without it go on, and one with it somewhere
    // behind its first move is dropped at once. When that was only seen on whole routes this took more than 10,000 solves.
    const auto forbidden = [](const TickProblem& ticks) {
        return std::any_of(ticks.stops.begin(), ticks.stops.end(),
                           [&](const TickProblem::Stop& s) { return s.axis == 1 && s.direction == 1 && static_cast<std::int64_t>(ticks.radius.size()) - s.tick > 13; });
    };
    int routes = 0, solves = 0;
    BackwardServices with = services();
    with.full_strength = [&](const Problem& problem) {
        const std::optional<DiskSpec> ticks = disk_spec(problem, {}, nullptr, true);
        if (!ticks || !forbidden(tick_problem(*ticks))) return relaxed(problem);
        ++routes;
        return FullStrengthProof{FullStrengthVerdict::impossible, std::nullopt};
    };
    with.pushes = [&](const TickProblem& ticks, const std::vector<double>& full) {
        return forbidden(ticks) ? FullStrengthPushes{FullStrengthVerdict::impossible, {}, {}} : test::weakened_pushes(1.)(ticks, full);
    };
    with.before_solve = [&] { ++solves; };
    const Scene scene = course({{"start", {0, 0, 0, 1, 1, 1}}, {"b1", {-3, 1.5, 2, -2, 2, 3}}, {"b2", {-2, 2, 6, -1, 3, 7}}, {"goal", {-2, 0, 3, -1, 3, 4}}, {"b4", {-1, 2, 4, 0, 3.5, 5}},
                                {"b5", {-2, 1, 1, -1, 3, 2}}, {"b6", {-1, 2, 3, 0, 5, 4}}, {"more", {-1, 1, -4, 0, 2, -3}}},
                               {.30000937329479926, .64625249627632742});
    const BackwardResult result = search(scene, {}, {}, with);
    ASSERT_TRUE(result.route);
    EXPECT_GT(routes, 0);
    EXPECT_GT(result.counts.runs_at_full_strength, 0);
    EXPECT_LT(solves, 5000);
    const BackwardResult unlearned = search(scene, test::plain_search(), {}, with);
    ASSERT_TRUE(unlearned.route);
    EXPECT_EQ(unlearned.route->ticks, result.route->ticks);
}

TEST(BackwardSearchTests, WithoutARouteTooStrongNothingIsPressed) {
    // Every route works at full strength or fails without it, so weaker keys change nothing, not even the work.
    BackwardOptions options;
    options.weaker_presses = options.wall_hits = false;
    const BackwardResult without = search_backward(stairs(), {"start", "goal"}, options, at_full_strength());
    options.weaker_presses = true;
    const BackwardResult with = search_backward(stairs(), {"start", "goal"}, options, at_full_strength());
    ASSERT_TRUE(without.route);
    ASSERT_TRUE(with.route);
    EXPECT_EQ(0, without.counts.routes_impossible);
    EXPECT_EQ(without.route->ticks, with.route->ticks);
    EXPECT_EQ(without.counts.taken, with.counts.taken);
    EXPECT_EQ(without.counts.solves, with.counts.solves);
    EXPECT_EQ(0, with.counts.runs_pressed);
}

TEST(BackwardSearchTests, WhatFailsIsRememberedForListsThatBeginAlike) {
    // Some lists are impossible and some always hit, whatever comes behind them. Without a memory each that begins so is judged
    // itself. A place may gain a way to arrive with the next limit, so what is remembered counts within one.
    const Scene scene = course({{"start", {-3, 0, -2, 2, 1, 2}}, {"post", {3, 0, -12, 3.5, 5, 2.5}}, {"aside", {2.5, 0, 3.5, 4, 1, 6}},
                                {"middle", {4.5, 0, -2, 7, 1, 2}}, {"goal", {9.5, 0, -2, 12, 1, 2}}});
    std::array<int, 2> failed{};
    int hits = 0;
    for (const bool learn : {false, true}) {
        BackwardOptions options;
        options.learn_failing = options.remember_reasons = learn;
        options.drop_moves_that_hit_alone = false;
        std::vector<std::vector<int>> known;
        BackwardEvents events;
        events.judged = [&](PlaceState, std::int64_t, std::int64_t, const std::vector<int>& moves, const std::string& verdict, const RepairedList*) {
            if (verdict.rfind("whole", 0) == 0) return;
            for (const std::vector<int>& before : known)
                EXPECT_FALSE(before.size() <= moves.size() && std::equal(before.begin(), before.end(), moves.begin()));
            if (verdict != "hits" && verdict != "impossible") return;
            ++failed[learn], hits += verdict == "hits";
            if (learn) known.push_back(moves);
        };
        events.set_up = [&](const EarliestTicks&, const FailingRuns&) { known.clear(); };
        EXPECT_EQ(search(scene).route.value().ticks, search(scene, options, events).route.value().ticks);
    }
    EXPECT_GT(hits, 0);
    EXPECT_GT(failed[1], 0);
    EXPECT_LT(failed[1], failed[0]);
}

TEST(BackwardSearchTests, NoListIsJudgedAgainThatStaysOrWithoutANewWayToBeginIt) {
    // With hardly any rows the earliest ticks are far too early, so the search goes through several limits. A list that stays,
    // stays. One ruled out may only be judged again within a greater limit, as more moves may bring a new or a faster way to
    // begin it.
    BackwardOptions few;
    few.rows = 1;
    int limits = 0, again = 0;
    std::set<std::vector<int>> stays, out, whole;
    BackwardEvents events;
    events.set_up = [&](const EarliestTicks&, const FailingRuns&) { ++limits, again += static_cast<int>(out.size()), out.clear(); };
    events.judged = [&](PlaceState, std::int64_t, std::int64_t, const std::vector<int>& moves, const std::string& verdict, const RepairedList*) {
        if (verdict.rfind("whole", 0) == 0) {
            EXPECT_TRUE(whole.insert(moves).second);
            return;
        }
        EXPECT_FALSE(stays.count(moves));
        EXPECT_TRUE((verdict == "clear" || verdict == "undecided" ? stays : out).insert(moves).second);
    };
    const BackwardResult result = search(detour(), few, events);
    EXPECT_GT(limits, 1);
    EXPECT_GT(again, 0);
    EXPECT_EQ(search(detour()).route.value().ticks, result.route.value().ticks);
}

TEST(BackwardSearchTests, WhatAlwaysHitIsAskedAgainOnceThePlayerArrivesFaster) {
    // From a standstill the jumps onto `middle` and right on to `next` always hit the first post. A greater limit leaves time to
    // run up, and then they get round it, as the route does. The second post makes the jump right after them hit then too, so the
    // search asks again which beginning does. An answer from before would rule out every list with these jumps.
    const Scene scene = course({{"start", {-1, 0, -1, 1, 1, 1}},
                                {"middle", {3, 0, -1, 4.5, 1, 1}},
                                {"post", {5, 0, -1.65, 5.25, 5, 1.65}},
                                {"next", {7.5, 0, -2, 8.5, 1, 2}},
                                {"second", {10, 0, -2.2, 10.25, 5, 2.2}},
                                {"goal", {11.5, 0, -2, 12.5, 1, 2}}});
    std::vector<double> speeds;  // the fastest arrival on `start`, by limit
    std::set<std::pair<std::size_t, std::vector<int>>> hits;
    BackwardEvents events;
    events.set_up = [&](const EarliestTicks&, const FailingRuns& failing) {
        speeds.push_back(failing.fastest(0));
        if (speeds.size() > 10) throw std::runtime_error("the route is lost: the limit rises for ever");
    };
    events.judged = [&](PlaceState, std::int64_t, std::int64_t, const std::vector<int>& moves, const std::string& verdict, const RepairedList*) {
        if (verdict == "hits") hits.insert({speeds.size(), moves});
    };
    const BackwardResult result = search(scene, {}, events);
    ASSERT_TRUE(result.route);
    ASSERT_EQ(0, result.moves.start);

    const std::vector<int>& route = result.route->moves;
    const auto onto = [&](const char* face) {
        return std::find_if(route.begin(), route.end(), [&](int id) { return result.moves.move(id).from != result.moves.move(id).to && result.moves.move(id).to == test::face_place(result.moves, face); });
    };
    const auto first = onto("middle");
    ASSERT_EQ(first + 1, onto("next"));  // the route has the two jumps in a row
    const std::vector<int> jumps(first, first + 2);
    ListSolver solver(scene, result.moves);
    const auto verdict = [&](double speed) {
        ListRepair list{jumps, {result.moves.start, speed}};
        list.unfinished = true;
        return repair_list(scene, result.moves, solver, list, [] {}).verdict;
    };
    EXPECT_EQ(Verdict::hits, verdict(speeds.front()));
    EXPECT_EQ(Verdict::clear, verdict(speeds.back()));

    std::set<std::size_t> asked;  // the limits at which a list that begins with them hit
    for (const auto& [limit, moves] : hits)
        if (moves.size() > 2 && std::equal(jumps.begin(), jumps.end(), moves.begin())) asked.insert(limit);
    EXPECT_GT(asked.size(), 1u);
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
    // The full-strength solve is local, so its "no" is no proof: the route is reported and the search goes on. One that was proven
    // impossible is settled, and only counted.
    for (const FullStrengthVerdict verdict : {FullStrengthVerdict::undecided, FullStrengthVerdict::impossible}) {
        int asked = 0;
        BackwardServices first_fails = services();
        first_fails.full_strength = [&](const Problem& p) { return asked++ ? relaxed(p) : FullStrengthProof{verdict, std::nullopt}; };
        const BackwardResult result = search(stairs(), {}, {}, first_fails);
        ASSERT_TRUE(result.route);
        const bool proven = verdict == FullStrengthVerdict::impossible;
        EXPECT_EQ(proven, result.counts.routes_impossible);
        ASSERT_EQ(proven ? 0u : 1u, result.open.size());
        if (proven) continue;
        EXPECT_FALSE(result.open.front().undecided);
        EXPECT_LE(result.open.front().ticks, result.route->ticks);
        EXPECT_NE(result.open.front().moves, result.route->moves);
    }
}

TEST(BackwardSearchTests, ARouteStaysOpenUnlessEveryWayPastItsWallsIsRuledOut) {
    // A post in front of the goal has a way past it on either side. Only one of the first route's is proven impossible.
    const Scene scene = course({{"start", {-3, 0, -2, 2, 1, 2}}, {"post", {3, 0, -.5, 3.5, 5, .5}}, {"goal", {4.5, 0, -2, 7, 1, 2}}});
    for (const bool all : {false, true}) {
        int asked = 0;
        std::vector<int> first;  // the solves asked for the first route
        BackwardServices none_works = services();
        none_works.full_strength = [&](const Problem&) {
            return FullStrengthProof{all || !asked++ ? FullStrengthVerdict::impossible : FullStrengthVerdict::undecided, std::nullopt};
        };
        BackwardEvents events;
        events.judged = [&](PlaceState, std::int64_t, std::int64_t, const std::vector<int>&, const std::string& verdict, const RepairedList*) {
            if (verdict.rfind("whole", 0) == 0) first.push_back(asked);
        };
        none_works.check = [&] { if (!first.empty()) throw Timeout(Termination::deadline, "one is enough"); };
        const BackwardResult result = search(scene, {}, events, none_works);
        ASSERT_EQ(1u, first.size());
        if (!all) EXPECT_GT(first.front(), 1);  // more ways than one
        EXPECT_EQ(all, result.counts.routes_impossible);
        EXPECT_EQ(all ? 0u : 1u, result.open.size());
    }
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

TEST(BackwardSearchTests, AGrindGetsUnderACeilingBehindAGap) {
    // A tunnel .1 higher than the player, whose floor and ceiling begin .75 or more past the floor in front of it. The jump starts past
    // the edge, where the tick before it ended, and its own tick ends under the ceiling. Nothing but a grind gets in.
    for (const double away : {.75, .875})
        for (const bool turned : {false, true}) {
            const double in = .6 + away;
            std::vector<std::pair<std::string, std::array<double, 6>>> blocks{{"start", {-8, 0, 0, 0, 1, 1}}, {"goal", {in, 0, 0, in + 3, 1, 1}}, {"roof", {in, 2.9, 0, in + 3, 4, 1}}};
            if (turned)
                for (auto& [name, b] : blocks) b = {b[2], b[1], -b[3], b[5], b[4], -b[0]};
            const Scene scene = turned ? course(blocks, {.5, 4.}) : course(blocks, {-4., .5});
            const BackwardResult result = search(scene);
            ASSERT_TRUE(result.route) << away << turned;
            EXPECT_EQ("grind", result.moves.move(result.route->moves.back()).name) << away << turned;
            EXPECT_TRUE(test::replays(scene, *result.route)) << away << turned;
        }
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
    PlaceMap(scene, "start", "goal", [&] { ++listing; });  // nothing is listed before it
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
    EXPECT_EQ(result.counts.impossible, sum.impossible);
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
        for (const SearchedFace& face : result.faces) out.push_back(face.face + " " + std::to_string(face.tick) + " " + std::to_string(face.lists));
        return out;
    };
    EXPECT_EQ(run({}), run({}));
    EXPECT_EQ(run(with_faces(true)), run(with_faces(true)));
}

}  // namespace
}  // namespace pkc::backward
