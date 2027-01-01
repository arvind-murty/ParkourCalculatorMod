#include "pkc/search/backward/list.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <optional>
#include <string>
#include <vector>

#include <gtest/gtest.h>

#include "pkc/numerics/disk.hpp"
#include "support/backward.hpp"

namespace pkc::backward {
namespace {

using test::course;
using test::face_place;
using test::moves_between;
using test::stairs;

TEST(BackwardListTests, SoIsARowWithWeakerKeys) {
    // Each press on each tick on the ground of each move, and S+A on the first tick of the move behind it as well: the solver's own
    // pushes, in both moves.
    const Scene scene = stairs();
    const PlaceMap map(scene, "start", "goal", [] {});
    MoveLister lister(scene, {"start", "goal"}, map, [] {});
    const PlaceMoves& all = lister.all();
    for (std::size_t place = 0; place < all.places.size(); ++place) lister.list(static_cast<int>(place));
    const ListSolver solver(scene, all);
    int jumps = 0, runs = 0, weaker_air = 0;
    const std::size_t moves = all.moves.size();
    for (std::size_t first = 0; first < moves; ++first)
        for (std::int64_t t = 0; t < all.moves[first].ticks; ++t) {
            const std::vector<bool> grounded = all.moves[first].choice->profile.grounded, jump = all.moves[first].choice->profile.jump;
            const auto at_tick = static_cast<std::size_t>(t);
            if (!grounded[at_tick]) continue;
            for (const WeakerPress press : {WeakerPress::strafe_jump, WeakerPress::no_sprint}) {
                if (press == WeakerPress::strafe_jump && !jump[at_tick]) continue;
                std::vector<int> row{lister.with_press(static_cast<int>(first), {t, press})};
                EXPECT_EQ(row.front(), lister.with_press(static_cast<int>(first), {t, press}));  // made once
                const std::vector<int>& next = all.out_of[static_cast<std::size_t>(all.move(row.front()).to)];
                if (!next.empty()) row.push_back(lister.with_press(next[first % next.size()], {0, WeakerPress::no_sprint}));
                const Arrival& arrival = all.place(all.move(row.front()).from).arrivals.front();
                Path at;
                at.stood = {(arrival.stood[0] + arrival.stood[2]) / 2, (arrival.stood[1] + arrival.stood[3]) / 2};
                at.positions = {at.stood};
                const std::optional<ListProgram> program = solver.program(row, arrival, at);
                ASSERT_TRUE(program) << in_words(all, row);
                const std::vector<double>& theirs = program->problem.magnitude;
                const ListProblem ours = list_problem(all, row, arrival, .4), plain = list_problem(all, {static_cast<int>(first)}, arrival, .4);
                const auto lead = static_cast<std::size_t>(arrival.lead()), skip = 2 - lead;
                ASSERT_EQ(theirs.size() + skip, ours.ticks.radius.size());
                for (std::size_t s = lead; s < theirs.size(); ++s)
                    EXPECT_NEAR(theirs[s] + kDiskAllowance, ours.ticks.radius[s + skip], 1e-15) << in_words(all, row) << ", tick " << s - lead;
                EXPECT_LT(ours.ticks.radius[2 + at_tick], plain.ticks.radius[2 + at_tick] - .02);
                (jump[at_tick] ? jumps : runs)++;
                if (press == WeakerPress::no_sprint && t + 1 < all.moves[first].ticks && !grounded[at_tick + 1]) {
                    EXPECT_LT(ours.ticks.radius[3 + at_tick], plain.ticks.radius[3 + at_tick] - .005);
                    ++weaker_air;
                }
            }
        }
    EXPECT_GT(jumps, 10);
    EXPECT_GT(runs, 0);
    EXPECT_GT(weaker_air, 10);
}

TEST(BackwardListTests, ARowOfMovesIsTheSolversOwnProblem) {
    // A list is glued from moves made once per place: its pushes, frictions and limits are those of the solver's problem for
    // the same moves as one program.
    const Scene scene = stairs();
    const PlaceMoves all = test::every_move(scene, {"start", "goal"});
    ListSolver solver(scene, all);
    int compared = 0;
    for (std::size_t first = 0; first < all.moves.size(); ++first)
        for (int k = 0; k < 3; ++k) {
            std::vector<int> moves{static_cast<int>(first)};
            while (moves.size() < 5) {
                const std::vector<int>& next = all.out_of[static_cast<std::size_t>(all.move(moves.back()).to)];
                if (next.empty()) break;
                moves.push_back(next[(static_cast<std::size_t>(moves.back()) * 7 + moves.size() * 13 + static_cast<std::size_t>(k) * 31) % next.size()]);
            }
            const std::vector<Arrival>& arrivals = all.place(all.moves[first].from).arrivals;
            const Arrival& arrival = arrivals[(first + static_cast<std::size_t>(k)) % arrivals.size()];
            Path at;
            at.stood = {(arrival.stood[0] + arrival.stood[2]) / 2, (arrival.stood[1] + arrival.stood[3]) / 2};
            at.positions = {at.stood};
            const std::optional<ListProgram> program = solver.program(moves, arrival, at);
            ASSERT_TRUE(program) << in_words(all, moves);
            const std::optional<DiskSpec> spec = disk_spec(program->problem, {}, nullptr, false);
            ASSERT_TRUE(spec);
            const TickProblem theirs = tick_problem(*spec);
            const ListProblem ours = list_problem(all, moves, arrival, .4);
            // Two made-up ticks in front of ours; the arrival's own is in their program, with its real push.
            const auto lead = static_cast<std::size_t>(arrival.lead()), skip = 2 - lead;
            ASSERT_EQ(theirs.radius.size() + skip, ours.ticks.radius.size()) << in_words(all, moves);
            for (std::size_t t = 0; t < theirs.radius.size(); ++t) {
                if (t >= lead) EXPECT_EQ(theirs.radius[t], ours.ticks.radius[t + skip]);
                EXPECT_EQ(theirs.friction[t], ours.ticks.friction[t + skip]);
            }
            const auto same = [](double a, double b) { return a == b || std::fabs(a - b) < 1e-9; };
            for (std::size_t a = 0; a < 2; ++a)
                for (std::size_t s = 1; s < theirs.low[a].size(); ++s) {
                    EXPECT_TRUE(same(theirs.low[a][s] + spec->position[a], ours.ticks.low[a][s + skip] + ours.origin[a])) << in_words(all, moves);
                    EXPECT_TRUE(same(theirs.high[a][s] + spec->position[a], ours.ticks.high[a][s + skip] + ours.origin[a])) << in_words(all, moves);
                }
            ++compared;
        }
    EXPECT_GT(compared, 100);
}

TEST(BackwardListTests, NoMoveGetsPastTheSpeedLimits) {
    // Every push of a move as strong as it gets and straight ahead, from the fastest arrival: no tick moves farther than its
    // limit and what is left is no faster arrival, so no row of moves gets past them either.
    const PlaceMoves all = test::every_move(stairs(), {"start", "goal"});
    double closest = 0;
    for (const PlaceMove& m : all.moves) {
        double speed = kFastest;
        for (std::size_t t = 0; t < m.pushes.size(); ++t) {
            const double moved = speed + m.pushes[t];
            if (t || !m.choice->profile.jump.at(0)) EXPECT_LE(moved, t ? kMostInAir : kMostOnGround) << m.name << ' ' << t;
            speed = moved * m.frictions[t];
        }
        EXPECT_LE(speed, kFastest) << m.name;
        closest = std::max(closest, speed);
    }
    EXPECT_GT(closest, kFastest - 1e-3);  // a jump of two ticks gets there
}

TEST(BackwardListTests, AJumpIsListedAsFarAsAPlayerGets) {
    // The goal farther and farther away: the jump onto it stays listed until after the last distance a player can jump from
    // anywhere on the start, and not much longer.
    double farthest = 0, listed = 0;
    for (double gap = 3.5; gap < 5.5; gap += .02) {
        const Scene scene = course({{"start", {-2, 0, -2, 2, 1, 2}}, {"goal", {2 + gap, 0, -2, 4 + gap, 1, 2}}});
        const PlaceMoves all = test::every_move(scene, {"start", "goal"});
        ListSolver solver(scene, all);
        for (const int id : moves_between(all, all.start, all.goal)) {
            if (all.move(id).name != "jump") continue;
            EXPECT_DOUBLE_EQ(listed ? listed + .02 : 3.5, gap);
            listed = gap;
            if (solver.possible({id}, {all.start, kFastest})) farthest = gap;
        }
    }
    EXPECT_GT(farthest, 3.5);
    EXPECT_GT(listed, farthest);
    EXPECT_LT(listed, farthest + .1);
}

TEST(BackwardListTests, AnArrivalsTickMovesNoFartherThanAPlayerCan) {
    // A run tick leaves less than an air tick, whatever speed the place allows. The player's own start stays what it is.
    const PlaceMoves all = test::every_move(stairs(), {"start", "goal"});
    int ground = 0, air = 0;
    for (const Place& p : all.places)
        for (const Arrival& a : p.arrivals) {
            const bool runs = a.keeps < .9;
            EXPECT_DOUBLE_EQ(runs ? kMostOnGround : std::min(kMostInAir, kFastest / a.keeps), list_problem(all, {}, a, kFastest).ticks.radius[1]);
            EXPECT_DOUBLE_EQ(.1 / a.keeps, list_problem(all, {}, a, .1).ticks.radius[1]);
            ++(runs ? ground : air);
        }
    EXPECT_GT(ground, 0);
    EXPECT_GT(air, 0);
    EXPECT_DOUBLE_EQ(.35 / all.player_start.keeps, most_moved(all.player_start, .35));
}

TEST(BackwardListTests, AMoveOnlyALandingCanStartIsPossible) {
    // No run tick ends on a pretend face, so a list from one begins behind the blip that got there, or it never would.
    const Scene scene = stairs();
    const PlaceMoves all = test::every_move(scene, {"start", "goal"});
    ListSolver solver(scene, all);
    int possible = 0;
    for (std::size_t i = 0; i < all.places.size(); ++i) {
        if (!all.places[i].pretend()) continue;
        EXPECT_FALSE(all.places[i].arrivals.front().run);
        for (const int id : all.out_of[i]) {
            bool any = false;
            for (const Arrival& a : all.places[i].arrivals) any = any || solver.solve({id}, a, .3).has_value();
            EXPECT_EQ(any, solver.possible({id}, {static_cast<int>(i), .3}));
            possible += any;
        }
    }
    EXPECT_GT(possible, 0);
}

TEST(BackwardListTests, ThePlayersStartLeavesTheSolverItsRoom) {
    // Many run ticks from one exact place and speed: given as limits instead of a start, the solver gave up on such rows.
    const Scene scene = course({{"start", {-3, 0, -2, 1, 1, 2}}, {"goal", {2, 0, -2, 4, 1, 2}}});
    const PlaceMoves all = test::every_move(scene, {"start", "goal"});
    ListSolver solver(scene, all);
    const int run = test::run_tick(all, all.start), jump = moves_between(all, all.start, all.goal).front();
    for (const std::size_t ticks : {0u, 1u, 12u, 24u, 40u}) {
        std::vector<int> moves(ticks, run);
        moves.push_back(jump);
        const std::optional<Path> path = solver.solve(moves, all.player_start, players_begin(all).speed);
        ASSERT_TRUE(path) << ticks;
        EXPECT_NEAR(0., path->positions.front()[0], 1e-9);
        EXPECT_NEAR(0., path->positions.front()[1], 1e-9);
        EXPECT_EQ(static_cast<std::int64_t>(ticks) + all.move(jump).ticks + 1, static_cast<std::int64_t>(path->positions.size()));
    }
}

TEST(BackwardListTests, TheStartsSpeedCounts) {
    // How far a jump from the player's own place gets, still and at .2 blocks a tick toward the goal.
    const auto farthest = [](double speed) {
        double out = 0;
        for (double edge = 1.; edge < 7.; edge += .1) {
            const Scene scene = course({{"start", {-2, 0, -2, .1, 1, 2}}, {"goal", {edge, 0, -2, edge + 1, 1, 2}}}, {0., 0.}, {speed, 0.});
            const PlaceMoves all = test::every_move(scene, {"start", "goal"});
            ListSolver solver(scene, all);
            for (const int jump : moves_between(all, all.start, all.goal))
                if (solver.possible({jump}, players_begin(all))) out = edge;
        }
        return out;
    };
    const double still = farthest(0.), moving = farthest(.2);
    EXPECT_GT(still, 1.);
    EXPECT_GT(moving, still + .5);
}

TEST(BackwardListTests, OneMoreMoveAgreesWithTheWholeRow) {
    // A yes from the end of the shorter row is a yes for the longer one; a no says nothing.
    const Scene scene = stairs();
    const PlaceMoves all = test::every_move(scene, {"start", "goal"});
    ListSolver solver(scene, all);
    int yes = 0;
    for (const int first : all.out_of[static_cast<std::size_t>(all.start)]) {
        const std::optional<ListEnd> end = solver.end_of({first}, players_begin(all));
        if (!end) continue;
        for (const int second : all.out_of[static_cast<std::size_t>(all.move(first).to)]) {
            const std::optional<ListEnd> after = solver.one_more(*end, all.move(second));
            if (!after) continue;
            ++yes;
            EXPECT_TRUE(solver.possible({first, second}, players_begin(all))) << in_words(all, {first, second});
            for (const Limit& l : all.move(second).limits)
                if (l.state == all.move(second).ticks) {
                    EXPECT_GE(after->at[static_cast<std::size_t>(l.axis)], l.low - 1e-6);
                    EXPECT_LE(after->at[static_cast<std::size_t>(l.axis)], l.high + 1e-6);
                }
        }
    }
    EXPECT_GT(yes, 0);
}

}  // namespace
}  // namespace pkc::backward
