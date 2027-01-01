#include "pkc/search/backward/wall_hits.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <optional>
#include <set>
#include <stdexcept>
#include <string>
#include <vector>

#include <gtest/gtest.h>

#include "pkc/numerics/disk.hpp"
#include "pkc/search/backward/limits.hpp"
#include "pkc/search/backward/search.hpp"
#include "pkc/vertical.hpp"
#include "scene/static_collision_internal.hpp"
#include "schema.hpp"
#include "search/backward/arrival_groups.hpp"
#include "support/backward.hpp"
#include "support/backward_checks.hpp"
#include "support/random.hpp"

namespace pkc::backward {
namespace {

using test::course;

void nothing() {}

// The start's face, which may be of more blocks than `start`, and the goal's.
std::vector<std::string> ends(const Scene& scene) { return {scene_geometry(scene).start_face(scene).name, "goal"}; }

// Every move of a course, and the hits to put in them.
struct Course {
    Scene scene;
    PlaceMap map;
    MoveLister lister;
    const PlaceMoves& all;
    ListSolver solver;
    std::vector<double> fastest;
    WallHits hits;

    explicit Course(Scene from, bool every_backward = true)
        : scene(std::move(from)), map(scene, ends(scene).front(), "goal", nothing), lister(scene, ends(scene), map, nothing, every_backward), all(lister.all()),
          solver(scene, all), hits(scene, lister, solver, [this](int place) { return place < static_cast<int>(fastest.size()) ? fastest[static_cast<std::size_t>(place)] : kFastest; }, nothing, nothing) {
        for (std::size_t place = 0; place < all.places.size(); ++place) lister.list(static_cast<int>(place));
    }
    // The moves from one face to another with this name.
    std::vector<int> named(const std::string& from, const std::string& to, const std::string& name) const {
        std::vector<int> out;
        for (const int id : test::moves_between(all, test::face_place(all, from), test::face_place(all, to)))
            if (all.move(id).name == name) out.push_back(id);
        return out;
    }
};

// A jump up to b2, on over b1 to a goal that lies half off to the side: the wall b4 beside b2 stops the player's z in mid-air, for
// nothing, where braking for b2 costs a tick. Found by searching small random scenes with and without wall hits (upstream's too: 16
// and 17 ticks).
Scene stopped_in_the_air() {
    return course({{"start", {0, -2, 0, 1, 1, 1}}, {"aside", {-4, .5, 0, -3, 1.5, 1}}, {"up", {-1, 1.5, 1, 0, 2, 2}}, {"goal", {-2, 1, 3, -1, 1.5, 4}},
                   {"wall", {-2, 3, 1, -1, 6, 2}}, {"tall", {0, 1.5, 1, 1, 4.5, 2}}},
                  {.6587841469990847, .41351302922153355});
}

// The player begins moving away from everything, a wall right behind them: into it on the first tick, on the ground, saves the braking.
// Also found that way (at full strength upstream's takes 18 and 23 ticks, and so does pkc_solve's).
Scene into_the_wall_first() {
    return course({{"start", {0, 0, 0, 1, 1, 1}}, {"beside", {1, .5, 0, 2, 1, 1}}, {"step", {2, -1.5, 4, 3, 1.5, 5}}, {"goal", {3, -1, 4, 4, 2, 5}},
                   {"behind", {0, 1, -1, 1, 3, 0}}, {"over", {4, 3, 4, 5, 3.5, 5}}, {"before", {4, .5, 3, 5, 2, 4}}},
                  {.4033176462900448, .3247586274768112}, {-.08651217288803363, -.180525189695055});
}

// The same into the goal's own side, whose top is 1.5 above the floor, under a ceiling half a block above the head; then round over
// `step`. The ceiling is over the wall's plane too, so the player is lifted by .5 at most.
Scene into_the_wall_under_a_ceiling() {
    return course({{"start", {0, 0, 0, 1, 1, 1}}, {"step", {-2, .5, -1, -1, 1.5, 0}}, {"goal", {0, 1.5, -1, 1, 2.5, 0}}, {"low", {0, 3.3, 0, 1, 3.8, 1}}},
                  {.24598687127342286, .3066150867263938}, {.020412196037685907, -.15011201311585445});
}

// Up a block and round the corner of a taller one: the wall beside the way to the goal takes the player's z in the air, and the tick
// that passes the wall's end starts touching it (upstream's: 26 and 27 ticks).
Scene round_the_corner() {
    return course({{"start", {0, -2, 0, 1, 1, 1}}, {"up", {-4, 1, -1, -3, 2, 0}}, {"goal", {-3, 2.5, 2, -2, 3, 3}}, {"taller", {-4, 1.5, 2, -3, 3.5, 3}}, {"over", {-3, 3, 0, -2, 5, 1}}},
                  {.7426135784713424, .6127518950587711}, {-.10023550545650294, -.01613672894676892});
}

// The player slides into an inner corner, and the goal lies the other way on both axes. `gap`: how much earlier the wall facing z ends.
Scene into_an_inner_corner(double gap = 0.) {
    return course({{"start", {0, 0, 0, 1, 1, 1}}, {"wallx", {1, 1, -1, 2, 4, 2}}, {"wallz", {-1, 1, 1, 1 - gap, 4, 2}}, {"goal", {-3, 0, -3, -2, 1, -2}}}, {.65, .65}, {.3, .2});
}

TEST(BackwardWallHitTests, ARowWithHitsIsTheSolversOwnProblem) {
    // As BackwardListTests.ARowOfMovesIsTheSolversOwnProblem, with a hit in one of the moves: where the tick stops, the weaker pushes
    // behind it, in the next move too, and no limit left that holds the player in front of the wall they stand on.
    Course c(stopped_in_the_air());
    int compared = 0, weaker = 0, on_landing = 0;
    const std::size_t moves = c.all.moves.size();
    for (std::size_t first = 0; first < moves; ++first)
        for (std::int64_t t = 0; t < c.all.moves[first].ticks; ++t)
            for (const PlaceMove::Hit& h : c.hits.on_tick(c.all.move(static_cast<int>(first)), t)) {
                const int with = c.lister.with_hit(static_cast<int>(first), h);
                const std::vector<int>& next = c.all.out_of[static_cast<std::size_t>(c.all.move(with).to)];
                std::vector<int> row{with};
                if (!next.empty()) row.push_back(next[(first * 7 + static_cast<std::size_t>(t)) % next.size()]);
                const std::vector<Arrival>& arrivals = c.all.place(c.all.move(with).from).arrivals;
                const Arrival& arrival = arrivals[first % arrivals.size()];
                Path at;
                at.stood = {(arrival.stood[0] + arrival.stood[2]) / 2, (arrival.stood[1] + arrival.stood[3]) / 2};
                at.positions = {at.stood};
                const std::optional<ListProgram> program = c.solver.program(row, arrival, at);
                ASSERT_TRUE(program) << in_words(c.all, row);
                const std::optional<DiskSpec> spec = disk_spec(program->problem, {}, nullptr, false);
                ASSERT_TRUE(spec);
                const TickProblem theirs = tick_problem(*spec);
                const ListProblem ours = list_problem(c.all, row, arrival, .4), plain = list_problem(c.all, {static_cast<int>(first)}, arrival, .4);
                const auto lead = static_cast<std::size_t>(arrival.lead()), skip = 2 - lead;
                ASSERT_EQ(theirs.radius.size() + skip, ours.ticks.radius.size());
                for (std::size_t s = lead; s < theirs.radius.size(); ++s) {
                    EXPECT_NEAR(theirs.radius[s], ours.ticks.radius[s + skip], 1e-12) << in_words(c.all, row) << " hit on " << t << ", tick " << s;
                    weaker += s + skip < plain.ticks.radius.size() && ours.ticks.radius[s + skip] < plain.ticks.radius[s + skip] - 1e-6;
                }
                ASSERT_EQ(1u, theirs.stops.size());
                ASSERT_EQ(1u, ours.ticks.stops.size());
                const TickProblem::Stop &a = theirs.stops[0], &b = ours.ticks.stops[0];
                const auto axis = static_cast<std::size_t>(a.axis);
                EXPECT_EQ(a.tick + static_cast<std::int64_t>(skip), b.tick);
                EXPECT_EQ(a.axis, b.axis);
                EXPECT_EQ(a.direction, b.direction);
                EXPECT_EQ(a.past, b.past);
                EXPECT_NEAR(a.plane + spec->position[axis], b.plane + ours.origin[axis], 1e-9);
                const auto same = [](double x, double y) { return x == y || std::fabs(x - y) < 1e-9; };
                for (std::size_t k = 0; k < 2; ++k)
                    for (std::size_t s = 1; s < theirs.low[k].size(); ++s) {
                        EXPECT_TRUE(same(theirs.low[k][s] + spec->position[k], ours.ticks.low[k][s + skip] + ours.origin[k])) << in_words(c.all, row) << " hit on " << t << ", state " << s;
                        EXPECT_TRUE(same(theirs.high[k][s] + spec->position[k], ours.ticks.high[k][s + skip] + ours.origin[k])) << in_words(c.all, row) << " hit on " << t << ", state " << s;
                    }
                ++compared;
                on_landing += t + 1 == c.all.move(with).ticks;
            }
    EXPECT_GT(compared, 100);
    EXPECT_GT(weaker, 100);
    EXPECT_GT(on_landing, 10);
}

TEST(BackwardWallHitTests, NoWallThatThePlayerStepsOver) {
    // Beside the way to the goal, on the ground: half a block is stepped up, a whole one is run into. In the air both are walls at
    // the height the feet are at.
    Course c(course({{"start", {-3, 0, -2, 1, 1, 2}}, {"half", {-3, 1, 2, 1, 1.5, 3}}, {"whole", {-3, 1, -3, 1, 2, -2}}, {"goal", {3, 0, -2, 5, 1, 2}}}));
    const auto planes = [&](int move, std::int64_t tick) {
        std::set<std::pair<int, double>> out;
        for (const PlaceMove::Hit& h : c.hits.on_tick(c.all.move(move), tick))
            if (h.axis == 1 && std::abs(h.plane) < 2.) out.insert({h.direction, std::round(h.plane * 1e4) / 1e4});  // the sides facing the way
        return out;
    };
    const std::set<std::pair<int, double>> whole{{-1, -1.7}}, both{{-1, -1.7}, {1, 1.7}};
    EXPECT_EQ(whole, planes(test::run_tick(c.all, c.all.start), 0));
    const int jump = c.named("start", "goal", "jump").front();
    EXPECT_EQ(whole, planes(jump, 0));
    const std::vector<double>& feet = c.all.move(jump).choice->profile.position;
    int beside_half = 0;
    for (std::int64_t t = 1; t + 1 < c.all.move(jump).ticks; ++t) {
        const double at = feet[static_cast<std::size_t>(t) + 1];
        EXPECT_EQ(at < 1.5 ? both : at < 2. ? whole : (std::set<std::pair<int, double>>{}), planes(jump, t)) << "tick " << t;
        beside_half += at < 1.5;
    }
    EXPECT_GT(beside_half, 0);
}

TEST(BackwardWallHitTests, NoWallOverheadThatThePlayerSlipsUnder) {
    // Beside the way a block begins 2 above the floor: a jump tick rises .42 and would meet it with the head, but on that tick the
    // game takes the way under it. From the next tick on it is a wall.
    Course c(course({{"start", {-3, 0, -2, 1, 1, 2}}, {"over", {-3, 3, 2, 1, 4, 3}}, {"goal", {3, 0, -2, 5, 1, 2}}}));
    const int jump = c.named("start", "goal", "jump").front();
    const auto meets = [&](std::int64_t tick) {
        const std::vector<PlaceMove::Hit> hits = c.hits.on_tick(c.all.move(jump), tick);
        return std::any_of(hits.begin(), hits.end(), [](const PlaceMove::Hit& h) { return h.axis == 1 && std::abs(h.plane - 1.7) < 1e-6; });
    };
    EXPECT_FALSE(meets(0));
    EXPECT_TRUE(meets(1));
}

// A jump beside a wall whose upper block begins at `under`, over a lower one .2 above the floor: the player's box fits between them
// when that is more than 1.8.
Scene beside_a_parted_wall(double under) {
    return course({{"start", {-3, 0, -2, 1, 1, 2}}, {"low", {-3, 1, 2, 1, 1.2, 3}}, {"high", {-3, under, 2, 1, under + 2, 3}}, {"goal", {3, 0, -2, 5, 1, 2}}});
}

TEST(BackwardWallHitTests, NoWallWithAGapThatThePlayerStepsInto) {
    // It stands where the jump tick starts, where it ends and .6 above its start. But the game lifts the player into the gap.
    Course gap(beside_a_parted_wall(3.1)), whole(beside_a_parted_wall(2.9));
    const auto jump = [](const Course& c) { return c.named("start", "goal", "jump").front(); };
    const auto on_the_wall = [&](Course& c, std::int64_t tick) -> std::optional<PlaceMove::Hit> {
        for (const PlaceMove::Hit& h : c.hits.on_tick(c.all.move(jump(c)), tick))
            if (h.axis == 1 && std::abs(h.plane - 1.7) < 1e-6) return h;
        return std::nullopt;
    };
    EXPECT_FALSE(on_the_wall(gap, 0));
    EXPECT_TRUE(on_the_wall(gap, 1));  // in the air nothing lifts them
    ASSERT_TRUE(on_the_wall(whole, 0));

    // The replay says the same of the jump tick's hit, put in anyway.
    const auto repaired = [&](Course& c, PlaceMove::Hit hit) {
        hit.tick = 0;
        ListRepair wanted;
        wanted.moves = {c.lister.with_hit(jump(c), hit)}, wanted.begin = {c.all.start, kFastest};
        return repair_list(c.scene, c.all, c.solver, wanted, nothing);
    };
    EXPECT_EQ(Verdict::clear, repaired(whole, *on_the_wall(whole, 0)).verdict);
    const RepairedList stepped = repaired(gap, *on_the_wall(gap, 1));
    EXPECT_EQ(Verdict::undecided, stepped.verdict);
    EXPECT_EQ("unplanned_step", stepped.undecided_by);
    EXPECT_EQ(std::optional<std::int64_t>(0), stepped.undecided_at);
}

std::string in_words(const PlaceMove::Hit& h) {
    const auto region = [](const Region& r) { return std::to_string(r[0]) + ".." + std::to_string(r[2]) + " " + std::to_string(r[1]) + ".." + std::to_string(r[3]); };
    std::string out = std::string(h.axis ? "z" : "x") + (h.direction > 0 ? "+" : "-") + " at " + std::to_string(h.plane) + " from " + std::to_string(h.low) + " to " + std::to_string(h.high) + ", starts " +
                      region(h.starts) + ", ends " + region(h.ends);
    for (const PlaceMove::Hit::Lifted& l : h.lifted) out += ", lifted to " + std::to_string(l.beside) + (l.direction > 0 ? "+" : "-") + (l.behind ? " behind " + std::to_string(*l.behind) : "");
    return out;
}

// Whether a hit is for a tick from `at` to `end` that would go `past` its wall. In an inner corner the wall facing z is met right at its end,
// where the other one has stopped x.
bool takes(const PlaceMove::Hit& h, const Vector& at, const Vector& end, double past) {
    const double along = h.axis == 0 ? at[2] : end[0];
    if (along < h.low - 1e-9 || h.high + 1e-9 < along) return false;
    for (std::size_t k = 0; k < 2; ++k) {
        const double starts = at[2 * k], ends = static_cast<int>(k) == h.axis ? h.plane + h.direction * past : end[2 * k];
        if (starts <= h.starts[k] || h.starts[k + 2] <= starts || ends <= h.ends[k] || h.ends[k + 2] <= ends) return false;
    }
    return true;
}

TEST(BackwardWallHitTests, AWallIsWhatTheGameStopsAt) {
    // One wall X+ of the start, or turned Z+ of it, up to `low` above the floor and again from where the feet are `high` above it, and a
    // ceiling with `room` over the head, over one half of the way along the wall: over the whole start, up to in front of the wall's
    // plane, from in front of it on, from right at it or from behind it. The wall goes on past the ceiling or ends with it. From many
    // places and speeds: on_tick has a hit exactly where the game's own move ends on it.
    int stopped = 0, passed = 0, landing = 0, only_kept = 0;
    std::array<int, 2> starts{}, ends{}, behind{};  // by a hit that says where the tick starts, or ends, or goes at least, by the wall's axis
    for (const auto& [turned, until] : std::vector<std::pair<bool, double>>{{false, 2.}, {true, 2.}, {false, 1.}, {true, 1.}})
    for (const double low : {0., .3, .5, 1., 3.})
        for (const double high : {9., .2, .4, .55})
            for (const double room : {9., 0., .25, .5})
                for (const std::array<double, 2>& along : room > 1 ? std::vector<std::array<double, 2>>{{0, 0}} : std::vector<std::array<double, 2>>{{-2, 2}, {-2, .2}, {.6, 2}, {1, 2}, {1.1, 2}}) {
                    std::vector<std::pair<std::string, std::array<double, 6>>> blocks{{"start", {-2, 0, -2, 2, 1, 2}}, {"goal", {-7, 0, -2, -5, 1, 2}}};
                    if (low > 0) blocks.push_back({"wall", {1, 1, -2, 2, 1 + low, until}});
                    if (high < 9) blocks.push_back({"upper", {1, 2.8 + high, -2, 2, 6, until}});
                    if (room < 9) blocks.push_back({"ceiling", {along[0], room > 0 ? 2.8 + room : 2.8125, -2, along[1], 7, 1}});
                    if (blocks.size() < 3) continue;
                    if (turned)
                        for (auto& [name, box] : blocks) std::swap(box[0], box[2]), std::swap(box[3], box[5]);
                    Course c(course(blocks));
                    const StaticScene game(scene_geometry(c.scene), c.scene.collision_scene.value());
                    for (std::size_t id = 0, all = c.all.moves.size(); id < all; ++id) {
                        const PlaceMove move = c.all.move(static_cast<int>(id));
                        const Profile& p = move.choice->profile;
                        if (move.from != c.all.start || !p.case_events.empty()) continue;
                        for (std::int64_t t = 0; t < move.ticks; ++t) {
                            const auto s = static_cast<std::size_t>(t);
                            const double from = p.position.at(s), to = p.position.at(s + 1);
                            if (!p.grounded.at(s) && !p.grounded.at(s + 1)) continue;
                            const std::vector<PlaceMove::Hit> hits = c.hits.on_tick(move, t);
                            const double falls = to > from ? kJumpVelocity : to < from ? to - from - .05 : -.0784;
                            for (const double before : {.05, .25, .5})
                                for (const double beside : {0., 1.2, 1.4})
                                    for (const double slides : {0., .15, -.15})
                                        for (const double past : {.01, .2}) {
                                            const std::size_t a = turned ? 2 : 0, b = 2 - a;
                                            Vector at{0., from, 0.}, by{0., falls, 0.};
                                            at[a] = .7 - before, at[b] = beside, by[a] = before + past, by[b] = slides;
                                            if (game.inside(at, game.every_face())) continue;
                                            if (game.move(at, {0., falls, 0.}, p.grounded.at(s), false, game.every_face()).position[1] != to) continue;  // no tick of this move
                                            const Motion moved = game.move(at, by, p.grounded.at(s), false, game.every_face());
                                            Vector end = at, level = by, own = at;
                                            end[b] += slides, level[1] = 0., own[1] = to;
                                            // Against the ceiling's side as well, at the tick's own height: two hits.
                                            if (std::abs(game.move(own, level, false, false, game.every_face()).position[b] - end[b]) > 1e-9) continue;
                                            const bool stops = !moved.stepped && std::abs(moved.position[a] - .7) < 1e-6 && std::abs(moved.position[b] - end[b]) < 1e-9;
                                            const auto here = [&](const PlaceMove::Hit& h) {
                                                return h.axis == (a == 0 ? 0 : 1) && h.direction == 1 && std::abs(h.plane - .7) < 1e-6 && takes(h, at, end, past);
                                            };
                                            const auto hit = std::find_if(hits.begin(), hits.end(), [&](const PlaceMove::Hit& h) { return !h.may_step() && here(h); });
                                            const bool may_step = std::any_of(hits.begin(), hits.end(), [&](const PlaceMove::Hit& h) { return h.may_step() && here(h); });
                                            const auto where = [&] {
                                                return move.name + " tick " + std::to_string(t) + (turned ? ", turned" : "") + ", wall to " + std::to_string(low) + " and from " + std::to_string(high) + ", room " +
                                                       std::to_string(room) + " from " + std::to_string(along[0]) + " to " + std::to_string(along[1]) + ", " + std::to_string(before) + " before, beside " +
                                                       std::to_string(beside) + " by " + std::to_string(slides) + ", " + std::to_string(past) + " past";
                                            };
                                            // A sure one is always right. Past the wall but held back by a ceiling's side it depends on the tick.
                                            if (may_step) EXPECT_TRUE(hit == hits.end() || stops) << where();
                                            else EXPECT_EQ(stops, hit != hits.end()) << where();
                                            only_kept += stops && may_step;
                                            ++(stops ? stopped : passed);
                                            landing += stops && to < from;
                                            if (!stops || hit == hits.end()) continue;
                                            const auto held = [](const Region& r) { return std::any_of(r.begin(), r.end(), [](double v) { return std::isfinite(v); }); };
                                            starts[turned] += held(hit->starts), ends[turned] += held(hit->ends);
                                            behind[turned] += hit->least() > kSolverMargin;
                                        }
                        }
                    }
                }
    EXPECT_GT(stopped, 1000);
    EXPECT_GT(passed, 1000);
    EXPECT_GT(landing, 100);
    EXPECT_GT(only_kept, 0);
    for (const auto& counted : {starts, ends, behind})
        for (const int count : counted) EXPECT_GT(count, 10);
}

TEST(BackwardWallHitTests, AHitUnderACeilingStartsUnderIt) {
    // Half a block X+ of the player, who is stopped by it only while a ceiling .2 above the head is over them, up to x .5: from there
    // the replay says so too. With the whole start under the ceiling a wall of any height is a hit.
    const auto beside = [](double wall, double ends) {
        return course({{"start", {-2, 0, -2, 2, 1, 2}}, {"wall", {1, 1, -2, 2, 1 + wall, 2}}, {"low", {-2, 3, -2, ends, 4, 2}}, {"goal", {-7, 0, -2, -5, 1, 2}}}, {.4, 0.}, {.3, 0.});
    };
    for (const auto& [wall, ends] : std::vector<std::array<double, 2>>{{.5, .2}, {.5, 2.}, {3., 2.}}) {
        Course c(beside(wall, ends));
        const int run = test::run_tick(c.all, c.all.start);
        int found = 0;
        for (const PlaceMove::Hit& h : c.hits.on_tick(c.all.move(run), 0)) {
            if (h.axis != 0 || std::abs(h.plane - .7) > 1e-6) continue;
            ++found;
            const int with = c.lister.with_hit(run, h);
            ListRepair wanted;
            wanted.moves = {with}, wanted.begin = {c.all.start, kFastest};
            const RepairedList repaired = repair_list(c.scene, c.all, c.solver, wanted, nothing);
            ASSERT_EQ(Verdict::clear, repaired.verdict) << repaired.undecided_by;
            EXPECT_LT(repaired.path->positions.at(0)[0], h.starts[2]);
            EXPECT_NEAR(.7, repaired.path->positions.at(1)[0], 1e-6);
        }
        EXPECT_EQ(1, found) << "a wall of " << wall << ", ceiling up to x " << ends;
    }
}

TEST(BackwardWallHitTests, HitsOnAWallAndOnAStretchOfItAreTwo) {
    // A wall three blocks high up to z 0 and half a block from there on, where a ceiling .2 above the head makes it a hit too. So there
    // is one on the tall part and one on the whole wall, which begin at the same end. The player is beside the low part.
    Course c(course({{"start", {-2, 0, -2, 2, 1, 2}}, {"tall", {1, 1, -2, 2, 4, 0}}, {"half", {1, 1, 0, 2, 1.5, 2}}, {"low", {-2, 3, 0, 4, 4, 2}}, {"goal", {-7, 0, -2, -5, 1, 2}}},
                    {.4, 1.5}, {.3, 0.}));
    const int run = test::run_tick(c.all, c.all.start);
    std::set<int> with;
    std::size_t hits = 0;
    int clear = 0;
    for (const PlaceMove::Hit& h : c.hits.on_tick(c.all.move(run), 0)) {
        if (h.axis != 0 || std::abs(h.plane - .7) > 1e-6) continue;
        ++hits;
        ListRepair wanted;
        wanted.moves = {c.lister.with_hit(run, h)}, wanted.begin = players_begin(c.all);
        clear += with.insert(wanted.moves.front()).second && repair_list(c.scene, c.all, c.solver, wanted, nothing).verdict == Verdict::clear;
    }
    EXPECT_GT(hits, 1u);
    EXPECT_EQ(hits, with.size());
    EXPECT_EQ(1, clear);
}

TEST(BackwardWallHitTests, AHitMayNeedTheTickToEndUnderACeiling) {
    // Two closed trapdoors X+ of the player, or turned Z+, a block over the first with its underside 2 above the floor, a top trapdoor
    // over the second with its own at 1.8125. From in front of the first they step up through the gap, unless the tick goes on under
    // the top one. X moves before Z, so turned they step up in front of where they end, unless the tick comes from under the top one.
    // Set back by .1, that one is reached only by a tick that would go farther than that past the wall.
    for (const bool turned : {false, true})
        for (const double back : {0., .1}) {
            std::vector<std::pair<std::string, std::array<double, 6>>> blocks{{"start", {-2, 0, -2, 2, 1, 2}}, {"low", {1, 1, -2, 2, 1.1875, 2}}, {"over", {1, 3, -2, 2, 4, 1}},
                                                                              {"top", {1 + back, 2.8125, 1, 2, 3, 2}}, {"goal", {-7, 0, -2, -5, 1, 2}}};
            if (turned)
                for (auto& [name, box] : blocks) std::swap(box[0], box[2]), std::swap(box[3], box[5]);
            const std::size_t a = turned ? 1 : 0, b = 1 - a;
            std::array<double, 2> at{}, speed{};
            at[a] = .4, at[b] = turned ? .8 : .6, speed[a] = .3, speed[b] = turned ? -.1 : .1;
            Course c(course(blocks, at, speed));
            const int run = test::run_tick(c.all, c.all.start);
            int found = 0;
            for (const PlaceMove::Hit& h : c.hits.on_tick(c.all.move(run), 0)) {
                if (h.axis != static_cast<int>(a) || std::abs(h.plane - .7) > 1e-6 || (turned ? h.starts : h.ends)[b] < .69 || h.may_step()) continue;
                EXPECT_NEAR(back + kSolverMargin, h.least(), 1e-6);
                ListRepair wanted;
                wanted.moves = {c.lister.with_hit(run, h)}, wanted.begin = players_begin(c.all);
                const RepairedList repaired = repair_list(c.scene, c.all, c.solver, wanted, nothing);
                ASSERT_EQ(Verdict::clear, repaired.verdict) << repaired.undecided_by << (turned ? " turned" : "") << " " << back;
                EXPECT_NEAR(.7, repaired.path->positions.at(1)[a], 1e-6);
                EXPECT_GT(repaired.path->positions.at(turned ? 0 : 1)[b], .7);
                ++found;
            }
            EXPECT_EQ(1, found) << (turned ? "turned " : "") << back;
        }
}

TEST(BackwardWallHitTests, ALowWallIsOfferedWhereTheGameStaysDown) {
    // The half block X+ of the start ends at `ends` in z, where a tall one begins, `back` behind its face; also turned and the other way
    // round in z. Stepping up would take the player against the tall one, so where it gets them less far the game keeps the plain move:
    // on_tick has a hit for every such tick, on the ground, jumping off and landing.
    int kept = 0, stepped = 0, landing = 0;
    for (const bool turned : {false, true})
        for (const double side : {1., -1.})
            for (const double ends : {0., .5, 1.})
                for (const double back : {0., .1}) {
                    const auto box = [&](double x0, double y0, double z0, double x1, double y1, double z1) {
                        std::array<double, 6> out{x0, y0, std::min(side * z0, side * z1), x1, y1, std::max(side * z0, side * z1)};
                        if (turned) std::swap(out[0], out[2]), std::swap(out[3], out[5]);
                        return out;
                    };
                    Course c(course({{"start", box(0, 0, -2, 1, 1, 2)}, {"half", box(1, 1, -3, 2, 1.5, ends)}, {"tall", box(1 + back, 1, ends, 2, 4, 3)}, {"goal", box(-5, 0, -2, -3, 1, 2)}}));
                    const StaticScene game(scene_geometry(c.scene), c.scene.collision_scene.value());
                    const std::size_t a = turned ? 2 : 0, b = 2 - a;
                    for (std::size_t id = 0, all = c.all.moves.size(); id < all; ++id) {
                        const PlaceMove move = c.all.move(static_cast<int>(id));
                        const Profile& p = move.choice->profile;
                        if (move.from != c.all.start || !p.case_events.empty()) continue;
                        for (std::int64_t t = 0; t < move.ticks; ++t) {
                            const auto s = static_cast<std::size_t>(t);
                            const double from = p.position.at(s), to = p.position.at(s + 1);
                            if (!p.grounded.at(s) && !p.grounded.at(s + 1)) continue;
                            const std::vector<PlaceMove::Hit> hits = c.hits.on_tick(move, t);
                            const double falls = to > from ? kJumpVelocity : to < from ? to - from - .05 : -.0784;
                            for (const double before : {.01, .1, .3})
                                for (const double past : {.005, .05, .15, .3})
                                    for (const double in_front : {.01, .1, .3})
                                        for (const double slides : {.05, .2, .35}) {
                                            Vector at{0., from, 0.}, by{0., falls, 0.};
                                            at[a] = .7 - before, at[b] = side * (ends - .3 - in_front), by[a] = before + past, by[b] = side * slides;
                                            if (game.inside(at, game.every_face())) continue;
                                            if (game.move(at, {0., falls, 0.}, p.grounded.at(s), false, game.every_face()).position[1] != to) continue;  // no tick of this move
                                            const Motion moved = game.move(at, by, p.grounded.at(s), false, game.every_face());
                                            stepped += moved.stepped;
                                            if (moved.stepped || std::abs(moved.position[a] - .7) > 1e-6 || std::abs(moved.position[b] - at[b] - by[b]) > 1e-9) continue;
                                            ++kept, landing += to < from;
                                            EXPECT_TRUE(std::any_of(hits.begin(), hits.end(), [&](const PlaceMove::Hit& h) {
                                                return h.axis == (a == 0 ? 0 : 1) && h.direction == 1 && std::abs(h.plane - .7) < 1e-6 && takes(h, at, moved.position, past);
                                            })) << move.name << " tick " << t << (turned ? ", turned" : "") << ", side " << side << ", ends " << ends << ", back " << back << ", " << before << " before, " << past
                                                << " past, " << in_front << " in front of the tall one by " << slides;
                                        }
                        }
                    }
                }
    EXPECT_GT(kept, 1000);
    EXPECT_GT(stepped, 1000);
    EXPECT_GT(landing, 100);
}

TEST(BackwardWallHitTests, NoHitAtALowWallThatTheGameLiftsThePlayerPast) {
    // Beside the low wall X+ of the start is another one that keeps the game from stepping only when it reaches high enough, or down to the
    // low one. One half a block high the .6 lift goes over, also with a ceiling .3 over the head far off. Under one that hangs .2 over
    // the head it goes at .2, past a low wall of .1875 but not past half a block.
    struct Case {
        double low, from, to;  // the low wall's height, and where the other one begins and ends above the floor
        bool hits;
    };
    for (const Case& k : {Case{.5, 0., 3., true}, Case{.5, 0., .5, false}, Case{.1875, 2., 4., false}, Case{.5, 2., 4., true}})
        for (const bool turned : {false, true}) {
            // At a low wall facing z the x has moved before, so the other one is beside the player already, and only a hanging one lets the
            // plain move pass.
            if (turned && k.from == 0.) continue;
            std::vector<std::pair<std::string, std::array<double, 6>>> blocks{{"start", {0, 0, -2, 1, 1, 2}}, {"low", {1, 1, -3, 2, 1 + k.low, 0}}, {"other", {turned ? -1. : 1., 1 + k.from, 0, 2, 1 + k.to, 3}},
                                                                              {"goal", {-5, 0, -2, -3, 1, 2}}, {"far", {-5, 3.1, -2, -3, 4, 2}}};
            if (turned)
                for (auto& [name, box] : blocks) std::swap(box[0], box[2]), std::swap(box[3], box[5]);
            Course c(course(blocks));
            const StaticScene game(scene_geometry(c.scene), c.scene.collision_scene.value());
            const std::size_t a = turned ? 2 : 0, b = 2 - a;
            int kept = 0, offered = 0;
            for (const PlaceMove::Hit& h : c.hits.on_tick(c.all.move(test::run_tick(c.all, c.all.start)), 0)) offered += h.may_step();
            for (const double before : {.01, .1, .3})
                for (const double past : {.005, .05, .15, .3})
                    for (const double in_front : {.01, .1, .3})
                        for (const double slides : {.05, .2, .35}) {
                            Vector at{0., 1., 0.}, by{0., -.0784, 0.};
                            at[a] = .7 - before, at[b] = -.3 - in_front, by[a] = before + past, by[b] = slides;
                            const Motion moved = game.move(at, by, true, false, game.every_face());
                            kept += !moved.stepped && std::abs(moved.position[a] - .7) < 1e-6 && std::abs(moved.position[b] - at[b] - slides) < 1e-9 && slides > in_front;
                        }
            EXPECT_EQ(k.hits, kept > 0) << k.low << " " << k.from << " " << k.to;
            EXPECT_EQ(k.hits, offered > 0) << k.low << " " << k.from << " " << k.to << (turned ? " turned" : "");
        }
}

TEST(BackwardWallHitTests, WallsOfPartsThatStandAndHangLoseNoHit) {
    // A row of low parts X+ of the start and a row of taller ones along the next side, each part of its own height, standing or hanging and a
    // quarter block wide; also turned. Run ticks from many places: wherever the game stops the player at one wall or at both of a corner
    // there is a hit for it, and where there is a sure one it does. And each hit that some of them show to be real gets a clear path, so no
    // path of a part where the game steps hides it.
    test::Random random(5);
    const auto pick = [&](std::initializer_list<double> of) { return *(of.begin() + static_cast<std::ptrdiff_t>(random.randbelow(static_cast<std::int64_t>(of.size())))); };
    const auto any = [&](double low, double high) { return random.uniform(low, high); };
    int stopped = 0, only_low = 0, in_corners = 0, real = 0;
    for (int n = 0; n < 250; ++n) {
        std::vector<std::pair<std::string, std::array<double, 6>>> blocks{{"start", {0, 0, 0, 1, 1, 1}}, {"goal", {-8, 0, -8, -7, 1, -7}}};
        std::string layout;
        for (int k = 0; k < 4; ++k)
            if (const double top = pick({0., .1875, .1875, .5, .5, 1.}); top > 0) blocks.push_back({"low" + std::to_string(k), {1, 1, -.5 + .25 * k, 2, 1 + top, -.25 + .25 * k}}), layout += " low" + std::to_string(k) + " " + std::to_string(top);
        for (int k = 0; k < 4; ++k)
            if (const double from = pick({0., 0., 2., 2., 2.3125, 9.}); from < 9) blocks.push_back({"tall" + std::to_string(k), {1 + .25 * k, 1 + from, .5, 1.25 + .25 * k, 5, 1.5}}), layout += " tall" + std::to_string(k) + " " + std::to_string(from);
        if (n % 2)
            for (auto& [name, box] : blocks) std::swap(box[0], box[2]), std::swap(box[3], box[5]);
        Course c(course(blocks));
        const StaticScene game(scene_geometry(c.scene), c.scene.collision_scene.value());
        const int run = test::run_tick(c.all, c.all.start);
        const std::vector<PlaceMove::Hit> hits = c.hits.on_tick(c.all.move(run), 0);
        std::vector<int> shown(hits.size());
        std::vector<std::vector<PlaceMove::Hit>> corners;
        for (const Rescue& r : c.hits.in_reach({run}, {c.all.start, kFastest}))
            if (c.all.move(r.with).hits.size() == 2) corners.push_back(c.all.move(r.with).hits);
        for (int sample = 0; sample < 3000; ++sample) {
            const double from = sample % 2 ? .6 : -.3, far = sample % 2 ? .3 : .6;  // every other one between the two rows, where the corners are
            const Vector at{any(from, 1.3), 1., any(from, 1.3)}, by{any(-far, far), -.0784, any(-far, far)};
            if (std::hypot(by[0], by[2]) > .65 || game.inside(at, game.every_face()) || !game.move(at, {0., -.0784, 0.}, true, false, game.every_face()).on_ground) continue;
            // At its own height, without a step: where the plain move ends, and by how much less than without walls.
            const Motion plain = game.move(at, {by[0], 0., by[2]}, false, false, game.every_face()), moved = game.move(at, by, true, false, game.every_face());
            const double past_x = std::abs(at[0] + by[0] - plain.position[0]), past_z = std::abs(at[2] + by[2] - plain.position[2]);
            if ((!plain.blocked_x && !plain.blocked_z) || (plain.blocked_x && past_x < 1e-3) || (plain.blocked_z && past_z < 1e-3)) continue;
            const auto fits = [&](const PlaceMove::Hit& h) {
                const std::size_t a = h.axis == 0 ? 0 : 2;
                return h.direction * by[a] > 0 && std::abs(h.plane - plain.position[a]) < 1e-6 && takes(h, at, plain.position, h.axis == 0 ? past_x : past_z);
            };
            const bool slow = std::hypot(by[0], by[2]) < .36;  // within what a run tick can move
            bool sure = false, low = false;
            if (plain.blocked_x && plain.blocked_z) {
                if (!slow) continue;  // in_reach may leave it out
                for (const std::vector<PlaceMove::Hit>& both : corners)
                    if (fits(both[0]) && fits(both[1])) (both[0].may_step() || both[1].may_step() ? low : sure) = true;
                in_corners += !moved.stepped;
            } else {
                for (std::size_t i = 0; i < hits.size(); ++i) {
                    if (hits[i].axis != (plain.blocked_x ? 0 : 1) || !fits(hits[i])) continue;
                    (hits[i].may_step() ? low : sure) = true;
                    shown[i] += !moved.stepped && slow;
                }
                stopped += !moved.stepped, only_low += !moved.stepped && low && !sure;
            }
            EXPECT_TRUE(moved.stepped ? !sure : sure || low) << (moved.stepped ? "steps, " : "stays, ") << (n % 2 ? "turned" : "") << layout << ": from " << at[0] << " " << at[2] << " by " << by[0] << " " << by[2];
        }
        for (std::size_t i = 0; i < hits.size(); ++i) {
            if (shown[i] < 3) continue;
            ListRepair wanted;
            wanted.moves = {c.lister.with_hit(run, hits[i])}, wanted.begin = {c.all.start, kFastest}, wanted.unfinished = true;
            EXPECT_EQ(Verdict::clear, repair_list(c.scene, c.all, c.solver, wanted, nothing).verdict) << (n % 2 ? "turned" : "") << layout << ": " << in_words(hits[i]);
            ++real;
        }
    }
    EXPECT_GT(stopped, 10000);
    EXPECT_GT(only_low, 200);
    EXPECT_GT(in_corners, 200);
    EXPECT_GT(real, 10);
}

// A half block X+ of the start (or turned, Z+) under two ceilings. `low`, .2 over the head, is over the half block only, or also over the
// start but only for z from .6375 to 1.9875. `high`, .5125 over the head, begins `side` from the start's X- edge. The goal lies back.
std::vector<std::pair<std::string, std::array<double, 6>>> two_ceilings(bool low, bool high, bool over_the_start, double side, bool turned) {
    std::vector<std::pair<std::string, std::array<double, 6>>> blocks{{"start", {0, 0, -1, 1, 1, 2}}, {"half", {1, 1, -2, 2, 1.5, 3}}, {"goal", {-2, 0, 3, -1, 1, 4}}};
    if (low && over_the_start) blocks.push_back({"low", {-1, 3, .9375, 3, 7, 1.6875}});
    if (low && !over_the_start) blocks.push_back({"low", {1.0625, 3, -1, 3, 7, 3}});
    if (high) blocks.push_back({"high", {side, 3.3125, -1, 3, 7, 3}});
    if (turned)
        for (auto& [name, box] : blocks) std::swap(box[0], box[2]), std::swap(box[3], box[5]);
    return blocks;
}

TEST(BackwardWallHitTests, TwoCeilingsMakeAWallAHitThatNeitherDoesAlone) {
    // From in front of `high`, `low` holds the lift over the whole way down and `high`'s side stops the lift over the start. A run tick
    // from many places: on_tick has a hit exactly where the game's own move ends at the half block, but for those that say the game may step.
    std::array<std::array<int, 2>, 2> kept{};  // by `low`, `high`
    int stepped = 0;
    for (const bool turned : {false, true})
        for (const bool over_the_start : {false, true})
            for (const double side : {.8125, .9375})
                for (const bool low : {false, true})
                    for (const bool high : {false, true}) {
                        Course c(course(two_ceilings(low, high, over_the_start, side, turned)));
                        const StaticScene game(scene_geometry(c.scene), c.scene.collision_scene.value());
                        const std::size_t a = turned ? 2 : 0, b = 2 - a;
                        const std::vector<PlaceMove::Hit> hits = c.hits.on_tick(c.all.move(test::run_tick(c.all, c.all.start)), 0);
                        for (const double from : {.2, .35, .45, .5, .6})
                            for (const double to : {.71, .75, .8, .9, 1.})
                                for (const double beside : {.3, .5, .6, .7, 1.2})
                                    for (const double slides : {0., .1, -.1}) {
                                        Vector at{0., 1., 0.}, by{0., -.0784, 0.};
                                        at[a] = from, at[b] = beside, by[a] = to - from, by[b] = slides;
                                        const Motion moved = game.move(at, by, true, false, game.every_face());
                                        const bool stops = !moved.stepped && std::abs(moved.position[a] - .7) < 1e-6 && std::abs(moved.position[b] - beside - slides) < 1e-9;
                                        EXPECT_EQ(stops, std::any_of(hits.begin(), hits.end(), [&](const PlaceMove::Hit& h) {
                                            return (stops || !h.may_step()) && h.axis == (a == 0 ? 0 : 1) && h.direction == 1 && std::abs(h.plane - .7) < 1e-6 && takes(h, at, moved.position, to - .7);
                                        })) << (low ? "low " : "") << (high ? "high " : "") << (turned ? "turned " : "") << (over_the_start ? "over the start, " : "") << side << ": from " << from << " to " << to
                                            << " beside " << beside << " by " << slides;
                                        kept[low][high] += stops, stepped += moved.stepped;
                                    }
                    }
    EXPECT_EQ(0, kept[false][false]);
    EXPECT_EQ(0, kept[false][true]);
    EXPECT_GT(kept[true][true], kept[true][false] + 100);
    EXPECT_GT(stepped, 1000);
}

// The player slides along a half block's face into a tall one, and the goal lies back the other way.
Scene along_a_half_block(bool turned) {
    std::vector<std::pair<std::string, std::array<double, 6>>> blocks{{"start", {0, 0, -1, 1, 1, 2}}, {"half", {1, 1, -2, 2, 1.5, 0}}, {"tall", {1, 1, 0, 2, 4, 3}}, {"goal", {-2, 0, 4, -1, 1, 5}}};
    if (!turned) return course(blocks, {.65, -.45}, {.3, .4});
    for (auto& [name, box] : blocks) std::swap(box[0], box[2]), std::swap(box[3], box[5]);
    return course(blocks, {-.45, .65}, {.4, .3});
}

TEST(BackwardWallHitTests, WhatIsSettledAtALowWallIsWhatTheGameDoes) {
    // One or two run ticks with a hit on a half block's side, from many small places in front of it, each at nearly one speed. A path that comes
    // back is one the game ends at the wall, with its own move. Where there is proven to be none, no random pushes are one.
    test::Random random(7);
    const auto any = [&](double low, double high) { return random.uniform(low, high); };
    int paths = 0, none = 0, open = 0, kept_at_random = 0;
    for (const bool turned : {false, true}) {
        Course c(along_a_half_block(turned));
        const StaticScene game(scene_geometry(c.scene), c.scene.collision_scene.value());
        const int run = test::run_tick(c.all, c.all.start);
        for (const PlaceMove::Hit& h : c.hits.on_tick(c.all.move(run), 0)) {
            if (!h.may_step()) continue;
            const auto a = static_cast<std::size_t>(h.axis), b = 1 - a;
            for (const bool second : {false, true})
                for (const bool rushed : {false, true})  // fast and close to the half block
                    for (int k = 0; k < 400; ++k) {
                        const double speed = .5;
                        std::vector<int> moves{c.lister.with_hit(run, h)};
                        if (second) moves.insert(moves.begin(), run);
                        const Arrival& arrival = c.all.place(c.all.start).arrivals.front();
                        std::vector<Limit> more(4);  // where the list begins, and where the tick before it does
                        for (const std::size_t axis : {a, b}) {
                            Limit &at = more[axis], &before = more[2 + axis];
                            at.axis = before.axis = static_cast<int>(axis), before.state = -1;
                            const bool close = rushed && axis == a;
                            at.high = (axis == a ? h.plane : h.lifted.front().beside) - any(0., close ? .05 : .3), at.low = at.high - .01;
                            before.high = at.high - any(close ? .4 : 0., close ? .49 : .4), before.low = before.high - .01;
                        }
                        const std::optional<Path> path = c.solver.solve(moves, arrival, speed, more);
                        if (!path) continue;
                        const ListProblem problem = list_problem(c.all, moves, arrival, speed, more);
                        const TickProblem& p = problem.ticks;
                        const std::size_t T = p.radius.size() - 1;
                        // Whether pushes (by the problem's ticks) meet all limits, and the game then ends the hit's tick at the wall.
                        const auto game_keeps = [&](const std::vector<std::array<double, 2>>& pushes, double room) -> std::optional<bool> {
                            std::array<double, 2> at{}, moved{};
                            for (std::size_t t = 0; t <= T; ++t) {
                                for (std::size_t k = 0; k < 2; ++k) moved[k] = (t ? moved[k] * p.friction[t - 1] : 0.) + pushes[t][k];
                                if (t == T) break;
                                for (std::size_t k = 0; k < 2; ++k)
                                    if (at[k] += moved[k]; at[k] < p.low[k][t + 1] - room || at[k] > p.high[k][t + 1] + room) return std::nullopt;
                            }
                            if (at[b] + moved[b] < p.low[b][T + 1] - room || at[b] + moved[b] > p.high[b][T + 1] + room) return std::nullopt;
                            const TickProblem::Stop& s = p.stops.at(0);
                            if (const double past = s.direction * (at[a] + moved[a] - s.plane); past < s.past - room || past > s.most + room) return std::nullopt;
                            const Vector from{at[0] + problem.origin[0], 1., at[1] + problem.origin[1]};
                            const Motion end = game.move(from, {moved[0], -.0784, moved[1]}, true, false, game.every_face());
                            return !end.stepped && std::abs(end.position[2 * a] - h.plane) < 1e-6 && std::abs(end.position[2 * b] - from[2 * b] - moved[b]) < 1e-9;
                        };
                        const std::int64_t solves = c.solver.solves();
                        const ListSolver::Unstepped found = c.solver.unstepped(moves, arrival, speed, more, *path);
                        EXPECT_LE(c.solver.solves() - solves, 42);
                        ++(found.path ? paths : found.none ? none : open);
                        if (found.path) {
                            std::vector<std::array<double, 2>> pushes{{found.path->stood[0] - problem.origin[0], found.path->stood[1] - problem.origin[1]}, found.path->stepped};
                            pushes.insert(pushes.end(), found.path->pushes.begin(), found.path->pushes.end());
                            EXPECT_EQ(std::optional(true), game_keeps(pushes, 1e-7));
                        }
                        for (int sample = 0; sample < 2000; ++sample) {
                            std::vector<std::array<double, 2>> pushes(T + 1);
                            for (std::size_t k = 0; k < 2; ++k) pushes[0][k] = any(p.low[k][1], p.high[k][1]), pushes[1][k] = any(p.low[k][2], p.high[k][2]) - pushes[0][k];
                            if (std::hypot(pushes[1][0], pushes[1][1]) > p.radius[1]) continue;
                            for (std::size_t t = 2; t <= T; ++t) {
                                const double angle = any(0., 2 * kPi), far = p.radius[t] * std::sqrt(any(0., 1.));
                                pushes[t] = {far * std::cos(angle), far * std::sin(angle)};
                            }
                            if (!game_keeps(pushes, 0.).value_or(false)) continue;
                            ++kept_at_random;
                            EXPECT_FALSE(found.none);
                        }
                    }
        }
    }
    EXPECT_GT(paths, 50);
    EXPECT_GT(none, 50);
    EXPECT_LT(open * 20, paths + none);
    EXPECT_GT(kept_at_random, 1000);
}

TEST(BackwardWallHitTests, ARealTickAtALowWallIsNeverSaidToBeNone) {
    // A low wall X+ of the start with a taller one beside it, and something that changes what the lifted player meets on a part of the way.
    // `half`: the taller wall is half a block high, and a ceiling .3 over the head covers the start up to x = .4. From under it the lift is too
    // low for that wall, from in front of it it is over both. `behind`: .1 behind the low wall stands a tall one, which ends the lifted
    // player's x. Ticks from many places and speeds that the game ends at the low wall: held close to each, some hit has a path that the
    // game ends there too. Asked from anywhere, as the search does, every hit gets a clear path.
    const std::vector<std::pair<std::string, std::array<double, 6>>> half{{"start", {0, 0, -3, 1, 1, 2}}, {"low", {1, 1, -3, 2, 1.1875, 0}}, {"half", {1, 1, 0, 2, 1.5, 2}}, {"ceiling", {-2, 3.1, -3, .1, 4, 2}}, {"goal", {-6, 0, -2, -4, 1, 2}}},
        behind{{"start", {0, 0, -3, 1, 1, 2}}, {"low", {1, 1, -3, 1.1, 1.1875, 0}}, {"tall", {1, 1, 0, 2, 4, 2}}, {"behind", {1.1, 1, -3, 2, 4, 0}}, {"goal", {-6, 0, -2, -4, 1, 2}}};
    for (const auto& blocks : {half, behind}) {
        test::Random random(3);
        const auto any = [&](double low, double high) { return random.uniform(low, high); };
        Course c(course(blocks));
        const StaticScene game(scene_geometry(c.scene), c.scene.collision_scene.value());
        const int run = test::run_tick(c.all, c.all.start);
        const Arrival& arrival = c.all.place(c.all.start).arrivals.front();
        std::vector<PlaceMove::Hit> hits;
        for (const PlaceMove::Hit& h : c.hits.on_tick(c.all.move(run), 0))
            if (h.axis == 0 && h.direction == 1 && std::abs(h.plane - .7) < 1e-6) hits.push_back(h);
        int real = 0;
        for (int n = 0; n < 60000 && real < 200; ++n) {
            // A tick after one by `before`, of which .546 is left, with a push within a run tick's.
            const std::array<double, 2> at{.7 - any(.001, .45), -.3 - any(.001, .3)}, before{any(.2, .49), any(0., .45)};
            if (std::hypot(before[0], before[1]) > .5) continue;
            const double angle = any(0., 6.283), push = .1273 * std::sqrt(any(0., 1.));
            const Vector from{at[0], 1., at[1]}, by{before[0] * .546 + push * std::cos(angle), -.0784, before[1] * .546 + push * std::sin(angle)};
            const Motion moved = game.move(from, by, true, false, game.every_face());
            // Only ticks that get past the taller wall's plane: there the lifted player loses z.
            if (game.inside(from, game.every_face()) || moved.stepped || !moved.blocked_x || moved.blocked_z || std::abs(moved.position[0] - .7) > 1e-6 || at[0] + by[0] < .702 || at[1] + by[2] < -.298) continue;
            ++real;
            std::vector<Limit> close(4);
            for (const int axis : {0, 1}) {
                const auto a = static_cast<std::size_t>(axis);
                close[a].axis = close[2 + a].axis = axis, close[2 + a].state = -1;
                close[a].low = at[a] - .002, close[a].high = at[a] + .002;
                close[2 + a].low = at[a] - before[a] - .002, close[2 + a].high = at[a] - before[a] + .002;
            }
            EXPECT_TRUE(std::any_of(hits.begin(), hits.end(), [&](const PlaceMove::Hit& h) {
                const std::vector<int> moves{c.lister.with_hit(run, h)};
                const std::optional<Path> any_path = c.solver.solve(moves, arrival, .5, close);
                if (!any_path) return false;
                const std::optional<Path> path = c.solver.unstepped(moves, arrival, .5, close, *any_path).path;
                if (!path) return false;
                const auto& p = path->positions.at(0);
                const auto carried = path->carried();
                const Motion is = game.move({p[0], 1., p[1]}, {carried[0] + path->pushes[0][0], -.0784, carried[1] + path->pushes[0][1]}, true, false, game.every_face());
                return !is.stepped && is.blocked_x;
            })) << blocks.at(3).first << ": from " << at[0] << " " << at[1] << " by " << by[0] << " " << by[2];
        }
        EXPECT_GT(real, 10) << blocks.at(3).first;
        for (const PlaceMove::Hit& h : hits) {
            ListRepair wanted;
            wanted.moves = {c.lister.with_hit(run, h)}, wanted.begin = {c.all.start, kFastest}, wanted.unfinished = true;
            EXPECT_EQ(Verdict::clear, repair_list(c.scene, c.all, c.solver, wanted, nothing).verdict) << blocks.at(3).first << ": " << in_words(h);
        }
    }
}

TEST(BackwardWallHitTests, AHitBelowAFloorIsPastTheEndOfIt) {
    // Round the corner of a wall half a block higher than the start, by a corner jump cancel, and down against the wall's Z+ side on
    // the tick behind. Over the start's floor still, the player would step up onto the wall on that tick instead: it has to end by
    // then, X- of its edge.
    const auto repaired = [](double begins) {
        Course c(course({{"start", {begins, 0, 0, 3, 1, 3}}, {"wall", {0, -2, -8, 1, 1.5, 0}}, {"goal", {-3, -3, -1, 0, -1.5, 3}}}, {2., 2.}));
        const int cancel = c.named("start", "goal", "corner jump cancel").front();
        for (const PlaceMove::Hit& h : c.hits.on_tick(c.all.move(cancel), 1)) {
            if (h.axis != 1 || std::abs(h.plane - .3) > 1e-6) continue;
            ListRepair wanted;
            wanted.moves = {c.lister.with_hit(cancel, h)}, wanted.begin = {c.all.start, kFastest};
            return repair_list(c.scene, c.all, c.solver, wanted, nothing);
        }
        throw std::out_of_range("no hit on that side");
    };
    EXPECT_EQ(Verdict::hits, repaired(.875).verdict);  // from X+ of the wall that is farther than any tick goes
    const RepairedList past = repaired(1.2);
    ASSERT_EQ(Verdict::clear, past.verdict) << past.undecided_by;
    EXPECT_LT(past.path->positions.at(1)[0], .9);
}

TEST(BackwardWallHitTests, PartsThatTouchAreOneWallAndAGapPartsThem) {
    Course c(course({{"start", {-3, 0, -2, 1, 1, 2}}, {"a", {-3, 1, 2, -2, 4, 3}}, {"b", {-2, 1, 2, -1, 3, 3}}, {"c", {0, 1, 2, 1, 4, 3}}, {"goal", {3, 0, -2, 5, 1, 2}}}));
    std::vector<std::array<double, 2>> along;
    for (const PlaceMove::Hit& h : c.hits.on_tick(c.all.move(test::run_tick(c.all, c.all.start)), 0))
        if (h.axis == 1 && h.direction == 1) along.push_back({h.low, h.high});
    const std::vector<std::array<double, 2>> expected{{-3.3, -.7}, {-.3, 1.3}};
    ASSERT_EQ(expected.size(), along.size());
    for (std::size_t i = 0; i < expected.size(); ++i) {
        EXPECT_NEAR(expected[i][0], along[i][0], 1e-6);  // half the player's width is a float
        EXPECT_NEAR(expected[i][1], along[i][1], 1e-6);
    }
}

TEST(BackwardWallHitTests, HeightsThatShareTheirWallsHaveTheSameOnes) {
    // Beside the way, blocks whose tops and undersides are right at the heights of a jump's ticks on its way up. On the way down its feet
    // are between two of them. Asked after all other ticks each has the walls it has when asked first, and in mid-air those are the
    // ones at its exact height.
    const auto beside = [](const std::vector<double>& heights) {
        std::vector<std::pair<std::string, NumBox>> blocks{{"start", {-9, 0, -2, 1, 1, 2}}, {"goal", {3, 0, -2, 5, 1, 2}}};
        for (std::size_t i = 0; i < heights.size(); ++i) {
            const double x = -9. + static_cast<double>(i), y = heights[i];  // too far apart for their sides to be one wall
            blocks.push_back({"top" + std::to_string(i), {x, y - 1, 2, x + .25, y, 3}});
            blocks.push_back({"under" + std::to_string(i), {x, y, -3, x + .25, y + 1, -2}});
        }
        return course(blocks);
    };
    std::vector<double> heights;
    {
        const Course c(beside({}));
        const std::vector<double> feet = c.all.move(c.named("start", "goal", "jump").front()).choice->profile.position;
        heights.assign(feet.begin() + 2, feet.begin() + 5);
    }
    Course c(beside(heights));
    const auto same = [](const PlaceMove::Hit& a, const PlaceMove::Hit& b) { return !(a < b) && !(b < a); };
    std::set<double> ends, right_at_one;
    for (const Face& f : scene_geometry(c.scene).all_faces())
        if (f.axis != 1)
            for (const Rect& r : f.cover) ends.insert({r[f.axis == 0 ? 0 : 1], r[f.axis == 0 ? 2 : 3]});
    int in_the_air = 0;
    std::vector<int> moves = c.all.out_of[static_cast<std::size_t>(c.all.start)];
    for (int pass = 0; pass < 2; ++pass, std::reverse(moves.begin(), moves.end())) {  // whichever of the heights comes first
        const auto none_asked = [&] { return WallHits(c.scene, c.lister, c.solver, [](int) { return kFastest; }, nothing, nothing); };
        WallHits after_others = none_asked();
        for (const int id : moves) {
            const PlaceMove& m = c.all.move(id);
            const Profile& p = m.choice->profile;
            for (std::int64_t t = 0; t < m.ticks; ++t) {
                const auto s = static_cast<std::size_t>(t);
                const std::vector<PlaceMove::Hit> hits = after_others.on_tick(m, t), first = none_asked().on_tick(m, t);
                ASSERT_TRUE(std::equal(hits.begin(), hits.end(), first.begin(), first.end(), same)) << m.name << " tick " << t << " to " << p.position[s + 1];
                if (p.grounded[s] || p.grounded[s + 1] || !p.case_events.empty()) continue;
                const double feet = p.position[s + 1];
                std::set<std::tuple<int, int, double>> planes, there;
                for (const PlaceMove::Hit& h : hits) planes.insert({h.axis, h.direction, h.plane});
                for (const Face& f : scene_geometry(c.scene).all_faces())
                    for (std::size_t k = 0; f.axis != 1 && !f.floor_edge && k < f.cover.size(); ++k) {
                        const std::size_t y = f.axis == 0 ? 0 : 1;
                        const double low = f.cover[k][y], high = f.cover[k][y + 2];
                        if ((low < feet && feet < high) || (feet == low && f.closed[k][y]) || (feet == high && f.closed[k][y + 2]))
                            there.insert({f.axis == 0 ? 0 : 1, static_cast<int>(-f.sign), f.plane});
                    }
                ASSERT_EQ(there, planes) << m.name << " tick " << t << " to " << feet;
                ++in_the_air;
                if (ends.count(feet)) right_at_one.insert(feet);
            }
        }
    }
    EXPECT_GT(in_the_air, 50);
    EXPECT_EQ(heights.size(), right_at_one.size());
}

TEST(BackwardWallHitTests, AMoveWithAHitIsOnlyOfferedWhatItLeavesFree) {
    // In an inner corner, a run tick that hits the wall facing x: on that tick still the one facing z, but neither another facing x nor
    // both of the corner. On the run tick behind it, all of them.
    Course c(into_an_inner_corner());
    const int run = c.named("start", "start", "run").front();
    const auto axes = [&](int move, std::int64_t tick) {
        std::set<int> out;
        for (const PlaceMove::Hit& h : c.hits.on_tick(c.all.move(move), tick)) out.insert(h.axis);
        return out;
    };
    const std::vector<PlaceMove::Hit> walls = c.hits.on_tick(c.all.move(run), 0);
    const auto facing_x = std::find_if(walls.begin(), walls.end(), [](const PlaceMove::Hit& h) { return h.axis == 0 && std::abs(h.plane - .7) < 1e-6; });
    ASSERT_NE(walls.end(), facing_x);
    const int with = c.lister.with_hit(run, *facing_x);
    EXPECT_EQ((std::set<int>{0, 1}), axes(run, 0));
    EXPECT_EQ((std::set<int>{1}), axes(with, 0));
    std::set<std::vector<int>> first, second;  // the axes of the hits each tick then has
    for (const Rescue& r : c.hits.in_reach({with, run}, {c.all.start, kFastest})) {
        std::vector<int> on;
        for (const PlaceMove::Hit& h : c.all.move(r.with).hits) on.push_back(h.axis);
        (r.at == 0 ? first : second).insert(on);
    }
    EXPECT_EQ((std::set<std::vector<int>>{{0, 1}}), first);
    EXPECT_EQ((std::set<std::vector<int>>{{0}, {1}, {0, 1}}), second);
}

TEST(BackwardWallHitTests, NobodyHitsASideAndLandsPastIt) {
    // Down onto a face with a whole block more beside it: the landing tick may end against that block's side. Onto the block itself no
    // tick may, whose landing lies past the side, but one before the feet are over it.
    Course c(course({{"start", {-2, 0, -2, 1, 1, 2}}, {"low", {3, 0, -2, 5, 1, 2}}, {"goal", {5, 0, -2, 7, 2, 2}}}));
    const auto possible = [&](const std::string& onto, bool landing_tick) {
        int out = 0;
        for (const int jump : c.named("start", onto, "jump"))
            for (std::int64_t t = 0; t < c.all.move(jump).ticks; ++t)
                for (const PlaceMove::Hit& h : c.hits.on_tick(c.all.move(jump), t))
                    if (h.axis == 0 && std::abs(h.plane - 4.7) < 1e-6 && (t + 1 == c.all.move(jump).ticks) == landing_tick)
                        out += c.solver.possible({c.lister.with_hit(jump, h)}, {c.all.start, kFastest});
        return out;
    };
    EXPECT_GT(possible("low", true), 0);
    EXPECT_EQ(0, possible("goal", true));
}

TEST(BackwardWallHitTests, AMoveBackPastItsOwnFaceIsOnlyListedWithHits) {
    // Off the start's far side, against the wall behind the gap and back to a goal under and before the start.
    const Scene scene = course({{"start", {-1, 0, -1, 1, 1, 1}}, {"wall", {3, -20, -3, 4, 5, 3}}, {"goal", {-6, -20, -3, -2, -19, 3}}});
    const auto backward = [&](bool every) {
        Course c(scene, every);
        int out = 0;
        for (const PlaceMove& m : c.all.moves) {
            const bool off_the_far_side = std::any_of(m.limits.begin(), m.limits.end(), [](const Limit& l) { return l.axis == 0 && l.low > 1.29 && l.low < 1.31; });
            out += m.to == c.all.goal && off_the_far_side;
        }
        return out;
    };
    EXPECT_EQ(0, backward(false));
    EXPECT_GT(backward(true), 0);
}

// Whether a tick of the move has both walls of an inner corner.
bool hits_a_corner(const PlaceMove& move) {
    for (std::size_t i = 1; i < move.hits.size(); ++i)
        if (move.hits[i].tick == move.hits[i - 1].tick) return true;
    return false;
}

TEST(BackwardWallHitTests, BothWallsOfAnInnerCornerStopThePlayerInOneTick) {
    // A run tick from many places and speeds: a hit on both walls is asked for where the game stops the player on both, so not once the
    // wall facing z ends before the other's plane.
    for (const double gap : {0., .7}) {
        Course c(into_an_inner_corner(gap));
        const StaticScene game(scene_geometry(c.scene), c.scene.collision_scene.value());
        int both = 0, one = 0;
        for (const double x : {.1, .4, .69})
            for (const double z : {.1, .4, .69})
                for (const double by : {.1, .35, .65}) {
                    const Motion moved = game.move({x, 1., z}, {by, -.0784, by}, true, false, game.every_face());
                    both += moved.blocked_x && moved.blocked_z, one += moved.blocked_x != moved.blocked_z;
                }
        int corners = 0;
        for (const int run : c.named("start", "start", "run"))
            for (const Rescue& r : c.hits.in_reach({run}, {c.all.start, kFastest})) corners += hits_a_corner(c.all.move(r.with));
        EXPECT_EQ(gap == 0., both > 0);
        EXPECT_EQ(gap == 0., corners > 0);
        EXPECT_GT(one, 0);
    }
}

// Every hit, and every two on the walls of one tick, that make a failing run work, each asked by itself: possible from some way to arrive,
// with a clear path.
std::set<std::pair<std::size_t, int>> one_by_one(Course& c, const std::vector<int>& run, const Begin& begin) {
    std::set<std::pair<std::size_t, int>> out;
    for (std::size_t j = 0; j < run.size(); ++j)
        for (std::int64_t t = 0; t < c.all.move(run[j]).ticks; ++t) {
            std::vector<int> asked;
            const std::vector<PlaceMove::Hit> walls = c.hits.on_tick(c.all.move(run[j]), t);
            for (const PlaceMove::Hit& h : walls) {
                asked.push_back(c.lister.with_hit(run[j], h));
                for (const PlaceMove::Hit& other : walls)
                    if (h.axis == 0 && other.axis == 1) asked.push_back(c.lister.with_hit(c.lister.with_hit(run[j], h), other));
            }
            for (const int move : asked) {
                std::vector<int> with = run;
                with[j] = move;
                if (!c.solver.possible(with, begin)) continue;
                ListRepair wanted;
                wanted.moves = with, wanted.begin = begin, wanted.unfinished = true;
                if (repair_list(c.scene, c.all, c.solver, wanted, nothing).verdict == Verdict::clear) out.insert({j, with[j]});
            }
        }
    return out;
}

TEST(BackwardWallHitTests, ARunIsRescuedByEveryHitThatDoesAskedByItself) {
    // Rows of one and two moves that fail, from anywhere on their first place and from the player's own start. The small questions leave
    // out no hit, and what comes back is possible at least: a repair that ends undecided counts as working.
    int impossible = 0, always_hit = 0, made_to_work = 0, only_in_the_open = 0, corners = 0;
    std::int64_t proven = 0;
    for (const Scene& scene : {stopped_in_the_air(), into_the_wall_first(), round_the_corner(), into_an_inner_corner()}) {
        Course c(scene, false);
        c.fastest = test::fastest(c.all);
        std::vector<std::vector<int>> runs;
        for (int id = 0; id < static_cast<int>(c.all.moves.size()); ++id) runs.push_back({id});
        for (std::size_t i = 0; i < runs.size(); ++i)
            if (runs[i].size() < 2)
                for (const int next : c.all.out_of[static_cast<std::size_t>(c.all.move(runs[i].back()).to)]) runs.push_back(runs[i]), runs.back().push_back(next);
        for (std::size_t i = 0; i < runs.size(); ++i)
            for (const bool players : {false, true}) {
                const std::vector<int>& run = runs[i];
                const int place = c.all.move(run.front()).from;
                if (players && place != c.all.start) continue;
                const Begin begin = players ? players_begin(c.all) : Begin{place, c.fastest[static_cast<std::size_t>(place)]};
                const bool possible = c.solver.possible(run, begin);
                if (possible) {
                    ListRepair wanted;
                    wanted.moves = run, wanted.begin = begin, wanted.unfinished = true;
                    if (repair_list(c.scene, c.all, c.solver, wanted, nothing).verdict != Verdict::hits) continue;
                }
                ++(possible ? always_hit : impossible);
                EXPECT_FALSE(c.hits.hopeless(run, begin));  // not asked yet
                std::set<std::pair<std::size_t, int>> by;
                for (const Rescue& r : c.hits.rescue(run, begin)) {
                    by.insert({r.at, r.with});
                    EXPECT_TRUE(c.solver.possible(rescued(run, r), begin));
                }
                const auto clear = one_by_one(c, run, begin);
                EXPECT_TRUE(std::includes(by.begin(), by.end(), clear.begin(), clear.end())) << in_words(c.all, run);
                EXPECT_EQ(by.empty(), c.hits.hopeless(run, begin));
                // Without the walls no hit is left out either, and more may work.
                std::set<std::pair<std::size_t, int>> open;
                for (const Rescue& r : c.hits.in_open_air(run, begin)) open.insert({r.at, r.with});
                EXPECT_TRUE(std::includes(open.begin(), open.end(), by.begin(), by.end())) << in_words(c.all, run);
                only_in_the_open += open.size() > by.size();
                for (const auto& [at, move] : clear) corners += hits_a_corner(c.all.move(move));
                made_to_work += !clear.empty();
            }
        proven += c.hits.counts().proven;
    }
    EXPECT_GT(proven, 100);  // so the hits left out by an earlier one's proof were compared too
    EXPECT_GT(impossible, 20);
    EXPECT_GT(always_hit, 5);
    EXPECT_GE(made_to_work, 3);
    EXPECT_GT(only_in_the_open, 0);
    EXPECT_GT(corners, 0);
}

TEST(BackwardWallHitTests, NoHitArrivesFasterThanTheRaisedLimit) {
    // Every move onto each place with each hit in it, or both of an inner corner, started as fast as the place before allows and pushed to
    // arrive as fast as it can, in many directions.
    int faster_than_half = 0, corners = 0;
    for (const Scene& scene : {stopped_in_the_air(), into_an_inner_corner()}) {
        Course c(scene, false);
        c.fastest = test::fastest(c.all);
        c.hits.raise(c.fastest, {}, {});
        const int moves = static_cast<int>(c.all.moves.size());
        for (int id = 0; id < moves; ++id) {
            const int from = c.all.move(id).from, to = c.all.move(id).to;
            if (to == c.all.goal) continue;
            const double start = c.fastest[static_cast<std::size_t>(from)], limit = c.fastest[static_cast<std::size_t>(to)];
            for (std::int64_t t = 0; t < c.all.move(id).ticks; ++t) {
                const std::vector<PlaceMove::Hit> walls = c.hits.on_tick(c.all.move(id), t);
                std::vector<int> asked;
                for (const PlaceMove::Hit& h : walls) {
                    asked.push_back(c.lister.with_hit(id, h));
                    for (const PlaceMove::Hit& other : walls)
                        if (h.axis == 0 && other.axis == 1) asked.push_back(c.lister.with_hit(c.lister.with_hit(id, h), other));
                }
                for (const int move : asked)
                    for (const Arrival& arrival : c.all.place(from).arrivals)
                        for (int direction = 0; direction < 8; ++direction) {
                            const auto [verdict, speed] = most_speed(c.all, move, arrival, start, direction * kPi / 4);
                            if (verdict != TickVerdict::feasible) continue;
                            EXPECT_LE(speed, limit + 1e-6) << c.all.move(move).name;
                            faster_than_half += speed > limit / 2;
                            corners += hits_a_corner(c.all.move(move));
                        }
            }
        }
    }
    EXPECT_GT(faster_than_half, 0);
    EXPECT_GT(corners, 0);
}

BackwardResult search(const Scene& scene, bool wall_hits) {
    BackwardOptions options;
    options.wall_hits = wall_hits, options.weaker_presses = false;
    return search_backward(scene, ends(scene), options, {test::weakened(1.), nothing, nothing, {}});
}

TEST(BackwardWallHitTests, AHitSavesTicks) {
    struct Case {
        Scene scene;
        std::int64_t without, with;
    };
    for (const Case& c : {Case{stopped_in_the_air(), 17, 16}, Case{into_the_wall_first(), 21, 17}, Case{round_the_corner(), 27, 26}, Case{into_the_wall_under_a_ceiling(), 16, 14},
                          Case{into_an_inner_corner(), 24, 15}, Case{along_a_half_block(false), 24, 14}, Case{along_a_half_block(true), 24, 14},
                          Case{course(two_ceilings(true, true, false, .9375, false), {.6, .4}, {.3, .4}), 12, 9}, Case{course(two_ceilings(true, true, false, .9375, true), {.4, .6}, {.4, .3}), 12, 9}}) {
        const BackwardResult without = search(c.scene, false), with = search(c.scene, true);
        ASSERT_TRUE(without.route);
        ASSERT_TRUE(with.route);
        EXPECT_EQ(c.without, without.route->ticks);
        EXPECT_EQ(c.with, with.route->ticks);
        EXPECT_EQ(0, without.wall_hits.runs);
        const std::vector<int>& moves = with.route->moves;
        EXPECT_TRUE(std::any_of(moves.begin(), moves.end(), [&](int id) { return !with.moves.move(id).hits.empty(); }));
        EXPECT_TRUE(test::replays(c.scene, *with.route));
    }
}

TEST(BackwardWallHitTests, AHitAtALowWallNobodyCanSettleIsntFollowed) {
    // Two small random scenes on which the search never ended while such lists were followed.
    const std::vector<std::pair<Scene, std::int64_t>> scenes{
        {course({{"start", {0, -2, 0, 1, 1, 1}}, {"b1", {1, -1.5, -4, 2, 1.5, -3}}, {"b2", {0, -1, -1, 1, 2, 0}}, {"goal", {1, 1, 3, 2, 1.5, 4}}, {"b4", {1, 1.5, 2, 2, 3, 3}},
                 {"b5", {0, 1.5, 2, 1, 4, 3}}, {"low", {0, 2.8125, 0, 1, 3.3125, 1}}},
                {.7457184624864048, .5671077316909978}, {-.0047197938549488295, -.005054141984602156}), 28},
        {course({{"start", {0, .5, 0, 1, 1, 1}}, {"b1", {0, .5, 4, 1, 1, 5}}, {"goal", {1, 1, 3, 2, 2, 4}}, {"b3", {-1, 1.5, 4, 0, 3, 5}}, {"b4", {0, 3, 2, 1, 5.5, 3}},
                 {"b5", {1, .5, 2, 2, 3.5, 3}}, {"low", {0, 2.8125, 0, 1, 3.3125, 1}}},
                {.4108700131191311, .7963095043296666}, {.19768439740348112, .10945693311887528}), 26}};
    for (const auto& [scene, ticks] : scenes) {
        std::int64_t asked = 0;
        const auto check = [&] {
            if (++asked > 1'000'000) throw std::runtime_error("the search doesn't end");
        };
        BackwardOptions options;
        options.wall_hits = options.weaker_presses = true;
        const BackwardResult out = search_backward(scene, ends(scene), options, {test::weakened(1.), check, nothing, {}});
        ASSERT_TRUE(out.route);
        EXPECT_EQ(ticks, out.route->ticks);
    }
}

TEST(BackwardWallHitTests, WithoutAFailureNoHitIsPlanned) {
    // Two faces and a wall beside the way: the plain route is as fast as any, and it is the answer.
    const Scene scene = course({{"start", {-2, 0, -2, 1, 1, 2}}, {"goal", {3, 0, -2, 5, 1, 2}}, {"wall", {-2, 1, 2, 5, 4, 3}}});
    const BackwardResult without = search(scene, false), with = search(scene, true);
    ASSERT_TRUE(without.route);
    ASSERT_TRUE(with.route);
    EXPECT_EQ(without.route->ticks, with.route->ticks);
    for (const int id : with.route->moves) EXPECT_TRUE(with.moves.move(id).hits.empty());
}

}  // namespace
}  // namespace pkc::backward
