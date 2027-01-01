#include "support/backward_checks.hpp"

#include <algorithm>
#include <cmath>
#include <memory>
#include <variant>

#include "../../src/value_ops.hpp"
#include "pkc/gate.hpp"
#include "pkc/numerics/disk.hpp"
#include "pkc/scene/static_collision.hpp"
#include "pkc/search/application.hpp"
#include "pkc/search/repair.hpp"
#include "pkc/spatial/surfaces.hpp"
#include "pkc/validation/numerical.hpp"
#include "pkc/work.hpp"
#include "support/backward.hpp"
#include "support/random_player.hpp"

namespace pkc::test {
namespace {

using namespace backward;

constexpr int kChecks = 400000;  // a search without anything left to solve may still go on making rows for longer routes

BackwardResult run(const Scene& scene, const std::vector<std::string>& faces, const BackwardOptions& options, double strength, int solves) {
    BackwardServices services;
    services.full_strength = weakened(strength), services.pushes = weakened_pushes(strength);
    if (options.weaker_presses) {
        services.full_strength = [](const Problem& p) { return prove_full_strength(p, [] {}); };
        services.pushes = [](const TickProblem& ticks, const std::vector<double>& full) { return prove_full_strength(ticks, full, [] {}); };
    }
    services.check = [left = std::make_shared<int>(kChecks)] {
        if (!(*left)--) throw Timeout(Termination::deadline, "out of checks");
    };
    services.before_solve = [left = std::make_shared<int>(solves)] {
        if (!(*left)--) throw Timeout(Termination::deadline, "out of solves");
    };
    return search_backward(scene, faces, options, services);
}

bool finished(const BackwardResult& result) { return result.ending.termination != Termination::deadline; }

std::string ticks_of(const BackwardResult& result) { return result.route ? std::to_string(result.route->ticks) + " ticks" : "no route"; }

// The first tick the route stands on `face` with those anchors behind that its tick speaks of
// (docs/design/BACKWARD_SEARCH.md#faces-on-the-way).
std::optional<std::int64_t> first_on(const BackwardResult& result, const SearchedFace& face) {
    PlaceState at{result.moves.start, 0};
    std::int64_t tick = 0;
    for (const int id : result.route->moves) {
        const PlaceMove& move = result.moves.move(id);
        at = {move.to, anchor_after(result.moves, move, at.reached).value()};
        tick += move.ticks;
        const Place& place = result.moves.place(at.place);
        if (!place.pretend() && place.launch.face == face.face && (place.anchor >= 0 ? place.anchor - 1 : at.reached) == face.behind) return tick;
    }
    return std::nullopt;
}

std::string repaired_from(const PlaceMoves& all, const ListRepair& list) {
    return in_words(all, list.moves) + ", from " + all.place(list.begin.place).name();
}

// Whether `path` begins the way `arrival` lets it.
bool begins_by(const Arrival& arrival, const Path& path) {
    const auto within = [](const Rect& r, const std::array<double, 2>& at) {
        return r[0] - 1e-6 <= at[0] && at[0] <= r[2] + 1e-6 && r[1] - 1e-6 <= at[1] && at[1] <= r[3] + 1e-6;
    };
    return path.keeps == arrival.keeps && within(arrival.begin, path.positions.front()) && (!arrival.front || within(arrival.stood, path.stood));
}

struct Followed {
    int passed = 0, lost = 0;  // hits where one of the ways past fits the path, and where none does
};
// Repairs the list from scratch beside `path`, which is clear. As long as the repair held itself to nothing the path doesn't do, one
// of the ways past each hit has to fit the path too, or the repair leaves it out.
Followed follow(const Scene& scene, const PlaceMoves& all, ListSolver& solver, ListRepair list, const Path& path) {
    constexpr double kBesideAWall = 1.5e-4;  // a way stays 0.0001 off a side, and the path may be nearer
    Followed out;
    const auto fits = [&](const std::vector<Limit>& limits, double slack) {
        return std::all_of(limits.begin(), limits.end(), [&](const Limit& l) {
            const double at = (l.state < 0 ? path.stood : path.positions.at(static_cast<std::size_t>(l.state)))[static_cast<std::size_t>(l.axis)];
            return l.low - slack <= at && at <= l.high + slack;
        });
    };
    list.unfinished = false;
    list.observe_ways = [&](const Arrival& arrival, const std::vector<Limit>& held, const std::vector<std::vector<Limit>>& ways) {
        if (!begins_by(arrival, path) || !fits(held, 0.)) return;
        const bool past = std::any_of(ways.begin(), ways.end(), [&](const auto& way) { return fits(way, kBesideAWall); });
        ++(past ? out.passed : out.lost);
    };
    repair_list(scene, all, solver, list, [] {});
    return out;
}

void attack(const Scene& scene, const PlaceMoves& all, ListSolver& solver, const ListRepair& list, std::mt19937& random, int times, Attacked& out) {
    if (!solver.possible(list.moves, list.begin)) return;
    ++out.tried;
    const bool hits = repair_list(scene, all, solver, list, [] {}).verdict == Verdict::hits;
    out.hit += hits;
    const std::optional<Path> path = path_past_the_hits(scene, all, solver, list, random, times);
    if (!path) return;
    const Followed followed = follow(scene, all, solver, list, *path);
    out.passed += followed.passed;
    if (hits) out.wrong.push_back("always hits, but it has a clear path: " + repaired_from(all, list));
    if (followed.lost) out.wrong.push_back("no way past a hit fits a clear path: " + repaired_from(all, list));
}

}  // namespace

Solved solve_backward(const Value& fixture, int solves, const std::string& worker) {
    Object task = fields(fixture);
    Object settings = fields(get_or_null(task, "settings"));
    put(settings, "work_only", boolean(true));
    put(task, "settings", object(settings));
    SolveCaseOptions options;
    options.search = SearchDirection::backward;
    options.max_solver_calls = solves;
    options.worker = worker;
    const SolvedCase solved = solve_case(object(task), options);
    const Object& result = fields(solved.result);
    const Value& best = at(result, "best");
    Solved out;
    out.finished = !is_null(best) || as_text(at(result, "termination")) == "search_exhausted";
    if (!is_null(best)) out.ticks = std::get<std::int64_t>(at(fields(at(fields(best), "plan")), "ticks").data);
    for (const Value& check : is_null(solved.validation) ? Array{} : items(solved.validation)) out.replays = is_truthy(at(fields(check), "passed"));
    return out;
}

Value without_anchors(const Value& fixture) {
    Object task = fields(fixture);
    Object search = fields(at(task, "anchorSearch"));
    put(search, "anchors", array({}));
    put(task, "anchorSearch", object(search));
    return object(task);
}

bool replays(const Scene& scene, const BackwardRoute& route) {
    RouteBest best;
    best.candidate = route.candidate;
    best.plan = route.plan;
    best.route = route.route;
    return replay_witness(scene, best).passed;
}

std::function<FullStrengthProof(const Problem&)> weakened(double strength) {
    return [strength](const Problem& problem) {
        RelaxedServices services;
        services.full = [](const Problem&, double, bool, const std::function<void(const Candidate&)>&) { return NumericalResult{}; };
        services.answer = [](const std::string&, const std::string&) -> const NumericalResult* { return nullptr; };
        services.remember = [](const std::string&, const std::string&, const NumericalResult&) {};
        Problem weaker = problem;
        for (double& push : weaker.magnitude) push *= strength;
        NumericalResult result = relaxed_dispatch(weaker, INFINITY, false, DispatchMode::solve, {}, services);
        if (result.feasible && result.candidate) return FullStrengthProof{FullStrengthVerdict::possible, std::move(result.candidate)};
        const std::optional<DiskSpec> relaxed = disk_spec(weaker, {}, nullptr, true);
        const bool impossible = relaxed && solve_ticks(tick_problem(*relaxed)).verdict == TickVerdict::infeasible;
        return FullStrengthProof{impossible ? FullStrengthVerdict::impossible : FullStrengthVerdict::undecided, std::nullopt};
    };
}

PushProof weakened_pushes(double strength) {
    return [strength](const TickProblem& ticks, const std::vector<double>& full) {
        TickProblem weaker = ticks;
        for (std::size_t t = 0; t < full.size(); ++t)
            if (full[t] > 0.) weaker.radius[t] = full[t] * strength + kDiskAllowance;
        TickAnswer answer = solve_ticks(weaker);
        if (answer.verdict == TickVerdict::undecided) return FullStrengthPushes{};
        return FullStrengthPushes{answer.verdict == TickVerdict::feasible ? FullStrengthVerdict::possible : FullStrengthVerdict::impossible, std::move(answer.pushes)};
    };
}

BackwardOptions plain_search() {
    BackwardOptions out;
    out.solve_to_faces = out.remember_reasons = out.learn_failing = out.learn_full_strength = false;
    return out;
}

BackwardOptions eager_search() {
    BackwardOptions out;
    out.before_faces = 0;
    return out;
}

Compared compare_with_plain(const RandomCourse& course, double strength, int solves, bool wall_hits, bool weaker_presses) {
    const Scene scene = course.scene();
    const std::vector<std::string> faces = course.faces(scene);
    BackwardOptions without = plain_search(), with = eager_search();
    without.wall_hits = with.wall_hits = wall_hits, without.weaker_presses = with.weaker_presses = weaker_presses;
    without.press_short_ticks = false;
    const BackwardResult plain = run(scene, faces, without, strength, solves);
    const BackwardResult eager = run(scene, faces, with, strength, solves);
    Compared out;
    out.finished = finished(plain) && finished(eager);
    if (!out.finished) return out;
    if (plain.route) out.ticks = plain.route->ticks;
    if (plain.route)
        for (const int id : plain.route->moves) out.hits += plain.moves.move(id).hits.size(), out.presses += plain.moves.move(id).presses.size();
    out.faces = static_cast<std::int64_t>(eager.faces.size()), out.open = static_cast<std::int64_t>(plain.open.size()) + plain.counts.routes_impossible;
    out.learned = eager.counts.runs_at_full_strength;
    if (ticks_of(plain) != ticks_of(eager)) out.wrong.push_back(ticks_of(eager) + ", the plain search " + ticks_of(plain));
    for (const BackwardResult* result : {&plain, &eager})
        if (result->route && !replays(scene, *result->route)) out.wrong.push_back("the replay fails: " + in_words(result->moves, result->route->moves));
    for (const SearchedFace& face : eager.faces) {
        const std::string known = face.face + " is known from tick " + std::to_string(face.tick) + " on, ";
        for (const BackwardResult* result : {&plain, &eager})
            if (result->route)
                if (const auto tick = first_on(*result, face); tick && *tick < face.tick)
                    out.wrong.push_back(known + "a route is there at " + std::to_string(*tick) + ": " + in_words(result->moves, result->route->moves));
        Scene there = scene;
        there.goal_face = face.face;
        std::vector<std::string> before(faces.begin(), faces.begin() + face.behind + 1);
        before.push_back(face.face);
        const BackwardResult alone = run(there, before, without, strength, solves);
        // It may be later: with the face as its goal it leaves out who was there before.
        if (alone.route && alone.route->ticks < face.tick) out.wrong.push_back(known + "a search of its own gets there in " + ticks_of(alone));
    }
    return out;
}

Played compare_with_plays(const RandomCourse& course, int tries, int solves) {
    const Scene scene = course.scene();
    const BackwardResult searched = run(scene, course.faces(scene), eager_search(), 1., solves);
    Played out;
    out.finished = finished(searched);
    if (searched.route) out.ticks = searched.route->ticks;
    const std::optional<Play> play = fastest_play(course, scene, tries);
    if (play) out.played = play->ticks();
    if (out.finished && play && (!out.ticks || play->ticks() < *out.ticks)) out.wrong.push_back("the search has " + ticks_of(searched) + ", a play " + to_text(*play));
    return out;
}

bool strictly_clear(const Scene& scene, ListSolver& solver, const ListRepair& list, const Path& path) {
    const SceneGeometry& geometry = scene_geometry(scene);
    SolveHooks hooks;
    hooks.check_scene = [](const SceneGeometry& g, const CollisionScene& s, const SceneCheckRequest& r, double seconds) { return check_scene(g, s, r, seconds); };
    for (const Arrival& arrival : solver.arrivals(list.begin)) {
        if (!begins_by(arrival, path)) continue;
        std::optional<ListProgram> program = solver.program(list.moves, arrival, path);
        if (!program) continue;
        const Candidate candidate = candidate_of(*program, arrival, path);
        const Profile& profile = program->program.profile;
        try {
            if (!missing_floor(geometry, profile, arrival.over, candidate) && !takeoff_ceiling(geometry, profile, candidate, program->ready.vertical) &&
                check_geometry(geometry, scene.collision_scene.value(), program->ready.plan, candidate, program->ready.vertical, hooks, INFINITY).feasible)
                return true;
        } catch (const StartHasNoPlace&) {}  // the tick in front begins where no player can be: that is left to the move in front
    }
    return false;
}

std::optional<Path> path_past_the_hits(const Scene& scene, const PlaceMoves& all, ListSolver& solver, ListRepair list, std::mt19937& random, int times) {
    const auto below = [&](std::size_t n) { return static_cast<std::size_t>(random() % n); };
    const auto part = [&] { return static_cast<double>(below(1000)) / 1000.; };
    const std::vector<Arrival>& arrivals = solver.arrivals(list.begin);
    list.unfinished = false, list.way_tries = 60, list.tries = 0;
    for (int i = 0; i < times; ++i) {
        const std::optional<Path> first = solver.solve(list.moves, arrivals.at(below(arrivals.size())), list.begin.speed);
        if (!first) continue;
        const std::size_t ticks = first->positions.size() - 1;
        list.way.clear();
        for (std::size_t rows = 1 + below(3); rows--;) {
            const std::size_t state = 1 + below(ticks), axis = below(2);
            const bool less = below(2);
            const double by = 1.5 * part(), share = part();
            ConstraintRow row;
            row.name = "elsewhere", row.mode = axis ? ConstraintMode::z : ConstraintMode::x;
            row.cmp = less ? Comparison::less_equal : Comparison::greater_equal;
            row.rhs = first->positions[state][axis] + (less ? -by : by) * share;
            row.t1 = static_cast<std::int64_t>(state) - static_cast<std::int64_t>(ticks);
            list.way.push_back(row);
        }
        const RepairedList repaired = repair_list(scene, all, solver, list, [] {});
        if (repaired.verdict == Verdict::clear && strictly_clear(scene, solver, list, *repaired.path)) return repaired.path;
    }
    return std::nullopt;
}

Attacked attack_jumps(const RandomCourse& course, int times) {
    Attacked out;
    const Scene scene = course.scene();
    const PlaceMoves all = every_move(scene, course.faces(scene));
    ListSolver solver(scene, all);
    std::mt19937 random(7);
    for (const int id : moves_between(all, all.start, all.goal)) {
        if (all.move(id).name != "jump") continue;
        for (const int runs : {0, 2, 5}) {
            ListRepair list;
            list.moves.assign(static_cast<std::size_t>(runs), run_tick(all, all.start));
            list.moves.push_back(id);
            list.begin = {all.start, kFastest};
            attack(scene, all, solver, list, random, times, out);
        }
    }
    return out;
}

Attacked attack_moves(const Scene& scene, const std::vector<std::string>& anchors, std::size_t step, int times) {
    Attacked out;
    const PlaceMoves all = every_move(scene, anchors);
    ListSolver solver(scene, all);
    std::mt19937 random(7);
    for (std::size_t id = 0; id < all.moves.size(); id += step) {
        ListRepair list;
        list.moves = {static_cast<int>(id)}, list.begin = {all.moves[id].from, kFastest};
        attack(scene, all, solver, list, random, times, out);
    }
    return out;
}

}  // namespace pkc::test
