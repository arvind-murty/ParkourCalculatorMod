// A list's repair by the solver's loop, with an open start.
#include "pkc/search/backward/list_repair.hpp"

#include <algorithm>
#include <cmath>
#include <exception>
#include <functional>
#include <map>
#include <memory>
#include <stdexcept>
#include <utility>
#include <variant>

#include "../../constraints/variant_state.hpp"
#include "../../scene/records.hpp"
#include "../../schema.hpp"
#include "../result_records.hpp"
#include "pkc/constraints/variants.hpp"
#include "pkc/envelopes.hpp"
#include "pkc/scene/static_collision.hpp"
#include "pkc/screen.hpp"
#include "pkc/search/repair.hpp"
#include "pkc/spatial/surfaces.hpp"
#include "pkc/validation/numerical.hpp"
#include "pkc/work.hpp"

namespace pkc::backward {
namespace {

// The scene's own face table as the loop wants it: the scene outlives the loop.
std::shared_ptr<const SceneGeometry> borrowed(const SceneGeometry& geometry) {
    return std::shared_ptr<const SceneGeometry>(std::shared_ptr<void>(), &geometry);
}

// The repair's rows as limits of the list, whose first state is the program's state `lead`.
std::vector<Limit> as_limits(const std::vector<ConstraintRow>& rows, std::int64_t lead) {
    std::vector<Limit> out;
    for (const ConstraintRow& row : rows) {
        if (row.t2 || !row.t1 || !(row.mode == ConstraintMode::x || row.mode == ConstraintMode::z))
            fail("a repair's row links two ticks or isn't a position");
        out.push_back({row.mode == ConstraintMode::x ? 0 : 1, *row.t1 - lead, row.cmp == Comparison::less_equal ? -kOpen : row.rhs,
                       row.cmp == Comparison::greater_equal ? kOpen : row.rhs});
    }
    return out;
}

// The loop's root generator: no hit face yet, and the reach from anywhere the list may start.
std::unique_ptr<ConstraintVariants> root_generator(const SceneGeometry& geometry, const ListProgram& list, const Arrival& arrival,
                                                   const Begin& begin, const std::string& on, const Path& path) {
    Model model = analysis_model(list.ready, list.coefficients);
    const double moved = most_moved(arrival, begin.speed), most = arrival.front ? moved : moved * arrival.keeps;
    const Rect& from = arrival.front ? arrival.stood : arrival.begin;
    model.initial_intervals = {{{from[0], from[1]}, {from[2], from[3]}, {-most, -most}, {most, most}}};
    VariantInputs inputs;
    inputs.route = list.ready.route;
    inputs.profile = variant_profile(list.program.profile);
    inputs.geometry = borrowed(geometry);
    inputs.through = list.program.profile.duration;
    inputs.envelopes = reachable_envelopes(model, list.ready.vertical.y, std::nullopt);
    inputs.envelopes.model = std::move(model);
    std::vector<std::array<double, 2>> reference = path.positions;
    if (arrival.front) reference.insert(reference.begin(), path.stood);
    inputs.reference = std::move(reference);
    inputs.start_face = on;
    inputs.open_start = !begin.players_start;
    return std::make_unique<ConstraintVariants>(std::move(inputs), Obstacles{}, nullptr);
}

// Whether a hit in the first jump is left to the move in front of it: a wall the player may begin on either side of (owner,
// 2026-12-27). A top or an underside never waits.
bool waits(const SceneGeometry& geometry, const ConstraintVariants& root, const SceneCheck& hit) {
    const Face& wall = geometry.face(hit.clips->front().face);
    if (wall.axis == 1) return false;
    const SpaceBox& begin = root.envelopes().states.front();
    const Interval& reach = wall.axis == 0 ? begin.x : begin.z;
    return wall.sign > 0 ? reach[0] < wall.plane : reach[1] > wall.plane;
}

// The scene check from state `from` on.
SceneCheck check_from(const SceneGeometry& geometry, const CollisionScene& scene, const SceneCheckRequest& whole, std::int64_t from,
                      double seconds) {
    const auto rest = [&](auto list) {
        list.erase(list.begin(), list.begin() + static_cast<std::ptrdiff_t>(from));
        return list;
    };
    SceneCheckRequest part;
    part.positions = rest(whole.positions);
    part.movement = rest(whole.movement);
    part.expected_ground = rest(whole.expected_ground);
    for (SceneContact c : whole.contacts)
        if ((c.state -= from) > 0) part.contacts.push_back(std::move(c));
    if (whole.sneak) part.sneak = rest(*whole.sneak);
    if (whole.ladder_ticks) part.ladder_ticks = rest(*whole.ladder_ticks);
    if (whole.velocities) part.velocities = rest(*whole.velocities);
    if (whole.friction) part.friction = rest(*whole.friction);
    SceneCheck out = pkc::check_scene(geometry, scene, part, seconds);
    if (out.tick) *out.tick += from;
    return out;
}

// One list's repair from one arrival.
class ArrivalRepair {
public:
    ArrivalRepair(const Scene& scene, const PlaceMoves& all, ListSolver& solver, const ListRepair& list, const Arrival& arrival,
                  const std::function<void()>& check, int& tries, RepairedList& out)
        : geometry_(scene_geometry(scene)), collision_(scene.collision_scene.value()), all_(all), solver_(solver), list_(list),
          arrival_(arrival), check_(check), tries_(tries), out_(out), on_(all.place(list.begin.place).launch.face) {
        std::int64_t state = arrival.lead();
        for (const int id : list.moves) {
            for (const PlaceMove::Hit& h : all.move(id).hits) planned_.push_back({state + h.tick + 1, &h});
            state += all.move(id).ticks;
        }
    }

    // `way`: the rows to begin with (ListRepair::way), or none. The program gets each path's start as it is checked, nothing else,
    // so another repair can use it after.
    void run(ListProgram& program, const Path& first, const std::vector<ConstraintRow>& way) {
        program_ = &program;
        first_ = &first;
        const Profile& profile = program_->program.profile;
        root_ = root_generator(geometry_, *program_, arrival_, list_.begin, on_, first);
        first_landing_ = landing_segments(variant_profile(profile), profile.duration, on_).front().second;

        Route route = program_->ready.route;
        route.objective = {Axis::x, ObjectiveSense::maximize, {}, {}};
        route.guide_objective.reset();
        own_rows_ = route.constraints.size();
        for (ConstraintRow row : way) {
            *row.t1 += profile.duration;
            route.constraints.push_back(std::move(row));
        }

        SolveHooks hooks;
        hooks.check_scene = [this](const SceneGeometry& g, const CollisionScene& s, const SceneCheckRequest& r, double seconds) {
            return checked(g, s, r, seconds);
        };
        hooks.work_accepted = [this] { clear_ = last_, out_.way = last_rows_; };
        hooks.cancelled = [this] { return clear_.has_value() || tries_ <= 0; };

        RepairOptions options;
        options.seconds = options.candidate_seconds = INFINITY;  // the tries and `check` end it
        options.rank_equal_cost = true;
        options.ways_past = [this](const HitPoint& hit) {
            std::optional<Ways> ways = sides(hit);
            if (ways && list_.observe_ways) {
                std::vector<std::vector<Limit>> offered;
                for (const std::vector<ConstraintRow>& way : *ways) offered.push_back(as_limits(way, arrival_.lead()));
                const std::vector<ConstraintRow> held(hit.rows.begin() + static_cast<std::ptrdiff_t>(own_rows_), hit.rows.end());
                list_.observe_ways(arrival_, as_limits(held, arrival_.lead()), offered);
            }
            return ways;
        };
        // No hit is left to a move behind (defer_last_movement): it changes nothing about the ticks of these.
        options.missing_floor = arrival_.over;
        options.geometry = collision_;
        options.faces = borrowed(geometry_);
        options.vertical_check = [this](const Route&, const Profile&, const Plan&) { return program_->ready.vertical; };
        options.route_search = [this, &hooks](const Route& branch, const SolveHooks&, const RouteSearch&, bool) {
            try {
                return solved(branch, hooks);
            } catch (const Timeout&) {
                stopped_ = std::current_exception();
                throw;
            }
        };

        const SolveResult result = solve_contact_branches(route, hooks, options, root_.get());
        // The loop turns a Timeout into a result; the search needs it as it came.
        if (stopped_) std::rethrow_exception(stopped_);
        if (clear_) {
            out_.path = std::move(clear_);
            for (ConstraintRow& row : out_.way) *row.t1 -= profile.duration;
            out_.verdict = Verdict::clear;
            return;
        }
        if (result.status == NumericalStatus::error) fail("the repair of a list failed: " + result.error.value_or("?"));
        // A check that failed for another reason than a hit says nothing about the list.
        if (tries_ <= 0) out_.verdict = Verdict::undecided, out_.undecided_by = "out_of_tries", out_.undecided_at.reset();
        if (!result.contact_attempts || !out_.undecided_by.empty()) return;
        for (const ContactAttempt& a : *result.contact_attempts) {
            if (!a.reason || std::holds_alternative<RepairCheckReason>(*a.reason)) continue;
            out_.verdict = Verdict::undecided;
            out_.undecided_by = std::visit([](auto reason) { return std::string(codec::enum_name(reason)); }, *a.reason);
            if (a.geometry_check && a.geometry_check->tick) out_.undecided_at = *a.geometry_check->tick - arrival_.lead();
            return;
        }
    }

private:
    using Ways = std::vector<std::vector<ConstraintRow>>;

    // The ways past a hit: each side of what was hit the player can be on at that tick. Every path that doesn't meet it then is
    // on one of them, so none is left out. None when the path meets nothing of the face by these rules: the hit gets the
    // generator's ways.
    std::optional<Ways> sides(const HitPoint& hit) const {
        const Face& face = geometry_.face(hit.hit.face);
        if (std::optional<Ways> ways = floor_sides(hit, face)) return ways;
        if (face.floor_edge) return std::nullopt;
        for (const CaseEvent& c : program_->program.profile.case_events)
            if (c.input == hit.hit.tick) return step_sides(hit, c, face);
        return face.axis == 1 ? level_sides(hit, face) : wall_sides(hit, face);
    }

    // A top or an underside is met by a tick's Y move, which comes first: where the tick starts.
    std::optional<Ways> level_sides(const HitPoint& hit, const Face& face) const {
        const std::array<double, 2>& at = hit.positions.at(static_cast<std::size_t>(hit.hit.tick));
        for (const std::int64_t solid : face.members) {
            const NumBox& box = geometry_.boxes().at(static_cast<std::size_t>(solid));
            if (box[0] < at[0] && at[0] < box[3] && box[2] < at[1] && at[1] < box[5])
                return round(face, {box[0], box[2], box[3], box[5]}, hit.hit.tick, hit.hit.tick, hit.hit.tick);
        }
        return std::nullopt;
    }

    // A tick's X move ends at (x after, z before) and its Z move at (x after, z after), so a tick is past the wall when its
    // x after is beside it, or when both its z are in front of it, or both behind. A tick that walks past a low block is past
    // it by its z after alone. When an underside leaves this path no room for that, another path can still walk past: one
    // on a side of the underside for the whole tick.
    std::optional<Ways> wall_sides(const HitPoint& hit, const Face& face) const {
        // The face's member the path stays in longest. Any it is in now would do: another one left is hit again. In none, the
        // tick got past this face's corner and ended on another low block, which the replay doesn't name.
        std::optional<std::int64_t> wall;
        std::int64_t ticks = 0;
        const auto look_at = [&](std::int64_t solid) {
            std::int64_t n = 0;
            while (inside(solid, hit.positions, hit.hit.tick + n)) ++n;
            if (n > ticks) ticks = n, wall = solid;
        };
        for (const std::int64_t solid : face.members) look_at(solid);
        if (!wall)
            for (std::size_t solid = 0; solid < geometry_.boxes().size(); ++solid) look_at(static_cast<std::int64_t>(solid));
        if (!wall) return std::nullopt;
        const NumBox& box = geometry_.boxes().at(static_cast<std::size_t>(*wall));
        const std::int64_t before = hit.hit.tick, after = before + 1;
        const auto t = static_cast<std::size_t>(before);
        const double feet = root_->envelopes().states.at(t).y[0];
        const bool low = low_corner(root_->profile(), before, feet, box[4]);
        const NumBox* under = low ? geometry_.lowest_over(feet, box[4],hit.positions.at(t), hit.positions.at(t + 1)) : nullptr;
        Ways ways = round(face, {box[0], box[2], box[3], box[5]}, after, low && !under ? after : before, after);
        if (under)
            for (std::vector<ConstraintRow>& way : round(face, {(*under)[0], (*under)[2], (*under)[3], (*under)[5]}, before, before, after))
                ways.push_back(std::move(way));
        return ways;
    }

    // A tick that steps has to meet some solids and miss others, at its feet and at the height the step rises to, and the
    // replay names only a side it stepped from. What it meets is settled by where it starts and ends, before or past each side
    // of them. So a path that fares better has one of the two on another side of a solid this one passes or steps onto.
    std::optional<Ways> step_sides(const HitPoint& hit, const CaseEvent& step, const Face& face) const {
        const std::int64_t before = hit.hit.tick, after = before + 1;
        const auto t = static_cast<std::size_t>(before);
        const Interval &at = root_->envelopes().states.at(t).y, &moves = root_->envelopes().phases.at(t).x.y;
        const double feet = std::min(at[0], moves[0]), raised = std::max(at[1], moves[1]) + kStepHeight;
        const std::array<double, 2>&from = hit.positions.at(t), &to = hit.positions.at(t + 1);
        const std::vector<std::int64_t> onto = step.face ? geometry_.face(*step.face).members : std::vector<std::int64_t>{};
        Ways ways;
        const auto offer = [&](bool z, bool below, double plane, std::int64_t state) {
            const std::optional<ConstraintRow> row = beyond(face, z, below, plane, state);
            if (row && std::none_of(ways.begin(), ways.end(), [&](const auto& way) { return way.front() == *row; })) ways.push_back({*row});
        };
        for (std::size_t i = 0; i < geometry_.boxes().size(); ++i) {
            const NumBox& box = geometry_.boxes()[i];
            const auto over = [&](std::size_t axis, std::size_t p) { return box[axis] < std::max(from[p], to[p]) && std::min(from[p], to[p]) < box[axis + 3]; };
            const bool passed = box[1] < raised && feet < box[4] && over(0, 0) && over(2, 1);
            if (!passed && std::find(onto.begin(), onto.end(), static_cast<std::int64_t>(i)) == onto.end()) continue;
            for (const bool z : {false, true})
                for (const std::int64_t state : {before, after}) {
                    const double low = box[z ? 2 : 0], high = box[z ? 5 : 3], p = hit.positions.at(static_cast<std::size_t>(state))[z ? 1 : 0];
                    if (p < high) offer(z, p > low, low, state);
                    if (p > low) offer(z, p >= high, high, state);
                }
        }
        if (ways.empty()) return std::nullopt;
        return ways;
    }

    // Whether the path's `tick` walks past a solid's corners (pkc::walks_past).
    bool walks_past(std::int64_t solid, const std::vector<std::array<double, 2>>& path, std::int64_t tick) const {
        const auto t = static_cast<std::size_t>(tick);
        return pkc::walks_past(geometry_, root_->profile(), tick, root_->envelopes().states.at(t).y[0],
                               geometry_.boxes().at(static_cast<std::size_t>(solid))[4], path.at(t), path.at(t + 1));
    }

    // Floor is needed where a tick starts and where a step ends the program, so each of these is on a side of the missing part.
    // None when nothing is missing.
    std::optional<Ways> floor_sides(const HitPoint& hit, const Face& face) const {
        const Profile& profile = program_->program.profile;
        const std::map<std::int64_t, const Face*> stood = tops_stood_on(geometry_, profile, arrival_.over);
        // What the top stood on at `state` lacks, when `face` is of it.
        const auto missing_at = [&](std::int64_t state) -> const SceneGeometry::MissingFloor* {
            const auto top = stood.find(state);
            const SceneGeometry::MissingFloor* missing = top == stood.end() ? nullptr : geometry_.missing_floor(top->second->name);
            const auto is_part = [&](const Face& part) { return part.name == face.name; };
            return missing && (face.floor_edge || std::any_of(missing->tops.begin(), missing->tops.end(), is_part)) ? missing : nullptr;
        };
        std::int64_t at = hit.hit.tick + (face.floor_edge ? 1 : 0);  // an edge is crossed by the tick before
        const SceneGeometry::MissingFloor* missing = missing_at(at);
        if (!missing && at + 1 == profile.duration) missing = missing_at(++at);  // where the program ends (missing_floor)
        if (!missing) return std::nullopt;
        const Face* top = stood.at(at);
        // The part's rectangle the path stays over longest. Any it is over now would do, as for a wall.
        const Rect* over = nullptr;
        std::int64_t starts = 0;
        for (const Face& part : missing->tops)
            for (const Rect& r : part.cover) {
                const auto within = [&](std::int64_t state) {
                    const auto on = stood.find(state);
                    if (on == stood.end() || on->second != top) return false;
                    const std::array<double, 2>& p = hit.positions.at(static_cast<std::size_t>(state));
                    return r[0] - kSolverMargin <= p[0] && p[0] <= r[2] + kSolverMargin && r[1] - kSolverMargin <= p[1] && p[1] <= r[3] + kSolverMargin;
                };
                std::int64_t n = 0;
                while (within(at + n)) ++n;
                if (n > starts) starts = n, over = &r;
            }
        if (!over) return std::nullopt;
        return round(face, *over, at, at, at);
    }

    // The sides of `box` [x0, z0, x1, z1]: x held from state `x_from` to `last`, or z from `z_from` to there. One the list can't
    // be on by then is left out.
    Ways round(const Face& face, const Rect& box, std::int64_t x_from, std::int64_t z_from, std::int64_t last) const {
        Ways out;
        for (const bool z : {false, true})
            for (const bool below : {true, false}) {
                std::vector<ConstraintRow> rows;
                std::int64_t state = z ? z_from : x_from;
                const double plane = box[(z ? 1 : 0) + (below ? 0 : 2)];
                for (; state <= last; ++state)
                    if (stands_against(z, below, plane, state)) continue;
                    else if (std::optional<ConstraintRow> row = beyond(face, z, below, plane, state)) rows.push_back(std::move(*row));
                    else break;
                if (state > last && !rows.empty()) out.push_back(std::move(rows));
            }
        return out;
    }

    // Whether a planned wall hit of the list ends in this state at that side: the player touches it, so they are on the side already,
    // no 0.0001 away from it.
    bool stands_against(bool z, bool below, double plane, std::int64_t state) const {
        return std::any_of(planned_.begin(), planned_.end(), [&](const auto& hit) {
            return hit.first == state && (hit.second->axis == 1) == z && in_front_of(*hit.second, plane, below);
        });
    }

    // Below or above `plane` in x or z at `state`. None when the list can't be there by then.
    std::optional<ConstraintRow> beyond(const Face& face, bool z, bool below, double plane, std::int64_t state) const {
        const double bound = below ? plane - kSolverMargin : plane + kSolverMargin;
        const SpaceBox& reach = root_->envelopes().states.at(static_cast<std::size_t>(state));
        const Interval& range = z ? reach.z : reach.x;
        if (below ? range[0] > bound : range[1] < bound) return std::nullopt;
        ConstraintRow row;
        row.name = "avoidance:" + face.name;
        row.mode = z ? ConstraintMode::z : ConstraintMode::x;
        row.cmp = below ? Comparison::less_equal : Comparison::greater_equal;
        row.rhs = bound;
        row.t1 = state;
        return row;
    }

    // Whether the path's X or Z move of `tick` ends inside a solid, unless that tick steps onto it.
    bool inside(std::int64_t solid, const std::vector<std::array<double, 2>>& path, std::int64_t tick) const {
        const auto t = static_cast<std::size_t>(tick);
        if (t + 1 >= path.size()) return false;
        for (const CaseEvent& c : program_->program.profile.case_events)
            if (c.input == tick && c.face) {
                const std::vector<std::int64_t>& onto = geometry_.face(*c.face).members;
                if (std::find(onto.begin(), onto.end(), solid) != onto.end()) return false;
            }
        const NumBox& box = geometry_.boxes().at(static_cast<std::size_t>(solid));
        const Interval& feet = root_->envelopes().phases.at(t).x.y;
        const auto within = [&](std::size_t axis, double at) { return box[axis] < at && at < box[axis + 3]; };
        return box[1] < feet[1] && feet[0] < box[4] && within(0, path[t + 1][0]) &&
               (within(2, path[t + 1][1]) || (within(2, path[t][1]) && !walks_past(solid, path, tick)));
    }

    SolveResult solved(const Route& branch, const SolveHooks& hooks) {
        check_();
        --tries_;
        const std::vector<ConstraintRow> rows(branch.constraints.begin() + static_cast<std::ptrdiff_t>(own_rows_), branch.constraints.end());
        SolveResult out;
        FullPath full{FullStrengthVerdict::undecided, std::nullopt};
        if (list_.proof) {
            full = list_at_full_strength(list_problem(all_, list_.moves, arrival_, list_.begin.speed, as_limits(rows, arrival_.lead())), arrival_, list_.proof);
            out_.short_ticks.insert(full.short_ticks.begin(), full.short_ticks.end());
            if (full.verdict == FullStrengthVerdict::impossible) return out;
        }
        // Without rows it is the first path's own problem.
        std::optional<Path> path = full.path          ? std::move(full.path)
                                   : rows.empty()     ? *first_
                                                      : solver_.solve(list_.moves, arrival_, list_.begin.speed, as_limits(rows, arrival_.lead()));
        // At a low wall the path may be one the game steps up on. One that isn't settled, or at full strength, stays as it is: the scene
        // check then finds the step, and nobody knows whether another path is clear.
        if (path) {
            ListSolver::Unstepped kept = solver_.unstepped(list_.moves, arrival_, list_.begin.speed, as_limits(rows, arrival_.lead()), *path);
            if (kept.none) return out;
            if (kept.path && full.verdict != FullStrengthVerdict::possible) path = std::move(kept.path);
        }
        // A clear path at full strength is the answer, for the loop to check and go on repairing like any other.
        if (path && list_.at_full_strength && clears(*path, hooks)) path = list_.at_full_strength(*path, rows);
        if (!path) return out;
        last_ = std::move(*path), last_rows_ = rows;
        out.status = NumericalStatus::feasible;
        out.best.emplace();
        out.best->candidate = candidate_of(*program_, arrival_, last_);
        out.best->plan = program_->ready.plan;
        return out;
    }

    bool clears(const Path& path, const SolveHooks& hooks) {
        const Candidate candidate = candidate_of(*program_, arrival_, path);
        const Profile& profile = program_->program.profile;
        const Preparation& ready = program_->ready;
        return !missing_floor(geometry_, profile, arrival_.over, candidate) && !takeoff_ceiling(geometry_, profile, candidate, ready.vertical) &&
               check_geometry(geometry_, collision_, ready.plan, candidate, ready.vertical, hooks, INFINITY).feasible;
    }

    SceneCheck checked(const SceneGeometry& geometry, const CollisionScene& scene, const SceneCheckRequest& request, double seconds) {
        ++out_.checks;
        SceneCheck out;
        try {
            out = pkc::check_scene(geometry, scene, request, seconds);
        } catch (const StartHasNoPlace&) {
            // The tick in front begins where no fall comes from, or off the lower face's edge in a step over onto a pretend
            // face. The list alone can't tell, so it isn't ruled out: the move put in front of it settles it.
            if (!arrival_.front) throw;
            out.feasible = true;
            return out;
        }
        const bool wall_hit = !out.feasible && out.tick && out.clips && !out.clips->empty();
        if (!list_.unfinished || !wall_hit || *out.tick >= first_landing_ || !waits(geometry_, *root_, out)) return out;
        // The jump before it decides where the player comes from. The rest is still checked, from the tick the first jump
        // lands on.
        SceneCheck rest;
        rest.feasible = true;
        try {
            if (first_landing_ < program_->program.profile.duration) rest = check_from(geometry, scene, request, first_landing_ - 1, seconds);
        } catch (const std::invalid_argument&) {
            // The player still is in the wall when the first jump lands, or lands past the edge of a step. Wherever they come
            // from that's a hit, so it's repaired now.
            return out;
        }
        ++out_.waited;
        return rest;
    }

    const SceneGeometry& geometry_;
    const CollisionScene& collision_;
    const PlaceMoves& all_;
    ListSolver& solver_;
    const ListRepair& list_;
    const Arrival& arrival_;
    const std::function<void()>& check_;
    int& tries_;  // left for the whole list
    RepairedList& out_;
    const std::string on_;  // the face the list begins on
    std::vector<std::pair<std::int64_t, const PlaceMove::Hit*>> planned_;  // the list's planned wall hits, by the state they end in

    ListProgram* program_ = nullptr;
    std::unique_ptr<ConstraintVariants> root_;
    std::int64_t first_landing_ = 0;  // the tick the first jump lands on
    std::size_t own_rows_ = 0;        // the route's rows before any repair's
    const Path* first_ = nullptr;     // solved without any repair's rows
    Path last_;                       // the path the loop checks now
    std::vector<ConstraintRow> last_rows_;  // the repair's rows it was solved with
    std::optional<Path> clear_;
    std::exception_ptr stopped_;  // the Timeout a solve threw: the run is out of time or work, or cancelled
};

}  // namespace

RepairedList repair_list(const Scene& scene, const PlaceMoves& all, ListSolver& solver, const ListRepair& list,
                         const std::function<void()>& check) {
    RepairedList out;
    struct Start {
        std::optional<Path> path;  // without any repair's rows
        std::optional<ListProgram> program;
    };
    std::map<const Arrival*, Start> starts;  // made once for both passes
    // Whether the arrival's repair settles the list, or its moves don't compose.
    const auto settles = [&](const Arrival& arrival, const std::vector<ConstraintRow>& way, int& tries) {
        const auto [made, fresh] = starts.try_emplace(&arrival);
        Start& start = made->second;
        if (fresh) {
            const std::size_t nth = starts.size() - 1;  // the arrivals come in their order, in either pass
            start.path = nth < list.first_paths.size() ? list.first_paths[nth] : solver.solve(list.moves, arrival, list.begin.speed);
            if (start.path) start.program = solver.program(list.moves, arrival, *start.path);
        }
        if (!start.path) return false;
        if (!start.program) {
            out.verdict = Verdict::undecided, out.undecided_by = "moves_dont_compose", out.undecided_at.reset();
            return true;
        }
        ArrivalRepair(scene, all, solver, list, arrival, check, tries, out).run(*start.program, *start.path, way);
        return out.path.has_value();
    };
    std::vector<const Arrival*> arrivals{list.arrival};
    if (!list.arrival) {
        arrivals.clear();
        for (const Arrival& arrival : solver.arrivals(list.begin)) arrivals.push_back(&arrival);
    }
    if (!list.way.empty())
        for (const Arrival* arrival : arrivals) {
            int tries = list.way_tries;
            if (settles(*arrival, list.way, tries)) return out;
            out.verdict = Verdict::hits;  // not clear this way says nothing about the list
            out.undecided_by.clear(), out.undecided_at.reset();
        }
    int tries = list.tries;
    for (const Arrival* arrival : arrivals) {
        const bool settled = settles(*arrival, {}, tries);
        out.tries = list.tries - tries;
        if (settled || tries <= 0) break;
    }
    if (out.verdict != Verdict::undecided) out.undecided_by.clear(), out.undecided_at.reset();
    return out;
}

void UndecidedRepairs::add(const PlaceMoves& all, const std::vector<int>& moves, const RepairedList& repaired) {
    if (repaired.verdict != Verdict::undecided) return;
    By by{repaired.undecided_by, moves};
    for (int& id : by.second)
        if (const int plain = all.move(id).plain; plain >= 0) id = plain;
    Cost& cost = all_[by];
    if (!cost.repairs++) cost.tick = repaired.undecided_at;
    cost.solves += repaired.tries;
    runs_[moves.front()][moves].insert(std::move(by));
}

void UndecidedRepairs::Cost::add(const Cost& o) {
    if (!repairs) tick = o.tick;
    repairs += o.repairs, solves += o.solves, lists += o.lists, list_solves += o.list_solves;
}
void UndecidedRepairs::add(const UndecidedRepairs& others) {
    for (const auto& [by, cost] : others.all_) all_[by].add(cost);
}

std::vector<UndecidedRepairs::Cost*> UndecidedRepairs::in(const std::vector<int>& list) {
    std::set<Cost*> found;
    for (auto at = list.begin(); at != list.end(); ++at) {
        const auto runs = runs_.find(*at);
        if (runs == runs_.end()) continue;
        for (const auto& [run, by] : runs->second)
            if (static_cast<std::size_t>(list.end() - at) >= run.size() && std::equal(run.begin(), run.end(), at))
                for (const By& one : by) found.insert(&all_.at(one));
    }
    return {found.begin(), found.end()};
}

}  // namespace pkc::backward
