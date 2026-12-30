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
#include "../../schema.hpp"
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
          arrival_(arrival), check_(check), tries_(tries), out_(out), on_(all.place(list.begin.place).launch.face) {}

    // `way`: the rows to begin with (ListRepair::way), or none.
    void run(ListProgram program, const Path& first, const std::vector<ConstraintRow>& way) {
        program_ = std::move(program);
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
        options.ways_past = [this](const HitPoint& hit) -> std::optional<Ways> {
            if (list_.unfinished) return sides(hit);
            // A lone move and a whole route keep the generator's ways, but it has none past missing floor where they end.
            const bool ends_there = hit.hit.tick + 1 == program_->program.profile.duration;
            return ends_there ? floor_sides(hit, geometry_.face(hit.hit.face)) : std::nullopt;
        };
        options.defer_last_movement = all_.move(list_.moves.back()).to != all_.goal;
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
        const bool failed = result.contact_attempts &&
                            std::any_of(result.contact_attempts->begin(), result.contact_attempts->end(), [](const ContactAttempt& a) {
                                return a.reason && !std::holds_alternative<RepairCheckReason>(*a.reason);
                            });
        if (tries_ <= 0 || failed) out_.verdict = Verdict::undecided;
    }

private:
    using Ways = std::vector<std::vector<ConstraintRow>>;

    // The ways past a wall or missing floor, by the side of it the player is on during the ticks in a row the path is
    // inside it. The generator keeps tops, undersides and walls the path only sweeps through (none here).
    std::optional<Ways> sides(const HitPoint& hit) const {
        const Face& face = geometry_.face(hit.hit.face);
        if (std::optional<Ways> ways = floor_sides(hit, face)) return ways;
        return face.axis == 1 || face.floor_edge ? std::nullopt : wall_sides(hit, face);
    }

    // A tick's X move ends at (x after, z before) and its Z move at (x after, z after), so a tick is past the wall when its
    // x after is beside it, or when both its z are in front of it, or both behind. A tick that walks past a low block is past
    // it by its z after alone.
    std::optional<Ways> wall_sides(const HitPoint& hit, const Face& face) const {
        // The face's member the path stays in longest.
        std::optional<std::int64_t> wall;
        std::int64_t ticks = 0;
        for (const std::int64_t solid : face.members) {
            std::int64_t n = 0;
            while (inside(solid, hit.positions, hit.hit.tick + n)) ++n;
            if (n > ticks) ticks = n, wall = solid;
        }
        if (!wall) return std::nullopt;
        // In the first jump the ticks after this one may be left to the move in front (`checked`).
        if (hit.hit.tick < first_landing_) ticks = 1;
        const NumBox& box = geometry_.boxes().at(static_cast<std::size_t>(*wall));
        return round(face, {box[0], box[2], box[3], box[5]}, ticks, [&](std::int64_t n, bool z) {
            const std::int64_t before = hit.hit.tick + n;
            const bool after_only = !z || walks_past(*wall, hit.positions, before);
            return std::array<std::int64_t, 2>{after_only ? before + 1 : before, before + 1};
        });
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
        std::int64_t from = hit.hit.tick + (face.floor_edge ? 1 : 0);  // an edge is crossed by the tick before
        const SceneGeometry::MissingFloor* missing = missing_at(from);
        if (!missing && from + 1 == profile.duration) missing = missing_at(++from);  // where the program ends (missing_floor)
        if (!missing) return std::nullopt;
        const Face* top = stood.at(from);
        // The part's rectangle the path stays over longest.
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
                while (within(from + n)) ++n;
                if (n > starts) starts = n, over = &r;
            }
        if (!over) return std::nullopt;
        return round(face, *over, starts, [&](std::int64_t n, bool) { return std::array<std::int64_t, 2>{from + n, from + n}; });
    }

    // The ways round `box` [x0, z0, x1, z1] for `ticks` ticks: on one side of it all along, or on one for the first ticks
    // and on a side of the other axis after. `held`: the first and last state that hold the n-th tick to a side in z or x.
    Ways round(const Face& face, const Rect& box, std::int64_t ticks,
               const std::function<std::array<std::int64_t, 2>(std::int64_t n, bool z)>& held) const {
        enum Side { x_below, x_above, z_below, z_above };
        const auto along_z = [](Side side) { return side == z_below || side == z_above; };
        Ways out;
        // `first` for the first `switched` ticks and `then` after. Left out when the list can't be on that side by then.
        const auto offer = [&](Side first, Side then, std::int64_t switched) {
            std::vector<ConstraintRow> rows;
            for (std::int64_t n = 0; n < ticks; ++n) {
                const Side side = n < switched ? first : then;
                const bool z = along_z(side), below = side == x_below || side == z_below;
                const double plane = box[(z ? 1 : 0) + (below ? 0 : 2)], bound = below ? plane - kSolverMargin : plane + kSolverMargin;
                const auto [begin, end] = held(n, z);
                for (std::int64_t state = begin; state <= end; ++state) {
                    const SpaceBox& reach = root_->envelopes().states.at(static_cast<std::size_t>(state));
                    const Interval& range = z ? reach.z : reach.x;
                    if (below ? range[0] > bound : range[1] < bound) return;
                    ConstraintRow row;
                    row.name = "avoidance:" + face.name;
                    row.mode = z ? ConstraintMode::z : ConstraintMode::x;
                    row.cmp = below ? Comparison::less_equal : Comparison::greater_equal;
                    row.rhs = bound;
                    row.t1 = state;
                    rows.push_back(std::move(row));
                }
            }
            out.push_back(std::move(rows));
        };
        constexpr std::array<Side, 4> kSides{x_below, x_above, z_below, z_above};
        for (const Side side : kSides) offer(side, side, ticks);
        for (const Side first : kSides)
            for (const Side then : kSides)
                if (along_z(first) != along_z(then))
                    for (std::int64_t switched = 1; switched < ticks; ++switched) offer(first, then, switched);
        return out;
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
        std::optional<Path> path = solver_.solve(list_.moves, arrival_, list_.begin.speed, as_limits(rows, arrival_.lead()));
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

    // Whether all that is wrong is that the last landing blips or steps up, where touching the goal is enough
    // (ListRepair::touch_ends). A step in the air needs a top the feet came down on; should that be another one than the goal's,
    // the goal's tick only gets too early.
    bool touches_goal(const SceneCheck& check) const {
        return list_.touch_ends && check.reason == SceneCheckReason::unplanned_step && *check.tick + 1 == program_->program.profile.duration &&
               all_.move(list_.moves.back()).to == all_.goal;
    }

    SceneCheck checked(const SceneGeometry& geometry, const CollisionScene& scene, const SceneCheckRequest& request, double seconds) {
        ++out_.checks;
        SceneCheck out;
        try {
            out = pkc::check_scene(geometry, scene, request, seconds);
            if (touches_goal(out)) out = SceneCheck{}, out.feasible = true;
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
            if (touches_goal(rest)) rest = SceneCheck{}, rest.feasible = true;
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

    std::optional<ListProgram> program_;
    std::unique_ptr<ConstraintVariants> root_;
    std::int64_t first_landing_ = 0;  // the tick the first jump lands on
    std::size_t own_rows_ = 0;        // the route's rows before any repair's
    Path last_;                       // the path the loop checks now
    std::vector<ConstraintRow> last_rows_;  // the repair's rows it was solved with
    std::optional<Path> clear_;
    std::exception_ptr stopped_;  // the Timeout a solve threw: the run is out of time or work, or cancelled
};

}  // namespace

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

RepairedList repair_list(const Scene& scene, const PlaceMoves& all, ListSolver& solver, const ListRepair& list,
                         const std::function<void()>& check) {
    RepairedList out;
    // Whether the arrival's repair settles the list, or its moves don't compose.
    const auto settles = [&](const Arrival& arrival, const std::vector<ConstraintRow>& way, int& tries) {
        const std::optional<Path> first = solver.solve(list.moves, arrival, list.begin.speed);
        if (!first) return false;
        std::optional<ListProgram> program = solver.program(list.moves, arrival, *first);
        if (!program) {
            out.verdict = Verdict::undecided;
            return true;
        }
        ArrivalRepair(scene, all, solver, list, arrival, check, tries, out).run(std::move(*program), *first, way);
        return out.path.has_value();
    };
    if (!list.way.empty())
        for (const Arrival& arrival : solver.arrivals(list.begin)) {
            int tries = list.way_tries;
            if (settles(arrival, list.way, tries)) return out;
            out.verdict = Verdict::hits;  // not clear this way says nothing about the list
        }
    int tries = list.tries;
    for (const Arrival& arrival : solver.arrivals(list.begin))
        if (settles(arrival, {}, tries) || tries <= 0) return out;
    return out;
}

}  // namespace pkc::backward
