// A list's repair by the solver's loop, with an open start.
#include "pkc/search/backward/list_repair.hpp"

#include <algorithm>
#include <cmath>
#include <exception>
#include <map>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>
#include <variant>

#include "../../constraints/variant_state.hpp"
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
    const double most = arrival.front ? begin.speed / arrival.keeps : begin.speed;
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

// One list's repair from one arrival.
class ArrivalRepair {
public:
    ArrivalRepair(const Scene& scene, const PlaceMoves& all, ListSolver& solver, const ListRepair& list, const Arrival& arrival,
                  const std::function<void()>& check, int& tries, RepairedList& out)
        : geometry_(scene_geometry(scene)), collision_(scene.collision_scene.value()), all_(all), solver_(solver), list_(list),
          arrival_(arrival), check_(check), tries_(tries), out_(out), on_(all.place(list.begin.place).launch.face) {}

    // `way`: rows to begin with, their states counted back from the end.
    void run(ListProgram program, const Path& first, const std::vector<ConstraintRow>& way = {}) {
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
        hooks.work_accepted = [this] { clear_ = last_, clear_rows_ = last_rows_; };
        hooks.cancelled = [this] { return clear_.has_value() || tries_ <= 0; };

        RepairOptions options;
        options.seconds = options.candidate_seconds = INFINITY;  // the tries and `check` end it
        options.rank_equal_cost = true;
        options.climb_families = list_.aim.has_value() && !list_.cheapest_first;
        options.cheapest_first = list_.cheapest_first, options.ways_at_once = list_.ways_at_once;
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

        out_.arrivals.emplace_back();
        out_.arrivals.back().reused = !way.empty();
        std::map<std::string, std::string> origins;  // each solved way's own hit point, by the way's key
        options.debug = [this, &origins](const char* kind, const Object& fields) {
            if (list_.debug) list_.debug(kind, fields);
            if (std::string(kind) != "solve") return;
            std::string branch, origin, outcome;
            for (const auto& [name, value] : fields) {
                if (name != "branch" && name != "origin" && name != "outcome") continue;
                (name == "branch" ? branch : name == "origin" ? origin : outcome) = std::get<std::string>(value.data);
            }
            origins[branch] = origin;
            ArrivalSolves& counts = out_.arrivals.back();
            if (outcome == "hit" && counts.solves == 1)
                for (const auto& [name, value] : fields)
                    if (const auto* hit = std::get_if<std::shared_ptr<const Object>>(&value.data); name == "hit" && hit)
                        for (const auto& [part, tick] : **hit)
                            if (part == "tick") counts.first_hit = std::get<std::int64_t>(tick.data);
            if (outcome == "hit") ++counts.hits;
            if (outcome != "accepted") return;
            counts.clear = true;
            counts.needed = 1;
            for (std::string at = origin; !at.empty(); at = origins[at]) ++counts.needed;
        };
        known_.check = list_.check_proofs, known_.smallest = list_.smallest_proofs, known_.plain = list_.plain_proofs;
        known_.alone = list_.alone_proofs, known_.shared = list_.shared;
        const SolveResult result = solve_contact_branches(route, hooks, options, root_.get());
        if (list_.proofs) {
            ArrivalSolves& counts = out_.arrivals.back();
            counts.solved = known_.solved, counts.skipped = known_.skipped, counts.at_odds = known_.at_odds;
            counts.unproven = known_.unproven, counts.wrong = known_.wrong;
            counts.extra = known_.extra, counts.sets = known_.sets, counts.limits = known_.limits, counts.given = known_.given;
            counts.passed_on = known_.passed_on;
        }
        // The loop ends as if done when a Timeout comes while it re-opens a corner.
        if (stopped_) std::rethrow_exception(stopped_);
        if (clear_) {
            out_.path = std::move(clear_);
            out_.verdict = Verdict::clear;
            if (list_.ways) {
                for (ConstraintRow& row : clear_rows_) *row.t1 -= profile.duration;
                (*list_.ways)[list_.moves] = std::move(clear_rows_);
            }
            return;
        }
        if (result.status == NumericalStatus::error) fail("the repair of a list failed: " + result.error.value_or("?"));
        const AvoidanceMetrics& metrics = result.avoidance_metrics.value();
        out_.ticks_left_out = out_.ticks_left_out || metrics.held_unsolved + metrics.dropped_hits > 0;
        // A check that failed for another reason than a hit says nothing about the list.
        const bool failed = result.contact_attempts &&
                            std::any_of(result.contact_attempts->begin(), result.contact_attempts->end(), [](const ContactAttempt& a) {
                                return a.reason && !std::holds_alternative<RepairCheckReason>(*a.reason);
                            });
        if (tries_ <= 0 || failed) out_.verdict = Verdict::undecided;
    }

private:
    SolveResult solved(const Route& branch, const SolveHooks& hooks) {
        check_();
        --tries_;
        ++out_.arrivals.back().solves;
        const std::vector<ConstraintRow> rows(branch.constraints.begin() + static_cast<std::ptrdiff_t>(own_rows_), branch.constraints.end());
        SolveResult out;
        std::optional<Path> path = solver_.solve(list_.moves, arrival_, list_.begin.speed, as_limits(rows, arrival_.lead()),
                                                  list_.any_path ? std::nullopt : list_.aim,
                                                  list_.proofs ? &known_ : nullptr);
        // A clear path at full strength is the answer, for the loop to check and go on repairing like any other.
        if (path && list_.at_full_strength && clears(*path, hooks)) path = list_.at_full_strength(*path, rows);
        if (!path) ++out_.arrivals.back().no_path;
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
        if (!list_.aim || !wall_hit || *out.tick >= first_landing_ || !waits(geometry_, *root_, out)) return out;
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

    std::optional<ListProgram> program_;
    std::unique_ptr<ConstraintVariants> root_;
    std::int64_t first_landing_ = 0;  // the tick the first jump lands on
    std::size_t own_rows_ = 0;        // the route's rows before any repair's
    KnownClashes known_;              // of this list from this arrival
    Path last_;                       // the path the loop checks now
    std::vector<ConstraintRow> last_rows_;  // it was solved with, besides the list's own
    std::optional<Path> clear_;
    std::vector<ConstraintRow> clear_rows_;
    std::exception_ptr stopped_;  // the Timeout a solve threw: the run is out of time or work, or cancelled
};

}  // namespace

RepairedList repair_list(const Scene& scene, const PlaceMoves& all, ListSolver& solver, const ListRepair& list,
                         const std::function<void()>& check) {
    RepairedList out;
    int tries = list.tries;
    if (list.shared) list.shared->of(list.moves, list.begin);  // a link for the longer lists, with or without clashes of its own
    if (list.ways && list.moves.size() > 1) {
        const auto way = list.ways->find({list.moves.begin() + 1, list.moves.end()});
        // Without rows the shorter list met nothing, so its way is where the repair begins anyway.
        if (way != list.ways->end() && !way->second.empty()) {
            const std::vector<ConstraintRow> rows = way->second;
            for (const Arrival& arrival : solver.arrivals(list.begin)) {
                const std::optional<Path> first = solver.solve(list.moves, arrival, list.begin.speed);
                if (!first) continue;
                std::optional<ListProgram> program = solver.program(list.moves, arrival, *first);
                if (!program) break;
                int some = list.reuse_tries;
                ArrivalRepair(scene, all, solver, list, arrival, check, some, out).run(std::move(*program), *first, rows);
                if (out.path) return out;
                // Not clear this way says nothing about the list.
                out.verdict = Verdict::hits, out.ticks_left_out = false;
            }
        }
    }
    for (const Arrival& arrival : solver.arrivals(list.begin)) {
        const std::optional<Path> first = solver.solve(list.moves, arrival, list.begin.speed);
        if (!first) continue;
        std::optional<ListProgram> program = solver.program(list.moves, arrival, *first);
        if (!program) {
            out.verdict = Verdict::undecided;
            return out;
        }
        ArrivalRepair(scene, all, solver, list, arrival, check, tries, out).run(std::move(*program), *first);
        if (out.path || tries <= 0) return out;
    }
    return out;
}

std::array<double, 2> way_back(const Scene& scene, const PlaceMoves& all, PlaceState from) {
    const SceneGeometry& geometry = scene_geometry(scene);
    const auto middle = [&](const std::string& face) -> std::array<double, 2> {
        Rect box{kOpen, kOpen, -kOpen, -kOpen};
        for (const Rect& r : geometry.face(face).regions)
            for (std::size_t a = 0; a < 2; ++a) box[a] = std::min(box[a], r[a]), box[a + 2] = std::max(box[a + 2], r[a + 2]);
        return {(box[0] + box[2]) / 2, (box[1] + box[3]) / 2};
    };
    const std::string& face = all.place(from.place).launch.face;
    const bool on_anchor = face == all.anchors[static_cast<std::size_t>(from.reached)];
    const std::array<double, 2> here = middle(face);
    std::array<double, 2> there{scene.initial.position[0], scene.initial.position[2]};
    if (from.reached > 0 || !on_anchor) there = middle(all.anchors[static_cast<std::size_t>(on_anchor ? from.reached - 1 : from.reached)]);
    const double x = there[0] - here[0], z = there[1] - here[1], far = std::hypot(x, z);
    return far > 1e-6 ? std::array<double, 2>{x / far, z / far} : std::array<double, 2>{1., 0.};
}

}  // namespace pkc::backward
