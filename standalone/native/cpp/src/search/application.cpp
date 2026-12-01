// The solve entry: the task, the checkpoint route, the event search's sessions and the anchor DFS, with the services
// the search calls: the work budget, the counted compiler, the interaction gate's preparation cache and analysis, the
// node solve services, the flight bounds, the motion bound, the observations summary and the witness replay.
#include "pkc/search/application.hpp"
#include "application_internal.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

#include "../spatial/event_route_records.hpp"
#include "../work_records.hpp"
#include "application_records.hpp"
#include "anchors/guide_records.hpp"
#include "result_records.hpp"
#include "../schema.hpp"
#include "../value_ops.hpp"
#include "pkc/canonical.hpp"
#include "pkc/coefficients.hpp"
#include "pkc/constraints/variants.hpp"
#include "pkc/envelopes.hpp"
#include "pkc/gate.hpp"
#include "pkc/io/search_checkpoint.hpp"
#include "pkc/movement/generation.hpp"
#include "pkc/movement/normal.hpp"
#include "pkc/movement/settings.hpp"
#include "pkc/numerics/disk.hpp"
#include "pkc/numerics/model.hpp"
#include "pkc/numerics/solver.hpp"
#include "pkc/program.hpp"
#include "pkc/reachability/service.hpp"
#include "pkc/scene/geometry.hpp"
#include "pkc/scene/normalize.hpp"
#include "pkc/scene/route.hpp"
#include "pkc/scene/static_collision.hpp"
#include "pkc/search/anchors/adapter.hpp"
#include "pkc/search/anchors/policy.hpp"
#include "pkc/search/comparison.hpp"
#include "pkc/search/dfs_search.hpp"
#include "pkc/search/dfs_state.hpp"
#include "pkc/search/goals.hpp"
#include "pkc/search/repair.hpp"
#include "pkc/spatial/event_routes.hpp"
#include "pkc/spatial/regions.hpp"
#include "pkc/validation/numerical.hpp"
#include "pkc/validation/vertical.hpp"
#include "pkc/vertical.hpp"
#include "pkc/work.hpp"

namespace pkc {
namespace {

constexpr std::int64_t kComparisonPolicy = 1;  // the comparison policy version
constexpr std::int64_t kMinimumRunPolicy = 3;  // the minimum-run deferral policy version

// The vertical carry at rest; a function, since kYDrag is initialized dynamically in another translation unit.
double rest_carry() { return -kGravity * kYDrag; }

// The numerical counters the event search reports.
const char* const kNumericalCounts[] = {"workerLaunches", "feasibleSeedReturns", "conicCandidates", "relaxedFallbacks",
                                        "confirmations", "confirmationIpoptCalls", "confirmationClarabelSolves",
                                        "materialGaps", "frameEnds", "frameEndRejections", "frameEndIpoptCalls"};
// Settings no longer used, dropped from a task's settings.
const char* const kRetiredSettings[] = {"fair_parents", "beam_width", "unknown_slots", "objective_gap", "score_seconds",
                                        "score_call_limit", "final_call_limit", "spatial_seconds", "spatial_calls",
                                        "spatial_candidates", "spatial_prefixes"};

}  // namespace

// ---- movement and bounds helpers

// The empty program at a scene's vector initial state.
Value empty_program(const Value& initial_value, double threshold) {
    const Object& initial = fields(initial_value);
    const Array &position = items(at(initial, "position")), &velocity = items(at(initial, "velocity"));
    const Value* ground = get(initial, "onGround");
    const Value* hit = get(initial, "previousHorizontalCollision");
    const Value scalar = object({{"position", position.at(1)},
                                 {"velocity", velocity.at(1)},
                                 {"onGround", ground ? *ground : boolean(true)},
                                 {"previousHorizontalCollision", hit ? *hit : boolean(false)}});
    const Object& s = fields(scalar);
    Object profile{{"duration", integer_value(0)},
                   {"position", array({at(s, "position")})},
                   {"velocity", array({at(s, "velocity")})},
                   {"grounded", array({at(s, "onGround")})},
                   {"jump", array({})},
                   {"sneak", array({})},
                   {"ladderTicks", array({boolean(false)})},
                   {"contacts", array({})},
                   {"contactEvents", array({})},
                   {"caseEvents", array({})},
                   {"positionConstraints", array({})},
                   {"generatedUnits", array({})},
                   {"composition", text("movement_program")},
                   {"landingPhase", text("post")}};
    Object program{{"initial", scalar},
                   {"profile", object(std::move(profile))},
                   {"ladderEvents", array({})},
                   {"movementUnits", array({})},
                   {"terminal", text("open")},
                   {"terminalSupport", kNull},
                   {"interactions", integer_value(0)},
                   {"trace", kNull}};
    if (threshold != .005) put(program, "threshold", real(threshold));
    return object(std::move(program));
}

namespace {

ScalarState scalar_state(const Value& program) {
    const Object& initial = fields(at(fields(program), "initial"));
    return ScalarState{is_truthy(at(initial, "onGround")), num(at(initial, "position")),
                       is_truthy(at(initial, "previousHorizontalCollision")), num(at(initial, "velocity"))};
}

// The scene's motion bound, from a sampled coefficient compile.
MotionBound motion_bound(const Scene& scene, Compiler& compiler, double seconds) {
    const Value sample_value = compiler.compile(
        object(with(fields(to_value(scene)), "sharedMovement", boolean(true))),
        object({{"grounded", array({boolean(true), boolean(true), boolean(false)})},
                {"jump", array({boolean(false), boolean(true), boolean(false)})}}),
        seconds);
    const Object& sample = fields(sample_value);
    const Array &magnitude = items(at(sample, "magnitude")), &friction = items(at(sample, "friction"));
    const std::array<Num, 3>& velocity = scene.initial.velocity;
    double carried = -INFINITY, largest = -INFINITY;
    for (std::size_t i = 0; i < std::min(magnitude.size(), friction.size()); ++i) {
        const double m = num(magnitude[i]).value, f = num(friction[i]).value;
        carried = std::max(carried, f * m / (1 - f));
    }
    for (const Value& m : magnitude) largest = std::max(largest, num(m).value);
    const double speed = std::max(std::hypot(velocity[0].value, velocity[2].value), carried);
    return {flt(speed + 1e-8), flt(speed + largest + 1e-8), num(magnitude.at(0))};
}

// An ordinary jump's landed flight: its duration, per-state Y position, carry and ground flag,
// and the target contact.
struct OrdinaryJump {
    std::int64_t duration = 0;
    std::vector<Num> positions, velocities;
    std::vector<bool> grounded;
    std::vector<VerticalContactRow> contacts;
};

// The ordinary jump from `source_top` to `target_top`, or nullopt when it never lands.
std::optional<OrdinaryJump> ordinary_jump(const Num& source_top, const Num& target_top, const Num& threshold) {
    constexpr std::int64_t kMaxInputs = 200;
    std::vector<std::optional<Num>> jumps(kMaxInputs);
    jumps[0] = flt(kJumpVelocity);
    const std::vector<bool> sneak(kMaxInputs, false);
    OrdinaryJump out;
    std::vector<VerticalContactRow>& contacts = out.contacts;
    Num y = source_top, vy = flt(rest_carry());
    bool ground = true;
    out.positions = {y};
    out.velocities = {vy};
    out.grounded = {ground};
    for (std::int64_t tick = 0; tick < kMaxInputs; ++tick) {
        Array failures;
        StepResult step = vertical_step(contacts, jumps, sneak, threshold, tick, y, vy, false, ground, 0, &failures);
        if (step.carry.value < 0 && y.value >= target_top.value && step.proposed.value <= target_top.value) {
            contacts = {VerticalContactRow{tick + 1, -1, target_top}};
            failures = Array{};
            step = vertical_step(contacts, jumps, sneak, threshold, tick, y, vy, false, ground, 0, &failures);
        }
        if (!failures.empty())
            throw std::invalid_argument("The existing vertical model rejected the derived profile: " +
                                        dumps(array(failures), false, false));
        vy = vertical_carry(step.carry, false, false);
        y = step.proposed;
        ground = step.ground;
        out.positions.push_back(y);
        out.velocities.push_back(vy);
        out.grounded.push_back(ground);
        if (ground) {
            out.duration = tick + 1;
            return out;
        }
    }
    return std::nullopt;
}

}  // namespace

// The ordinary jump's duration and positions, or nullopt when it never lands.
std::optional<std::pair<std::int64_t, std::vector<double>>> ordinary_jump_profile(const Num& source_top,
                                                                                  const Num& target_top,
                                                                                  const Num& threshold) {
    const std::optional<OrdinaryJump> jump = ordinary_jump(source_top, target_top, threshold);
    if (!jump) return std::nullopt;
    std::vector<double> positions;
    for (const Num& y : jump->positions) positions.push_back(y.value);
    return std::make_pair(jump->duration, std::move(positions));
}

Value ordinary_jump_profile_value(const Num& source_top, const Num& target_top, const Num& threshold) {
    const std::optional<OrdinaryJump> jump = ordinary_jump(source_top, target_top, threshold);
    if (!jump) return kNull;
    Array positions, velocities, grounded, contacts, jumps{boolean(true)};
    for (const Num& y : jump->positions) positions.push_back(value(y));
    for (const Num& vy : jump->velocities) velocities.push_back(value(vy));
    for (bool g : jump->grounded) grounded.push_back(boolean(g));
    for (const VerticalContactRow& c : jump->contacts)
        contacts.push_back(object({{"state", integer_value(c.state)}, {"plane", value(c.plane)},
                                   {"direction", integer_value(c.direction)}}));
    for (std::int64_t tick = 1; tick < jump->duration; ++tick) jumps.push_back(boolean(false));
    return object({{"duration", integer_value(jump->duration)}, {"landingPhase", text("pre")},
                   {"position", array(std::move(positions))}, {"velocity", array(std::move(velocities))},
                   {"grounded", array(std::move(grounded))}, {"contacts", array(std::move(contacts))},
                   {"jump", array(std::move(jumps))}});
}

// One interaction query without a session or budget.
Value query_interaction(const Value& request_value, const Envelopes& envelopes) {
    const Object& request = fields(request_value);
    const std::string& role = as_text(at(request, "role"));
    if (role != "required_contact" && role != "unwanted_contact" && role != "approach_prerequisite")
        throw std::invalid_argument("Unknown interaction role");
    const Array& windows = items(at(request, "windows"));
    for (const Value& w : windows) {
        const Object& window = fields(w);
        const auto* tick = std::get_if<std::int64_t>(&at(window, "tick").data);
        const std::string& phase = as_text(at(window, "phase"));
        if (!tick || *tick < 0 || (phase != "Y" && phase != "X" && phase != "Z"))
            throw std::invalid_argument("Interaction windows require nonnegative ticks and Y/X/Z phases");
    }
    const std::string context_key = interaction_context_key(object({{"envelopes", to_value(envelopes)}}));
    const std::string key = digest(object({{"policy", integer_value(kProofPolicy)},
                                           {"context", text(context_key)},
                                           {"request", request_value}}));
    const Value* interior_value = get(request, "interior");
    const bool interior = interior_value ? is_truthy(*interior_value) : role == "unwanted_contact";
    Array phases;
    std::string status = "unknown", reason = "unknown_motion_family";
    if (!windows.empty()) {
        Box box;
        const Array& raw = items(at(request, "box"));
        for (std::size_t i = 0; i < 6; ++i) box[i] = num(raw.at(i));
        const Box expanded = expanded_box(box);
        bool all = true;
        for (const Value& w : windows) {
            const Object& window = fields(w);
            const std::int64_t tick = as_int(at(window, "tick"));
            if (tick >= static_cast<std::int64_t>(envelopes.phases.size())) {
                phases.push_back(object(with(with(window, "ruledOut", boolean(false)), "reason",
                                             text("window_outside_context"))));
                all = false;
                continue;
            }
            const Interaction interaction =
                phase_alternatives(tick, expanded, {as_text(at(window, "phase"))}, interior);
            Object checked = fields(interaction_reachability(envelopes, interaction));
            for (const auto& [k, v] : window) put(checked, k, v);
            all = all && is_truthy(at(checked, "ruledOut"));
            phases.push_back(object(std::move(checked)));
        }
        status = all ? "absent" : "not_ruled_out";
        reason = all ? "all_scoped_phases_excluded" : "interaction_retained";
    }
    return object({{"policy", integer_value(kProofPolicy)},
                   {"id", text(key)},
                   {"context", text(context_key)},
                   {"role", text(role)},
                   {"ruledOut", boolean(status == "absent")},
                   {"status", text(status)},
                   {"reason", text(reason)},
                   {"phases", array(std::move(phases))},
                   {"owner", get_or_null(request, "owner")},
                   {"interior", boolean(interior)},
                   {"invalidation", text("exact_context_only")}});
}

namespace {

// The flight bound's state covers of guide `name`: its landing covers, grown by the movement after a support check
// when they were taken before it.
std::vector<NumBox> state_covers(const GuidePlan& guides, const std::string& name, const MotionBound& motion) {
    const std::vector<NumBox>* covers = guides.covers.find(name);
    if (!covers || covers->empty()) return {};
    double pad = 0.;
    if (guides.cover_phase != "post") {
        pad = motion.movement_after_support_check ? motion.movement_after_support_check->value : 0.;
        if (!std::isfinite(pad) || pad <= 0) return {};
    }
    std::vector<NumBox> out;
    for (const NumBox& box : *covers)
        out.push_back({flt(box[0].value - pad), box[1], flt(box[2].value - pad), flt(box[3].value + pad), box[4],
                       flt(box[5].value + pad)});
    return out;
}

}  // namespace

// The transfer-time bound from anchor `source` to `target` (threshold 0).
TransferBound transfer_bound(const Scene& scene, const GuidePlan& guides, const std::string& source,
                             const std::string& target, const MotionBound& motion, Gate& gate,
                             const std::function<void()>& check) {
    const Support* a = nullptr;
    const Support* b = nullptr;
    for (const Support& block : scene.blocks) {  // the last block of each id
        if (block.id == source) a = &block;
        if (block.id == target) b = &block;
    }
    if (!a || !b) throw std::out_of_range("transfer bound block");
    const Support &from = *a, &to = *b;
    const std::vector<Box>& solids = scene.collision_scene.value().solids;
    TransferBound record;
    record.source = source;
    record.target = target;
    record.source_top = from.top;
    record.source_box = solids.at(static_cast<std::size_t>(from.solid_index.value()));
    record.threshold = flt(0.);
    const auto with_reason = [&](const char* reason) {
        record.reason = reason;
        return record;
    };
    const auto profile = ordinary_jump_profile(from.top, to.top, flt(0.));
    if (!profile) return with_reason("no_ordinary_profile");
    const auto& [duration, positions] = *profile;
    record.ordinary_ticks = duration;
    const double body = f32(1.8);  // the player's height
    struct Possible {
        std::int64_t solid;
        Value box;
        std::int64_t tick;
    };
    std::vector<Possible> possible;
    for (std::size_t i = 0; i < solids.size(); ++i) {
        if (check) check();
        const double plane = solids[i][1].value - body;
        for (std::int64_t t = 0; t + 1 < duration; ++t)
            if (positions[t] <= plane && plane < positions[t + 1]) {
                possible.push_back({static_cast<std::int64_t>(i), to_value(solids[i]), t});
                break;
            }
    }
    bool ceilings = true;
    if (scene.movement_search) {
        if (const Value* types = get(fields(*scene.movement_search), "types")) {
            ceilings = false;
            for (const Value& t : items(*types)) ceilings = ceilings || as_text(t) == "ceiling";
        }
    }
    if (!ceilings || !scene.ceiling_hits.value_or(true)) {
        possible.clear();
        record.ceiling_domain = "disabled";
    }
    if (possible.empty()) {
        record.ticks = duration;
        record.status = "bounded";
        return with_reason("no_shortening_ceiling_height_window");
    }
    const std::vector<NumBox> covers = state_covers(guides, source, motion);
    if (covers.empty() || !motion.stored_speed_norm || !std::isfinite(motion.stored_speed_norm->value))
        return with_reason("unknown_launch_enclosure");
    const double speed = motion.stored_speed_norm->value;
    for (const NumBox& cover : covers) {
        if (check) check();
        const Region& bounds = from.bounds;
        Scene family_scene = scene;
        family_scene.initial.position = {flt((bounds[0].value + bounds[1].value) / 2), from.top,
                                         flt((bounds[2].value + bounds[3].value) / 2)};
        family_scene.initial.velocity = {flt(0.), flt(rest_carry()), flt(0.)};
        family_scene.start_block = source;
        family_scene.goal_block = target;
        const Value initial_value = to_value(family_scene.initial);
        const Value prefix_value = object(with(fields(empty_program(initial_value, 0.)), "terminalSupport", text(source)));
        GenerationContext context;
        context.program = std::make_shared<const Program>(program_from_value(prefix_value));
        context.state = scalar_state(prefix_value);
        context.max_inputs = duration;
        context.threshold = flt(0.);
        const std::optional<MovementChoice> choice =
            event_choice(context, "normal", context.state, duration, true, ChoiceParts{});
        if (!choice) return with_reason("unknown_scalar_approach");
        const std::optional<Program> program = append_choice(*context.program, *choice);
        if (!program) throw std::invalid_argument("append_choice rejected the transfer's ordinary jump");
        const std::shared_ptr<const Preparation> prepared = gate.prepare(*program, family_scene, false);
        if (!prepared) return with_reason("unknown_scalar_approach");
        const auto analysis = gate.analyze_open(*prepared, {{{cover[0], cover[2]},
                                                             {cover[3], cover[5]},
                                                             {flt(-speed), flt(-speed)},
                                                             {flt(speed), flt(speed)}}});
        for (const Possible& c : possible) {
            if (check) check();
            const Value request = object(
                {{"box", c.box},
                 {"role", text("approach_prerequisite")},
                 {"interior", boolean(false)},
                 {"owner", integer_value(c.solid)},
                 {"windows", array({object({{"tick", integer_value(c.tick)}, {"phase", text("Y")}})})}});
            const Value proof = query_interaction(request, analysis->envelopes);
            const std::string& status = as_text(at(fields(proof), "status"));
            const std::string& id = as_text(at(fields(proof), "id"));
            record.ceilings.push_back({c.solid, c.tick, status, id});
            record.proof_ids.push_back(id);
            if (status != "absent") return with_reason("shortening_ceiling_not_excluded");
        }
    }
    record.ticks = duration;
    record.status = "bounded";
    return with_reason("shortening_ceilings_unreachable");
}

namespace {

// The transfer-time bounds of the guide plan, continuing from the `saved` records (threshold 0).
TransferBounds transfer_bounds(const Scene& scene, const GuidePlan& guides, const MotionBound& motion, Gate& gate,
                               const TransferBounds& saved, const std::function<void()>& check) {
    TransferBounds out = saved;
    const std::vector<std::string>& anchors = guides.anchors;
    for (std::size_t i = 0; i + 1 < anchors.size(); ++i) {
        const std::string &source = anchors[i], &target = anchors[i + 1];
        const std::string key = source + "→" + target;
        if (out.contains(key)) continue;
        if (check) check();
        TransferBound result = transfer_bound(scene, guides, source, target, motion, gate, check);
        result.id = content_id("transfer-time", codec::encode(result));
        out.items.emplace_back(key, std::move(result));
    }
    return out;
}

}  // namespace

// The summary of the decision observations.
Value turns_summary(const Value& observations) {
    Object result;
    const Value* decisions = get(fields(observations), "decisions");
    if (!decisions) return object({});
    struct Group {
        std::int64_t ordinary = 0, turnaround = 0, replay_flips = 0;
        Num selected = whole(0), solver_seconds = flt(0.), wrapper_calls = whole(0), worker_launches = whole(0),
            feasible_seed_returns = whole(0);
        Object outcomes;
        Array raw, shifted;
    };
    std::vector<std::pair<std::string, Group>> groups;
    const auto metric = [](const Object& query, const char* name) {
        const Value* metrics = get(query, "metrics");
        const Value* v = metrics ? get(fields(*metrics), name) : nullptr;
        return v ? num(*v) : whole(0);
    };
    for (const auto& [_, e_value] : fields(*decisions)) {
        const Object& e = fields(e_value);
        const std::string key = std::to_string(as_int(at(e, "span")));
        auto found = std::find_if(groups.begin(), groups.end(), [&](const auto& g) { return g.first == key; });
        if (found == groups.end()) found = groups.insert(groups.end(), {key, Group{}});
        Group& g = found->second;
        (as_text(at(e, "mode")) == "turnaround" ? g.turnaround : g.ordinary) += 1;
        if (const Value* selected = get(e, "selected")) g.selected = add(g.selected, num(*selected));
        for (const Value& d : items(at(e, "distances"))) {
            g.raw.push_back(at(fields(d), "rawDistance"));
            g.shifted.push_back(at(fields(d), "shiftedDistance"));
        }
        for (const Value& q_value : items(at(e, "queries"))) {
            const Object& q = fields(q_value);
            const std::string& status = as_text(at(q, "status"));
            const Value* seen = get(g.outcomes, status);
            put(g.outcomes, status, integer_value(seen ? as_int(*seen) + 1 : 1));
            g.solver_seconds = add(g.solver_seconds, num(at(q, "elapsedSeconds")));
            g.wrapper_calls = add(g.wrapper_calls, metric(q, "solverCalls"));
            g.worker_launches = add(g.worker_launches, metric(q, "workerLaunches"));
            g.feasible_seed_returns = add(g.feasible_seed_returns, metric(q, "feasibleSeedReturns"));
        }
        for (const Value& r : items(at(e, "replays"))) g.replay_flips += is_truthy(at(fields(r), "wouldFlip"));
    }
    for (auto& [key, g] : groups)
        result.emplace_back(key, object({{"ordinary", integer_value(g.ordinary)},
                                         {"turnaround", integer_value(g.turnaround)},
                                         {"outcomes", object(std::move(g.outcomes))},
                                         {"solverSeconds", value(g.solver_seconds)},
                                         {"rawDistances", array(std::move(g.raw))},
                                         {"shiftedDistances", array(std::move(g.shifted))},
                                         {"replayFlips", integer_value(g.replay_flips)},
                                         {"selected", value(g.selected)},
                                         {"wrapperCalls", value(g.wrapper_calls)},
                                         {"workerLaunches", value(g.worker_launches)},
                                         {"feasibleSeedReturns", value(g.feasible_seed_returns)}}));
    return object(std::move(result));
}

namespace {

// ---- the run

// Work-only mode for a scope: set, then restored however the scope ends.
struct WorkOnlyMode {
    bool previous = work_only();
    explicit WorkOnlyMode(bool enabled) { set_work_only(enabled); }
    ~WorkOnlyMode() { set_work_only(previous); }
};

Value replay_witness(const Scene& scene, const Value& best, Compiler& compiler);  // defined with the public one

}  // namespace

// RouteDomain.from_dict(value)'s checks on a saved domain.
void check_route_domain(const Value& domain) {
    const Object& d = fields(domain);
    if (!json_equal(get_or_null(d, "schema"), integer_value(1))) throw std::invalid_argument("Incompatible event domain schema");
    const Value& identity = get_or_null(d, "domainId");
    if (!json_equal(identity, text(geometry_key(without_key(domain, "domainId")))))
        throw std::invalid_argument("Event domain content does not match domainId");
}

namespace {

// A node solve's services: the scoped work, the relaxed dispatch on the gate's core and the core's analysis.
NodeSolve solve_services(Run& run, Gate& gate, const std::shared_ptr<SearchWork>& work, const std::string& numerical,
                         double seconds) {
    const double now = seconds_now();
    auto scoped = std::make_shared<ScopedWork>(work, std::min(work->deadline.value_or(INFINITY), now + seconds));
    const std::optional<double> deadline = scoped->deadline();
    NodeSolve out;
    out.seconds = seconds;
    EvaluateHooks& h = out.hooks;
    h.solve = run.counted.hooks();
    h.solve.solve = run.full_solve();
    h.solve.work_check = [scoped] { scoped->check(); };
    h.solve.work_proposal = [scoped](const Problem&) { scoped->proposal(); };
    h.solve.work_before_solve = [scoped](const Problem&) { scoped->before_solve(); };
    h.solve.work_accepted = [scoped] { scoped->accepted(); };
    h.solve.cancelled = [&run] { return run.cancelled(); };
    if (numerical == "relaxed" || numerical == "relaxed_pipeline" || numerical == "full_strength") {
        RelaxedServices relaxed;
        relaxed.full = run.full_solve();
        relaxed.cancelled = [&run] { return run.cancelled(); };
        std::shared_ptr<InteractionGate> core = gate.core;
        relaxed.answer = [core](const std::string& kind, const std::string& fingerprint) {
            return core->answer(kind, fingerprint);
        };
        relaxed.remember = [core](const std::string& kind, const std::string& fingerprint,
                                  const NumericalResult& result) {
            core->remember_answer(kind, fingerprint, result);
        };
        relaxed.pipeline = numerical == "relaxed_pipeline";
        if (run.options.alarm_fraction) relaxed.alarm_fraction = *run.options.alarm_fraction;
        const auto& observer = run.options.request_observer;
        const auto entry = [relaxed, &observer](DispatchMode mode, const char* name) -> NumericalSolve {
            return [relaxed, &observer, mode, name](const Problem& problem, double s, bool stop_on_feasible,
                                                    const std::function<void(const Candidate&)>& on_incumbent) {
                if (observer) observer(name, problem, s, stop_on_feasible, nullptr);
                NumericalResult result = relaxed_dispatch(problem, s, stop_on_feasible, mode, on_incumbent, relaxed);
                if (observer) observer(name, problem, s, stop_on_feasible, &result);
                return result;
            };
        };
        if (numerical == "full_strength") {
            h.numerical = entry(DispatchMode::full_strength, "full_strength");
        } else {
            h.numerical = entry(DispatchMode::solve, "solve");
            h.confirm = entry(DispatchMode::confirmed, "confirmed");
        }
    }
    std::shared_ptr<InteractionGate> core = gate.core;
    h.analyze_model = [core](const Route& route, const Plan& plan, const VerticalCheck& vertical,
                             const SolveScope& scope) {
        return core->analyze_model(route, plan, vertical, codec::encode(scope));
    };
    h.reachable_faces = [core](const std::string& face) -> const FaceTable& { return core->reachable_faces(face); };
    h.check_generation = [&run, scoped, deadline] {  // cancellation, work and deadline
        if (run.cancelled()) throw Timeout("cancelled");
        scoped->check();
        if (deadline && seconds_now() >= *deadline) throw Timeout("constraint_generation_deadline");
    };
    h.record_counts = [work, scoped](const WorkCounts& counts) {
        work->update(counts);
        scoped->local.update(counts);
    };
    h.accepted = [work] { work->accepted(); };
    h.work_summary = [scoped] { return scoped->local.summary(); };
    h.observe_variants = run.options.observe_variants;
    h.observe_repair = run.options.observe_repair;
    return out;
}

struct Session {
    Scene scene;
    Value cfg, checkpoint_identity, initial_jump_inputs;
    MotionBound motion;
    AnchorPolicy anchor_policy;
    GuidePlan guide_plan;
    RouteDomain data;
    EventGraph graph;
    Object caps;
    std::int64_t event_audits = 0, required_event_rejections = 0;  // the adapter's counts
    double deadline = 0, started = 0, candidate_seconds = 1, score_seconds = 30;
    std::int64_t batch_size = 24;
    bool minimum_run_pruning = true;
    std::string numerical_backend;
    Object request;
};

// What a session's report reads from its DFS run besides the final state.
struct SessionSummary {
    std::string termination;
    std::int64_t expanded = 0;  // prefixes this session expanded
    Value interaction_gate;  // the session gate's summary
    std::int64_t viability_checked = 0, viability_excluded = 0;
};

struct GoalSearch {
    DfsState state;
    SessionSummary summary;
};

bool same_initial(const ScalarState& a, const ScalarState& b) {
    return a.on_ground == b.on_ground && a.position.value == b.position.value &&
           a.previous_horizontal_collision == b.previous_horizontal_collision && a.velocity.value == b.velocity.value;
}

// The corridor the event search runs the anchor DFS under: the domain's, with no request or guide.
EventCorridor search_corridor(const RouteDomain& data) {
    EventCorridor corridor;
    corridor.domain_id = data.domain_id.value();
    return corridor;
}

// The anchor DFS for one session of the event search, resuming `resume` (the last session's state) when given.
GoalSearch search_goals(Run& run, Session& s, const std::shared_ptr<SearchWork>& work, const Nullable<DfsState>& resume,
                        const Value& outer_state) {
    Program seed = program_from_value(empty_program(to_value(s.scene.initial), 0.));
    seed.terminal_support.value = s.scene.start_block;
    const std::vector<Program> roots = resume.value ? resume.value->initial_roots : std::vector<Program>{seed};
    if (roots.empty()) throw std::invalid_argument("DFS roots must preserve original state and zero inertia thresholds");
    for (const Program& p : roots)
        if (!same_initial(p.initial, seed.initial) || p.threshold.value_or(flt(.005)).value != 0.)
            throw std::invalid_argument("DFS roots must preserve original state and zero inertia thresholds");
    auto anchors = std::make_shared<AnchorScene>(s.scene);
    for (const Program& p : roots) {
        bool accepted = anchors->within_caps(s.request, p);
        if (accepted) {
            const ComparisonLabel c = comparison_label(p, 0, std::nullopt, "", "ordinary");
            if (c.J.value) {
                for (const auto& [name, count] : {std::pair<const char*, std::int64_t>{"maxTotalRunTicks", *c.R.value},
                                                  std::pair<const char*, std::int64_t>{"maxJumps", *c.J.value}})
                    if (const Value* cap = get(s.request, name))
                        accepted = accepted && !(static_cast<double>(count) > num(*cap).value);
            }
        }
        if (accepted && !is_null(s.initial_jump_inputs)) {  // the initial jump domain
            std::optional<std::int64_t> first;
            for (std::size_t t = 0; t < p.profile.jump.size(); ++t)
                if (p.profile.jump[t] && p.profile.grounded[t]) {
                    first = static_cast<std::int64_t>(t);
                    break;
                }
            const Array& inputs = items(s.initial_jump_inputs);
            if (first) {
                accepted = contains(inputs, integer_value(*first));
            } else {
                std::int64_t latest = 0;
                for (const Value& t : inputs) latest = std::max(latest, as_int(t));
                accepted = p.profile.duration <= latest;
            }
        }
        if (!accepted) throw std::invalid_argument("DFS roots violate the decision domain");
    }
    Object domain = fields(s.cfg);
    for (const char* key : {"maxPrefixes", "maxQueuedPrefixes", "maxChoicesPerType", "expansionsPerProposal"})
        erase(domain, key);
    Array root_keys;
    for (const Program& p : roots) root_keys.push_back(text(program_search_key(p)));
    const Value policy_settings = semantic_settings(s.anchor_policy);
    const std::string context = digest(object({
        {"version", integer_value(8)},
        {"kind", text("ordered_goal_dfs")},
        {"movementGenerationPolicy", integer_value(17)},
        {"constraintGenerationPolicy", integer_value(kGenerationPolicy)},
        {"scene", scene_without_search(s.scene)},
        {"domain", object(domain)},
        {"roots", array(root_keys)},
        {"goals", array({})},
        {"terminal", kNull},
        {"corridor", codec::encode(search_corridor(s.data))},
        {"filter", s.checkpoint_identity},
        {"physics", codec::encode(s.motion)},
        {"eventStagePolicy", integer_value(4)},
        {"anchorPolicy", policy_settings},
        {"guidePlan", text(s.guide_plan.id)},
        {"minimumRunPolicy", s.minimum_run_pruning ? integer_value(kMinimumRunPolicy) : kNull},
        {"comparisonPolicy", integer_value(kComparisonPolicy)},
        {"numericalBackend", text(s.numerical_backend)},
        {"routeStagePolicy", integer_value(2)},
        {"routeCommitPolicy", integer_value(1)},
        {"routeProposalPolicy", integer_value(1)},
        {"frameEndPolicy", integer_value(1)},
        {"queuePolicy", integer_value(1)},
    }));
    DfsState state;
    if (resume.value) {
        state = *resume.value;
        if (state.version != 8 || state.kind != "ordered_goal_dfs" || state.context != context)
            throw std::invalid_argument("Incompatible DFS continuation; old checkpoint queues require explicit reconstruction");
    } else {
        state.version = 8;
        state.kind = "ordered_goal_dfs";
        state.context = context;
        state.initial_roots = roots;
    }
    state.observations.enabled = s.anchor_policy.observability;
    ++state.session;
    const std::int64_t prior_calls = state.cumulative_calls, initial_expanded = state.expanded;
    if (!run.core) run.core = std::make_shared<InteractionGate>(s.scene);
    Gate gate(run.core, run.gate_cache, run.counted, s.candidate_seconds);

    auto adapter = std::make_shared<AnchorAdapter>(s.data, s.graph, s.anchor_policy, s.guide_plan, policy_settings, anchors);
    const Scene scene_value = s.scene;
    DfsHooks h;
    h.monotonic = [] { return seconds_now(); };
    h.cancelled = [&run] { return run.cancelled(); };
    h.progress = run.options.save_progress && run.options.store;
    if (h.progress) {
        run.saver = std::make_shared<SearchSaver>(run.options.store, run.options.metadata, outer_state, run.windows);
        if (const auto& observe = run.options.observe_publication) {
            const std::shared_ptr<SearchSaver> saver = run.saver;
            const auto saved = [saver, observe, outer_state](const char* hook, bool progress) {
                return [saver, observe, outer_state, hook, progress](const Snapshot& state) {
                    if (progress)
                        saver->progress(state->state, state->repair);
                    else
                        saver->save(state->state, state->repair);
                    observe(hook, outer_state, *state);
                };
            };
            h.publish = saved("publish", false);
            h.begin_repair = saved("begin_repair", false);
            h.repair_progress = saved("repair_progress", true);
        } else {
            h.saver = run.saver;
        }
    }
    h.check = [work] { work->check(); };
    h.solver_calls = [work] { return work->counts("solverCalls"); };
    h.count = [work](const std::string& name, std::int64_t by) { work->count(name, by); };
    h.accepted = [work] { work->accepted(); };
    h.termination = [work] { return work->termination ? text(*work->termination) : kNull; };
    h.transfer_bounds = [&s, &gate, work](const TransferBounds& saved) {
        return transfer_bounds(s.scene, s.guide_plan, s.motion, gate, saved, [work] { work->check(); });
    };
    h.prepare = [&gate, scene_value](const Program& program) { return gate.prepare(program, scene_value, false); };
    h.prepare_leg = [&gate, scene_value](const Program& program, const std::string& landing) {
        Scene leg = scene_value;
        leg.goal_block = landing;
        return gate.prepare(program, leg, true);
    };
    h.begin_solve = [&run, &gate, &s, work](const Program&) {
        return solve_services(run, gate, work, s.numerical_backend,
                              std::max(.001, std::min(s.score_seconds, s.deadline - seconds_now())));
    };
    h.begin_leg = [&run, &gate, work](const Program&, const std::string& numerical, double seconds, bool own_work) {
        // A frame-end re-solve runs on its own work, outside the run's deadline and call budget.
        return solve_services(run, gate, own_work ? std::make_shared<SearchWork>() : work, numerical, seconds);
    };
    h.frame_source = run.options.frame_source;
    DfsOptions o;
    o.scene = s.scene;
    o.cfg = s.cfg;
    o.motion = s.motion;
    o.guide_plan = s.guide_plan;
    o.anchor_policy = s.anchor_policy;
    o.policy_settings = policy_settings;
    o.domain_id = text(s.data.domain_id.value());
    o.roots = roots;
    o.task_block = s.data.task.value.value().block;
    o.initial_jump_inputs = s.initial_jump_inputs;
    o.caps = s.caps;
    o.minimum_run_pruning = s.minimum_run_pruning;
    o.deadline = s.deadline;
    o.started = s.started;
    o.candidate_seconds = s.candidate_seconds;
    o.score_seconds = s.score_seconds;
    o.batch_size = s.batch_size;
    o.numerical_backend = s.numerical_backend;
    o.prior_calls = prior_calls;
    o.initial_expanded = initial_expanded;
    o.comparison_policy = kComparisonPolicy;
    DfsSearch search(std::move(state), std::move(o), std::move(h), run.core, anchors, adapter);
    std::string termination;
    struct Counts {  // the adapter summary's counts, added however the run ends
        Session& s;
        const AnchorAdapter& adapter;
        ~Counts() {
            s.event_audits += adapter.event_audits();
            s.required_event_rejections += adapter.required_event_rejections();
        }
    };
    {
        Counts counts{s, *adapter};
        termination = search.run();
    }
    GoalSearch out{search.state(), {}};
    out.summary.termination = termination;
    out.summary.expanded = out.state.expanded - initial_expanded;
    out.summary.interaction_gate = gate.summary();
    out.summary.viability_checked = search.viability_checked();
    out.summary.viability_excluded = search.viability_excluded();
    return out;
}

// The last session's part of the event search's report, from its final DFS state `dfs`.
Object session_report(const Session& s, const SessionSummary& last, const DfsState& dfs) {
    const Value adapter_summary = object({{"eventAudits", integer_value(s.event_audits)},
                                          {"requiredEventRejections", integer_value(s.required_event_rejections)},
                                          {"backend", text("anchor_goals_v1")},
                                          {"domainId", text(s.data.domain_id.value())},
                                          {"filtering", text("physical_constraints_and_required_events")},
                                          {"coverage", codec::encode(s.data.coverage)},
                                          {"anchorPolicy", codec::encode(s.anchor_policy)},
                                          {"guidePlan", codec::encode(s.guide_plan)},
                                          {"visitScope", text("acyclic_owners_with_current_owner_hops")}});
    std::vector<Generation> generations;
    for (const auto* group : {&dfs.frames, &dfs.stack, &dfs.goal_queue})
        for (const std::shared_ptr<Frame>& frame : *group) generations.push_back(frame->generation);
    return Object{{"windows", codec::encode(dfs.windows)},
                  {"finalAttempts", codec::encode(dfs.final_attempts)},
                  {"corridor", codec::encode(search_corridor(s.data))},
                  {"adapter", adapter_summary},
                  {"movementGeneration", codec::encode(generations)},
                  {"totalExpandedPrefixes", integer_value(dfs.expanded)},
                  {"threshold", real(0.)},
                  {"order", text("goal_arrival_depth_first")},
                  {"comparisonPolicy", text("goal_arrival_dfs")},
                  {"interactionGate", last.interaction_gate},
                  {"viability", object({{"checked", integer_value(last.viability_checked)},
                                        {"excluded", integer_value(last.viability_excluded)}})},
                  {"minimumRunPruning",
                   object({{"enabled", boolean(s.minimum_run_pruning)},
                           {"version", integer_value(kMinimumRunPolicy)},
                           {"excluded", integer_value(static_cast<std::int64_t>(dfs.minimum_run_exclusions.size()))},
                           {"scope", text("protected_hard_anchor_ticks")},
                           {"comparisonPolicy", integer_value(kComparisonPolicy)},
                           {"certifiedDominance", boolean(false)}})}};
}

// The event search's discovery settings.
Object discovery_settings(const Value& settings) {
    Object limits{{"version", integer_value(1)},
                  {"maxGraphExpansions", integer_value(5000)},
                  {"maxGuideMaterializations", integer_value(50)}};
    if (!is_null(settings)) {
        for (const auto& [key, value] : fields(settings)) {
            if (!get(limits, key)) throw std::invalid_argument("Unsupported discoverySettings field");
            put(limits, key, value);
        }
    }
    const auto* version = std::get_if<std::int64_t>(&at(limits, "version").data);
    if (!version || *version != 1) throw std::invalid_argument("Unsupported discoverySettings version");
    for (const char* key : {"maxGraphExpansions", "maxGuideMaterializations"}) {
        const auto* n = std::get_if<std::int64_t>(&at(limits, key).data);
        if (!n || *n < 1) throw std::invalid_argument("Discovery work limits must be positive integers");
    }
    return limits;
}

std::int64_t max_index(const std::vector<std::shared_ptr<Frame>>& frames) {
    std::int64_t out = -1;
    for (const std::shared_ptr<Frame>& f : frames) out = std::max(out, f->index);
    return out;
}

// The event state as the saver keeps it: the saver writes its DFS state on its own.
Value without_dfs(EventSearchState& state) {
    Nullable<DfsState> dfs;
    std::swap(dfs, state.dfs);
    Value out = codec::encode(state);
    std::swap(dfs, state.dfs);
    return out;
}

// One between-search save of the event state: a full save with no repair.
void save_state(Run& run, EventSearchState& state) {
    if (!state.dfs.value) throw std::logic_error("a between-search save follows a search");
    SearchSaver saver(run.options.store, run.options.metadata, without_dfs(state), run.windows);
    saver.save(to_value(*state.dfs.value), RepairTargets{});
    run.windows = saver.windows();
}

// The event search's totals over its sessions.
struct EventTotals {
    std::int64_t calls = 0, expanded = 0, used_expansions = 0, used_materializations = 0;
    WorkCounts numerical;                      // the sessions' numerical counters (kNumericalCounts, relaxedFallback:*)
    std::vector<RouteAllocation> allocations;  // this run's sessions
    std::string termination = "exhausted";
};

// The event search's report: the last session's part, when a session ran, and the search's totals.
Value event_report(Run& run, const Session& s, const EventSearchState& state, const std::optional<SessionSummary>& last,
                   const EventTotals& totals, const GoalSpec& task, std::int64_t max_solver_calls, bool resumed) {
    const DfsState* dfs = state.dfs.value ? &*state.dfs.value : nullptr;
    Object report = last ? session_report(s, *last, *dfs) : Object{};
    const std::string status = state.best.value                   ? "feasible"
                               : totals.termination == "cancelled" ? "cancelled"
                                                                   : "unknown";
    put(report, "status", text(status));
    put(report, "termination", text(totals.termination));
    put(report, "best", codec::encode(state.best));
    put(report, "searchState", codec::encode(state));
    put(report, "effectiveRequest", state.effective_request);
    put(report, "taskGoal", codec::encode(task));
    WorkCounts work;
    for (const char* k : kNumericalCounts) work[k] = 0;
    for (const auto& [name, n] : totals.numerical.items) work[name] = n;
    work["solverCalls"] = totals.calls;
    work["maxSolverCalls"] = max_solver_calls;
    put(report, "work", codec::encode(work));
    put(report, "expandedPrefixes", integer_value(totals.expanded));
    put(report, "elapsedSeconds", real(seconds_now() - s.started));
    put(report, "compiler", run.counted.summary());
    const char* backend = dfs ? "anchor_goals_v1" : "event_goals_v1";
    put(report, "backend", text(backend));
    put(report, "routeAttempts", codec::encode(totals.allocations));
    std::int64_t work_units = 0;
    if (dfs)
        for (const auto& [_, owners] : dfs->goal_owners.items) work_units += static_cast<std::int64_t>(owners.size());
    put(report, "routeWorkUnits", integer_value(work_units));
    put(report, "coverageProven", boolean(false));
    put(report, "objectiveOptimalityProven", boolean(false));
    put(report, "minimumTicksProven", boolean(false));
    put(report, "resume", object({{"exact", boolean(resumed)}, {"session", integer_value(state.sessions)}}));
    if (dfs) {
        std::int64_t restorations = 0;
        for (const MinimumRunExclusion& r : dfs->minimum_run_exclusions) restorations += r.restored.value_or(false);
        std::int64_t unresolved = 0;
        for (const auto* group : {&dfs->frames, &dfs->stack, &dfs->suspended, &dfs->goal_queue})
            for (const std::shared_ptr<Frame>& frame : *group) {
                std::vector<const Program*> programs;
                for (const std::shared_ptr<Record>& r : frame->records) programs.push_back(r->program.get());
                const Continuation* continuation = frame->generation.continuation();
                if (continuation && continuation->nodes)
                    for (const auto& [_, n] : continuation->nodes->items) programs.push_back(&n.program.value());
                for (const Program* p : programs)
                    if (p->repair_state) unresolved += static_cast<std::int64_t>(p->repair_state->unresolved.size());
            }
        put(report, "anchorSearch",
            object({{"policy", codec::encode(state.anchor_policy.value())},
                    {"guidePlan", codec::encode(state.guide_plan.value())},
                    {"hardLatches", codec::encode(dfs->hard_latches)},
                    {"latchRevision", integer_value(dfs->latch_revision)},
                    {"transferTimeBounds", codec::encode(dfs->transfer_time_bounds.value_or(TransferBounds{}))},
                    {"comparisonWork", dfs->comparison_work ? codec::encode(*dfs->comparison_work) : object({})},
                    {"comparisonPolicy", integer_value(kComparisonPolicy)},
                    {"nodes", codec::encode(dfs->node_results)},
                    {"observations", turns_summary(codec::encode(dfs->observations))},
                    {"runDeferrals", integer_value(static_cast<std::int64_t>(dfs->minimum_run_exclusions.size()))},
                    {"runRestorations", integer_value(restorations)},
                    {"unresolvedBranches", integer_value(unresolved)}}));
    }
    put(report, "routeGeneration",
        object({{"backend", text(backend)},
                {"events", integer_value(static_cast<std::int64_t>(s.graph.events.size()))},
                {"expansions", integer_value(totals.used_expansions)},
                {"materializations", integer_value(totals.used_materializations)},
                {"coverage", codec::encode(state.domain.coverage)},
                {"completeEnumeration", boolean(false)}}));
    return object(std::move(report));
}

// The event route search over the request's sessions.
Value search_event_routes(Run& run, const Value& fixture_request, const Value& task_goal, const Value& discovery,
                          const Value& anchor_search, const Settings& settings, const Value& initial_jump_inputs,
                          const Value& checkpoint_identity) {
    const double started = seconds_now(), deadline = started + settings.seconds;
    const Object limits = discovery_settings(discovery);
    Value request_value = fixture_request;  // a resumed run's is the saved effectiveRequest
    Scene scene = prepare_scene(request_value);
    const GoalSpec task = goal_spec(scene, task_goal);
    if (task.kind != "landing")
        throw std::invalid_argument("Anchor search requires a finite physical landing task");
    const AnchorPolicy anchor_policy =
        anchor_settings(is_null(anchor_search) || !is_truthy(anchor_search) ? object({}) : anchor_search, scene);
    Object cfg = fields(movement_settings(scene));
    Array types;
    for (const Value& t : items(at(cfg, "types")))
        if (as_text(t) == "normal" || as_text(t) == "ceiling" || as_text(t) == "stepping") types.push_back(t);
    put(cfg, "types", array(std::move(types)));
    const Value cfg_value = object(cfg);
    scene.movement_search = cfg_value;
    Object domain_settings = cfg;
    for (const char* key : {"maxPrefixes", "maxQueuedPrefixes", "maxChoicesPerType", "expansionsPerProposal"})
        erase(domain_settings, key);
    const std::string context = digest(object({{"policy", integer_value(5)},
                                               {"comparisonPolicy", integer_value(kComparisonPolicy)},
                                               {"anchorPolicy", semantic_settings(anchor_policy)},
                                               {"constraintPolicy", integer_value(16)},
                                               {"numericalPolicy", integer_value(1)},
                                               {"scene", scene_without_search(scene)},
                                               {"task", codec::encode(task)},
                                               {"roots", kNull},
                                               {"filter", checkpoint_identity},
                                               {"minimumRuns", boolean(settings.minimum_run_pruning)},
                                               {"domain", object(std::move(domain_settings))},
                                               {"postAlarm", text(settings.post_alarm)}}));
    const Value& saved = run.options.resume_state;
    if (!is_null(saved)) {
        const Object& s = fields(saved);
        if (!json_equal(get_or_null(s, "schema"), integer_value(2)) ||
            !json_equal(get_or_null(s, "kind"), text("event_route_search")) ||
            !json_equal(get_or_null(s, "context"), text(context)))
            throw std::invalid_argument(
                "Incompatible automatic event continuation; cell-walk/schema6 states require their source-era runner");
    }
    EventSearchState state;
    if (!is_null(saved)) {
        check_route_domain(at(fields(saved), "domain"));
        state = codec::from_value<EventSearchState>(saved, "state");
        request_value = state.effective_request;
        scene = prepare_scene(request_value);
        scene.movement_search = cfg_value;
    } else {
        state.context = context;
        state.domain =
            build_route_domain(scene, Nullable<GoalSpec>{task}, deadline - seconds_now(), 20000, kMovementTypes);
        state.graph = build_event_graph(state.domain);
        state.effective_request = request_value;
    }
    ++state.sessions;
    if (!is_null(saved)) {
        const Nullable<Incumbent> saved_best =
            state.dfs.value && state.dfs.value->best.value ? state.dfs.value->best : state.best;
        if (saved_best.value) {
            if (!is_truthy(at(fields(replay_witness(scene, to_value(*saved_best.value), run.counted)), "passed")))
                throw std::invalid_argument("Saved automatic incumbent no longer passes independent replay");
            state.best = saved_best;
        }
    }
    if (!state.motion)
        state.motion = motion_bound(scene, run.counted,
                                    std::max(.001, std::min(settings.candidate_seconds, deadline - seconds_now())));
    const RouteDomain& data = state.domain;
    // The anchor adapter's guide plan, with its encounter groups over the domain's scene.
    GuidePlan guide_plan = build_guides(data, anchor_policy);
    {
        const Scene& domain_scene = data.scene;
        InteractionGate tables(domain_scene);  // its face tables only
        guide_plan.groups = encounter_groups(domain_scene, guide_plan.anchors, tables, AnchorScene(domain_scene));
    }
    state.anchor_policy = anchor_policy;
    state.guide_plan = guide_plan;

    Session s;
    s.scene = scene;
    s.motion = *state.motion;
    s.data = data;
    s.graph = state.graph;
    s.anchor_policy = anchor_policy;
    s.guide_plan = std::move(guide_plan);
    s.checkpoint_identity = checkpoint_identity;
    s.initial_jump_inputs = initial_jump_inputs;
    s.request = fields(request_value);
    for (const char* key : {"maxJumps", "maxTotalRunTicks", "maxRunTicksPerJump"})
        if (const Value* cap = get(s.request, key)) s.caps.emplace_back(key, *cap);
    s.caps.emplace_back("initialJumpInputs", initial_jump_inputs);
    s.deadline = deadline;
    s.started = started;
    s.candidate_seconds = settings.candidate_seconds;
    s.score_seconds = settings.seconds;
    s.batch_size = settings.max_candidates;
    s.minimum_run_pruning = settings.minimum_run_pruning;
    s.numerical_backend = settings.post_alarm == "ipopt" ? "relaxed" : "relaxed_pipeline";

    const bool progress = run.options.save_progress && run.options.store;
    const std::int64_t max_prefixes = as_int(at(cfg, "maxPrefixes"));
    EventTotals totals;
    std::optional<SessionSummary> last;
    while (seconds_now() < deadline && totals.calls < settings.max_solver_calls && totals.expanded < max_prefixes) {
        if (run.cancelled()) {
            totals.termination = "cancelled";
            break;
        }
        auto work = std::make_shared<SearchWork>(settings.max_solver_calls - totals.calls, deadline);
        const std::int64_t before_depth = state.dfs.value ? max_index(state.dfs.value->stack) : -1;
        const std::int64_t before_frames = state.dfs.value ? state.dfs.value->next_frame : 0;
        s.cfg = object(with(cfg, "maxPrefixes", integer_value(max_prefixes - totals.expanded)));
        const Value outer_state = without_dfs(state);
        GoalSearch session = search_goals(run, s, work, state.dfs, outer_state);
        if (run.saver) run.windows = run.saver->windows();  // the saver's stored windows carry over
        state.dfs.value = std::move(session.state);
        last = std::move(session.summary);
        state.best = state.dfs.value->best;
        const DiscoveryWork& discovery_work = state.dfs.value->discovery_work.value();
        totals.used_expansions += discovery_work.expansions;
        totals.used_materializations += discovery_work.materializations;
        const WorkSummary session_work = work->summary();
        const std::int64_t* session_calls = session_work.counts.find("solverCalls");
        const std::int64_t made = session_calls ? *session_calls : 0;
        totals.calls += made;
        totals.expanded += last->expanded;
        for (const auto& [name, n] : session_work.counts.items) {
            bool counted = name.rfind("relaxedFallback:", 0) == 0;
            for (const char* k : kNumericalCounts) counted = counted || name == k;
            if (counted) totals.numerical[name] += n;
        }
        const std::int64_t after_depth = max_index(state.dfs.value->stack);
        const RouteAllocation allocation{made, last->expanded, last->termination,
                                         before_depth, after_depth, after_depth > before_depth};
        totals.allocations.push_back(allocation);
        state.allocations.push_back(allocation);
        if (progress) save_state(run, state);
        totals.termination = last->termination;
        if (totals.termination == "error" || totals.termination == "cancelled") break;
        const DfsState& dfs = *state.dfs.value;
        const bool active = !dfs.stack.empty() || !dfs.goal_queue.empty();
        bool open = false;
        for (const auto& [_, d] : dfs.discovery.items) open = open || !d.exhausted;
        const bool discoverable = open && totals.used_expansions < as_int(at(limits, "maxGraphExpansions")) &&
                                  totals.used_materializations < as_int(at(limits, "maxGuideMaterializations"));
        if (!active && !discoverable) break;
        if (!made && !last->expanded && dfs.next_frame == before_frames && !active) break;
    }
    if (seconds_now() >= deadline) totals.termination = "deadline";
    else if (totals.calls >= settings.max_solver_calls) totals.termination = "numerical_call_limit";
    else if (totals.expanded >= max_prefixes) totals.termination = "prefix_limit";
    const Value report = event_report(run, s, state, last, totals, task, settings.max_solver_calls, !is_null(saved));
    if (progress) save_state(run, state);
    return report;
}

Settings task_settings(const Value& fixture, const SolveCaseOptions& options) {
    Settings out;
    const Value* settings = get(fields(fixture), "settings");
    Object given = settings ? fields(*settings) : Object{};
    for (const char* retired : kRetiredSettings) erase(given, retired);
    if (options.seconds) put(given, "seconds", real(*options.seconds));
    if (options.max_solver_calls) put(given, "max_solver_calls", integer_value(*options.max_solver_calls));
    for (const auto& [key, value] : given) {
        if (key == "seconds") {
            out.seconds = number(value, key).value;
        } else if (key == "candidate_seconds") {
            out.candidate_seconds = number(value, key).value;
        } else if (key == "max_solver_calls") {
            out.max_solver_calls = integer(value, key, 1, 100000);
        } else if (key == "max_candidates") {
            out.max_candidates = integer(value, key, 1, 100000);
        } else if (key == "minimum_run_pruning") {
            const auto* flag = std::get_if<bool>(&value.data);
            if (!flag) throw std::invalid_argument("minimum_run_pruning must be boolean");
            out.minimum_run_pruning = *flag;
        } else if (key == "post_alarm") {
            out.post_alarm = as_text(value);
            if (out.post_alarm != "ipopt" && out.post_alarm != "pipeline")
                throw std::invalid_argument("post_alarm must be ipopt or pipeline");
        } else if (key == "work_only") {
            const auto* flag = std::get_if<bool>(&value.data);
            if (!flag) throw std::invalid_argument("work_only must be boolean");
            out.work_only = *flag;
        } else {
            throw std::invalid_argument("Unsupported setting for the native solve entry: " + key);
        }
    }
    if (out.seconds <= 0) throw std::invalid_argument("seconds must be positive");
    if (out.candidate_seconds <= 0) throw std::invalid_argument("candidate_seconds must be positive");
    if (out.work_only) out.seconds = out.candidate_seconds = INFINITY;
    return out;
}

}  // namespace

// The checkpoint route search for a run with an initial-jump domain.
Value find_checkpoint_route(Run& run, const Value& request_value, const Value& fixture, const Settings& settings,
                            const Value& initial_jump_inputs, const Value& checkpoint_identity) {
    const double started = seconds_now();
    const Object& request = fields(request_value);
    if (const Value* hits = get(request, "maxWallHits"); hits && is_truthy(*hits))
        throw std::invalid_argument("Intentional wall-hit experiments are excluded");
    const Scene scene = prepare_scene(object(with(request, "maxWallHits", integer_value(0))));
    if (scene.scene_model != "collision_boxes" || (scene.climbable_cells && !scene.climbable_cells->empty()) ||
        scene.max_wall_hits.value_or(0) != 0)
        throw std::invalid_argument("Checkpoint search requires non-ladder collision geometry with maxWallHits=0");
    if (const Value* search = get(request, "movementSearch"))
        if (const Value* types = get(fields(*search), "types"))
            for (const Value& t : items(*types))
                if (as_text(t) != "normal" && as_text(t) != "ceiling" && as_text(t) != "stepping")
                    throw std::invalid_argument("Select only normal, ceiling and stepping movement types");
    SearchWork work(settings.max_solver_calls, started + settings.seconds);
    const auto unfinished = [&](const std::string& reason) {
        return object({{"status", text(reason == "cancelled" ? "cancelled" : "unknown")},
                       {"termination", text(reason)},
                       {"best", kNull},
                       {"windows", array({})},
                       {"finalAttempts", array({})},
                       {"routeGeneration", kNull},
                       {"expandedPrefixes", integer_value(0)},
                       {"movementGeneration", array({})},
                       {"work", codec::encode(work.summary())},
                       {"compiler", Compiler(true).summary()},
                       {"elapsedSeconds", real(seconds_now() - started)},
                       {"threshold", real(0.)},
                       {"objectiveOptimalityProven", boolean(false)},
                       {"minimumTicksProven", boolean(false)}});
    };
    if (run.cancelled()) return unfinished("cancelled");
    const Object& f = fields(fixture);
    const WorkOnlyMode mode(settings.work_only);
    try {
        return search_event_routes(run, request_value, get_or_null(f, "terminalGoal"), get_or_null(f, "discoverySettings"),
                                   get_or_null(f, "anchorSearch"), settings, initial_jump_inputs, checkpoint_identity);
    } catch (const Timeout& error) {
        return unfinished(error.what());
    }
}

TransferBounds transfer_bounds(const Scene& scene, const GuidePlan& guides, const MotionBound& motion,
                               const TransferBounds& saved) {
    Compiler compiler(true);
    GateCache cache;
    Gate gate(std::make_shared<InteractionGate>(scene), cache, compiler, 1);
    return transfer_bounds(scene, guides, motion, gate, saved, {});
}

namespace {

// The best candidate's witness replayed on the scene.
Value replay_witness(const Scene& scene, const Value& best_value, Compiler& compiler) {
    const SolveHooks hooks = compiler.hooks();
    const Object& best = fields(best_value);
    const Route route = prepare_route(at(best, "route"));
    const Value route_value = to_value(route);
    if (!json_equal(to_value(route.initial), to_value(scene.initial)))
        throw std::invalid_argument("Replay changed the original initial state");
    Plan scheduled = schedule(route, {0});
    const VerticalCheck check = validate_vertical_schedule(route, at(best, "profiles"), scheduled);
    if (!check.feasible) return object({{"passed", boolean(false)}, {"reason", text("vertical_replay")}});
    scheduled.vertical = check.vertical;
    const Value vertical_value = to_value(check);
    const Object& vertical = fields(vertical_value);
    const Value plan_value = to_value(scheduled);
    const Object& plan = fields(plan_value);
    // A work-only run replays without the compile and scene-check budgets, as it solves without them.
    const double seconds = work_only() ? INFINITY : 5;
    Object request = fields(compiler.compile(route_value, plan_value, seconds));
    const SceneInitial& initial = scene.initial;
    const Value objective = to_value(route.guide_objective.value_or(route.objective));
    const Object& candidate_in = fields(at(best, "candidate"));
    put(request, "version", integer_value(1));
    put(request, "ticks", at(plan, "ticks"));
    put(request, "position", array({value(initial.position[0]), value(initial.position[2])}));
    put(request, "velocity", array({value(initial.velocity[0]), value(initial.velocity[2])}));
    put(request, "yaw", at(candidate_in, "yaw"));
    put(request, "threshold", route.physics_threshold ? value(*route.physics_threshold) : real(.005));
    put(request, "walls", at(plan, "walls"));
    put(request, "contacts", at(plan, "contacts"));
    put(request, "objective", object(with(fields(objective), "tick", at(plan, "ticks"))));
    const Problem problem = prepare_problem(object(std::move(request)));
    const Value& model = get_or_null(candidate_in, "model");
    // A relaxed search witness replays its own acceleration vectors.
    Candidate replayed = !is_null(model) && as_text(model) == "relaxed_disk"
                             ? validate_controls(problem, at(candidate_in, "controls"))
                             : validate(problem, numbers(problem.yaw));
    replayed.raw_movement = raw_movement(problem, replayed);
    Object candidate = fields(to_value(replayed));
    bool support = true;
    const std::vector<RouteBlock>& blocks = route.blocks;
    const Array& positions = items(at(candidate, "positions"));
    for (const Value& check : items(at(plan, "supportChecks"))) {
        const Array& c = items(check);
        const Array& at_tick = items(positions.at(static_cast<std::size_t>(as_int(c.at(0)))));
        support = support && supports(blocks.at(static_cast<std::size_t>(as_int(c.at(1)))),
                                      num(at_tick.at(0)).value, num(at_tick.at(1)).value, as_text(c.at(2)));
        if (!support) break;
    }
    put(candidate, "friction", numbers(problem.friction));
    const Value checked = check_geometry(to_value(scene.collision_scene.value()), plan, candidate, vertical, hooks, seconds);
    const bool same = json_equal(at(candidate, "positions"), at(candidate_in, "positions")) &&
                      json_equal(at(candidate, "velocity"), at(candidate_in, "velocity"));
    const bool feasible = is_truthy(at(candidate, "feasible"));
    return object({{"passed", boolean(feasible && support && is_truthy(at(fields(checked), "feasible")) && same)},
                   {"scalarFeasible", at(candidate, "feasible")},
                   {"supports", boolean(support)},
                   {"geometry", checked},
                   {"exactHorizontalReplay", boolean(same)},
                   {"ticks", at(plan, "ticks")},
                   {"threshold", value(problem.threshold)},
                   {"objective", at(candidate, "objective")},
                   {"objectiveHasY", boolean(false)},
                   {"model", model}});
}

}  // namespace

Value replay_witness(const Scene& scene_value, const Value& best_value) {
    Compiler compiler(false);
    return replay_witness(scene_value, best_value, compiler);
}

Value solve_case(const Value& fixture_value, const SolveCaseOptions& options) {
    const Object& fixture = fields(fixture_value);
    if (get(fixture, "spatialSettings"))
        throw std::invalid_argument("Legacy spatialSettings is not event discovery; use discoverySettings version1");
    const Value& request = at(fixture, "request");
    const Value cfg = movement_settings(prepare_scene(request));
    const std::int64_t max_inputs = as_int(at(fields(cfg), "maxInputs"));
    // The initial-jump domain from the fixture's initialJumpInputs.
    Value inputs = get_or_null(fixture, "initialJumpInputs");
    if (!is_null(inputs)) {
        std::vector<std::int64_t> sorted;
        for (const Value& t : items(inputs)) {
            const auto* n = std::get_if<std::int64_t>(&t.data);
            if (!n || *n < 0 || *n >= max_inputs) throw std::invalid_argument("Initial jump inputs must fit the solve horizon");
            if (std::find(sorted.begin(), sorted.end(), *n) == sorted.end()) sorted.push_back(*n);
        }
        if (sorted.empty()) throw std::invalid_argument("Initial jump inputs must fit the solve horizon");
        std::sort(sorted.begin(), sorted.end());
        Array out;
        for (std::int64_t t : sorted) out.push_back(integer_value(t));
        inputs = array(std::move(out));
    }
    const Value identity = object({{"initialJumpInputs", inputs}, {"searchHorizon", integer_value(max_inputs)}});
    const Settings settings = task_settings(fixture_value, options);
    Run run{options};
    const Value result = find_checkpoint_route(run, request, fixture_value, settings, inputs, identity);
    Array validation;
    const Object& r = fields(result);
    if (!is_null(at(r, "best"))) {
        const WorkOnlyMode mode(settings.work_only);  // the run's mode, which its search restored
        const Value checked = replay_witness(prepare_scene(at(r, "effectiveRequest")), at(r, "best"));
        validation.push_back(checked);
        if (!is_truthy(at(fields(checked), "passed")))
            throw std::runtime_error("Automatic route incumbent failed independent physical replay");
    }
    const Value validation_value = array(std::move(validation));
    if (options.store) {
        SearchSaver saver(options.store, options.metadata, kNull, run.windows);
        saver.finish(result, validation_value);
    }
    return object({{"result", result}, {"validation", validation_value}});
}

}  // namespace pkc
