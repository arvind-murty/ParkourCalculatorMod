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
#include "../spatial/surface_records.hpp"
#include "../work_records.hpp"
#include "application_records.hpp"
#include "anchors/guide_records.hpp"
#include "anchors/policy_internal.hpp"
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
#include "pkc/numerics/builders.hpp"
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
#include "pkc/spatial/surfaces.hpp"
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
Program empty_program(const SceneInitial& initial, double threshold) {
    Program program;
    program.initial = {initial.on_ground.value_or(true), initial.position[1],
                       initial.previous_horizontal_collision.value_or(false), initial.velocity[1]};
    program.profile.position = {program.initial.position};
    program.profile.velocity = {program.initial.velocity};
    program.profile.grounded = {program.initial.on_ground};
    program.profile.ladder_ticks = {false};
    program.profile.landing_phase = LandingPhase::post;
    program.terminal = ProgramTerminal::open;
    // Omitting the default preserves the root's saved form.
    if (threshold != .005) program.threshold = threshold;
    return program;
}

namespace {

// The scene's motion bound, from a sampled coefficient compile.
MotionBound motion_bound(const Scene& scene, Compiler& compiler, double seconds) {
    CoefficientRequest request{{true, true, false}, {false, true, false}, scene.inputs, true, {}, std::nullopt, false};
    const Coefficients sample = compiler.compile(request, seconds);
    const std::vector<double>& magnitude = sample.magnitude;
    const std::array<double, 3>& velocity = scene.initial.velocity;
    double carried = -INFINITY, largest = -INFINITY;
    for (std::size_t i = 0; i < std::min(magnitude.size(), sample.friction.size()); ++i) {
        const double m = magnitude[i], f = sample.friction[i];
        carried = std::max(carried, f * m / (1 - f));
    }
    for (double m : magnitude) largest = std::max(largest, m);
    const double speed = std::max(std::hypot(velocity[0], velocity[2]), carried);
    return {speed + 1e-8, speed + largest + 1e-8, magnitude.at(0)};
}

// An ordinary jump's landed flight: its duration, per-state Y position, carry and ground flag,
// and the target contact.
struct OrdinaryJump {
    std::int64_t duration = 0;
    std::vector<double> positions, velocities;
    std::vector<bool> grounded;
    std::vector<VerticalContactRow> contacts;
};

// The ordinary jump from `source_top` to `target_top`, or nullopt when it never lands.
std::optional<OrdinaryJump> ordinary_jump(double source_top, double target_top, double threshold) {
    constexpr std::int64_t kMaxInputs = 200;
    std::vector<std::optional<double>> jumps(kMaxInputs);
    jumps[0] = kJumpVelocity;
    const std::vector<bool> sneak(kMaxInputs, false);
    OrdinaryJump out;
    std::vector<VerticalContactRow>& contacts = out.contacts;
    double y = source_top, vy = rest_carry();
    bool ground = true;
    out.positions = {y};
    out.velocities = {vy};
    out.grounded = {ground};
    for (std::int64_t tick = 0; tick < kMaxInputs; ++tick) {
        std::vector<VerticalFailure> failures;
        StepResult step = vertical_step(contacts, jumps, sneak, threshold, tick, y, vy, false, ground, 0, &failures);
        if (step.carry < 0 && y >= target_top && step.proposed <= target_top) {
            contacts = {VerticalContactRow{tick + 1, -1, target_top, false, {}, {}, {}, {}}};
            failures.clear();
            step = vertical_step(contacts, jumps, sneak, threshold, tick, y, vy, false, ground, 0, &failures);
        }
        if (!failures.empty())
            throw std::invalid_argument("The existing vertical model rejected the derived profile: " +
                                        dumps(codec::encode(failures), false, false));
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
std::optional<std::pair<std::int64_t, std::vector<double>>> ordinary_jump_profile(double source_top,
                                                                                  double target_top,
                                                                                  double threshold) {
    const std::optional<OrdinaryJump> jump = ordinary_jump(source_top, target_top, threshold);
    if (!jump) return std::nullopt;
    std::vector<double> positions;
    for (double y : jump->positions) positions.push_back(y);
    return std::make_pair(jump->duration, std::move(positions));
}

std::optional<Profile> ordinary_jump_program_profile(double source_top, double target_top,
                                                     double threshold) {
    const std::optional<OrdinaryJump> jump = ordinary_jump(source_top, target_top, threshold);
    if (!jump) return std::nullopt;
    Profile p;
    p.duration = jump->duration;
    p.position = jump->positions;
    p.velocity = jump->velocities;
    p.grounded = jump->grounded;
    p.jump.assign(static_cast<std::size_t>(jump->duration), false);
    p.jump.at(0) = true;
    p.sneak.assign(static_cast<std::size_t>(jump->duration), false);
    p.ladder_ticks.assign(static_cast<std::size_t>(jump->duration) + 1, false);
    for (const VerticalContactRow& c : jump->contacts) p.contacts.push_back({c.state, c.direction, c.plane});
    p.landing_phase = LandingPhase::pre;
    return p;
}

namespace {

// The flight bound's state covers of guide `name`: its landing covers, grown by the movement after a support check
// when they were taken before it.
std::vector<NumBox> state_covers(const GuidePlan& guides, const std::string& name, const MotionBound& motion) {
    const std::vector<NumBox>* covers = guides.covers.find(name);
    if (!covers || covers->empty()) return {};
    double pad = 0.;
    if (guides.cover_phase != CoverPhase::post) {
        pad = motion.movement_after_support_check ? *motion.movement_after_support_check : 0.;
        if (!std::isfinite(pad) || pad <= 0) return {};
    }
    std::vector<NumBox> out;
    for (const NumBox& box : *covers)
        out.push_back({box[0] - pad, box[1], box[2] - pad, box[3] + pad, box[4],
                       box[5] + pad});
    return out;
}

}  // namespace

// The transfer-time bound from anchor `source` to `target` (threshold 0).
TransferBound transfer_bound(const Scene& scene, const GuidePlan& guides, const std::string& source,
                             const std::string& target, const MotionBound& motion, Gate& gate,
                             const std::function<void()>& check) {
    const SceneGeometry& geometry = gate.core->geometry();
    const Face &from = geometry.face(source), &to = geometry.face(target);
    // The start: the source face's cover point nearest the cover bounding box's centre.
    std::vector<NumBox> covered;
    for (const Rect& c : from.cover) covered.push_back({c[0], from.plane, c[1], c[2], from.plane, c[3]});
    double x0 = INFINITY, z0 = INFINITY, x1 = -INFINITY, z1 = -INFINITY;
    for (const NumBox& b : covered) {
        x0 = std::min(x0, b[0]), z0 = std::min(z0, b[2]);
        x1 = std::max(x1, b[3]), z1 = std::max(z1, b[5]);
    }
    const GuidePoint start = nearest(covered, {(x0 + x1) / 2, from.plane, (z0 + z1) / 2});
    TransferBound record;
    record.source = source;
    record.target = target;
    record.source_plane = from.plane;
    record.source_cover = from.cover;
    record.threshold = 0.;
    const auto with_reason = [&](TransferBoundReason reason) {
        record.reason = reason;
        return record;
    };
    const auto profile = ordinary_jump_profile(from.plane, to.plane, 0.);
    if (!profile) return with_reason(TransferBoundReason::no_ordinary_profile);
    const auto& [duration, positions] = *profile;
    record.ordinary_ticks = duration;
    struct Possible {  // an underside the ordinary jump's head could reach between two ticks
        const Face* face;
        std::int64_t tick;
    };
    std::vector<Possible> possible;
    for (const Face& f : geometry.faces(1, -1)) {
        if (check) check();
        const double plane = f.plane;  // the feet' height at which the head meets it
        for (std::int64_t t = 0; t + 1 < duration; ++t)
            if (positions[t] <= plane && plane < positions[t + 1]) {
                possible.push_back({&f, t});
                break;
            }
    }
    const std::vector<MovementType> types = movement_settings(scene).domain.types;
    const bool ceilings = std::find(types.begin(), types.end(), MovementType::ceiling) != types.end();
    if (!ceilings || !scene.ceiling_hits.value_or(true)) {
        possible.clear();
        record.ceiling_domain = CeilingDomain::disabled;
    }
    if (possible.empty()) {
        record.ticks = duration;
        record.status = TransferBoundStatus::bounded;
        return with_reason(TransferBoundReason::no_shortening_ceiling_height_window);
    }
    const std::vector<NumBox> covers = state_covers(guides, source, motion);
    if (covers.empty() || !motion.stored_speed_norm || !std::isfinite(*motion.stored_speed_norm))
        return with_reason(TransferBoundReason::unknown_launch_enclosure);
    const double speed = *motion.stored_speed_norm;
    for (const NumBox& cover : covers) {
        if (check) check();
        Scene family_scene = scene;
        family_scene.initial.position = start;
        family_scene.initial.velocity = {0., rest_carry(), 0.};
        family_scene.start_face = source;
        family_scene.goal_face = target;
        Program prefix = empty_program(family_scene.initial, 0.);
        prefix.terminal_support = source;
        GenerationContext context;
        context.state = prefix.initial;
        context.program = std::make_shared<const Program>(std::move(prefix));
        context.max_inputs = duration;
        context.threshold = 0.;
        const std::optional<MovementChoice> choice =
            event_choice(context, MovementType::normal, context.state, duration, true, ChoiceParts{});
        if (!choice) return with_reason(TransferBoundReason::unknown_scalar_approach);
        const std::optional<Program> program = append_choice(*context.program, *choice);
        if (!program) throw std::invalid_argument("append_choice rejected the transfer's ordinary jump");
        const std::shared_ptr<const Preparation> prepared = gate.prepare(*program, family_scene, false);
        if (!prepared) return with_reason(TransferBoundReason::unknown_scalar_approach);
        const auto analysis = gate.analyze_open(*prepared, {{{cover[0], cover[2]},
                                                             {cover[3], cover[5]},
                                                             {-speed, -speed},
                                                             {speed, speed}}});
        for (const Possible& c : possible)
            // The underside is out of reach only when every cover rectangle is.
            for (std::size_t k = 0; k < c.face->cover.size(); ++k) {
                if (check) check();
                const InteractionProof proof =
                    query_interaction({std::nullopt, c.face->name, c.face->cover[k], contact_region(*c.face, k),
                                       InteractionRole::approach_prerequisite, false, std::nullopt,
                                       {{c.tick, MovementPhase::y}}},
                                      analysis->envelopes, interaction_context_key(analysis->envelopes));
                record.ceilings.push_back({c.face->name, c.tick, proof.status, proof.id});
                record.proof_ids.push_back(proof.id);
                if (proof.status != InteractionStatus::absent)
                    return with_reason(TransferBoundReason::shortening_ceiling_not_excluded);
            }
    }
    record.ticks = duration;
    record.status = TransferBoundStatus::bounded;
    return with_reason(TransferBoundReason::shortening_ceilings_unreachable);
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
TurnsSummary turns_summary(const Observations& observations) {
    TurnsSummary result;
    for (const auto& [_, e] : observations.decisions.items) {
        SpanTurns& g = result[std::to_string(e.span)];
        (e.mode == ComparisonMode::turnaround ? g.turnaround : g.ordinary) += 1;
        if (e.selected) g.selected += *e.selected;
        for (const TurnDistance& d : e.distances) {
            g.raw_distances.push_back(d.raw_distance);
            g.shifted_distances.push_back(d.shifted_distance);
        }
        for (const ObservationQuery& q : e.queries) {
            ++g.outcomes[std::string(codec::enum_name(q.status))];
            g.solver_seconds = g.solver_seconds + q.elapsed_seconds;
            const auto metric = [&q](const char* name) {
                const std::int64_t* n = q.metrics.counts.find(name);
                return n ? *n : 0;
            };
            g.wrapper_calls += metric("solverCalls");
            g.worker_launches += metric("workerLaunches");
            g.feasible_seed_returns += metric("feasibleSeedReturns");
        }
        for (const ObservationReplay& r : e.replays) g.replay_flips += r.would_flip;
    }
    return result;
}

namespace {

// ---- the run

// Work-only mode for a scope: set, then restored however the scope ends.
struct WorkOnlyMode {
    bool previous = work_only();
    explicit WorkOnlyMode(bool enabled) { set_work_only(enabled); }
    ~WorkOnlyMode() { set_work_only(previous); }
};

WitnessReplay replay_witness(const Scene& scene, const RouteBest& best, Compiler& compiler);  // with the public one

}  // namespace

MovementSettings event_movement_settings(const Scene& scene) {
    MovementSettings cfg = movement_settings(scene);
    std::vector<MovementType>& types = cfg.domain.types;
    types.erase(std::remove_if(types.begin(), types.end(),
                               [](MovementType t) {
                                   return t != MovementType::normal && t != MovementType::ceiling &&
                                          t != MovementType::stepping;
                               }),
                types.end());
    return cfg;
}

namespace {

// A node solve's services: the scoped work, the relaxed dispatch on the gate's core and the core's analysis.
NodeSolve solve_services(Run& run, Gate& gate, const std::shared_ptr<SearchWork>& work, NumericalBackend numerical,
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
    if (numerical == NumericalBackend::relaxed || numerical == NumericalBackend::relaxed_pipeline ||
        numerical == NumericalBackend::full_strength) {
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
        relaxed.pipeline = numerical == NumericalBackend::relaxed_pipeline;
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
        if (numerical == NumericalBackend::full_strength) {
            h.numerical = entry(DispatchMode::full_strength, "full_strength");
        } else {
            h.numerical = entry(DispatchMode::solve, "solve");
            h.confirm = entry(DispatchMode::confirmed, "confirmed");
        }
    }
    std::shared_ptr<InteractionGate> core = gate.core;
    h.analyze_model = [core](const Route& route, const Plan& plan, const VerticalCheck& vertical,
                             const SolveScope& scope) {
        return core->analyze_model(route, plan, vertical, &scope);
    };
    h.check_generation = [&run, scoped, deadline] {  // cancellation, work and deadline
        if (run.cancelled()) throw Timeout(Termination::cancelled);
        scoped->check();
        if (deadline && seconds_now() >= *deadline) throw Timeout(Termination::constraint_generation_deadline);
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
    MovementSettings cfg;
    std::optional<CheckpointIdentity> checkpoint_identity;
    MotionBound motion;
    AnchorPolicy anchor_policy;
    GuidePlan guide_plan;
    FaceGoal task;
    std::string faces_id;  // the digest of the scene's face table, naming the geometry frames and goals refer to
    SearchCaps caps;
    std::int64_t event_audits = 0, required_event_rejections = 0;  // the adapter's counts
    double deadline = 0, started = 0, candidate_seconds = 1, score_seconds = 30;
    std::int64_t batch_size = 24;
    bool minimum_run_pruning = true;
    NumericalBackend numerical_backend = NumericalBackend::ipopt;
};

struct GoalSearch {
    DfsState state;
    SessionSummary summary;
};

bool same_initial(const ScalarState& a, const ScalarState& b) {
    return a.on_ground == b.on_ground && a.position == b.position &&
           a.previous_horizontal_collision == b.previous_horizontal_collision && a.velocity == b.velocity;
}

bool same_initial(const SceneInitial& a, const SceneInitial& b) {
    for (std::size_t axis = 0; axis < a.position.size(); ++axis)
        if (a.position[axis] != b.position[axis] || a.velocity[axis] != b.velocity[axis])
            return false;
    return a.yaw == b.yaw && a.on_ground == b.on_ground &&
           a.previous_horizontal_collision == b.previous_horizontal_collision;
}

// The corridor the event search runs the anchor DFS under: the scene's face table, with no request or guide.
EventCorridor search_corridor(const std::string& faces_id) {
    EventCorridor corridor;
    corridor.schema = 1;
    corridor.faces = faces_id;
    return corridor;
}

// The anchor DFS for one session of the event search, resuming `resume` (the last session's state) when given.
GoalSearch search_goals(Run& run, Session& s, const std::shared_ptr<SearchWork>& work,
                        const std::optional<DfsState>& resume, const EventSearchSnapshot& outer_state) {
    Program seed = empty_program(s.scene.initial, 0.);
    seed.terminal_support = scene_geometry(s.scene).start_face(s.scene).name;
    const std::vector<Program> roots = resume ? resume->initial_roots : std::vector<Program>{seed};
    if (roots.empty()) throw std::invalid_argument("DFS roots must preserve original state and zero inertia thresholds");
    for (const Program& p : roots)
        if (!same_initial(p.initial, seed.initial) || p.threshold.value_or(.005) != 0.)
            throw std::invalid_argument("DFS roots must preserve original state and zero inertia thresholds");
    auto anchors = std::make_shared<AnchorScene>(s.scene);
    for (const Program& p : roots)
        if (!within_caps(s.caps, p)) throw std::invalid_argument("DFS roots violate the decision domain");
    Array root_keys;
    for (const Program& p : roots) root_keys.push_back(text(program_search_key(p)));
    const std::string context = digest(object({
        {"version", integer_value(8)},
        {"kind", text("ordered_goal_dfs")},
        {"movementGenerationPolicy", integer_value(17)},
        {"constraintGenerationPolicy", integer_value(kGenerationPolicy)},
        {"scene", scene_without_search(s.scene)},
        {"domain", codec::encode(s.cfg.domain)},
        {"roots", array(root_keys)},
        {"goals", array({})},
        {"terminal", kNull},
        {"corridor", codec::encode(search_corridor(s.faces_id))},
        {"filter", codec::encode(s.checkpoint_identity)},
        {"physics", codec::encode(s.motion)},
        {"eventStagePolicy", integer_value(4)},
        {"anchorPolicy", semantic_settings(s.anchor_policy)},
        {"guidePlan", text(s.guide_plan.id)},
        {"minimumRunPolicy", s.minimum_run_pruning ? integer_value(kMinimumRunPolicy) : kNull},
        {"comparisonPolicy", integer_value(kComparisonPolicy)},
        {"numericalBackend", codec::encode(s.numerical_backend)},
        {"routeStagePolicy", integer_value(2)},
        {"routeCommitPolicy", integer_value(1)},
        {"routeProposalPolicy", integer_value(1)},
        {"frameEndPolicy", integer_value(1)},
        {"queuePolicy", integer_value(1)},
    }));
    DfsState state;
    if (resume) {
        state = *resume;
        if (state.version != 8 || state.context != context)
            throw std::invalid_argument("Incompatible DFS continuation; old checkpoint queues require explicit reconstruction");
    } else {
        state.version = 8;
        state.context = context;
        state.initial_roots = roots;
    }
    state.observations.enabled = s.anchor_policy.observability;
    ++state.session;
    const std::int64_t prior_calls = state.cumulative_calls, initial_expanded = state.expanded;
    if (!run.core) run.core = std::make_shared<InteractionGate>(s.scene);
    Gate gate(run.core, run.gate_cache, run.counted, s.candidate_seconds);

    auto adapter = std::make_shared<AnchorAdapter>(s.scene, s.task, s.anchor_policy, s.guide_plan, anchors);
    const Scene scene_value = s.scene;
    DfsHooks h;
    h.monotonic = [] { return seconds_now(); };
    h.cancelled = [&run] { return run.cancelled(); };
    h.progress = run.options.save_progress && run.options.make_saver;
    if (h.progress) {
        run.saver = run.options.make_saver(outer_state, run.windows);
        if (const auto& observe = run.options.observe_publication) {
            const std::shared_ptr<SearchSaver> saver = run.saver;
            const auto saved = [saver, observe, outer_state](const char* hook, bool progress) {
                return [saver, observe, outer_state, hook, progress](const Snapshot& state) {
                    if (progress)
                        saver->progress(*state);
                    else
                        saver->save(*state);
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
    h.termination = [work] { return work->termination; };
    h.transfer_bounds = [&s, &gate, work](const TransferBounds& saved) {
        return transfer_bounds(s.scene, s.guide_plan, s.motion, gate, saved, [work] { work->check(); });
    };
    h.prepare = [&gate, scene_value](const Program& program) { return gate.prepare(program, scene_value, false); };
    h.prepare_leg = [&gate, scene_value](const Program& program, const std::string& landing) {
        Scene leg = scene_value;
        leg.goal_face = landing;
        return gate.prepare(program, leg, true);
    };
    h.begin_solve = [&run, &gate, &s, work](const Program&) {
        return solve_services(run, gate, work, s.numerical_backend,
                              std::max(.001, std::min(s.score_seconds, s.deadline - seconds_now())));
    };
    h.begin_leg = [&run, &gate, work](const Program&, NumericalBackend numerical, double seconds, bool own_work) {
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
    o.faces_id = s.faces_id;
    o.roots = roots;
    o.task_face = s.task.face;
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
    o.records = run.options.records;
    DfsSearch search(std::move(state), std::move(o), std::move(h), run.core, anchors, adapter);
    Ending ending;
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
        ending = search.run();
    }
    GoalSearch out{search.state(), {}};
    out.summary.ending = ending;
    out.summary.expanded = out.state.expanded - initial_expanded;
    out.summary.interaction_gate = gate.summary();
    out.summary.viability_checked = search.viability_checked();
    out.summary.viability_excluded = search.viability_excluded();
    return out;
}

// The last session's part of the event search's report, from its final DFS state `dfs`.
Object session_report(const EventSearchState& state, const SessionSummary& last, const EventTotals& totals,
                      const Settings& settings) {
    const DfsState& dfs = *state.dfs;
    const std::string faces_id = scene_geometry(state.task.scene).table_id();
    const Value adapter_summary = object({{"eventAudits", integer_value(totals.event_audits)},
                                          {"requiredEventRejections", integer_value(totals.required_event_rejections)},
                                          {"backend", text("anchor_goals_v1")},
                                          {"faces", text(faces_id)},
                                          {"filtering", text("physical_constraints_and_required_events")},
                                          {"anchorPolicy", codec::encode(state.anchor_policy.value())},
                                          {"guidePlan", codec::encode(state.guide_plan.value())},
                                          {"visitScope", text("acyclic_owners_with_current_owner_hops")}});
    std::vector<Generation> generations;
    for (const auto* group : {&dfs.frames, &dfs.stack, &dfs.goal_queue})
        for (const std::shared_ptr<Frame>& frame : *group) generations.push_back(frame->generation);
    return Object{{"windows", codec::encode(dfs.windows)},
                  {"finalAttempts", codec::encode(dfs.final_attempts)},
                  {"corridor", codec::encode(search_corridor(faces_id))},
                  {"adapter", adapter_summary},
                  {"movementGeneration", codec::encode(generations)},
                  {"totalExpandedPrefixes", integer_value(dfs.expanded)},
                  {"threshold", real(0.)},
                  {"order", text("goal_arrival_depth_first")},
                  {"comparisonPolicy", text("goal_arrival_dfs")},
                  {"interactionGate", codec::encode(last.interaction_gate)},
                  {"viability", object({{"checked", integer_value(last.viability_checked)},
                                        {"excluded", integer_value(last.viability_excluded)}})},
                  {"minimumRunPruning",
                   object({{"enabled", boolean(settings.minimum_run_pruning)},
                           {"version", integer_value(kMinimumRunPolicy)},
                           {"excluded", integer_value(static_cast<std::int64_t>(dfs.minimum_run_exclusions.size()))},
                           {"scope", text("protected_hard_anchor_ticks")},
                           {"comparisonPolicy", integer_value(kComparisonPolicy)},
                           {"certifiedDominance", boolean(false)}})}};
}

// The request's discoverySettings: version 1 and positive limits.
DiscoveryLimits discovery_settings(const Value& settings) {
    DiscoveryLimits limits;
    if (is_null(settings)) return limits;
    const Object& given = fields(settings);
    for (const auto& [key, _] : given)
        if (key != "version" && key != "maxGraphExpansions" && key != "maxGuideMaterializations")
            throw std::invalid_argument("Unsupported discoverySettings field");
    const auto integer_or = [&given](const char* key, std::int64_t fallback) -> std::optional<std::int64_t> {
        const Value* value = get(given, key);
        if (!value) return fallback;
        const auto* n = std::get_if<std::int64_t>(&value->data);
        return n ? std::optional<std::int64_t>(*n) : std::nullopt;
    };
    if (integer_or("version", 1) != 1) throw std::invalid_argument("Unsupported discoverySettings version");
    limits.max_graph_expansions = integer_or("maxGraphExpansions", limits.max_graph_expansions).value_or(0);
    limits.max_guide_materializations =
        integer_or("maxGuideMaterializations", limits.max_guide_materializations).value_or(0);
    if (limits.max_graph_expansions < 1 || limits.max_guide_materializations < 1)
        throw std::invalid_argument("Discovery work limits must be positive integers");
    return limits;
}

std::int64_t max_index(const std::vector<std::shared_ptr<Frame>>& frames) {
    std::int64_t out = -1;
    for (const std::shared_ptr<Frame>& f : frames) out = std::max(out, f->index);
    return out;
}

// One between-search save of the event state: a full save with no repair.
void save_state(Run& run, const EventSearchState& state) {
    if (!state.dfs) throw std::logic_error("a between-search save follows a search");
    const auto saver = run.options.make_saver(encode_event_search_snapshot(state), run.windows);
    saver->save(*encode_search_snapshot(*state.dfs, RepairTargets{}));
    run.windows = saver->windows();
}

// The event search's report: the last session's part, when a session ran, and the search's totals.
Value event_report(const EventSearchResult& search, const Settings& settings) {
    const EventSearchState& state = search.state;
    const EventTotals& totals = search.totals;
    const DfsState* dfs = state.dfs ? &*state.dfs : nullptr;
    Object report = search.last ? session_report(state, *search.last, totals, settings) : Object{};
    const NumericalStatus status = state.best ? NumericalStatus::feasible
                                   : totals.ending.termination == Termination::cancelled ? NumericalStatus::cancelled
                                                                                         : NumericalStatus::unknown;
    put(report, "status", codec::encode(status));
    put(report, "termination", codec::encode(totals.ending.termination));
    if (totals.ending.message) put(report, "message", text(*totals.ending.message));
    put(report, "best", codec::encode(state.best));
    put(report, "searchState", codec::encode(state));
    put(report, "task", codec::encode(state.task));
    put(report, "faces", codec::encode(scene_geometry(state.task.scene).all_faces()));  // reports name faces from it
    WorkCounts work;
    for (const char* k : kNumericalCounts) work[k] = 0;
    for (const auto& [name, n] : totals.numerical.items) work[name] = n;
    work["solverCalls"] = totals.calls;
    work["maxSolverCalls"] = settings.max_solver_calls;
    put(report, "work", codec::encode(work));
    put(report, "expandedPrefixes", integer_value(totals.expanded));
    put(report, "elapsedSeconds", real(search.elapsed_seconds));
    put(report, "compiler", codec::encode(search.compiler));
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
    put(report, "resume", object({{"exact", boolean(search.resumed)}, {"session", integer_value(state.sessions)}}));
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
                    {"observations", codec::encode(turns_summary(dfs->observations))},
                    {"runDeferrals", integer_value(static_cast<std::int64_t>(dfs->minimum_run_exclusions.size()))},
                    {"runRestorations", integer_value(restorations)},
                    {"unresolvedBranches", integer_value(unresolved)}}));
    }
    put(report, "routeGeneration",
        object({{"backend", text(backend)},
                {"expansions", integer_value(totals.used_expansions)},
                {"materializations", integer_value(totals.used_materializations)},
                {"completeEnumeration", boolean(false)}}));
    return object(std::move(report));
}

// The event route search over the request's sessions.
EventSearchResult search_event_routes(Run& run, const SearchTask& input, const Settings& settings,
                          const std::optional<CheckpointIdentity>& checkpoint_identity) {
    const double started = seconds_now(), deadline = started + settings.seconds;
    const DiscoveryLimits& limits = settings.discovery;
    Scene scene = input.scene;
    const FaceGoal& task = input.goal;
    const AnchorPolicy& anchor_policy = settings.anchor_policy;
    const MovementSettings cfg = event_movement_settings(scene);
    // The resolved settings replace the declared ones, so every later reader sees them whole.
    const MovementSearch resolved = movement_search(cfg);
    scene.movement_search = resolved;
    const std::string context = digest(object({{"policy", integer_value(5)},
                                               {"comparisonPolicy", integer_value(kComparisonPolicy)},
                                               {"anchorPolicy", semantic_settings(anchor_policy)},
                                               {"constraintPolicy", integer_value(16)},
                                               {"numericalPolicy", integer_value(1)},
                                               {"scene", scene_without_search(scene)},
                                               {"task", codec::encode(task)},
                                               {"roots", kNull},
                                               {"filter", codec::encode(checkpoint_identity)},
                                               {"minimumRuns", boolean(settings.minimum_run_pruning)},
                                               {"domain", codec::encode(cfg.domain)},
                                               {"postAlarm", codec::encode(settings.post_alarm)}}));
    std::optional<EventSearchState> saved;
    if (run.options.load_resume_state) saved = run.options.load_resume_state();
    if (saved) {
        if (saved->schema != EventSearchState{}.schema || saved->context != context)
            throw std::invalid_argument("Incompatible automatic event continuation: another scene, task or policy");
    }
    EventSearchState state;
    if (saved) {
        state = std::move(*saved);
        scene = state.task.scene;
        scene.movement_search = resolved;
    } else {
        state.context = context;
        state.task = input;
    }
    ++state.sessions;
    if (saved) {
        const std::optional<Incumbent> saved_best =
            state.dfs && state.dfs->best ? state.dfs->best : state.best;
        if (saved_best) {
            if (!replay_witness(scene, saved_best->witness, run.counted).passed)
                throw std::invalid_argument("Saved automatic incumbent no longer passes independent replay");
            state.best = saved_best;
        }
    }
    if (!state.motion)
        state.motion = motion_bound(scene, run.counted,
                                    std::max(.001, std::min(settings.candidate_seconds, deadline - seconds_now())));
    // The anchor adapter's guide plan, with its encounter groups over the scene's faces.
    // Contract: docs/design/ANCHOR_POLICY_DECISIONS.md#o8--encounter-groups
    GuidePlan guide_plan = build_guides(scene, task, anchor_policy);
    {
        InteractionGate tables(scene);  // its face tables only
        guide_plan.groups = encounter_groups(guide_plan.anchors, tables);
    }
    state.anchor_policy = anchor_policy;
    state.guide_plan = guide_plan;

    Session s;
    s.scene = scene;
    s.motion = *state.motion;
    s.task = task;
    s.faces_id = scene_geometry(scene).table_id();
    s.anchor_policy = anchor_policy;
    s.guide_plan = std::move(guide_plan);
    s.checkpoint_identity = checkpoint_identity;
    s.caps = state.task.caps;
    s.deadline = deadline;
    s.started = started;
    s.candidate_seconds = settings.candidate_seconds;
    s.score_seconds = settings.seconds;
    s.batch_size = settings.max_candidates;
    s.minimum_run_pruning = settings.minimum_run_pruning;
    s.numerical_backend =
        settings.post_alarm == PostAlarm::ipopt ? NumericalBackend::relaxed : NumericalBackend::relaxed_pipeline;

    const bool progress = run.options.save_progress && run.options.make_saver;
    const std::int64_t max_prefixes = cfg.max_prefixes;
    EventTotals totals;
    std::optional<SessionSummary> last;
    while (seconds_now() < deadline && totals.calls < settings.max_solver_calls && totals.expanded < max_prefixes) {
        if (run.cancelled()) {
            totals.ending = {Termination::cancelled, std::nullopt};
            break;
        }
        auto work = std::make_shared<SearchWork>(settings.max_solver_calls - totals.calls, deadline);
        const std::int64_t before_depth = state.dfs ? max_index(state.dfs->stack) : -1;
        const std::int64_t before_frames = state.dfs ? state.dfs->next_frame : 0;
        s.cfg = cfg;
        s.cfg.max_prefixes = max_prefixes - totals.expanded;
        const EventSearchSnapshot outer_state = encode_event_search_snapshot(state);
        GoalSearch session = search_goals(run, s, work, state.dfs, outer_state);
        if (run.saver) run.windows = run.saver->windows();  // the saver's stored windows carry over
        state.dfs = std::move(session.state);
        last = std::move(session.summary);
        state.best = state.dfs->best;
        const DiscoveryWork& discovery_work = state.dfs->discovery_work.value();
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
        const std::int64_t after_depth = max_index(state.dfs->stack);
        const RouteAllocation allocation{made, last->expanded, last->ending.termination,
                                         before_depth, after_depth, after_depth > before_depth};
        totals.allocations.push_back(allocation);
        state.allocations.push_back(allocation);
        if (progress) save_state(run, state);
        totals.ending = last->ending;
        const Termination ended = totals.ending.termination;
        if (ended == Termination::error || ended == Termination::cancelled) break;
        const DfsState& dfs = *state.dfs;
        const bool active = !dfs.stack.empty() || !dfs.goal_queue.empty();
        bool open = false;
        for (const auto& [_, d] : dfs.discovery.items) open = open || !d.exhausted;
        const bool discoverable = open && totals.used_expansions < limits.max_graph_expansions &&
                                  totals.used_materializations < limits.max_guide_materializations;
        if (!active && !discoverable) break;
        if (!made && !last->expanded && dfs.next_frame == before_frames && !active) break;
    }
    if (seconds_now() >= deadline) totals.ending = {Termination::deadline, std::nullopt};
    else if (totals.calls >= settings.max_solver_calls)
        totals.ending = {Termination::numerical_call_limit, std::nullopt};
    else if (totals.expanded >= max_prefixes) totals.ending = {Termination::prefix_limit, std::nullopt};
    totals.event_audits = s.event_audits;
    totals.required_event_rejections = s.required_event_rejections;
    const double elapsed = seconds_now() - started;
    const CompilerSummary compiler = run.counted.summary();
    if (progress) save_state(run, state);
    return {std::move(state), std::move(last), std::move(totals), compiler, elapsed, saved.has_value()};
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
            out.seconds = number(value, key);
        } else if (key == "candidate_seconds") {
            out.candidate_seconds = number(value, key);
        } else if (key == "max_solver_calls") {
            out.max_solver_calls = integer(value, key, 1, 100000);
        } else if (key == "max_candidates") {
            out.max_candidates = integer(value, key, 1, 100000);
        } else if (key == "minimum_run_pruning") {
            const auto* flag = std::get_if<bool>(&value.data);
            if (!flag) throw std::invalid_argument("minimum_run_pruning must be boolean");
            out.minimum_run_pruning = *flag;
        } else if (key == "post_alarm") {
            out.post_alarm = codec::from_value<PostAlarm>(value, "post_alarm");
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

SearchTask prepare_search_task(const Value& fixture_value) {
    const Object& fixture = fields(fixture_value);
    const Value& request_value = at(fixture, "request");
    const Object& request = fields(request_value);
    Scene scene = prepare_scene(request_value);
    if (const Value* hits = get(request, "maxWallHits"); hits && is_truthy(*hits))
        throw std::invalid_argument("Intentional wall-hit experiments are excluded");
    if (scene.scene_model != SceneModel::collision_boxes || (scene.climbable_cells && !scene.climbable_cells->empty()))
        throw std::invalid_argument("Checkpoint search requires non-ladder collision geometry with maxWallHits=0");
    if (scene.movement_search && scene.movement_search->types)
        for (MovementType t : *scene.movement_search->types)
            if (t != MovementType::normal && t != MovementType::ceiling && t != MovementType::stepping)
                throw std::invalid_argument("Select only normal, ceiling and stepping movement types");
    FaceGoal goal = goal_spec(scene, get_or_null(fixture, "terminalGoal"));
    SearchCaps caps = search_caps(request);
    if (const Value* given = get(fixture, "initialJumpInputs"); given && !is_null(*given)) {
        const std::int64_t max_inputs = movement_settings(scene).domain.max_inputs;
        std::vector<std::int64_t>& sorted = caps.initial_jump_inputs.emplace();
        for (const Value& t : items(*given)) {
            const auto* n = std::get_if<std::int64_t>(&t.data);
            if (!n || *n < 0 || *n >= max_inputs)
                throw std::invalid_argument("Initial jump inputs must fit the solve horizon");
            if (std::find(sorted.begin(), sorted.end(), *n) == sorted.end()) sorted.push_back(*n);
        }
        if (sorted.empty()) throw std::invalid_argument("Initial jump inputs must fit the solve horizon");
        std::sort(sorted.begin(), sorted.end());
    }
    return {std::move(scene), std::move(goal), std::move(caps)};
}

Settings prepare_search_settings(const Value& fixture_value, const SolveCaseOptions& options, const SearchTask& task) {
    Settings out = task_settings(fixture_value, options);
    const Object& fixture = fields(fixture_value);
    out.discovery = discovery_settings(get_or_null(fixture, "discoverySettings"));
    const Value& anchors = get_or_null(fixture, "anchorSearch");
    out.anchor_policy = anchor_settings(is_truthy(anchors) ? anchors : object({}), task.scene);
    return out;
}

Value to_value(const CaseSearchResult& result, const Settings& settings) {
    if (const auto* search = std::get_if<EventSearchResult>(&result)) return event_report(*search, settings);
    const auto& stopped = std::get<InterruptedSearchResult>(result);
    const bool cancelled = stopped.ending.termination == Termination::cancelled;
    Object report{{"status", codec::encode(cancelled ? NumericalStatus::cancelled : NumericalStatus::unknown)},
                  {"termination", codec::encode(stopped.ending.termination)},
                  {"best", kNull},
                  {"windows", array({})},
                  {"finalAttempts", array({})},
                  {"routeGeneration", kNull},
                  {"expandedPrefixes", integer_value(0)},
                  {"movementGeneration", array({})},
                  {"work", codec::encode(stopped.work)},
                  {"compiler", codec::encode(stopped.compiler)},
                  {"elapsedSeconds", real(stopped.elapsed_seconds)},
                  {"threshold", real(0.)},
                  {"objectiveOptimalityProven", boolean(false)},
                  {"minimumTicksProven", boolean(false)}};
    if (stopped.ending.message) put(report, "message", text(*stopped.ending.message));
    return object(std::move(report));
}

// The checkpoint route search for a run with an initial-jump domain.
CaseSearchResult find_checkpoint_route(Run& run, const SearchTask& task, const Settings& settings,
                            const std::optional<CheckpointIdentity>& checkpoint_identity) {
    const double started = seconds_now();
    SearchWork work(settings.max_solver_calls, started + settings.seconds);
    const auto unfinished = [&](Ending ending) {
        return InterruptedSearchResult{std::move(ending), work.summary(), Compiler(true).summary(),
                                       seconds_now() - started};
    };
    if (run.cancelled()) return unfinished({Termination::cancelled, std::nullopt});
    const WorkOnlyMode mode(settings.work_only);
    try {
        return search_event_routes(run, task, settings, checkpoint_identity);
    } catch (const Timeout& error) {
        return unfinished({error.termination, error.message});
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

// Whether two point sequences hold the same values.
bool same_points(const std::vector<std::array<double, 2>>& a, const std::vector<std::array<double, 2>>& b) {
    return std::equal(a.begin(), a.end(), b.begin(), b.end(), [](const auto& p, const auto& q) {
        return p[0] == q[0] && p[1] == q[1];
    });
}

// The numerical problem the witness was solved on, rebuilt from its route and profile, with its vertical check.
std::pair<WitnessProblem, VerticalCheck> rebuild_witness_problem(const Scene& scene, const RouteBest& best,
                                                                 Compiler& compiler, double seconds) {
    WitnessProblem out{best.route.value(), std::nullopt, std::nullopt};
    const Route& route = out.route;
    if (!same_initial(route.initial, scene.initial))
        throw std::invalid_argument("Replay changed the original initial state");
    Plan scheduled = schedule(route);
    VerticalCheck check = validate_vertical_schedule(route, best.profile.value().profile, scheduled);
    if (!check.feasible) return {std::move(out), std::move(check)};
    scheduled.vertical = check.vertical;
    Problem problem =
        plan_problem(route, scheduled, compiler.compile(coefficient_request(route, scheduled), seconds), scene.initial);
    problem.vertical = check.vertical;
    out.plan = std::move(scheduled);
    out.problem = std::move(problem);
    return {std::move(out), std::move(check)};
}

// The best candidate's witness replayed on the scene.
WitnessReplay replay_witness(const Scene& scene, const RouteBest& best, Compiler& compiler) {
    const SolveHooks hooks = compiler.hooks();
    // A work-only run replays without the compile and scene-check budgets, as it solves without them.
    const double seconds = work_only() ? INFINITY : 5;
    auto [rebuilt, check] = rebuild_witness_problem(scene, best, compiler, seconds);
    WitnessReplay out;
    if (!rebuilt.problem) {
        out.reason = WitnessReplayReason::vertical_replay;
        return out;
    }
    const Route& route = rebuilt.route;
    const Plan& scheduled = *rebuilt.plan;
    const Candidate& witness = best.candidate;
    Problem& problem = *rebuilt.problem;
    problem.yaw = witness.yaw;
    // A relaxed search witness replays its own acceleration vectors.
    Candidate replayed = witness.model == CandidateModel::relaxed_disk
                             ? validate_controls(problem, witness.controls.value())
                             : validate(problem, problem.yaw);
    replayed.raw_movement = raw_movement(problem, replayed);
    // Each support check holds the position on its route entry's face ("<face name>@<index>"): inside one of the
    // cover's player-space rectangles.
    bool support = true;
    const SceneGeometry geometry = scene_geometry(scene);
    for (const auto& [tick, block, kind] : scheduled.support_checks) {
        const std::array<double, 2>& at_tick = replayed.positions.at(static_cast<std::size_t>(tick));
        const std::string& id = route.blocks.at(static_cast<std::size_t>(block)).id;
        const double x = at_tick[0], z = at_tick[1];
        bool on = false;
        for (const Rect& r : geometry.face(id.substr(0, id.rfind('@'))).cover)
            on = on || (r[0] <= x && x <= r[2] && r[1] <= z && z <= r[3]);
        support = on;
        if (!support) break;
    }
    replayed.friction = problem.friction;
    out.geometry =
        check_geometry(geometry, scene.collision_scene.value(), scheduled, replayed, check, hooks, seconds, nullptr);
    const bool same =
        same_points(replayed.positions, witness.positions) && same_points(replayed.velocity, witness.velocity);
    out.passed = replayed.feasible && support && out.geometry->feasible && same;
    out.scalar_feasible = replayed.feasible;
    out.supports = support;
    out.exact_horizontal_replay = same;
    out.ticks = scheduled.ticks;
    out.threshold = problem.threshold;
    out.objective = replayed.objective;
    out.objective_has_y = false;
    out.model = {witness.model};
    return out;
}

}  // namespace

WitnessReplay replay_witness(const Scene& scene, const RouteBest& best) {
    Compiler compiler(false);
    return replay_witness(scene, best, compiler);
}

WitnessProblem witness_problem(const Scene& scene, const RouteBest& best) {
    Compiler compiler(false);
    return rebuild_witness_problem(scene, best, compiler, INFINITY).first;
}

ProgramSolve solve_program(const Scene& scene, const Program& program, const SolveCaseOptions& options, double seconds,
                           const std::optional<Objective>& objective) {
    Run run{options};
    run.core = std::make_shared<InteractionGate>(scene);
    Gate gate(run.core, run.gate_cache, run.counted, 1);
    const auto work = std::make_shared<SearchWork>();
    ProgramSolve out;
    NodeHooks h;
    h.prepare = [&gate, &scene](const Program& p) { return gate.prepare(p, scene, false); };
    h.begin = [] {};
    h.begin_solve = [&run, &gate, &work, seconds, &objective] {
        NodeSolve solve = solve_services(run, gate, work, NumericalBackend::relaxed_pipeline, seconds);
        solve.objective = objective;
        // A node query's candidate check accepts once the prior anchors are audited; this check has no anchors.
        FilterVerdict verdict;
        verdict.accepted = true;
        verdict.required_events_satisfied = true;
        verdict.task_satisfied = false;
        verdict.validation = EventValidation::exact_node_prior_anchors_only;
        verdict.alternatives.emplace();
        solve.hooks.candidate = [verdict](const Plan&, const Candidate&, const VerticalCheck&, const SolveScope&) {
            return verdict;
        };
        return solve;
    };
    h.assign = [&out](const NodeHooks::Repair& repair) { out.repair_state = repair; };
    h.settle = h.assign;
    h.observe = [](const std::string&, NodeStatus, double, const std::optional<WorkSummary>&) {};
    h.replay = [](const std::vector<std::array<double, 2>>&, const std::string&) {};
    h.store = [](const std::string&, const NodeEntry&, const NodeResult&, const std::optional<Recovery>&) {};
    NodeOptions o;
    o.guide_plan.id = "probe";
    o.numerical = NumericalBackend::relaxed_pipeline;
    o.frame = 0;
    out.evaluation = evaluate_node(scene, program, h, o);
    return out;
}

Value solve_case(const Value& fixture_value, const SolveCaseOptions& options) {
    const Object& fixture = fields(fixture_value);
    if (get(fixture, "spatialSettings"))
        throw std::invalid_argument("Legacy spatialSettings is not event discovery; use discoverySettings version1");
    const SearchTask task = prepare_search_task(fixture_value);
    const std::int64_t max_inputs = movement_settings(task.scene).domain.max_inputs;
    const CheckpointIdentity identity{{task.caps.initial_jump_inputs}, max_inputs};
    const Settings settings = prepare_search_settings(fixture_value, options, task);
    if (options.records)
        options.records->write(!options.load_resume_state
                                   ? object({{"event", text("header")}, {"version", integer_value(1)},
                                             {"implementation", text("native")}, {"case", text(digest(fixture_value))},
                                             {"workOnly", boolean(settings.work_only)}})
                                   : object({{"event", text("resume")}}));
    Run run{options};
    const CaseSearchResult result = find_checkpoint_route(run, task, settings, {identity});
    std::vector<WitnessReplay> validation;
    const auto* search = std::get_if<EventSearchResult>(&result);
    if (search && search->state.best) {
        const WorkOnlyMode mode(settings.work_only);  // the run's mode, which its search restored
        const WitnessReplay checked = replay_witness(search->state.task.scene, search->state.best->witness);
        validation.push_back(checked);
        if (!checked.passed)
            throw std::runtime_error("Automatic route incumbent failed independent physical replay");
    }
    const Value result_value = to_value(result, settings);
    const Value validation_value = codec::encode(validation);
    if (options.make_saver) {
        const auto saver = options.make_saver(EventSearchSnapshot{}, run.windows);
        saver->finish(result_value, validation_value);
    }
    return object({{"result", result_value}, {"validation", validation_value}});
}

}  // namespace pkc
