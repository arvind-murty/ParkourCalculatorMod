// The interaction gate: its session cache, approach envelopes, queries and screens.
#include "pkc/reachability/service.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <set>

#include "../codec.hpp"
#include "../coefficient_records.hpp"
#include "../envelope_records.hpp"
#include "../program_records.hpp"
#include "../schema.hpp"
#include "pkc/canonical.hpp"
#include "pkc/coefficients.hpp"
#include "pkc/constraints/contacts.hpp"
#include "pkc/envelopes.hpp"
#include "pkc/gate.hpp"
#include "pkc/heuristics/stepping.hpp"
#include "pkc/movement/normal.hpp"
#include "pkc/numerics/builders.hpp"
#include "pkc/numerics/disk.hpp"
#include "pkc/scene/geometry.hpp"
#include "pkc/scene/route.hpp"
#include "pkc/spatial/cells.hpp"
#include "pkc/vertical.hpp"

namespace pkc {
namespace {

// The coefficients of a coefficient request: the gate's coefficient compiler seam, or compile_coefficients.
Coefficients compiled(const std::function<Coefficients(const CoefficientRequest&)>& compiler,
                      const CoefficientRequest& request) {
    return compiler ? compiler(request) : compile_coefficients(request);
}

}  // namespace

InteractionGate::InteractionGate(Scene scene)
    : scene_(std::move(scene)),
      scene_digest_(digest(scene_without_search(scene_))),
      geometry_(scene_geometry(scene_)) {}

void InteractionGate::count(const std::string& metric, std::int64_t by) {
    metrics_.counts[metric] += by;
}

template <class T>
std::shared_ptr<const T> InteractionGate::cached(const std::string& key, const std::string& kind,
                                                 const std::function<std::shared_ptr<const T>()>& build) {
    auto found = index_.find(key);
    count(kind + (found != index_.end() ? "Hits" : "Misses"));
    std::shared_ptr<const T> value;
    if (found != index_.end()) {
        cache_.splice(cache_.end(), cache_, found->second);
        value = std::any_cast<std::shared_ptr<const T>>(found->second->second);
    } else {
        value = build();  // a timeout never commits a result
        cache_.emplace_back(key, value);
        index_[key] = std::prev(cache_.end());
    }
    while (cache_.size() > 512) {
        index_.erase(cache_.front().first);
        cache_.pop_front();
    }
    return value;
}

const NumericalResult* InteractionGate::answer(const std::string& kind, const std::string& fingerprint) const {
    auto found = index_.find(kind + ":" + fingerprint);
    if (found == index_.end()) return nullptr;
    return std::any_cast<const std::shared_ptr<const NumericalResult>&>(found->second->second).get();
}

void InteractionGate::remember_answer(const std::string& kind, const std::string& fingerprint,
                                      const NumericalResult& result) {
    const std::string key = kind + ":" + fingerprint;
    cache_.emplace_back(key, std::make_shared<const NumericalResult>(result));
    index_[key] = std::prev(cache_.end());
}

// Keyed by physics, so the cached route's warmYaw is the seed of the program that built it; a caller that solves
// from the route sets the asking program's own, as the search's gate session does.
std::shared_ptr<const GatePrepared> InteractionGate::prepared(const std::shared_ptr<const Program>& program,
                                                              bool require_complete) {
    const std::string physics = program_physics_key(*program);
    const std::string key =
        digest(array({boolean(require_complete), text(physics), text(scene_digest_)}));  // complete, program, scene
    return cached<GatePrepared>("prepared:" + key, "preparation", [&]() -> std::shared_ptr<const GatePrepared> {
        auto result = gate_prepare(scene_, geometry_, *program, require_complete);
        if (!result) return nullptr;
        return std::make_shared<const GatePrepared>(GatePrepared{program, std::move(*result), key});
    });
}

std::shared_ptr<const GateAnalysis> InteractionGate::analysis(const std::shared_ptr<const Program>& program) {
    return analyzed(program).second;
}

std::pair<std::shared_ptr<const GatePrepared>, std::shared_ptr<const GateAnalysis>> InteractionGate::analyzed(
    const std::shared_ptr<const Program>& program) {
    auto prepared = this->prepared(program);
    if (!prepared) return {nullptr, nullptr};
    // The proof policy, the preparation it models and the parent's ticks.
    const std::string key = digest(array({integer_value(kProofPolicy), text(prepared->key),
                                          codec::encode(program->parent_ticks)}));
    return {prepared, cached<GateAnalysis>("analysis:" + key, "analysis", [&]() -> std::shared_ptr<const GateAnalysis> {
        const auto compiled_ticks = this->coefficients(prepared->result.route, prepared->result.plan);
        return std::make_shared<const GateAnalysis>(analyze_prepared(
            prepared->result, *compiled_ticks,
            program->parent_ticks ? std::optional<std::int64_t>(*program->parent_ticks) : std::nullopt, key));
    })};
}

std::shared_ptr<const Coefficients> InteractionGate::coefficients(const Route& route, const Plan& plan) {
    const CoefficientRequest request = coefficient_request(route, plan);
    return cached<Coefficients>("coefficients:" + digest(codec::encode(request)), "coefficient",
                                [&]() -> std::shared_ptr<const Coefficients> {
        return std::make_shared<const Coefficients>(compiled(coefficient_compiler, request));
    });
}

std::optional<ProgramProof> InteractionGate::required(const std::shared_ptr<const Program>& program) {
    auto analysis = this->analysis(program);
    if (!analysis) {
        ProgramProof out;
        out.reason = ProofReason::vertical_schedule;
        return out;
    }
    return required_proof(*analysis, *program, geometry_);
}

const TransferTable& InteractionGate::transfers(const std::optional<Launch>& launch) {
    static const TransferTable kNone;
    if (!launch) return kNone;
    auto found = transfers_.find(*launch);
    if (found == transfers_.end())
        found = transfers_.emplace(*launch, transfer_table(scene_, geometry_, *launch)).first;
    return found->second;
}

template <class T>
const T& InteractionGate::remember(const std::string& key, const std::function<T()>& build) {
    auto found = approach_index_.find(key);
    if (found == approach_index_.end()) {
        approaches_.emplace_back(key, build());
        found = approach_index_.emplace(key, std::prev(approaches_.end())).first;
        while (approaches_.size() > 512) {
            approach_index_.erase(approaches_.front().first);
            approaches_.pop_front();
        }
    }
    return std::any_cast<const T&>(found->second->second);
}

std::shared_ptr<const Envelopes> InteractionGate::approach(const GenerationContext& context, std::int64_t state,
                                                           bool jumping) {
    const std::shared_ptr<const GateAnalysis> analysis = approach_analysis(context, state, jumping);
    return {analysis, &analysis->envelopes};  // shares the analysis's lifetime
}

std::shared_ptr<const GateAnalysis> InteractionGate::approach_analysis(const GenerationContext& context,
                                                                       std::int64_t state, bool jumping) {
    if (!context.prefix_key)
        context.prefix_key = program_physics_key(*context.program) + "/" + float_text(context.threshold);
    const std::string prefix = *context.prefix_key + (jumping ? "/jump/" : "/run/");
    using Approach = std::shared_ptr<const GateAnalysis>;
    auto approach_at = [&](std::int64_t inputs) {
        return remember<Approach>(prefix + std::to_string(inputs), [&]() -> Approach {
            count("approachBuilds");
            auto choice = approach_choice
                              ? approach_choice(context, inputs, jumping)
                              : event_choice(context, MovementType::normal, context.state, inputs, jumping, {});
            if (!choice) return nullptr;
            auto child = append_choice(*context.program, *choice);
            if (!child) return nullptr;
            return this->analysis(std::make_shared<const Program>(std::move(*child)));
        });
    };
    // Generation asks only about the faces of the approach's landing set (candidate_faces), so the approach runs until
    // its trace falls through the lowest of them, plus a blip's grounded tick: the launch face's table, or the scene's tops
    // after a ladder tick. The launch face itself counts, for one too narrow to stand in, whose table is empty. The
    // prefix (the program's physics key) fixes a pretend face's feet.
    const std::optional<Launch>& launch = context.launch;
    const std::int64_t horizon = remember<std::int64_t>(
        prefix + "horizon/" + (launch ? launch->face : "") + "/" + std::to_string(context.max_inputs), [&] {
            double lowest = std::numeric_limits<double>::infinity();
            if (launch) {
                lowest = geometry_.face(launch->face).plane;
                for (const std::string& name : geometry_.reachable(*launch).of(landing_kind(context, jumping)))
                    lowest = std::min(lowest, geometry_.face(name).plane);
            } else {
                for (const Face& f : geometry_.faces(1, 1)) lowest = std::min(lowest, f.plane);
            }
            std::optional<std::int64_t> landing;
            for (const auto& a : approaches(context))
                if (a.jumping == jumping) {
                    landing = first_descent(a.trace, lowest);
                    break;
                }
            return landing ? std::min(*landing + 2, context.max_inputs) : context.max_inputs;
        });
    // A question past the approach's last state (state `horizon`), or an approach that can't be built, is a bug in what
    // generation asks (owner).
    auto at = [&] {
        return " at state " + std::to_string(state) + " after " + std::to_string(context.program->profile.duration) +
               " inputs (" + (jumping ? "jump" : "no jump") + ", launch face " + (launch ? launch->face : "none") +
               ", horizon " + std::to_string(horizon) + ")";
    };
    if (state > horizon) fail("An approach question is past the approach's horizon" + at());
    Approach built = approach_at(horizon);
    if (!built) fail("The approach to the horizon can't be built" + at());
    return built;
}

std::vector<ReachVerdict> InteractionGate::query_many(const GenerationContext& context, const std::vector<Box>& bounds,
                                                      std::int64_t tick, const GateLabel& label, bool jumping,
                                                      const std::vector<MovementPhase>& phases) {
    if (answer_query)
        if (std::optional<ReachVerdict> proof = answer_query(label, jumping))
            return std::vector<ReachVerdict>(bounds.size(), *proof);
    struct Prepared {
        std::shared_ptr<const Envelopes> envelope;
        Region horizontal{};
        std::int64_t at;
    };
    std::vector<Prepared> prepared;
    std::vector<Interaction> requests;
    const double inf = std::numeric_limits<double>::infinity();
    // A motion phase of input `tick` reads up to the state after it; the state phase reads only state `tick`.
    const bool motion =
        std::any_of(phases.begin(), phases.end(), [](MovementPhase p) { return p != MovementPhase::state; });
    for (const auto& given : bounds) {
        std::shared_ptr<const Envelopes> envelope = approach(context, tick + (motion ? 1 : 0), jumping);
        const std::int64_t at = context.program->profile.duration + tick;
        Box box = given;  // the given box at every height
        box[1] = -inf;
        box[4] = inf;
        requests.push_back(phase_alternatives(at, box, phases, false));
        prepared.push_back({std::move(envelope), {given[0], given[2], given[3], given[5]}, at});
    }
    std::vector<ReachVerdict> proofs;
    std::size_t index = 0;
    while (index < prepared.size()) {
        const std::shared_ptr<const Envelopes>& envelope = prepared[index].envelope;
        std::size_t end = index + 1;
        while (end < prepared.size() && prepared[end].envelope == envelope) ++end;
        const std::vector<ReachVerdict> checked = interaction_reachability_many(
            *envelope, std::vector<Interaction>(requests.begin() + index, requests.begin() + end));
        for (std::size_t i = index; i < end; ++i) {
            const ReachVerdict& proof = checked[i - index];
            ++this->checked;
            if (proof.ruled_out)
                exclusions.push_back({label.owner, label.role, {context.frame_id}, prepared[i].horizontal,
                                      prepared[i].at, proof});
            proofs.push_back(proof);
        }
        index = end;
    }
    return proofs;
}

bool InteractionGate::rows_together(const GenerationContext& context, const MovementChoice& choice, bool jumping,
                                    const GateLabel& label) {
    const std::vector<ConstraintRow>& rows = choice.profile.position_constraints;
    std::set<std::int64_t> held;  // the states the rows constrain
    for (const ConstraintRow& r : rows)
        if ((r.mode == ConstraintMode::x || r.mode == ConstraintMode::z) && r.t1 && !r.t2) held.insert(*r.t1);
    if (held.size() < 2) return true;
    if (answer_query)
        if (std::optional<ReachVerdict> proof = answer_query(label, jumping)) return !proof->ruled_out;
    const Profile &parent = context.program->profile, &move = choice.profile;
    const std::int64_t cut = parent.duration;
    const std::shared_ptr<const GateAnalysis> approach = approach_analysis(context, *held.rbegin(), jumping);
    ++checked;
    // The move's ticks compiled on from the approach's compile, which runs the program's ticks before them. Its program's
    // schedule: the program's ticks then the move's (the move's first state is the program's last).
    CoefficientRequest request{{}, parent.jump, scene_.inputs, true, {}, parent.sneak, false};
    request.grounded.assign(parent.grounded.begin(), parent.grounded.begin() + cut);
    request.grounded.insert(request.grounded.end(), move.grounded.begin(), move.grounded.begin() + move.duration);
    request.jump.insert(request.jump.end(), move.jump.begin(), move.jump.end());
    request.sneak->insert(request.sneak->end(), move.sneak.begin(), move.sneak.end());
    const auto continued = continued_request(request, approach->coefficients.movement.value(), cut);
    const Coefficients own = compiled(coefficient_compiler, continued.first);
    const auto tail = [&](const std::vector<double>& values) {
        return std::vector<double>(values.begin() + (cut - continued.second), values.end());
    };
    const std::optional<ReachContradiction> found =
        held_contradiction(approach->envelopes, cut, rows, tail(own.magnitude), tail(own.friction));
    if (!found) return true;
    // The contradicted state's rows, closed by its reach, as a query logs its box.
    const Region region = rows_region(tick_rows(rows, found->state - cut),
                                      approach->envelopes.states.at(static_cast<std::size_t>(found->state)));
    exclusions.push_back({label.owner, label.role, {context.frame_id}, region, found->state,
                          contradiction_verdict(*found)});
    return false;
}

std::optional<std::vector<std::vector<ConstraintRow>>> InteractionGate::walk_off(const GenerationContext& context,
                                                                                 const Region& landing,
                                                                                 const GateLabel& label) {
    if (answer_query)
        if (std::optional<ReachVerdict> proof = answer_query(label, false)) {
            if (proof->ruled_out) return std::vector<std::vector<ConstraintRow>>{};
            return std::nullopt;
        }
    const std::shared_ptr<const Envelopes> envelope = approach(context, 1, false);  // the walk-off input's phases
    const std::int64_t cut = context.program->profile.duration;
    auto faces = walk_off_faces(scene_, geometry_, *context.program, cut, *envelope, landing);
    ++checked;
    if (!faces) return std::nullopt;
    if (!faces->options.empty()) return faces->options;
    ReachVerdict proof;
    proof.ruled_out = true;
    proof.reason = ProofReason::launch_support_not_left;
    proof.tick = cut;
    proof.face = faces->face;
    // Logged at the reach of the walk-off state: no way off the face meets it.
    exclusions.push_back({label.owner, label.role, {context.frame_id},
                          rows_region({}, envelope->states.at(static_cast<std::size_t>(cut))), cut, proof});
    return std::vector<std::vector<ConstraintRow>>{};
}

std::optional<DiskScreen> InteractionGate::relaxation(const std::shared_ptr<const Program>& program,
                                                      const GateAnalysis& analysis, const Objective& objective) {
    auto prepared = this->prepared(program);
    Route route = prepared->result.route;
    route.objective = {Axis::x, ObjectiveSense::maximize, std::nullopt};
    route.guide_objective = objective;
    // derive_footprints with the table compiler: its footprints are route_footprints'.
    const std::vector<Region> footprints = route_footprints(route.faces);
    for (std::size_t i = 0; i < route.faces.size(); ++i) route.faces[i].derived_footprint = footprints.at(i);
    Plan plan = schedule(route);
    plan.vertical = prepared->result.plan.vertical;
    return disk_screen(numerical_problem(route, plan, analysis.coefficients, nullptr), {}, nullptr, DiskLimits{});
}

std::optional<ProgramProof> InteractionGate::check_program(const std::shared_ptr<const Program>& program,
                                                           const std::optional<Objective>& given_objective) {
    auto analysis = this->analysis(program);
    if (!analysis) {
        ProgramProof out;
        out.reason = ProofReason::vertical_schedule;
        return out;
    }
    const Objective objective = given_objective.value_or(scene_.objective);
    const std::string key = "screen:" + digest(array({text(analysis->key), to_value(objective)}));
    const bool wall_hits = scene_.max_wall_hits.value_or(0) != 0;
    using Verdict = std::optional<ProgramProof>;
    auto verdict = cached<Verdict>(key, "screen", [&]() -> std::shared_ptr<const Verdict> {
        if (std::optional<ProgramProof> proof = required(program)) return std::make_shared<const Verdict>(proof);
        if (wall_hits) return std::make_shared<const Verdict>();
        // The disk relaxation's proof when the screen is infeasible.
        count("relaxationChecks");
        const std::optional<DiskScreen> screen = relaxation(program, *analysis, objective);
        if (!screen || !screen->proof) return std::make_shared<const Verdict>();
        ProgramProof proof;
        proof.reason = screen->proof->reason;
        proof.relaxation = screen->proof->relaxation;
        proof.status = screen->proof->status;
        return std::make_shared<const Verdict>(std::move(proof));
    });
    return *verdict;
}

std::vector<const Face*> candidate_faces(const GenerationContext& context, FaceTableKind kind) {
    const std::vector<const Face*>& tops = context_top_faces(context);
    if (!context.launch || !context.gate) return tops;
    const std::set<std::string>& kept = context.gate->geometry().reachable(*context.launch).of(kind);
    std::vector<const Face*> out;
    for (const Face* f : tops)
        if (kept.count(f->name)) out.push_back(f);
    return out;
}

FaceTableKind landing_kind(const GenerationContext& context, bool jumping) {
    return context.state.on_ground && !jumping ? FaceTableKind::walk_off : FaceTableKind::landing;
}

bool candidate_option(const GenerationContext& context, const Face& option, FaceTableKind kind) {
    if (!context.launch || !context.gate) return true;
    return context.gate->geometry().reachable(*context.launch).of(kind).count(option.name) > 0;
}

std::vector<bool> bounds_allowed_many(const GenerationContext& context, const std::vector<Box>& bounds,
                                      std::int64_t tick, const GateLabel& label, bool jumping,
                                      const std::vector<MovementPhase>& phases) {
    if (bounds.empty()) return {};
    InteractionGate* gate = context.gate;
    if (!gate) return std::vector<bool>(bounds.size(), true);
    std::vector<bool> out;
    for (const ReachVerdict& proof : gate->query_many(context, bounds, tick, label, jumping, phases))
        out.push_back(!proof.ruled_out);
    return out;
}

std::optional<SpaceBox> approach_state(const GenerationContext& context, std::int64_t tick, bool jumping) {
    InteractionGate* gate = context.gate;
    const std::int64_t at_tick = context.program->profile.duration + tick;
    const std::shared_ptr<const Envelopes> envelope = gate ? gate->approach(context, tick, jumping) : nullptr;
    if (!envelope || at_tick >= static_cast<std::int64_t>(envelope->states.size())) return std::nullopt;
    return envelope->states[at_tick];
}

std::optional<Region> reachable_part(const GenerationContext& context, const Region& region, std::int64_t tick,
                                     bool jumping) {
    const std::optional<SpaceBox> reach = approach_state(context, tick, jumping);
    if (!reach) return region;  // no gate
    return within(region, *reach);
}

std::optional<std::vector<std::vector<ConstraintRow>>> walk_off_sides(const GenerationContext& context,
                                                                      const Region& landing, const GateLabel& label) {
    InteractionGate* gate = context.gate;
    if (!gate) return std::nullopt;
    return gate->walk_off(context, landing, label);
}

}  // namespace pkc
