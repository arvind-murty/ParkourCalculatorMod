// The interaction gate: its session cache, approach envelopes, queries and screens.
#include "pkc/reachability/service.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

#include "../codec.hpp"
#include "../coefficient_records.hpp"
#include "../envelope_records.hpp"
#include "../program_records.hpp"
#include "../schema.hpp"
#include "service_internal.hpp"
#include "pkc/canonical.hpp"
#include "pkc/coefficients.hpp"
#include "pkc/constraints/contacts.hpp"
#include "pkc/constraints/variants.hpp"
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

// Last run-off walk-off tick without a carried face selection, or nullopt.
std::optional<std::int64_t> walk_off_tick(const Program& program) {
    const Profile& p = program.profile;
    std::optional<std::int64_t> cut;
    for (std::int64_t c = p.duration - 1; c >= 0; --c)
        if (p.grounded[c] && !p.jump[c] && !p.ladder_ticks[c] && p.position[c + 1] < p.position[c]) {
            cut = c;
            break;
        }
    if (cut && program.walk_offs)
        for (const auto& w : *program.walk_offs)
            if (w.offset == *cut) return std::nullopt;
    return cut;
}

}  // namespace

std::vector<Region> landing_regions(const SceneGeometry& geometry, const Program& program, std::int64_t cut) {
    std::optional<std::pair<std::int64_t, const std::vector<Region>*>> first;  // the earliest tick, the first of equals
    for (const auto& e : program.profile.contact_events)
        if (e.offset >= cut && (e.role == ContactRole::landing || e.role == ContactRole::step) && e.regions &&
            (!first || e.offset < first->first))
            first = {e.offset, &*e.regions};
    for (const auto& e : program.profile.case_events) {
        const auto landing = stepping(e).landing;
        if (landing && landing->input >= cut && (!first || landing->input < first->first))
            first = {landing->input, &geometry.face(landing->face).regions};
    }
    return first ? *first->second : std::vector<Region>{};
}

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
        const CoefficientRequest request = coefficient_request(prepared->result.route, prepared->result.plan);
        auto coefficients = cached<Coefficients>("coefficients:" + digest(codec::encode(request)), "coefficient",
                                                 [&]() -> std::shared_ptr<const Coefficients> {
            return std::make_shared<const Coefficients>(compiled(coefficient_compiler, request));
        });
        return std::make_shared<const GateAnalysis>(analyze_prepared(
            prepared->result, *coefficients,
            program->parent_ticks ? std::optional<std::int64_t>(*program->parent_ticks) : std::nullopt, key));
    })};
}

std::optional<std::pair<std::vector<double>, std::vector<double>>> InteractionGate::coefficients_after(
    const std::shared_ptr<const Program>& program, const std::vector<bool>& grounded, const std::vector<bool>& jump) {
    // A program with no ticks yet (the frame start) has no route: its request is the scene's inputs, as compile_program
    // gives every route.
    CoefficientRequest request{{}, {}, scene_.inputs, true, {}, std::nullopt, false};
    if (program->profile.duration) {
        auto prepared = this->prepared(program);
        if (!prepared) return std::nullopt;
        request = coefficient_request(prepared->result.route, prepared->result.plan);
    }
    const std::size_t start = request.grounded.size();
    request.grounded.insert(request.grounded.end(), grounded.begin(), grounded.end());
    request.jump.insert(request.jump.end(), jump.begin(), jump.end());
    if (request.sneak) request.sneak->insert(request.sneak->end(), grounded.size(), false);
    auto coefficients = cached<Coefficients>("coefficients:" + digest(codec::encode(request)), "coefficient",
                                             [&]() -> std::shared_ptr<const Coefficients> {
        return std::make_shared<const Coefficients>(compiled(coefficient_compiler, request));
    });
    const auto slice = [&](const std::vector<double>& v) {
        const std::size_t begin = std::min(start, v.size()), end = std::min(start + grounded.size(), v.size());
        return std::vector<double>(v.begin() + static_cast<std::ptrdiff_t>(begin), v.begin() + static_cast<std::ptrdiff_t>(end));
    };
    return std::make_pair(slice(coefficients->magnitude), slice(coefficients->friction));
}

std::shared_ptr<const GateAnalysis> InteractionGate::analyze_model(const Route& route, const Plan& plan,
                                                                   const VerticalCheck& vertical) {
    const Preparation prepared{"", route, {}, plan, vertical};
    const CoefficientRequest request = coefficient_request(route, plan);
    auto coefficients = cached<Coefficients>("coefficients:" + digest(codec::encode(request)), "coefficient",
                                             [&]() -> std::shared_ptr<const Coefficients> {
        return std::make_shared<const Coefficients>(compiled(coefficient_compiler, request));
    });
    const Model model = analysis_model(prepared, *coefficients);
    const std::vector<double>& y = vertical.y;
    const std::string key = interaction_context_key(model, y);
    return cached<GateAnalysis>("analysis:" + key, "analysis", [&]() -> std::shared_ptr<const GateAnalysis> {
        Envelopes envelopes = reachable_envelopes(model, y, std::nullopt);
        envelopes.model = model;  // the analysis result carries its model in the envelopes
        envelopes.model_key = digest(codec::encode(*coefficients));
        return std::make_shared<const GateAnalysis>(GateAnalysis{key, model, std::move(envelopes), *coefficients, y});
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

const std::vector<LaunchJump>& InteractionGate::airtimes(const std::optional<std::string>& launch, double top) {
    static const std::vector<LaunchJump> kNone;
    if (!launch) return kNone;
    const std::pair<std::string, double> key{*launch, top};
    auto found = airtimes_.find(key);
    if (found == airtimes_.end()) found = airtimes_.emplace(key, launch_jumps(*this, launch, top)).first;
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

std::shared_ptr<const Envelopes> InteractionGate::approach(const GenerationContext& context, std::int64_t tick,
                                                           bool jumping) {
    if (!context.prefix_key)
        context.prefix_key = program_physics_key(*context.program) + "/" + float_text(context.threshold);
    const std::string prefix = *context.prefix_key + (jumping ? "/jump/" : "/run/");
    using Approach = std::shared_ptr<const Envelopes>;
    auto approach_at = [&](std::int64_t inputs) {
        return remember<Approach>(prefix + std::to_string(inputs), [&]() -> Approach {
            count("approachBuilds");
            auto choice = approach_choice
                              ? approach_choice(context, inputs, jumping)
                              : event_choice(context, MovementType::normal, context.state, inputs, jumping, {});
            if (!choice) return nullptr;
            auto child = append_choice(*context.program, *choice);
            if (!child) return nullptr;
            auto analysis = this->analysis(std::make_shared<const Program>(std::move(*child)));
            return analysis ? Approach(analysis, &analysis->envelopes) : nullptr;  // shares the analysis's lifetime
        });
    };
    const std::int64_t horizon = remember<std::int64_t>(prefix + "horizon/" + std::to_string(context.max_inputs), [&] {
        double lowest = std::numeric_limits<double>::infinity();
        for (const Face& f : geometry_.faces(1, 1)) lowest = std::min(lowest, f.plane);
        std::optional<std::int64_t> landing;
        for (const auto& a : approaches(context))
            if (a.jumping == jumping) {
                landing = first_descent(a.trace, lowest);
                break;
            }
        return landing ? std::min(*landing + 2, context.max_inputs) : context.max_inputs;
    });
    Approach envelope = tick < horizon ? approach_at(horizon) : nullptr;
    if (!envelope) {
        count("approachFallbacks");
        envelope = approach_at(tick + 1);
    }
    return envelope;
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
    for (const auto& given : bounds) {
        std::shared_ptr<const Envelopes> envelope = approach(context, tick, jumping);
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
        std::vector<ReachVerdict> checked;
        if (!envelope) {
            ReachVerdict v;
            v.reason = ProofReason::unknown_approach;
            checked.assign(end - index, v);
        } else {
            checked = interaction_reachability_many(
                *envelope, std::vector<Interaction>(requests.begin() + index, requests.begin() + end));
        }
        for (std::size_t i = index; i < end; ++i) {
            const ReachVerdict& proof = checked[i - index];
            if (prepared[i].envelope) {
                ++this->checked;
                if (proof.ruled_out)
                    exclusions.push_back({label.owner, label.role, {context.frame_id}, prepared[i].horizontal,
                                          prepared[i].at, proof});
            }
            proofs.push_back(proof);
        }
        index = end;
    }
    return proofs;
}

bool InteractionGate::walk_off(const GenerationContext& context, const std::vector<Region>& landing_regions,
                               const GateLabel& label) {
    if (answer_query)
        if (std::optional<ReachVerdict> proof = answer_query(label, false)) return !proof->ruled_out;
    const std::shared_ptr<const Envelopes> envelope = approach(context, 0, false);
    if (!envelope) return true;
    const std::int64_t cut = context.program->profile.duration;
    auto faces = walk_off_faces(scene_, geometry_, *context.program, cut, *envelope, landing_regions);
    ++checked;
    if (!faces || !faces->options.empty()) return true;
    ReachVerdict proof;
    proof.ruled_out = true;
    proof.reason = ProofReason::launch_support_not_left;
    proof.tick = cut;
    proof.face = faces->face;
    exclusions.push_back({label.owner, label.role, {context.frame_id}, faces->region, cut, proof});
    return false;
}

std::optional<DiskScreen> InteractionGate::relaxation(const std::shared_ptr<const Program>& program,
                                                      const GateAnalysis& analysis, const Objective& objective,
                                                      const std::vector<ConstraintRow>& rows) {
    auto prepared = this->prepared(program);
    Route route = prepared->result.route;
    route.objective = {Axis::x, ObjectiveSense::maximize, std::nullopt};
    route.guide_objective = objective;
    route.constraints.insert(route.constraints.end(), rows.begin(), rows.end());
    // derive_footprints with the table compiler: its footprints are route_footprints'.
    const std::vector<Region> footprints = route_footprints(route.faces);
    for (std::size_t i = 0; i < route.faces.size(); ++i) route.faces[i].derived_footprint = footprints.at(i);
    Plan plan = schedule(route);
    plan.vertical = prepared->result.plan.vertical;
    return disk_screen(numerical_problem(route, plan, analysis.coefficients, nullptr), {}, nullptr, DiskLimits{});
}

std::pair<std::optional<ProgramProof>, std::optional<WalkOff>> InteractionGate::check_program(
    const std::shared_ptr<const Program>& program, const std::optional<Objective>& given_objective) {
    auto analysis = this->analysis(program);
    if (!analysis) {
        ProgramProof out;
        out.reason = ProofReason::vertical_schedule;
        return {out, std::nullopt};
    }
    const Objective objective = given_objective.value_or(scene_.objective);
    const auto cut = walk_off_tick(*program);
    const std::string key =
        "screen:" + digest(array({text(analysis->key), to_value(objective), codec::encode(cut)}));
    const bool wall_hits = scene_.max_wall_hits.value_or(0) != 0;
    // The disk relaxation's proof when the screen with `rows` is infeasible; `checked` tells whether it ran.
    auto relax = [&](const std::vector<ConstraintRow>& rows, bool* checked = nullptr) -> std::optional<ProgramProof> {
        count("relaxationChecks");
        const std::optional<DiskScreen> screen = relaxation(program, *analysis, objective, rows);
        if (checked) *checked = screen.has_value();
        if (!screen || !screen->proof) return std::nullopt;
        ProgramProof proof;
        proof.reason = screen->proof->reason;
        proof.relaxation = screen->proof->relaxation;
        proof.status = screen->proof->status;
        return proof;
    };
    using Verdict = std::pair<std::optional<ProgramProof>, std::optional<WalkOff>>;
    auto verdict = cached<Verdict>(key, "screen", [&]() -> std::shared_ptr<const Verdict> {
        auto made = [](std::optional<ProgramProof> proof, std::optional<WalkOff> selection = std::nullopt) {
            return std::make_shared<const Verdict>(std::move(proof), std::move(selection));
        };
        if (std::optional<ProgramProof> proof = required(program)) return made(std::move(proof));
        std::optional<WalkOffFaces> faces;
        if (cut)
            faces = walk_off_faces(scene_, geometry_, *program, *cut, analysis->envelopes,
                                   landing_regions(geometry_, *program, *cut));
        if (!faces) return made(wall_hits ? std::nullopt : relax({}));
        const WalkOffFaces& f = *faces;
        if (f.options.empty()) {
            ProgramProof proof;
            proof.reason = ProofReason::launch_support_not_left;
            proof.input = *cut;
            proof.face = f.face;
            return made(std::move(proof));
        }
        std::vector<ConstraintRow> kept;
        std::optional<ProgramProof> proof;
        for (const ConstraintRow& row : f.options) {
            bool checked = false;
            std::optional<ProgramProof> excluded = wall_hits ? std::nullopt : relax({row}, &checked);
            if (excluded) {
                proof = std::move(excluded);
                continue;
            }
            kept.push_back(row);
            // Without the relaxed screen (wall hits, or outside its class) every open reachable face goes to the
            // node solve; restricting where the screen runs widens what reaches this fallback.
            if (checked && !f.diagonal) break;
        }
        if (kept.empty()) return made(std::move(proof));
        return made(std::nullopt, WalkOff{*cut, kept, f.face});
    });
    return *verdict;
}

std::vector<const Face*> candidate_faces(const GenerationContext& context, FaceTableKind kind) {
    const std::vector<const Face*>& tops = context_top_faces(context);
    if (!context.launch_face || !context.gate) return tops;
    const std::set<std::string>& kept = context.gate->geometry().reachable(*context.launch_face).of(kind);
    std::vector<const Face*> out;
    for (const Face* f : tops)
        if (kept.count(f->name)) out.push_back(f);
    return out;
}

bool candidate_option(const GenerationContext& context, const Face& option, FaceTableKind kind) {
    if (!context.launch_face || !context.gate) return true;
    return context.gate->geometry().reachable(*context.launch_face).of(kind).count(option.name) > 0;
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
    if (!reach) return region;
    const Region part{std::max(region[0], reach->x[0]), std::max(region[1], reach->z[0]),
                      std::min(region[2], reach->x[1]), std::min(region[3], reach->z[1])};
    if (part[0] > part[2] || part[1] > part[3]) return std::nullopt;
    return part;
}

bool walk_off_allowed(const GenerationContext& context, const std::vector<Region>& landing_regions,
                      const GateLabel& label) {
    InteractionGate* gate = context.gate;
    return !gate || gate->walk_off(context, landing_regions, label);
}

}  // namespace pkc
