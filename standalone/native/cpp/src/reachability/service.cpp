// The interaction gate: its session cache, approach envelopes, queries and screens.
#include "pkc/reachability/service.hpp"

#include <algorithm>
#include <cmath>
#include <ctime>
#include <limits>

#include "../codec.hpp"
#include "../coefficient_records.hpp"
#include "../envelope_records.hpp"
#include "../program_records.hpp"
#include "../schema.hpp"
#include "pkc/canonical.hpp"
#include "pkc/coefficients.hpp"
#include "pkc/constraints/contacts.hpp"
#include "pkc/constraints/variants.hpp"
#include "pkc/envelopes.hpp"
#include "pkc/gate.hpp"
#include "pkc/movement/normal.hpp"
#include "pkc/numerics/builders.hpp"
#include "pkc/numerics/disk.hpp"
#include "pkc/scene/geometry.hpp"
#include "pkc/scene/route.hpp"
#include "pkc/vertical.hpp"

namespace pkc {
namespace {

const double kBodyHeight = f32(1.8);  // the player's height

// Last run-off walk-off tick without a carried face selection, or nullopt.
std::optional<std::int64_t> walk_off_tick(const Program& program) {
    const Profile& p = program.profile;
    std::optional<std::int64_t> cut;
    for (std::int64_t c = p.duration - 1; c >= 0; --c)
        if (p.grounded[c] && !p.jump[c] && !p.ladder_ticks[c] && p.position[c + 1].value < p.position[c].value) {
            cut = c;
            break;
        }
    if (cut && program.walk_offs)
        for (const auto& w : *program.walk_offs)
            if (w.offset == *cut) return std::nullopt;
    return cut;
}

// The boxes a run-off from `cut` first lands on; none without a landing.
std::vector<Box> landing_boxes(const Program& program, std::int64_t cut) {
    std::optional<std::pair<std::int64_t, const std::vector<Box>*>> first;  // the earliest tick, the first of equals
    for (const auto& e : program.profile.contact_events)
        if (e.offset >= cut && (e.role == ContactRole::landing || e.role == ContactRole::step) && e.boxes &&
            (!first || e.offset < first->first))
            first = {e.offset, &*e.boxes};
    for (const auto& e : program.profile.case_events)
        if (e.input >= cut && e.lower_boxes && (!first || e.input < first->first))
            first = {e.input, &*e.lower_boxes};
    return first ? *first->second : std::vector<Box>{};
}

// The coefficients of a coefficient request: the gate's coefficient compiler seam, or compile_coefficients.
Coefficients compiled(const std::function<Coefficients(const CoefficientRequest&)>& compiler,
                      const CoefficientRequest& request) {
    return compiler ? compiler(request) : compile_coefficients(request);
}

}  // namespace

const std::set<std::string>& FaceTable::of(FaceTableKind kind) const {
    if (kind == FaceTableKind::blocks) return blocks;
    if (kind == FaceTableKind::landing) return landing;
    if (kind == FaceTableKind::stepping) return stepping;
    return ceiling;
}

InteractionGate::InteractionGate(Scene scene)
    : scene_(std::move(scene)),
      scene_json_(canonical_json(scene_without_search(scene_))),
      geometry_(scene_.collision_scene.value().solids),
      top_faces_(scene_contact_options(scene_, geometry_, 1, 1)),
      owners_(solid_owners(scene_)) {}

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

const FaceTable& InteractionGate::reachable_faces(const std::optional<std::string>& name) {
    if (auto found = face_tables_.find(name); found != face_tables_.end()) return found->second;
    const std::clock_t started = std::clock();
    double lowest = std::numeric_limits<double>::infinity();
    std::map<std::int64_t, std::vector<std::string>> by_solid;
    std::map<std::string, double> tops;
    std::map<std::string, std::int64_t> solid_of;
    for (const Support& block : scene_.blocks) {
        const std::string& id = block.id;
        const double top = block.top.value;
        lowest = std::min(lowest, top);
        by_solid[*block.solid_index].push_back(id);
        tops[id] = top;
        solid_of[id] = *block.solid_index;
    }
    FaceTable table;
    std::vector<std::pair<std::string, double>> primaries;
    const std::set<std::string> owners = face_owners(top_faces_, owners_, name);
    auto near = [&](const NumBox& box, double radius) {
        const double foot[4] = {box[0].value, box[2].value, box[3].value, box[5].value};
        std::vector<std::int64_t> found;
        for (auto i : geometry_.near(foot[0] - radius, foot[1] - radius, foot[2] + radius, foot[3] + radius)) {
            const NumBox& other = geometry_.boxes()[i];
            const double dx = std::max({0., other[0].value - foot[2], foot[0] - other[3].value});
            const double dz = std::max({0., other[2].value - foot[3], foot[1] - other[5].value});
            if (std::hypot(dx, dz) <= radius) found.push_back(i);
        }
        return found;
    };
    for (const Support& block : scene_.blocks) {
        if (!owners.count(block.source_block.value_or(block.id))) continue;
        const std::string& id = block.id;
        table.blocks.insert(id);
        const double feet = block.top.value;
        auto trace = jump_traces_.find(feet);
        if (trace == jump_traces_.end()) {
            const ScalarState state{true, block.top, false, Num{-kGravity * kYDrag, false}};
            trace = jump_traces_.emplace(feet, replay(state, 200, true, {}, {}, Num{0., false})).first;
        }
        const auto descent = first_descent(trace->second, lowest);
        const std::int64_t flight = descent ? *descent + 1 : 200;
        table.ticks = table.ticks ? std::min(*table.ticks, flight) : flight;
        for (auto i : near(geometry_.boxes()[*block.solid_index], .4 + .7 + .4 * (flight - 1))) {
            const double bottom = geometry_.boxes()[i][1].value + kBodyHeight;
            if (bottom > feet + kBodyHeight + jump_rise()) continue;
            auto names = by_solid.find(i);
            if (names == by_solid.end()) continue;
            table.blocks.insert(names->second.begin(), names->second.end());
            if (feet + kBodyHeight <= bottom) table.ceiling.insert(names->second.begin(), names->second.end());
            for (const auto& n : names->second)
                if (tops[n] <= feet + jump_rise()) {
                    table.landing.insert(n);
                    primaries.emplace_back(n, feet + jump_rise());
                }
        }
    }
    table.stepping = table.landing;
    for (const auto& [n, peak] : primaries)
        for (auto i : near(geometry_.boxes()[solid_of[n]], .4))
            if (auto names = by_solid.find(i); names != by_solid.end())
                for (const auto& other : names->second)
                    if (tops[other] <= peak + kStepHeight) table.stepping.insert(other);
    for (const auto& n : table.blocks) table.solids.insert(solid_of[n]);
    for (const auto& n : table.ceiling) table.ceiling_solids.insert(solid_of[n]);
    count("blockTableBuilds");  // reports and profiling read these metric names
    double seconds = static_cast<double>(std::clock() - started) / CLOCKS_PER_SEC;
    metrics_.block_table_seconds = Num{metrics_.block_table_seconds.value_or(Num{}).value + seconds};
    return face_tables_.emplace(name, std::move(table)).first->second;
}

// Keyed by physics, so the cached route's warmYaw is the seed of the program that built it; a caller that solves
// from the route sets the asking program's own, as the search's gate session does.
std::shared_ptr<const GatePrepared> InteractionGate::prepared(const std::shared_ptr<const Program>& program,
                                                              bool require_complete) {
    const std::string physics = program_physics_key(*program);
    // The digest of {complete, program, scene}, with the scene's canonical JSON computed once.
    const std::string key = sha256_hex(std::string("{\"complete\": ") + (require_complete ? "true" : "false") +
                                       ", \"program\": \"" + physics + "\", \"scene\": " + scene_json_ + "}");
    return cached<GatePrepared>("prepared:" + key, "preparation", [&]() -> std::shared_ptr<const GatePrepared> {
        auto result = gate_prepare(scene_, *program, require_complete);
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
    const Value parent = program->parent_ticks ? integer_value(*program->parent_ticks) : Value{nullptr};
    // analysis_key: interaction_context_key over the preparation it models.
    const std::string key = digest(object({{"policy", integer_value(kProofPolicy)},
                                           {"context", object({{"prepared", text(prepared->key)},
                                                               {"openTerminal", boolean(true)},
                                                               {"scope", Value{nullptr}},
                                                               {"initialIntervals", Value{nullptr}},
                                                               {"parentTicks", parent}})}}));
    return {prepared, cached<GateAnalysis>("analysis:" + key, "analysis", [&]() -> std::shared_ptr<const GateAnalysis> {
        const CoefficientRequest request = coefficient_request(prepared->result.route, prepared->result.plan);
        auto coefficients = cached<Coefficients>("coefficients:" + digest(codec::encode(request)), "coefficient",
                                                 [&]() -> std::shared_ptr<const Coefficients> {
            return std::make_shared<const Coefficients>(compiled(coefficient_compiler, request));
        });
        return std::make_shared<const GateAnalysis>(analyze_prepared(
            prepared->result, *coefficients, true,
            program->parent_ticks ? std::optional<std::int64_t>(*program->parent_ticks) : std::nullopt, key));
    })};
}

std::shared_ptr<const GateAnalysis> InteractionGate::analyze_model(const Route& route, const Plan& plan,
                                                                   const VerticalCheck& vertical,
                                                                   const SolveScope* scope) {
    const Preparation prepared{"", route, {}, plan, vertical};
    const CoefficientRequest request = coefficient_request(route, plan);
    auto coefficients = cached<Coefficients>("coefficients:" + digest(codec::encode(request)), "coefficient",
                                             [&]() -> std::shared_ptr<const Coefficients> {
        return std::make_shared<const Coefficients>(compiled(coefficient_compiler, request));
    });
    const Model model = analysis_model(prepared, *coefficients, false);
    const std::vector<Num>& y = vertical.y;
    const std::string key = interaction_context_key(model, y, scope);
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
    return required_proof(*analysis, *program);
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
        context.prefix_key = program_physics_key(*context.program) + "/" + float_text(context.threshold.value);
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
        for (const Support& b : scene_.blocks) lowest = std::min(lowest, b.top.value);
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
        Region horizontal;
        std::int64_t at;
    };
    std::vector<Prepared> prepared;
    std::vector<Interaction> requests;
    const double inf = std::numeric_limits<double>::infinity();
    for (const auto& given : bounds) {
        std::shared_ptr<const Envelopes> envelope = approach(context, tick, jumping);
        const std::int64_t at = context.program->profile.duration + tick;
        Box box = given;  // the given box at every height
        box[1] = flt(-inf);
        box[4] = flt(inf);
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
                    exclusions.push_back({label.owner, label.role, std::nullopt, {context.frame_id},
                                          prepared[i].horizontal, prepared[i].at, proof, std::nullopt});
            }
            proofs.push_back(proof);
        }
        index = end;
    }
    return proofs;
}

bool InteractionGate::walk_off(const GenerationContext& context, const std::vector<Box>& landing_boxes,
                               const GateLabel& label) {
    if (answer_query)
        if (std::optional<ReachVerdict> proof = answer_query(label, false)) return !proof->ruled_out;
    const std::shared_ptr<const Envelopes> envelope = approach(context, 0, false);
    if (!envelope) return true;
    const std::int64_t cut = context.program->profile.duration;
    auto faces = walk_off_faces(scene_, geometry_, *context.program, cut, *envelope, landing_boxes);
    ++checked;
    if (!faces || !faces->options.empty()) return true;
    ReachVerdict proof;
    proof.ruled_out = true;
    proof.reason = ProofReason::launch_support_not_left;
    proof.tick = cut;
    proof.solids = faces->solids;
    exclusions.push_back(
        {label.owner, label.role, std::nullopt, {context.frame_id}, faces->region, cut, proof, std::nullopt});
    return false;
}

std::optional<ProgramProof> InteractionGate::sequence(const GenerationContext& context,
                                                      const MovementChoice& choice) {
    context.budget();
    auto program = append_choice(*context.program, choice);
    count("sequenceChecks");
    std::optional<ProgramProof> proof;
    if (program) {
        proof = required(std::make_shared<const Program>(std::move(*program)));
    } else {
        ProgramProof rejected;
        rejected.reason = ProofReason::composition_rejected;
        proof = std::move(rejected);
    }
    if (proof) {
        count("sequenceExclusions");
        exclusions.push_back({std::nullopt, std::nullopt, GateExclusionReason::joint_prerequisites_unreachable,
                              {context.frame_id},
                              std::nullopt, context.program->profile.duration, *proof, choice.profile.case_events});
    }
    return proof;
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
    const std::vector<Region> footprints = route_footprints(route.blocks, false);
    bool standing = false;
    for (std::size_t i = 0; i < route.blocks.size(); ++i) {
        standing = standing || route.blocks[i].standing_bounds;
        route.blocks[i].derived_footprint = footprints.at(i);
    }
    if (standing) {
        const std::vector<Region> standing_footprints = route_footprints(route.blocks, true);
        for (std::size_t i = 0; i < route.blocks.size(); ++i)
            route.blocks[i].derived_standing_footprint = standing_footprints.at(i);
    }
    Plan plan = schedule(route, {0});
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
    const std::string key = "screen:" + analysis->key + ":" + digest(to_value(objective)) + ":" +
                            (cut ? std::to_string(*cut) : std::string("null"));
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
                                   landing_boxes(*program, *cut));
        if (!faces) return made(wall_hits ? std::nullopt : relax({}));
        const WalkOffFaces& f = *faces;
        if (f.options.empty()) {
            ProgramProof proof;
            proof.reason = ProofReason::launch_support_not_left;
            proof.input = *cut;
            proof.solids = f.solids;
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
        return made(std::nullopt, WalkOff{*cut, kept, f.solids});
    });
    return *verdict;
}

std::vector<FaceOption> candidate_faces(const GenerationContext& context, FaceTableKind kind) {
    if (!context.launch_face) return context_top_faces(context);
    InteractionGate* gate = context.gate;
    if (!gate) return context_top_faces(context);
    const std::set<std::string>& kept = gate->reachable_faces(*context.launch_face).of(kind);
    std::set<std::int64_t> solids;
    for (const Support& b : gate->scene().blocks)
        if (kept.count(b.id)) solids.insert(*b.solid_index);
    std::vector<FaceOption> out;
    for (const auto& f : gate->top_faces())
        if (std::any_of(f.members.begin(), f.members.end(), [&](std::int64_t m) { return solids.count(m); }))
            out.push_back(f);
    return out;
}

bool candidate_option(const GenerationContext& context, const FaceOption& option, CandidateSolids kind) {
    if (!context.launch_face) return true;
    InteractionGate* gate = context.gate;
    if (!gate) return true;
    const FaceTable& table = gate->reachable_faces(*context.launch_face);
    const std::set<std::int64_t>& solids =
        kind == CandidateSolids::ceiling_solids ? table.ceiling_solids : table.solids;
    return std::any_of(option.members.begin(), option.members.end(), [&](std::int64_t m) { return solids.count(m); });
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

bool interaction_allowed(const GenerationContext& context, const Box& box, std::int64_t tick, const GateLabel& label,
                         bool jumping) {
    return bounds_allowed_many(context, {expanded_box(box)}, tick, label, jumping,
                               {MovementPhase::y, MovementPhase::x, MovementPhase::z})[0];
}

bool behind_decision(const GenerationContext& context, const Region& region, std::int64_t tick, bool jumping,
                     const GateLabel& label) {
    if (!context.forward) return false;
    const Forward& forward = *context.forward;
    InteractionGate* gate = context.gate;
    const std::int64_t at_tick = context.program->profile.duration + tick;
    const std::shared_ptr<const Envelopes> envelope = gate ? gate->approach(context, tick, jumping) : nullptr;
    const SpaceBox* reach = nullptr;
    if (envelope && at_tick < static_cast<std::int64_t>(envelope->states.size())) reach = &envelope->states[at_tick];
    double x0 = region[0].value, z0 = region[1].value, x1 = region[2].value, z1 = region[3].value;
    if (reach) {
        x0 = std::max(x0, reach->x[0].value);
        x1 = std::min(x1, reach->x[1].value);
        z0 = std::max(z0, reach->z[0].value);
        z1 = std::min(z1, reach->z[1].value);
        if (x0 > x1 || z0 > z1) return false;
    }
    // Order disallowed moves by larger need, then larger side name.
    std::optional<std::pair<double, GuideSide>> worst;
    for (Axis axis : {Axis::x, Axis::z})
        for (std::int64_t sign : {-1, 1}) {
            if (forward.allowed.count({axis, sign})) continue;
            const double point = forward.point[axis == Axis::x ? 0 : 1];
            const double need = sign < 0 ? point - (axis == Axis::x ? x1 : z1) : (axis == Axis::x ? x0 : z0) - point;
            std::pair<double, GuideSide> candidate{need, guide_side(axis, sign)};
            if (!worst || candidate > *worst) worst = std::move(candidate);
        }
    if (worst->first <= forward.margin.value) return false;
    if (!gate) return true;
    const GuideProof proof{GuideReason::behind_decision_point, worst->second, flt(worst->first), forward.margin};
    gate->exclusions.push_back(
        {label.owner, label.role, std::nullopt, {context.frame_id}, region, at_tick, proof, std::nullopt});
    return true;
}

GuideSide guide_side(Axis axis, std::int64_t sign) {
    if (axis == Axis::x) return sign > 0 ? GuideSide::x_plus : GuideSide::x_minus;
    return sign > 0 ? GuideSide::z_plus : GuideSide::z_minus;
}

bool entry_backward(const GenerationContext& context, Axis axis, std::int64_t sign, const Region& region,
                    const GateLabel& label) {
    if (!context.forward || context.forward->allowed.count({axis, -sign})) return false;
    InteractionGate* gate = context.gate;
    if (!gate) return true;
    const GuideProof proof{GuideReason::entry_against_guide, guide_side(axis, sign), std::nullopt, std::nullopt};
    gate->exclusions.push_back({label.owner, label.role, std::nullopt, {context.frame_id}, region,
                                context.program->profile.duration, proof, std::nullopt});
    return true;
}

bool walk_off_allowed(const GenerationContext& context, const std::vector<Box>& landing_boxes, const GateLabel& label) {
    InteractionGate* gate = context.gate;
    return !gate || gate->walk_off(context, landing_boxes, label);
}

}  // namespace pkc
