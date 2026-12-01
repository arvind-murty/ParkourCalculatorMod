// File-local parts of application.cpp that the C++ tests reach: the compiler and interaction gate services and
// the movement, bounds and observability helpers.
#pragma once

#include <algorithm>
#include <any>
#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "../schema.hpp"
#include "../value_ops.hpp"
#include "pkc/canonical.hpp"
#include "pkc/coefficients.hpp"
#include "pkc/constraints/variants.hpp"
#include "pkc/envelopes.hpp"
#include "pkc/gate.hpp"
#include "pkc/io/search_checkpoint.hpp"
#include "pkc/movement/settings.hpp"
#include "pkc/numerics/disk.hpp"
#include "pkc/numerics/solver.hpp"
#include "pkc/program.hpp"
#include "pkc/reachability/service.hpp"
#include "pkc/scene/geometry.hpp"
#include "pkc/scene/static_collision.hpp"
#include "pkc/screen.hpp"
#include "pkc/search/application.hpp"
#include "pkc/search/dfs_state.hpp"
#include "pkc/search/ordered_route.hpp"
#include "pkc/value.hpp"

namespace pkc {

inline constexpr std::size_t kGateCacheSize = 512;  // the interaction gate's own cache bound

// The object without `key`.
inline Value without_key(const Value& value, std::string_view key) {
    Object out = fields(value);
    erase(out, key);
    return object(std::move(out));
}

inline Value every_other(const Value& vector3) {  // [x, z] of [x, y, z]
    const Array& v = items(vector3);
    return array({v.at(0), v.at(2)});
}

// ---- the compiler: coefficient tables, scene checks and footprints, with every call counted

// The compiler's calls and their elapsed seconds, by call name.
struct CompilerSummary {
    OrderedMap<std::int64_t> calls;
    OrderedMap<Num> elapsed_seconds;
};

class Compiler {
public:
    explicit Compiler(bool counted) : counted_(counted) {}

    Value compile(const Value& route, const Value& plan, double seconds) {
        return invoke("compile", seconds, [&] { return compile_coefficients(coefficient_message(route, plan)); });
    }

    Value footprints(const Value& route, double seconds, bool standing) {
        return invoke(standing ? "derive_standing_footprints" : "derive_footprints", seconds,
                      [&] { return route_footprints(at(fields(route), "blocks"), standing); });
    }

    Value check_scene(const Value& geometry, const Value& positions, const Value& movement, const Value& ground,
                      double seconds, const Value& contacts, const Object& contract) {
        for (const auto& [key, _] : contract)
            if (key != "sneak" && key != "ladderTicks" && key != "velocities" && key != "friction")
                throw std::invalid_argument("Unsupported scene contract");
        Object message{{"action", text("sceneCheck")}, {"scene", geometry},   {"positions", positions},
                       {"movement", movement},         {"expectedGround", ground},
                       {"contacts", is_null(contacts) ? array({}) : contacts}};
        for (const auto& [key, value] : contract) put(message, key, value);
        const double deadline = seconds_now() + seconds;
        const Value result = invoke("check_scene", seconds, [&] {
            return pkc::check_scene(object(std::move(message)), deadline - seconds_now());
        });
        if (counted_ && !is_truthy(get_or_null(fields(result), "feasible"))) count("sceneValidationFailures");
        return result;
    }

    // The repair loop's compiler services.
    SolveHooks hooks() {
        SolveHooks h;
        h.compile = [this](const Value& route, const Value& plan, double seconds) { return compile(route, plan, seconds); };
        h.derive_footprints = [this](const Value& route, double seconds) { return footprints(route, seconds, false); };
        h.derive_standing_footprints = [this](const Value& route, double seconds) { return footprints(route, seconds, true); };
        h.check_scene = [this](const Value& geometry, const Value& positions, const Value& movement, const Value& ground,
                               double seconds, const Value& contacts, const Object& contract) {
            return check_scene(geometry, positions, movement, ground, seconds, contacts, contract);
        };
        return h;
    }

    const CompilerSummary& summary() const { return summary_; }

private:
    // The coefficient request of a route and plan.
    static Value coefficient_message(const Value& route_value, const Value& plan_value) {
        const Object &route = fields(route_value), &plan = fields(plan_value);
        Object message{{"grounded", at(plan, "grounded")}, {"jump", at(plan, "jump")}, {"inputs", at(route, "inputs")}};
        if (is_truthy(get_or_null(route, "sharedMovement"))) {
            put(message, "sharedMovement", boolean(true));
            const Value* contacts = get(plan, "sceneContacts");
            put(message, "contacts", contacts ? *contacts : array({}));
            for (const char* key : {"sneak", "ladderTicks", "vertical"})
                if (const Value* v = get(plan, key)) put(message, key, *v);
        }
        return object(std::move(message));
    }

    // One compiler call within `seconds`, counted under `name`.
    template <class Call>
    Value invoke(const std::string& name, double seconds, Call&& call) {
        const double started = seconds_now();
        if (counted_) count(name);
        struct Elapsed {
            Compiler& self;
            const std::string& name;
            double started;
            ~Elapsed() {
                if (self.counted_) self.add_seconds(name, seconds_now() - started);
            }
        } elapsed{*this, name, started};
        Value result = call();
        if (seconds_now() > started + seconds) throw Timeout("Movement coefficient compilation exceeded the budget");
        return result;
    }

    void count(const std::string& name) { ++summary_.calls[name]; }
    void add_seconds(const std::string& name, double elapsed) { summary_.elapsed_seconds[name].value += elapsed; }

    bool counted_;
    CompilerSummary summary_;
};

// ---- the interaction gate's session: its cache, preparations and analysis over the gate core

// The cache and metrics an event search's gates share (the adapter's interaction_cache and interaction_metrics).
struct GateCache {
    std::vector<std::pair<std::string, std::any>> entries;  // least recently used first; each a shared_ptr<const T>
    OrderedMap<std::int64_t> metrics;
};

// A session gate's share of the core's checks and exclusions, its metrics, and the disk solves since it began.
struct GateSummary {
    std::int64_t checked = 0, excluded = 0;
    Array exclusions;  // the core's exclusion proofs
    GateMetrics metrics;
    OrderedMap<OrderedMap<std::int64_t>> relaxation;  // by disk solve kind
};

class Gate {
public:
    Gate(std::shared_ptr<InteractionGate> core, GateCache& cache, Compiler& compiler, double seconds)
        : core(std::move(core)), cache_(cache), compiler_(compiler), seconds_(seconds),
          core_checked_(this->core->checked), core_excluded_(static_cast<std::int64_t>(this->core->exclusions.size())),
          relaxation_start_(disk_stats()) {}

    // The preparation of the program on `scene` with the program's own warm yaw, or null when its vertical schedule
    // is infeasible.
    std::shared_ptr<const Preparation> prepare(const Program& typed, const Scene& scene, bool require_complete) {
        if (!typed.ladder_events.empty())
            throw Unsupported("a ladder program is not supported (deprecated; see "
                              "docs/design/ROUTE_EVENT_EVALUATION.md)");
        const std::string key = digest(object({{"scene", scene_without_search(scene)},
                                               {"program", text(program_physics_key(typed))},
                                               {"complete", boolean(require_complete)}}));
        const auto prepared = cached<Preparation>("prepared\x1f" + key, "preparation", [&] {
            std::optional<Preparation> result = gate_prepare(scene, typed, require_complete);
            if (!result) return std::shared_ptr<const Preparation>();
            result->key = key;
            return std::make_shared<const Preparation>(std::move(*result));
        });
        if (!prepared) return prepared;
        auto own = std::make_shared<Preparation>(*prepared);
        own->route.warm_yaw = typed.guide_seed_yaw;
        return own;
    }

    // The model analysis of an open-terminal preparation from `intervals`, without a prepared key, scope or parent
    // ticks: the transfer-time bound's analysis.
    std::shared_ptr<const GateAnalysis> analyze_open(const Preparation& prepared,
                                                     const std::array<std::array<Num, 2>, 4>& intervals) {
        const Value request = coefficient_request(prepared);
        const Value coefficient = *cached<Value>("coefficients\x1f" + digest(request), "coefficient", [&] {
            return std::make_shared<const Value>(compiler_.compile(to_value(prepared.route), to_value(prepared.plan), seconds_));
        });
        Model model = analysis_model(prepared, coefficient, true);
        model.initial_intervals = intervals;
        const Value y = numbers(prepared.vertical.y);
        const std::string key = interaction_context_key(
            object({{"model", to_value(model)}, {"y", y}, {"scope", kNull}, {"parentTicks", kNull}}));
        return cached<GateAnalysis>("analysis\x1f" + key, "analysis", [&] {
            Envelopes envelopes = reachable_envelopes(model, y, std::nullopt);
            envelopes.model = model;  // the analysis result carries its model in the envelopes
            envelopes.model_key = digest(coefficient);
            return std::make_shared<const GateAnalysis>(GateAnalysis{key, model, std::move(envelopes), coefficient, y});
        });
    }

    // This gate's share of the core's query log and the relaxation counts since it began.
    GateSummary summary() const {
        GateSummary out;
        out.checked = core->checked - core_checked_;
        const Array& all = core->exclusions;
        out.exclusions.assign(
            all.begin() + std::min<std::int64_t>(core_excluded_, static_cast<std::int64_t>(all.size())), all.end());
        out.excluded = static_cast<std::int64_t>(out.exclusions.size());
        out.metrics.counts = cache_.metrics;
        for (const auto& [name, n] : core->metrics().counts.items) out.metrics.counts[name] += n;
        out.metrics.block_table_seconds = core->metrics().block_table_seconds;
        for (const auto& [kind, counts] : disk_stats()) {
            const auto before = relaxation_start_.find(kind);
            OrderedMap<std::int64_t>& grown = out.relaxation[kind];  // only the counters that grew
            for (const auto& [name, n] : counts.items) {
                const std::int64_t* was = before == relaxation_start_.end() ? nullptr : before->second.find(name);
                if (const std::int64_t delta = n - (was ? *was : 0); delta > 0) grown[name] = delta;
            }
        }
        return out;
    }

    std::shared_ptr<InteractionGate> core;

private:
    // The shared cache: a hit moves to the end, a miss builds (a failed build commits nothing), and the oldest entries
    // go past the bound.
    template <class T, class Build>
    std::shared_ptr<const T> cached(const std::string& key, const std::string& kind, Build&& build) {
        auto& entries = cache_.entries;
        auto found = std::find_if(entries.begin(), entries.end(), [&](const auto& e) { return e.first == key; });
        const bool hit = found != entries.end();
        const std::string metric = kind + (hit ? "Hits" : "Misses");
        ++cache_.metrics[metric];
        std::shared_ptr<const T> result;
        if (hit) {
            result = std::any_cast<std::shared_ptr<const T>>(found->second);
            entries.erase(found);
        } else {
            result = build();
        }
        entries.emplace_back(key, result);
        while (entries.size() > kGateCacheSize) entries.erase(entries.begin());
        return result;
    }

    GateCache& cache_;
    Compiler& compiler_;
    double seconds_;
    std::int64_t core_checked_, core_excluded_;
    DiskStats relaxation_start_;
};

// One solve's environment: the services every session's search shares.
struct Run {
    const SolveCaseOptions& options;
    Compiler counted{true};
    GateCache gate_cache;
    std::shared_ptr<InteractionGate> core;
    std::shared_ptr<SearchSaver> saver;  // the current search's, when the run saves progress
    std::vector<std::string> windows;    // the windows the run's saves stored, in order
    bool cancelled() const { return options.cancelled && options.cancelled(); }
    NumericalSolve full_solve() const {
        return [this](const Problem& problem, double seconds, bool stop_on_feasible,
                      const std::function<void(const Candidate&)>& on_incumbent) {
            return solve_numerical(problem, seconds, stop_on_feasible, options.worker,
                                   [this] { return cancelled(); }, on_incumbent);
        };
    }
};

// The checkpoint route search's settings.
struct Settings {
    double seconds = 30, candidate_seconds = 1;
    std::int64_t max_solver_calls = 128, max_candidates = 24;
    bool minimum_run_pruning = true;
    std::string post_alarm = "pipeline";
    bool work_only = false;  // seconds and candidate_seconds are checked, then unlimited (pkc/work.hpp)
};

// The empty program at a scene's vector initial state.
Value empty_program(const Value& initial_value, double threshold);
// The ordinary jump from `source_top` to `target_top`: (duration, positions), or nullopt when it never lands.
std::optional<std::pair<std::int64_t, std::vector<double>>> ordinary_jump_profile(const Num& source_top,
                                                                                  const Num& target_top,
                                                                                  const Num& threshold);
// The same flight as a profile {duration, landingPhase, position, velocity, grounded,
// contacts, jump}, or null.
Value ordinary_jump_profile_value(const Num& source_top, const Num& target_top, const Num& threshold);
// A window of an interaction query: a tick and its Y, X or Z phase.
struct InteractionWindow {
    std::int64_t tick = 0;
    std::string phase;
};
// Whether the context's motion can touch `box` in the windows, asked in a role.
struct InteractionQuery {
    Box box;
    std::string role;  // required_contact, unwanted_contact or approach_prerequisite
    std::optional<bool> interior;  // default: true for an unwanted contact only
    std::optional<std::int64_t> owner;  // the solid's index
    std::vector<InteractionWindow> windows;
};
// The query's verdict: absent when every window's phase is ruled out, valid only in its exact context.
struct InteractionProof {
    std::int64_t policy = 0;
    std::string id, context, role;
    bool ruled_out = false;
    std::string status, reason;
    Array phases;  // each window's reachability verdict
    Nullable<std::int64_t> owner;
    bool interior = false;
    std::string invalidation = "exact_context_only";
};
// One interaction query without a session or budget; its context is {envelopes}.
InteractionProof query_interaction(const InteractionQuery& query, const Envelopes& envelopes);
// The transfer-time bound from anchor `source` to `target` (threshold 0).
TransferBound transfer_bound(const Scene& scene, const GuidePlan& guides, const std::string& source,
                             const std::string& target, const MotionBound& motion, Gate& gate,
                             const std::function<void()>& check);
// One guide span's decision observations: their modes, query outcomes and costs, distances and replay flips.
struct SpanTurns {
    std::int64_t ordinary = 0, turnaround = 0;
    OrderedMap<std::int64_t> outcomes;  // query counts by status
    Num solver_seconds;
    std::vector<Num> raw_distances, shifted_distances;
    std::int64_t replay_flips = 0, selected = 0, wrapper_calls = 0, worker_launches = 0, feasible_seed_returns = 0;
};
using TurnsSummary = OrderedMap<SpanTurns>;  // by span
// The summary of the state's decision observations.
TurnsSummary turns_summary(const Observations& observations);
// The checks on a saved route domain.
void check_route_domain(const Value& domain);
// The scene's movement settings with only the generators the event route search runs.
MovementSettings event_movement_settings(const Scene& scene);
// What a checkpointed search's context hashes from the fixture: the initial-jump domain and the solve horizon.
struct CheckpointIdentity {
    Nullable<std::vector<std::int64_t>> initial_jump_inputs;
    std::int64_t search_horizon = 0;
};
// The checkpoint route search for a run with an initial-jump domain.
Value find_checkpoint_route(Run& run, const Value& request_value, const Value& fixture, const Settings& settings,
                            const std::optional<std::vector<std::int64_t>>& initial_jump_inputs,
                            const Nullable<CheckpointIdentity>& checkpoint_identity);

}  // namespace pkc
