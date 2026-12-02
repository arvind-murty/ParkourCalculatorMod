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
#include <utility>
#include <variant>
#include <vector>

#include "../coefficient_records.hpp"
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
#include "pkc/work.hpp"

namespace pkc {

inline constexpr std::size_t kGateCacheSize = 512;  // the interaction gate's own cache bound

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

    Coefficients compile(const CoefficientRequest& request, double seconds) {
        return invoke("compile", seconds, [&] { return compile_coefficients(request); });
    }

    std::vector<Region> footprints(const std::vector<RouteBlock>& blocks, double seconds, bool standing) {
        return invoke(standing ? "derive_standing_footprints" : "derive_footprints", seconds,
                      [&] { return route_footprints(blocks, standing); });
    }

    SceneCheck check_scene(const CollisionScene& geometry, const SceneCheckRequest& request, double seconds) {
        const double deadline = seconds_now() + seconds;
        const SceneCheck result = invoke("check_scene", seconds, [&] {
            return pkc::check_scene(geometry, request, deadline - seconds_now());
        });
        if (counted_ && !result.feasible) count("sceneValidationFailures");
        return result;
    }

    // The repair loop's compiler services.
    SolveHooks hooks() {
        SolveHooks h;
        h.compile = [this](const CoefficientRequest& request, double seconds) { return compile(request, seconds); };
        h.derive_footprints = [this](const std::vector<RouteBlock>& blocks, double seconds) {
            return footprints(blocks, seconds, false);
        };
        h.derive_standing_footprints = [this](const std::vector<RouteBlock>& blocks, double seconds) {
            return footprints(blocks, seconds, true);
        };
        h.check_scene = [this](const CollisionScene& geometry, const SceneCheckRequest& request, double seconds) {
            return check_scene(geometry, request, seconds);
        };
        return h;
    }

    const CompilerSummary& summary() const { return summary_; }

private:
    // One compiler call within `seconds`, counted under `name`.
    template <class Call>
    auto invoke(const std::string& name, double seconds, Call&& call) -> decltype(call()) {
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
        auto result = call();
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
    std::vector<GateExclusion> exclusions;  // the core's exclusion proofs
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
        const CoefficientRequest request = coefficient_request(prepared.route, prepared.plan);
        const Coefficients coefficients =
            *cached<Coefficients>("coefficients\x1f" + digest(codec::encode(request)), "coefficient", [&] {
                return std::make_shared<const Coefficients>(compiler_.compile(request, seconds_));
            });
        Model model = analysis_model(prepared, coefficients, true);
        model.initial_intervals = intervals;
        const std::vector<Num>& y = prepared.vertical.y;
        const std::string key = interaction_context_key(model, y, nullptr);
        return cached<GateAnalysis>("analysis\x1f" + key, "analysis", [&] {
            Envelopes envelopes = reachable_envelopes(model, y, std::nullopt);
            envelopes.model = model;  // the analysis result carries its model in the envelopes
            envelopes.model_key = digest(codec::encode(coefficients));
            return std::make_shared<const GateAnalysis>(
                GateAnalysis{key, model, std::move(envelopes), coefficients, y});
        });
    }

    // This gate's share of the core's query log and the relaxation counts since it began.
    GateSummary summary() const {
        GateSummary out;
        out.checked = core->checked - core_checked_;
        const std::vector<GateExclusion>& all = core->exclusions;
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

enum class PostAlarm { ipopt, pipeline };

struct DiscoveryLimits {
    std::int64_t max_graph_expansions = 5000, max_guide_materializations = 50;
};

// The checkpoint route search's settings.
struct Settings {
    double seconds = 30, candidate_seconds = 1;
    std::int64_t max_solver_calls = 128, max_candidates = 24;
    bool minimum_run_pruning = true;
    PostAlarm post_alarm = PostAlarm::pipeline;
    bool work_only = false;  // seconds and candidate_seconds are checked, then unlimited (pkc/work.hpp)
    DiscoveryLimits discovery;
    AnchorPolicy anchor_policy;
};

Settings prepare_search_settings(const Value& fixture, const SolveCaseOptions& options, const SearchTask& task);

struct SessionSummary {
    std::string termination;
    std::int64_t expanded = 0;  // prefixes this session expanded
    GateSummary interaction_gate;
    std::int64_t viability_checked = 0, viability_excluded = 0;
};

struct EventTotals {
    std::int64_t calls = 0, expanded = 0, used_expansions = 0, used_materializations = 0;
    WorkCounts numerical;                      // the sessions' numerical counters (kNumericalCounts, relaxedFallback:*)
    std::vector<RouteAllocation> allocations;  // this run's sessions
    std::string termination = "exhausted";
    std::int64_t event_audits = 0, required_event_rejections = 0;
};

struct EventSearchResult {
    EventSearchState state;
    std::optional<SessionSummary> last;
    EventTotals totals;
    CompilerSummary compiler;
    double elapsed_seconds = 0;
    bool resumed = false;
};

struct InterruptedSearchResult {
    std::string termination;
    WorkSummary work;
    CompilerSummary compiler;
    double elapsed_seconds = 0;
};

using CaseSearchResult = std::variant<EventSearchResult, InterruptedSearchResult>;
Value to_value(const CaseSearchResult& result, const Settings& settings);

// The empty program at a scene's vector initial state.
Program empty_program(const SceneInitial& initial, double threshold);
// The ordinary jump from `source_top` to `target_top`: (duration, positions), or nullopt when it never lands.
std::optional<std::pair<std::int64_t, std::vector<double>>> ordinary_jump_profile(const Num& source_top,
                                                                                  const Num& target_top,
                                                                                  const Num& threshold);
// The same flight as a program profile (a first-tick jump, no sneak or ladder ticks), or nullopt.
std::optional<Profile> ordinary_jump_program_profile(const Num& source_top, const Num& target_top,
                                                     const Num& threshold);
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
// The scene's movement settings with only the generators the event route search runs.
MovementSettings event_movement_settings(const Scene& scene);
// What a checkpointed search's context hashes from the fixture: the initial-jump domain and the solve horizon.
struct CheckpointIdentity {
    Nullable<std::vector<std::int64_t>> initial_jump_inputs;
    std::int64_t search_horizon = 0;
};
// The checkpoint route search for a run with an initial-jump domain.
CaseSearchResult find_checkpoint_route(Run& run, const SearchTask& task, const Settings& settings,
                            const Nullable<CheckpointIdentity>& checkpoint_identity);

}  // namespace pkc
