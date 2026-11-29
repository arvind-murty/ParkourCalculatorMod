// File-local parts of application.cpp that the C++ tests reach: the compiler and interaction gate services and
// the movement, bounds and observability helpers.
#pragma once

#include <algorithm>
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
#include "pkc/numerics/disk.hpp"
#include "pkc/numerics/solver.hpp"
#include "pkc/program.hpp"
#include "pkc/reachability/service.hpp"
#include "pkc/scene/geometry.hpp"
#include "pkc/scene/static_collision.hpp"
#include "pkc/screen.hpp"
#include "pkc/search/application.hpp"
#include "pkc/search/ordered_route.hpp"
#include "pkc/value.hpp"

namespace pkc {

inline constexpr std::size_t kGateCacheSize = 512;  // InteractionGate._cached's bound

// {k: v for k, v in value.items() if k != key}
inline Value without_key(const Value& value, std::string_view key) {
    Object out = fields(value);
    erase(out, key);
    return object(std::move(out));
}

inline Value every_other(const Value& vector3) {  // [x, y, z][::2]
    const Array& v = items(vector3);
    return array({v.at(0), v.at(2)});
}

// ---- the compiler: bridge/python_compiler.PythonCompiler under the native core, counted as bridge/counting does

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
        if (counted_ && !py_truthy(get_or_null(fields(result), "feasible"))) count("sceneValidationFailures");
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

    Value summary() const {
        Object calls, seconds;
        for (const auto& [name, n] : counts_) calls.emplace_back(name, integer_value(n));
        for (const auto& [name, s] : seconds_) seconds.emplace_back(name, real(s));
        return object({{"calls", object(std::move(calls))}, {"elapsedSeconds", object(std::move(seconds))}});
    }

private:
    // bridge/compiler.coefficient_request(route, plan).
    static Value coefficient_message(const Value& route_value, const Value& plan_value) {
        const Object &route = fields(route_value), &plan = fields(plan_value);
        Object message{{"grounded", at(plan, "grounded")}, {"jump", at(plan, "jump")}, {"inputs", at(route, "inputs")}};
        if (py_truthy(get_or_null(route, "sharedMovement"))) {
            put(message, "sharedMovement", boolean(true));
            const Value* contacts = get(plan, "sceneContacts");
            put(message, "contacts", contacts ? *contacts : array({}));
            for (const char* key : {"sneak", "ladderTicks", "vertical"})
                if (const Value* v = get(plan, key)) put(message, key, *v);
        }
        return object(std::move(message));
    }

    // PythonCompiler._exchange's budget around one reply, counted as CountingCompiler.invoke counts it.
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

    void count(const std::string& name) {
        for (auto& [key, n] : counts_)
            if (key == name) {
                ++n;
                return;
            }
        counts_.emplace_back(name, 1);
    }

    void add_seconds(const std::string& name, double elapsed) {
        for (auto& [key, s] : seconds_)
            if (key == name) {
                s += elapsed;
                return;
            }
        seconds_.emplace_back(name, elapsed);
    }

    bool counted_;
    std::vector<std::pair<std::string, std::int64_t>> counts_;
    std::vector<std::pair<std::string, double>> seconds_;
};

// ---- the interaction gate's Python side: InteractionGate's cache, preparations and analysis over its native core

// The cache and metrics an event search's gates share (the adapter's interaction_cache and interaction_metrics).
struct GateCache {
    std::vector<std::pair<std::string, Value>> entries;  // least recently used first
    Object metrics;
};

class Gate {
public:
    Gate(std::shared_ptr<InteractionGate> core, GateCache& cache, Compiler& compiler, double seconds)
        : core(std::move(core)), cache_(cache), compiler_(compiler), seconds_(seconds),
          core_checked_(this->core->checked), core_excluded_(static_cast<std::int64_t>(this->core->exclusions.size())),
          relaxation_start_(disk_stats()) {}

    // InteractionGate.prepare(program, scene=scene, require_complete=...): the preparation with this program's own
    // warm yaw, or null.
    Value prepare(const Value& program_value, const Value& scene, bool require_complete) {
        const Object& program = fields(program_value);
        if (py_truthy(get_or_null(program, "ladderEvents")))
            throw Unsupported("a ladder program is not supported (deprecated; see "
                              "docs/design/ROUTE_EVENT_EVALUATION.md)");
        const Program typed = program_from_value(program_value);
        const std::string key = digest(object({{"scene", without_key(scene, "movementSearch")},
                                               {"program", text(program_physics_key(typed))},
                                               {"complete", boolean(require_complete)}}));
        const Value prepared = cached("prepared\x1f" + key, "preparation", [&] {
            const std::optional<Value> result = gate_prepare(scene, typed, require_complete);
            if (!result) return Value{nullptr};
            Object out{{"key", text(key)}};
            for (const auto& [name, field] : fields(*result)) out.emplace_back(name, field);
            return object(std::move(out));
        });
        if (is_null(prepared)) return prepared;
        Object route = fields(at(fields(prepared), "route"));
        erase(route, "warmYaw");
        if (const Value* yaw = get(program, "guideSeedYaw")) put(route, "warmYaw", *yaw);
        return object(with(fields(prepared), "route", object(std::move(route))));
    }

    // InteractionGate.analyze_model(route, plan, vertical, open_terminal=True, initial_intervals=intervals), without a
    // prepared key, scope or parent ticks: the transfer-time bound's analysis.
    Value analyze_open(const Value& route_value, const Value& plan_value, const Value& vertical_value,
                       const Value& intervals) {
        const Object &route = fields(route_value), &plan = fields(plan_value), &vertical = fields(vertical_value);
        const Value request = coefficient_request(object({{"route", route_value}, {"plan", plan_value}}));
        const Value coefficient = cached("coefficients\x1f" + digest(request), "coefficient",
                                         [&] { return compiler_.compile(route_value, plan_value, seconds_); });
        Array rows;
        for (const Value& row : items(at(plan, "walls"))) {
            const Value* name = get(fields(row), "name");
            if (!(name && as_text(*name).rfind("landing:1:", 0) == 0)) rows.push_back(row);
        }
        const std::int64_t ticks = as_int(at(plan, "ticks"));
        Object model = fields(coefficient);
        put(model, "ticks", at(plan, "ticks"));
        put(model, "walls", array(std::move(rows)));
        put(model, "contacts", at(plan, "contacts"));
        put(model, "position", every_other(at(fields(at(route, "initial")), "position")));
        put(model, "velocity", every_other(at(fields(at(route, "initial")), "velocity")));
        const Value* threshold = get(route, "physicsThreshold");
        put(model, "threshold", threshold ? *threshold : real(.005));
        put(model, "vertical", at(vertical, "vertical"));
        const Value* ladder = get(plan, "ladderTicks");
        put(model, "ladderTicks", ladder ? *ladder : array(Array(static_cast<std::size_t>(ticks + 1), boolean(false))));
        put(model, "initialIntervals", intervals);
        const Value model_value = object(std::move(model));
        const Value& y = at(vertical, "y");
        const std::string key = interaction_context_key(
            object({{"model", model_value}, {"y", y}, {"scope", kNull}, {"parentTicks", kNull}}));
        return cached("analysis\x1f" + key, "analysis", [&] {
            Object envelope = fields(reachable_envelopes(model_value, y, std::nullopt));
            envelope.emplace_back("model", model_value);  // the Python result aliases its model
            put(envelope, "modelKey", text(digest(coefficient)));
            return object({{"key", text(key)},
                           {"model", model_value},
                           {"envelopes", object(std::move(envelope))},
                           {"coefficient", coefficient},
                           {"y", y}});
        });
    }

    // InteractionGate.summary(): this gate's share of the core's query log and the relaxation counts since it began.
    Value summary() const {
        Object metrics = cache_.metrics;
        for (const auto& [name, value] : core->metrics()) {
            const Value* own = get(metrics, name);
            put(metrics, name, own ? integer_value(as_int(*own) + as_int(value)) : value);
        }
        const Array& all = core->exclusions;
        Array exclusions(all.begin() + std::min<std::int64_t>(core_excluded_, static_cast<std::int64_t>(all.size())),
                         all.end());
        Object relaxation;
        const Value stats = disk_stats();
        for (const auto& [kind, counts] : fields(stats)) {
            const Value* before = get(fields(relaxation_start_), kind);
            Object grown;  // Counter subtraction keeps the positive counts
            for (const auto& [name, n] : fields(counts)) {
                const Value* was = before ? get(fields(*before), name) : nullptr;
                const std::int64_t delta = as_int(n) - (was ? as_int(*was) : 0);
                if (delta > 0) grown.emplace_back(name, integer_value(delta));
            }
            relaxation.emplace_back(kind, object(std::move(grown)));
        }
        const std::int64_t excluded = static_cast<std::int64_t>(exclusions.size());
        return object({{"checked", integer_value(core->checked - core_checked_)},
                       {"excluded", integer_value(excluded)},
                       {"exclusions", array(std::move(exclusions))},
                       {"metrics", object(std::move(metrics))},
                       {"relaxation", object(std::move(relaxation))}});
    }

    std::shared_ptr<InteractionGate> core;

private:
    // InteractionGate._cached: a hit moves to the end, a miss builds (a failed build commits nothing), and the oldest
    // entries go past the bound.
    template <class Build>
    Value cached(const std::string& key, const std::string& kind, Build&& build) {
        auto& entries = cache_.entries;
        auto found = std::find_if(entries.begin(), entries.end(), [&](const auto& e) { return e.first == key; });
        const bool hit = found != entries.end();
        const std::string metric = kind + (hit ? "Hits" : "Misses");
        const Value* seen = get(cache_.metrics, metric);
        put(cache_.metrics, metric, integer_value(seen ? as_int(*seen) + 1 : 1));
        Value result;
        if (hit) {
            result = found->second;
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
    Value relaxation_start_;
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
        return [this](const Value& problem, double seconds, bool stop_on_feasible,
                      const std::function<void(const Value&)>& on_incumbent) {
            return solve_numerical(problem, seconds, stop_on_feasible, options.worker,
                                   [this] { return cancelled(); }, on_incumbent);
        };
    }
};

// search/engine.find_checkpoint_route's keyword settings.
struct Settings {
    double seconds = 30, candidate_seconds = 1;
    std::int64_t max_solver_calls = 128, max_candidates = 24;
    bool minimum_run_pruning = true;
    std::string post_alarm = "pipeline";
    bool work_only = false;  // seconds and candidate_seconds are checked, then unlimited (pkc/work.hpp)
};

// movement/program.empty_program(initial, threshold=threshold) for a scene's vector initial state.
Value empty_program(const Value& initial_value, double threshold);
// movement/profiles.ordinary_jump_profile(source_top, target_top, threshold=threshold): (duration, positions) or none.
std::optional<std::pair<std::int64_t, std::vector<double>>> ordinary_jump_profile(const Num& source_top,
                                                                                  const Num& target_top,
                                                                                  const Num& threshold);
// The same flight as ordinary_jump_profile's profile dict {duration, landingPhase, position, velocity, grounded,
// contacts, jump}, or null.
Value ordinary_jump_profile_value(const Num& source_top, const Num& target_top, const Num& threshold);
// reachability/service.query_interaction(request, context) without a session or budget.
Value query_interaction(const Value& request_value, const Value& context);
// search/bounds/flight.transfer_bound(scene, guides, source, target, motion, service, threshold=0., check=check).
Value transfer_bound(const Value& scene_value, const Object& guides, const std::string& source, const std::string& target,
                     const Object& motion, Gate& gate, const std::function<void()>& check);
// observability/turns.summary(state), from the state's observations.
Value turns_summary(const Value& observations);
// spatial/event_routes.RouteDomain.from_dict(value)'s checks on a saved domain.
void check_route_domain(const Value& domain);
// search/engine.find_checkpoint_route(request, compiler, ...) for a run with an initial-jump domain.
Value find_checkpoint_route(Run& run, const Value& request_value, const Value& fixture, const Settings& settings,
                            const Value& initial_jump_inputs, const Value& checkpoint_identity);

}  // namespace pkc
