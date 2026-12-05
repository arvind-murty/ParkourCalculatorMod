// The anchor DFS's decision check, with arrival commits and candidate keys. The search state it records into (the node
// table, checkpoint progress, observations) is reached through NodeHooks.
#pragma once

#include <cstdint>
#include <functional>
#include <string>
#include <vector>

#include "pkc/search/engine.hpp"
#include "pkc/value.hpp"

namespace pkc {

std::string candidate_key(const Value& program);

// The program with `best` committed as its arrival; `source_program` may be null.
Value commit_arrival(const Value& program, const Value& best, const Value& source_program, bool keep_region_choices);

// The node solve's services, started once the check has begun.
struct NodeSolve {
    EvaluateHooks hooks;  // without on_progress, which the check sets
    double seconds = 0;
    Value objective;         // the node view's objective, or null
    Value guide_point;       // the anchor guide point the objective aims at, or null
    Value adapter_identity;  // the node view's corridor JSON, or null
};

struct NodeHooks {
    // The gate's preparation of the program (open prefixes allowed) for this scene, or null.
    std::function<Value(const Value& program)> prepare;
    std::function<void()> begin;  // records the node entry and starts the repair's progress
    std::function<NodeSolve()> begin_solve;
    std::function<void(const Value& repair)> assign;    // sets the program's repairState
    std::function<void(const Value& repair)> progress;  // the check's progress callback; empty without on_progress
    std::function<void(const Value& repair)> settle;    // sets the program's and the node entry's repairState
    // records the check's observation (observability/turns.hpp)
    std::function<void(const Value& model, const std::string& status, double elapsed, const Value& metrics)> observe;
    // replay the validated positions into the program's ancestors' observations
    std::function<void(const Value& positions, const Value& model)> replay;
    // stores the frame's recovery failure (when not null), the node record and its node result, then publishes
    std::function<void(const std::string& identity, const Value& record, const Value& node_result, const Value& recovery)>
        store;
    // Tests only, unset in production: a prepared program's result in place of the node solve.
    std::function<Value(const Value& program)> solve_override;
};

struct NodeOptions {
    Value saved;       // the node table's entry for this identity, or null
    Value guide_plan;  // the adapter's guide plan
    std::int64_t span = 0, solve_interval = 1;
    std::string numerical = "ipopt";
    Value frame;  // the frame's id
    double candidate_seconds = 1;
};

// A forward side's keep-outside row within this of binding is tight.
inline constexpr double kSideSlack = 1e-3;

struct NodeEvaluation {
    Value result;        // {status, program, alternatives, sideOutcome? (a forward side variant)}
    bool input_program;  // `program` is the caller's program, with every assign applied
};

// The decision check of `program`. A prepared route with wall hits or ladder events throws Unsupported before
// the check begins (only a saved repair state may have been assigned).
NodeEvaluation evaluate_node(const Value& scene, const Value& program, const NodeHooks& hooks,
                             const NodeOptions& options);

}  // namespace pkc
