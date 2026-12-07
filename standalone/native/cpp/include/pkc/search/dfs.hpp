// The anchor DFS's decision check, with arrival commits. The search state it records into (the node
// table, checkpoint progress, observations) is reached through NodeHooks.
#pragma once

#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "pkc/search/ordered_route.hpp"
#include "pkc/gate.hpp"
#include "pkc/search/dfs_state.hpp"
#include "pkc/search/engine.hpp"
#include "pkc/search/feasibility.hpp"
#include "pkc/search/frontier.hpp"
#include "pkc/value.hpp"

namespace pkc {

// The program with `best` committed as its arrival; `source_program` may be null (the program itself).
Program commit_arrival(const Program& program, const RouteBest& best, const Program* source_program,
                       bool keep_region_choices);

// A program's settled tick from its witness: `settled`, but at most the first tick of the movement whose clip the
// witness deferred, which the next solve repairs (user, 2026-12-07).
std::int64_t settled_after(const RouteBest& witness, std::int64_t settled);

// The node solve's services, started once the check has begun.
struct NodeSolve {
    EvaluateHooks hooks;  // without on_progress, which the check sets
    double seconds = 0;
    std::optional<Objective> objective;  // the node view's objective
    std::optional<GuidePoint> guide_point;  // the anchor guide point the objective aims at
    std::optional<std::vector<std::string>> next_anchors;  // that point's anchor face and the next one's
    std::optional<EventCorridor> adapter_identity;  // the node view's corridor
};

struct NodeHooks {
    // The gate's preparation of the program (open prefixes allowed) for this scene, or null.
    std::function<std::shared_ptr<const Preparation>(const Program& program)> prepare;
    std::function<void()> begin;  // records the node entry and starts the repair's progress
    std::function<NodeSolve()> begin_solve;
    using Repair = std::shared_ptr<const RepairState>;
    std::function<void(const Repair& repair)> assign;    // sets the program's repairState
    std::function<void(const Repair& repair)> progress;  // the check's progress callback; empty without on_progress
    std::function<void(const Repair& repair)> settle;    // sets the program's and the node entry's repairState
    // records the check's observation (observability/turns.hpp)
    std::function<void(const std::string& model, NodeStatus status, double elapsed,
                       const std::optional<WorkSummary>& metrics)>
        observe;
    // replay the validated positions into the program's ancestors' observations
    std::function<void(const std::vector<std::array<double, 2>>& positions, const std::string& model)> replay;
    // stores the frame's recovery failure (when not null), the node record and its node result, then publishes
    std::function<void(const std::string& identity, const NodeEntry& record, const NodeResult& node_result,
                       const std::optional<Recovery>& recovery)>
        store;
    // Tests only, unset in production: a prepared program's result in place of the node solve.
    std::function<SolveResult(const Program& program)> solve_override;
};

struct NodeOptions {
    std::optional<NodeEntry> saved;  // the node table's entry for this identity
    GuidePlan guide_plan;  // the adapter's
    std::int64_t span = 0, solve_interval = 1;
    NumericalBackend numerical = NumericalBackend::ipopt;
    std::int64_t frame = 0;  // the frame's id
    double candidate_seconds = 1;
};

// A forward side's keep-outside row within this of binding is tight.
inline constexpr double kSideSlack = 1e-3;

// The decision check of `program`. A prepared route with wall hits or ladder events throws Unsupported before
// the check begins (only a saved repair state may have been assigned).
NodeEvaluation evaluate_node(const Scene& scene, Program program, const NodeHooks& hooks, const NodeOptions& options);

}  // namespace pkc
