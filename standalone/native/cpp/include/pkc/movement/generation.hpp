// A generator context in open mode, as the generators and the gate read it.
#pragma once

#include <array>
#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <set>
#include <string>
#include <vector>

#include "pkc/heuristics/backward.hpp"
#include "pkc/movement/contact_combinations.hpp"
#include "pkc/movement/transfer_table.hpp"
#include "pkc/program.hpp"
#include "pkc/scene/scene.hpp"
#include "pkc/spatial/cells.hpp"
#include "pkc/spatial/surfaces.hpp"
#include "pkc/value.hpp"

namespace pkc {

class InteractionGate;

// Who asks the gate a generation query, and in what role (landing, top, ceiling, a case name, ...).
struct GateLabel {
    std::string owner, role;
};

// The context's scene and what the generators derive from it, built as the gate builds its own; a context without a
// gate reads it.
struct GenerationScene {
    explicit GenerationScene(Scene scene);
    Scene scene;  // with its face table
};

struct GenerationContext {
    std::shared_ptr<const Program> program;
    ScalarState state;                  // boundary_state(program)
    std::int64_t max_inputs = 200;
    double threshold{kVerticalThreshold};
    bool run_tick_choices = true;
    std::optional<Launch> launch;  // the flight's launch (AnchorScene::launch_of); unset after a ladder tick
    std::function<bool(const std::string&)> feet_allowed_fn;  // feetAllowed (unset: every face)
    std::function<void()> check_budget;                        // checkBudget (unset: no budget)
    std::optional<std::set<MovementCase>> cases;           // the allowed cases (unset: every case)
    std::optional<Forward> forward;
    // The decision's X and Z, absent without a decision or its point.
    std::optional<std::vector<double>> decision_point;
    std::optional<std::string> deferred_side;  // SearchNotes::deferred_side of the decision
    std::optional<std::int64_t> frame_id;  // the expanding frame's
    InteractionGate* gate = nullptr;  // null: no reachability gate
    std::shared_ptr<const GenerationScene> scene;  // read when there is no gate (a gate has its own)
    mutable std::optional<std::string> prefix_key;  // the gate's prefix key digest, computed once
    // The transfer-table moves asked for, by how each leaves, its target and its airtime (unset: every one), and
    // whether the run tick is: the take-off search builds only the moves it tries.
    std::function<bool(StartClass leaves, const Launch& target, std::int64_t airtime)> wanted_fn;
    bool run_tick_wanted = true;

    bool feet_allowed(const std::string& name) const { return !feet_allowed_fn || feet_allowed_fn(name); }
    bool wanted(StartClass leaves, const Launch& target, std::int64_t airtime) const {
        return !wanted_fn || wanted_fn(leaves, target, airtime);
    }
    void budget() const {
        if (check_budget) check_budget();
    }
};

// The context's scene and its derived structures: the gate's when the context has one, else the context's own.
const Scene& context_scene(const GenerationContext& context);
const SceneGeometry& context_geometry(const GenerationContext& context);

// The rectangles of `face` the context's program last held the player in, as its next run tick reads them: the latest
// landing's, run tick's or case position after's there, or on the start face before any, each rectangle holding the
// start point. None when the player does not stand on `face`.
std::optional<std::vector<Region>> last_held_rectangles(const GenerationContext& context, const Face& face);

// Every choice of an open generator ('normal', 'stepping', 'ceiling') for `context` that it asks for (`wanted`), in
// generation order; none when the context has no input left (max_inputs < 1). A context checkBudget that throws stops
// it.
std::vector<MovementChoice> generate_choices(MovementType kind, const GenerationContext& context);

}  // namespace pkc
