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

#include "pkc/movement/contact_combinations.hpp"
#include "pkc/program.hpp"
#include "pkc/scene/scene.hpp"
#include "pkc/spatial/surfaces.hpp"
#include "pkc/value.hpp"

namespace pkc {

class InteractionGate;

// Who asks the gate a generation query, and in what role (landing, top, ceiling, a case name, ...).
struct GateLabel {
    std::string owner, role;
};

struct Forward {  // an ordinary decision's point and the moves its guide leg allows (leg_class)
    std::array<double, 2> point;
    std::set<std::pair<std::string, std::int64_t>> allowed;
    Num margin;
};

// The context's scene and what the generators derive from it, built as the gate builds its own; a context without a
// gate reads it.
struct GenerationScene {
    explicit GenerationScene(Scene scene);
    Scene scene;
    SceneGeometry geometry;
    std::vector<FaceOption> top_faces;
    SolidOwners owners;
};

struct GenerationContext {
    std::shared_ptr<const Program> program;
    ScalarState state;                  // boundary_state(program)
    std::int64_t max_inputs = 200;
    Num threshold{.005, false};
    bool run_tick_choices = true;
    std::optional<std::string> launch_face;
    std::function<bool(const std::string&)> feet_allowed_fn;  // feetAllowed (unset: every face)
    std::function<void()> check_budget;                        // checkBudget (unset: no budget)
    std::optional<std::set<std::string>> cases;           // the allowed cases (unset: every case)
    std::optional<Forward> forward;
    std::optional<std::vector<Num>> decision_point;  // the decision's X and Z, absent without a decision or its point
    std::optional<std::int64_t> frame_id;  // the expanding frame's
    bool region_items = false;
    InteractionGate* gate = nullptr;  // null: no reachability gate
    std::shared_ptr<const GenerationScene> scene;  // read when there is no gate (a gate has its own)
    mutable std::optional<std::string> prefix_key;  // the gate's prefix key digest, computed once
    // Test seam: called before each corner_rows of the stepping generators; empty in production.
    std::function<void()> observe_corner_rows;

    bool feet_allowed(const std::string& name) const { return !feet_allowed_fn || feet_allowed_fn(name); }
    void budget() const {
        if (check_budget) check_budget();
    }
};

// The context's scene and its derived structures: the gate's when the context has one, else the context's own.
const Scene& context_scene(const GenerationContext& context);
const SceneGeometry& context_geometry(const GenerationContext& context);
const std::vector<FaceOption>& context_top_faces(const GenerationContext& context);
const SolidOwners& context_owners(const GenerationContext& context);

// Every choice of an open generator ('normal', 'stepping', 'ceiling') for `context`, in generation order. A context
// checkBudget that throws stops it.
std::vector<MovementChoice> generate_choices(const std::string& kind, const GenerationContext& context);

}  // namespace pkc
