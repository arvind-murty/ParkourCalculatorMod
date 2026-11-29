// A generator context (movement/generation.py contexts in open mode) as the
// native generators and gate read it.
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
#include "pkc/spatial/surfaces.hpp"
#include "pkc/value.hpp"

namespace pkc {

class InteractionGate;

struct Forward {  // context['forward']: an ordinary decision's point and the moves its guide leg allows (leg_class)
    std::array<double, 2> point;
    std::set<std::pair<std::string, std::int64_t>> allowed;
    Num margin;
};

// context['scene'] and what the generators derive from it, built as InteractionGate builds its own; a context without a
// gate reads it.
struct GenerationScene {
    explicit GenerationScene(Value scene);
    Value scene;
    SceneGeometry geometry;
    std::vector<FaceOption> top_faces;
    SolidOwners owners;
};

struct GenerationContext {
    std::shared_ptr<const Program> program;
    ScalarState state;                  // boundary_state(program)
    std::int64_t max_inputs = 200;      // context.get('maxInputs', 200)
    Num threshold{.005, false};         // context.get('threshold', .005)
    bool run_tick_choices = true;
    std::optional<std::string> launch_face;
    std::function<bool(const std::string&)> feet_allowed_fn;  // feetAllowed (unset: every face)
    std::function<void()> check_budget;                        // checkBudget (unset: no budget)
    std::optional<std::set<std::string>> cases;           // context['cases'] (None: every case)
    std::optional<Forward> forward;
    Value decision_point;  // context['decision'].get('decisionPoint'): null without a decision or its point
    Value frame_id;  // context.get('frameId'), null when absent
    bool region_items = false;
    InteractionGate* gate = nullptr;  // None: no reachability gate
    bool gate_key = true;  // false: the Python context has no 'interactionGate' key, which the screening helpers reject
    std::shared_ptr<const GenerationScene> scene;  // context['scene'], read when there is no gate (a gate has its own)
    mutable std::optional<std::string> prefix_key;  // InteractionGate.approach's '_prefixKey' digest
    // Test seam: called before each corner_rows of the stepping generators (stepping.corner_rows); empty in production.
    std::function<void()> observe_corner_rows;

    bool feet_allowed(const std::string& name) const { return !feet_allowed_fn || feet_allowed_fn(name); }
    void budget() const {
        if (check_budget) check_budget();
    }
};

// context['scene'] and its derived structures: the gate's when the context has one, else the context's scene.
const Value& context_scene(const GenerationContext& context);
const SceneGeometry& context_geometry(const GenerationContext& context);
const std::vector<FaceOption>& context_top_faces(const GenerationContext& context);
const SolidOwners& context_owners(const GenerationContext& context);

// generate_choices(kind, context) for the open generators ('normal', 'stepping', 'ceiling'): every choice in
// the Python's order. A context checkBudget that throws stops it.
std::vector<MovementChoice> generate_choices(const std::string& kind, const GenerationContext& context);

}  // namespace pkc
