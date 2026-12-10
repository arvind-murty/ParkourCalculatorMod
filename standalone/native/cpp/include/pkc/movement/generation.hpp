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
#include "pkc/spatial/cells.hpp"
#include "pkc/spatial/surfaces.hpp"
#include "pkc/value.hpp"

namespace pkc {

class InteractionGate;

// Who asks the gate a generation query, and in what role (landing, top, ceiling, a case name, ...).
struct GateLabel {
    std::string owner, role;
};

// A backward-filter rule's mode: off, measured and recorded only (count), or dropping what it fires on (on).
enum class RuleMode { off, count, on };

// The backward filter's landing rules beside O10 (anchorSearch.backwardRules), each off by default: closer drops a
// landing farther from the target than the decision point, arrives away one past the target's line, each by more
// than its margin.
struct BackwardRules {
    RuleMode closer = RuleMode::off, arrives_away = RuleMode::off;
    std::optional<double> closer_margin, away_margin;  // each set when its rule is not off
};

struct Forward {  // an ordinary decision's point and the moves its guide leg allows (leg_class)
    std::array<double, 2> point;
    std::set<Move> allowed;
    double margin{};
    std::vector<NumBox> target{};  // the guide set the heading aims at
    std::string target_face{};     // the face it is on
    BackwardRules rules{};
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
    double threshold{.005};
    bool run_tick_choices = true;
    std::optional<std::string> launch_face;
    std::function<bool(const std::string&)> feet_allowed_fn;  // feetAllowed (unset: every face)
    std::function<void()> check_budget;                        // checkBudget (unset: no budget)
    std::optional<std::set<MovementCase>> cases;           // the allowed cases (unset: every case)
    std::optional<Forward> forward;
    // The decision's X and Z, absent without a decision or its point.
    std::optional<std::vector<double>> decision_point;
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
const std::vector<const Face*>& context_top_faces(const GenerationContext& context);

// Every choice of an open generator ('normal', 'stepping', 'ceiling') for `context`, in generation order. A context
// checkBudget that throws stops it.
std::vector<MovementChoice> generate_choices(MovementType kind, const GenerationContext& context);

}  // namespace pkc
