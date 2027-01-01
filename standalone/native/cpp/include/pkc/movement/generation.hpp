// A generator context in open mode, as the generators and the gate read it.
#pragma once

#include <array>
#include <cstdint>
#include <functional>
#include <map>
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
    InteractionGate* gate = nullptr;  // null: no reachability gate, for a context with any_start only
    // The moves are wanted from anywhere on the launch at any speed, so there is no reach to judge them by: tests (the
    // backward search has choices_from_anywhere). Without a gate and without this, generation throws.
    bool any_start = false;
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

// The rectangle of `face` the context's program last held the player in, as its next run tick reads it: the latest
// landing's, run tick's or case position after's there, or on the start face before any, the largest one holding the
// start point. None when the player does not stand on `face`, or starts in none of its rectangles.
std::optional<Region> last_held_rectangle(const GenerationContext& context, const Face& face);

// Whether a row of a move with `cases` holds the player on a face's rectangle: a contact's, a case's landing's or its
// position after's. A corner's tangent rows share the underside's name but hold no rectangle.
bool holds_rectangle(const std::vector<CaseEvent>& cases, const ConstraintRow& row);
// A move's rows split into its rectangles (holds_rectangle), by state from its start, and every other row, and the summed
// area of its rectangles.
struct RectangleSplit {
    std::vector<ConstraintRow> others;
    std::map<std::int64_t, Region> held;
    double size = 0;
};
RectangleSplit split_rectangles(const Profile& profile);

// Which of one ending's or ground move's finished choices are duplicates generation drops, and the kept ones' own places
// set. Choices whose only difference is their rectangles (owner, 2026-12-26: "we should only consider cases where the
// only difference is rectangles") are alternatives, first those the landing rules do not call backward, then the
// larger, then the first made. One whose every path in reach another allows too (covered, movement/cases) is dropped,
// never for one of lower priority (owner: "when we have a duplicate we should just keep the higher priority one"): of
// two that cover each other the first stays, and one inside a backward one stays beside it, since the backward one has
// more places. Each kept one is then only for the places those before it lack: against the kept ones before it that
// differ from it in one state's rectangle, its rectangle there outside theirs, in reach (OwnPlace); with none left it
// is dropped too. No gate knows no reach, so nothing is dropped or set.
std::vector<bool> duplicate_moves(const GenerationContext& context, bool jumping,
                                  const std::vector<MovementChoice*>& moves);

// Every choice of an open generator ('normal', 'stepping', 'ceiling') for `context` that it asks for (`wanted`), in
// generation order. A context checkBudget that throws stops it. Throws without a gate unless the context says any_start.
std::vector<MovementChoice> generate_choices(MovementType kind, const GenerationContext& context);

// Every move off `launch`, at rest on it, from anywhere on it at any speed up to `fastest`, for the backward search: what
// the open generators give in each of its rectangles, standing there and after a run tick, but moves that differ in
// nothing but their rectangles are one, held to the box around them, and a step, slab boost, blip or blip up is one per edge
// it goes over, a walk-off, level step or step over one per edge it leaves by
// (docs/design/BACKWARD_SEARCH.md#places-and-moves). Only rectangles a player gets between in time count, from the launch
// on, at the most they can move on ordinary ground. `check` is asked all along and may throw to stop. `every_backward`: a
// launch rectangle's backward ways off are kept beside its others, not only when it has none.
std::vector<MovementChoice> choices_from_anywhere(const Scene& scene, const Launch& launch, double fastest,
                                                  const std::function<void()>& check, bool every_backward = false);

}  // namespace pkc
