// Conditioned joint avoidance alternatives and their durable lazy frontier, with the encounter covers of
// constraints/encounters.hpp. The state converts to and from the JSON state that repair saves.
#pragma once

#include <array>
#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "pkc/debug.hpp"
#include "pkc/envelopes.hpp"
#include "pkc/program.hpp"
#include "pkc/reachability/screen.hpp"
#include "pkc/scene/route.hpp"
#include "pkc/spatial/passage.hpp"
#include "pkc/spatial/surfaces.hpp"
#include "pkc/value.hpp"

namespace pkc {

struct VariantCursor;
struct VariantNode;

inline constexpr std::int64_t kGenerationPolicy = 57;  // the variants' generation policy version
inline constexpr std::int64_t kVariantStateVersion = 25;  // the variant state format version

// A face a solve hit: its stretch, and the tick and place of the hit, which set the avoidance's switch ticks.
struct Obstacle {
    std::int64_t begin = 0;            // the stretch's first tick
    std::string face;                  // the hit face's name
    std::int64_t tick = 0;             // the tick whose move hit it
    std::array<double, 3> position{};  // where the clipped move stopped
};
inline bool operator==(const Obstacle& a, const Obstacle& b) {
    return a.begin == b.begin && a.face == b.face && a.tick == b.tick && a.position == b.position;
}
using Obstacles = std::vector<Obstacle>;

struct VariantItem;
struct VariantOption;
struct VariantChoice;

// The profile fields the generator reads: where the prefix is grounded, its contact and case events, and its rows.
struct VariantProfile {
    std::vector<bool> grounded;
    std::vector<ContactEvent> contact_events;
    std::vector<CaseEvent> case_events;
    // the program's position rows: each move's own (case and rectangle rows) and the repair rows kept from earlier
    // frames
    std::vector<ConstraintRow> position_constraints;
};

// The generator's view of a program profile.
VariantProfile variant_profile(const Profile& profile);

enum class WayPastKind { corner };

// A climbed way past a hit face: the corner through one opening of it. `direction` is the end it goes past, -1 the low
// one along the face and 1 the high one, or 0 for a gap; `ordinal` numbers the gaps (0 for an end). `side` is the face's
// own side key.
struct WayPastFamily {
    WayPastKind kind = WayPastKind::corner;
    SideKey side;
    std::optional<std::int64_t> direction, ordinal;  // a corner's
};
bool operator<(const WayPastFamily& a, const WayPastFamily& b);
bool operator==(const WayPastFamily& a, const WayPastFamily& b);

// The decision a variant records for one item: a closed stretch's way around its hit face (its side keys, or a climbed
// way past's family).
struct BranchChoice {
    std::optional<std::vector<std::string>> faces;
    std::optional<std::int64_t> begin, end;
    std::optional<std::vector<SideKey>> sides;
    std::optional<WayPastFamily> family;
};

// One emitted avoidance variant: its rows, the passages it selected (and as observations), its rank among the
// emitted variants, its family digest and switch ticks, whether a climbed way past steps forward only, its decisions
// with their key, and the faces its corners turn onto.
struct Variant {
    std::vector<ConstraintRow> rows;
    std::vector<Passage> selected_passages, semantic_observations;
    std::int64_t score = 0;
    std::string family;
    std::vector<std::int64_t> switches;
    bool forward = false;
    std::vector<BranchChoice> branch_choices;
    std::string branch_key;
    std::vector<TurnedSide> turned;
    std::vector<std::vector<ConstraintRow>> hit_rows;  // per switch tick: a climbed way past's hit-face rows there
};

// The constructor's inputs.
struct VariantInputs {
    Route route;
    VariantProfile profile;
    std::shared_ptr<const SceneGeometry> geometry;  // the scene's face table
    std::int64_t through = 0;                       // the program's ticks: the generator's horizon
    Envelopes envelopes;
    // The path the generator measures against (switch window, option cost): at a solve's root the program run at its
    // seed facings, in a repair node the hitting branch's solved horizontal positions.
    std::optional<std::vector<std::array<double, 2>>> reference;
    std::vector<ConstraintRow> fixed;  // the rows chosen on a repair node's path: every variant builds on them
    // The faces earlier corners turn onto (the program's kept ones, then a repair node's path).
    std::vector<TurnedSide> turned;
    // The scene's start face: the launch face of a ground stepping case nothing was stood on before (user).
    std::string start_face;
    // The program's start is not one place but any its reach holds, so the player may begin already behind a wall.
    bool open_start = false;
    // Throws to interrupt (cancel event, budget, deadline).
    std::function<void()> check;
    DebugSink debug;  // the encounter and option debug events; empty emits none
    // Tests only, unset in production: sees each prepared item next() passes to option(), before the call.
    std::function<void(const VariantItem& item)> observe_option;
};

class ConstraintVariants {
public:
    struct State;

    // `obstacles`: the hit faces to avoid, one item each (a repair node avoids the one face its branch hit).
    // `saved` resumes a saved frontier (its obstacles replace `obstacles`). It must come from the same inputs, which
    // only its caller can tell.
    ConstraintVariants(VariantInputs inputs, Obstacles obstacles, std::unique_ptr<State> saved);
    ~ConstraintVariants();

    // The next variant, or nullopt once exhausted. A check that throws leaves the state resumable.
    std::optional<Variant> next();
    const State& state() const;
    bool exhausted() const;  // the state's exhausted flag
    const Obstacles& obstacles() const { return obstacles_; }
    // pkc::obstacle_key on this solve
    Obstacle obstacle_key(const std::string& face, std::int64_t tick, const std::array<double, 3>& position) const;
    // Whether `hit`, on a path with these rows and turned corner faces, is a re-hit: the path keeps a corner of the face
    // whose side the repair node would hold on through the hit's move. Once held that far, the same hit is none.
    bool extends_corner(const Obstacle& hit, std::vector<ConstraintRow> fixed, std::vector<TurnedSide> turned) const;
    // The repair node avoiding `hit` on top of the path's `fixed` rows and `turned` corner faces, measured against
    // `reference`, the hitting branch's solved positions; `saved` resumes a saved one.
    std::unique_ptr<ConstraintVariants> child(const Obstacle& hit, std::vector<ConstraintRow> fixed,
                                              std::vector<TurnedSide> turned,
                                              std::vector<std::array<double, 2>> reference,
                                              std::unique_ptr<State> saved) const;
    std::size_t item_count() const;
    // Hooks constraints/encounters uses on its owner.
    void check() const;
    void metric(const std::string& name, std::int64_t count = 1);
    double coordinate(ConstraintMode mode, std::int64_t tick, const Envelopes& envelopes) const;
    // The row holding state t beyond a side's bound, named by the hit face it avoids.
    ConstraintRow face_row(const SideBound& bound, std::int64_t t, const std::string& face) const;
    std::string effective_key(const std::vector<ConstraintRow>& rows) const;
    const SceneGeometry& geometry() const { return *inputs_.geometry; }
    const VariantProfile& profile() const { return inputs_.profile; }
    std::int64_t through() const { return through_; }  // the generator's horizon: ticks before it
    State& mutable_state() { return *state_; }
    // The program's analysis: every repair node copies the root's inputs, so it is the same in all of them (the
    // deferral's switch window reads it).
    const Envelopes& envelopes() const { return inputs_.envelopes; }
    const VariantInputs& inputs() const { return inputs_; }       // the constructor's inputs, for the C++ tests
    // Public for tests.
    std::shared_ptr<const ConditionedEnvelopes> analyze(const std::vector<ConstraintRow>& rows);
    VariantItem prepare_item(VariantItem item);  // public for tests
    // Public for tests.
    std::optional<VariantOption> option(const VariantItem& item, VariantCursor& cursor);

private:
    void excluded(const std::vector<ConstraintRow>& rows, const ReachVerdict& proof, const std::int64_t* item = nullptr,
                  const VariantOption* option = nullptr);
    void choose_item(VariantNode& node);
    BranchChoice branch_choice(const VariantItem& item, const VariantChoice& choice) const;
    std::optional<Variant> next_variant();

    VariantInputs inputs_;
    Obstacles obstacles_;
    std::int64_t through_ = 0;
    std::unique_ptr<State> state_;
    std::vector<std::pair<std::string, std::shared_ptr<const ConditionedEnvelopes>>> analysis_cache_;  // FIFO, 128
    // FIFO, 256; key: effective key + index
    std::vector<std::pair<std::string, std::shared_ptr<const VariantItem>>> preparation_cache_;
    // The expanded node's conditioned envelopes during next().
    std::shared_ptr<const ConditionedEnvelopes> active_analysis_;
};

// The landing stretches [begin, end) up to `through`: cut where the profile lands or steps. A jump's run ticks on the
// face it leaves (`start_face` before any landing) are part of its stretch, so it runs from the first grounded tick on
// that face, landed or stepped onto, through its own landing tick; a step over a notch of that face is a run tick.
std::vector<std::pair<std::int64_t, std::int64_t>> landing_segments(const VariantProfile& profile, std::int64_t through,
                                                                     const std::string& start_face);

// Whether input `tick`, moving from `from` to `to` with the feet at `feet`, gets past a corner of a block with its top at
// `top` like a Z face's, whichever side it meets first: only where it ends counts. That is a run tick past a top at most a
// step up, with room to step up (docs/design/STEPPING_CASES.md#walking-past-a-low-corner).
bool walks_past(const SceneGeometry& geometry, const VariantProfile& profile, std::int64_t tick, double feet, double top,
                const std::array<double, 2>& from, const std::array<double, 2>& to);
// Its two halves: whether `tick` is such a run tick wherever it goes, and the block whose underside leaves no room to step up
// between `from` and `to`, or null.
bool low_corner(const VariantProfile& profile, std::int64_t tick, double feet, double top);
const NumBox* no_room_to_step_up(const SceneGeometry& geometry, double feet, double top, const std::array<double, 2>& from,
                                 const std::array<double, 2>& to);

// Where a hit's corners may sit: the corner moves' ticks [lo, hi], the tick corners start from, and whether they climb
// forward only; and what deferral reads (docs/design/AVOIDANCE_PASSAGES.md#deferred-clips).
struct SwitchWindow {
    std::int64_t lo = 0, hi = -1, start = 0;
    bool forward = false;
    // The jump after the hit's is wanted and starts at the program's end (`through`): every program ends grounded.
    bool past_end = false;
    // A side face's: the last face the program stands on at or before the end of the hit's jump: its landing, or the
    // stepping case's face; the start face with nothing stood on yet.
    std::string after;
};
// The switch window of a hit on `face` at movement `tick`, against the path `positions` (states 0..through) and the
// reach `envelopes`. A top or underside: the hit's stretch. A side face, by where the player
// stands at the end of the hit's jump against the face (docs/design/AVOIDANCE_PASSAGES.md#stay-back-or-go-past): a
// landing's rectangle, or a stepping case's two regions (where it starts, its position after); `start_face` is the
// launch face of a ground case nothing was stood on before.
SwitchWindow switch_window(const Face& face, const VariantProfile& profile, const SceneGeometry& geometry,
                           const Envelopes& envelopes, const std::vector<std::array<double, 2>>& positions,
                           std::int64_t through, std::int64_t tick, const std::string& start_face);

// The obstacle for a solve that hit `face` at `position` on movement `tick` (< through): a stretch's encounter sweeps
// its movements begin..end-1, so a movement into a landing belongs to the stretch before it.
Obstacle obstacle_key(const VariantProfile& profile, std::int64_t through, const std::string& face, std::int64_t tick,
                      const std::array<double, 3>& position, const std::string& start_face);

// The key of the interaction context of `envelopes`: interaction proofs on the same envelopes share it.
std::string interaction_context_key(const Envelopes& envelopes);
// The key of a gate analysis of `model` with the vertical positions `y`.
std::string interaction_context_key(const Model& model, const std::vector<double>& y);

}  // namespace pkc
