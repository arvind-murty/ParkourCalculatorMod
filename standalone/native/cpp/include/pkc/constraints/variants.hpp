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

#include "pkc/constraints/contacts.hpp"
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

inline constexpr std::int64_t kGenerationPolicy = 23;  // the variants' generation policy version
inline constexpr std::int64_t kVariantStateVersion = 11;  // the variant state format version

using Obstacles = std::vector<std::array<std::int64_t, 2>>;  // [stretch begin, solid index]

struct VariantItem;
struct VariantOption;

// The profile fields the generator reads: where the prefix is grounded, its contact and case events, and its region
// choices.
struct VariantProfile {
    std::vector<bool> grounded;
    std::vector<ContactEvent> contact_events;
    std::vector<CaseEvent> case_events;
    std::optional<std::vector<RegionChoice>> region_choices;
};

// The generator's view of a program profile.
VariantProfile variant_profile(const Profile& profile);

enum class BranchKind { cluster, region, walk_off, contact };

// The decision a variant records for one item: a closed obstacle segment's side family (kind "cluster"), or a contact
// region's, walk-off's or contact check's exact rows by their digest (kinds "region", "walk_off", "contact").
struct BranchChoice {
    BranchKind kind = BranchKind::cluster;
    std::optional<std::int64_t> cluster_id, begin, end;
    std::optional<std::vector<SideKey>> sides;
    std::optional<std::string> surface;
    std::optional<std::vector<std::int64_t>> solids;
    std::optional<std::int64_t> solid, offset;
    std::optional<std::string> rows;
};

// One emitted avoidance variant: its rows, the passages it selected (and as observations), its rank among the
// emitted variants, its family digest and switch ticks, and its decisions with their key.
struct Variant {
    std::vector<ConstraintRow> rows;
    std::vector<Passage> selected_passages, semantic_observations;
    std::int64_t score = 0;
    std::string family;
    std::vector<std::int64_t> switches;
    std::vector<BranchChoice> branch_choices;
    std::string branch_key;
};

// The constructor's inputs.
struct VariantInputs {
    Route route;
    VariantProfile profile;
    std::vector<Box> solids;  // the collision scene's
    std::int64_t through = 0;  // the modeled prefix of ticks and its solids
    std::vector<std::int64_t> solid_indices;
    Envelopes envelopes;
    std::vector<ContactCheck> checks;
    std::vector<WalkOff> walk_offs;
    Nullable<std::vector<std::array<Num, 2>>> reference;  // the reference solve's horizontal positions
    std::optional<std::vector<std::string>> owners;  // each solid's block, else "solid:<index>"
    std::optional<Objective> objective;
    std::optional<std::vector<std::pair<std::int64_t, std::vector<std::int64_t>>>> segment_solids;  // sorted by begin
    std::int64_t settled = 0;
    // Raises to interrupt (cancel event, budget, deadline): ConstraintVariants.check.
    std::function<void()> check;
    // Tests only, unset in production: sees each prepared item next() passes to option(), before the call.
    std::function<void(const VariantItem& item)> observe_option;
};

class ConstraintVariants {
public:
    struct State;

    // `obstacles`: null enumerates every cluster (screens refine with the disk relaxation); a list is conflict-driven.
    // `saved` resumes a saved frontier (its obstacles replace `obstacles`) and must match this context.
    ConstraintVariants(VariantInputs inputs, std::optional<Obstacles> obstacles, std::unique_ptr<State> saved);
    ~ConstraintVariants();

    // The next variant, or nullopt once exhausted. A check that throws leaves the state resumable.
    std::optional<Variant> next();
    const State& state() const;
    bool conflict_driven() const { return obstacles_.has_value(); }
    bool exhausted() const;  // the state's exhausted flag
    const std::optional<Obstacles>& obstacles() const { return obstacles_; }
    // [stretch begin, solid] for a solve that hit `solid` on movement `tick` (< through): a stretch's encounter
    // sweeps its movements begin..end-1, so a movement into a landing belongs to the stretch before it.
    std::array<std::int64_t, 2> obstacle_key(std::int64_t solid, std::int64_t tick) const;
    std::unique_ptr<ConstraintVariants> with_obstacles(Obstacles obstacles) const;
    std::size_t item_count() const;
    // Hooks constraints/encounters uses on its owner.
    void check() const;
    void metric(const std::string& name, std::int64_t count = 1);
    Num coordinate(ConstraintMode mode, std::int64_t tick, const Envelopes& envelopes) const;
    ConstraintRow face_row(const SideBound& face, std::int64_t t) const;
    std::string effective_key(const std::vector<ConstraintRow>& rows) const;
    const SceneGeometry& geometry() const { return *geometry_; }
    const VariantProfile& profile() const { return inputs_.profile; }
    State& mutable_state() { return *state_; }
    const Envelopes& envelopes() const { return inputs_.envelopes; }  // ConstraintVariants.envelopes, for the C++ tests
    const VariantInputs& inputs() const { return inputs_; }       // the constructor's inputs, for the C++ tests
    // ConstraintVariants.analyze(rows); public for the C++ tests
    std::shared_ptr<const ConditionedEnvelopes> analyze(const std::vector<ConstraintRow>& rows);
    VariantItem prepare_item(VariantItem item);  // ConstraintVariants.prepare_item(item); public for the C++ tests
    // ConstraintVariants.option(item, cursor); public for the C++ tests
    std::optional<VariantOption> option(const VariantItem& item, VariantCursor& cursor);

private:
    void excluded(const std::vector<ConstraintRow>& rows, const ReachVerdict& proof, const std::int64_t* item = nullptr,
                  const VariantOption* option = nullptr);
    void choose_item(VariantNode& node);
    std::optional<BranchChoice> branch_choice(const VariantItem& item, const VariantOption& option,
                                              const std::optional<std::vector<SideKey>>& sides) const;
    std::optional<Variant> next_variant();

    VariantInputs inputs_;
    std::optional<Obstacles> obstacles_;
    std::int64_t through_ = 0;
    std::string context_;
    std::shared_ptr<const SceneGeometry> geometry_;
    std::unique_ptr<State> state_;
    std::vector<std::pair<std::string, std::shared_ptr<const ConditionedEnvelopes>>> analysis_cache_;  // FIFO, 128
    // FIFO, 256; key: effective key + index
    std::vector<std::pair<std::string, std::shared_ptr<const VariantItem>>> preparation_cache_;
    // The expanded node's conditioned envelopes during next().
    std::shared_ptr<const ConditionedEnvelopes> active_analysis_;
};

// The landing stretches [begin, end) up to `through`: cut where the profile lands or steps.
std::vector<std::pair<std::int64_t, std::int64_t>> landing_segments(const VariantProfile& profile,
                                                                     std::int64_t through);

// `through` when the prefix ends grounded, else the start of its last (airborne) stretch.
std::int64_t settled_through(const VariantProfile& profile, std::int64_t through);

// The key of the interaction context of `envelopes`: interaction proofs on the same envelopes share it.
std::string interaction_context_key(const Envelopes& envelopes);
// The key of a gate analysis of `model` with the vertical positions `y`; nullptr scope is unscoped.
std::string interaction_context_key(const Model& model, const std::vector<Num>& y, const SolveScope* scope);

}  // namespace pkc
