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

#include "pkc/envelopes.hpp"
#include "pkc/reachability/screen.hpp"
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

// The constructor's inputs.
struct VariantInputs {
    Value route, profile, geometry, scope;  // geometry: the collision scene
    Envelopes envelopes;
    Array checks, walk_offs;
    Value reference, owners, objective;                       // each may be null
    std::optional<std::vector<std::pair<std::int64_t, std::vector<std::int64_t>>>> segment_solids;  // sorted by begin
    std::int64_t settled = 0;
    // Raises to interrupt (cancel event, budget, deadline): ConstraintVariants.check.
    std::function<void()> check;
    // Tests only, unset in production: sees each prepared item next() passes to option(), before the call.
    std::function<void(const VariantItem& item)> observe_option;
};

class ConstraintVariants {
public:
    // `obstacles`: null enumerates every cluster (screens refine with the disk relaxation); a list is conflict-driven.
    // `state` resumes a saved frontier and must match this context.
    ConstraintVariants(VariantInputs inputs, std::optional<Obstacles> obstacles, const Value& state);
    ~ConstraintVariants();

    // The next variant, or nullopt once exhausted. A check that throws leaves the state resumable.
    std::optional<Value> next();
    Value state() const;
    bool conflict_driven() const { return obstacles_.has_value(); }
    bool exhausted() const;  // the state's exhausted flag
    const std::optional<Obstacles>& obstacles() const { return obstacles_; }
    // [stretch begin, solid] for a solve that hit `solid` on movement `tick` (< through): a stretch's encounter
    // sweeps its movements begin..end-1, so a movement into a landing belongs to the stretch before it.
    std::array<std::int64_t, 2> obstacle_key(std::int64_t solid, std::int64_t tick) const;
    std::unique_ptr<ConstraintVariants> with_obstacles(Obstacles obstacles) const;
    std::size_t item_count() const;

    struct State;
    // Hooks constraints/encounters uses on its owner.
    void check() const;
    void metric(const std::string& name, std::int64_t count = 1);
    Num coordinate(const std::string& axis, std::int64_t tick, const Envelopes& envelopes) const;
    ConstraintRow face_row(const SideBound& face, std::int64_t t) const;
    std::string effective_key(const std::vector<ConstraintRow>& rows) const;
    const SceneGeometry& geometry() const { return *geometry_; }
    const Object& profile() const;
    State& mutable_state() { return *state_; }
    const Envelopes& envelopes() const { return inputs_.envelopes; }  // ConstraintVariants.envelopes, for the C++ tests
    const VariantInputs& inputs() const { return inputs_; }       // the constructor's inputs, for the C++ tests
    // ConstraintVariants.analyze(rows); public for the C++ tests
    std::shared_ptr<const ConditionedEnvelopes> analyze(const std::vector<ConstraintRow>& rows);
    VariantItem prepare_item(VariantItem item);  // ConstraintVariants.prepare_item(item); public for the C++ tests
    // ConstraintVariants.option(item, cursor); public for the C++ tests
    std::optional<VariantOption> option(const VariantItem& item, VariantCursor& cursor);

private:
    void excluded(const std::vector<ConstraintRow>& rows, const Value& proof, const std::int64_t* item = nullptr,
                  const VariantOption* option = nullptr);
    void choose_item(VariantNode& node);
    Value branch_choice(const VariantItem& item, const VariantOption& option, const Object& choice) const;
    std::optional<Value> next_variant();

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

std::vector<std::pair<std::int64_t, std::int64_t>> landing_segments(const Object& profile, std::int64_t through);

std::int64_t settled_through(const Object& profile, std::int64_t through);

// The key of an interaction context.
std::string interaction_context_key(const Value& context);

}  // namespace pkc
