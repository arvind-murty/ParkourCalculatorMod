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

#include "pkc/spatial/surfaces.hpp"
#include "pkc/value.hpp"

namespace pkc {

struct VariantCursor;
struct VariantNode;

inline constexpr std::int64_t kGenerationPolicy = 24;  // the variants' generation policy version
inline constexpr std::int64_t kVariantStateVersion = 12;  // the variant state format version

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

// The constructor's inputs.
struct VariantInputs {
    Value route, profile, geometry, envelopes, scope;  // geometry: the collision scene
    Array checks, walk_offs;
    Value owners;  // each solid's block id, in solid order: names the face table
    Value reference, objective;  // each may be null
    // The anchor guide point [x, y, z] the solve heads for, or null: decides stay back vs go past for each hit face.
    Value guide_point;
    bool refine = false;  // screens refine with the disk relaxation (a finalization collision repair)
    Array fixed;  // the rows chosen on a repair node's path: every variant builds on them
    std::int64_t settled = 0;
    // Raises to interrupt (cancel event, budget, deadline): ConstraintVariants.check.
    std::function<void()> check;
    // Tests only, unset in production: sees each prepared item next() passes to option(), before the call.
    std::function<void(const Value& item)> observe_option;
};

class ConstraintVariants {
public:
    // `obstacles`: the hit faces to avoid, one item each (a repair node avoids the one face its branch hit).
    // `state` resumes a saved frontier and must match this context.
    ConstraintVariants(VariantInputs inputs, Obstacles obstacles, const Value& state);
    ~ConstraintVariants();

    // The next variant, or nullopt once exhausted. A check that throws leaves the state resumable.
    std::optional<Value> next();
    Value state() const;
    bool exhausted() const;  // the state's exhausted flag
    const Obstacles& obstacles() const { return obstacles_; }
    // pkc::obstacle_key on this solve
    Obstacle obstacle_key(const std::string& face, std::int64_t tick, const std::array<double, 3>& position) const;
    // The repair node avoiding `hit` on top of the path's `fixed` rows; `state` resumes a saved one.
    std::unique_ptr<ConstraintVariants> child(const Obstacle& hit, Array fixed, const Value& state) const;
    std::size_t item_count() const;

    struct State;
    // Hooks constraints/encounters uses on its owner.
    void check() const;
    void metric(const std::string& name, std::int64_t count = 1);
    Num coordinate(const std::string& axis, std::int64_t tick, const Value& envelopes) const;
    // The row holding state t beyond a side's bound, named by the hit face it avoids.
    Value face_row(const Object& bound, std::int64_t t, const std::string& face) const;
    std::string effective_key(const Array& rows) const;
    const SceneGeometry& geometry() const { return *geometry_; }
    const Object& profile() const;
    std::int64_t through() const { return through_; }  // the generator's horizon: ticks before it
    State& mutable_state() { return *state_; }
    const Value& envelopes() const { return inputs_.envelopes; }  // ConstraintVariants.envelopes, for the C++ tests
    const VariantInputs& inputs() const { return inputs_; }       // the constructor's inputs, for the C++ tests
    Value analyze(const Array& rows);  // ConstraintVariants.analyze(rows); public for the C++ tests
    Value prepare_item(Value item);    // ConstraintVariants.prepare_item(item); public for the C++ tests
    // ConstraintVariants.option(item, cursor); public for the C++ tests
    std::optional<Value> option(const Value& item, VariantCursor& cursor);

private:
    void excluded(const Array& rows, const Value& proof, const Value* item = nullptr, const Value* option = nullptr);
    void choose_item(VariantNode& node);
    Value branch_choice(const Object& item, const Object& option, const Object& choice) const;
    std::optional<Value> next_variant();

    VariantInputs inputs_;
    Obstacles obstacles_;
    std::int64_t through_ = 0;
    std::string context_;
    std::shared_ptr<const SceneGeometry> geometry_;
    std::unique_ptr<State> state_;
    std::vector<std::pair<std::string, Value>> analysis_cache_;     // FIFO, 128
    std::vector<std::pair<std::string, Value>> preparation_cache_;  // FIFO, 256; key: effective key + index
    std::optional<Value> active_envelopes_;  // the expanded node's conditioned envelopes during next()
};

std::vector<std::pair<std::int64_t, std::int64_t>> landing_segments(const Object& profile, std::int64_t through);

std::int64_t settled_through(const Object& profile, std::int64_t through);

// The obstacle for a solve that hit `face` at `position` on movement `tick` (< through): a stretch's encounter sweeps
// its movements begin..end-1, so a movement into a landing belongs to the stretch before it.
Obstacle obstacle_key(const Object& profile, std::int64_t through, const std::string& face, std::int64_t tick,
                      const std::array<double, 3>& position);

// The key of an interaction context.
std::string interaction_context_key(const Value& context);

}  // namespace pkc
