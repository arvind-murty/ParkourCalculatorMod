// The interaction gate: one session cache of preparations, coefficients and
// analyses, the generators' approach envelopes and queries, metrics and the
// exclusion log. It compiles coefficients from the coefficient tables.
#pragma once

#include <any>
#include <functional>
#include <cstdint>
#include <list>
#include <map>
#include <memory>
#include <optional>
#include <set>
#include <string>
#include <unordered_map>
#include <vector>

#include "pkc/movement/contact_combinations.hpp"
#include "pkc/movement/generation.hpp"
#include "pkc/program.hpp"
#include "pkc/screen.hpp"
#include "pkc/spatial/surfaces.hpp"
#include "pkc/value.hpp"

namespace pkc {

// The faces a jump from a launch face can meet, by kind ("reach", "landing", "stepping", "ceiling"): docs/design/
// OBSTACLE_RELEVANCE.md.
struct FaceTable {
    std::set<std::string> reach, landing, stepping, ceiling;
    const std::set<std::string>& of(const std::string& kind) const;
};

struct GatePrepared {  // a preparation and the keys the gate derived from it
    std::shared_ptr<const Program> program;
    Value result;  // {route, profiles, plan, vertical}
    std::string key;
};

class InteractionGate {
public:
    explicit InteractionGate(Value scene);

    const Value& scene() const { return scene_; }
    const SceneGeometry& geometry() const { return geometry_; }
    const std::vector<Face>& top_faces() const { return geometry_.contact_faces(1, 1); }

    // The table of a launch top face; nullopt (no launch) gives an empty table.
    const FaceTable& reachable_faces(const std::optional<std::string>& name);
    // The preparation and analysis for the default scene; nullptr when the vertical schedule is infeasible.
    std::shared_ptr<const GatePrepared> prepared(const std::shared_ptr<const Program>& program,
                                                 bool require_complete = false);
    std::shared_ptr<const GateAnalysis> analysis(const std::shared_ptr<const Program>& program);
    // The analysis with the preparation it models, both null when the vertical schedule is infeasible.
    std::pair<std::shared_ptr<const GatePrepared>, std::shared_ptr<const GateAnalysis>> analyzed(
        const std::shared_ptr<const Program>& program);
    Value required(const std::shared_ptr<const Program>& program);  // a proof or null
    // The analysis of a node solve's own route, keyed by its model's content, with the model in its envelopes.
    Value analyze_model(const Value& route, const Value& plan, const Value& vertical, const Value& scope);
    // The approach envelopes at `tick`, or null when unknown.
    Value approach(const GenerationContext& context, std::int64_t tick, bool jumping);
    // One proof (or null) per box of `bounds` at `tick`.
    Array query_many(const GenerationContext& context, const std::vector<Array>& bounds, std::int64_t tick,
                     const Object& label, bool jumping, const std::vector<std::string>& phases);

    // A rejection proof of the choice's shared named outcome, or null.
    Value sequence(const GenerationContext& context, const MovementChoice& choice);
    // (proof or null, the run-off's launch-support face selection or null); callers append the selection to the
    // program's walkOffs. A null objective is the scene's.
    std::pair<Value, Value> check_program(const std::shared_ptr<const Program>& program, const Value& objective);
    // The disk screen's verdict (numerics/disk.hpp), or null outside its class.
    Value relaxation(const std::shared_ptr<const Program>& program, const GateAnalysis& analysis,
                     const Value& objective, const Array& rows);

    // Whether a no-jump run-off can leave its launch face toward a landing (its regions, player space).
    bool walk_off(const GenerationContext& context, const Value& landing_regions, const Object& label);

    // The relaxed dispatch's decided answers of a kind ('confirmation', 'frameEnd'), kept in this cache under (kind,
    // fingerprint): a read neither counts nor refreshes, and an insert is trimmed by the next cached lookup.
    const Value* answer(const std::string& kind, const std::string& fingerprint) const;
    void remember_answer(const std::string& kind, const std::string& fingerprint, const Value& result);
    void count(const std::string& metric, std::int64_t by = 1);
    const Object& metrics() const { return metrics_; }
    std::int64_t checked = 0;
    Array exclusions;
    // Test seam: builds an approach's choice in place of the normal event choice from the context's state; empty
    // calls event_choice.
    std::function<std::optional<MovementChoice>(const GenerationContext& context, std::int64_t inputs, bool jumping)>
        approach_choice;
    // Test seam: given a query_many or walk_off call's label and jumping flag, a proof answers every box of it in place
    // of the real check; empty, or nullopt, runs the real check.
    std::function<std::optional<Value>(const Object& label, bool jumping)> answer_query;
    // Test seam: compiles a preparation's coefficients from its route and plan in place of
    // compile_coefficients(coefficient_request(...)); empty calls compile_coefficients.
    std::function<Value(const Value& route, const Value& plan)> coefficient_compiler;

private:
    template <class T>
    std::shared_ptr<const T> cached(const std::string& key, const std::string& kind,
                                    const std::function<std::shared_ptr<const T>()>& build);
    const Value& remember(const std::string& key, const std::function<Value()>& build);

    Value scene_;
    std::string scene_json_;  // canonical JSON of the scene without movementSearch, for preparation keys
    SceneGeometry geometry_;
    Object metrics_;
    std::map<std::optional<std::string>, FaceTable> face_tables_;
    std::map<double, Trace> jump_traces_;
    // Least recently used first, at most 512 entries of every kind together.
    std::list<std::pair<std::string, std::any>> cache_;
    std::unordered_map<std::string, std::list<std::pair<std::string, std::any>>::iterator> index_;
    // approaches: insertion order, at most 512 (a hit does not refresh).
    std::list<std::pair<std::string, Value>> approaches_;
    std::unordered_map<std::string, std::list<std::pair<std::string, Value>>::iterator> approach_index_;
};

// The gate functions generators call with a context. A null gate means no screen, no exclusion logged and the
// context's scene.
std::vector<Face> candidate_faces(const GenerationContext& context, const std::string& kind);
bool candidate_option(const GenerationContext& context, const Face& option, const std::string& kind);
std::vector<bool> bounds_allowed_many(const GenerationContext& context, const std::vector<Array>& bounds,
                                      std::int64_t tick, const Object& label, bool jumping,
                                      const std::vector<std::string>& phases);
// Whether the player can reach a top or underside face (any cover rectangle) at `tick`, in any move phase.
bool interaction_allowed(const GenerationContext& context, const Face& face, std::int64_t tick, const Object& label,
                         bool jumping);
// behind_decision(context, region, tick, ...): whether reaching the reachable part of this player-centre region
// needs more than the margin of travel in a move the decision's guide leg disallows (O10).
bool behind_decision(const GenerationContext& context, const Array& region, std::int64_t tick, bool jumping,
                     const Object& label);
bool entry_backward(const GenerationContext& context, const std::string& axis, std::int64_t sign, const Array& region,
                    const Object& label);
bool walk_off_allowed(const GenerationContext& context, const Value& landing_regions, const Object& label);

}  // namespace pkc
