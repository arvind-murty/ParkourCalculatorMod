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

#include "pkc/envelopes.hpp"
#include "pkc/numerics/disk.hpp"
#include "pkc/numerics/result.hpp"
#include "pkc/movement/airtimes.hpp"
#include "pkc/movement/contact_combinations.hpp"
#include "pkc/movement/generation.hpp"
#include "pkc/ordered_map.hpp"
#include "pkc/program.hpp"
#include "pkc/scene/scene.hpp"
#include "pkc/screen.hpp"
#include "pkc/spatial/surfaces.hpp"
#include "pkc/value.hpp"

namespace pkc {

struct GatePrepared {  // a preparation and the keys the gate derived from it
    std::shared_ptr<const Program> program;
    Preparation result;
    std::string key;
};

// The gate's metrics: named counts.
struct GateMetrics {
    OrderedMap<std::int64_t> counts;
};

// An option the gate excluded while generating movement: who asked and in what role, the frame, the excluded
// rectangle at an input and the proof.
struct GateExclusion {
    std::string owner, role;
    std::optional<std::int64_t> frame;
    Region horizontal{};
    std::int64_t input = 0;
    ReachVerdict proof;
};

class InteractionGate {
public:
    explicit InteractionGate(Scene scene);

    const Scene& scene() const { return scene_; }
    const SceneGeometry& geometry() const { return geometry_; }
    const std::vector<const Face*>& top_faces() const { return geometry_.contact_faces(1, 1); }
    // The airtime table from `launch` (movement/airtimes.hpp), built once per launch; empty for none.
    const std::vector<LaunchJump>& airtimes(const std::optional<Launch>& launch);

    // The preparation and analysis for the default scene; nullptr when the vertical schedule is infeasible.
    std::shared_ptr<const GatePrepared> prepared(const std::shared_ptr<const Program>& program,
                                                 bool require_complete = false);
    // A preparation's per-tick coefficients (coefficient_compiler, else compile_coefficients), cached by request: the
    // ones its analysis models with, without building that analysis or its reach envelopes.
    std::shared_ptr<const Coefficients> coefficients(const Route& route, const Plan& plan);
    std::shared_ptr<const GateAnalysis> analysis(const std::shared_ptr<const Program>& program);
    // The analysis with the preparation it models, both null when the vertical schedule is infeasible. The screen and
    // the program's node and leg solves share it: a leg's goal face and terminal check leave the model unchanged.
    std::pair<std::shared_ptr<const GatePrepared>, std::shared_ptr<const GateAnalysis>> analyzed(
        const std::shared_ptr<const Program>& program);
    std::optional<ProgramProof> required(const std::shared_ptr<const Program>& program);
    // The approach envelopes holding approach state `state` (the question's last: a motion phase of input t needs t + 1).
    // A state past the horizon, the approach's last state, or an approach that can't be built, is an error.
    std::shared_ptr<const Envelopes> approach(const GenerationContext& context, std::int64_t state, bool jumping);
    // The analysis whose envelopes approach() returns.
    std::shared_ptr<const GateAnalysis> approach_analysis(const GenerationContext& context, std::int64_t state,
                                                          bool jumping);
    // One verdict per box of `bounds` at `tick`.
    std::vector<ReachVerdict> query_many(const GenerationContext& context, const std::vector<Box>& bounds,
                                         std::int64_t tick, const GateLabel& label, bool jumping,
                                         const std::vector<MovementPhase>& phases);

    // Whether a built move's rows can all hold on one path: false, with the exclusion logged, when held_contradiction
    // finds two of their states out of each other's reach, from the approach's reach at the context's end with the
    // move's own push and friction (only its ticks compiled, continuing the approach's compile).
    bool rows_together(const GenerationContext& context, const MovementChoice& choice, bool jumping,
                       const GateLabel& label);

    // The program's rejection proof, if any. A null objective is the scene's.
    std::optional<ProgramProof> check_program(const std::shared_ptr<const Program>& program,
                                              const std::optional<Objective>& objective);
    // The disk screen's verdict (numerics/disk.hpp), or nullopt outside its class.
    std::optional<DiskScreen> relaxation(const std::shared_ptr<const Program>& program, const GateAnalysis& analysis,
                                         const Objective& objective);

    // The ways a no-jump run-off can leave its launch face by toward a landing (its rectangle, player space), each as its
    // rows at the context's end state: walk_off_faces' options; nullopt without a launch face. None logs the exclusion,
    // its region the reach at that state.
    std::optional<std::vector<std::vector<ConstraintRow>>> walk_off(const GenerationContext& context,
                                                                    const Region& landing, const GateLabel& label);

    // The relaxed dispatch's decided answers of a kind ('confirmation', 'frameEnd'), kept in this cache under (kind,
    // fingerprint): a read neither counts nor refreshes, and an insert is trimmed by the next cached lookup.
    const NumericalResult* answer(const std::string& kind, const std::string& fingerprint) const;
    void remember_answer(const std::string& kind, const std::string& fingerprint, const NumericalResult& result);
    void count(const std::string& metric, std::int64_t by = 1);
    const GateMetrics& metrics() const { return metrics_; }
    std::int64_t checked = 0;
    std::vector<GateExclusion> exclusions;
    // Test seam: builds an approach's choice in place of the normal event choice from the context's state; empty
    // calls event_choice.
    std::function<std::optional<MovementChoice>(const GenerationContext& context, std::int64_t inputs, bool jumping)>
        approach_choice;
    // Test seam: given a query_many or walk_off call's label and jumping flag, a verdict answers every box of it in
    // place of the real check (for walk_off: ruled out, no way; else no launch face); empty, or nullopt, runs the
    // real check.
    std::function<std::optional<ReachVerdict>(const GateLabel& label, bool jumping)> answer_query;
    // Test seam: compiles a preparation's coefficient request in place of compile_coefficients; empty calls
    // compile_coefficients.
    std::function<Coefficients(const CoefficientRequest& request)> coefficient_compiler;

private:
    template <class T>
    std::shared_ptr<const T> cached(const std::string& key, const std::string& kind,
                                    const std::function<std::shared_ptr<const T>()>& build);
    template <class T>
    const T& remember(const std::string& key, const std::function<T()>& build);

    Scene scene_;
    std::string scene_digest_;  // the scene's digest without movementSearch, for preparation keys
    const SceneGeometry& geometry_;  // the scene's face table, owned by scene_
    GateMetrics metrics_;
    // Least recently used first, at most 512 entries of every kind together.
    std::list<std::pair<std::string, std::any>> cache_;
    std::unordered_map<std::string, std::list<std::pair<std::string, std::any>>::iterator> index_;
    // approaches and horizons: insertion order, at most 512 (a hit does not refresh).
    std::list<std::pair<std::string, std::any>> approaches_;
    std::unordered_map<std::string, std::list<std::pair<std::string, std::any>>::iterator> approach_index_;
    // One airtime table per launch (top, feet height, supported): a scene's few tops, never evicted.
    std::map<Launch, std::vector<LaunchJump>> airtimes_;
};

// The gate functions generators call with a context. A null gate means no screen, no exclusion logged and the
// context's scene.
// The contact tops in the launch face's table of `kind`, in table order; every contact top without a launch face.
std::vector<const Face*> candidate_faces(const GenerationContext& context, FaceTableKind kind);
// The landing set an approach from the decision reads: a grounded decision's no-jump approach walks off the launch
// face; a jump, or an airborne decision's continuing flight, reads the jump's.
FaceTableKind landing_kind(const GenerationContext& context, bool jumping);
bool candidate_option(const GenerationContext& context, const Face& option, FaceTableKind kind);
std::vector<bool> bounds_allowed_many(const GenerationContext& context, const std::vector<Box>& bounds,
                                      std::int64_t tick, const GateLabel& label, bool jumping,
                                      const std::vector<MovementPhase>& phases);
// The decision's approach reach at state `tick` (after the program's end); none without a gate or a known reach.
std::optional<SpaceBox> approach_state(const GenerationContext& context, std::int64_t tick, bool jumping);
// The part of a player-centre region within the decision's approach reach at `tick`; the whole region without a
// known reach, none when it is out of reach. heuristics/backward.hpp measures this part.
std::optional<Region> reachable_part(const GenerationContext& context, const Region& region, std::int64_t tick,
                                     bool jumping);
// The gate's walk_off; nullopt without a gate.
std::optional<std::vector<std::vector<ConstraintRow>>> walk_off_sides(const GenerationContext& context,
                                                                      const Region& landing, const GateLabel& label);

}  // namespace pkc
