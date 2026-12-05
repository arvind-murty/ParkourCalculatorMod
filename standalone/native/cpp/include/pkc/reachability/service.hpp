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
#include <variant>
#include <vector>

#include "pkc/numerics/disk.hpp"
#include "pkc/numerics/result.hpp"
#include "pkc/movement/contact_combinations.hpp"
#include "pkc/movement/generation.hpp"
#include "pkc/ordered_map.hpp"
#include "pkc/program.hpp"
#include "pkc/scene/scene.hpp"
#include "pkc/screen.hpp"
#include "pkc/spatial/surfaces.hpp"
#include "pkc/value.hpp"

namespace pkc {

enum class FaceTableKind { blocks, ceiling, landing, stepping };
enum class CandidateSolids { ceiling_solids, solids };

struct FaceTable {
    std::set<std::string> blocks, landing, stepping, ceiling;
    std::set<std::int64_t> solids, ceiling_solids;
    std::optional<std::int64_t> ticks;
    const std::set<std::string>& of(FaceTableKind kind) const;  // table[kind] for a block-name kind
};

struct GatePrepared {  // a preparation and the keys the gate derived from it
    std::shared_ptr<const Program> program;
    Preparation result;
    std::string key;
};

// The gate's metrics: named counts and the seconds spent building block tables, once any were built.
struct GateMetrics {
    OrderedMap<std::int64_t> counts;
    std::optional<double> block_table_seconds;
};

// A guide-leg proof on a side: the option enters against the decision's guide leg (entry_against_guide), or needs
// more travel than the margin behind the decision point (behind_decision_point, the travel it needs).
enum class GuideReason { behind_decision_point, entry_against_guide };
enum class GateExclusionReason { joint_prerequisites_unreachable };

// Names x+, x-, z+, z-, declared in their order: a guide check ties on the side.
enum class GuideSide { x_plus, x_minus, z_plus, z_minus };
GuideSide guide_side(Axis axis, std::int64_t sign);  // x or z

struct GuideProof {
    GuideReason reason = GuideReason::entry_against_guide;
    GuideSide side = GuideSide::x_plus;
    std::optional<double> need, margin;
};

// An option the gate excluded while generating movement: who asked and in what role, the frame, the excluded
// rectangle at an input and the proof. A sequence exclusion (joint_prerequisites_unreachable) instead carries the
// composed program's proof and the choice's cases.
struct GateExclusion {
    std::optional<std::string> owner, role;
    std::optional<GateExclusionReason> reason;
    std::optional<std::int64_t> frame;
    std::optional<Region> horizontal;
    std::int64_t input = 0;
    std::variant<ReachVerdict, GuideProof, ProgramProof> proof;
    std::optional<std::vector<CaseEvent>> cases;
};

class InteractionGate {
public:
    explicit InteractionGate(Scene scene);

    const Scene& scene() const { return scene_; }
    const SceneGeometry& geometry() const { return geometry_; }
    const std::vector<FaceOption>& top_faces() const { return top_faces_; }
    const SolidOwners& owners() const { return owners_; }

    const FaceTable& reachable_faces(const std::optional<std::string>& name);  // nullopt: a face of no owners
    // The preparation and analysis for the default scene; nullptr when the vertical schedule is infeasible.
    std::shared_ptr<const GatePrepared> prepared(const std::shared_ptr<const Program>& program,
                                                 bool require_complete = false);
    std::shared_ptr<const GateAnalysis> analysis(const std::shared_ptr<const Program>& program);
    // The analysis with the preparation it models, both null when the vertical schedule is infeasible.
    std::pair<std::shared_ptr<const GatePrepared>, std::shared_ptr<const GateAnalysis>> analyzed(
        const std::shared_ptr<const Program>& program);
    std::optional<ProgramProof> required(const std::shared_ptr<const Program>& program);
    // The analysis of a node solve's own route, keyed by its model and scope; nullptr scope is unscoped.
    std::shared_ptr<const GateAnalysis> analyze_model(const Route& route, const Plan& plan,
                                                      const VerticalCheck& vertical, const SolveScope* scope);
    // The approach envelopes at `tick`, or null when unknown.
    std::shared_ptr<const Envelopes> approach(const GenerationContext& context, std::int64_t tick, bool jumping);
    // One verdict per box of `bounds` at `tick`.
    std::vector<ReachVerdict> query_many(const GenerationContext& context, const std::vector<Box>& bounds,
                                         std::int64_t tick, const GateLabel& label, bool jumping,
                                         const std::vector<MovementPhase>& phases);

    // A rejection proof of the choice's shared named outcome, if any.
    std::optional<ProgramProof> sequence(const GenerationContext& context, const MovementChoice& choice);
    // The program's rejection proof, if any, and its run-off's launch-support face selection, if it has one; callers
    // append the selection to the program's walkOffs. A null objective is the scene's.
    std::pair<std::optional<ProgramProof>, std::optional<WalkOff>> check_program(
        const std::shared_ptr<const Program>& program, const std::optional<Objective>& objective);
    // The disk screen's verdict (numerics/disk.hpp), or nullopt outside its class.
    std::optional<DiskScreen> relaxation(const std::shared_ptr<const Program>& program, const GateAnalysis& analysis,
                                         const Objective& objective, const std::vector<ConstraintRow>& rows);

    // Whether a no-jump run-off can leave its launch support.
    bool walk_off(const GenerationContext& context, const std::vector<Box>& landing_boxes, const GateLabel& label);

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
    // place of the real check; empty, or nullopt, runs the real check.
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
    std::string scene_json_;  // canonical JSON of the scene without movementSearch, for preparation keys
    SceneGeometry geometry_;
    std::vector<FaceOption> top_faces_;
    SolidOwners owners_;
    GateMetrics metrics_;
    std::map<std::optional<std::string>, FaceTable> face_tables_;
    std::map<double, Trace> jump_traces_;
    // Least recently used first, at most 512 entries of every kind together.
    std::list<std::pair<std::string, std::any>> cache_;
    std::unordered_map<std::string, std::list<std::pair<std::string, std::any>>::iterator> index_;
    // approaches and horizons: insertion order, at most 512 (a hit does not refresh).
    std::list<std::pair<std::string, std::any>> approaches_;
    std::unordered_map<std::string, std::list<std::pair<std::string, std::any>>::iterator> approach_index_;
};

// The gate functions generators call with a context. A null gate means no screen, no exclusion logged and the
// context's scene.
std::vector<FaceOption> candidate_faces(const GenerationContext& context, FaceTableKind kind);
bool candidate_option(const GenerationContext& context, const FaceOption& option,
                      CandidateSolids kind = CandidateSolids::solids);
std::vector<bool> bounds_allowed_many(const GenerationContext& context, const std::vector<Box>& bounds,
                                      std::int64_t tick, const GateLabel& label, bool jumping,
                                      const std::vector<MovementPhase>& phases);
bool interaction_allowed(const GenerationContext& context, const Box& box, std::int64_t tick, const GateLabel& label,
                         bool jumping);
// behind_decision(context, region, tick, ...): whether reaching the reachable part of this player-centre region
// needs more than the margin of travel in a move the decision's guide leg disallows (O10).
bool behind_decision(const GenerationContext& context, const Region& region, std::int64_t tick, bool jumping,
                     const GateLabel& label);
bool entry_backward(const GenerationContext& context, Axis axis, std::int64_t sign, const Region& region,
                    const GateLabel& label);
bool walk_off_allowed(const GenerationContext& context, const std::vector<Box>& landing_boxes, const GateLabel& label);

}  // namespace pkc
