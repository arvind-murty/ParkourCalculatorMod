// The anchor policy's program readers. An AnchorScene holds the face names and
// owners derived from one scene.
#pragma once

#include <array>
#include <cstdint>
#include <map>
#include <optional>
#include <set>
#include <string>
#include <utility>
#include <vector>

#include "pkc/movement/contact_combinations.hpp"
#include "pkc/program.hpp"
#include "pkc/reachability/service.hpp"
#include "pkc/spatial/surfaces.hpp"
#include "pkc/value.hpp"

namespace pkc {

inline constexpr std::int64_t kHardJumpPolicyVersion = 5;  // the hard jump policy version
inline constexpr std::int64_t kSearchPolicyVersion = 23;   // semantic_settings' searchPolicyVersion

using Visit = std::pair<std::int64_t, std::string>;  // (tick, face name)

struct VisitState {
    std::optional<std::string> current;
    std::vector<std::string> departed;  // sorted
    bool valid = true;
};

struct Audit {
    std::optional<std::string> reason;
    VisitState visits;
    std::int64_t reached = 0;
    std::vector<std::int64_t> ticks;
};

class AnchorScene {
public:
    explicit AnchorScene(Value scene);

    std::vector<Visit> visits(const Program& program) const;
    std::optional<Visit> launch(const Program& program, std::optional<std::int64_t> begin = std::nullopt,
                                std::optional<std::int64_t> end = std::nullopt) const;
    std::vector<Visit> feet_touches(const Program& program) const;
    VisitState visit_state(const Program& program) const;
    // audit(scene, program, anchors, reached=reached)
    Audit audit(const Program& program, const std::vector<std::string>& anchors,
                std::optional<std::int64_t> reached = std::nullopt) const;
    std::string next_anchor(const Program& program, const std::vector<std::string>& anchors,
                            const std::string& task) const;
    // The transfer structure of `program` from `start` between the `source` and `target` anchors.
    Value transfer_structure(const Program& program, std::int64_t start, const std::string& source,
                             const std::string& target, bool complete, bool until_arrival) const;
    // within_caps(request, program): the request's maxJumps, maxTotalRunTicks and maxRunTicksPerJump.
    bool within_caps(const Object& request, const Program& program) const;
    // AnchorAdapter.decision_point(program) on the guide plan: [x, y, z].
    Value decision_point(const Program& program, const Value& guides) const;
    // AnchorAdapter.program_objective: decision_objective toward the next required anchor.
    Value program_objective(const Program& program, const Value& guides, const std::vector<std::string>& anchors) const;
    // The anchor guide point program_objective aims at, or null when it falls back to the scene objective.
    Value program_target(const Program& program, const Value& guides, const std::vector<std::string>& anchors) const;
    // advantageous_targets: (kind, name) keys; a slab boost or corner cancel on no face has no name.
    std::set<std::pair<std::string, std::optional<std::string>>> advantageous_targets(
        const Program& base, const Program& child, const std::string& next_owner) const;

private:
    Value scene_;
    SceneGeometry geometry_;  // with its face table
    std::map<std::vector<double>, std::string> box_owner_;     // box_owners: the last block on a box names it
};

// The anchor guides' point classification and decision and onward objectives.
// `point` keeps its numbers' kinds in the label.
Value classify(const Value& guides, std::int64_t span, const Value& point);
Value classify(const Value& guides, std::int64_t span, double x, double z);
// The guide point a decision at `point` aims at (the next unreached one, past a turn it is inside), or null.
Value decision_target(const Value& guides, std::int64_t reached, const Value& point);
Value decision_objective(const Value& guides, std::int64_t reached, const Value& point, const Value& fallback);
Value onward_objective(const Value& guides, std::int64_t span, const Value& fallback);

// A unit horizontal guide leg's heading and the moves ('X'|'Z', +1|-1)
// its direction class allows. Within kAxisLegDegrees of an axis: that axis, forward and both sideways; otherwise its
// quadrant's diagonal and its two forward axes.
inline constexpr double kAxisLegDegrees = 22.5;
using Move = std::pair<std::string, std::int64_t>;
struct LegClass {
    std::array<double, 2> heading;
    std::set<Move> allowed;
};
LegClass leg_class(double dx, double dz);

// The guide plan over the start, the anchors and the task.
Value build_guides(const Value& scene, const Value& task, const Value& policy);

// The anchor policy `value` declares for `scene`; an invalid policy throws std::invalid_argument.
Value anchor_settings(const Value& value, const Value& scene);
// The anchor policy's settings that affect search semantics.
Value semantic_settings(const Value& policy);
// The encounter groups of the named faces (the start, the anchors and the goal), over the faces of `gate`'s scene and
// their reachability tables.
Value encounter_groups(const std::vector<std::string>& names, InteractionGate& gate);

}  // namespace pkc
