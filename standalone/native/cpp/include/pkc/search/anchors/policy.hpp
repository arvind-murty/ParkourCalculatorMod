// The anchor policy's program readers. An AnchorScene reads a program's visits on one scene's face table.
#pragma once

#include <array>
#include <cstdint>
#include <map>
#include <optional>
#include <set>
#include <string>
#include <utility>
#include <variant>
#include <vector>

#include "pkc/heuristics/backward.hpp"
#include "pkc/movement/contact_combinations.hpp"
#include "pkc/movement/generation.hpp"
#include "pkc/ordered_map.hpp"
#include "pkc/program.hpp"
#include "pkc/scene/scene.hpp"
#include "pkc/search/bounds/remaining.hpp"
#include "pkc/search/comparison.hpp"
#include "pkc/search/goals.hpp"
#include "pkc/search/ordered_route.hpp"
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
    std::optional<AnchorFilterReason> reason;
    VisitState visits;
    std::int64_t reached = 0;
    std::vector<std::int64_t> ticks;
};

enum class TransferStructureReason {
    intermediate_support_between_anchors,
    jump_after_target_arrival,
    missing_transfer_jump,
    multiple_transfer_impulses,
    return_after_target_arrival,
    stepping_during_hard_transfer
};

// The jumps of a hard transfer between two anchors: valid when one transfer jump leaves the source and reaches the
// target without stepping, intermediate support or a later return or jump; `reason` names what broke it.
struct TransferStructure {
    std::int64_t version = kHardJumpPolicyVersion;
    bool valid = false;
    std::optional<TransferStructureReason> reason;
    std::string source, target;  // owner faces
    std::int64_t span_start = 0, preparation_through = 0;
    std::vector<std::int64_t> preparation_jumps, transfer_jumps;
    std::optional<std::int64_t> arrival;
    std::vector<std::int64_t> transfer_stepping_inputs;
    TransferAssumption assumption = TransferAssumption::hard_transfer_without_stepping;
};

// The turn a guide must make at an anchor to be a turnaround, and the margin a route takes inside it.
struct TurnaroundSettings {
    double degrees{110.}, spatial_margin{.3};
};

// The anchor search's policy (anchor_settings): the anchors it must visit in order, its turnaround settings and how
// many decision levels pass between decision solves.
struct AnchorPolicy {
    std::int64_t version = 1;
    std::vector<std::string> anchors;
    TurnaroundSettings turnaround;
    BackwardRules backward_rules{RuleMode::on, RuleMode::off, .01, std::nullopt};  // anchor_settings' default
    std::int64_t solve_every_decision_levels = 1;
    std::string feasibility_policy = "numerical_oracle";
    bool observability = true;
};

using GuidePoint = std::array<double, 3>;  // x, y, z

// A sharp turn of the guide at an anchor: a route through span S..E is inside the turn once
// normal . (x, z) - offset + margin >= 0, and then heads on to N.
struct GuideTurn {
    std::int64_t version = 1, index = 0;
    std::string anchor;
    GuidePoint s{}, e{}, n{};
    double angle_degrees{};
    std::array<double, 2> normal{};
    double offset{}, margin{};
    std::string units = "blocks";
    std::vector<std::array<double, 2>> footprint;
    std::array<std::int64_t, 2> spans{};
    std::string id;  // "turn:" and the digest of the other fields
};

// Guide pairs `first` through `last` searched as one frame: the landings reachable from the first pair's target
// through touching faces, and the anchors from that target to the first later anchor face that is a landing.
struct EncounterGroup {
    std::int64_t first = 0, last = 0;
    std::vector<std::string> anchors, members, landings;
};

// A request's caps on the programs the search admits; an absent cap admits any program.
struct SearchCaps {
    std::optional<double> max_jumps, max_total_run_ticks, max_run_ticks_per_jump;
    // The inputs the first grounded jump may launch on; a program with no jump yet may run through the latest.
    std::optional<std::vector<std::int64_t>> initial_jump_inputs;
};

enum class CoverPhase { pre_or_post, pre, post };

// The guide over the start, the anchors and the task: each one's landing set, landing point and landing cover (its
// top face's cover, player space), and the sharp turns between them.
struct GuidePlan {
    std::int64_t version = 3;
    std::vector<std::string> anchors;
    // Each guide's set: the goal's far edge along the objective, then each anchor's cover part nearest the next set
    // (an edge, or a point once one collapses); the start's point.
    std::vector<std::vector<NumBox>> sets;
    // The sets' chain from the goal edge's midpoint (each point nearest the next), which turn boundaries and reports
    // read.
    std::vector<GuidePoint> points;
    OrderedMap<std::vector<NumBox>> covers;
    CoverPhase cover_phase = CoverPhase::pre_or_post;
    std::vector<GuideTurn> turns;
    std::string id;               // "guides:" and the digest of the fields above
    std::optional<std::vector<EncounterGroup>> groups;  // the anchors' encounter groups, once grouped
};

// Where a program ends, as a guide set (AnchorScene::end_set): its boxes, and the state and face they were read at
// (no face for the start's point). No boxes when the program's reach leaves none: it can't end there.
struct EndSet {
    std::vector<NumBox> boxes;
    std::int64_t state = 0;
    std::optional<std::string> face;
};

// A program's objective, or the end set its reach leaves empty (the screen excludes it: guide_set_unreachable).
using ProgramAim = std::variant<Objective, EndSet>;

// A point's signed distance to one turn's boundary, before and after the turn's margin.
struct TurnDistance {
    std::string boundary;
    double raw_distance{}, shifted_distance{};
    bool inside = false;
};

// Where a decision point lies against the guide's turns of its span.
struct GuideClassification {
    std::int64_t version = 1;
    std::string guide;
    std::int64_t span = 0;
    std::vector<double> point;  // x, z
    bool is_turnaround = false;
    std::vector<TurnDistance> distances;
};

class AnchorScene {
public:
    explicit AnchorScene(Scene scene);

    std::vector<Visit> visits(const Program& program) const;
    std::optional<Visit> launch(const Program& program, std::optional<std::int64_t> begin = std::nullopt,
                                std::optional<std::int64_t> end = std::nullopt) const;
    // launch(program) as the flight's launch: the visited top at its plane, or the pretend face a retained-height case
    // (blip-up, corner blip, corner blip-up) left as its last visit (retained_launch).
    std::optional<Launch> launch_of(const Program& program) const;
    // What the program's next input leaves from: its terminal support at its last height, or the pretend face it ends
    // on (its retained-height case's grounded state is its last); none otherwise.
    std::optional<Launch> takeoff_launch(const Program& program) const;
    std::vector<Visit> feet_touches(const Program& program) const;
    VisitState visit_state(const Program& program) const;
    // Audit program visits against expected anchors and optional reached index.
    Audit audit(const Program& program, const std::vector<std::string>& anchors,
                std::optional<std::int64_t> reached = std::nullopt) const;
    std::string next_anchor(const Program& program, const std::vector<std::string>& anchors,
                            const std::string& task) const;
    // The transfer structure of `program` from `start` between the `source` and `target` anchors.
    TransferStructure transfer_structure(const Program& program, std::int64_t start, const std::string& source,
                                         const std::string& target, bool complete, bool until_arrival) const;
    // Where the program ends, as a guide set toward `target`: when it ends airborne after a ceiling contact or a grind,
    // the later one's set; else its last visit's: a landing contact's set, or a stepping case's face set (the higher
    // top, or a corner case's lower face), or the start's guide set (the exact start point); a terminal support on
    // another face gives that face's cover part nearest `target` at the program's end. A case's face set is a
    // landing's rule on every row at its tick. Every face set is clipped to `reach` at its state, and empty when
    // nothing is left. `route` is the gate's preparation of the program (its validated contact events) and `reach`
    // its envelopes, or null.
    EndSet end_set(const Program& program, const GuidePlan& guides, const Route& route, const Envelopes* reach,
                   const std::vector<NumBox>& target) const;
    // The objective toward the next required anchor, from the program's end set: placed toward that anchor's guide
    // set, then toward the one after it when the end set's point nearest the program's decision point is inside the
    // anchor's turn. It aims along a nearest pair of the two sets (across lined-up edges, along their normal). A
    // zero-length aim aims onward from the target (onward_objective); none left keeps the scene objective. Away from
    // the goal (every anchor reached, standing on the goal face) it also scores one free tick past the end (coast 1).
    // An end set the reach leaves empty is returned instead of an objective.
    ProgramAim program_objective(const Program& program, const GuidePlan& guides,
                                 const std::vector<std::string>& anchors, const Route& route,
                                 const Envelopes* reach) const;
    // The faster take-offs' targets `child` reaches past `base`; a slab boost or corner cancel on no face has no name.
    std::set<EntryKey> advantageous_targets(
        const Program& base, const Program& child, const std::string& next_owner) const;

private:
    // Where a visit came from: a landing contact event (its index in the profile's contact events), or a case event
    // (its index in the profile's case events) and whether the visit is its landing on the lower face rather than its
    // higher top. Neither for the start and the terminal support.
    struct VisitSource {
        std::optional<std::size_t> contact, step;
        bool landing = false;
    };
    // visits() with each visit's source.
    std::vector<std::pair<Visit, VisitSource>> sourced_visits(const Program& program) const;

    Scene scene_;
    const SceneGeometry& geometry_;  // the scene's face table, owned by scene_
};

// The anchor guides' point classification and decision and onward objectives.
// `point` keeps its numbers' kinds in the label.
GuideClassification classify(const GuidePlan& guides, std::int64_t span, const std::vector<double>& point);
GuideClassification classify(const GuidePlan& guides, std::int64_t span, double x, double z);
// The guide index a decision at `point` aims at (the next unreached one, past a turn it is inside), or none.
std::optional<std::int64_t> decision_index(const GuidePlan& guides, std::int64_t reached, const GuidePoint& point);
// The point of the guide set at decision_index nearest `point`, or none.
std::optional<GuidePoint> decision_target(const GuidePlan& guides, std::int64_t reached, const GuidePoint& point);
// The direction from guide span + 1's set to the next one's, along a nearest pair (from the set's point nearest its
// guide point, so one direction per stage).
Objective onward_objective(const GuidePlan& guides, std::int64_t span, const Objective& fallback);
// A route contact event's rectangles [x0, z0, x1, z1] as its region rows bind them at contact_region_offset, one per
// rectangle (the rows themselves bound only their union's bounding box).
std::vector<Region> contact_regions(const ContactEvent& event);
// A stepping case's rectangles on `face` at `state`: an open region choice's there, one per rectangle, each within the
// region its `rows` (after_rows or landing_rows) bound and dropped when nothing is left, else that region. A committed
// rectangle's rows are kept under the same name, so they narrow `rows` to it. Empty when every rectangle is cut away.
std::vector<Region> case_regions(const Profile& profile, const std::vector<ConstraintRow>& rows, std::int64_t state,
                                 const std::string& face);
// A route contact event's guide set: the part of its region nearest `next`, each of its rectangles first clipped to
// `reach` at the contact's region state (contact_region_offset); empty when the clip leaves none, and an error when
// that state is past `reach`. Only X and Z are bounded, so a wall's normal axis and the height follow `next`.
std::vector<NumBox> contact_set(const ContactEvent& event, const std::vector<NumBox>& next, const Envelopes* reach);
// The contact set's point nearest `next`, toward a point, over the whole region (the frame guide points have no
// program, so no reach).
GuidePoint contact_point(const ContactEvent& event, const GuidePoint& next);

// The guide plan over the start face, the anchors and the task's goal face.
GuidePlan build_guides(const Scene& scene, const FaceGoal& task, const AnchorPolicy& policy);

// The anchor policy `value` declares for `scene`; an invalid policy throws std::invalid_argument.
AnchorPolicy anchor_settings(const Value& value, const Scene& scene);
// The anchor policy's settings that affect search semantics.
Value semantic_settings(const AnchorPolicy& policy);  // as an identity key

// The decision policy a node's identity and its frontier's generation context hash: the anchor policy, and the
// stage's span, guide plan and score context.
struct DecisionPolicy {
    AnchorPolicy anchor;
    std::int64_t span = 0;
    std::string guide, score;
};
// The decision policy as the JSON its identities hash; null without one.
Value decision_policy_key(const std::optional<DecisionPolicy>& policy);
// The request's maxJumps, maxTotalRunTicks and maxRunTicksPerJump.
SearchCaps search_caps(const Object& request);
// Why a program breaks the caps: accepted_program (the jump or run caps) or initial_jump_inputs, else none.
std::optional<ExclusionReason> caps_refusal(const SearchCaps& caps, const Program& program);
bool within_caps(const SearchCaps& caps, const Program& program);
// The encounter groups of the named faces (the start, the anchors and the goal), over the scene's faces and their
// reachability tables.
std::vector<EncounterGroup> encounter_groups(const std::vector<std::string>& names, const SceneGeometry& geometry);

}  // namespace pkc
