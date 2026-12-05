// Routes and their schedules.
#pragma once

#include <array>
#include <cstdint>
#include <string>
#include <vector>

#include <optional>
#include <tuple>

#include "pkc/program.hpp"
#include "pkc/scene/scene.hpp"
#include "pkc/value.hpp"

namespace pkc {

struct Candidate;

// One support of a route: collision bounds or an explicit centre region, with derived footprints once a compiler
// has computed them.
struct RouteBlock {
    std::string id;
    std::optional<Region> bounds, center_bounds, standing_bounds;
    double top{};
    std::optional<Region> derived_footprint, derived_standing_footprint;
};

// The face a leg enters its target through, and the input offsets it stays outside it.
struct ContactEntry {
    Axis axis = Axis::x;
    std::int64_t direction = 0, outside_from = 0, outside_through = 0, enter = 0;
};

struct WalkOffExit {
    Axis axis = Axis::x;
    std::int64_t direction = 0;
};

enum class DerivationKind { selected_height_profiles };
// How a leg's profile was made (an input label; contact checks read stair and step).
enum class ProfileKind { ceiling, contacts, ladder, movement, ordinary, run_off, stair, step };

struct ProfileDerivation {
    DerivationKind kind = DerivationKind::selected_height_profiles;
    bool supplied_airtimes = false;
    std::string vertical_model;  // the vertical model's name
    bool solid_side_faces = false;
};

// One route leg's vertical profile: the movement program's profile, the blocks it runs between and its kind
// (compile_program sets all three).
struct LegProfile {
    Profile profile;
    std::optional<std::string> source_block, target_block;
    std::optional<ProfileKind> profile_kind;
};

// A selected ceiling on a leg: at input `offset` the player's head meets the underside `plane` of its member `boxes`,
// inside the tangent `regions`; `avoid_before` holds leg-relative rows before it.
struct CeilingEvent {
    std::int64_t leg = 0, offset = 0;
    double plane{};
    std::vector<Box> boxes;
    std::vector<Region> regions;
    std::optional<std::vector<ConstraintRow>> avoid_before;
};

enum class RouteKind { jump, movement, step, walk_off };

// A prepared route: one leg per airtime between consecutive blocks. Passages, wall hits and ladder events are
// deprecated: prepare_route refuses them, and schedule refuses a saved route that has any.
struct Route {
    std::int64_t version = 1;
    SceneInitial initial;
    std::vector<RouteBlock> blocks;
    InputPolicy inputs;
    Objective objective;
    std::vector<std::int64_t> airtimes;
    std::vector<RouteKind> kinds;
    std::vector<LandingPhase> landing_phases;
    std::vector<std::optional<ContactEntry>> contact_entries;
    std::vector<std::optional<WalkOffExit>> walk_off_exits;
    std::int64_t max_total_run_ticks = 0;
    std::vector<std::array<std::int64_t, 2>> run_bounds;
    std::vector<ConstraintRow> constraints;
    std::vector<LadderEvent> ladder_events;
    std::vector<CeilingEvent> ceiling_events;
    std::optional<std::vector<std::vector<MovementUnit>>> movement_units;  // per leg
    std::vector<ContactEvent> contact_events;
    std::optional<ProfileDerivation> profile_derivation;
    std::optional<bool> shared_movement;
    std::optional<std::vector<LegProfile>> vertical_profiles;
    std::optional<bool> terminal_support_required;
    std::optional<double> physics_threshold;
    std::optional<std::vector<double>> warm_yaw;
    std::optional<Objective> guide_objective;
};

// One leg of a plan: its run-up from `landed` to the take-off at `jump`, then its landing state (null when the plan
// stops at the run-up).
struct PlanEvent {
    std::int64_t leg = 0, landed = 0, jump = 0;
    std::optional<std::int64_t> landing;
    std::int64_t run_ticks = 0;
    RouteKind kind = RouteKind::jump;
};

// The vertical setup of a plan's ticks: the start state, the jump and sneak inputs and the vertical contacts, with the
// checked heights and vertical speeds as the reference once a solve uses it.
struct VerticalSetup {
    std::string profile;
    double position{}, velocity{};
    bool on_ground = true, previous_horizontal_collision = false;
    double threshold{};
    std::vector<std::optional<double>> jump_velocity;  // the jump speed on jump ticks, else null
    std::vector<bool> sneak;
    std::vector<VerticalContact> contacts;
    std::optional<std::vector<double>> reference_position, reference_velocity;
};

Value to_value(const VerticalSetup& setup);

// Lexical order preserves the ordering of scheduled support rows.
enum class SupportKind { contact, initial, landing, run };
using SupportCheck = std::tuple<std::int64_t, std::int64_t, SupportKind>;  // (state, block index, support kind)

// At `state` the player stops against `plane` on `axis` (0 is X, 1 is Z), moving in `direction` (-1 or 1).
struct HorizontalContact {
    std::int64_t state = 0, axis = 0;
    double plane{}, direction{};
};

// A face the scene check expects the player against at `state`: `axis` 0/1/2 is X/Y/Z, with its member collision
// boxes and tangent regions. A step or stepping case also names how the player reaches it.
struct SceneContact {
    std::int64_t state = 0, axis = 0, direction = 0;
    double plane{};
    std::vector<Box> boxes;
    std::optional<std::vector<Region>> regions;
    std::optional<bool> step;
    std::optional<MovementCase> movement_case;
};

// The plan's horizontal contacts merged by (state, axis); contacts on one slot must agree (std::invalid_argument).
std::vector<HorizontalContact> merge_contacts(const std::vector<HorizontalContact>& contacts);
// The scene contacts merged by (state, axis): contacts on one slot must agree on their face and kind
// (std::invalid_argument otherwise), and their boxes and regions are united.
std::vector<SceneContact> merge_contacts(const std::vector<SceneContact>& contacts);

enum class ScheduleStage { jump, run };

// A route scheduled for one run-tick allocation: the per-tick inputs, the support and exit checks, the constraint
// rows and contacts the solver gets.
struct Plan {
    std::int64_t ticks = 0;
    std::vector<bool> grounded, jump;
    std::vector<PlanEvent> events;
    std::vector<SupportCheck> support_checks;
    std::vector<std::array<std::int64_t, 2>> exit_checks;  // (state, block index)
    std::vector<ConstraintRow> walls;
    std::vector<std::int64_t> allocation;
    ScheduleStage stage = ScheduleStage::jump;
    std::vector<HorizontalContact> contacts;
    std::vector<SceneContact> scene_contacts;
    std::optional<std::vector<bool>> ladder_ticks, sneak;
    std::optional<std::vector<VerticalContact>> vertical_contacts;
    std::vector<MovementUnit> movement_units;  // a run-up is a "normal" unit with every input grounded
    std::optional<VerticalSetup> vertical;  // set once the schedule is checked
};

Value to_value(const Plan& plan);
Plan plan_from_value(const Value& value);

// The prepared route of a request. Routes with passages, wall hits or ladder events throw Unsupported.
Route prepare_route(const Value& request);
// The initial feet must be on and overlapping the route's first support.
void validate_route_start(const Route& route);
// A prepared route's JSON, strictly.
Route route_from_value(const Value& value);
Value to_value(const Route& route);
Value to_value(const RouteBlock& block);

// The plan of `allocation` run ticks per leg; stage "run" stops at the last allocated leg's run-up.
Plan schedule(const Route& route, const std::vector<std::int64_t>& allocation, ScheduleStage stage = ScheduleStage::jump);
bool supports(const RouteBlock& block, double x, double z, SupportKind kind = SupportKind::landing);
Region center_bounds(const RouteBlock& block, SupportKind kind = SupportKind::landing);
// The solver's starting yaws for the plan; parent may be null.
std::vector<double> initial_guess(const Route& route, const Plan& plan, const Candidate* parent);

}  // namespace pkc
