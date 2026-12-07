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

// One face of a route: a block's collision bounds (test routes and the Java bridge) or the face's centre region (the
// gate's faces, already player space), with a derived footprint once a compiler has computed it.
struct RouteFace {
    std::string id;
    std::optional<Region> bounds, center_bounds;
    double top{};
    std::optional<Region> derived_footprint;
};

enum class DerivationKind { selected_height_profiles };
// How a route's profile was made (an input label; contact checks read stair and step).
enum class ProfileKind { ceiling, contacts, ladder, movement, ordinary, run_off, stair, step };

struct ProfileDerivation {
    DerivationKind kind = DerivationKind::selected_height_profiles;
    bool supplied_airtimes = false;
    std::string vertical_model;  // the vertical model's name
    bool solid_side_faces = false;
};

// A route's vertical profile: the movement program's profile, the faces it runs between and its kind
// (compile_program sets all three).
struct RouteProfile {
    Profile profile;
    std::optional<std::string> source_face, target_face;
    std::optional<ProfileKind> profile_kind;
};

// A selected ceiling: at input `offset` the player's head meets the underside `plane` of its member `boxes`, inside
// the tangent `regions`; `avoid_before` holds rows by state before it.
struct CeilingEvent {
    std::int64_t offset = 0;
    double plane{};
    std::vector<Box> boxes;
    std::vector<Region> regions;
    std::optional<std::vector<ConstraintRow>> avoid_before;
};

// A prepared route: one movement program (`profile`) from `faces[0]` to `faces[1]`, its rows and events at program
// ticks. Passages, wall hits and ladder events are deprecated: prepare_route refuses them, and schedule refuses a
// saved route that has any.
struct Route {
    std::int64_t version = 2;
    SceneInitial initial;
    std::vector<RouteFace> faces;
    InputPolicy inputs;
    Objective objective;
    RouteProfile profile;
    std::vector<ConstraintRow> constraints;
    std::vector<LadderEvent> ladder_events;
    std::vector<CeilingEvent> ceiling_events;
    std::optional<std::vector<MovementUnit>> movement_units;
    std::vector<ContactEvent> contact_events;
    std::optional<ProfileDerivation> profile_derivation;
    std::optional<bool> shared_movement;
    std::optional<bool> terminal_support_required;
    std::optional<double> physics_threshold;
    std::optional<std::vector<double>> warm_yaw;
    std::optional<Objective> guide_objective;
    // The anchor guide point the node solve heads for: decides stay back vs go past at a hit face past the goal.
    std::optional<std::array<double, 3>> guide_point;
    // The faces of the anchor the node solve heads for and the one after it: the next landing blocks.
    std::optional<std::vector<std::string>> next_anchors;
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

enum class SupportKind { initial, landing };
using SupportCheck = std::tuple<std::int64_t, std::int64_t, SupportKind>;  // (state, route face index, support kind)

// At `state` the player stops against `plane` on `axis` (0 is X, 1 is Z), moving in `direction` (-1 or 1).
struct HorizontalContact {
    std::int64_t state = 0, axis = 0;
    double plane{}, direction{};
};

// A face the scene check expects the player against at `state`: `axis` 0/1/2 is X/Y/Z, the face table's `face` and
// its tangent regions; ladder geometry and selected ceilings carry their member collision `boxes` instead (they have no
// face table). A step or stepping case also names how the player reaches it.
struct SceneContact {
    std::int64_t state = 0, axis = 0, direction = 0;
    double plane{};
    std::optional<std::string> face;
    std::optional<std::vector<Box>> boxes;
    std::optional<std::vector<Region>> regions;
    std::optional<bool> step;
    std::optional<MovementCase> movement_case;
};

// The plan's horizontal contacts merged by (state, axis); contacts on one slot must agree (std::invalid_argument).
std::vector<HorizontalContact> merge_contacts(const std::vector<HorizontalContact>& contacts);
// The scene contacts merged by (state, axis): contacts on one slot must agree on their kind and on their face where
// both name one (std::invalid_argument otherwise); the merged contact takes the face either names, and their boxes and
// regions are united.
std::vector<SceneContact> merge_contacts(const std::vector<SceneContact>& contacts);

// A route's plan: the per-tick inputs, the support checks, the constraint rows and contacts the solver gets, every one
// at its program tick.
struct Plan {
    std::int64_t ticks = 0;
    std::vector<bool> grounded, jump;
    std::vector<SupportCheck> support_checks;
    std::vector<ConstraintRow> walls;
    std::vector<HorizontalContact> contacts;
    std::vector<SceneContact> scene_contacts;
    std::optional<std::vector<bool>> ladder_ticks, sneak;
    std::optional<std::vector<VerticalContact>> vertical_contacts;
    std::vector<MovementUnit> movement_units;
    std::optional<VerticalSetup> vertical;  // set once the schedule is checked
};

Value to_value(const Plan& plan);
Plan plan_from_value(const Value& value);

// The prepared route of a request. Routes with passages, wall hits or ladder events throw Unsupported.
Route prepare_route(const Value& request);
// The support, initial state and input policy checks prepare_route applies, for scene normalization. A support
// without an id gets its index.
Value prepare_support(const Value& block, std::size_t index);
Value prepare_initial(const Value& initial, const Object& start);
Value prepare_inputs(const Value& inputs);
// The initial feet must be on and overlapping the route's first face.
void validate_route_start(const Route& route);
// A prepared route's JSON, strictly.
Route route_from_value(const Value& value);
Value to_value(const Route& route);
Value to_value(const RouteFace& face);

// The route's plan: its program's flags, support checks, walls and contacts, every one at its program tick.
Plan schedule(const Route& route);
// The walls schedule compiles from the route's own constraints (the rows a repair chose).
std::vector<ConstraintRow> route_constraint_walls(const Route& route);
bool supports(const RouteFace& face, double x, double z);
Region center_bounds(const RouteFace& face);
// The solver's starting yaws for the plan; parent may be null.
std::vector<double> initial_guess(const Route& route, const Plan& plan, const Candidate* parent);

}  // namespace pkc
