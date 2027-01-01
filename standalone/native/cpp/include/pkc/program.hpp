// Typed search programs and movement choices, converted from and to their JSON form. Conversion is strict: an
// unknown key or a wrong type in a typed record throws, so schema drift fails loudly instead of being dropped. Each
// struct owns its data, so copying a program is a value copy.
#pragma once

#include <array>
#include <cstdint>
#include <map>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <tuple>
#include <vector>

#include "pkc/ordered_map.hpp"
#include "pkc/value.hpp"

namespace pkc {

struct RepairState;  // search/repair.hpp

// Keep lexical order for ordered collections; ladder_ceiling is an owned effect, not a generator.
enum class MovementType { ceiling, ladder_ceiling, ladder_climb, ladder_fall, normal, stepping };
// How a comparison label counts tick cost: run ticks, or a turnaround's air ticks (search/comparison.hpp).
enum class ComparisonMode { ordinary, turnaround };
enum class ContactRole { ceiling, climb, contact, landing, reversal, step };
enum class ContactEffect { ladder_ceiling };
enum class MovementCase {
    blip,
    blip_up,
    ceiling_hit,
    corner_blip,
    corner_blip_up,
    corner_jump_cancel,
    grind,
    normal_step,
    slab_boost,
    step_over,
};
enum class TraceStatus { invalid, landed, simulated };
enum class ClimbWallMode { fall_only };
enum class LadderEntryFamily { front, side };
enum class LadderExitKind { bottom, side, top };
enum class LadderTerminal { airborne, landed };
enum class TakeoffSearchKind { next };


using Box = std::array<double, 6>;     // min x, y, z, max x, y, z
using Region = std::array<double, 4>;  // tangent rectangle
using Anchors = std::map<std::string, std::int64_t>;

struct ScalarState {  // program initial state, boundary_state()
    bool on_ground = false;
    double position{};
    bool previous_horizontal_collision = false;
    double velocity{};
};

// Ordered by their wire names so sorted row keys retain their existing order.
enum class Comparison { equal, greater_equal, less_equal };
enum class RowOperation { minus, plus };
enum class RouteRowPhase { departure, run };
// The program-key part a row belongs to; a row with none is in the shared part, which a move's variants and repairs have
// in common.
enum class RowPart { variant, repair };
enum class Axis { x, y, z };
using Move = std::pair<Axis, std::int64_t>;
using SideKey = std::vector<std::tuple<Axis, std::int64_t, double>>;  // [axis, direction, plane] per bound
// A kept corner on face `corner` that turns onto face `face`, the block's own side round that end.
struct TurnedSide {
    std::string corner, face;
    bool operator==(const TurnedSide& other) const { return corner == other.corner && face == other.face; }
};
// A horizontal axis and sign, named X+, X-, Z+, Z- and declared in their order: sorts and ties follow the names.
enum class AxisSide { x_plus, x_minus, z_plus, z_minus };
AxisSide axis_side(Axis axis, std::int64_t sign);  // x or z
enum class ConstraintMode { dxz, dzx, facing, x, y, z };
enum class MovementPhase { x, y, z, state };
enum class LandingPhase { post, pre };

constexpr ConstraintMode coordinate_mode(Axis axis) {
    return axis == Axis::x ? ConstraintMode::x : axis == Axis::y ? ConstraintMode::y : ConstraintMode::z;
}

constexpr MovementPhase movement_phase(Axis axis) {
    return axis == Axis::x ? MovementPhase::x : axis == Axis::y ? MovementPhase::y : MovementPhase::z;
}

// One constraint row: `mode` (a coordinate X, Y or Z, the facing F, or DXZ/DZX, the |dX| - |dZ| difference between
// two states and its reverse) compared by `cmp` (GE, LE or EQ) with `rhs`. A scheduled row is addressed by state t1,
// or by t1 op t2 (op PLUS or MINUS) for a relative row; a route row by leg and input offset, with the phase (departure
// or run) it binds in.
struct ConstraintRow {
    Comparison cmp = Comparison::equal;
    ConstraintMode mode = ConstraintMode::x;
    std::optional<std::string> name;
    double rhs{};
    std::optional<std::int64_t> t1{}, t2{};
    std::optional<RowOperation> op{};
    std::optional<std::int64_t> leg{}, offset{};
    std::optional<RouteRowPhase> phase{};
    // Set by whoever writes the row: generation for a choice's rows, retain_prefix for the rows a solved node keeps.
    // Not physics: comparison, the physics key and the solve's plan leave it out.
    std::optional<RowPart> part{};
};
// Every field but the part; rhs by value (0.0 == -0.0). The order is any fixed one, for sets and maps of rows.
bool operator==(const ConstraintRow& a, const ConstraintRow& b);
bool operator<(const ConstraintRow& a, const ConstraintRow& b);
// `rows`, each in `part`.
std::vector<ConstraintRow> with_part(std::vector<ConstraintRow> rows, RowPart part);

struct VerticalContact {  // profile.contacts, trace.vertical.contacts
    std::int64_t state = 0, direction = 0;
    double plane{};
    std::optional<MovementCase> movement_case{};  // key "case"
    std::optional<double> clearance{}, lower_height{}, higher_height{};
    std::optional<bool> step{};  // a prescribed step (a recorded capture's or a step event's)
};

struct ContactEvent {  // profile contactEvents
    Axis axis = Axis::x;
    std::int64_t direction = 0, offset = 0;
    std::optional<std::int64_t> state, solid_index;  // state: ladder-ceiling contacts
    std::optional<double> plane;
    std::optional<double> past;  // a wall's: how far past it the tick would go without it, at least; unset: the solver's margin
    std::optional<double> most;  // and at most; unset: any
    std::optional<Box> box;  // an authored single box; validation turns it into boxes and regions
    std::optional<std::vector<Box>> boxes;  // ladder geometry only (it has no face table)
    std::optional<std::vector<Region>> regions;
    // The face table's name of the contacted face; a ladder geometry face's surface id (it has no face table).
    std::optional<std::string> face;
    // block_id, solid_index: ladder and wall-hit events only
    std::optional<ContactRole> role;
    std::optional<std::string> block_id;
    std::optional<ContactEffect> effect;
    std::optional<std::string> owner_region;
    std::optional<MovementType> owner_type, successor_type;
    // The event's avoidance: input offsets kept off the face, and rows by state before and after it.
    std::optional<std::vector<std::int64_t>> avoid_offsets;
    std::optional<std::vector<ConstraintRow>> avoid_before, avoid_after;
};

struct CaseEvent {  // profile.caseEvents
    MovementType type = MovementType::normal;
    MovementCase movement_case = MovementCase::normal_step;  // key "case"
    std::int64_t input = 0;
    double plane{};
    Anchors anchors;
    std::optional<double> clearance, lower_height, higher_height;
    std::optional<std::string> face, lower_face;  // the face table's names of the case's face and its lower face
};

// generatedUnits entries (movementUnits on a ladder schedule). Ladder units add region and state
// windows; a unit's effects are the case units it overlaps, shaped like units
// plus their contact geometry.
struct MovementUnit {
    MovementType type = MovementType::normal;
    std::int64_t start = 0, end = 0;
    std::optional<std::vector<std::int64_t>> grounded_inputs, jump_inputs, sneak_inputs, hit_inputs, hit_window,
        occupied_states, stop_inputs, additional_occupied_states;
    std::optional<MovementCase> movement_case;  // key "case"
    std::optional<MovementType> successor_type;
    std::optional<std::string> region;  // a ladder unit's region id, null for one generated without it
    std::optional<Anchors> anchors;
    std::optional<double> plane;
    std::optional<std::vector<Box>> boxes;
    std::optional<std::vector<Region>> regions;
    std::optional<std::string> surface;
    std::optional<std::vector<MovementUnit>> effects;
};

// Keys that push less than the route's own on one tick on the ground. strafe_jump: jump and sprint with W+A, so the push is 45
// degrees off the sprint's boost. no_sprint: S+A, which ends the sprint (letting go of the sprint key doesn't while W is held), so
// an air tick right behind it is weaker too.
enum class WeakerPress { strafe_jump, no_sprint };

struct PressedTick {  // profile.pressedTicks
    std::int64_t input = 0;
    WeakerPress press = WeakerPress::strafe_jump;
    bool operator<(const PressedTick& o) const { return input != o.input ? input < o.input : press < o.press; }
};

struct Profile {
    std::int64_t duration = 0;
    std::vector<double> position, velocity;
    std::vector<bool> grounded, jump, sneak, ladder_ticks;
    std::vector<VerticalContact> contacts;
    std::vector<ContactEvent> contact_events;
    std::vector<CaseEvent> case_events;
    std::optional<std::vector<PressedTick>> pressed_ticks;  // by input; absent: every tick has the route's own keys
    std::vector<ConstraintRow> position_constraints;
    std::optional<std::vector<std::int64_t>> constraint_owners;
    // A move's units, checked against its inputs when it is appended. A program stores them only when it has ladders:
    // the ladder rebuild reads them, and nothing reads another program's (profile_units derives them).
    std::vector<MovementUnit> generated_units;
    LandingPhase landing_phase = LandingPhase::pre;
    std::optional<double> threshold;
};

enum class VerticalFailureReason {
    invalid_movement_case,
    invalid_step,
    jump_requires_ground,
    missed_vertical_contact,
    occupied_y_outside_region
};

// A vertical step's failure: the state and why, with the invalid movement case or how far a missed contact was short.
struct VerticalFailure {
    std::int64_t state = 0;
    VerticalFailureReason reason = VerticalFailureReason::invalid_step;
    std::optional<MovementCase> movement_case;  // key "case"
    std::optional<double> short_by;
};

struct TraceResume {
    bool on_ground = false, on_ladder = false, previous_horizontal_collision = false;
    double position{}, velocity{};
};

struct VerticalTrace {
    std::vector<VerticalContact> contacts;
    std::vector<std::optional<double>> jump_velocity;
    std::vector<bool> sneak;
    bool on_ground = false, previous_horizontal_collision = false;
    double position{}, velocity{}, threshold{};
    std::string profile;
};

struct Trace {  // trace_ladder_schedule output
    TraceStatus status = TraceStatus::invalid;
    std::int64_t ticks = 0;
    std::vector<double> position, velocity, movement;
    std::vector<bool> on_ground, ladder_ticks, hit, sneak, climb_refreshed;
    std::vector<VerticalFailure> failures;
    TraceResume resume;
    VerticalTrace vertical;
};

using ClimbWindow = std::array<std::int64_t, 2>;  // [first, end)

// A ladder column (one cell wide) or region: its X/Z span [x, maxX) by [z, maxZ) (a column's maxX and maxZ are
// absent: one cell) and its heights [minY, maxY); a region that is not one box lists its rectangular volumes. Ids are
// tuple texts such as "(1, 2, 3)".
struct LadderRegion {
    std::string id;
    std::int64_t x = 0, z = 0, min_y = 0, max_y = 0;
    std::optional<std::int64_t> max_x, max_z;
    std::optional<std::vector<LadderRegion>> volumes;
};

// A solid of a climb wall, by its index among the scene's solids.
struct WallPart {
    std::int64_t solid_index = 0;
    Box box{};
};

// A wall a climb presses against: the plane on `axis` faced from `direction`, and the solids in it. The fall-only
// context (mode "fall_only") has no parts.
struct ClimbWall {
    std::optional<ClimbWallMode> mode;
    Axis axis = Axis::x;
    std::int64_t direction = 0;
    double plane{};
    std::vector<WallPart> parts;
};

// A face of a ladder region a schedule enters through (with its family, front or side, and channel name) or leaves
// through: the plane on `axis` crossed moving in `direction`.
struct LadderFace {
    std::optional<LadderEntryFamily> family;
    std::optional<std::string> channel;
    Axis axis = Axis::x;
    std::int64_t direction = 0;
    double plane{};
};

// A ladder schedule: its entry (face family and channel, state and delay), its exit state and kind, its ticks and
// contact events, its climb hits, sneaks and ladder ticks, its vertical trace and the inputs around the ladder. A
// generated schedule adds whether the primary climb was allowed, the first climb hit's lower bound, its climb window
// (null when the hits set it), stops and stop flags, its movement units and whether it ends airborne or landed; an
// episode's schedule may carry its window and generated units; one owning a ceiling lists its ladder ceiling events;
// a program's event bounds its constraints to [constraintStart, constraintEnd) and may pick the ladder corridor per
// state and the wall corridor per climb tick.
struct LadderSchedule {
    LadderEntryFamily entry_family = LadderEntryFamily::front;
    std::string entry_channel;
    std::int64_t entry_state = 0, entry_delay = 0, exit_state = 0;
    LadderExitKind exit_kind = LadderExitKind::side;
    std::int64_t ticks = 0;
    std::vector<ContactEvent> contact_events;
    std::vector<bool> hit, sneak, ladder_ticks;
    Trace trace;
    std::int64_t post_exit_ticks = 0, first_clamped_input = 0, exit_input = 0;
    std::optional<std::int64_t> last_climb_eligible_input;
    std::optional<bool> allow_primary_climb;
    std::optional<std::int64_t> first_hit_lower_bound;
    std::optional<ClimbWindow> climb_window;
    std::optional<std::vector<std::int64_t>> stop_inputs;
    std::optional<bool> beginning_stop, end_stop;
    std::optional<std::vector<MovementUnit>> movement_units, generated_units;
    std::optional<LadderTerminal> terminal;  // airborne or landed
    std::optional<std::vector<ContactEvent>> ladder_ceiling_events;
    std::optional<std::int64_t> constraint_start, constraint_end;
    std::optional<OrderedMap<std::int64_t>> corridor_choices, face_corridor_choices;  // by decimal state / tick
};

// A ladder schedule on its region and wall, entered and left through the given faces, on its route leg when it has
// one.
struct LadderEvent {
    std::optional<std::int64_t> leg;
    LadderSchedule schedule;
    LadderRegion column;
    ClimbWall wall;
    LadderFace entry_face, exit_face;
};

// The reserve a frame restored: a restored run is never bounded again in its frame.
struct RestoredRun {
    std::int64_t frame = 0;
    std::string candidate;
};

// The held jumps back onto `face`, or a pretend face over it, (O11) a program was restored through.
struct HeldHops {
    std::string face;
    std::int64_t count = 0;
};

// The kind of a take-off search's landing face: a face that supports the player, a pretend face (a stepping case's
// higher top at its retained height, with nothing under the feet), or a same-face hop (O11's held one).
enum class EntryKind { face, pretend_face, same_face };

// A take-off search's landing face: its kind, the face's name and, for a pretend face, its height, so two pretend
// faces of one top at different heights are distinct. Saved as the JSON list text ["kind", "name"] or, with a height,
// ["kind", "name", feet].
struct EntryKey {
    EntryKind kind = EntryKind::face;
    std::optional<std::string> name;
    std::optional<double> feet;
};
bool operator==(const EntryKey& a, const EntryKey& b);
bool operator!=(const EntryKey& a, const EntryKey& b);
bool operator<(const EntryKey& a, const EntryKey& b);

// An ordinary decision's jump-now landing on another face: its ticks after the decision and its face, with the
// child's decision node once it is queued.
struct ExpansionLanding {
    std::int64_t ticks = 0;
    EntryKey face;
    std::optional<std::string> node;
};

// A held take-off search at a decision node: a landing face's next-fewest total transfer (`key`), the total it
// resumes from (`start`), the face's N (its fastest jump-now landing, absent without one) and those jump-now
// landings, of which a reserve watches those that take no longer than its total.
struct TakeoffSearch {
    std::optional<std::string> node;
    TakeoffSearchKind kind = TakeoffSearchKind::next;
    std::optional<EntryKey> key;
    std::optional<std::vector<ExpansionLanding>> landings;
    std::optional<std::int64_t> start, landing_limit;  // landing_limit: key "N"
    std::int64_t round = 0;
};

// One crossing the side release judges: its keep-outside row, the movement case and face it enters (or passes the
// corner of), and the side (the row's axis and sign).
struct SideCrossing {
    ConstraintRow row;
    MovementCase movement_case = MovementCase::normal_step;  // key "case"
    std::string face;
    AxisSide side = AxisSide::x_plus;
};

// A side of a move entered from several sides: the move's key (the first 16 hex digits of the hash of its cases and the
// rows its sides share), whether this side is forward at the decision point (every crossing forward), and its judged
// crossings in the move's order (a grind's, corner jump cancel's or slab boost's, then a blip-family ending's).
struct SideVariant {
    std::string key;
    bool forward = false;
    std::vector<SideCrossing> crossings;
};

// The landing rules measured on one landing region, in blocks (heuristics/backward.hpp backward_measures); a rule
// that is off has none.
struct BackwardMeasures {
    std::optional<double> closer;        // the landing's distance to the target less the decision point's
    std::optional<double> arrives_away;  // how far the landing lies past the target's line
};

// Why heuristics/backward.hpp and heuristics/sides.hpp call an option backward: it ends in a region a rule fires on
// (closer, arrives_away; `need` its measure), enters across the side opposite a side the decision point faces
// (side_behind), or, with no side facing the decision point, enters against its guide leg (entry_against_guide).
enum class BackwardReason { entry_against_guide, closer, arrives_away, side_behind };

struct BackwardVerdict {
    BackwardReason reason = BackwardReason::entry_against_guide;
    std::optional<AxisSide> side;  // the side entered (side_behind, entry_against_guide)
    std::optional<double> need, margin;
    std::optional<BackwardMeasures> measures;  // a landing's rules that are not off
};

// The search's bookkeeping on a program (search/node.cpp, search/dfs*.cpp): the decision node it belongs to and what
// the search learned about it.
struct SearchNotes {
    std::optional<std::vector<double>> decision_point, decision_velocity;  // X and Z at the decision
    std::optional<std::string> decision_point_source;
    std::optional<std::int64_t> decision_point_tick;
    // How far the decision's last move went, on its own solved path (search/dfs.hpp last_move). None at the start.
    std::optional<double> last_move;
    // The side face whose hit the decision's witness deferred to the next movement (commit_arrival): stepping onto its
    // top faces that side, wherever the unclipped decision point stands (O12).
    std::optional<std::string> deferred_side;
    std::optional<bool> decision_turnaround, priority_turnaround;
    // Whether the program's own solve aimed past a turnaround (AnchorScene::program_aim). Unlike decision_turnaround,
    // which classifies the solved point afterwards, it is what the solve was asked for. Never inherited.
    std::optional<bool> aims_past_turn;
    std::optional<std::int64_t> decision_depth, last_solved_depth;
    std::optional<std::optional<std::string>> decision_parent, decision_node;
    std::optional<bool> needs_node_solve;
    std::optional<std::string> sibling;  // its sibling_key (search/node.hpp), set when it is linked to its decision
    std::optional<std::string> search_parent, alternative_of;
    std::optional<TakeoffSearch> takeoff_search;
    std::optional<SideVariant> side_variant;
    std::optional<RestoredRun> restored_run;
    std::optional<HeldHops> held_hops;
    // A held backward variant's verdict until the take screens it (search/frontier.cpp).
    std::optional<BackwardVerdict> held_backward;
};

// A program's hash chains over its states through `tick`, hex sha256 each: the physics chain (every row) and the
// program key's three parts (shared, variant and repair rows). A child resumes them so it hashes only its own ticks;
// the keys are the same as hashed from tick 0.
struct ChainAnchor {
    std::int64_t tick = 0;
    std::string physics, shared, variant, repair;
};

// The vertical inertia threshold every search program and vertical replay uses (owner): a program's `threshold`, absent
// at this value. Horizontal movement has none for now.
inline constexpr double kVerticalThreshold = .005;

// What a program's profile does not hold of its last tick's simulation (Trace::movement and Trace::hit), which
// boundary_state continues from.
struct LastTick {
    double movement{};
    bool hit = false;
};

// The places a move has for itself where rectangles overlap: at `state` its own program check holds the player in one of
// `pieces`, its rectangle outside those of the moves it differs from in that alone (movement/generation). No solve does.
// Derived, neither saved nor keyed: a program read back is checked on its whole rectangles.
struct OwnPlace {
    std::int64_t state = 0;
    std::vector<Region> pieces;
};

struct Program {
    ScalarState initial;
    Profile profile;
    std::vector<LadderEvent> ladder_events;
    std::optional<std::string> terminal_support;
    std::optional<LastTick> last_tick;  // null for the empty program
    // Keys append_choice carries into a child.
    std::optional<double> threshold;
    std::optional<std::vector<double>> guide_seed_yaw;
    std::optional<std::int64_t> committed_through;
    // The faces the corners of its kept rows turn onto, for every later repair (re-hits and turned-onto extensions).
    std::optional<std::vector<TurnedSide>> turned;
    std::shared_ptr<const RepairState> repair_state;  // the last solve's repair loop state; may be null
    // Keys append_choice sets: the parent's duration and its prefix chain (null for an empty parent, or left out).
    std::optional<std::int64_t> parent_ticks;
    std::optional<ChainAnchor> prefix_chain;
    std::vector<OwnPlace> own_places;  // of the moves since its decision (append_choice)
    SearchNotes notes;
    // The chains this program's children resume (prefix_chain), computed by its first child and shared by the rest.
    // Derived from the program's content, so neither saved nor keyed; a builder that copies a program and changes its
    // content clears it (retain_prefix). Filled on a built program, which is safe only while the search is single
    // threaded: a parallel search must guard it.
    mutable std::shared_ptr<const ChainAnchor> children_chain;
};

struct MovementChoice {  // movement_choice() output, consumed by append_choice
    MovementUnit unit;
    std::vector<MovementUnit> units;
    ScalarState initial;
    Profile profile;
    std::vector<LadderEvent> ladder_events;
    std::optional<std::string> terminal_support;
    // The side-variant tag on a normal step's or slab boost's side; append_choice ignores it.
    std::optional<SideVariant> side_variant;
    // The landing rules' measures on each landing region the choice keeps, none with every rule off; append_choice
    // ignores them.
    std::vector<BackwardMeasures> backward;
    // Set on a backward variant (heuristics/backward.hpp): the search holds it in reserve; append_choice ignores it.
    std::optional<BackwardVerdict> backward_verdict;
    // The vertical trace the profile was assembled from (derived, never saved): the transfer table's whole move, shared
    // by its variants, or a free trace's head.
    std::shared_ptr<const Trace> trace;
    std::vector<OwnPlace> own_places;  // states from the move's start
};

// Throw std::invalid_argument naming the offending path.
Program program_from_value(const Value& value);
MovementChoice choice_from_value(const Value& value);
Value to_value(const Program& program);
Value to_value(const MovementChoice& choice);
Value to_value(const Profile& profile);
Value to_value(const ContactEvent& event);
Value to_value(const CaseEvent& event);
Value to_value(const ConstraintRow& row);
Value to_value(const std::vector<ConstraintRow>& rows);

// Typed records from their JSON lists (strict, as program_from_value), for builders that assemble them as JSON.
std::vector<ConstraintRow> constraint_rows_from_value(const Value& value);
std::vector<VerticalContact> vertical_contacts_from_value(const Value& value);
std::vector<ContactEvent> contact_events_from_value(const Value& value);
std::vector<CaseEvent> case_events_from_value(const Value& value);

// Thrown for inputs the solver does not support (a refined interaction screen
// with a model, a ceiling a ladder climb owns outside a ladder append).
struct Unsupported : std::logic_error {
    using std::logic_error::logic_error;
};

// The longest single move, in ticks: how far a fall is followed. A program has no length limit.
constexpr std::int64_t kMaxMoveInputs = 200;

// The program extended by `choice`, or nullopt when the choice does not compose.
// Malformed input throws std::invalid_argument. `keyed` false leaves out the prefix chain, most of an append's work: for a
// program nobody asks for its key. Its keys are the same all the same, hashed from tick 0.
std::optional<Program> append_choice(const Program& program, const MovementChoice& choice, bool keyed = true);

// The hex key of the program's physics: its profile chain, duration, landing phase, threshold and terminal support.
std::string program_physics_key(const Program& program);

// The program's identity: a digest of its shared, variant and repair parts, over the whole program from tick 0. The
// shared part is everything but its variant and repair rows and its corner turns.
std::string program_key(const Program& program);

// The move `child` appends to `parent`, as text: the child's jump inputs and grounded ticks, its case and contact
// events, and the position rows it adds. Variants of one move (a step entering a face from different sides) differ only
// in those rows. Search records and the learned search's dataset join on it.
std::string move_key(const Program& parent, const Program& child);

// The vertical state at the program's end, as it continues on or off a ladder.
ScalarState boundary_state(const Program& program, bool on_ladder = false);

// The profile of a trace with its contact and case events, rows, units and landing phase.
Profile assemble_profile(const Trace& trace, std::vector<ContactEvent> contacts, std::vector<CaseEvent> cases,
                         std::vector<ConstraintRow> constraints, std::vector<MovementUnit> units,
                         LandingPhase landing_phase);
// The movement units of a typed profile.
std::vector<MovementUnit> profile_units(const Profile& profile);

// A movement choice without given units or ladder events (the open generators' form), carrying `trace`: nullopt for
// an invalid trace.
std::optional<MovementChoice> movement_choice(MovementType kind, const ScalarState& initial,
                                              std::shared_ptr<const Trace> trace,
                                              std::vector<ContactEvent> contacts, std::vector<CaseEvent> cases,
                                              std::vector<ConstraintRow> constraints,
                                              std::optional<std::string> support, LandingPhase landing_phase);

}  // namespace pkc
