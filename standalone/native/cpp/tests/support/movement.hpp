// Shared fixtures for the movement and contact tests: tests/support/stepping_cases and the empty scalar program.
#pragma once

#include <optional>
#include <set>
#include <string>
#include <vector>

#include "pkc/movement/generation.hpp"
#include "pkc/movement/normal.hpp"
#include "pkc/movement/units.hpp"
#include "pkc/program.hpp"
#include "pkc/scene/route.hpp"
#include "pkc/value.hpp"

namespace pkc {
class InteractionGate;
}

namespace pkc::test {

const Value& rest_state();  // position 1., the rest carry, on the ground, no previous horizontal hit
// The empty program at the scalar state.
Program scalar_program(const Value& scalar);
GenerationContext context(const Program& program, InteractionGate& gate);  // at the program's boundary state
// A context's free replays as an oracle: the jump's and the no-jump's from its state over kMaxMoveInputs inputs
// (with `choices`, the no-jump only with run-tick choices).
struct Replay {
    bool jumping;
    Trace trace;
};
std::vector<Replay> approach_replays(const GenerationContext& c, bool choices = false);
// The replay-built choice as an oracle for the table-built ones (generation never simulates a move): its parts with
// the vertical contacts the replay takes.
struct ChoiceParts : pkc::ChoiceParts {
    std::vector<VerticalContact> vertical;
};
// The choice of `kind` from `initial` over `duration` inputs, its trace replayed with the parts' vertical contacts and
// finite contacts' hits; nullopt for an invalid trace.
std::optional<MovementChoice> event_choice(const GenerationContext& context, MovementType kind,
                                           const ScalarState& initial, std::int64_t duration, bool jumping,
                                           ChoiceParts parts);
// The vertical contact a case event makes: its case and heights, met at its input + 1.
VerticalContact case_contact(const CaseEvent& event);
// `event` as the choice's one case event (its type set to `kind`), contacted at input + 1; with `landing`, running on
// to that landing's state (a slab boost's air tick onto its top).
std::optional<MovementChoice> named_choice(const GenerationContext& context, MovementType kind,
                                           const ScalarState& initial, CaseEvent event, bool jumping,
                                           std::vector<ConstraintRow> constraints,
                                           std::vector<ContactEvent> finite, std::optional<std::string> support,
                                           std::optional<VerticalContact> landing = std::nullopt);
Value stepping_fixture(const std::string& name);  // a stepping case fixture by name
// The fixture's stepping case appended to an empty program, as the stepping generators make it (a grind or corner jump
// cancel as its whole move: in the fixtures, a two-input landing on its jump tick, where its position after is);
// `scene` is set to the fixture's scene. Generation runs
// without a gate; `reachable` generates with the start face's gate and launch, as the search does, keeping only
// variants each of whose states is in reach. Either way the first variant in_reach is kept.
Program stepping_program(const std::string& name, Scene& scene, bool reachable = false);
// Whether the phases of input `tick` in the program's envelopes meet `face`'s contact region moved by `shift` in x.
bool envelopes_reach(InteractionGate& gate, const Program& program, const std::string& face, std::int64_t tick,
                     double shift = 0.);
// Whether `program` is in reach: its envelopes hold no contradiction and the program check passes. Each rectangle of a
// face is its own program and generation checks each state's rows alone, so some generated programs pair rectangles out
// of reach of each other; a test taking a first choice to solve keeps one this leaves.
bool in_reach(const Scene& scene, const Program& program);
// A fixture's profile; the fields it leaves out (a contacts-only evidence profile's) take Profile's defaults, a profile
// with a duration but no Sneak, ladder or unit flags a plain program's, and the old route-profile keys (profileKind,
// sourceBlock, targetBlock) are dropped.
Profile evidence_profile(const Value& profile);
// Programs of one `kind` choice from
// the start state that land on `goal`, completed by one normal landing when the choice ends in the air (a null gate).
std::vector<Program> landing_programs(const Scene& scene, MovementType kind, const std::string& goal = "goal",
                                      const std::optional<std::set<MovementCase>>& cases = std::nullopt);

// A scene of `solids` with one support per solid on its top, named b0, b1, ...
Scene scene_of(const Value& solids);
// The launch of a scalar context standing at `feet` in a scene with no start block (scene_of's): the first top face at
// that height, else a pretend launch at `feet` over the highest top face below it (retained_launch's form).
std::optional<Launch> launch_at(const Scene& scene, double feet = 1.);
// Each `kind` stepping choice over `solids` appended to the scalar rest state's program (no gate), in generation order.
std::vector<Program> stepping_case_programs(const Value& solids, MovementCase kind);

// `given` over `defaults`, objects merged key by key.
Value merged(const Value& defaults, const Value& given);
// A fixture's ladder schedule; the fields it leaves out take LadderSchedule's defaults.
LadderSchedule schedule_of(const Value& schedule);

// The unit functions (movement/units.hpp) on fixture JSON units and schedules, each result as JSON.
Array ladder_units(const Object& schedule, const Value& region);
Array movement_program(std::int64_t ticks, const Array& events);
UnitMasks compile_units(std::int64_t ticks, const Array& units);
Array overlay_program(const Array& units, const Array& templates);
Value shifted_unit(const Value& unit, std::int64_t offset);
bool exit_matches(const std::string& kind, double y, const Object& region);

}  // namespace pkc::test
