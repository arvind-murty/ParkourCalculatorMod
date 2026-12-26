#include "pkc/movement/ladder/ceiling.hpp"

#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <functional>
#include <iterator>
#include <map>
#include <memory>
#include <optional>
#include <set>
#include <stdexcept>
#include <string>
#include <tuple>
#include <vector>

#include <gtest/gtest.h>

#include "pkc/canonical.hpp"
#include "pkc/io/store.hpp"
#include "pkc/movement/cases.hpp"
#include "pkc/movement/contact_profiles.hpp"
#include "pkc/movement/contacts.hpp"
#include "pkc/movement/ladder/choices.hpp"
#include "pkc/movement/ladder/schedules.hpp"
#include "pkc/movement/units.hpp"
#include "pkc/movement/vertical_profiles.hpp"
#include "pkc/numerics/model.hpp"
#include "pkc/program.hpp"
#include "pkc/scene/ladders.hpp"
#include "pkc/scene/normalize.hpp"
#include "pkc/scene/static_collision.hpp"
#include "pkc/search/repair.hpp"
#include "pkc/validation/numerical.hpp"
#include "pkc/vertical.hpp"
#include "schema.hpp"
#include "gate_internal.hpp"
#include "movement/ladder/choices_internal.hpp"
#include "pkc/coefficients.hpp"
#include "pkc/constraints/contacts.hpp"
#include "pkc/movement/generation.hpp"
#include "pkc/movement/normal.hpp"
#include "pkc/numerics/solver.hpp"
#include "support/movement.hpp"
#include "support/compiler.hpp"
#include "support/ladder.hpp"
#include "support/spatial.hpp"
#include "tools/executable.hpp"
#include "support/values.hpp"
#include "codec.hpp"
#include "program_records.hpp"

namespace pkc {
namespace {

using test::ChoiceParts;
using test::event_choice;
using test::json;
using test::key;
using test::json_eq;

const double kRestCarry = -kGravity * kYDrag;  // the vertical carry at rest

using test::almost_equal;
using test::number;
using test::is;

using test::recorded;
using test::fixture_path;
using test::file_sha256;
using test::replaced;
using test::flags;

// The ceiling options of `solids` among `members`, and a ceiling contact of an option of `solids` at a tick, carrying
// its members' boxes and its regions as ladder geometry's contacts do (contact_profiles' with_boxes).
std::vector<Face> ceiling_options(const Array& solids, const std::vector<std::int64_t>& members) {
    return test::solid_contact_options(solids, 1, -1, kSolverMargin, members);
}
Value ceiling_contact(const Array& solids, const Face& option, std::int64_t tick) {
    ContactEvent event = contact_event(option, Axis::y, 1, tick, ContactRole::ceiling);
    event.regions = option.regions;
    std::vector<Box> boxes;
    for (const std::int64_t m : option.members) boxes.push_back(test::box_of(solids.at(static_cast<std::size_t>(m))));
    event.boxes = std::move(boxes);
    return codec::encode(event);
}

// trace_ladder_schedule's arguments, with their defaults.
struct TraceArgs {
    Value jump, target_top, contacts, occupied_y_bounds;
    Value min_landing_state = integer_value(0);
    bool stop_on_landing = true;
    Value threshold = real(.005);
};
Value trace(const Value& initial, const Value& ladder, const Value& sneak, const Value& hit, const TraceArgs& a = {}) {
    return test::traced(initial, ladder, sneak, hit, a.jump, a.target_top, a.min_landing_state, a.contacts,
                                 a.occupied_y_bounds, a.stop_on_landing, a.threshold);
}

// The empty program at the initial state (threshold .005, so no threshold key); the solve entry's own is private to
// search/application.cpp.
Program empty_program(const Value& initial) {
    const Object& i = fields(initial);
    const bool vector = is_list(at(i, "position"));
    const Value* ground = get(i, "onGround");
    const Value* hit = get(i, "previousHorizontalCollision");
    const Value position = vector ? items(at(i, "position")).at(1) : at(i, "position");
    const Value velocity = vector ? items(at(i, "velocity")).at(1) : at(i, "velocity");
    const Value scalar = object({{"position", position}, {"velocity", velocity},
                                 {"onGround", ground ? *ground : boolean(vector)},
                                 {"previousHorizontalCollision", hit ? *hit : boolean(false)}});
    const Object& s = fields(scalar);
    Object profile = fields(json(R"({"duration": 0, "jump": [], "sneak": [], "ladderTicks": [false], "contacts": [],
        "contactEvents": [], "caseEvents": [], "positionConstraints": [], "generatedUnits": [],
        "landingPhase": "post"})"));
    put(profile, "position", array({at(s, "position")}));
    put(profile, "velocity", array({at(s, "velocity")}));
    put(profile, "grounded", array({at(s, "onGround")}));
    Object program = fields(json(R"({"ladderEvents": [],
        "terminalSupport": null, "lastTick": null})"));
    put(program, "initial", scalar);
    put(program, "profile", object(profile));
    return program_from_value(object(program));
}

// Archived contact and case events get `boxes` (and contacts `surface`/`regions`), profiles their `duration` name; returned as a converted copy.
Value current_events(const Value& node) {
    if (is_list(node)) {
        Array out;
        for (const Value& item : items(node)) out.push_back(current_events(item));
        return array(out);
    }
    if (!is_object(node)) return node;
    Object o = fields(node);
    if (get(o, "airtime") && !get(o, "postExitTicks")) {
        const Value airtime = at(o, "airtime");
        erase(o, "airtime");
        put(o, "duration", airtime);
    }
    if (get(o, "box") && ((get(o, "axis") && get(o, "direction") && get(o, "offset")) || get(o, "case"))) {
        const Value box = at(o, "box");
        erase(o, "box");
        put(o, "boxes", array({box}));
        if (!get(o, "case")) {
            const int axis = static_cast<int>(std::string("XYZ").find(as_text(at(o, "axis"))));
            put(o, "regions", array({test::face_region(items(box), axis, kSolverMargin)}));
        }
    }
    if (const Value* rows = get(o, "positionConstraints"); rows && is_list(*rows)) {
        bool landing = false;
        for (const Value& r : items(*rows))
            landing = landing || (is_object(r) && json_equal(get_or_null(fields(r), "name"), text("normal:landing")));
        if (landing) {
            const Value* owner_list = get(o, "constraintOwners");
            Array kept_rows, kept_owners;
            for (std::size_t i = 0; i < items(*rows).size(); ++i) {
                const Value& r = items(*rows)[i];
                if (json_equal(get_or_null(fields(r), "name"), text("normal:landing"))) continue;
                kept_rows.push_back(r);
                kept_owners.push_back(owner_list ? items(*owner_list).at(i) : integer_value(0));
            }
            put(o, "positionConstraints", array(kept_rows));
            if (owner_list) put(o, "constraintOwners", array(kept_owners));
        }
    }
    for (auto& [name, item] : o) item = current_events(item);
    return object(std::move(o));
}

using test::worker;
using test::compiler;


struct ClimbingCase {
    Value scene, event, choice;
};

ClimbingCase climbing_case(bool beginning = false, bool ending = false) {
    const Value request = read_json(recorded("fixtures/ladder-climbing-ceiling.json"));
    const Value scene = to_value(prepare_scene(request));
    const Value regions = test::ladder_regions(key(request, "climbableCells"));
    const Value column = items(regions).at(0);
    const Value& solids = key(key(scene, "collisionScene"), "solids");
    const Value walls = test::climb_walls(column, solids);
    std::optional<Value> wall;
    for (const Value& w : items(walls))
        if (!wall && is(key(w, "axis"), "X") && json_equal(key(w, "direction"), integer_value(1))) wall = w;
    if (!wall) throw std::runtime_error("no +X climb wall");
    const std::vector<bool> hits{!beginning, true, !ending, false};
    const Face option = ceiling_options(items(solids), {2}).at(0);
    Array finite;
    for (const std::int64_t t : beginning ? std::vector<std::int64_t>{0} : std::vector<std::int64_t>{0, 1})
        finite.push_back(ceiling_contact(items(solids), option, t));
    Array contacts;
    for (const Value& e : finite)
        contacts.push_back(object({{"state", integer_value(as_int(key(e, "offset")) + 1)}, {"plane", key(e, "plane")},
                                   {"direction", integer_value(1)}}));
    TraceArgs args;
    args.jump = array({real(f32(.42)), kNull, kNull, kNull});
    args.contacts = array(contacts);
    args.stop_on_landing = false;
    const Value schedule_trace =
        trace(object({{"position", integer_value(2)}, {"velocity", real(kRestCarry)}, {"onGround", boolean(true)}}),
              array(flags({true, true, true, true, false})), array(flags({false, false, false, false})), array(flags(hits)),
              args);
    Array stops;
    for (std::int64_t t = 0; t < 3; ++t)
        if (!hits[t]) stops.push_back(integer_value(t));
    const Value channels = test::entry_channels(column, *wall);
    const Value schedule = object({{"entryFamily", key(items(channels).at(0), "family")},
                                   {"entryChannel", key(items(channels).at(0), "channel")},
                                   {"entryDelay", integer_value(0)},
                                   {"postExitTicks", integer_value(0)},
                                   {"firstClampedInput", integer_value(0)},
                                   {"exitInput", integer_value(3)},
                                   {"lastClimbEligibleInput", integer_value(2)},
                                   {"ticks", integer_value(4)},
                                   {"entryState", integer_value(0)},
                                   {"exitState", integer_value(4)},
                                   {"exitKind", text("side")},
                                   {"hit", array(flags(hits))},
                                   {"sneak", array(flags({false, false, false, false}))},
                                   {"ladderTicks", array(flags({true, true, true, true, false}))},
                                   {"climbWindow", json("[0, 3]")},
                                   {"beginningStop", boolean(beginning)},
                                   {"endStop", boolean(ending)},
                                   {"stopInputs", array(stops)},
                                   {"trace", schedule_trace},
                                   {"contactEvents", array(finite)}});
    const Value faces = test::exit_faces(column, json("[0.5, 2]"));
    std::optional<Value> exit_face;
    for (const Value& f : items(faces))
        if (!exit_face && is(key(f, "axis"), "Z") && json_equal(key(f, "direction"), integer_value(1))) exit_face = f;
    if (!exit_face) throw std::runtime_error("no +Z exit face");
    const Value event = object({{"schedule", schedule}, {"column", column}, {"wall", *wall},
                                {"entryFace", items(channels).at(0)}, {"exitFace", *exit_face}});
    const Value choice = test::ladder_event_choice(event);
    if (is_null(choice)) throw std::runtime_error("The climbing ceiling schedule was rejected");
    return {scene, event, choice};
}

// ---- LadderCeilingTests

TEST(LadderCeilingTests, OwnershipIsIdempotentFiniteAndDoesNotRewriteControlsOrPhysics) {
    for (const bool beginning : {false, true})
        for (const bool ending : {false, true}) {
            SCOPED_TRACE(std::string("beginning=") + (beginning ? "1" : "0") + " ending=" + (ending ? "1" : "0"));
            const ClimbingCase c = climbing_case(beginning, ending);
            const Value original = key(c.event, "schedule");
            const Value owned = test::own_schedule_ceilings(original, text("ladder"));
            EXPECT_TRUE(json_eq(original, key(c.event, "schedule")));  // passes by construction: Values are immutable
            EXPECT_TRUE(json_eq(owned, test::own_schedule_ceilings(owned, text("ladder"))));
            for (const char* name : {"trace", "hit", "sneak", "stopInputs", "climbWindow"})
                EXPECT_TRUE(json_eq(key(owned, name), key(original, name))) << name;
            const Value profile = key(c.choice, "profile");
            const auto [contacts, units] = test::own_ceiling_contacts(items(key(profile, "contactEvents")),
                                                                items(key(c.choice, "units")));
            const auto again = test::own_ceiling_contacts(contacts, units);
            EXPECT_TRUE(json_eq(array({array(contacts), array(units)}), array({array(again.first), array(again.second)})));
            Array ceilings;
            for (const Value& contact : contacts)
                if (is(key(contact, "axis"), "Y")) ceilings.push_back(contact);
            EXPECT_EQ(beginning ? 1u : 2u, ceilings.size());
            bool owned_ceilings = true;
            for (const Value& contact : ceilings)
                owned_ceilings = owned_ceilings && is(key(contact, "role"), "ceiling") &&
                                 is(key(contact, "effect"), "ladder_ceiling");
            EXPECT_TRUE(owned_ceilings);
            std::size_t effects = 0;
            for (const Value& u : units)
                if (const Value* e = get(fields(u), "effects")) effects += items(*e).size();
            EXPECT_EQ(ceilings.size(), effects);
            bool climbing = true;
            for (const Value& u : units) climbing = climbing && is(key(u, "type"), "ladder_climb");
            EXPECT_TRUE(climbing);
        }
}

TEST(LadderCeilingTests, OnlyClimbingSuccessorsAreAcceptedAndStopsStayInsideClimbing) {
    const Array roof = items(json("[[-1, 4, -1, 1, 5, 1]]"));
    const Value contact = ceiling_contact(roof, test::ceiling_options(roof).at(0), 0);
    const Value first = json(R"({"type": "ladder_climb", "start": 0, "end": 1, "hitInputs": [], "stopInputs": [0]})");
    const std::vector<std::optional<std::string>> kinds{"normal", "stepping", "ceiling", "ladder_fall", std::nullopt};
    for (const auto& kind : kinds) {
        SCOPED_TRACE(kind ? *kind : "null");
        Array units{first};
        if (kind)
            units.push_back(object({{"type", text(*kind)}, {"start", integer_value(1)}, {"end", integer_value(2)}}));
        EXPECT_THROW(test::own_ceiling_contacts({contact}, units), std::invalid_argument);
    }
    Object longer = fields(first);
    put(longer, "end", integer_value(2));
    put(longer, "stopInputs", json("[0, 1]"));
    const auto [contacts, units] = test::own_ceiling_contacts({contact}, {object(longer)});
    EXPECT_TRUE(json_eq(text("ladder_climb"), key(contacts.at(0), "successorType")));
    EXPECT_TRUE(json_eq(json("[]"), key(units.at(0), "hitInputs")));
    EXPECT_TRUE(json_eq(json("[0, 1]"), key(units.at(0), "stopInputs")));
    EXPECT_THROW(test::own_ceiling_contacts(contacts, {json(R"({"type": "normal", "start": 0, "end": 2})")}),
                 std::invalid_argument);
}

TEST(LadderCeilingTests, ActualClipAndUnclippedEndpointStopsProduceDistinctHeights) {
    std::vector<std::tuple<bool, bool, Value>> traces;
    for (const bool b : {false, true})
        for (const bool e : {false, true}) traces.emplace_back(b, e, key(key(climbing_case(b, e).event, "schedule"), "trace"));
    const auto trace_of = [&](bool b, bool e) -> const Value& {
        for (const auto& [tb, te, t] : traces)
            if (tb == b && te == e) return t;
        throw std::out_of_range("missing");
    };
    const double plane = 4 - f32(1.8);
    const double carry1 = (kClimbCarry - .08) * f32(.98);
    const double carry2 = (carry1 - .08) * f32(.98);
    for (const auto& [beginning, ending, t] : traces) {
        SCOPED_TRACE(std::string("beginning=") + (beginning ? "1" : "0") + " ending=" + (ending ? "1" : "0"));
        const double low = beginning ? plane + kRestCarry : plane;
        const double y3 = low + kClimbCarry;
        const std::vector<double> expected{2, plane, low, y3, y3 + (ending ? carry1 : kClimbCarry)};
        const Array& position = items(key(t, "position"));
        for (std::size_t i = 0; i < std::min(position.size(), expected.size()); ++i)
            EXPECT_TRUE(almost_equal(number(position[i]), expected[i])) << i;
        const Array& velocity = items(key(t, "velocity"));
        EXPECT_TRUE(json_eq(real(beginning ? kRestCarry : kClimbCarry), velocity.at(1)));
        EXPECT_TRUE(json_eq(real(kClimbCarry), velocity.at(2)));
        EXPECT_TRUE(json_eq(real(ending ? carry1 : kClimbCarry), velocity.at(3)));
        EXPECT_TRUE(json_eq(real(ending ? carry2 : carry1), velocity.at(4)));
        EXPECT_TRUE(json_eq(array(flags({!beginning, true, !ending, false})), key(t, "climbRefreshed")));
        bool sneaking = false;
        for (const Value& s : items(key(t, "sneak"))) sneaking = sneaking || is_truthy(s);
        EXPECT_FALSE(sneaking);
    }
    const auto last = [](const Value& t) {
        const Array& p = items(key(t, "position"));
        if (p.empty()) throw std::out_of_range("empty");
        return number(p.back());
    };
    EXPECT_LT(last(trace_of(false, true)), last(trace_of(false, false)));
    EXPECT_LT(last(trace_of(true, false)), last(trace_of(false, false)));
}

TEST(LadderCeilingTests, RepeatedPredictionIncludesPrefixesAndRejectsLastClimbInput) {
    const Value schedule = key(climbing_case().event, "schedule");
    const Value box = json("[-1, 4, -1, 1, 5, 1]");
    const auto offsets = [](const Array& sequences) {
        Array out;
        for (const Value& sequence : sequences) {
            Array row;
            for (const Value& c : items(sequence)) row.push_back(key(c, "offset"));
            out.push_back(array(row));
        }
        return array(out);
    };
    const Array sequences =
        test::predict_ceiling_sequences({box}, schedule, test::ceiling_options({box}).at(0), 0, std::nullopt);
    EXPECT_TRUE(json_eq(json("[[0, 1, 2], [0], [0, 1]]"), offsets(sequences)));
    EXPECT_TRUE(json_eq(json("[[1, 2], [1]]"),
                      offsets(test::predict_ceiling_sequences({box}, schedule, test::ceiling_options({box}).at(0), 1, 3))));
    bool before_last = true;
    for (const Value& s : sequences)
        for (const Value& c : items(s)) before_last = before_last && !json_equal(key(c, "offset"), integer_value(3));
    EXPECT_TRUE(before_last);
    const Value generated = test::contact_variants({box}, 4, {schedule, schedule}, 0, std::nullopt, {}, 32, 1, {});
    std::vector<ContactSignature> signatures;
    for (const Value& s : items(key(generated, "variants"))) signatures.push_back(test::contact_signature(items(s)));
    EXPECT_EQ(signatures.size(), std::set<ContactSignature>(signatures.begin(), signatures.end()).size());
    bool three_ceilings = false;
    for (const Value& s : items(key(generated, "variants"))) {
        bool all_y = true;
        for (const Value& c : items(s)) all_y = all_y && is(key(c, "axis"), "Y");
        three_ceilings = three_ceilings || (items(s).size() == 3 && all_y);
    }
    EXPECT_TRUE(three_ceilings);
}

TEST(LadderCeilingTests, NeutralCeilingProviderPreservesProvenanceAndExistingNormalContacts) {
    const Value box = json("[-1, 4, -1, 1, 5, 1]");
    const Array shared = test::ceiling_opportunities({box}, 2);
    const Array old = test::contact_opportunities({box}, 2, true, false);
    EXPECT_TRUE(json_eq(array(old), array(shared)));
    const Value edited = replaced(shared.at(0), {"boxes", "0", "0"}, integer_value(-2));
    EXPECT_TRUE(json_eq(integer_value(-1), items(box).at(0)));  // passes by construction: Values are immutable
    const Value plain = old.at(0);
    EXPECT_TRUE(json_eq(array({plain}),
                      array(test::own_ceiling_contacts({plain}, {json(R"({"type": "normal", "start": 0, "end": 2})")})
                                .first)));
    (void)edited;
}

TEST(LadderCeilingTests, RegenerationOwnsTheChangedExitAndRejectsDirectFallSuccessor) {
    const Value request = json(R"({"version": 1, "initial": {"position": 0.8, "velocity": )" +
                               float_text(kClimbCarry) + R"(, "onGround": false},
        "region": {"minY": 0, "maxY": 1}, "entries": [{"family": "front", "firstCandidateState": 0}],
        "finishAtExit": true, "entryDelay": 0, "exitKinds": ["top"], "maxInputs": 5,
        "maxSchedules": 1000, "maxSkeletons": 2000, "maxMaskWork": 30000})");
    const Value generated = test::generate_ladder_schedules(request);
    const Value baseline = key(generated, "schedules");
    const Value box = array({integer_value(-1), real(.95 + f32(1.8)), integer_value(-1), integer_value(2), real(3.5),
                             integer_value(2)});
    const Value mixed = test::mixed_schedule_pool(request, {box}, items(baseline), 16, 3, {});
    std::optional<Value> found;
    for (const Value& s : items(key(mixed, "schedules"))) {
        if (found || !json_equal(key(s, "exitState"), integer_value(3))) continue;
        bool sneaking = false;
        for (const Value& v : items(key(s, "sneak"))) sneaking = sneaking || is_truthy(v);
        if (sneaking) continue;
        Array labels;
        for (const Value& e : items(key(s, "contactEvents"))) labels.push_back(array({key(e, "offset"), key(e, "axis")}));
        if (json_equal(array(labels), json(R"([[1, "Y"]])"))) found = s;
    }
    ASSERT_TRUE(found) << "not found";
    const Value schedule = *found;
    EXPECT_TRUE(json_eq(integer_value(1), key(items(key(schedule, "ladderCeilingEvents")).at(0), "offset")));
    EXPECT_TRUE(json_eq(text("ladder_climb"), key(items(key(schedule, "ladderCeilingEvents")).at(0), "successorType")));
    EXPECT_TRUE(json_eq(real(kClimbCarry), items(key(key(schedule, "trace"), "velocity")).at(2)));
    const Array phases = test::ladder_units(fields(schedule), kNull);
    bool climbing = false;
    for (const Value& u : phases)
        climbing = climbing || (is(key(u, "type"), "ladder_climb") && as_int(key(u, "start")) <= 2 &&
                                2 < as_int(key(u, "end")));
    EXPECT_TRUE(climbing);
    Array events = items(key(schedule, "contactEvents"));
    events.push_back(ceiling_contact({box}, test::ceiling_options({box}).at(0), 2));
    const Value changed = object(with(fields(schedule), "contactEvents", array(events)));
    EXPECT_THROW(test::own_schedule_ceilings(changed, kNull), std::invalid_argument);
}

// movement_choice_value builds the choices; replay traces the ladder schedule with ladder flags [true, false].
TEST(LadderCeilingTests, ComposedEntryCeilingTransfersOwnershipWithoutDuplicateContactOrEffect) {
    const Value initial = object({{"position", integer_value(1)}, {"velocity", real(kRestCarry)}, {"onGround", boolean(true)},
                                  {"previousHorizontalCollision", boolean(false)}});
    const Value box = json("[1, 0, 0, 2, 3, 1]");
    const Value wall = object({{"offset", integer_value(0)}, {"axis", text("X")},
                               {"direction", integer_value(1)}, {"plane", real(.7)}, {"boxes", array({box})},
                               {"regions", array({test::face_region(items(box), 0, 1e-6)})},
                               {"role", text("contact")}});
    const Array roof = items(json("[[-1, 3, -1, 2, 4, 2]]"));
    const Value ceiling = ceiling_contact(roof, test::ceiling_options(roof).at(0), 0);
    ChoiceParts parts;
    parts.finite = contact_events_from_value(array({wall, ceiling}));
    VerticalContact contact;
    contact.state = 1;
    contact.plane = num(key(ceiling, "plane"));
    contact.direction = 1;
    parts.vertical = {contact};
    const ScalarState start{true, 1., false, kRestCarry};
    const auto approach = event_choice(GenerationContext{}, MovementType::ceiling, start, 1, true, parts);
    ASSERT_TRUE(approach.has_value());
    const std::optional<Program> program = append_choice(empty_program(initial), *approach);
    ASSERT_TRUE(program.has_value());
    const Value before = to_value(*program);
    const ScalarState climbing = boundary_state(*program, true);
    const Value state = object({{"position", value(climbing.position)}, {"velocity", value(climbing.velocity)},
                                {"onGround", boolean(climbing.on_ground)},
                                {"previousHorizontalCollision", boolean(climbing.previous_horizontal_collision)}});
    EXPECT_TRUE(json_eq(real(kClimbCarry), key(state, "velocity")));
    TraceArgs replay;  // ladder flags [true, false]
    replay.jump = json("[null]");
    replay.contacts = json("[]");
    replay.stop_on_landing = false;
    const Value traced = trace(state, json("[true, false]"), json("[false]"), json("[false]"), replay);
    Object event = fields(json(R"({"column": {"id": "entry", "x": 0, "z": 0, "minY": 1, "maxY": 2},
        "wall": {"mode": "fall_only", "axis": "X", "direction": 1, "plane": 0.5, "parts": []},
        "entryFace": {"family": "side", "channel": "side:Z:-1", "axis": "Z", "direction": -1, "plane": 0},
        "exitFace": {"axis": "Z", "direction": 1, "plane": 1}})"));
    Object schedule = fields(json(R"({"entryFamily": "side", "entryChannel": "side:Z:-1", "entryDelay": 0,
                                      "ticks": 1, "entryState": 0, "exitState": 1, "exitKind": "side", "hit": [false],
                                      "sneak": [false], "ladderTicks": [true, false], "contactEvents": [],
                                      "postExitTicks": 0, "firstClampedInput": 0, "exitInput": 0,
                                      "lastClimbEligibleInput": null})"));
    put(schedule, "trace", traced);
    put(event, "schedule", object(schedule));
    const Value child = test::movement_choice_value(
        MovementType::ladder_fall, state, traced, {},
        items(json(R"([{"type": "ladder_fall", "start": 0, "end": 1, "occupiedStates": [0, 1], "sneakInputs": []}])")),
        {object(event)});
    ASSERT_FALSE(is_null(child));
    const std::optional<Program> combined = append_choice(*program, choice_from_value(child));
    ASSERT_TRUE(combined.has_value());
    // append_choice takes the program by const reference, so this mutation check passes by construction.
    EXPECT_TRUE(json_eq(before, to_value(*program)));
    const Value c = to_value(*combined);
    const Value profile = key(c, "profile");
    EXPECT_TRUE(json_eq(json("[false, true, false]"), key(profile, "ladderTicks")));
    EXPECT_TRUE(json_eq(real(kClimbCarry), items(key(profile, "velocity")).at(1)));
    EXPECT_TRUE(json_eq(key(ceiling, "plane"), items(key(profile, "position")).at(1)));
    std::size_t vertical = 0;
    for (const Value& e : items(key(profile, "contactEvents"))) vertical += as_text(key(e, "axis")) == "Y";
    EXPECT_EQ(1u, vertical);
    const Value unit = items(key(profile, "generatedUnits")).at(0);
    EXPECT_TRUE(json_eq(json(R"("ladder_climb")"), key(unit, "type")));
    Array effects;
    for (const Value& e : items(key(unit, "effects"))) effects.push_back(key(e, "type"));
    EXPECT_TRUE(json_eq(json(R"(["ladder_ceiling"])"), array(effects)));
    const Value events = key(key(items(key(c, "ladderEvents")).at(0), "schedule"), "ladderCeilingEvents");
    EXPECT_TRUE(json_eq(json(R"("entry")"), key(items(events).at(0), "ownerRegion")));
}

TEST(LadderCeilingTests, SecondLadderContactEffectsAndScheduleOffsetsAgreeAfterRetiming) {
    const Value evidence = current_events(read_json(fixture_path("contact-combinations/appended-ladder-ceiling.json")));
    const Value route = key(evidence, "route");
    Program program = empty_program(key(route, "initial"));
    std::int64_t cut = 0;
    for (const Value& source : items(key(route, "ladderEvents"))) {
        Array contacts;
        const std::int64_t exit = as_int(key(key(source, "schedule"), "exitState"));
        for (const Value& c : items(key(route, "contactEvents")))
            if (cut <= as_int(key(c, "offset")) && as_int(key(c, "offset")) < exit) contacts.push_back(c);
        const Value event = replaced(source, {"schedule", "contactEvents"}, array(contacts));
        const Value choice = test::ladder_event_choice(event, cut);
        EXPECT_FALSE(is_null(choice));
        const Value local_events = key(key(items(key(choice, "ladderEvents")).at(0), "schedule"), "ladderCeilingEvents");
        std::optional<Program> next = append_choice(program, choice_from_value(choice));
        ASSERT_TRUE(next.has_value());
        program = std::move(*next);
        ASSERT_FALSE(program.ladder_events.empty());
        Array shifted, global;
        for (const Value& e : items(local_events)) shifted.push_back(integer_value(as_int(key(e, "offset")) + cut));
        for (const ContactEvent& e : program.ladder_events.back().schedule.ladder_ceiling_events.value())
            global.push_back(integer_value(e.offset));
        EXPECT_TRUE(json_eq(array(shifted), array(global)));
        cut = program.profile.duration;
    }
    const Value p = to_value(program);
    Array owned;
    for (const Value& c : items(key(key(p, "profile"), "contactEvents")))
        if (json_equal(get_or_null(fields(c), "effect"), text("ladder_ceiling"))) owned.push_back(c);
    Array owned_offsets;
    for (const Value& c : owned) owned_offsets.push_back(key(c, "offset"));
    EXPECT_TRUE(json_eq(json("[20]"), array(owned_offsets)));
    Array effects;
    for (const Value& u : items(key(key(p, "profile"), "generatedUnits")))
        if (const Value* e = get(fields(u), "effects"))
            for (const Value& effect : items(*e))
                if (is(key(effect, "type"), "ladder_ceiling")) effects.push_back(effect);
    Array starts;
    for (const Value& e : effects) starts.push_back(key(e, "start"));
    EXPECT_TRUE(json_eq(json("[20]"), array(starts)));
    EXPECT_TRUE(json_eq(key(owned.at(0), "ownerRegion"), key(effects.at(0), "region")));
    const Value shifted = test::shifted_unit(effects.at(0), 7);
    EXPECT_TRUE(json_eq(integer_value(27), key(shifted, "start")));
    EXPECT_TRUE(json_eq(json(R"({"hit": 28, "nextClimb": 28})"), key(shifted, "anchors")));
}

// ---- saved ladder ceiling examples (no IPOPT)

TEST(LadderCeilingNumericalTests, SavedExamplesMatchFixtureAndPassScalarAndSharedSceneAcceptance) {
    for (const char* name : {"continuous", "beginning-stop", "end-stop", "both-stops"}) {
        SCOPED_TRACE(name);
        const Value evidence = read_json(fixture_path(std::string("ladder-climbing-ceiling/") + name + ".json"));
        EXPECT_EQ(as_text(key(evidence, "fixtureSha256")), file_sha256(recorded(as_text(key(evidence, "fixture")))));
        const Problem prepared = prepare_problem(key(evidence, "problem"));
        const Value problem = to_value(prepared);
        const Value candidate = key(evidence, "candidate");
        const Value checked = to_value(validate(prepared, nums(key(candidate, "yaw"))));
        EXPECT_TRUE(is_truthy(key(checked, "feasible")));
        for (const char* field : {"positions", "velocity", "y", "vy", "onGround"})
            EXPECT_TRUE(json_eq(key(checked, field), key(candidate, field))) << field;
        const Object vertical{{"vertical", key(problem, "vertical")}, {"y", key(checked, "y")},
                              {"vy", key(checked, "vy")}, {"onGround", key(checked, "onGround")}};
        EXPECT_TRUE(is_truthy(key(test::geometry_check(key(evidence, "geometry"), test::evidence_plan(key(evidence,
                                                       "plan")), fields(candidate),
                                                 vertical, compiler(), 5),
                                  "feasible")));
        EXPECT_TRUE(json_eq(integer_value(is_truthy(key(evidence, "endStop")) ? 10 : 12), key(key(evidence, "plan"), "ticks")));
    }
}

}  // namespace
}  // namespace pkc
