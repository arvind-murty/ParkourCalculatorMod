#include "pkc/movement/contacts.hpp"

#include <algorithm>
#include <cmath>
#include <functional>
#include <optional>
#include <stdexcept>
#include <set>
#include <string>
#include <utility>
#include <vector>

#include <gtest/gtest.h>

#include "pkc/canonical.hpp"
#include "pkc/movement/contact_combinations.hpp"
#include "pkc/movement/contact_profiles.hpp"
#include "pkc/movement/ladder/episodes.hpp"
#include "pkc/movement/ladder/schedules.hpp"
#include "pkc/movement/ladder/transfers.hpp"
#include "pkc/scene/ladders.hpp"
#include "pkc/scene/normalize.hpp"
#include "pkc/vertical.hpp"
#include "schema.hpp"
#include "support/values.hpp"

namespace pkc {
namespace {

using test::json;
using test::key;
using test::py_eq;

const double kBodyHeight = f32(1.8);           // scene/geometry.BODY_HEIGHT
const double kRestCarry = -kGravity * kYDrag;  // physics/vertical.REST_CARRY, which has no native constant

// tests/support/movement_contacts.small_request.
Value small_request() {
    Object request = fields(json(R"({"version": 1, "region": {"minY": 0, "maxY": 1},
        "entries": [{"family": "front", "firstCandidateState": 0}], "finishAtExit": true, "entryDelay": 0,
        "exitKinds": ["top"], "maxInputs": 5, "maxSchedules": 1000, "maxSkeletons": 2000, "maxMaskWork": 30000})"));
    put(request, "initial", object({{"position", real(.8)}, {"velocity", real(kClimbCarry)}, {"onGround", boolean(false)}}));
    return object(request);
}

Value with_field(const Value& row, const std::string& name, Value v) { return object(with(fields(row), name, std::move(v))); }

const Value& first_where(const Value& rows, const std::function<bool(const Value&)>& predicate) {
    for (const Value& r : items(rows))
        if (predicate(r)) return r;
    throw std::out_of_range("StopIteration");
}

// tests/support/ladder_composition.airborne_case: (scene, episodes, program).
struct AirborneCase {
    Value scene, episodes, program;
};

AirborneCase airborne_case() {
    Array cells;
    for (std::int64_t y = 0; y < 2; ++y) cells.push_back(array({integer_value(0), integer_value(y), integer_value(0)}));
    for (std::int64_t y = 0; y < 3; ++y) cells.push_back(array({integer_value(0), integer_value(y), integer_value(2)}));
    Object request = fields(json(R"({"version": 1, "sceneModel": "collision_boxes", "geometryBounds": [-8, -5, -8, 8, 12, 8],
        "blocks": [{"id": "start", "boxes": [[-1, 0, -1, 1, 1, 0]]}, {"id": "a", "boxes": [[1, 0, 0, 2, 2, 1]]},
                   {"id": "b", "boxes": [[1, 0, 2, 2, 3, 3]]}], "startBlock": "start", "goalBlock": "b",
        "maxJumps": 1, "maxRunTicksPerJump": 0, "maxTotalRunTicks": 0, "maxContactCombinations": 0})"));
    put(request, "initial", object({{"position", json("[0.6, 1, -0.2]")},
                                    {"velocity", array({real(.1), real(kRestCarry), real(.3)})}}));
    put(request, "climbableCells", array(cells));
    const Value scene = prepare_scene(object(request));
    const Value columns = ladder_columns(array(cells));
    const Value collision = key(scene, "collisionScene");
    const Value solids = key(collision, "solids");
    Array walls;
    for (const Value& c : items(columns)) {
        const Value candidates = climb_walls(c, solids);
        walls.push_back(first_where(candidates, [](const Value& w) {
            return as_text(key(w, "axis")) == "X" && as_int(key(w, "direction")) == 1;
        }));
    }
    struct Leg {
        std::size_t index;
        std::int64_t entry, leave, hit_from, hit_to;
    };
    Array episodes;
    for (const Leg& leg : {Leg{0, 1, 6, 0, 5}, Leg{1, 11, 25, 10, 24}}) {
        const Value& col = items(columns).at(leg.index);
        const Value& wall = walls.at(leg.index);
        const Value channels = entry_channels(col, wall);
        const Value face = first_where(channels, [](const Value& f) {
            return as_text(key(f, "family")) == "side" && as_int(key(f, "direction")) == -1;
        });
        const Value exits = exit_faces(col, json("[0.7, 2.5]"));
        const Value exit_face = first_where(exits, [](const Value& f) {
            return as_text(key(f, "axis")) == "Z" && as_int(key(f, "direction")) == 1;
        });
        Array hits;
        for (std::int64_t h = leg.hit_from; h < leg.hit_to; ++h) hits.push_back(integer_value(h));
        episodes.push_back(object({{"column", col}, {"wall", wall}, {"entryState", integer_value(leg.entry)},
                                   {"exitState", integer_value(leg.leave)}, {"hitInputs", array(hits)},
                                   {"entryFace", face}, {"exitFace", exit_face}, {"exitKind", text("top")}}));
    }
    EpisodeOptions options;
    options.max_inputs = 60;
    const Value program = compose_ladder_episodes(integer_value(1), integer_value(3), array(episodes), options);
    return {scene, array(episodes), program};
}

Value ceiling(double x0, double y0, double z0, double x1, double y1, double z1) {
    return array({real(x0), real(y0), real(z0), real(x1), real(y1), real(z1)});
}

Value pool(const Value& request, const Array& solids, const Array& schedules, std::int64_t max_variants,
           std::int64_t max_events = 3) {
    return mixed_schedule_pool(request, solids, schedules, max_variants, max_events, ContactStops{});
}

Value variants(const Array& solids, std::int64_t horizon, std::int64_t max_variants, std::int64_t max_events = 3,
               const Array& existing = {}, const ContactStops& stops = {}) {
    return contact_variants(solids, horizon, {}, 0, std::nullopt, existing, max_variants, max_events, stops);
}

double number(const Value& v) { return num(v).value; }

Value event_axes(const Value& schedule) {  // [(e['offset'], e['axis']) for e in s['contactEvents']]
    Array out;
    for (const Value& e : items(key(schedule, "contactEvents"))) out.push_back(array({key(e, "offset"), key(e, "axis")}));
    return array(out);
}

Value prefix(const Value& list, std::size_t n) {
    const Array& all = items(list);
    return array(Array(all.begin(), all.begin() + static_cast<std::ptrdiff_t>(std::min(n, all.size()))));
}

// assertAlmostEqual: round(a - b, 7) == 0.
bool almost_equal(double a, double b) { return std::abs(a - b) < 0.5e-7; }

TEST(MovementContactTests, CeilingRegeneratesExitTimeInsteadOfRequiringOldExitToWork) {
    const Value request = small_request();
    const Value generated = generate_ladder_schedules(request);
    const Value baseline = key(generated, "schedules");
    EXPECT_TRUE(std::any_of(items(baseline).begin(), items(baseline).end(),
                            [](const Value& s) { return py_eq(json("2"), key(s, "exitState")); }));
    const Value c = ceiling(-1, .95 + kBodyHeight, -1, 2, 3.5, 2);
    const Value mixed = pool(request, {c}, items(baseline), 16);
    std::vector<Value> changed;
    for (const Value& s : items(key(mixed, "schedules"))) {
        bool sneak = false;
        for (const Value& v : items(key(s, "sneak"))) sneak = sneak || py_truthy(v);
        if (py_eq(json("3"), key(s, "exitState")) && !sneak && py_eq(json(R"([[1, "Y"]])"), event_axes(s))) changed.push_back(s);
    }
    ASSERT_FALSE(changed.empty()) << canonical_json(mixed);
    const Value trace = key(changed[0], "trace");
    const Value position = key(trace, "position");
    EXPECT_TRUE(almost_equal(number(items(position).at(2)), .95));
    EXPECT_GE(number(items(position).at(3)), 1);
    EXPECT_TRUE(py_truthy(items(key(trace, "climbRefreshed")).at(1)));
    EXPECT_TRUE(py_eq(real(kClimbCarry), items(key(trace, "velocity")).at(2)));
}

TEST(MovementContactTests, ContactAssistedEntryIsGeneratedEvenWithoutABaselineSchedule) {
    Object request = fields(small_request());
    put(request, "initial", with_field(at(request, "initial"), "velocity", real(.3)));
    Array entries = items(at(request, "entries"));
    entries.at(0) = with_field(entries.at(0), "firstCandidateState", integer_value(1));
    put(request, "entries", array(entries));
    const Value r = object(request);
    const Value generated = generate_ladder_schedules(r);
    EXPECT_TRUE(py_eq(json("[]"), key(generated, "schedules")));
    const Value c = ceiling(-1, .95 + kBodyHeight, -1, 2, 3.5, 2);
    const Value mixed = pool(r, {c}, {}, 16);
    const Value schedules = key(mixed, "schedules");
    EXPECT_TRUE(py_truthy(schedules)) << canonical_json(mixed);
    EXPECT_TRUE(std::any_of(items(schedules).begin(), items(schedules).end(), [](const Value& s) {
        const Value trace = key(s, "trace");
        bool y_at_zero = false;
        for (const Value& e : items(key(s, "contactEvents")))
            y_at_zero = y_at_zero || (as_text(key(e, "axis")) == "Y" && py_eq(json("0"), key(e, "offset")));
        return py_eq(json("1"), key(s, "entryState")) && number(items(key(trace, "position")).at(1)) < 1 && y_at_zero;
    }));
}

TEST(MovementContactTests, RepeatedCeilingClipsDuringClimbingAreGeneratedAsOneSequence) {
    Object request = fields(small_request());
    put(request, "region", json(R"({"minY": 0, "maxY": 2})"));
    put(request, "exitKinds", json(R"(["side"])"));
    put(request, "exitStates", json("[5]"));
    const Value r = object(request);
    const Value generated = generate_ladder_schedules(r);
    const Value baseline = key(generated, "schedules");
    const Value c = ceiling(-1, .95 + kBodyHeight, -1, 2, 3.5, 2);
    const Value mixed = pool(r, {c}, items(baseline), 16, 2);
    std::vector<Value> choices;
    for (const Value& s : items(key(mixed, "schedules"))) {
        std::size_t y = 0;
        for (const Value& e : items(key(s, "contactEvents"))) y += as_text(key(e, "axis")) == "Y";
        if (y >= 3) choices.push_back(s);
    }
    EXPECT_FALSE(choices.empty());
    EXPECT_TRUE(std::any_of(choices.begin(), choices.end(), [](const Value& s) {
        const Value trace = key(s, "trace");
        std::int64_t refreshed = 0;
        for (const Value& v : items(key(trace, "climbRefreshed"))) refreshed += py_truthy(v);
        return refreshed >= 3;
    }));
}

TEST(MovementContactTests, SmallSharedMaskBudgetCanEmitAValidRegeneratedSchedule) {
    const Value request = with_field(small_request(), "maxMaskWork", integer_value(128));
    const Value generated = generate_ladder_schedules(request);
    const Value baseline = key(generated, "schedules");
    const Value c = ceiling(-1, .95 + kBodyHeight, -1, 2, 3.5, 2);
    const Value mixed = pool(request, {c}, items(baseline), 8);
    EXPECT_TRUE(py_truthy(key(mixed, "schedules")));
    const Value generation = key(mixed, "generation");
    EXPECT_LE(number(key(generation, "maskWork")), 128);
}

TEST(MovementContactTests, SameConsecutiveAndIndependentContactsPreserveAllAxisTypes) {
    const Value box = json("[0, 2, 0, 1, 3, 1]");
    const Value result = variants({box}, 2, 256, 3);
    const Value all = key(result, "variants");
    auto axes_of = [](const Value& v) {
        std::set<std::string> out;
        for (const Value& e : items(v)) out.insert(as_text(key(e, "axis")));
        return out;
    };
    auto offsets_of = [](const Value& v) {
        std::set<std::int64_t> out;
        for (const Value& e : items(v)) out.insert(as_int(key(e, "offset")));
        return out;
    };
    for (const std::set<std::string>& axes : std::vector<std::set<std::string>>{
             {"X"}, {"Y"}, {"Z"}, {"X", "Y"}, {"X", "Z"}, {"Y", "Z"}, {"X", "Y", "Z"}})
        EXPECT_TRUE(std::any_of(items(all).begin(), items(all).end(),
                                [&](const Value& v) { return axes_of(v) == axes && offsets_of(v).size() == 1; }))
            << axes.size();
    EXPECT_TRUE(std::any_of(items(all).begin(), items(all).end(),
                            [&](const Value& v) { return offsets_of(v) == std::set<std::int64_t>{0, 1}; }));
    for (const char* axis : {"X", "Z"})
        EXPECT_TRUE(std::any_of(items(all).begin(), items(all).end(), [&](const Value& v) {
            for (const Value& e : items(v))
                if (as_text(key(e, "axis")) == axis && as_int(key(e, "direction")) == -1) return true;
            return false;
        }));
    Array events;
    for (const auto& [t, a] : std::vector<std::pair<std::int64_t, std::string>>{{0, "X"}, {4, "Z"}}) {
        const int index = a == "X" ? 0 : a == "Y" ? 1 : 2;
        events.push_back(object({{"leg", integer_value(0)}, {"offset", integer_value(t)}, {"axis", text(a)},
                                 {"plane", integer_value(0)}, {"direction", integer_value(1)}, {"boxes", array({box})},
                                 {"surface", kNull}, {"regions", array({expanded_face(items(box), index, flt(1e-6))})}}));
    }
    auto has_pair = [&](bool independent) {  // any(len(v) == 2 for v in contact_combinations(events, max_events=2, ...))
        ContactCombinations combinations(events, 2, 1000, {}, {}, independent);
        bool found = false;
        while (std::optional<Array> chosen = combinations.next()) found = found || chosen->size() == 2;
        return found;
    };
    EXPECT_FALSE(has_pair(false));
    EXPECT_TRUE(has_pair(true));
}

TEST(MovementContactTests, FinalAirSeedPreservesOriginalStateAndNeverInsertsAnotherJump) {
    const AirborneCase airborne = airborne_case();
    const Value events = key(airborne.program, "ladderEvents");
    const Value start = open_program(items(events).at(0));
    const Value seed = program_seed(start, 40);
    const Value trace = key(seed, "trace"), start_trace = key(start, "trace");
    EXPECT_TRUE(py_eq(key(start_trace, "position"), prefix(key(trace, "position"), 7)));
    EXPECT_TRUE(py_eq(key(start_trace, "velocity"), prefix(key(trace, "velocity"), 7)));
    const Value vertical = key(trace, "vertical");
    std::int64_t jumps = 0;
    for (const Value& v : items(key(vertical, "jumpVelocity"))) jumps += !is_null(v);
    EXPECT_EQ(1, jumps);
    const Value on_ground = key(trace, "onGround");
    bool grounded = false;
    for (std::size_t i = 1; i < items(on_ground).size(); ++i) grounded = grounded || py_truthy(items(on_ground)[i]);
    EXPECT_FALSE(grounded);
}

TEST(MovementContactTests, FinalAirContactRecomputesLandingWithoutMovingEarlierAnchors) {
    const AirborneCase airborne = airborne_case();
    const Value start = recompose(airborne.program, airborne.episodes, kNull, 48, kNull, kNull);
    const Value c = ceiling(.1, 3.07 + kBodyHeight, 2, 2, 5.2, 3);
    const Value finished = finish_programs(start, integer_value(3), {c}, 48, 8, 3, ContactStops{});
    const Value choices = key(finished, "programs");
    const Value& changed = first_where(choices, [](const Value& x) {
        const Value profile = key(x, "profile");
        return bool(py_eq(json(R"([[25, "Y"]])"), event_axes(profile)));
    });
    ASSERT_FALSE(items(choices).empty());
    const Value first_profile = key(items(choices).at(0), "profile");
    EXPECT_TRUE(py_eq(json("28"), key(first_profile, "duration")));
    const Value changed_profile = key(changed, "profile");
    EXPECT_TRUE(py_eq(json("27"), key(changed_profile, "duration")));
    EXPECT_TRUE(py_eq(airborne.episodes, key(changed, "episodes")));
    const Value trace = key(changed, "trace"), start_trace = key(start, "trace");
    EXPECT_TRUE(py_eq(key(start_trace, "position"), prefix(key(trace, "position"), 26)));
    EXPECT_TRUE(almost_equal(number(items(key(trace, "position")).at(26)), 3.07));
}

TEST(MovementContactTests, ExistingContactsAreRetainedAndConflictingNormalsAreNotEmitted) {
    const Value box = json("[0, 0, 0, 1, 1, 1]");
    const Value event = object({{"leg", integer_value(0)}, {"offset", integer_value(0)}, {"axis", text("X")},
                                {"plane", real(-.3)}, {"direction", integer_value(1)}, {"boxes", array({box})},
                                {"surface", kNull}, {"regions", array({expanded_face(items(box), 0, flt(1e-6))})},
                                {"role", text("contact")}});
    const Value result = variants({box}, 2, 64, 3, {event});
    const Value all = key(result, "variants");
    EXPECT_TRUE(py_truthy(all));
    for (const Value& selected : items(all)) {
        auto has = [&](std::int64_t direction) {
            for (const Value& e : items(selected))
                if (as_text(key(e, "axis")) == "X" && as_int(key(e, "offset")) == 0 && as_int(key(e, "direction")) == direction)
                    return true;
            return false;
        };
        EXPECT_TRUE(has(1));
        EXPECT_FALSE(has(-1));
    }
}

TEST(MovementContactTests, DisabledCancelledAndDeadlineGenerationAreExplicit) {
    EXPECT_TRUE(py_eq(json(R"("disabled")"), key(variants({}, 3, 0), "termination")));
    ContactStops cancelled;
    cancelled.cancelled = [] { return true; };
    EXPECT_TRUE(py_eq(json(R"("cancelled")"), key(variants({}, 3, 16, 3, {}, cancelled), "termination")));
    ContactStops late;
    late.deadline_passed = [] { return true; };  // deadline=time.monotonic()-1 has passed
    EXPECT_TRUE(py_eq(json(R"("deadline")"), key(variants({}, 3, 16, 3, {}, late), "termination")));
    const Value request = small_request();
    const Value saved = request;
    const Value result = pool(request, {}, {}, 0);
    EXPECT_TRUE(py_eq(json("[]"), key(result, "schedules")));
    // mixed_schedule_pool takes the request by const reference, so this mutation check passes by construction.
    EXPECT_TRUE(py_eq(saved, request));
}

}  // namespace
}  // namespace pkc
