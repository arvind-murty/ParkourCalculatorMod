#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include <gtest/gtest.h>

#include "pkc/io/store.hpp"
#include "pkc/movement/contact_combinations.hpp"
#include "pkc/movement/generation.hpp"
#include "pkc/movement/normal.hpp"
#include "pkc/program.hpp"
#include "pkc/scene/normalize.hpp"
#include "pkc/scene/route.hpp"
#include "pkc/search/anchors/policy.hpp"
#include "pkc/search/application.hpp"
#include "pkc/search/bounds/remaining.hpp"
#include "pkc/vertical.hpp"
#include "schema.hpp"
#include "search/application_internal.hpp"
#include "search/bounds/remaining_internal.hpp"
#include "support/values.hpp"

namespace pkc {
namespace {

using test::json;
using test::key;
using test::py_eq;

const double kRestCarry = -kGravity * kYDrag;  // physics/vertical.REST_CARRY

Value with_field(const Value& row, const std::string& name, Value value) { return object(with(fields(row), name, value)); }

// tests/support/archived_events.current_events: archived contact and case events get `boxes` (and contacts
// `surface`/`regions`), profiles their `duration` name; returned as a converted copy.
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
            put(o, "surface", kNull);
            put(o, "regions", array({expanded_face(items(box), axis, flt(kSolverMargin))}));
        }
    }
    const Value* reason = get(o, "reason");
    if (reason && is_object(get_or_null(o, "block")) && !get(o, "region") &&
        (as_text(*reason) == "earlier_floor" || as_text(*reason) == "unplanned_stair")) {
        const Object& block = fields(at(o, "block"));
        if (get(block, "bounds") || get(block, "centerBounds") || get(block, "_derivedFootprint")) {
            const auto b = center_bounds(block);
            put(o, "region", array({value(b[0]), value(b[2]), value(b[1]), value(b[3])}));
        }
    }
    if (const Value* rows = get(o, "positionConstraints"); rows && is_list(*rows)) {
        bool landing = false;
        for (const Value& r : items(*rows))
            landing = landing || (is_object(r) && py_equal(get_or_null(fields(r), "name"), text("normal:landing")));
        if (landing) {
            const Value* owner_list = get(o, "constraintOwners");
            Array kept_rows, kept_owners;
            for (std::size_t i = 0; i < items(*rows).size(); ++i) {
                const Value& r = items(*rows)[i];
                if (py_equal(get_or_null(fields(r), "name"), text("normal:landing"))) continue;
                kept_rows.push_back(r);
                kept_owners.push_back(owner_list ? items(*owner_list).at(i) : integer_value(0));
            }
            const bool owned = owner_list != nullptr;
            put(o, "positionConstraints", array(kept_rows));
            if (owned) put(o, "constraintOwners", array(kept_owners));
        }
    }
    for (auto& [name, item] : o) item = current_events(item);
    return object(std::move(o));
}

// setUpClass: the regression fixture, read once.
const Value& data() {
    static const Value d = current_events(test::fixture("regression/anchor-contexts.json.gz"));
    return d;
}

struct Real11 {
    Value s, g, table;
};

// TransferTimeBoundTests.real11: the native transfer_bounds builds its own gate over its own compiler, so the test
// counts compiles through transfer_bound instead.
Real11 real11() {
    const Value& x = data();
    Value s = prepare_scene(key(x, "request"));
    s = with_field(s, "movementSearch", with_field(key(s, "movementSearch"), "types", json(R"(["normal", "ceiling", "stepping"])")));
    const Value g = build_guides(key(x, "domain"), key(x, "policy"));
    return {s, g, transfer_bounds(s, g, key(x, "motion"), kNull)};
}

// The partial program dict of the Python, as the typed fields remaining_bound reads.
Program partial(const std::string& support, double position) {
    Program p;
    p.terminal_support.value = support;
    p.profile.duration = 38;
    p.profile.grounded = {true};
    p.profile.position = {flt(position)};
    p.profile.velocity = {flt(kRestCarry)};
    return p;
}

TEST(TransferTimeBoundTests, Real11VerticalClocksNeedNoSteppingAbsenceOrNumericalSolve) {
    const Real11 r = real11();
    Array ticks;
    bool all_hard = true;
    for (const auto& [name, row] : fields(r.table)) {
        ticks.push_back(key(row, "ticks"));
        all_hard = all_hard && py_equal(key(row, "assumption"), text("hard_transfer_without_stepping"));
    }
    EXPECT_TRUE(py_eq(json("[9, 9, 10, 15, 9]"), array(ticks)));
    EXPECT_TRUE(all_hard);
    // c.calls == 0: the public transfer_bounds builds its own compiler, so the same pairs run through transfer_bound
    // (the per-pair bound transfer_bounds calls) on one gate over a counted Compiler.
    Compiler compiler(true);
    GateCache cache;
    Gate gate(std::make_shared<InteractionGate>(r.s), cache, compiler, 1);
    const Array& anchors = items(key(r.g, "anchors"));
    for (std::size_t i = 0; i + 1 < anchors.size(); ++i)
        transfer_bound(r.s, fields(r.g), as_text(anchors[i]), as_text(anchors[i + 1]), fields(key(data(), "motion")), gate, {});
    const Value summary = compiler.summary();
    const Value* calls = get(fields(key(summary, "calls")), "compile");
    EXPECT_EQ(0, calls ? std::get<std::int64_t>(calls->data) : 0) << "No ceiling has a height window in this pillar scene";
}

TEST(TransferTimeBoundTests, SumRemainingFlightsCombinesWithHorizontalUsingMaxAndRequiresLatches) {
    const Real11 r = real11();
    const Value& m = key(data(), "motion");
    Program p = partial("b3", 7.);
    const Value b = remaining_bound(r.g, 2, p, m, r.table, r.table);
    EXPECT_TRUE(py_eq(json("34"), key(b, "verticalTicks")));
    EXPECT_TRUE(py_eq(json("34"), key(b, "remainingTicks")));
    EXPECT_EQ(72, 38 + std::get<std::int64_t>(key(b, "remainingTicks").data));
    EXPECT_TRUE(py_eq(json("0"), key(remaining_bound(r.g, 2, p, m, r.table, kNull), "verticalTicks")));
    p.terminal_support.value = "b4";
    p.profile.position = {flt(7.5)};
    EXPECT_TRUE(py_eq(json("24"), key(remaining_bound(r.g, 2, p, m, r.table, r.table), "verticalTicks")));
}

TEST(TransferTimeBoundTests, AirborneClockSubtractsPaidLaunchInputsWithoutFreezingAWitness) {
    const Real11 r = real11();
    const Program parent = program_from_value(key(key(key(data(), "contexts"), "b3->b4"), "parent"));
    GenerationContext ctx;  // dict(scene=s, program=parent, maxInputs=3, threshold=0.); event_choice reads the threshold
    ctx.program = std::make_shared<const Program>(parent);
    ctx.state = boundary_state(parent);
    ctx.max_inputs = 3;
    ctx.threshold = flt(0.);
    const std::optional<MovementChoice> flight = event_choice(ctx, "normal", boundary_state(parent), 3, true, {});
    ASSERT_TRUE(flight.has_value());
    std::optional<Program> p = append_choice(parent, *flight);
    ASSERT_TRUE(p.has_value());
    const Value& motion = key(data(), "motion");
    const Value b = remaining_bound(r.g, 2, *p, motion, r.table, r.table);
    EXPECT_EQ(31, p->profile.duration);
    EXPECT_TRUE(py_eq(json("31"), key(b, "verticalTicks")));  // 7 paid-flight residual + 15 + 9.
    CaseEvent grind;
    grind.input = 28;
    grind.type = "ceiling";
    grind.movement_case = "grind";
    p->profile.case_events.push_back(grind);
    EXPECT_TRUE(py_eq(json("24"), key(remaining_bound(r.g, 2, *p, motion, r.table, r.table), "verticalTicks")));
}

TEST(TransferTimeBoundTests, PreLandingEnclosureIncludesTheLastHorizontalMove) {
    const Value g = json(R"({"covers": {"s": [[0, 1, 0, 1, 1, 1]]}, "coverPhase": "pre_or_post"})");
    const std::vector<double> cover = state_covers(g, "s", json(R"({"movementAfterSupportCheck": 0.7})")).at(0);
    EXPECT_EQ((std::vector<double>{-.7, 1, -.7, 1.7, 1, 1.7}), cover);
    EXPECT_TRUE(cover[0] <= 1.5 && 1.5 <= cover[3]);
    EXPECT_TRUE(state_covers(g, "s", json("{}")).empty());
}

// tests/support/checkpoint_guidance.flat_scene.
Value flat_scene() {
    return prepare_scene(json(R"({"version": 1, "sceneModel": "collision_boxes", "geometryBounds": [-10, -5, -10, 20, 12, 10],
        "initial": {"position": [0.5, 1, 0.5], "velocity": [0.25, -0.0784000015258789, 0], "yaw": -90},
        "startBlock": "start", "goalBlock": "goal", "maxWallHits": 0, "maxContactCombinations": 0,
        "blocks": [{"id": "start", "boxes": [[-2, 0, -2, 3, 1, 2]]}, {"id": "goal", "boxes": [[5, 0, -1, 6, 1, 1]]}],
        "movementSearch": {"types": ["normal"], "maxInputs": 30, "maxPrefixes": 96, "maxQueuedPrefixes": 128,
                           "maxChoicesPerType": 16}})"));
}

// tests/support/checkpoint_guidance.transfer_ceiling_scene(x): the flat scene with a ceiling block at `x` over the
// start-to-goal jump, and guides for that transfer.
std::pair<Value, Value> transfer_ceiling_scene(double x) {
    Object s = fields(flat_scene());
    put(s, "movementSearch", with_field(at(s, "movementSearch"), "types", json(R"(["normal", "ceiling"])")));
    const Value box = array({real(x), real(2.9), integer_value(-2), real(x + 1), real(3.9), integer_value(2)});
    Array solids = items(key(at(s, "collisionScene"), "solids"));
    const std::int64_t index = static_cast<std::int64_t>(solids.size());
    solids.push_back(box);
    put(s, "collisionScene", with_field(at(s, "collisionScene"), "solids", array(solids)));
    Array blocks = items(at(s, "blocks"));
    blocks.push_back(object({{"id", text("ceiling")}, {"sourceBlock", text("ceiling")}, {"solidIndex", integer_value(index)},
                             {"bounds", array({real(x), real(x + 1), integer_value(-2), integer_value(2)})},
                             {"top", real(3.9)}}));
    put(s, "blocks", array(blocks));
    const Value g = json(R"({"anchors": ["start", "goal"], "coverPhase": "pre_or_post", "covers": {
        "start": [[-2.3, 1, -2.3, 3.3, 1, 2.3]], "goal": [[4.7, 1, -1.3, 6.3, 1, 1.3]]}})");
    return {object(std::move(s)), g};
}

// One transfer_bound call on a fresh gate, with the compiler's compile calls (the Python's Coefficients().calls).
struct Bound {
    Value result;
    std::int64_t compile_calls;
};
Bound bound_with_gate(const Value& s, const Value& g, const Value& motion) {
    Compiler compiler(true);
    GateCache cache;
    Gate gate(std::make_shared<InteractionGate>(s), cache, compiler, 1);
    const Value result = transfer_bound(s, fields(g), "start", "goal", fields(motion), gate, {});
    const Value summary = compiler.summary();
    const Value* calls = get(fields(key(summary, "calls")), "compile");
    return {result, calls ? std::get<std::int64_t>(calls->data) : 0};
}

TEST(TransferTimeBoundTests, ReachableCeilingDisablesClockFarCeilingReusesSharedReachability) {
    for (const auto& [x, expected] : std::vector<std::pair<double, std::int64_t>>{{0., 0}, {15., 12}}) {
        SCOPED_TRACE(x);
        const auto [s, g] = transfer_ceiling_scene(x);
        const Bound b = bound_with_gate(s, g, json(R"({"storedSpeedNorm": 0.4, "movementAfterSupportCheck": 0.8})"));
        EXPECT_TRUE(py_eq(integer_value(expected), key(b.result, "ticks")));
        EXPECT_TRUE(py_truthy(key(b.result, "ceilings")));
        EXPECT_EQ(1, b.compile_calls);
    }
}

TEST(TransferTimeBoundTests, NoOrdinaryProfileAndUnknownCeilingLaunchBoundsAreNotInfeasibility) {
    auto [s, g] = transfer_ceiling_scene(0.);
    Compiler compiler(true);
    GateCache cache;
    Gate service(std::make_shared<InteractionGate>(s), cache, compiler, 1);
    EXPECT_TRUE(py_eq(json("0"), key(transfer_bound(s, fields(g), "start", "goal", {}, service, {}), "ticks")));
    Array blocks = items(key(s, "blocks"));
    for (Value& b : blocks)
        if (as_text(key(b, "id")) == "goal") {
            b = with_field(b, "top", real(4.));
            break;
        }
    s = with_field(s, "blocks", array(blocks));
    const Value r = transfer_bound(s, fields(g), "start", "goal", {}, service, {});
    EXPECT_TRUE(py_eq(json(R"([0, "no_ordinary_profile"])"), array({key(r, "ticks"), key(r, "reason")})));
}

}  // namespace
}  // namespace pkc
