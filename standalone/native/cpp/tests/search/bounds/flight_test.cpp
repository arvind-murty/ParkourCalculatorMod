#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include <gtest/gtest.h>

#include "search/anchors/guide_records.hpp"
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
#include "support/search.hpp"
#include "support/values.hpp"

namespace pkc {
namespace {

using test::json;
using test::key;
using test::json_eq;

const double kRestCarry = -kGravity * kYDrag;  // the vertical carry at rest

using test::with_field;
using test::current_events;

// setUpClass: the regression fixture, read once.
const Value& data() {
    static const Value d = current_events(test::fixture("regression/anchor-contexts.json.gz"));
    return d;
}

struct Real11 {
    Scene s;
    GuidePlan g;
    TransferBounds table;
    Value latches() const { return codec::encode(table); }  // every pair latched
};

// TransferTimeBoundTests.real11: the native transfer_bounds builds its own gate over its own compiler, so the test
// counts compiles through transfer_bound instead.
Real11 real11() {
    const Value& x = data();
    Scene s = prepare_scene(key(x, "request"));
    s.movement_search = with_field(s.movement_search.value(), "types", json(R"(["normal", "ceiling", "stepping"])"));
    const AnchorPolicy policy = codec::from_value<AnchorPolicy>(key(x, "policy"), "policy");
    const GuidePlan g = build_guides(route_domain_from_value(key(x, "domain")), policy);
    return {s, g, transfer_bounds(s, g, test::motion(key(x, "motion")))};
}

// A partial program with only the fields remaining_bound reads.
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
    std::vector<std::int64_t> ticks;
    bool all_hard = true;
    for (const auto& [name, row] : r.table.items) {
        ticks.push_back(row.ticks);
        all_hard = all_hard && row.assumption == "hard_transfer_without_stepping";
    }
    EXPECT_EQ((std::vector<std::int64_t>{9, 9, 10, 15, 9}), ticks);
    EXPECT_TRUE(all_hard);
    // The public transfer_bounds builds its own compiler, so the same pairs run through transfer_bound
    // (the per-pair bound transfer_bounds calls) on one gate over a counted Compiler.
    Compiler compiler(true);
    GateCache cache;
    Gate gate(std::make_shared<InteractionGate>(r.s), cache, compiler, 1);
    const std::vector<std::string>& anchors = r.g.anchors;
    for (std::size_t i = 0; i + 1 < anchors.size(); ++i)
        transfer_bound(r.s, r.g, anchors[i], anchors[i + 1], test::motion(key(data(), "motion")), gate, {});
    const Value summary = compiler.summary();
    const Value* calls = get(fields(key(summary, "calls")), "compile");
    EXPECT_EQ(0, calls ? std::get<std::int64_t>(calls->data) : 0) << "No ceiling has a height window in this pillar scene";
}

TEST(TransferTimeBoundTests, SumRemainingFlightsCombinesWithHorizontalUsingMaxAndRequiresLatches) {
    const Real11 r = real11();
    const MotionBound m = test::motion(key(data(), "motion"));
    Program p = partial("b3", 7.);
    const Value b = remaining_bound(r.g, 2, p, m, r.table, r.latches());
    EXPECT_TRUE(json_eq(json("34"), key(b, "verticalTicks")));
    EXPECT_TRUE(json_eq(json("34"), key(b, "remainingTicks")));
    EXPECT_EQ(72, 38 + std::get<std::int64_t>(key(b, "remainingTicks").data));
    EXPECT_TRUE(json_eq(json("0"), key(remaining_bound(r.g, 2, p, m, r.table, kNull), "verticalTicks")));
    p.terminal_support.value = "b4";
    p.profile.position = {flt(7.5)};
    EXPECT_TRUE(json_eq(json("24"), key(remaining_bound(r.g, 2, p, m, r.table, r.latches()), "verticalTicks")));
}

TEST(TransferTimeBoundTests, AirborneClockSubtractsPaidLaunchInputsWithoutFreezingAWitness) {
    const Real11 r = real11();
    const Program parent = program_from_value(key(key(key(data(), "contexts"), "b3->b4"), "parent"));
    GenerationContext ctx;  // maxInputs 3, threshold 0 (event_choice reads it)
    ctx.program = std::make_shared<const Program>(parent);
    ctx.state = boundary_state(parent);
    ctx.max_inputs = 3;
    ctx.threshold = flt(0.);
    const std::optional<MovementChoice> flight = event_choice(ctx, "normal", boundary_state(parent), 3, true, {});
    ASSERT_TRUE(flight.has_value());
    std::optional<Program> p = append_choice(parent, *flight);
    ASSERT_TRUE(p.has_value());
    const MotionBound motion = test::motion(key(data(), "motion"));
    const Value b = remaining_bound(r.g, 2, *p, motion, r.table, r.latches());
    EXPECT_EQ(31, p->profile.duration);
    EXPECT_TRUE(json_eq(json("31"), key(b, "verticalTicks")));  // 7 paid-flight residual + 15 + 9.
    CaseEvent grind;
    grind.input = 28;
    grind.type = "ceiling";
    grind.movement_case = "grind";
    p->profile.case_events.push_back(grind);
    EXPECT_TRUE(json_eq(json("24"), key(remaining_bound(r.g, 2, *p, motion, r.table, r.latches()), "verticalTicks")));
}

TEST(TransferTimeBoundTests, PreLandingEnclosureIncludesTheLastHorizontalMove) {
    const GuidePlan g =
        test::guide_plan(json(R"({"covers": {"s": [[0, 1, 0, 1, 1, 1]]}, "coverPhase": "pre_or_post"})"));
    const std::vector<double> cover =
        state_covers(g, "s", test::motion(json(R"({"movementAfterSupportCheck": 0.7})"))).at(0);
    EXPECT_EQ((std::vector<double>{-.7, 1, -.7, 1.7, 1, 1.7}), cover);
    EXPECT_TRUE(cover[0] <= 1.5 && 1.5 <= cover[3]);
    EXPECT_TRUE(state_covers(g, "s", MotionBound{}).empty());
}

using test::flat_scene;

// The flat scene with a ceiling block at `x` over the
// start-to-goal jump, and guides for that transfer.
std::pair<Scene, GuidePlan> transfer_ceiling_scene(double x) {
    Scene s = flat_scene();
    s.movement_search = with_field(s.movement_search.value(), "types", json(R"(["normal", "ceiling"])"));
    std::vector<Box>& solids = s.collision_scene.value().solids;
    const std::int64_t index = static_cast<std::int64_t>(solids.size());
    solids.push_back({flt(x), flt(2.9), whole(-2), flt(x + 1), flt(3.9), whole(2)});
    s.blocks.push_back({"ceiling", "ceiling", index, {flt(x), flt(x + 1), whole(-2), whole(2)}, flt(3.9)});
    const GuidePlan g = test::guide_plan(json(R"({"anchors": ["start", "goal"], "coverPhase": "pre_or_post", "covers": {
        "start": [[-2.3, 1, -2.3, 3.3, 1, 2.3]], "goal": [[4.7, 1, -1.3, 6.3, 1, 1.3]]}})"));
    return {s, g};
}

// One transfer_bound call on a fresh gate, with the compiler's compile calls.
struct Bound {
    Value result;
    std::int64_t compile_calls;
};
Bound bound_with_gate(const Scene& s, const GuidePlan& g, const MotionBound& motion) {
    Compiler compiler(true);
    GateCache cache;
    Gate gate(std::make_shared<InteractionGate>(s), cache, compiler, 1);
    const Value result = codec::encode(transfer_bound(s, g, "start", "goal", motion, gate, {}));
    const Value summary = compiler.summary();
    const Value* calls = get(fields(key(summary, "calls")), "compile");
    return {result, calls ? std::get<std::int64_t>(calls->data) : 0};
}

TEST(TransferTimeBoundTests, ReachableCeilingDisablesClockFarCeilingReusesSharedReachability) {
    for (const auto& [x, expected] : std::vector<std::pair<double, std::int64_t>>{{0., 0}, {15., 12}}) {
        SCOPED_TRACE(x);
        const auto [s, g] = transfer_ceiling_scene(x);
        const Bound b =
            bound_with_gate(s, g, test::motion(json(R"({"storedSpeedNorm": 0.4, "movementAfterSupportCheck": 0.8})")));
        EXPECT_TRUE(json_eq(integer_value(expected), key(b.result, "ticks")));
        EXPECT_TRUE(is_truthy(key(b.result, "ceilings")));
        EXPECT_EQ(1, b.compile_calls);
    }
}

TEST(TransferTimeBoundTests, NoOrdinaryProfileAndUnknownCeilingLaunchBoundsAreNotInfeasibility) {
    auto [s, g] = transfer_ceiling_scene(0.);
    Compiler compiler(true);
    GateCache cache;
    Gate service(std::make_shared<InteractionGate>(s), cache, compiler, 1);
    EXPECT_EQ(0, transfer_bound(s, g, "start", "goal", {}, service, {}).ticks);
    for (Support& b : s.blocks)
        if (b.id == "goal") {
            b.top = flt(4.);
            break;
        }
    const Value r = codec::encode(transfer_bound(s, g, "start", "goal", {}, service, {}));
    EXPECT_TRUE(json_eq(json(R"([0, "no_ordinary_profile"])"), array({key(r, "ticks"), key(r, "reason")})));
}

}  // namespace
}  // namespace pkc
