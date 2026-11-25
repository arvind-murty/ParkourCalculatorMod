#include <optional>
#include <string>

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

// TransferTimeBoundTests.real11, without the counting Coefficients compiler: the native transfer_bounds builds its
// own gate over the native compiler.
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
    // The Python's c.calls == 0 ("No ceiling has a height window in this pillar scene") counts a mock compiler's
    // calls; the native transfer_bounds compiles from its own tables and has no such seam.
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

}  // namespace
}  // namespace pkc
