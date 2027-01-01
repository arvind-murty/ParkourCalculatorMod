#include "pkc/coefficients.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <optional>
#include <string>
#include <type_traits>
#include <vector>

#include <gtest/gtest.h>

#include "coefficient_records.hpp"
#include "support/values.hpp"

namespace pkc {
namespace {

using test::expected;
using test::identical;
using test::key;

// compile_coefficients replies exactly as recorded: random shared requests (seed 7), legacy requests around the forward
// tolerance (seed 3) and invalid requests, each with its reply or error message (a malformed request's from decoding).
TEST(CoefficientCompilerTests, RequestsReplyAsRecorded) {
    const Value g = expected("coefficients");
    int replies = 0, errors = 0, index = 0;
    const auto decoded = [](const Value& row) {
        return codec::from_value<CoefficientRequest>(key(row, "request"), "request");
    };
    for (const Value& row : items(key(g, "requests"))) {
        SCOPED_TRACE("request " + std::to_string(index++));
        if (const Value* error = get(fields(row), "error")) {
            try {
                compile_coefficients(decoded(row));
                ADD_FAILURE() << "no error; expected " << as_text(*error);
            } catch (const std::invalid_argument& raised) {
                EXPECT_EQ(as_text(*error), raised.what());
            }
            ++errors;
            continue;
        }
        EXPECT_TRUE(identical(key(row, "reply"), codec::encode(compile_coefficients(decoded(row)))));
        ++replies;
    }
    EXPECT_GT(replies, 0);
    EXPECT_GT(errors, 0);
}

// A schedule's ticks from a cut on, continued from the compiled movement of a schedule that shares the ticks before the
// cut (the approach's), compile exactly as the whole schedule does there: sprint lost to a wall hit before the cut, a
// wall hit at the cut, a jump on the cut, a jump held across the cut.
TEST(CoefficientCompilerTests, ContinuedSchedulesCompileAsTheWhole) {
    struct Case {
        std::string name;
        std::vector<bool> grounded, jump;
        std::vector<ContactState> contacts;
        std::int64_t start;  // the continued request's first tick
        std::optional<std::vector<PressedTick>> pressed = {};
    };
    const std::int64_t cut = 4;
    const std::vector<bool> run(8, true), off = {true, true, true, true, true, false, false, false};
    const std::vector<bool> none(8, false);
    const std::vector<Case> cases{
        {"sprint lost before the cut", run, none, {{3, 0}}, cut},
        {"wall hit at the cut", run, none, {{4, 0}}, cut},
        {"jump on the cut", off, {false, false, false, false, true, false, false, false}, {{6, 0}}, cut},
        {"jump held across the cut", run, {false, false, true, true, true, false, false, false}, {}, 2},
        {"weaker keys around the cut", off, {false, false, false, false, true, false, false, false}, {}, cut,
         {{{3, WeakerPress::no_sprint}, {4, WeakerPress::no_sprint}}}},
    };
    const auto from = [](const auto& values, std::int64_t first) {
        return std::vector<typename std::decay_t<decltype(values)>::value_type>(values.begin() + first, values.end());
    };
    for (const Case& c : cases) {
        SCOPED_TRACE(c.name);
        // Sprinting coming in, so a sprint lost before the cut is the head's to carry.
        const CoefficientRequest request{c.grounded, c.jump, InputPolicy{.98, 0., true, true, true}, true, c.contacts,
                                         {}, false, c.pressed};
        const Coefficients whole = compile_coefficients(request);
        // The head runs on without jumping or hitting anything past the cut.
        CoefficientRequest other = request;
        for (std::size_t t = cut; t < other.jump.size(); ++t) other.jump[t] = false;
        other.contacts.clear();
        if (other.pressed_ticks)
            other.pressed_ticks->erase(std::remove_if(other.pressed_ticks->begin(), other.pressed_ticks->end(), [&](const PressedTick& p) { return p.input >= cut; }),
                                       other.pressed_ticks->end());
        for (const ContactState& contact : request.contacts)
            if (contact.state <= cut) other.contacts.push_back(contact);
        const CompiledMovement head = compile_coefficients(other).movement.value();
        const auto [continued, start] = continued_request(request, head, cut);
        EXPECT_EQ(c.start, start);
        const Coefficients tail = compile_coefficients(continued);
        const std::int64_t skip = cut - start;
        EXPECT_EQ(from(whole.magnitude, cut), from(tail.magnitude, skip));
        EXPECT_EQ(from(whole.friction, cut), from(tail.friction, skip));
        EXPECT_EQ(from(whole.base, cut), from(tail.base, skip));
        const CompiledMovement &w = whole.movement.value(), &t = tail.movement.value();
        EXPECT_EQ(from(w.sprinting, cut), from(t.sprinting, skip));
        EXPECT_EQ(from(w.air_sprinting, cut), from(t.air_sprinting, skip));
        EXPECT_EQ(from(w.horizontal_collision, cut), from(t.horizontal_collision, skip));
        EXPECT_EQ(from(w.move_forward, cut), from(t.move_forward, skip));
    }
}

// Weaker keys on one tick on the ground: S+A pushes like W+A without the sprint, faced a quarter turn off it, and also takes the
// sprint from an air tick right behind it, from nothing else. A strafe jump is the sprint's boost and a run tick's push 45 degrees
// off it.
TEST(CoefficientCompilerTests, WeakerKeysChangeTheirTickAndTheAirTickRightBehind) {
    CoefficientRequest request;
    request.grounded = {true, true, true, false, false}, request.jump = {false, false, true, false, false};
    request.inputs = InputPolicy{.98, 0., true, true, true}, request.shared_movement = true;
    const Coefficients plain = compile_coefficients(request);
    const auto with = [&](std::int64_t input, WeakerPress press) {
        CoefficientRequest pressed = request;
        pressed.pressed_ticks = {{input, press}};
        Coefficients out = compile_coefficients(pressed);
        EXPECT_EQ(plain.friction, out.friction);
        return out;
    };
    const double run = plain.magnitude[1], jump = plain.magnitude[2], air = plain.magnitude[3];

    const Coefficients slow = with(1, WeakerPress::no_sprint);
    EXPECT_FLOAT_EQ(run / 1.3, slow.magnitude[1]);
    EXPECT_DOUBLE_EQ(plain.base[1] - M_PI / 2, slow.base[1]);
    for (const std::size_t t : {0, 2, 3, 4}) EXPECT_EQ(plain.magnitude[t], slow.magnitude[t]) << t;

    const Coefficients low = with(2, WeakerPress::no_sprint);
    EXPECT_EQ(slow.magnitude[1], low.magnitude[2]);
    EXPECT_FLOAT_EQ(air / 1.3, low.magnitude[3]);
    for (const std::size_t t : {0, 1, 4}) EXPECT_EQ(plain.magnitude[t], low.magnitude[t]) << t;

    // Right behind a wall hit they push the same, but for a jump's 0.098. The backward search counts on that: moves that only work
    // behind a hit go on with S+A on their first tick.
    const auto behind_a_hit = [&](std::int64_t state) {
        CoefficientRequest hit = request;
        hit.contacts = {{state, 0}};
        return compile_coefficients(hit);
    };
    EXPECT_EQ(slow.magnitude[1], behind_a_hit(1).magnitude[1]);
    EXPECT_NEAR(low.magnitude[2], behind_a_hit(2).magnitude[2], .0021);
    EXPECT_EQ(low.magnitude[3], behind_a_hit(2).magnitude[3]);

    const Coefficients strafed = with(2, WeakerPress::strafe_jump);
    const double boost = 0.2f, aside = run * std::sqrt(.5);
    EXPECT_NEAR(std::hypot(boost + aside, aside), strafed.magnitude[2], 1e-15);
    EXPECT_NEAR(M_PI / 2 - std::atan2(aside, boost + aside), strafed.base[2], 1e-12);
    EXPECT_LT(strafed.magnitude[2], jump);
    for (const std::size_t t : {0, 1, 3, 4}) EXPECT_EQ(plain.magnitude[t], strafed.magnitude[t]) << t;
}

}  // namespace
}  // namespace pkc
