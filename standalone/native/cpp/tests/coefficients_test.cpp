#include "pkc/coefficients.hpp"

#include <cstdint>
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
    };
    const std::int64_t cut = 4;
    const std::vector<bool> run(8, true), off = {true, true, true, true, true, false, false, false};
    const std::vector<bool> none(8, false);
    const std::vector<Case> cases{
        {"sprint lost before the cut", run, none, {{3, 0}}, cut},
        {"wall hit at the cut", run, none, {{4, 0}}, cut},
        {"jump on the cut", off, {false, false, false, false, true, false, false, false}, {{6, 0}}, cut},
        {"jump held across the cut", run, {false, false, true, true, true, false, false, false}, {}, 2},
    };
    const auto from = [](const auto& values, std::int64_t first) {
        return std::vector<typename std::decay_t<decltype(values)>::value_type>(values.begin() + first, values.end());
    };
    for (const Case& c : cases) {
        SCOPED_TRACE(c.name);
        // Sprinting coming in, so a sprint lost before the cut is the head's to carry.
        const CoefficientRequest request{c.grounded, c.jump, InputPolicy{.98, 0., true, true, true}, true, c.contacts,
                                         {}, false};
        const Coefficients whole = compile_coefficients(request);
        // The head runs on without jumping or hitting anything past the cut.
        CoefficientRequest other = request;
        for (std::size_t t = cut; t < other.jump.size(); ++t) other.jump[t] = false;
        other.contacts.clear();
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

}  // namespace
}  // namespace pkc
