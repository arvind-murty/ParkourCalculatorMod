#include "pkc/coefficients.hpp"

#include <string>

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

}  // namespace
}  // namespace pkc
