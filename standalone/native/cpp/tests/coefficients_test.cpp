#include "pkc/coefficients.hpp"

#include <string>

#include <gtest/gtest.h>

#include "support/values.hpp"

namespace pkc {
namespace {

using test::golden;
using test::identical;
using test::key;

// Native compile_coefficients must reply exactly like the Python bridge's coefficient compile: the recorded requests
// are test_native_core's random shared requests (seed 7), its legacy requests around the forward tolerance (seed 3)
// and its invalid requests, each with the Python reply or error message.
TEST(CoefficientCompilerTests, RequestsReplyLikePython) {
    const Value g = golden("native_core/coefficients");
    int replies = 0, errors = 0, index = 0;
    for (const Value& row : items(key(g, "requests"))) {
        const Value& request = key(row, "request");
        SCOPED_TRACE("request " + std::to_string(index++));
        if (const Value* error = get(fields(row), "error")) {
            try {
                compile_coefficients(request);
                ADD_FAILURE() << "no error; Python raised " << as_text(*error);
            } catch (const std::invalid_argument& raised) {
                EXPECT_EQ(as_text(*error), raised.what());
            }
            ++errors;
            continue;
        }
        EXPECT_TRUE(identical(key(row, "reply"), compile_coefficients(request)));
        ++replies;
    }
    EXPECT_GT(replies, 0);
    EXPECT_GT(errors, 0);
}

}  // namespace
}  // namespace pkc
