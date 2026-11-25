// Shared helpers for the solver tests: JSON literals and fixtures as Values, and Python == with the first differing
// path, so a port of an assertEqual compares what the Python test compared.
#pragma once

#include <string>
#include <string_view>

#include <gtest/gtest.h>

#include "pkc/value.hpp"
#include "value_ops.hpp"

namespace pkc::test {

Value json(std::string_view text);                // a JSON literal, ints and floats kept apart
Value fixture(const std::string& relative_path);  // a file under standalone/tests/fixtures
// Python ==: numbers by value (1 == 1.0), dict keys unordered, lists elementwise.
testing::AssertionResult py_eq(const Value& expected, const Value& actual);
const Value& key(const Value& object, std::string_view name);  // object[name], throwing when absent

}  // namespace pkc::test
