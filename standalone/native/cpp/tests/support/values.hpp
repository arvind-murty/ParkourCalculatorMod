// Shared helpers for the solver tests: JSON literals and fixtures as Values, and Python == with the first differing
// path, so a port of an assertEqual compares what the Python test compared.
#pragma once

#include <cstdint>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include <gtest/gtest.h>

#include "pkc/value.hpp"
#include "value_ops.hpp"

namespace pkc::test {

Value json(std::string_view text);                // a JSON literal, ints and floats kept apart
Value fixture(const std::string& relative_path);  // a file under standalone/tests/fixtures
// Python ==: numbers by value (1 == 1.0), dict keys unordered, lists elementwise.
testing::AssertionResult py_eq(const Value& expected, const Value& actual);
const Value& key(const Value& object, std::string_view name);  // object[name], throwing when absent
bool is(const Value& v, const char* expected);                 // Python v == expected, expected a str
// tests/support/checkpoint_guidance.timeless: the value without wall-clock fields (keys holding "econds", "timings").
Value timeless(const Value& value);

// A golden file of tools/goldens.py: tests/golden/<set>.json.gz's recorded value, its {"$float": ...} tags decoded.
Value golden(const std::string& set);
// The same canonical JSON (what test_native_core compared): int and float distinct, floats bit for bit, dict keys
// unordered; names the first differing path.
testing::AssertionResult identical(const Value& expected, const Value& actual);
// tests/support/archived_events.current_events: archived contact and case events get `boxes` (and contacts
// `surface`/`regions`), profiles their `duration` name; returned as a converted copy.
Value current_events(const Value& node);
using Named = std::vector<std::pair<std::string, Value>>;  // keyword arguments in call order
// tests/unit/movement/test_block_contacts.boxes_request(initial, velocity, yaw, **blocks).
Value boxes_request(const Value& initial, const Value& velocity, std::int64_t yaw, const Named& blocks);
// tools/goldens.splitmix: the fuzz input stream a golden set was recorded from.
class SplitMix {
public:
    explicit SplitMix(std::uint64_t seed) : state_(seed) {}
    std::uint64_t next();

private:
    std::uint64_t state_;
};

}  // namespace pkc::test
