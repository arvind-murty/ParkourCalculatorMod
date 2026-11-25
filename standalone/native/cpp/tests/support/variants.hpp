// A small real constraint-variant source for the repair and variant tests: tests/unit/constraints/test_option_keys.source.
#pragma once

#include <functional>
#include <memory>
#include <vector>

#include "pkc/constraints/variants.hpp"
#include "pkc/value.hpp"
#include "value_ops.hpp"

namespace pkc::test {

Value reals(const std::vector<double>& values);  // a list of Python floats
// reachable_envelopes(model, y) as the Python returns it: with its `model` entry, which the native result leaves out.
Value envelopes(const Value& model, const Value& y);
// test_option_keys.source(n, state): one thin wall over n ticks; `check` is the Python's owner.check replacement.
std::unique_ptr<ConstraintVariants> option_source(int n = 4, const Value& state = kNull, std::function<void()> check = {});

}  // namespace pkc::test
