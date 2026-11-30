// A small real constraint-variant source for the repair and variant tests.
#pragma once

#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <vector>

#include "pkc/constraints/variants.hpp"
#include "pkc/value.hpp"
#include "value_ops.hpp"

namespace pkc::test {

Value reals(const std::vector<double>& values);  // a list of JSON reals
// Up to `limit` variants the owner yields, consuming them.
std::vector<Value> drain(ConstraintVariants& owner, std::size_t limit = SIZE_MAX);
Value list_of(const std::vector<Value>& values);  // the values as a JSON list
// reachable_envelopes(model, y) with its `model` entry, which reachable_envelopes leaves out.
Value envelopes(const Value& model, const Value& y);
// One thin wall over n ticks; `check` replaces the owner's check.
std::unique_ptr<ConstraintVariants> option_source(int n = 4, const Value& state = kNull, std::function<void()> check = {});

}  // namespace pkc::test
