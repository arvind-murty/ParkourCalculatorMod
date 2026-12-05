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
// option_source's single wall plus more of them 2 blocks apart (wall k spans x = 2k..2k+1), all in scope: a node
// solve's generator over the faces in `obstacles`.
std::unique_ptr<ConstraintVariants> walls(int count, Obstacles obstacles, const Value& state = kNull, int ticks = 4);
// walls() with every wall's X- face hit. A face's preferred options are its two corners (past either end, a family
// each), so `count` faces give up to 2^count preferred families of `count` corner ticks each.
std::unique_ptr<ConstraintVariants> front_faces(int count, int ticks = 4, const Value& state = kNull);

}  // namespace pkc::test
