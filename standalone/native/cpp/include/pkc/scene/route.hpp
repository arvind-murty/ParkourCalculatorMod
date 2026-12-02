// Routes and their schedules.
#pragma once

#include <array>
#include <cstdint>
#include <string>
#include <vector>

#include "pkc/program.hpp"
#include "pkc/value.hpp"

namespace pkc {

// The prepared route of a request: one movement program (`profile`) from `blocks[0]` to `blocks[1]`. Routes with
// passages, wall hits or ladder events throw Unsupported.
Value prepare_route(const Value& request);
// The support, initial state and input policy checks prepare_route applies, for scene normalization. A support
// without an id gets its index.
Value prepare_support(const Value& block, std::size_t index);
Value prepare_initial(const Value& initial, const Object& start);
Value prepare_inputs(const Value& inputs);
// The route's plan: its program's flags, support checks, walls and contacts, every one at its program tick.
Value schedule(const Value& route);
// The walls schedule compiles from the route's own constraints (the rows a repair chose).
Array route_constraint_walls(const Object& route);
bool supports(const Object& block, double x, double z);
std::array<Num, 4> center_bounds(const Object& block);
// initial_guess(route, plan, parent); parent may be null.
Value initial_guess(const Value& route, const Value& plan, const Value* parent);

}  // namespace pkc
