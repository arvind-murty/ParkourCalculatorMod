// Shared builders for the generation checks in the constraint and surface tests (the face table's screens against
// none, on Real11 and random box scenes), with the empty program they need.
#pragma once

#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "pkc/movement/generation.hpp"
#include "pkc/program.hpp"
#include "pkc/reachability/service.hpp"
#include "pkc/value.hpp"
#include "support/random.hpp"

namespace pkc::test {

// A file under standalone/, read as JSON (plain or gzipped).
Value standalone_json(const std::string& relative);
// The empty program at a scene's vector initial state, at the vertical threshold; the solve entry's own is private to
// search/application.cpp.
Program empty_program(const Value& initial);
// `recorded`, a program a fixture recorded at another vertical threshold, re-traced at the vertical threshold from its
// own inputs and contacts.
Program at_vertical_threshold(Program recorded);
// The choices of each open generator, with the launch face when given.
std::vector<std::vector<MovementChoice>> generated(const Program& program, InteractionGate& gate,
                                                   const std::optional<std::string>& face);
std::vector<Program> nodes(const std::vector<Program>& roots, InteractionGate& gate);
std::vector<std::pair<Scene, std::vector<Program>>> real11_inputs();
// A random box request drawn from `rng`.
Value random_box_request(Random& rng);

}  // namespace pkc::test
