// Shared builders for the block table soundness checks in the movement and constraint tests: tests/support/block_table,
// with the empty program they need.
#pragma once

#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "pkc/movement/generation.hpp"
#include "pkc/program.hpp"
#include "pkc/reachability/service.hpp"
#include "pkc/value.hpp"
#include "support/py_random.hpp"

namespace pkc::test {

// tools/paths.STANDALONE_ROOT / relative, read as JSON (plain or gzipped).
Value standalone_json(const std::string& relative);
// movement/program.empty_program(initial, threshold=...) for a scene's vector initial state (threshold 0. unless
// `zero_threshold` is false, the default .005); the native one is private to search/application.cpp, so the test
// builds the Python's dict.
Program empty_program(const Value& initial, bool zero_threshold = true);
// tests/support/block_table.generated: the choices of each open generator, with the launch face when given.
std::vector<std::vector<MovementChoice>> generated(const Program& program, InteractionGate& gate,
                                                   const std::optional<std::string>& face);
std::vector<Program> nodes(const std::vector<Program>& roots, InteractionGate& gate);  // tests/support/block_table.nodes
std::vector<std::pair<Value, std::vector<Program>>> real11_inputs();  // tests/support/block_table.real11_inputs
// tests/support/block_table.random_box_request, drawing what the Python draws.
Value random_box_request(PyRandom& rng);

}  // namespace pkc::test
