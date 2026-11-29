// The PythonCompiler services the solve tests pass as their compiler: bridge/python_compiler.PythonCompiler under
// PKC_NATIVE_CORE, with numerics.solver.solve on the IPOPT worker built beside the tests.
#pragma once

#include <chrono>
#include <filesystem>

#include <gtest/gtest.h>

#include "pkc/search/ordered_route.hpp"
#include "pkc/value.hpp"
#include "support/numerics.hpp"
#include "value_ops.hpp"

// The IPOPT worker built beside the tests stands in for PKC_IPOPT_PYTHON: without it the tests skip.
#define REQUIRE_WORKER() \
    if (!std::filesystem::exists(::pkc::test::worker())) GTEST_SKIP() << "No pkc_numerics_worker for the IPOPT integration tests"

namespace pkc::test {

std::chrono::steady_clock::time_point deadline_after(double seconds);
void check_budget(std::chrono::steady_clock::time_point deadline);  // PythonCompiler._exchange's budget check after a reply
Value coefficient_request(const Value& route, const Value& plan);   // bridge/compiler.coefficient_request(route, plan)
Value compile(const Value& route, const Value& plan, double seconds);  // PythonCompiler.compile under PKC_NATIVE_CORE
// PythonCompiler.check_scene under PKC_NATIVE_CORE.
Value scene_check(const Value& scene, const Value& positions, const Value& movement, const Value& ground, double seconds,
                  const Value& contacts = kNull);
// A PythonCompiler as find_route's services (each reply under _exchange's budget), solve on the IPOPT worker.
SolveHooks python_compiler();
// PythonCompiler under the native core: check_scene (as validation/scene.check_geometry calls it), compile and solve.
SolveHooks compiler();

}  // namespace pkc::test
