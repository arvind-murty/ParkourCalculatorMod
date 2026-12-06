// The compiler services the solve tests pass: the coefficient tables, footprints and scene checks, each call within
// its budget, with the numerical solve on the IPOPT worker built beside the tests.
#pragma once

#include <chrono>
#include <filesystem>

#include <gtest/gtest.h>

#include "pkc/search/ordered_route.hpp"
#include "pkc/value.hpp"
#include "support/numerics.hpp"
#include "value_ops.hpp"

// The IPOPT worker built beside the tests: without it the IPOPT tests skip.
#define REQUIRE_WORKER() \
    if (!std::filesystem::exists(::pkc::test::worker())) GTEST_SKIP() << "No pkc_numerics_worker for the IPOPT integration tests"

namespace pkc::test {

std::chrono::steady_clock::time_point deadline_after(double seconds);
void check_budget(std::chrono::steady_clock::time_point deadline);  // throws Timeout once past the deadline
Value coefficient_request(const Value& route, const Value& plan);
Value compile(const Value& route, const Value& plan, double seconds);  // the coefficients, within `seconds`
// A collision scene's face table with each solid named "s<index>" (scenes without blocks: the replay tests and ladder
// evidence, whose contacts name no face of a table).
SceneGeometry face_table(const Value& scene);
// The scene check of replayed positions on face_table(scene), within `seconds`.
Value scene_check(const Value& scene, const Value& positions, const Value& movement, const Value& ground, double seconds,
                  const Value& contacts = kNull);
// find_route's services, each reply within its budget, with the solve on the IPOPT worker.
SolveHooks route_compiler();
// The same services with check_scene as check_geometry calls it.
SolveHooks compiler();
// Each collision solid's block id, the RepairOptions::solid_blocks a scene's repair names its hit faces with.
Value solid_blocks(const Value& scene);

}  // namespace pkc::test
