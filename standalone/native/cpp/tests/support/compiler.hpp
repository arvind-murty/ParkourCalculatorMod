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
Coefficients compile(const Route& route, const Plan& plan, double seconds);  // the coefficients, within `seconds`
// The scene check of replayed positions, within `seconds`.
Value scene_check(const Value& scene, const Value& positions, const Value& movement, const Value& ground, double seconds,
                  const Value& contacts = kNull);
// check_geometry on a test's JSON: the scene, plan, candidate and vertical check (feasible unless it says), its
// verdict as JSON.
Value geometry_check(const Value& geometry, const Object& plan, const Object& candidate, const Object& vertical,
                     const SolveHooks& hooks, double seconds);
// A saved evidence plan for geometry_check, which reads no movement units: the evidence predates plans carrying the
// current ones.
Object evidence_plan(const Value& plan);
// Historical route events are retained in evidence JSON but do not enter its vertical replay.
Route evidence_route(const Value& route);
// find_route's services, each reply within its budget, with the solve on the IPOPT worker.
SolveHooks route_compiler();
// The same services with check_scene as check_geometry calls it.
SolveHooks compiler();

}  // namespace pkc::test
