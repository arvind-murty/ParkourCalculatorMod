// The compiler services the solve tests pass: the coefficient tables, footprints and scene checks, each call within
// its budget, with the numerical solve on the IPOPT worker built beside the tests.
#pragma once

#include <chrono>
#include <filesystem>

#include <gtest/gtest.h>

#include "pkc/search/ordered_route.hpp"
#include "pkc/validation/vertical.hpp"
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
// A collision scene's face table with each solid named "s<index>" (scenes without blocks: the replay tests and ladder
// evidence, whose contacts name no face of a table).
SceneGeometry face_table(const Value& scene);
// The scene check of replayed positions on face_table(scene), within `seconds`.
Value scene_check(const Value& scene, const Value& positions, const Value& movement, const Value& ground, double seconds,
                  const Value& contacts = kNull);
// check_geometry on a test's JSON: the scene, plan, candidate and vertical check (feasible unless it says), its
// verdict as JSON. `faces` is the face table the plan's contacts name (null: face_table(geometry)).
Value geometry_check(const Value& geometry, const Object& plan, const Object& candidate, const Object& vertical,
                     const SolveHooks& hooks, double seconds, const SceneGeometry* faces = nullptr);
// A saved evidence plan for geometry_check, which reads no movement units: the evidence predates plans carrying the
// current ones.
Object evidence_plan(const Value& plan);
// A saved evidence route in its historical format, as the vertical replay reads it: its initial state and physics
// threshold over a default route.
Route evidence_route(const Value& route);
// validate_vertical_schedule on saved evidence. A contacts-only evidence profile (several legs' contacts, not one
// program's) fixes no trace: it checks as the evidence was recorded, the replay's own trace with the landing grounded.
VerticalCheck evidence_vertical_check(const Value& route, const Value& profile, const Plan& plan);
// find_route's services, each reply within its budget, with the solve on the IPOPT worker.
SolveHooks route_compiler();
// The same services with check_scene as check_geometry calls it.
SolveHooks compiler();
// Each collision solid's block id, the RepairOptions::solid_blocks a scene's repair names its hit faces with.
std::vector<std::string> solid_blocks(const Scene& scene);

}  // namespace pkc::test
