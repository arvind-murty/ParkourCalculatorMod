// Runs one solve as a `tools.profiling.run` subprocess with the caller's environment (PKC_NATIVE_CORE,
// PKC_IPOPT_PYTHON) and reads its outputs back.
#pragma once

#include <filesystem>
#include <string>

#include "make_case.hpp"
#include "pkc/value.hpp"

namespace learned_search {

struct Solve {
    bool ran = false;
    pkc::Value summary;
    std::filesystem::path dir;
};

// Writes the case to `dir`.json and the solve's outputs to `dir`, its log to `dir`.log.
Solve run_solve(const std::filesystem::path& standalone, const std::string& python, const std::filesystem::path& dir,
                const CaseSpec& spec);
// A route with every independent replay passing.
bool route_found(const Solve& solve);
// {outcome, ticks, termination, solverCalls, expandedPrefixes, allReplaysPassed}, or {outcome: solver_error}.
pkc::Object solve_fields(const Solve& solve, const std::string& outcome);
// The routes.json entry of the solve's best route to `goal`, null when none matches.
pkc::Value final_route(const Solve& solve, const std::string& goal);

std::string read_file(const std::filesystem::path& path);
std::string source_revision(const std::filesystem::path& standalone);

}  // namespace learned_search
