// Builds a standalone solver case (the cases/real11/physical-anchors.json format) from generated geometry.
// Everything not in CaseSpec is fixed to Real11's values, so generated maps solve under the same policy.
#pragma once

#include <array>
#include <cstdint>
#include <string>
#include <vector>

#include "pkc/program.hpp"
#include "pkc/value.hpp"

namespace learned_search {

struct Block {
    std::string id;
    std::vector<pkc::Box> boxes;
};

struct CaseSpec {
    std::vector<Block> blocks;
    std::string start;
    std::string goal;  // also the terminal landing block
    std::vector<std::string> anchors;  // empty: one open span from start to goal
    std::array<pkc::Num, 3> position;
    std::array<pkc::Num, 3> velocity;
    pkc::Num yaw;
    pkc::Box geometry_bounds;
    std::string objective_axis = "Z";
    std::string objective_sense = "MAX";
    std::vector<std::string> movement_types{"normal", "stepping", "ceiling"};
    std::int64_t seconds = 300;
    std::int64_t max_solver_calls = 1024;
    std::int64_t max_inputs = 200;  // the course's tick horizon
    pkc::Value provenance;
};

pkc::Value make_case(const CaseSpec& spec);
void write_case(const std::string& path, const CaseSpec& spec);

}  // namespace learned_search
