// Golden test: make_case reproduces the P0 calibration cases and cases/real11/physical-anchors.json field for
// field (provenance excluded), whole numbers written as integers.
#include <fstream>
#include <iostream>
#include <sstream>

#include "make_case.hpp"
#include "pkc/canonical.hpp"
#include "value_ops.hpp"

using learned_search::Block;
using learned_search::CaseSpec;
namespace {

const std::array<double, 3> kGroundVelocity{0, -0.0784000015258789, 0};

pkc::Box box(double x0, double y0, double z0, double x1, double y1, double z1) { return {x0, y0, z0, x1, y1, z1}; }

// Full 1x1x1 blocks along +Z, gaps alternating 2, 3.
CaseSpec straight(int count, bool anchored) {
    CaseSpec spec;
    std::int64_t z = 0;
    for (int i = 0; i < count; ++i) {
        spec.blocks.push_back({"b" + std::to_string(i + 1), {box(0, 0, z, 1, 1, z + 1)}});
        z += 1 + (i % 2 == 0 ? 2 : 3);
    }
    const double zmax = spec.blocks.back().boxes[0][5];
    spec.start = "b1";
    spec.goal = spec.blocks.back().id;
    if (anchored)
        for (int i = 1; i + 1 < count; ++i) spec.anchors.push_back(spec.blocks[i].id);
    spec.position = {.5, 1, .5};
    spec.velocity = kGroundVelocity;
    spec.yaw = 0;
    spec.geometry_bounds = box(-8, -200, -8, 9, 24, zmax + 8);
    return spec;
}

CaseSpec real11() {
    CaseSpec spec;
    spec.blocks = {
        {"b1", {box(742, 0, -1105, 747, 5, -1103)}},
        {"b2", {box(741, 0, -1104, 742, 6, -1103)}},
        {"b3", {box(738, 0, -1101, 739, 7, -1100)}},
        {"b4", {box(734, 0, -1100, 735, 7.5, -1099)}},
        {"b5", {box(730, 0, -1096, 731, 6, -1095)}},
        {"b6", {box(730, 0, -1095, 731, 20, -1094)}},
        {"b7", {box(729, 0, -1095, 730, 7, -1093)}},
    };
    spec.start = "b1";
    spec.goal = "b7";
    spec.anchors = {"b2", "b3", "b4", "b5"};
    spec.position = {746.5, 5, -1104.5};
    spec.velocity = kGroundVelocity;
    spec.yaw = 0;
    spec.geometry_bounds = box(726, -200, -1108, 749, 24, -1085);
    return spec;
}

pkc::Value without_provenance(const pkc::Value& value) {
    pkc::Object kept;
    for (const auto& [name, field] : pkc::fields(value))
        if (name != "provenance") kept.emplace_back(name, field);
    return pkc::object(std::move(kept));
}

bool check(const std::string& path, const CaseSpec& spec) {
    std::ifstream in(path);
    std::stringstream text;
    text << in.rdbuf();
    if (!in) {
        std::cout << "FAIL " << path << ": cannot read\n";
        return false;
    }
    std::string expected = pkc::canonical_json(without_provenance(pkc::loads(text.str())));
    std::string made = pkc::canonical_json(without_provenance(learned_search::make_case(spec)));
    if (expected == made) {
        std::cout << "ok   " << path << '\n';
        return true;
    }
    std::size_t at = 0;
    while (at < expected.size() && at < made.size() && expected[at] == made[at]) ++at;
    std::size_t from = at < 80 ? 0 : at - 80;
    std::cout << "FAIL " << path << " at byte " << at << "\n  expected ..." << expected.substr(from, 160)
              << "\n  made     ..." << made.substr(from, 160) << '\n';
    return false;
}

}  // namespace

int main() {
    const std::string root = PKC_STANDALONE_DIR;
    bool passed = check(root + "/cases/real11/physical-anchors.json", real11());
    for (int count : {2, 4, 6, 8})
        for (bool anchored : {true, false})
            passed &= check(root + "/research/learned-search/calibration/straight" + std::to_string(count) +
                                (anchored ? "-anchored" : "-open") + ".json",
                            straight(count, anchored));
    std::cout << (passed ? "PASSED" : "FAILED") << '\n';
    return passed ? 0 : 1;
}
