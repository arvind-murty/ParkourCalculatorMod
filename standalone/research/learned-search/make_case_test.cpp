// Golden test: make_case reproduces the P0 calibration cases and cases/real11/physical-anchors.json field for
// field (provenance excluded), int and float kinds included.
#include <fstream>
#include <iostream>
#include <sstream>

#include "make_case.hpp"
#include "pkc/canonical.hpp"
#include "value_ops.hpp"

using learned_search::Block;
using learned_search::CaseSpec;
using pkc::flt;
using pkc::whole;

namespace {

const std::array<pkc::Num, 3> kGroundVelocity{whole(0), flt(-0.0784000015258789), whole(0)};

pkc::Box box(pkc::Num x0, pkc::Num y0, pkc::Num z0, pkc::Num x1, pkc::Num y1, pkc::Num z1) {
    return {x0, y0, z0, x1, y1, z1};
}

// Full 1x1x1 blocks along +Z, gaps alternating 2, 3.
CaseSpec straight(int count, bool anchored) {
    CaseSpec spec;
    std::int64_t z = 0;
    for (int i = 0; i < count; ++i) {
        spec.blocks.push_back({"b" + std::to_string(i + 1), {box(whole(0), whole(0), whole(z), whole(1), whole(1), whole(z + 1))}});
        z += 1 + (i % 2 == 0 ? 2 : 3);
    }
    std::int64_t zmax = static_cast<std::int64_t>(spec.blocks.back().boxes[0][5].value);
    spec.start = "b1";
    spec.goal = spec.blocks.back().id;
    if (anchored)
        for (int i = 1; i + 1 < count; ++i) spec.anchors.push_back(spec.blocks[i].id);
    spec.position = {flt(.5), whole(1), flt(.5)};
    spec.velocity = kGroundVelocity;
    spec.yaw = whole(0);
    spec.geometry_bounds = box(whole(-8), whole(-200), whole(-8), whole(9), whole(24), whole(zmax + 8));
    return spec;
}

CaseSpec real11() {
    CaseSpec spec;
    auto w = [](std::int64_t v) { return whole(v); };
    spec.blocks = {
        {"b1", {box(w(742), w(0), w(-1105), w(747), w(5), w(-1103))}},
        {"b2", {box(w(741), w(0), w(-1104), w(742), w(6), w(-1103))}},
        {"b3", {box(w(738), w(0), w(-1101), w(739), w(7), w(-1100))}},
        {"b4", {box(w(734), w(0), w(-1100), w(735), flt(7.5), w(-1099))}},
        {"b5", {box(w(730), w(0), w(-1096), w(731), w(6), w(-1095))}},
        {"b6", {box(w(730), w(0), w(-1095), w(731), w(20), w(-1094))}},
        {"b7", {box(w(729), w(0), w(-1095), w(730), w(7), w(-1093))}},
    };
    spec.start = "b1";
    spec.goal = "b7";
    spec.anchors = {"b2", "b3", "b4", "b5"};
    spec.position = {flt(746.5), w(5), flt(-1104.5)};
    spec.velocity = kGroundVelocity;
    spec.yaw = w(0);
    spec.geometry_bounds = box(w(726), w(-200), w(-1108), w(749), w(24), w(-1085));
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
