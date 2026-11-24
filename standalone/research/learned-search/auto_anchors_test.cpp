// The reach bound against the Minecraft Parkour Wiki tables (docs/reference/mcpk/05-status-effects-tiers-jumps.md)
// and the dominator chain on small courses.
#include <iostream>

#include "auto_anchors.hpp"
#include "pkc/canonical.hpp"

using namespace learned_search;

namespace {

bool expect(bool condition, const std::string& what) {
    std::cout << (condition ? "ok   " : "FAIL ") << what << '\n';
    return condition;
}

// Blocks as [x0, top, z0, x1, z1] full-height columns from y = top - 1.
pkc::Value course(const std::string& blocks, const std::string& start, const std::string& goal) {
    return pkc::loads("{\"startBlock\": \"" + start + "\", \"goalBlock\": \"" + goal + "\", \"blocks\": [" + blocks + "]}");
}

}  // namespace

int main() {
    bool passed = true;
    // Jump Heights per Duration, 1.8 column: a landing just below the height after d - 1 ticks takes d ticks in
    // 1.8; the model may only say d or longer, which lengthens the bound.
    const double heights[] = {1.2492, 1.1708, 1.0156, .7850, .4807, .1041, -.3434, -.8604, -1.4454, -2.0971, -2.8142,
                              -3.5953};
    for (int d = 7; d <= 18; ++d)
        passed &= expect(airtime(heights[d - 7] - .001) >= d, "airtime at height " + std::to_string(heights[d - 7]));
    passed &= expect(airtime(0) == 12, "a flat jump lasts 12 ticks");
    passed &= expect(airtime(1.3) == 0 && max_jump_distance(1.3) < 0, "no jump lands 1.3 blocks up");
    // Longest Jump per Tier: the bound is at least the tier's longest jump at a height inside the tier.
    const double tier_heights[] = {1.2, 1.1, .9, .6, .3, 0, -.6, -1.2, -1.8, -2.5, -3.2};
    const double longest[] = {2.6861854, 3.0210507, 3.3517794, 3.6787438, 4.0022827, 4.3227043,
                              4.6402892, 4.9552927, 5.2679471, 5.5784640, 5.8870355};
    for (int t = 0; t < 11; ++t)
        passed &= expect(max_jump_distance(tier_heights[t]) >= longest[t],
                         "bound covers the longest jump at height " + std::to_string(tier_heights[t]));

    // A straight line of flat 1x1 blocks with 3-block gaps: no jump skips a block, so every middle one is guaranteed.
    AnchorPlan line = plan_anchors(course(R"({"id":"b1","boxes":[[0,0,0,1,1,1]]},{"id":"b2","boxes":[[0,0,4,1,1,5]]},
        {"id":"b3","boxes":[[0,0,8,1,1,9]]},{"id":"b4","boxes":[[0,0,12,1,1,13]]})", "b1", "b4"));
    passed &= expect(line.anchors == std::vector<std::string>{"b2", "b3"}, "a line anchors every middle block, in order");
    // Two branches (b2 left, b3 right) both reach b4: neither is guaranteed, b4 is.
    AnchorPlan fork = plan_anchors(course(R"({"id":"b1","boxes":[[0,0,0,1,1,1]]},{"id":"b2","boxes":[[-2,0,3,-1,1,4]]},
        {"id":"b3","boxes":[[2,0,3,3,1,4]]},{"id":"b4","boxes":[[0,0,6,1,1,7]]},{"id":"b5","boxes":[[0,0,10,1,1,11]]})",
                                          "b1", "b5"));
    passed &= expect(fork.anchors == std::vector<std::string>{"b4"}, "parallel branches are not anchors, their merge is");
    // A gap of 1 block next to b2 makes b2 skippable.
    AnchorPlan skip = plan_anchors(course(R"({"id":"b1","boxes":[[0,0,0,1,1,1]]},{"id":"b2","boxes":[[0,0,2,1,1,3]]},
        {"id":"b3","boxes":[[0,0,4,1,1,5]]})", "b1", "b3"));
    passed &= expect(skip.anchors.empty(), "a block a jump can skip is not an anchor");
    // Tops half a block apart at one height are one face, which the anchor policy cannot name.
    AnchorPlan merged = plan_anchors(course(R"({"id":"b1","boxes":[[0,0,0,1,1,1]]},{"id":"b2","boxes":[[0,0,4,1,1,5]]},
        {"id":"b3","boxes":[[1.5,0,4,2.5,1,5]]},{"id":"b4","boxes":[[0,0,8,1,1,9]]})", "b1", "b4"));
    passed &= expect(merged.anchors.empty() && merged.skipped == std::vector<std::string>{"b2+b3"},
                     "tops closer than the player's width merge into one face and are reported, not anchored");
    std::cout << (passed ? "PASSED" : "FAILED") << '\n';
    return passed ? 0 : 1;
}
