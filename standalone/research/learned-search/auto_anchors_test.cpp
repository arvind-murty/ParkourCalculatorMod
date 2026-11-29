// The reach bound against the Minecraft Parkour Wiki tables (docs/reference/mcpk/05-status-effects-tiers-jumps.md)
// and the dominator chain on small courses.
#include <cmath>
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
    // The closed form at the flat momentum limit is the wiki's table itself.
    for (int ticks = 7; ticks <= 17; ++ticks)
        passed &= expect(std::abs(jump_distance(limit_speed(12), ticks) - longest[ticks - 7]) < .001,
                         "flat momentum reproduces the longest jump of " + std::to_string(ticks) + " ticks");
    passed &= expect(hop_period(2.0) == 3 && hop_period(10) == 12, "a 2-block ceiling hops every 3 ticks, a high one 12");
    passed &= expect(limit_speed(3) > limit_speed(12), "shorter hops build more speed");

    // A straight line of flat 1x1 blocks with 3-block gaps: no jump skips a block, so every middle one is guaranteed.
    AnchorPlan line = plan_anchors(course(R"({"id":"b1","boxes":[[0,0,0,1,1,1]]},{"id":"b2","boxes":[[0,0,4,1,1,5]]},
        {"id":"b3","boxes":[[0,0,8,1,1,9]]},{"id":"b4","boxes":[[0,0,12,1,1,13]]})", "b1", "b4"));
    passed &= expect(line.anchors == std::vector<std::string>{"b2", "b3"}, "a line anchors every middle block, in order");
    auto edge_ticks = [](const AnchorPlan& plan, const std::string& from, const std::string& to) {
        for (const auto& e : plan.edges)
            if (plan.nodes[e.from].blocks[0] == from && plan.nodes[e.to].blocks[0] == to) return e.ticks;
        return -1;
    };
    passed &= expect(edge_ticks(line, "b1", "b2") == 12, "a flat jump's edge takes 12 ticks");
    AnchorPlan slab = plan_anchors(course(R"({"id":"b1","boxes":[[0,0,0,1,1,1]]},{"id":"b2","boxes":[[0,0,3,1,1.5,4]]})",
                                          "b1", "b2"));
    passed &= expect(edge_ticks(slab, "b1", "b2") == 2, "a jump up to half a block can be a 2-tick slab boost");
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
    // P2 seed 6: a runway under a ceiling 2 blocks up, then a 5.25-block gap, beyond flat momentum (4.65 against
    // 4.3227 + 0.25). Without the ceiling the goal is out of reach; with it the runway is a guaranteed landing.
    const std::string runway = R"({"id":"b1","boxes":[[0,0,0,1,1,3]]},{"id":"b2","boxes":[[0,0,4,1,1,8]]},
        {"id":"b4","boxes":[[0,0,13.25,1,1,14.25]]})";
    bool flat_fails = false;
    try {
        plan_anchors(course(runway, "b1", "b4"));
    } catch (const std::exception&) {
        flat_fails = true;
    }
    passed &= expect(flat_fails, "a gap past flat momentum is out of reach without a ceiling");
    AnchorPlan hitter = plan_anchors(course(runway + R"(,{"id":"b3","boxes":[[0,3,5,1,4,8]]})", "b1", "b4"));
    passed &= expect(hitter.anchors == std::vector<std::string>{"b2"}, "a head-hitter runway reaches past flat momentum");
    passed &= expect(edge_ticks(hitter, "b2", "b4") == 2, "a jump from under a 2-block ceiling can be a 2-tick grind");
    std::cout << (passed ? "PASSED" : "FAILED") << '\n';
    return passed ? 0 : 1;
}
