// Guide points on small courses: the taut path bends at the obstacle corner it goes around, and routes follow the
// graph.
#include <cmath>
#include <iostream>

#include "guide_points.hpp"
#include "pkc/canonical.hpp"

using namespace learned_search;

namespace {

bool expect(bool condition, const std::string& what) {
    std::cout << (condition ? "ok   " : "FAIL ") << what << '\n';
    return condition;
}

}  // namespace

int main() {
    bool passed = true;
    // Real11's b5, b6, b7 and b11, cut down, plus b18 beside b11 toward x+: from b5 around the tall pillar b6 onto b7,
    // then past b6's x-/z+ corner over b11 toward b18.
    const pkc::Value request = pkc::loads(R"({"startBlock": "b5", "goalBlock": "b18", "blocks": [
        {"id": "b5", "boxes": [[730, 0, -1096, 731, 6, -1095]]},
        {"id": "b6", "boxes": [[730, 0, -1095, 731, 20, -1094]]},
        {"id": "b7", "boxes": [[729, 0, -1095, 730, 7, -1094]]},
        {"id": "b11", "boxes": [[730, 6, -1094, 731, 6.5, -1092]]},
        {"id": "b18", "boxes": [[731, 6, -1093, 732, 6.5, -1092]]}]})");
    GuidePath path = guide_path(request, {{"b5"}, {"b7"}, {"b11"}, {"b18"}});
    bool corner = false;
    for (int i : path.bends) corner = corner || (path.points[i].x == 730 && path.points[i].z == -1094);
    passed &= expect(path.length > 0 && corner, "the path bends at the pillar's x-/z+ corner");
    AnchorPlan plan = plan_anchors(request);
    auto routes = routes_between(plan, node_of_block(plan, "b5"), node_of_block(plan, "b11"), 4);
    bool through_b7 = false;
    for (const auto& r : routes)
        for (const auto& step : steps_of(plan, r)) through_b7 = through_b7 || step == std::vector<std::string>{"b7"};
    passed &= expect(!routes.empty() && through_b7, "routes from b5 to b11 include the one over b7");
    std::cout << (passed ? "PASSED" : "FAILED") << '\n';
    return passed ? 0 : 1;
}
