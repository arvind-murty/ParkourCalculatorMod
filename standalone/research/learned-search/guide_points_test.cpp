// Legacy: not in the current learned-search flow; frozen, do not modify (README "Legacy").
// Guide points on small courses: the taut path bends at the obstacle corner it goes around, and routes follow the
// graph.
#include <cmath>
#include <iostream>
#include <string>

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

    // Spans of Launchpad seeds 1, 3 and 27 (runs/learned-search/p2-batch1), each started where the oracle's best route
    // lands on its first block, with that landing tick's move; the oracle's ticks are the reference.
    auto chain = [](const char* blocks, const std::vector<std::vector<std::string>>& steps, Point at, Point move) {
        const pkc::Value request = pkc::loads(std::string(R"({"blocks": )") + blocks + "}");
        const double speed = std::hypot(move.x, move.z);
        return natural_chain(guide_path(request, steps), speed, at, Point{move.x / speed, move.z / speed});
    };
    // Seed 1, b12 to b13: four run ticks, then a 12-tick jump.
    ChainEstimate run_up = chain(R"([{"id": "b12", "boxes": [[0, -0.5, 39, 1, 0.5, 40]]},
        {"id": "b13", "boxes": [[0, -0.5, 44, 1, 0.5, 45]]}])", {{"b12"}, {"b13"}}, {1.2998997316197778, 38.785803670693824},
        {1.2998705194027804 - 1.2998997316197778, 39.08381611715404 - 38.785803670693824});
    passed &= expect(run_up.reached && run_up.ticks == 16 && run_up.run_ticks == 4, "seed 1 b12 to b13: 4 run ticks, 16 ticks");
    // Seed 1, b8 to b10: a 6-tick hop under b9 to b8's far edge, then a 12-tick jump.
    ChainEstimate cut = chain(R"([{"id": "b8", "boxes": [[0, -0.5, 25.375, 1, 0.5, 29.375]]},
        {"id": "b9", "boxes": [[0, 3, 26.375, 1, 4, 29.375]]}, {"id": "b10", "boxes": [[0, -0.5, 34.3125, 1, 0.5, 35.3125]]}])",
        {{"b8"}, {"b10"}}, {1.2998999294074918, 27.336904952821655},
        {1.299806517085065 - 1.2998999294074918, 27.65208432452773 - 27.336904952821655});
    passed &= expect(cut.reached && cut.ticks == 18 && cut.hops == 1, "seed 1 b8 to b10: a ceiling hop, 18 ticks");
    // Seed 27, b1 to b2, 0.5 up: the oracle jumps the tick after landing at b1's edge and lands on b2 on that jump's
    // 10th move.
    ChainEstimate up = chain(R"([{"id": "b1", "boxes": [[0, 0, 0, 1, 1, 3]]},
        {"id": "b2", "boxes": [[0, 1, 6.9375, 1, 1.5, 7.9375]]}])", {{"b1"}, {"b2"}}, {0.07291755955650436, 3.2893871142531323},
        {0.07146760964102351 - 0.07291755955650436, 3.5677498680547965 - 3.2893871142531323});
    passed &= expect(up.reached && up.ticks == 10, "seed 27 b1 to b2: a jump 0.5 up, 10 ticks");
    // Seed 3, b1 to b2 from rest: the oracle hops back first (to z 0.05) for room and lands moving forward, hops to b1's
    // edge, then jumps (36 ticks; the chain counts its first jump a tick late from rest).
    const pkc::Value seed3 = pkc::loads(R"({"blocks": [{"id": "b1", "boxes": [[0, 0, 0, 1, 1, 3]]},
        {"id": "b2", "boxes": [[0, 0, 7.9375, 1, 0.5, 8.9375]]}]})");
    ChainEstimate opening = natural_chain(guide_path(seed3, {{"b1"}, {"b2"}}), 0, Point{0.5, 0.5});
    passed &= expect(opening.reached && opening.ticks == 37 && !opening.landings.empty() && opening.landings[0].z < 0.5,
                     "seed 3 opening: a hop back, then forward, 37 ticks");
    std::cout << (passed ? "PASSED" : "FAILED") << '\n';
    return passed ? 0 : 1;
}
