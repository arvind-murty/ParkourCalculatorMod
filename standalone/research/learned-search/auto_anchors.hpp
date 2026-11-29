// Anchors by the user's convention: the next block every route is guaranteed to land on. Over a graph whose
// edges include every jump that could be possible (a sound over-approximation of reach), those blocks are the
// dominators of the goal, so each one found is truly guaranteed; a looser bound only finds fewer of them.
#pragma once

#include <string>
#include <vector>

#include "pkc/value.hpp"

namespace learned_search {

// Margin on every reach bound: the wiki formulas below are accurate to 4 to 6 decimals.
constexpr double kReachMargin = .25;

// Momentum from the wiki's nonrecursive formulas (docs/reference/mcpk/01-movement-formulas.md), with the largest
// jump bonus and movement multiplier (J 0.3274, M 1.3), so each is an upper bound for any strafe:
// the speed limit of jumping every `period` ticks (the n -> infinity limit of V_H^n); 12 is flat momentum.
double limit_speed(int period);
// Horizontal distance of an instant jump from `speed` lasting `ticks`, and the speed after it.
double jump_distance(double speed, int ticks);
double landing_speed(double speed, int ticks);
// Ticks from one jump to the next on a top with a ceiling `headroom` above it (2.0 gives 3); 12 when the ceiling
// does not shorten the jump.
int hop_period(double headroom);

// Upper bound on the horizontal jump distance (Minecraft Parkour Wiki form: sqrt(max(0, dx - 0.6)^2 +
// max(0, dz - 0.6)^2) over the gap) for a landing `dy` above the launch at launch `speed` (default flat momentum),
// plus `margin`; negative when no jump reaches that height. Past 17 ticks each extra tick adds 0.4.
double max_jump_distance(double dy, double speed = limit_speed(12), double margin = kReachMargin);
// Ticks from the jump tick until landing `dy` above the launch: 12 on flat ground; 0 when the jump never rises
// that high.
int airtime(double dy);

struct AnchorPlan {
    struct Node {
        std::vector<std::string> blocks;  // blocks whose tops at one height the solver merges form one node
        double top;
        int period = 12;     // hop_period under the lowest ceiling over any of its tops
        double speed = 0;    // upper bound on the launch speed here: its own hops, or speed carried in
    };
    struct Edge {
        int from;
        int to;
        double distance;
        double bound;
        int ticks;  // the shortest airtime of any jump along it, the one the carried speed uses
    };
    std::vector<Node> nodes;
    std::vector<Edge> edges;
    std::vector<int> dominators;       // of the goal node, start to goal, both excluded
    std::vector<std::string> anchors;  // single-block dominators, in order
    std::vector<std::string> skipped;  // dominators the anchor policy cannot name (a face shared by blocks)
};

// Graph nodes are the scene's blocks; a block's tops are the top faces of its boxes. Each node carries an upper
// bound on the launch speed there, from its own hops and the speed jumps carry in, and an edge's reach uses it.
AnchorPlan plan_anchors(const pkc::Value& request, double margin = kReachMargin);
pkc::Value with_anchors(const pkc::Value& case_value, const std::vector<std::string>& anchors);
pkc::Value plan_value(const AnchorPlan& plan);

}  // namespace learned_search
