// Anchors by the user's convention: the next block every route is guaranteed to land on. Over a graph whose
// edges include every jump that could be possible (a sound over-approximation of reach), those blocks are the
// dominators of the goal, so each one found is truly guaranteed; a looser bound only finds fewer of them.
#pragma once

#include <string>
#include <vector>

#include "pkc/value.hpp"

namespace learned_search {

// The wiki's longest-jump table is flat momentum: walled jumps and ceiling (head hitter) momentum beat it.
constexpr double kReachMargin = .25;

// Upper bound on the horizontal jump distance (Minecraft Parkour Wiki form: sqrt(max(0, dx - 0.6)^2 +
// max(0, dz - 0.6)^2) over the gap) for a landing `dy` above the launch; negative when no jump reaches it.
// From the wiki's longest jump per tier (docs/reference/mcpk/05-status-effects-tiers-jumps.md), by airtime, plus
// `margin`.
double max_jump_distance(double dy, double margin = kReachMargin);
// Ticks from the jump tick until landing `dy` above the launch: 12 on flat ground; 0 when the jump never rises
// that high.
int airtime(double dy);

struct AnchorPlan {
    struct Node {
        std::vector<std::string> blocks;  // blocks whose top faces touch at one height form one walkable node
        double top;
    };
    struct Edge {
        int from;
        int to;
        double distance;
        double bound;
    };
    std::vector<Node> nodes;
    std::vector<Edge> edges;
    std::vector<int> dominators;       // of the goal node, start to goal, both excluded
    std::vector<std::string> anchors;  // single-block dominators, in order
    std::vector<std::string> skipped;  // dominators the anchor policy cannot name (a face shared by blocks)
};

// Graph nodes are the scene's blocks; a block's tops are the top faces of its boxes.
AnchorPlan plan_anchors(const pkc::Value& request, double margin = kReachMargin);
pkc::Value with_anchors(const pkc::Value& case_value, const std::vector<std::string>& anchors);
pkc::Value plan_value(const AnchorPlan& plan);

}  // namespace learned_search
