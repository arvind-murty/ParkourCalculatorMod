// Guide points for the direction of progress: the corners a route's path bends around. A route is an ordered list of
// landing steps (graph nodes, or single blocks); its path is the shortest horizontal path that passes through each
// step's block tops in order without entering an obstacle. The corners where that taut path bends are its guide
// points, as the user picks them by hand: edges and corners of landing blocks and obstacles.
#pragma once

#include <string>
#include <vector>

#include "auto_anchors.hpp"
#include "pkc/value.hpp"

namespace learned_search {

struct Point {
    double x, z;
};

struct GuidePath {
    std::vector<Point> points;  // the taut polyline, start to end
    std::vector<int> bends;     // indices of the points where it turns: the guide points
    double length = -1;         // negative when no path exists
};

// Every simple path through the graph from node `from` to node `to` with at most `max_nodes` nodes, both included.
std::vector<std::vector<int>> routes_between(const AnchorPlan& plan, int from, int to, int max_nodes);

// The taut path through `steps` in the case's `request`: each step is a set of blocks the path must land on (a graph
// node's blocks, or one block when a route names blocks the solver merges). A box blocks the move between two
// consecutive steps when it is too high to jump over from the higher top and starts below head height at the lower.
GuidePath guide_path(const pkc::Value& request, const std::vector<std::vector<std::string>>& steps);
std::vector<std::vector<std::string>> steps_of(const AnchorPlan& plan, const std::vector<int>& route);

int node_of_block(const AnchorPlan& plan, const std::string& block);

}  // namespace learned_search
