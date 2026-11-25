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

struct Area {
    double x0, z0, x1, z1;
};

struct GuidePath {
    std::vector<Point> points;  // the taut polyline, start to end
    std::vector<int> bends;     // indices of the points where it turns: the guide points
    double length = -1;         // negative when no path exists
    std::vector<double> heights;            // per step: its top
    std::vector<std::vector<Area>> areas;   // per step: its block tops
    // Per step after the first: the lowest ceiling over the flight from the step before, above that step's top; 0 when
    // none shortens the jump. A box counts when it overlaps the box spanning both steps' tops.
    std::vector<double> flight_headroom;
    std::vector<std::vector<Area>> blockers;  // per step after the first: obstacles of the move into it (outlines)
};

// Chaining natural jumps through a path's steps (inputs are always sprint 45 and sprint jump; only facing varies).
// - Reach: a jump of t ticks launched at velocity u lands within a disc centred at p + c(t) u of radius R(t), from
//   the annotator's closed forms. A landing nearer than the drift is reached by shedding launch speed (off-progress
//   ticks earlier, or turning at the jump's start); the largest launch speed that reaches is used.
// - Progress: distance left along the route (DTG) through the guide path's vertices visible from a point.
// - Score of a jump: progress / D, D its full natural distance at the carried speed; 1.0 for a full jump along
//   progress, lower when shortened or off progress.
// - Moves: from each step the jumps tried are a 2-tick slab or stair boost (a rise of at most a step), a hop cut short
//   by a ceiling over the launch top, and an ordinary jump (cut short by a ceiling over the flight). On a top the
//   player may also hop (every `periods[k]` ticks) or run, for a later jump to reach. Jumps and hops must clear the
//   move's obstacles.
// - Landing points are a grid on each top, widened by the player's half width; each keeps the states that do not
//   beat each other on (ticks, lost distance, speed). The best chain has the fewest ticks, then the least lost distance
//   (each jump's D minus its progress: the user's cost of a shortened or misdirected jump), then the highest end speed.
struct ChainEstimate {
    bool reached = false;
    int ticks = 0, jumps = 0, hops = 0, boosts = 0, run_ticks = 0;
    double lost = 0, score_min = 1, speed = 0;  // lost distance over the chain; speed at the last landing
};
ChainEstimate natural_chain(const GuidePath& path, const std::vector<int>& periods, double speed);

// Every simple path through the graph from node `from` to node `to` with at most `max_nodes` nodes, both included.
std::vector<std::vector<int>> routes_between(const AnchorPlan& plan, int from, int to, int max_nodes);

// The taut path through `steps` in the case's `request`: each step is a set of blocks the path must land on (a graph
// node's blocks, or one block when a route names blocks the solver merges). A box blocks the move between two
// consecutive steps when it is too high to jump over from the higher top and starts below head height at the lower.
GuidePath guide_path(const pkc::Value& request, const std::vector<std::vector<std::string>>& steps);
std::vector<std::vector<std::string>> steps_of(const AnchorPlan& plan, const std::vector<int>& route);

int node_of_block(const AnchorPlan& plan, const std::string& block);

}  // namespace learned_search
