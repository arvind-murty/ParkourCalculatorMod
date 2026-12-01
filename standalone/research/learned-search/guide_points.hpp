// Legacy: not in the current learned-search flow; frozen, do not modify (README "Legacy").
// Guide points for the direction of progress: the corners a route's path bends around. A route is an ordered list of
// landing steps (graph nodes, or single blocks); its path is the shortest horizontal path that passes through each
// step's block tops in order without entering an obstacle. The corners where that taut path bends are its guide
// points, as the user picks them by hand: edges and corners of landing blocks and obstacles.
#pragma once

#include <optional>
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

struct Ceiling {
    Area area;
    double headroom;  // above the step's top
};

struct GuidePath {
    std::vector<Point> points;  // the taut polyline, start to end
    std::vector<int> bends;     // indices of the points where it turns: the guide points
    double length = -1;         // negative when no path exists
    std::vector<double> heights;            // per step: its top
    std::vector<std::vector<Area>> areas;   // per step: its block tops
    // Per step: the boxes low enough over its top to cut a jump short (headroom under a jump's peak), that overlap its
    // tops or the next step's. A jump or hop is cut only when the player's head is under one while above its height.
    std::vector<std::vector<Ceiling>> ceilings;
    std::vector<std::vector<Area>> blockers;  // per step after the first: obstacles of the move into it (outlines)
};

// Chaining natural jumps through a path's steps (inputs are always sprint 45 and sprint jump; only facing varies).
// - Reach: a jump of t ticks launched at velocity u lands within a disc centred at p + c(t) u of radius R(t), from
//   the annotator's closed forms. A landing nearer than the drift is reached by shedding launch speed (off-progress
//   ticks earlier, or turning at the jump's start); of the speeds that reach, the one leaving the most speed
//   along progress is used.
// - Landing velocity: the disc's free part comes from the jump tick's boost and the air ticks' sprint; early pushes
//   move the player more and late ones leave more speed, so a shortened jump keeps less speed and a hop back can land
//   with speed forward (aimed along the direction of progress at the landing).
// - Progress: distance left along the route (DTG) through the guide path's vertices visible from a point.
// - Score of a jump: progress / D, D its full natural distance at the carried speed; 1.0 for a full jump along
//   progress, lower when shortened or off progress.
// - Moves: from each step the jumps tried are a 2-tick slab or stair boost (a rise of at most a step) and an ordinary
//   jump. On a top the player may also hop in any direction, and run up to 8 ticks before a jump or hop, toward its
//   landing, with Minecraft's tick order (each ground tick starting on a top). A jump or hop whose rise or fall puts
//   the head under a ceiling above that ceiling's height (taking the player's position along the move as proportional
//   to the tick) is cut to the hop under it. Jumps and hops must clear the move's obstacles.
// - Landing points are a grid on each top (edges included), widened by the player's half width; each keeps the states
//   that do not beat each other on (ticks, lost distance, speed). The best chain has the fewest ticks, then the least
//   lost distance (each jump's D minus its progress: the user's cost of a shortened or misdirected jump), then the
//   highest end speed. Any point on the last step has arrived.
struct ChainLanding {
    int step;  // the step landed on: a hop lands on its own step
    double x, z;
    int tick;  // since the chain's start
    int runs;  // run ticks before the jump or hop that landed here
    double vx, vz;  // the landing tick's move
};
struct ChainEstimate {
    bool reached = false;
    int ticks = 0, jumps = 0, hops = 0, boosts = 0, run_ticks = 0;
    double lost = 0, score_min = 1, speed = 0;  // lost distance over the chain; speed at the last landing
    std::vector<ChainLanding> landings;          // jumps and hops of the best chain, in order
};
// The chain starts anywhere on the first step's tops at launch speed `speed`, heading along the path; or, given `at`,
// only there, and given `heading` (a unit vector), moving that way.
ChainEstimate natural_chain(const GuidePath& path, double speed, const std::optional<Point>& at = std::nullopt,
                            const std::optional<Point>& heading = std::nullopt);

// Every simple path through the graph from node `from` to node `to` with at most `max_nodes` nodes, both included.
std::vector<std::vector<int>> routes_between(const AnchorPlan& plan, int from, int to, int max_nodes);

// The taut path through `steps` in the case's `request`: each step is a set of blocks the path must land on (a graph
// node's blocks, or one block when a route names blocks the solver merges). A box blocks the move between two
// consecutive steps when it is too high to jump over from the higher top and starts below head height at the lower.
GuidePath guide_path(const pkc::Value& request, const std::vector<std::vector<std::string>>& steps);
std::vector<std::vector<std::string>> steps_of(const AnchorPlan& plan, const std::vector<int>& route);

int node_of_block(const AnchorPlan& plan, const std::string& block);

}  // namespace learned_search
