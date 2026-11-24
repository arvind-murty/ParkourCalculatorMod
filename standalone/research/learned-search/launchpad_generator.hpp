// The Launchpad tier: a course is a rhythm of hop templates, each tagged with the technique its witness must use;
// a template's gap is the difficulty dial, bisected to the edge of what the solver can land.
#pragma once

#include <string>
#include <vector>

#include "ip_generator.hpp"
#include "make_case.hpp"
#include "pkc/value.hpp"

namespace learned_search {

enum class Technique { Jump, Momentum, HeadHitter, Neo, Slab, Stepping, Turnaround };
const char* technique_name(Technique technique);
constexpr int kTechniques = 7;

struct Box {
    double x0, y0, z0, x1, y1, z1;
};

struct Placed {
    std::string id;
    Box box;
    bool landing;  // obstacles (walls, ceilings) are never anchors
};

// What the next hop launches from: the centre of its block's last cell along the heading.
struct Launch {
    double x;
    double z;
    double top;
    Heading heading;
    std::string block;
};

struct HopSpec {
    Technique technique;
    double dy = 0;       // landing top above the launch top
    double ceiling = 0;  // head hitter: ceiling underside above the runway top
    double depth = 0;    // neo: wall depth along the heading
    int side = 1;        // turnaround: 1 turns right, -1 left
};

struct GapRange {
    double lo;
    double hi;
    bool dial;  // false: the template is placed at `lo` without a search
};

struct Built {
    std::vector<Placed> blocks;
    std::string landing;
    std::string runway;   // momentum and head hitter: the run-up block the jump leaves from
    std::string ceiling;  // head hitter
    std::string wall;     // neo
    Heading heading;      // the hop's launch heading
    Launch next;
};

HopSpec sample_hop(Rng& rng, Technique technique);
Technique sample_technique(Rng& rng);
GapRange gap_range(const HopSpec& spec);
// Block ids continue from `next_id`.
Built build_hop(const Launch& from, const HopSpec& spec, double gap, int next_id);
// A new box inside an existing one, or in the standing room above any landing block, except a head hitter's own
// ceiling over its own runway.
bool collides(const std::vector<Placed>& course, const Built& built);
// The witness route used the hop's technique; `launch` is the block the hop leaves from.
bool technique_used(const HopSpec& spec, const Built& built, const pkc::Value& route, const std::string& launch);

// Every landing block between the first and `goal` is an anchor when `anchored`.
CaseSpec launchpad_case(const std::vector<Placed>& course, const std::string& goal, bool anchored,
                        const Heading& last_heading, const CourseSettings& settings, pkc::Value provenance);
Launch start_launch(std::vector<Placed>& course);

}  // namespace learned_search
