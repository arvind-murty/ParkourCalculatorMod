// A Launchpad map as a genome: its placed hops and its distractor blocks, so mutations rebuild the course instead of
// re-running the bisection (P3).
#pragma once

#include <string>
#include <vector>

#include "launchpad_generator.hpp"

namespace learned_search {

enum class DistractorKind { Decoy, Parallel, Shortcut };
const char* distractor_name(DistractorKind kind);

struct HopGene {
    HopSpec spec;
    double gap = 0;
};

struct Distractor {
    int after = 0;  // index of the route landing it hangs off (0 is the start block)
    DistractorKind kind = DistractorKind::Decoy;
    int side = 1;  // +1 right, -1 left of the launch heading off `after`
    Box box{};
};

struct Genome {
    std::vector<HopGene> hops;
    std::vector<Distractor> distractors;
};

struct Course {
    std::vector<Placed> blocks;
    std::vector<std::string> landings;  // route landings in order, the start block first, the goal last
    std::vector<Launch> launches;       // launches[i]: the launch off landings[i]
    Heading last_heading{0, 1};
    bool collides = false;  // a hop or distractor overlaps the course, or sits in a landing's standing room
};

// The genome of a Launchpad map from its `provenance.hops`.
Genome genome_from_provenance(const pkc::Value& provenance);
pkc::Value genome_value(const Genome& genome);
Course build(const Genome& genome);
// A distractor of `kind` off route landing `after`, sideways to `side` (+1 right, -1 left of the launch heading).
Distractor make_distractor(const Course& course, int after, DistractorKind kind, int side);

struct Descriptor {
    int techniques = 0;  // distinct hop techniques
    int landings = 0;    // route landings after the start
    int turns = 0;       // turnaround hops
};
Descriptor describe(const Genome& genome);

}  // namespace learned_search
