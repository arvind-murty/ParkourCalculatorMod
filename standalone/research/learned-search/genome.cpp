#include "genome.hpp"

#include <cmath>
#include <set>
#include <stdexcept>

#include "value_ops.hpp"

namespace learned_search {

namespace {

Technique technique_named(const std::string& name) {
    for (int t = 0; t < kTechniques; ++t)
        if (name == technique_name(static_cast<Technique>(t))) return static_cast<Technique>(t);
    throw std::invalid_argument("unknown technique " + name);
}

double number(const pkc::Value& v) {
    double out = 0;
    if (!pkc::numeric(v, out)) throw std::invalid_argument("expected a number");
    return out;
}

double pixel(double v) { return std::round(v * 16) / 16; }

// A full block whose top face is centred at (x, z) and sits at `top`.
Box cell(double x, double z, double top) { return {x - .5, top - 1, z - .5, x + .5, top, z + .5}; }

const Box& box_of(const Course& course, const std::string& id) {
    for (const auto& b : course.blocks)
        if (b.id == id) return b.box;
    throw std::invalid_argument("no block " + id);
}

}  // namespace

const char* distractor_name(DistractorKind kind) {
    switch (kind) {
        case DistractorKind::Decoy: return "decoy";
        case DistractorKind::Parallel: return "parallel";
        case DistractorKind::Shortcut: return "shortcut";
    }
    return "?";
}

Genome genome_from_provenance(const pkc::Value& provenance) {
    Genome genome;
    for (const auto& hop : pkc::items(pkc::at(pkc::fields(provenance), "hops"))) {
        const pkc::Object& h = pkc::fields(hop);
        const pkc::Object& s = pkc::fields(pkc::at(h, "spec"));
        HopGene gene;
        gene.spec.technique = technique_named(pkc::as_text(pkc::at(s, "technique")));
        gene.spec.dy = number(pkc::at(s, "dy"));
        gene.spec.ceiling = number(pkc::at(s, "ceiling"));
        gene.spec.depth = number(pkc::at(s, "depth"));
        gene.spec.side = static_cast<int>(number(pkc::at(s, "side")));
        gene.gap = number(pkc::at(h, "gap"));
        genome.hops.push_back(gene);
    }
    return genome;
}

pkc::Value genome_value(const Genome& genome) {
    pkc::Array hops, distractors;
    for (const auto& g : genome.hops)
        hops.push_back(pkc::object({{"spec", pkc::object({{"technique", pkc::text(technique_name(g.spec.technique))},
                                                          {"dy", pkc::real(g.spec.dy)},
                                                          {"ceiling", pkc::real(g.spec.ceiling)},
                                                          {"depth", pkc::real(g.spec.depth)},
                                                          {"side", pkc::integer_value(g.spec.side)}})},
                                    {"gap", pkc::real(g.gap)}}));
    for (const auto& d : genome.distractors)
        distractors.push_back(pkc::object(
            {{"after", pkc::integer_value(d.after)},
             {"kind", pkc::text(distractor_name(d.kind))},
             {"side", pkc::integer_value(d.side)},
             {"box", pkc::array({pkc::real(d.box.x0), pkc::real(d.box.y0), pkc::real(d.box.z0), pkc::real(d.box.x1),
                                 pkc::real(d.box.y1), pkc::real(d.box.z1)})}}));
    return pkc::object({{"hops", pkc::array(std::move(hops))}, {"distractors", pkc::array(std::move(distractors))}});
}

Course build(const Genome& genome) {
    Course course;
    Launch launch = start_launch(course.blocks);
    course.landings.push_back(launch.block);
    course.launches.push_back(launch);
    int next_id = 2;
    for (const auto& gene : genome.hops) {
        Built built = build_hop(launch, gene.spec, gene.gap, next_id);
        course.collides = course.collides || collides(course.blocks, built);
        course.blocks.insert(course.blocks.end(), built.blocks.begin(), built.blocks.end());
        next_id += static_cast<int>(built.blocks.size());
        launch = built.next;
        course.landings.push_back(built.landing);
        course.launches.push_back(launch);
    }
    course.last_heading = launch.heading;
    for (const auto& d : genome.distractors) {
        Built extra;
        extra.blocks.push_back({"b" + std::to_string(next_id++), d.box, true});
        course.collides = course.collides || collides(course.blocks, extra);
        course.blocks.push_back(extra.blocks.front());
    }
    return course;
}

Distractor make_distractor(const Course& course, int after, DistractorKind kind, int side) {
    if (after < 0 || after >= static_cast<int>(course.landings.size()))
        throw std::invalid_argument("no route landing " + std::to_string(after));
    const Launch& l = course.launches[after];
    const Heading h = l.heading, r{-h.z, h.x};
    Distractor d{after, kind, side, {}};
    switch (kind) {
        case DistractorKind::Decoy:
            // Two blocks of air beside the launch cell, at its height.
            d.box = cell(l.x + 3 * side * r.x, l.z + 3 * side * r.z, l.top);
            break;
        case DistractorKind::Parallel:
        case DistractorKind::Shortcut: {
            if (after + 1 >= static_cast<int>(course.landings.size()))
                throw std::invalid_argument("the goal has no next landing");
            const Box& next = box_of(course, course.landings[after + 1]);
            double nx = (next.x0 + next.x1) / 2, nz = (next.z0 + next.z1) / 2;
            if (kind == DistractorKind::Parallel) {
                // Halfway between the launch and the next landing, two blocks of air to the side.
                d.box = cell(pixel((l.x + nx) / 2 + 3 * side * r.x), pixel((l.z + nz) / 2 + 3 * side * r.z),
                             std::min(l.top, next.y1));
            } else {
                // Past the next landing along its own launch heading, one cell to the side.
                const Launch& n = course.launches[after + 1];
                const Heading nr{-n.heading.z, n.heading.x};
                d.box = cell(n.x + 3 * n.heading.x + side * nr.x, n.z + 3 * n.heading.z + side * nr.z, next.y1);
            }
            break;
        }
    }
    return d;
}

Descriptor describe(const Genome& genome) {
    std::set<Technique> techniques;
    Descriptor out;
    for (const auto& g : genome.hops) {
        techniques.insert(g.spec.technique);
        out.turns += g.spec.technique == Technique::Turnaround;
    }
    out.techniques = static_cast<int>(techniques.size());
    out.landings = static_cast<int>(genome.hops.size());
    return out;
}

}  // namespace learned_search
