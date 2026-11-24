// MAP-Elites over Launchpad maps (P3). The archive starts from a launchpad_batch.sh run (each map's genome, witness
// and auto-anchored oracle), then repeatedly mutates an elite, rebuilds it, verifies it with the anchored witness
// solve (route landings anchored, distractors never) and scores it with the auto-anchored oracle. Fitness is the
// oracle's solver calls when it ends exhausted with a route; other maps go to the unsolved pool, never scored.
// A distractor is kept only when the witness ticks are no worse than the parent's.
//
// archive_run --seeds DIR --out DIR --standalone DIR --python PATH --iterations N --seed S [--oracle-seconds 30]
#include <algorithm>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <map>
#include <optional>
#include <sstream>

#include "auto_anchors.hpp"
#include "genome.hpp"
#include "pkc/canonical.hpp"
#include "solver_run.hpp"
#include "value_ops.hpp"

namespace fs = std::filesystem;
using namespace learned_search;
using pkc::Object;
using pkc::Value;
using pkc::integer_value;
using pkc::object;
using pkc::real;
using pkc::text;

namespace {

struct Scored {
    Genome genome;
    std::int64_t witness_ticks = -1;
    std::optional<std::int64_t> fitness;  // oracle solver calls; empty when unsolved
    std::string source;
};

using Cell = std::tuple<int, int, int>;

Cell cell_of(const Genome& genome) {
    const Descriptor d = describe(genome);
    const int bucket = d.landings <= 4 ? 0 : d.landings <= 6 ? 1 : d.landings <= 8 ? 2 : 3;
    return {d.techniques, bucket, std::min(d.turns, 2)};
}

std::string cell_name(const Cell& c) {
    static const char* buckets[] = {"3-4", "5-6", "7-8", "9+"};
    return std::to_string(std::get<0>(c)) + " techniques, " + buckets[std::get<1>(c)] + " landings, " +
           (std::get<2>(c) == 2 ? std::string("2+") : std::to_string(std::get<2>(c))) + " turns";
}

std::optional<std::int64_t> integer(const Value& v) {
    if (std::holds_alternative<std::int64_t>(v.data)) return std::get<std::int64_t>(v.data);
    return std::nullopt;
}

Value read_json(const fs::path& path) { return pkc::loads(read_file(path)); }

CaseSpec course_spec(const Course& course, const CourseSettings& settings, bool witness) {
    CaseSpec spec = launchpad_case(course.blocks, course.landings.back(), false, course.last_heading, settings, object({}));
    if (witness)
        spec.anchors.assign(course.landings.begin() + 1, course.landings.end() - 1);
    else
        spec.anchors = plan_anchors(pkc::at(pkc::fields(make_case(spec)), "request")).anchors;
    return spec;
}

// Fitness from an oracle summary: solver calls of an exhausted run with a route.
std::optional<std::int64_t> fitness_of(const Value& summary) {
    const Object& s = pkc::fields(summary);
    if (pkc::as_text(pkc::at(s, "termination")) != "exhausted" || !integer(pkc::at(s, "ticks"))) return std::nullopt;
    return integer(pkc::at(pkc::fields(pkc::at(s, "work")), "solverCalls"));
}

double pixel(double v) { return std::round(v * 16) / 16; }

}  // namespace

int main(int argc, char** argv) {
    std::map<std::string, std::string> args;
    for (int i = 1; i + 1 < argc; i += 2) args[argv[i]] = argv[i + 1];
    for (const char* required : {"--seeds", "--out", "--standalone", "--python", "--iterations", "--seed"})
        if (!args.count(required)) {
            std::cerr << "usage: archive_run --seeds DIR --out DIR --standalone DIR --python PATH --iterations N --seed S"
                         " [--oracle-seconds 30]\n";
            return 2;
        }
    fs::path seeds = fs::absolute(args["--seeds"]), out = fs::absolute(args["--out"]);
    fs::path standalone = fs::absolute(args["--standalone"]);
    if (fs::exists(out)) {
        std::cerr << out << " exists; use a fresh directory\n";
        return 2;
    }
    fs::create_directories(out / "solves");
    const int iterations = std::stoi(args["--iterations"]);
    CourseSettings settings;
    settings.movement_types = {"normal", "stepping", "ceiling"};
    settings.max_inputs = 200;
    CourseSettings oracle = settings;
    if (args.count("--oracle-seconds")) oracle.seconds = std::stoll(args["--oracle-seconds"]);
    Rng rng(std::stoull(args["--seed"]));

    std::map<Cell, Scored> archive;
    std::vector<Scored> unsolved;
    std::vector<std::int64_t> seed_fitness;
    auto offer = [&](Scored scored) {
        if (!scored.fitness) {
            unsolved.push_back(std::move(scored));
            return false;
        }
        Cell c = cell_of(scored.genome);
        auto it = archive.find(c);
        if (it != archive.end() && it->second.fitness >= scored.fitness) return false;
        archive[c] = std::move(scored);
        return true;
    };

    // Seed the archive from the batch, with the scores it already has.
    std::vector<fs::path> maps;
    for (const auto& entry : fs::directory_iterator(seeds))
        if (entry.is_directory() && fs::exists(entry.path() / "map.json") && fs::exists(entry.path() / "oracle/summary.json"))
            maps.push_back(entry.path());
    std::sort(maps.begin(), maps.end());
    for (const auto& m : maps) {
        Value map = read_json(m / "map.json");
        const Value& provenance = pkc::at(pkc::fields(map), "provenance");
        Scored s;
        s.genome = genome_from_provenance(provenance);
        if (s.genome.hops.empty()) continue;
        Value witness = read_json(m / pkc::as_text(pkc::at(pkc::fields(provenance), "witness")) / "summary.json");
        s.witness_ticks = integer(pkc::at(pkc::fields(witness), "ticks")).value_or(-1);
        s.fitness = fitness_of(read_json(m / "oracle/summary.json"));
        s.source = m.filename().string();
        if (s.fitness) seed_fitness.push_back(*s.fitness);
        offer(std::move(s));
    }
    std::cout << "seeded " << archive.size() << " cells from " << maps.size() << " maps\n";

    std::ofstream log(out / "archive.jsonl");
    for (int iteration = 0; iteration < iterations && !archive.empty(); ++iteration) {
        auto parent_it = archive.begin();
        std::advance(parent_it, static_cast<long>(rng.pick(std::vector<double>(archive.size(), 1.))));
        const Scored& parent = parent_it->second;
        Genome child = parent.genome;
        Course parent_course = build(parent.genome);
        std::string mutation;
        const int op = static_cast<int>(rng.pick({3, 2, 1, 1}));
        if (op == 0) {
            std::vector<int> dials;
            for (std::size_t i = 0; i < child.hops.size(); ++i)
                if (gap_range(child.hops[i].spec).dial) dials.push_back(static_cast<int>(i));
            if (dials.empty()) continue;
            HopGene& gene = child.hops[dials[rng.pick(std::vector<double>(dials.size(), 1.))]];
            const GapRange range = gap_range(gene.spec);
            const double step = std::vector<double>{-2, -1, 1, 2}[rng.pick({1, 1, 1, 1})] / 16;
            gene.gap = std::clamp(pixel(gene.gap + step), std::ceil(range.lo * 16) / 16, range.hi);
            mutation = "jitter";
        } else if (op == 1) {
            const auto kind = static_cast<DistractorKind>(rng.pick({1, 1, 1}));
            const int landings = static_cast<int>(parent_course.landings.size());
            const int limit = kind == DistractorKind::Decoy ? landings : landings - 1;
            child.distractors.push_back(
                make_distractor(parent_course, static_cast<int>(rng.pick(std::vector<double>(limit, 1.))), kind,
                                rng.uniform() < .5 ? 1 : -1));
            mutation = std::string("add_") + distractor_name(kind);
        } else if (op == 2) {
            if (child.distractors.empty()) continue;
            child.distractors.erase(child.distractors.begin() +
                                    static_cast<long>(rng.pick(std::vector<double>(child.distractors.size(), 1.))));
            mutation = "remove_distractor";
        } else {
            HopGene& gene = child.hops[rng.pick(std::vector<double>(child.hops.size(), 1.))];
            gene.spec = sample_hop(rng, sample_technique(rng));
            gene.gap = std::ceil(gap_range(gene.spec).lo * 16) / 16;
            mutation = "swap";
        }
        // A distractor hangs off a route landing by index; a swap or jitter moves the route, so re-place them.
        Course placed = build(Genome{child.hops, {}});
        for (auto& d : child.distractors) {
            const int landings = static_cast<int>(placed.landings.size());
            if (d.after >= landings || (d.kind != DistractorKind::Decoy && d.after + 1 >= landings)) d.after = 0;
            d = make_distractor(placed, d.after, d.kind, d.side);
        }
        Course course = build(child);
        Object record{{"iteration", integer_value(iteration)},
                      {"parent", text(parent.source)},
                      {"mutation", text(mutation)},
                      {"genome", genome_value(child)}};
        std::string name = "i" + std::to_string(iteration);
        Scored scored{child, -1, std::nullopt, name};
        if (course.collides) {
            record.emplace_back("outcome", text("collision"));
        } else {
            Solve witness = run_solve(standalone, args["--python"], out / "solves" / (name + "-witness"),
                                      course_spec(course, settings, true));
            const bool found = route_found(witness);
            scored.witness_ticks = found ? integer(pkc::at(pkc::fields(witness.summary), "ticks")).value_or(-1) : -1;
            record.emplace_back("witness", object(solve_fields(witness, found ? "passed" : "no_route")));
            const bool distractor = mutation.rfind("add_", 0) == 0;
            if (!found) {
                record.emplace_back("outcome", text("unverified"));
            } else if (distractor && scored.witness_ticks > parent.witness_ticks) {
                record.emplace_back("outcome", text("distractor_slows_witness"));
            } else {
                Solve scored_solve = run_solve(standalone, args["--python"], out / "solves" / (name + "-oracle"),
                                               course_spec(course, oracle, false));
                if (scored_solve.ran) scored.fitness = fitness_of(scored_solve.summary);
                record.emplace_back("oracle", object(solve_fields(scored_solve, "scored")));
                const Cell c = cell_of(child);
                record.emplace_back("cell", text(cell_name(c)));
                const bool inserted = offer(scored);
                record.emplace_back("outcome", text(inserted ? "inserted" : scored.fitness ? "dominated" : "unsolved"));
            }
        }
        log << pkc::dumps(object(std::move(record)), false, true) << '\n';
        log.flush();
    }

    // The archive's cells, and its median fitness against the seed maps (random generation).
    auto median = [](std::vector<std::int64_t> v) {
        if (v.empty()) return -1.;
        std::sort(v.begin(), v.end());
        return v.size() % 2 ? static_cast<double>(v[v.size() / 2]) : (v[v.size() / 2 - 1] + v[v.size() / 2]) / 2.;
    };
    std::vector<std::int64_t> elite_fitness;
    std::ofstream cells(out / "cells.md");
    cells << "| cell | fitness (solver calls) | witness ticks | source |\n|---|---|---|---|\n";
    pkc::Array elites;
    for (const auto& [c, s] : archive) {
        elite_fitness.push_back(*s.fitness);
        cells << "| " << cell_name(c) << " | " << *s.fitness << " | " << s.witness_ticks << " | " << s.source << " |\n";
        elites.push_back(object({{"cell", text(cell_name(c))},
                                 {"fitness", integer_value(*s.fitness)},
                                 {"witnessTicks", integer_value(s.witness_ticks)},
                                 {"source", text(s.source)},
                                 {"genome", genome_value(s.genome)}}));
    }
    cells << "\n" << archive.size() << " cells; median fitness " << median(elite_fitness) << " (seed maps "
          << median(seed_fitness) << " over " << seed_fitness.size() << " solved); unsolved pool " << unsolved.size()
          << "\n";
    std::ofstream(out / "elites.json") << pkc::dumps(pkc::array(std::move(elites)), false, true) << '\n';
    std::cout << archive.size() << " cells, median fitness " << median(elite_fitness) << ", seed maps "
              << median(seed_fitness) << ", unsolved " << unsolved.size() << '\n';
    return 0;
}
