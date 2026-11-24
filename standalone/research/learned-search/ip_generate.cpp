// Generates one Infinite Parkour tier map from a seed. Each proposed hop is accepted only when the anchored
// solve of the course so far finds a route that passes its independent replay; a hop is resampled up to
// eight times, then the course ends. The solver runs as `tools.profiling.run` in a subprocess, with the
// caller's environment (PKC_NATIVE_CORE, PKC_IPOPT_PYTHON).
//
// ip_generate --seed N --out DIR --standalone DIR --python PATH
#include <filesystem>
#include <fstream>
#include <iostream>
#include <map>

#include "ip_generator.hpp"
#include "solver_run.hpp"
#include "pkc/canonical.hpp"
#include "value_ops.hpp"

namespace fs = std::filesystem;
using namespace learned_search;
using pkc::Array;
using pkc::Object;
using pkc::Value;
using pkc::integer_value;
using pkc::object;
using pkc::text;

namespace {

constexpr int kAttempts = 8;
constexpr int kMinBlocks = 3;
constexpr int kMaxBlocks = 10;

Value hop_value(const Hop& hop) {
    return object({{"distance", integer_value(hop.distance)},
                   {"height", integer_value(hop.height)},
                   {"offset", integer_value(hop.offset)},
                   {"runway", integer_value(hop.runway)},
                   {"turn", integer_value(hop.turn)}});
}

}  // namespace

int main(int argc, char** argv) {
    std::map<std::string, std::string> args;
    for (int i = 1; i + 1 < argc; i += 2) args[argv[i]] = argv[i + 1];
    for (const char* required : {"--seed", "--out", "--standalone", "--python"})
        if (!args.count(required)) {
            std::cerr << "usage: ip_generate --seed N --out DIR --standalone DIR --python PATH\n";
            return 2;
        }
    std::uint64_t seed = std::stoull(args["--seed"]);
    fs::path out = fs::absolute(args["--out"]);
    fs::path standalone = fs::absolute(args["--standalone"]);
    if (fs::exists(out)) {
        std::cerr << out << " exists; use a fresh directory\n";
        return 2;
    }
    fs::create_directories(out / "solves");

    Rng rng(seed);
    IpWeights weights;
    CourseSettings settings;
    int target = kMinBlocks + static_cast<int>(rng.pick(std::vector<double>(kMaxBlocks - kMinBlocks + 1, 1.)));
    std::vector<CourseBlock> course{{0, 0, 0, {0, 1}, static_cast<int>(rng.pick(weights.runway_weights)) + 1}};
    Array hops;
    std::ofstream log(out / "proposals.jsonl");
    std::string witness;
    while (static_cast<int>(course.size()) < target) {
        bool placed = false;
        for (int attempt = 0; attempt < kAttempts && !placed; ++attempt) {
            Hop hop = propose(rng, weights);
            CourseBlock next = place(course.back(), hop);
            std::string name = "b" + std::to_string(course.size() + 1) + "-try" + std::to_string(attempt);
            Object record{{"block", integer_value(static_cast<std::int64_t>(course.size()) + 1)},
                          {"attempt", integer_value(attempt)},
                          {"hop", hop_value(hop)}};
            if (collides(course, next)) {
                record.emplace_back("outcome", text("collision"));
            } else {
                std::vector<CourseBlock> candidate = course;
                candidate.push_back(next);
                Solve solve = run_solve(standalone, args["--python"], out / "solves" / name,
                                        course_case(candidate, true, settings, object({})));
                bool accepted = route_found(solve);
                for (auto& field : solve_fields(solve, accepted ? "accepted" : "rejected")) record.push_back(std::move(field));
                if (accepted) {
                    course.push_back(next);
                    hops.push_back(hop_value(hop));
                    witness = "solves/" + name;
                    placed = true;
                }
            }
            log << pkc::dumps(object(std::move(record)), false, true) << '\n';
        }
        if (!placed) break;
    }

    std::string status = static_cast<int>(course.size()) == target ? "complete"
                         : static_cast<int>(course.size()) >= kMinBlocks ? "ended_early" : "too_short";
    Value provenance = object({{"generator", text("learned-search ip tier")},
                               {"seed", integer_value(static_cast<std::int64_t>(seed))},
                               {"targetBlocks", integer_value(target)},
                               {"status", text(status)},
                               {"hops", pkc::array(hops)},
                               {"witness", text(witness)},
                               {"sourceRevision", text(source_revision(standalone))}});
    write_case((out / "map.json").string(), course_case(course, true, settings, provenance));
    write_case((out / "map-open.json").string(), course_case(course, false, settings, provenance));
    std::cout << out.string() << ' ' << status << ' ' << course.size() << " blocks\n";
    return 0;
}
