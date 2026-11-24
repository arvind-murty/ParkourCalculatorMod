// Generates one Infinite Parkour tier map from a seed. Each proposed hop is accepted only when the anchored
// solve of the course so far finds a route that passes its independent replay; a hop is resampled up to
// eight times, then the course ends. The solver runs as `tools.profiling.run` in a subprocess, with the
// caller's environment (PKC_NATIVE_CORE, PKC_IPOPT_PYTHON).
//
// ip_generate --seed N --out DIR --standalone DIR --python PATH
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <map>
#include <sstream>

#include "ip_generator.hpp"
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

std::string quoted(const std::string& s) { return "'" + s + "'"; }

std::string read_file(const fs::path& path) {
    std::ifstream in(path);
    std::stringstream text;
    text << in.rdbuf();
    if (!in) throw std::runtime_error("cannot read " + path.string());
    return text.str();
}

std::string command_output(const std::string& command) {
    std::string out;
    FILE* pipe = popen(command.c_str(), "r");
    if (!pipe) throw std::runtime_error("cannot run " + command);
    char buffer[256];
    while (fgets(buffer, sizeof buffer, pipe)) out += buffer;
    pclose(pipe);
    while (!out.empty() && (out.back() == '\n' || out.back() == ' ')) out.pop_back();
    return out;
}

struct Outcome {
    bool accepted = false;
    Object fields;
};

Outcome solve(const fs::path& standalone, const std::string& python, const fs::path& dir, const CaseSpec& spec) {
    fs::create_directories(dir.parent_path());
    fs::path input = dir.string() + ".json";
    write_case(input.string(), spec);
    std::string command = "cd " + quoted(standalone.string()) + " && " + quoted(python) +
                          " -B -m tools.profiling.run --input " + quoted(input.string()) + " --output " +
                          quoted(dir.string()) + " --seconds " + std::to_string(spec.seconds) +
                          " --profile-mode none > " + quoted(dir.string() + ".log") + " 2>&1";
    Outcome outcome;
    if (std::system(command.c_str()) != 0) {
        std::cerr << "solver failed, see " << dir.string() << ".log\n";
        outcome.fields.emplace_back("outcome", text("solver_error"));
        return outcome;
    }
    Value summary = pkc::loads(read_file(dir / "summary.json"));
    const pkc::Object& s = pkc::fields(summary);
    const Value& ticks = pkc::at(s, "ticks");
    bool passed = std::get<bool>(pkc::at(s, "allReplaysPassed").data);
    outcome.accepted = !pkc::is_null(ticks) && passed;
    outcome.fields = {{"outcome", text(outcome.accepted ? "accepted" : "rejected")},
                      {"ticks", ticks},
                      {"termination", pkc::at(s, "termination")},
                      {"solverCalls", pkc::at(pkc::fields(pkc::at(s, "work")), "solverCalls")},
                      {"expandedPrefixes", pkc::at(s, "expandedPrefixes")},
                      {"allReplaysPassed", pkc::at(s, "allReplaysPassed")}};
    return outcome;
}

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
                Outcome outcome = solve(standalone, args["--python"], out / "solves" / name,
                                        course_case(candidate, true, settings, object({})));
                for (auto& field : outcome.fields) record.push_back(std::move(field));
                if (outcome.accepted) {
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
                               {"sourceRevision", text(command_output("git -C " + quoted(standalone.string()) +
                                                                      " rev-parse HEAD"))}});
    write_case((out / "map.json").string(), course_case(course, true, settings, provenance));
    write_case((out / "map-open.json").string(), course_case(course, false, settings, provenance));
    std::cout << out.string() << ' ' << status << ' ' << course.size() << " blocks\n";
    return 0;
}
