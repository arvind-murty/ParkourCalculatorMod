#include "solver_run.hpp"

#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <iostream>
#include <sstream>

#include "pkc/canonical.hpp"
#include "value_ops.hpp"

namespace fs = std::filesystem;

namespace learned_search {

namespace {

std::string quoted(const std::string& s) { return "'" + s + "'"; }

// pkc_solve replays its incumbent independently and fails the solve when that replay fails.
bool replays_passed(const pkc::Object& summary) {
    const pkc::Value* validation = pkc::get(summary, "validation");
    if (!validation || pkc::is_null(*validation)) return false;
    for (const pkc::Value& replay : pkc::items(*validation))
        if (!pkc::is_truthy(pkc::at(pkc::fields(replay), "passed"))) return false;
    return true;
}

}  // namespace

std::string read_file(const fs::path& path) {
    std::ifstream in(path);
    std::stringstream text;
    text << in.rdbuf();
    if (!in) throw std::runtime_error("cannot read " + path.string());
    return text.str();
}

std::string source_revision(const fs::path& standalone) {
    std::string out;
    FILE* pipe = popen(("git -C " + quoted(standalone.string()) + " rev-parse HEAD").c_str(), "r");
    if (!pipe) throw std::runtime_error("cannot run git");
    char buffer[256];
    while (fgets(buffer, sizeof buffer, pipe)) out += buffer;
    pclose(pipe);
    while (!out.empty() && (out.back() == '\n' || out.back() == ' ')) out.pop_back();
    return out;
}

Solve run_solve(const fs::path& standalone, const std::string& python, const fs::path& dir, const CaseSpec& spec) {
    fs::create_directories(dir.parent_path());
    fs::path input = dir.string() + ".json";
    write_case(input.string(), spec);
    std::string command = "cd " + quoted(standalone.string()) + " && " + quoted(python) +
                          " -B -m tools.profiling.run --input " + quoted(input.string()) + " --output " +
                          quoted(dir.string()) + " --seconds " + std::to_string(spec.seconds) + " > " + quoted(dir.string() + ".log") + " 2>&1";
    Solve solve;
    solve.dir = dir;
    if (std::system(command.c_str()) != 0) {
        std::cerr << "solver failed, see " << dir.string() << ".log\n";
        return solve;
    }
    solve.ran = true;
    solve.summary = pkc::loads(read_file(dir / "summary.json"));
    return solve;
}

bool route_found(const Solve& solve) {
    if (!solve.ran) return false;
    const pkc::Object& s = pkc::fields(solve.summary);
    return !pkc::is_null(pkc::at(s, "ticks")) && replays_passed(s);
}

pkc::Object solve_fields(const Solve& solve, const std::string& outcome) {
    if (!solve.ran) return {{"outcome", pkc::text("solver_error")}};
    const pkc::Object& s = pkc::fields(solve.summary);
    return {{"outcome", pkc::text(outcome)},
            {"ticks", pkc::at(s, "ticks")},
            {"termination", pkc::at(s, "termination")},
            {"solverCalls", pkc::at(pkc::fields(pkc::at(s, "work")), "solverCalls")},
            {"expandedPrefixes", pkc::at(s, "expandedPrefixes")},
            {"allReplaysPassed", pkc::boolean(replays_passed(s))}};
}

pkc::Value final_route(const Solve& solve, const std::string& goal) {
    // The solved route with the summary's ticks and objective; an unsolved record can share its program ticks.
    const pkc::Object& s = pkc::fields(solve.summary);
    const std::string ticks = pkc::canonical_json(pkc::at(s, "ticks")), objective = pkc::canonical_json(pkc::at(s, "objective"));
    pkc::Value routes = pkc::loads(read_file(solve.dir / "routes.json"));
    pkc::Value best = pkc::kNull;
    for (const auto& route : pkc::items(routes)) {
        const pkc::Object& r = pkc::fields(route);
        if (pkc::as_text(pkc::at(r, "goal")) == goal && pkc::canonical_json(pkc::at(r, "solvedTicks")) == ticks &&
            pkc::canonical_json(pkc::at(r, "objective")) == objective)
            best = route;
    }
    return best;
}

}  // namespace learned_search
