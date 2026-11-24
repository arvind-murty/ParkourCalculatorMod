// Generates one Launchpad tier map from a seed: 3 to 8 hop templates. Each template's gap is bisected with the
// anchored solve of the course so far (a probe passes when a route passes its replay), then placed at the found
// edge less a sampled margin and verified; the placed hop's witness must use the template's technique, else the
// widest passing probe whose witness did is placed. An easier gap may not need the technique, so the bisection
// itself does not ask for it. A template that fails at its
// easiest gap is redrawn up to four times, then the course ends.
//
// launchpad_generate --seed N --out DIR --standalone DIR --python PATH [--techniques jump,neo,...]
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <map>
#include <sstream>

#include "launchpad_generator.hpp"
#include "pkc/canonical.hpp"
#include "solver_run.hpp"
#include "value_ops.hpp"

namespace fs = std::filesystem;
using namespace learned_search;
using pkc::Array;
using pkc::Object;
using pkc::Value;
using pkc::integer_value;
using pkc::object;
using pkc::real;
using pkc::text;

namespace {

constexpr int kAttempts = 4;
constexpr int kBisections = 4;
constexpr int kMinHops = 3;
constexpr int kMaxHops = 8;
const std::vector<double> kMargins{0, 1. / 16, 2. / 16, 4. / 16, 8. / 16};
const std::vector<double> kMarginWeights{3, 2, 2, 2, 1};

double pixel(double gap) { return std::round(gap * 16) / 16; }

Value spec_value(const HopSpec& spec) {
    return object({{"technique", text(technique_name(spec.technique))},
                   {"dy", real(spec.dy)},
                   {"ceiling", real(spec.ceiling)},
                   {"depth", real(spec.depth)},
                   {"side", integer_value(spec.side)}});
}

Technique named(const std::string& name) {
    for (int t = 0; t < kTechniques; ++t)
        if (name == technique_name(static_cast<Technique>(t))) return static_cast<Technique>(t);
    throw std::invalid_argument("unknown technique " + name);
}

}  // namespace

int main(int argc, char** argv) {
    std::map<std::string, std::string> args;
    for (int i = 1; i + 1 < argc; i += 2) args[argv[i]] = argv[i + 1];
    for (const char* required : {"--seed", "--out", "--standalone", "--python"})
        if (!args.count(required)) {
            std::cerr << "usage: launchpad_generate --seed N --out DIR --standalone DIR --python PATH [--techniques a,b]\n";
            return 2;
        }
    std::vector<Technique> only;
    if (args.count("--techniques")) {
        std::stringstream list(args["--techniques"]);
        for (std::string name; std::getline(list, name, ',');) only.push_back(named(name));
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
    CourseSettings settings;
    settings.movement_types = {"normal", "stepping", "ceiling"};
    settings.max_inputs = 200;  // the solver's schema maximum (movement/settings.py); courses that outgrow it end early
    int target = kMinHops + static_cast<int>(rng.pick(std::vector<double>(kMaxHops - kMinHops + 1, 1.)));
    std::vector<Placed> course;
    Launch launch = start_launch(course);
    Array hops;
    std::ofstream log(out / "proposals.jsonl");
    std::string witness;
    int next_id = 2, placed_hops = 0;
    while (placed_hops < target) {
        bool placed = false;
        for (int attempt = 0; attempt < kAttempts && !placed; ++attempt) {
            Technique technique = only.empty() ? sample_technique(rng) : only[rng.pick(std::vector<double>(only.size(), 1.))];
            HopSpec spec = sample_hop(rng, technique);
            GapRange range = gap_range(spec);
            std::string name = "h" + std::to_string(placed_hops + 1) + "-try" + std::to_string(attempt);
            Array probes;
            struct Pass {
                Built built;
                std::string dir;
                bool used;
            };
            std::map<double, Pass> passed;
            auto probe = [&](double gap) {
                Built built = build_hop(launch, spec, gap, next_id);
                Object record{{"gap", real(gap)}};
                bool ok = false;
                if (collides(course, built)) {
                    record.emplace_back("outcome", text("collision"));
                } else {
                    std::vector<Placed> candidate = course;
                    candidate.insert(candidate.end(), built.blocks.begin(), built.blocks.end());
                    std::string dir = name + "-p" + std::to_string(probes.size());
                    Solve solve = run_solve(standalone, args["--python"], out / "solves" / dir,
                                            launchpad_case(candidate, built.landing, true, built.next.heading, settings,
                                                           object({})));
                    bool found = route_found(solve);
                    bool used = found && technique_used(spec, built, final_route(solve, built.landing), launch.block);
                    ok = found;
                    for (auto& field : solve_fields(solve, found ? "passed" : "no_route")) record.push_back(std::move(field));
                    record.emplace_back("techniqueUsed", pkc::boolean(used));
                    if (ok) passed[gap] = {built, "solves/" + dir, used};
                }
                probes.push_back(object(std::move(record)));
                return ok;
            };
            Object hop{{"hop", integer_value(placed_hops + 1)}, {"attempt", integer_value(attempt)}, {"spec", spec_value(spec)}};
            double lo = std::ceil(range.lo * 16) / 16, hi = range.hi, place = lo;
            if (probe(lo)) {
                if (range.dial) {
                    for (int i = 0; i < kBisections; ++i) {
                        double mid = pixel((lo + hi) / 2);
                        if (mid <= lo || mid >= hi) break;
                        (probe(mid) ? lo : hi) = mid;
                    }
                    double margin = kMargins[rng.pick(kMarginWeights)];
                    place = std::max(range.lo, pixel(lo - margin));
                    hop.emplace_back("edge", real(lo));
                    hop.emplace_back("margin", real(margin));
                    // Bisection assumes a smaller gap stays feasible; a failure here is logged and the edge is kept.
                    if (!passed.count(place) && !probe(place)) {
                        hop.emplace_back("nonMonotone", pkc::boolean(true));
                        place = lo;
                    }
                }
                if (!passed.at(place).used) {
                    double fallback = -1;
                    for (const auto& [gap, pass] : passed)
                        if (pass.used && gap <= lo) fallback = gap;
                    hop.emplace_back("techniqueFallback", real(fallback));
                    if (fallback < 0) {
                        hop.emplace_back("outcome", text("technique_unused"));
                        hop.emplace_back("probes", pkc::array(std::move(probes)));
                        log << pkc::dumps(object(std::move(hop)), false, true) << '\n';
                        continue;
                    }
                    place = fallback;
                }
                const Built& built = passed.at(place).built;
                const std::string& dir = passed.at(place).dir;
                course.insert(course.end(), built.blocks.begin(), built.blocks.end());
                next_id += static_cast<int>(built.blocks.size());
                launch = built.next;
                witness = dir;
                placed = true;
                hop.emplace_back("gap", real(place));
                hop.emplace_back("landing", text(built.landing));
                hops.push_back(object({{"spec", spec_value(spec)}, {"gap", real(place)}, {"landing", text(built.landing)}}));
                ++placed_hops;
            }
            hop.emplace_back("outcome", text(placed ? "placed" : "redrawn"));
            hop.emplace_back("probes", pkc::array(std::move(probes)));
            log << pkc::dumps(object(std::move(hop)), false, true) << '\n';
        }
        if (!placed) break;
    }

    std::string status = placed_hops == target ? "complete" : placed_hops >= kMinHops ? "ended_early" : "too_short";
    Value provenance = object({{"generator", text("learned-search launchpad tier")},
                               {"seed", integer_value(static_cast<std::int64_t>(seed))},
                               {"targetHops", integer_value(target)},
                               {"status", text(status)},
                               {"hops", pkc::array(hops)},
                               {"witness", text(witness)},
                               {"sourceRevision", text(source_revision(standalone))}});
    std::string goal = launch.block;
    if (placed_hops == 0) {
        std::cout << out.string() << " too_short 0 hops\n";
        return 0;
    }
    write_case((out / "map.json").string(), launchpad_case(course, goal, true, launch.heading, settings, provenance));
    write_case((out / "map-open.json").string(), launchpad_case(course, goal, false, launch.heading, settings, provenance));
    std::cout << out.string() << ' ' << status << ' ' << placed_hops << " hops\n";
    return 0;
}
