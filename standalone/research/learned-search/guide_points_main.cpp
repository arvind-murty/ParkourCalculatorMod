// guide_points --input CASE --from BLOCK --to BLOCK [--max-nodes 10] [--route B1,B2,...] [--speed V] [--top N]: lists
// the routes between two blocks in the automatic-anchor graph, ranked by their natural-jump chain from launch speed V
// (default flat momentum), with taut path length and guide points (guide_points.hpp). With --route, only that route,
// one block per step (blocks the solver merges into one face can be listed separately).
#include <algorithm>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <map>
#include <sstream>
#include <tuple>

#include "guide_points.hpp"
#include "pkc/canonical.hpp"
#include "value_ops.hpp"

using namespace learned_search;

int main(int argc, char** argv) {
    std::map<std::string, std::string> args;
    for (int i = 1; i + 1 < argc; i += 2) args[argv[i]] = argv[i + 1];
    if (!args.count("--input") || !args.count("--from") || !args.count("--to")) {
        std::cerr << "usage: guide_points --input CASE --from BLOCK --to BLOCK [--max-nodes 10] [--route B1,B2,...]"
                     " [--speed V] [--top N]\n";
        return 2;
    }
    std::ifstream in(args["--input"]);
    std::stringstream text;
    text << in.rdbuf();
    const pkc::Value request = pkc::at(pkc::fields(pkc::loads(text.str())), "request");
    const AnchorPlan plan = plan_anchors(request);
    std::vector<std::vector<std::vector<std::string>>> routes;
    if (args.count("--route")) {
        std::vector<std::vector<std::string>> steps;
        std::stringstream names(args["--route"]);
        for (std::string name; std::getline(names, name, ',');) steps.push_back({name});
        routes.push_back(steps);
    } else {
        for (const auto& route : routes_between(plan, node_of_block(plan, args["--from"]), node_of_block(plan, args["--to"]),
                                                args.count("--max-nodes") ? std::stoi(args["--max-nodes"]) : 10))
            routes.push_back(steps_of(plan, route));
    }
    // Rank by the natural-jump chain: reached, then fewest ticks, then least lost distance, then highest end speed.
    struct Row {
        std::string label;
        GuidePath path;
        ChainEstimate chain;
    };
    std::vector<Row> rows;
    const double speed = args.count("--speed") ? std::stod(args["--speed"]) : limit_speed(12);
    for (const auto& route : routes) {
        Row row{"", guide_path(request, route), {}};
        std::vector<int> periods;
        for (std::size_t k = 0; k < route.size(); ++k) {
            std::string label;
            int period = 12;
            for (const auto& b : route[k]) {
                label += (label.empty() ? "" : "+") + b;
                period = std::min(period, plan.nodes[node_of_block(plan, b)].period);
            }
            row.label += (k ? " " : "") + label;
            periods.push_back(period);
        }
        if (row.path.length >= 0) row.chain = natural_chain(row.path, periods, speed);
        rows.push_back(row);
    }
    auto key = [](const Row& r) {
        return std::make_tuple(r.path.length < 0 || !r.chain.reached, r.chain.ticks, r.chain.lost, -r.chain.speed);
    };
    std::stable_sort(rows.begin(), rows.end(), [&](const Row& a, const Row& b) { return key(a) < key(b); });
    const std::size_t top = args.count("--top") ? std::stoul(args["--top"]) : rows.size();
    std::cout << std::fixed << std::setprecision(3);
    for (std::size_t i = 0; i < std::min(top, rows.size()); ++i) {
        const Row& r = rows[i];
        std::cout << r.label;
        if (r.path.length < 0) {
            std::cout << "\tno path\n";
            continue;
        }
        const ChainEstimate& c = r.chain;
        if (!c.reached) std::cout << "\tnot reached";
        else
            std::cout << "\tticks " << c.ticks << " jumps " << c.jumps << " (hops " << c.hops << ", boosts " << c.boosts
                      << ") run " << c.run_ticks << " lost " << c.lost << " (worst score " << c.score_min << ") speed "
                      << c.speed;
        std::cout << "\tlength " << r.path.length << "\tguide points";
        for (int i : r.path.bends) std::cout << " (" << r.path.points[i].x << ", " << r.path.points[i].z << ")";
        std::cout << '\n';
    }
    return 0;
}
