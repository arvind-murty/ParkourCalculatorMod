// guide_points --input CASE --from BLOCK --to BLOCK [--max-nodes 10] [--route B1,B2,...]: lists the routes between two
// blocks in the automatic-anchor graph with their taut path length and guide points (guide_points.hpp); with --route, only
// that route, one block per step (blocks the solver merges into one face can be listed separately).
#include <fstream>
#include <iomanip>
#include <iostream>
#include <map>
#include <sstream>

#include "guide_points.hpp"
#include "pkc/canonical.hpp"
#include "value_ops.hpp"

using namespace learned_search;

int main(int argc, char** argv) {
    std::map<std::string, std::string> args;
    for (int i = 1; i + 1 < argc; i += 2) args[argv[i]] = argv[i + 1];
    if (!args.count("--input") || !args.count("--from") || !args.count("--to")) {
        std::cerr << "usage: guide_points --input CASE --from BLOCK --to BLOCK [--max-nodes 10] [--route B1,B2,...]\n";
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
    std::cout << std::fixed << std::setprecision(3);
    for (const auto& route : routes) {
        GuidePath path = guide_path(request, route);
        for (std::size_t k = 0; k < route.size(); ++k) {
            std::string label;
            for (const auto& b : route[k]) label += (label.empty() ? "" : "+") + b;
            std::cout << (k ? " " : "") << label;
        }
        if (path.length < 0) {
            std::cout << "\tno path\n";
            continue;
        }
        std::cout << "\tlength " << path.length << "\tguide points";
        for (int i : path.bends) std::cout << " (" << path.points[i].x << ", " << path.points[i].z << ")";
        std::cout << '\n';
    }
    return 0;
}
