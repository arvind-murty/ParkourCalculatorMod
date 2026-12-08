// auto_anchors --input CASE --output CASE [--plan PLAN.json] [--margin M]: replaces a case's anchors with the guaranteed
// landings (auto_anchors.hpp) and optionally writes the jump graph and dominators behind them.
#include <fstream>
#include <iostream>
#include <map>
#include <sstream>

#include "auto_anchors.hpp"
#include "pkc/canonical.hpp"
#include "value_ops.hpp"

int main(int argc, char** argv) {
    std::map<std::string, std::string> args;
    for (int i = 1; i + 1 < argc; i += 2) args[argv[i]] = argv[i + 1];
    if (!args.count("--input") || !args.count("--output")) {
        std::cerr << "usage: auto_anchors --input CASE --output CASE [--plan PLAN.json] [--margin M]\n";
        return 2;
    }
    std::ifstream in(args["--input"]);
    std::stringstream text;
    text << in.rdbuf();
    pkc::Value case_value = pkc::loads(text.str());
    learned_search::AnchorPlan plan = learned_search::plan_anchors(pkc::at(pkc::fields(case_value), "request"),
        args.count("--margin") ? std::stod(args["--margin"]) : learned_search::kReachMargin);
    std::ofstream(args["--output"]) << pkc::dumps(learned_search::with_anchors(case_value, plan.anchors), false, false)
                                    << '\n';
    if (args.count("--plan"))
        std::ofstream(args["--plan"]) << pkc::dumps(learned_search::plan_value(plan), false, false) << '\n';
    for (std::size_t i = 0; i < plan.anchors.size(); ++i) std::cout << (i ? " " : "") << plan.anchors[i];
    std::cout << '\n';
    return 0;
}
