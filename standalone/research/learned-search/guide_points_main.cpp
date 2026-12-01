// Legacy: not in the current learned-search flow; frozen, do not modify (README "Legacy").
// guide_points --input CASE --from BLOCK --to BLOCK [--max-nodes 10] [--route B1,B2,...] [--speed V] [--top N]: lists
// the routes between two blocks in the automatic-anchor graph, ranked by their natural-jump chain from launch speed V
// (default flat momentum), with taut path length and guide points (guide_points.hpp). With --route, only that route,
// one block per step (blocks the solver merges into one face can be listed separately).
// With --rank B1,B2,... (a block sequence from --from to --to, mapped to graph nodes) it prints one JSON line instead:
// that route's rank among the enumerated routes (1 + the number ranked strictly better; null when it is not among
// them), the route count, how many are reached, the route's chain (with its landings: step, x, z, tick, run ticks
// before, the landing tick's move) and largest turn, and the best route. --start-at X,Z and --start-velocity VX,VZ
// start every chain at that point and velocity.
#include <algorithm>
#include <cmath>
#include <cstdio>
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
                     " [--speed V] [--top N] [--rank B1,B2,...] [--start-at X,Z] [--start-velocity VX,VZ]\n";
        return 2;
    }
    std::ifstream in(args["--input"]);
    std::stringstream text;
    text << in.rdbuf();
    const pkc::Value request = pkc::at(pkc::fields(pkc::loads(text.str())), "request");
    const AnchorPlan plan = plan_anchors(request);
    std::vector<std::vector<std::vector<std::string>>> routes;
    std::vector<int> target;
    std::size_t index = 0;  // the target's position in routes
    bool enumerated = false;
    if (args.count("--rank")) {
        std::stringstream names(args["--rank"]);
        for (std::string name; std::getline(names, name, ',');) {
            const int node = node_of_block(plan, name);
            if (target.empty() || target.back() != node) target.push_back(node);
        }
        // Enough detours to compare against without the enumeration exploding.
        const int from = node_of_block(plan, args["--from"]), to = node_of_block(plan, args["--to"]);
        std::vector<std::vector<int>> found;
        for (int max_nodes = static_cast<int>(target.size()) + 3; max_nodes >= 2; --max_nodes) {
            found = routes_between(plan, from, to, max_nodes);
            if (found.size() <= 2000) break;
        }
        const auto at = std::find(found.begin(), found.end(), target);
        enumerated = at != found.end();
        index = at - found.begin();
        if (!enumerated) found.push_back(target);
        for (const auto& route : found) routes.push_back(steps_of(plan, route));
    } else if (args.count("--route")) {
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
    double speed = args.count("--speed") ? std::stod(args["--speed"]) : limit_speed(12);
    auto pair = [&](const std::string& flag) {
        Point p{0, 0};
        std::sscanf(args[flag].c_str(), "%lf,%lf", &p.x, &p.z);
        return p;
    };
    std::optional<Point> at, heading;
    if (args.count("--start-at")) at = pair("--start-at");
    if (args.count("--start-velocity")) {
        const Point v = pair("--start-velocity");
        speed = std::hypot(v.x, v.z);
        if (speed > 1e-9) heading = Point{v.x / speed, v.z / speed};
    }
    for (const auto& route : routes) {
        Row row{"", guide_path(request, route), {}};
        for (std::size_t k = 0; k < route.size(); ++k) {
            std::string label;
            for (const auto& b : route[k]) label += (label.empty() ? "" : "+") + b;
            row.label += (k ? " " : "") + label;
        }
        if (row.path.length >= 0) row.chain = natural_chain(row.path, speed, at, heading);
        rows.push_back(row);
    }
    auto key = [](const Row& r) {
        return std::make_tuple(r.path.length < 0 || !r.chain.reached, r.chain.ticks, r.chain.lost, -r.chain.speed);
    };
    if (!target.empty()) {
        const std::size_t count = enumerated ? rows.size() : rows.size() - 1;
        int better = 0, reached = 0;
        std::size_t best = 0;
        for (std::size_t i = 0; i < count; ++i) {
            better += key(rows[i]) < key(rows[index]);
            reached += rows[i].path.length >= 0 && rows[i].chain.reached;
            if (key(rows[i]) < key(rows[best])) best = i;
        }
        double turn = 0;
        const auto& pts = rows[index].path.points;
        for (std::size_t i = 1; i + 1 < pts.size(); ++i) {
            const double ax = pts[i].x - pts[i - 1].x, az = pts[i].z - pts[i - 1].z;
            const double bx = pts[i + 1].x - pts[i].x, bz = pts[i + 1].z - pts[i].z;
            const double na = std::hypot(ax, az), nb = std::hypot(bx, bz);
            if (na > 1e-9 && nb > 1e-9)
                turn = std::max(turn, std::acos(std::clamp((ax * bx + az * bz) / (na * nb), -1.0, 1.0)) * 180 / M_PI);
        }
        const Row& r = rows[index];
        const ChainEstimate& c = r.chain;
        std::cout << std::setprecision(4) << "{\"rank\": ";
        if (enumerated) std::cout << better + 1;
        else std::cout << "null";
        std::cout << ", \"count\": " << count << ", \"reached\": " << reached << ", \"route\": \"" << r.label
                  << "\", \"path\": " << (r.path.length >= 0 ? "true" : "false") << ", \"chainReached\": "
                  << (c.reached ? "true" : "false") << ", \"ticks\": " << c.ticks << ", \"jumps\": " << c.jumps
                  << ", \"runTicks\": " << c.run_ticks << ", \"lost\": " << c.lost << ", \"scoreMin\": " << c.score_min
                  << ", \"speed\": " << c.speed << ", \"maxTurn\": " << turn << ", \"best\": \"" << rows[best].label
                  << "\", \"bestTicks\": " << rows[best].chain.ticks << ", \"bestReached\": "
                  << (rows[best].chain.reached ? "true" : "false") << ", \"landings\": [";
        for (std::size_t i = 0; i < c.landings.size(); ++i)
            std::cout << (i ? ", " : "") << "[" << c.landings[i].step << ", " << c.landings[i].x << ", " << c.landings[i].z
                      << ", " << c.landings[i].tick << ", " << c.landings[i].runs << ", " << c.landings[i].vx << ", "
                      << c.landings[i].vz << "]";
        std::cout << "]}\n";
        return 0;
    }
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
