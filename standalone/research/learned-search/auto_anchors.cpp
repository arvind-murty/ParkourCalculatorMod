#include "auto_anchors.hpp"

#include <algorithm>
#include <cmath>
#include <numeric>

#include "value_ops.hpp"

namespace learned_search {

namespace {

constexpr double kJumpBonus = .3274, kMultiplier = 1.3;
// The air speed limit 0.02 M / 0.09, which every speed decays toward in flight.
constexpr double kAirLimit = .02 * kMultiplier / .09;
// The formulas hold up to 17 ticks of air; past that each extra tick adds at most this much (the air limit plus
// a little launch speed above it).
constexpr double kExtraTickReach = .4;
constexpr double kPlayerHeight = 1.8, kJumpRise = .42, kStepHeight = .6;
// Heights are compared slightly lower, so a landing on a tier boundary takes the longer tier.
constexpr double kBoundaryShift = .01;
constexpr double kHalfWidth = .3;
// The solver joins two tops at one height when their player-space rectangles (each side widened by the player's
// float half width, f32(0.6) / 2) are less than MIN_FREE_WIDTH apart (spatial/surfaces.py `_adjacent`).
constexpr double kPlayerHalfWidth = 0.30000001192092896;
constexpr double kMinFreeWidth = .012;

struct Face {
    int node;
    double x0, z0, x1, z1, top;
};

struct Box {
    double x0, y0, z0, x1, y1, z1;
};

double number(const pkc::Value& value) {
    double out = 0;
    if (!pkc::numeric(value, out)) pkc::fail("expected a number");
    return out;
}

double axis_gap(double a0, double a1, double b0, double b1) { return std::max({0., b0 - a1, a0 - b1}); }

}  // namespace

int airtime(double dy) {
    double y = 0, vy = .42;
    for (int tick = 1; tick < 1000; ++tick) {
        double next = y + vy;
        if (vy < 0) {
            if (y < dy) return 0;
            if (next <= dy) return tick;
        }
        y = next;
        vy = (vy - .08) * .98;
    }
    return 0;
}

double limit_speed(int period) {
    const double keep = .6 * std::pow(.91, period);
    return (.6 * std::pow(.91, period - 1) * kJumpBonus + .02 * kMultiplier * (1 - std::pow(.91, period - 1)) / .09) /
           (1 - keep);
}

double landing_speed(double speed, int ticks) {
    return kAirLimit + .6 * std::pow(.91, ticks) * (speed + kJumpBonus / .91 - kAirLimit / (.6 * .91));
}

double jump_distance(double speed, int ticks) {
    return 1.91 * speed + kJumpBonus + kAirLimit * (ticks - 2) +
           (.6 * .91 * .91 / .09) * (1 - std::pow(.91, ticks - 2)) * (speed + kJumpBonus / .91 - kAirLimit / (.6 * .91));
}

int hop_period(double headroom) {
    const double room = headroom - kPlayerHeight;
    double y = 0, vy = kJumpRise;
    for (int tick = 1; tick < 1000; ++tick) {
        double next = y + vy;
        if (vy < 0 && next <= 0) return std::min(tick, 12);
        if (next > room) next = room, vy = 0;
        y = next;
        vy = (vy - .08) * .98;
    }
    return 12;
}

double max_jump_distance(double dy, double speed, double margin) {
    int ticks = airtime(dy - kBoundaryShift);
    if (ticks < 7) return -1;
    double reach = ticks <= 17 ? jump_distance(speed, ticks) : jump_distance(speed, 17) + (ticks - 17) * kExtraTickReach;
    return reach + margin;
}

AnchorPlan plan_anchors(const pkc::Value& request, double margin) {
    const pkc::Object& r = pkc::fields(request);
    const pkc::Array& blocks = pkc::items(pkc::at(r, "blocks"));
    AnchorPlan plan;
    std::vector<Face> faces;
    std::vector<int> parent(blocks.size());
    std::iota(parent.begin(), parent.end(), 0);
    auto find = [&](int i) {
        while (parent[i] != i) i = parent[i] = parent[parent[i]];
        return i;
    };
    std::vector<Box> boxes;
    for (std::size_t b = 0; b < blocks.size(); ++b)
        for (const auto& box : pkc::items(pkc::at(pkc::fields(blocks[b]), "boxes"))) {
            const pkc::Array& v = pkc::items(box);
            faces.push_back({static_cast<int>(b), number(v[0]), number(v[2]), number(v[3]), number(v[5]), number(v[4])});
            boxes.push_back({number(v[0]), number(v[1]), number(v[2]), number(v[3]), number(v[4]), number(v[5])});
        }
    for (const auto& a : faces)
        for (const auto& b : faces)
            if (a.node != b.node && a.top == b.top && axis_gap(a.x0, a.x1, b.x0, b.x1) - 2 * kPlayerHalfWidth < kMinFreeWidth &&
                axis_gap(a.z0, a.z1, b.z0, b.z1) - 2 * kPlayerHalfWidth < kMinFreeWidth)
                parent[find(a.node)] = find(b.node);

    std::vector<int> node_of(blocks.size(), -1);
    for (std::size_t b = 0; b < blocks.size(); ++b) {
        int root = find(static_cast<int>(b));
        if (node_of[root] < 0) {
            node_of[root] = static_cast<int>(plan.nodes.size());
            plan.nodes.push_back({{}, -1e300});
        }
        node_of[b] = node_of[root];
        plan.nodes[node_of[b]].blocks.push_back(pkc::as_text(pkc::at(pkc::fields(blocks[b]), "id")));
    }
    for (auto& f : faces) {
        f.node = node_of[f.node];
        plan.nodes[f.node].top = std::max(plan.nodes[f.node].top, f.top);
    }

    auto node_named = [&](const char* key) {
        const std::string& id = pkc::as_text(pkc::at(r, key));
        for (std::size_t b = 0; b < blocks.size(); ++b)
            if (pkc::as_text(pkc::at(pkc::fields(blocks[b]), "id")) == id) return node_of[b];
        pkc::fail(std::string("unknown ") + key);
    };
    int start = node_named("startBlock"), goal = node_named("goalBlock");

    // A ceiling over a top (its bottom at least the player's height above it, overlapping the top widened by the
    // player's half width) shortens the hops there; one less than a jump rise above standing height allows a grind,
    // a 2-tick hop.
    auto overlaps = [](double a0, double a1, double b0, double b1) { return std::max(b0 - a1, a0 - b1) < kHalfWidth; };
    for (const auto& f : faces)
        for (const auto& c : boxes) {
            double headroom = c.y0 - f.top;
            if (headroom < kPlayerHeight || !overlaps(f.x0, f.x1, c.x0, c.x1) || !overlaps(f.z0, f.z1, c.z0, c.z1)) continue;
            int& period = plan.nodes[f.node].period;
            period = std::min(period, headroom < kPlayerHeight + kJumpRise ? 2 : hop_period(headroom));
        }
    for (auto& node : plan.nodes) node.speed = limit_speed(node.period);
    if (const pkc::Value* initial = pkc::get(r, "initial")) {
        const pkc::Array& v0 = pkc::items(pkc::at(pkc::fields(*initial), "velocity"));
        plan.nodes[start].speed = std::max(plan.nodes[start].speed, std::hypot(number(v0[0]), number(v0[2])));
    }

    // Edges and speeds grow together until neither changes: a node's speed bound is its own hop limit or the speed a
    // jump carries in, and a faster launch reaches further. The carried speed takes the shortest airtime the jump
    // could have (a hop cut short by a ceiling over its launch, or a 2-tick slab or stair boost onto a top up to a step
    // above), since a shorter flight keeps more of the jump's boost.
    std::size_t n = plan.nodes.size();
    std::vector<std::vector<int>> preds(n);
    for (bool grew = true; grew;) {
        grew = false;
        plan.edges.clear();
        for (auto& p : preds) p.clear();
        std::vector<double> speed(n);
        for (std::size_t k = 0; k < n; ++k) speed[k] = plan.nodes[k].speed;
        for (std::size_t i = 0; i < n; ++i)
            for (std::size_t j = 0; j < n; ++j) {
                if (i == j) continue;
                double best = -1, bound = -1;
                int fewest = 0;
                for (const auto& a : faces)
                    for (const auto& b : faces) {
                        if (a.node != static_cast<int>(i) || b.node != static_cast<int>(j)) continue;
                        double dy = b.top - a.top;
                        double reach = max_jump_distance(dy, plan.nodes[i].speed, margin);
                        double dx = std::max(0., axis_gap(a.x0, a.x1, b.x0, b.x1) - 2 * kHalfWidth);
                        double dz = std::max(0., axis_gap(a.z0, a.z1, b.z0, b.z1) - 2 * kHalfWidth);
                        double distance = std::hypot(dx, dz);
                        if (reach < 0 || distance > reach) continue;
                        if (best < 0 || distance < best) best = distance, bound = reach;
                        int ticks = airtime(dy - kBoundaryShift);
                        if (plan.nodes[i].period < 12) ticks = std::min(ticks, plan.nodes[i].period);
                        if (dy > 0 && dy <= kStepHeight) ticks = std::min(ticks, 2);
                        speed[j] = std::max(speed[j], landing_speed(plan.nodes[i].speed, ticks));
                        fewest = fewest ? std::min(fewest, ticks) : ticks;
                    }
                if (best >= 0) {
                    plan.edges.push_back({static_cast<int>(i), static_cast<int>(j), best, bound, fewest});
                    preds[j].push_back(static_cast<int>(i));
                }
            }
        for (std::size_t k = 0; k < n; ++k)
            if (speed[k] > plan.nodes[k].speed + 1e-12) plan.nodes[k].speed = speed[k], grew = true;
    }

    // Iterative dominator sets over the nodes reachable from the start.
    std::vector<bool> reached(n, false);
    std::vector<int> stack{start};
    reached[start] = true;
    while (!stack.empty()) {
        int v = stack.back();
        stack.pop_back();
        for (const auto& e : plan.edges)
            if (e.from == v && !reached[e.to]) reached[e.to] = true, stack.push_back(e.to);
    }
    if (!reached[goal]) pkc::fail("the goal is out of reach of every jump from the start");
    std::vector<std::vector<bool>> dom(n, std::vector<bool>(n, true));
    dom[start].assign(n, false);
    dom[start][start] = true;
    for (bool changed = true; changed;) {
        changed = false;
        for (std::size_t v = 0; v < n; ++v) {
            if (static_cast<int>(v) == start || !reached[v]) continue;
            std::vector<bool> next(n, true);
            for (int p : preds[v])
                if (reached[p])
                    for (std::size_t k = 0; k < n; ++k) next[k] = next[k] && dom[p][k];
            next[v] = true;
            if (next != dom[v]) dom[v] = next, changed = true;
        }
    }
    for (std::size_t k = 0; k < n; ++k)
        if (dom[goal][k] && static_cast<int>(k) != start && static_cast<int>(k) != goal)
            plan.dominators.push_back(static_cast<int>(k));
    auto depth = [&](int k) { return std::count(dom[k].begin(), dom[k].end(), true); };
    std::sort(plan.dominators.begin(), plan.dominators.end(), [&](int a, int b) { return depth(a) < depth(b); });
    for (int k : plan.dominators) {
        const auto& names = plan.nodes[k].blocks;
        if (names.size() == 1) {
            plan.anchors.push_back(names[0]);
        } else {
            std::string joined;
            for (const auto& name : names) joined += (joined.empty() ? "" : "+") + name;
            plan.skipped.push_back(joined);
        }
    }
    return plan;
}

pkc::Value with_anchors(const pkc::Value& case_value, const std::vector<std::string>& anchors) {
    pkc::Array names;
    for (const auto& a : anchors) names.push_back(pkc::text(a));
    pkc::Object root = pkc::fields(case_value);
    pkc::Object search = pkc::fields(pkc::at(root, "anchorSearch"));
    return pkc::object(pkc::with(std::move(root), "anchorSearch",
                                 pkc::object(pkc::with(std::move(search), "anchors", pkc::array(std::move(names))))));
}

pkc::Value plan_value(const AnchorPlan& plan) {
    auto names = [](const std::vector<std::string>& values) {
        pkc::Array out;
        for (const auto& v : values) out.push_back(pkc::text(v));
        return pkc::array(std::move(out));
    };
    auto label = [&](int k) {
        std::string joined;
        for (const auto& name : plan.nodes[k].blocks) joined += (joined.empty() ? "" : "+") + name;
        return pkc::text(joined);
    };
    pkc::Array nodes, edges, dominators;
    for (std::size_t k = 0; k < plan.nodes.size(); ++k)
        nodes.push_back(pkc::object({{"node", label(static_cast<int>(k))},
                                     {"period", pkc::integer_value(plan.nodes[k].period)},
                                     {"speed", pkc::real(plan.nodes[k].speed)}}));
    for (const auto& e : plan.edges)
        edges.push_back(pkc::object({{"from", label(e.from)}, {"to", label(e.to)},
                                     {"distance", pkc::real(e.distance)}, {"bound", pkc::real(e.bound)},
                                     {"ticks", pkc::integer_value(e.ticks)}}));
    for (int k : plan.dominators) dominators.push_back(label(k));
    return pkc::object({{"anchors", names(plan.anchors)},
                        {"skippedMergedFaces", names(plan.skipped)},
                        {"dominators", pkc::array(std::move(dominators))},
                        {"nodes", pkc::array(std::move(nodes))},
                        {"edges", pkc::array(std::move(edges))}});
}

}  // namespace learned_search
