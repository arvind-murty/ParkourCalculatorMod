#include "auto_anchors.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <numeric>

#include "value_ops.hpp"

namespace learned_search {

namespace {

// Longest jump per tier with flat momentum, 45 strafe and an optimal half angle, indexed by airtime 7..17 ticks
// (tier = 12 - airtime), docs/reference/mcpk/05-status-effects-tiers-jumps.md:206-218.
constexpr std::array<double, 11> kLongest{2.6861854, 3.0210507, 3.3517794, 3.6787438, 4.0022827, 4.3227043,
                                          4.6402892, 4.9552927, 5.2679471, 5.5784640, 5.8870355};
// Past the table, each extra airtime tick adds at most this much: the 45 strafe sprint air speed limit is
// 0.026 / 0.98 / 0.09 = 0.295 m/t, and after 17 ticks little launch speed above it is left.
constexpr double kExtraTickReach = .4;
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

double max_jump_distance(double dy, double margin) {
    int ticks = airtime(dy - kBoundaryShift);
    if (ticks < 7) return -1;
    double longest = ticks <= 17 ? kLongest[ticks - 7] : kLongest.back() + (ticks - 17) * kExtraTickReach;
    return longest + margin;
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
    for (std::size_t b = 0; b < blocks.size(); ++b)
        for (const auto& box : pkc::items(pkc::at(pkc::fields(blocks[b]), "boxes"))) {
            const pkc::Array& v = pkc::items(box);
            faces.push_back({static_cast<int>(b), number(v[0]), number(v[2]), number(v[3]), number(v[5]), number(v[4])});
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

    std::size_t n = plan.nodes.size();
    std::vector<std::vector<int>> preds(n);
    for (std::size_t i = 0; i < n; ++i)
        for (std::size_t j = 0; j < n; ++j) {
            if (i == j) continue;
            double best = -1, bound = -1;
            for (const auto& a : faces)
                for (const auto& b : faces) {
                    if (a.node != static_cast<int>(i) || b.node != static_cast<int>(j)) continue;
                    double reach = max_jump_distance(b.top - a.top, margin);
                    double dx = std::max(0., axis_gap(a.x0, a.x1, b.x0, b.x1) - 2 * kHalfWidth);
                    double dz = std::max(0., axis_gap(a.z0, a.z1, b.z0, b.z1) - 2 * kHalfWidth);
                    double distance = std::hypot(dx, dz);
                    if (reach >= 0 && distance <= reach && (best < 0 || distance < best)) best = distance, bound = reach;
                }
            if (best >= 0) {
                plan.edges.push_back({static_cast<int>(i), static_cast<int>(j), best, bound});
                preds[j].push_back(static_cast<int>(i));
            }
        }

    auto node_named = [&](const char* key) {
        const std::string& id = pkc::as_text(pkc::at(r, key));
        for (std::size_t b = 0; b < blocks.size(); ++b)
            if (pkc::as_text(pkc::at(pkc::fields(blocks[b]), "id")) == id) return node_of[b];
        pkc::fail(std::string("unknown ") + key);
    };
    int start = node_named("startBlock"), goal = node_named("goalBlock");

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
    pkc::Array edges, dominators;
    for (const auto& e : plan.edges)
        edges.push_back(pkc::object({{"from", label(e.from)}, {"to", label(e.to)},
                                     {"distance", pkc::real(e.distance)}, {"bound", pkc::real(e.bound)}}));
    for (int k : plan.dominators) dominators.push_back(label(k));
    return pkc::object({{"anchors", names(plan.anchors)},
                        {"skippedMergedFaces", names(plan.skipped)},
                        {"dominators", pkc::array(std::move(dominators))},
                        {"edges", pkc::array(std::move(edges))}});
}

}  // namespace learned_search
