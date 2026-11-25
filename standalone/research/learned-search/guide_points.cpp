#include "guide_points.hpp"

#include <algorithm>
#include <cmath>
#include <functional>
#include <limits>
#include <map>
#include <queue>

#include "value_ops.hpp"

namespace learned_search {

namespace {

constexpr double kPlayerHeight = 1.8, kJumpPeak = 1.25;
constexpr double kInside = 1e-7;

struct Rect {
    double x0, z0, x1, z1;
};

struct Box {
    std::string block;
    double x0, y0, z0, x1, y1, z1;
};

double number(const pkc::Value& value) {
    double out = 0;
    if (!pkc::numeric(value, out)) pkc::fail("expected a number");
    return out;
}

// Landing areas and obstacles are block outlines, as the user picks guide points: edges and corners of blocks.
Rect outline(const Box& b) { return {b.x0, b.z0, b.x1, b.z1}; }

// Liang-Barsky: the parameter interval of segment p + t (q - p), t in [0, 1], inside `r` (closed), or none.
bool clip(const Point& p, const Point& q, const Rect& r, double& enter, double& exit) {
    double dx = q.x - p.x, dz = q.z - p.z;
    enter = 0, exit = 1;
    auto side = [&](double num, double den) {
        if (den == 0) return num >= 0;
        double t = num / den;
        if (den > 0) exit = std::min(exit, t);
        else enter = std::max(enter, t);
        return true;
    };
    return side(p.x - r.x0, -dx) && side(r.x1 - p.x, dx) && side(p.z - r.z0, -dz) && side(r.z1 - p.z, dz) &&
           enter <= exit;
}

bool crosses_interior(const Point& p, const Point& q, const Rect& r) {
    double enter, exit;
    Rect shrunk{r.x0 + kInside, r.z0 + kInside, r.x1 - kInside, r.z1 - kInside};
    if (shrunk.x0 >= shrunk.x1 || shrunk.z0 >= shrunk.z1) return false;
    return clip(p, q, shrunk, enter, exit) && exit - enter > 1e-12;
}

bool contains(const Rect& r, const Point& p) { return p.x >= r.x0 && p.x <= r.x1 && p.z >= r.z0 && p.z <= r.z1; }

}  // namespace

int node_of_block(const AnchorPlan& plan, const std::string& block) {
    for (std::size_t k = 0; k < plan.nodes.size(); ++k)
        for (const auto& b : plan.nodes[k].blocks)
            if (b == block) return static_cast<int>(k);
    pkc::fail("no node holds block " + block);
}

std::vector<std::vector<int>> routes_between(const AnchorPlan& plan, int from, int to, int max_nodes) {
    std::vector<std::vector<int>> next(plan.nodes.size()), out;
    for (const auto& e : plan.edges) next[e.from].push_back(e.to);
    std::vector<int> path{from};
    std::vector<bool> used(plan.nodes.size(), false);
    used[from] = true;
    std::function<void()> walk = [&] {
        if (path.back() == to) {
            out.push_back(path);
            return;
        }
        if (static_cast<int>(path.size()) >= max_nodes) return;
        for (int n : next[path.back()]) {
            if (used[n]) continue;
            used[n] = true, path.push_back(n);
            walk();
            used[n] = false, path.pop_back();
        }
    };
    walk();
    return out;
}

std::vector<std::vector<std::string>> steps_of(const AnchorPlan& plan, const std::vector<int>& route) {
    std::vector<std::vector<std::string>> steps;
    for (int node : route) steps.push_back(plan.nodes[node].blocks);
    return steps;
}

GuidePath guide_path(const pkc::Value& request, const std::vector<std::vector<std::string>>& steps) {
    std::vector<Box> boxes;
    std::map<std::string, double> top;
    for (const auto& block : pkc::items(pkc::at(pkc::fields(request), "blocks"))) {
        const std::string& id = pkc::as_text(pkc::at(pkc::fields(block), "id"));
        for (const auto& box : pkc::items(pkc::at(pkc::fields(block), "boxes"))) {
            const pkc::Array& v = pkc::items(box);
            boxes.push_back({id, number(v[0]), number(v[1]), number(v[2]), number(v[3]), number(v[4]), number(v[5])});
            top[id] = std::max(top.count(id) ? top[id] : -1e300, boxes.back().y1);
        }
    }
    const std::size_t n = steps.size();
    auto in_step = [&](const Box& b, std::size_t k) {
        return std::find(steps[k].begin(), steps[k].end(), b.block) != steps[k].end();
    };
    std::vector<double> height(n, -1e300);
    for (std::size_t k = 0; k < n; ++k)
        for (const auto& name : steps[k]) height[k] = std::max(height[k], top.at(name));
    // Landing areas: each block's top face.
    std::vector<std::vector<Rect>> regions(n);
    for (std::size_t k = 0; k < n; ++k)
        for (const auto& b : boxes)
            if (in_step(b, k) && b.y1 == top.at(b.block)) regions[k].push_back(outline(b));
    // Transition j moves from step j - 1 to step j.
    std::vector<std::vector<Rect>> blockers(n);
    for (std::size_t j = 1; j < n; ++j) {
        double low = std::min(height[j - 1], height[j]), high = std::max(height[j - 1], height[j]);
        for (const auto& b : boxes)
            if (!in_step(b, j - 1) && !in_step(b, j) && b.y0 < low + kPlayerHeight && b.y1 > high + kJumpPeak)
                blockers[j].push_back(outline(b));
    }

    std::vector<Point> points;
    auto corners = [&](const Rect& r) {
        points.push_back({r.x0, r.z0}), points.push_back({r.x0, r.z1});
        points.push_back({r.x1, r.z0}), points.push_back({r.x1, r.z1});
    };
    for (std::size_t j = 1; j < n; ++j)
        for (const auto& r : blockers[j]) corners(r);
    for (const auto& rs : regions)
        for (const auto& r : rs) corners(r);
    for (const auto& r : regions[0]) points.push_back({(r.x0 + r.x1) / 2, (r.z0 + r.z1) / 2});

    // Regions entered in order along p -> q from state k (k regions visited so far); returns the new count and, when
    // the last region is entered, the parameter where it is.
    auto advance = [&](const Point& p, const Point& q, std::size_t k, double& last_enter) {
        double t = 0;
        while (k < n) {
            bool hit = false;
            double best = 2;
            for (const auto& r : regions[k]) {
                double enter, exit;
                if (clip(p, q, r, enter, exit) && exit >= t) hit = true, best = std::min(best, std::max(enter, t));
            }
            if (!hit) break;
            t = best, ++k;
            if (k == n) last_enter = t;
        }
        return k;
    };
    auto visible = [&](const Point& p, const Point& q, std::size_t from, std::size_t to) {
        for (std::size_t j = std::max<std::size_t>(from, 1); j <= std::min(to, n - 1); ++j)
            for (const auto& r : blockers[j])
                if (crosses_interior(p, q, r)) return false;
        return true;
    };

    const double inf = std::numeric_limits<double>::infinity();
    const std::size_t m = points.size();
    std::vector<double> dist(m * (n + 1), inf);
    std::vector<long> prev(m * (n + 1), -1);
    using Item = std::pair<double, std::size_t>;
    std::priority_queue<Item, std::vector<Item>, std::greater<Item>> queue;
    for (std::size_t i = 0; i < m; ++i)
        for (const auto& r : regions[0])
            if (contains(r, points[i]) && dist[i * (n + 1) + 1] > 0) {
                dist[i * (n + 1) + 1] = 0;
                queue.push({0, i * (n + 1) + 1});
            }
    GuidePath best;
    double best_length = inf;
    long best_state = -1;
    Point best_end{0, 0};
    while (!queue.empty()) {
        auto [d, state] = queue.top();
        queue.pop();
        if (d > dist[state] || d >= best_length) continue;
        std::size_t i = state / (n + 1), k = state % (n + 1);
        for (std::size_t j = 0; j < m; ++j) {
            if (j == i) continue;
            const Point &p = points[i], &q = points[j];
            double last_enter = 1;
            std::size_t kk = advance(p, q, k, last_enter);
            double length = std::hypot(q.x - p.x, q.z - p.z);
            if (kk == n) {
                Point end{p.x + last_enter * (q.x - p.x), p.z + last_enter * (q.z - p.z)};
                if (!visible(p, end, k, n - 1)) continue;
                double total = d + last_enter * length;
                if (total < best_length) best_length = total, best_state = static_cast<long>(state), best_end = end;
                continue;
            }
            if (!visible(p, q, k, kk)) continue;
            std::size_t s = j * (n + 1) + kk;
            if (d + length < dist[s]) dist[s] = d + length, prev[s] = static_cast<long>(state), queue.push({dist[s], s});
        }
    }
    if (best_state < 0) return best;
    std::vector<Point> reversed{best_end};
    for (long s = best_state; s >= 0; s = prev[s]) reversed.push_back(points[static_cast<std::size_t>(s) / (n + 1)]);
    best.points.assign(reversed.rbegin(), reversed.rend());
    best.length = best_length;
    for (std::size_t i = 1; i + 1 < best.points.size(); ++i) {
        const Point &a = best.points[i - 1], &b = best.points[i], &c = best.points[i + 1];
        double cross = (b.x - a.x) * (c.z - b.z) - (b.z - a.z) * (c.x - b.x);
        if (std::abs(cross) > 1e-9) best.bends.push_back(static_cast<int>(i));
    }
    return best;
}

}  // namespace learned_search
