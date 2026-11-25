#include "guide_points.hpp"

#include <algorithm>
#include <cmath>
#include <functional>
#include <limits>
#include <map>
#include <queue>
#include <tuple>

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
    best.heights = height;
    best.blockers.assign(n, {});
    for (std::size_t j = 1; j < n; ++j)
        for (const auto& r : blockers[j]) best.blockers[j].push_back({r.x0, r.z0, r.x1, r.z1});
    best.flight_headroom.assign(n, 0);
    for (std::size_t j = 1; j < n; ++j) {
        Rect span{1e300, 1e300, -1e300, -1e300};
        for (std::size_t k : {j - 1, j})
            for (const auto& r : regions[k])
                span = {std::min(span.x0, r.x0), std::min(span.z0, r.z0), std::max(span.x1, r.x1), std::max(span.z1, r.z1)};
        for (const auto& b : boxes) {
            if (in_step(b, j - 1) || in_step(b, j)) continue;
            double headroom = b.y0 - height[j - 1];
            if (headroom < kPlayerHeight || headroom >= kPlayerHeight + kJumpPeak) continue;
            if (std::max(b.x0 - span.x1, span.x0 - b.x1) >= 0 || std::max(b.z0 - span.z1, span.z0 - b.z1) >= 0) continue;
            if (best.flight_headroom[j] == 0 || headroom < best.flight_headroom[j]) best.flight_headroom[j] = headroom;
        }
    }
    for (const auto& rs : regions) {
        best.areas.emplace_back();
        for (const auto& r : rs) best.areas.back().push_back({r.x0, r.z0, r.x1, r.z1});
    }
    for (std::size_t i = 1; i + 1 < best.points.size(); ++i) {
        const Point &a = best.points[i - 1], &b = best.points[i], &c = best.points[i + 1];
        double cross = (b.x - a.x) * (c.z - b.z) - (b.z - a.z) * (c.x - b.x);
        if (std::abs(cross) > 1e-9) best.bends.push_back(static_cast<int>(i));
    }
    return best;
}

namespace {

struct ChainState {
    int ticks = 0, jumps = 0, hops = 0, boosts = 0, runs = 0;
    double lost = 0, score_min = 1, speed = 0, dx = 0, dz = 1;
};

bool covers(const ChainState& a, const ChainState& b) {
    return a.ticks <= b.ticks && a.lost <= b.lost + 1e-12 && a.speed >= b.speed - 1e-12;
}

bool offer(std::vector<ChainState>& set, const ChainState& s) {
    constexpr std::size_t kKeep = 4;
    for (const auto& o : set)
        if (covers(o, s)) return false;
    set.erase(std::remove_if(set.begin(), set.end(), [&](const ChainState& o) { return covers(s, o); }), set.end());
    set.push_back(s);
    if (set.size() > kKeep) {
        std::sort(set.begin(), set.end(), [](const ChainState& a, const ChainState& b) {
            return std::make_tuple(a.ticks, a.lost, -a.speed) < std::make_tuple(b.ticks, b.lost, -b.speed);
        });
        set.resize(kKeep);
    }
    return true;
}

}  // namespace

ChainEstimate natural_chain(const GuidePath& path, const std::vector<int>& periods, double speed) {
    constexpr double kHalf = .3, kGrid = .125, kStepHeight = .6, kBoundaryShift = .01;
    constexpr double kGroundKeep = .6 * .91, kSprintAccel = .1274;
    constexpr int kMaxStepTicks = 24;
    ChainEstimate out;
    const std::size_t n = path.areas.size();
    if (n < 2 || path.points.size() < 2) return out;
    auto widen = [&](const Area& a) { return Area{a.x0 - kHalf, a.z0 - kHalf, a.x1 + kHalf, a.z1 + kHalf}; };
    auto blocked = [&](const Point& p, const Point& q, std::size_t j) {
        for (std::size_t k : {j, j + 1})
            if (k < n)
                for (const auto& b : path.blockers[k]) {
                    Area w = widen(b);
                    if (crosses_interior(p, q, Rect{w.x0, w.z0, w.x1, w.z1})) return true;
                }
        return false;
    };
    // Distance left along the route: through the guide path's vertices visible from q (outlines, as the path).
    std::vector<double> rest(path.points.size(), 0);
    for (std::size_t i = path.points.size() - 1; i-- > 0;)
        rest[i] = rest[i + 1] + std::hypot(path.points[i + 1].x - path.points[i].x, path.points[i + 1].z - path.points[i].z);
    auto dtg = [&](const Point& q) {
        double best = 1e300;
        for (std::size_t i = 0; i < path.points.size(); ++i) {
            const Point& v = path.points[i];
            bool clear = true;
            for (std::size_t k = 1; k < n && clear; ++k)
                for (const auto& b : path.blockers[k])
                    if (crosses_interior(q, v, Rect{b.x0, b.z0, b.x1, b.z1})) clear = false;
            if (clear) best = std::min(best, std::hypot(q.x - v.x, q.z - v.z) + rest[i]);
        }
        // A point that sees no vertex (inside an obstacle's shadow) measures to the nearest one regardless.
        if (best == 1e300)
            for (std::size_t i = 0; i < path.points.size(); ++i)
                best = std::min(best, std::hypot(q.x - path.points[i].x, q.z - path.points[i].z) + rest[i]);
        return best;
    };
    std::vector<std::vector<Point>> grid(n);
    std::vector<std::vector<double>> left(n);
    for (std::size_t k = 0; k < n; ++k) {
        for (const auto& a0 : path.areas[k]) {
            Area a = widen(a0);
            for (double x = a.x0; x <= a.x1 + 1e-9; x += kGrid)
                for (double z = a.z0; z <= a.z1 + 1e-9; z += kGrid) grid[k].push_back({x, z});
        }
        for (const auto& q : grid[k]) left[k].push_back(dtg(q));
    }
    // A jump of `ticks` from p at state s to q: the largest launch speed (at most s.speed) that lands q, or -1.
    auto launch = [&](const Point& p, const ChainState& s, const Point& q, int ticks) {
        const double r = jump_distance(0, ticks), c = jump_distance(1, ticks) - r;
        const double wx = q.x - p.x, wz = q.z - p.z, along = wx * s.dx + wz * s.dz, w2 = wx * wx + wz * wz;
        if (c <= 1e-12) return w2 <= r * r ? s.speed : -1.;
        double disc = along * along - (w2 - r * r);
        if (disc < 0) return -1.;
        double low = (along - std::sqrt(disc)) / c, high = (along + std::sqrt(disc)) / c;
        low = std::max(low, 0.), high = std::min(high, s.speed);
        return low <= high ? high : -1.;
    };
    auto land = [&](const ChainState& s, const Point& p, const Point& q, int ticks, double used, double gained) {
        ChainState next = s;
        // Progress is at most the distance moved; the visibility in DTG can make a single move gain more.
        const double moved = std::hypot(q.x - p.x, q.z - p.z);
        gained = std::max(-moved, std::min(moved, gained));
        const double natural = jump_distance(s.speed, ticks), score = natural > 0 ? gained / natural : 0;
        next.ticks += ticks, ++next.jumps, next.lost += natural - gained, next.score_min = std::min(next.score_min, score);
        next.speed = landing_speed(used, ticks);
        double l = std::hypot(q.x - p.x, q.z - p.z);
        if (l > 1e-9) next.dx = (q.x - p.x) / l, next.dz = (q.z - p.z) / l;
        return next;
    };

    std::vector<std::vector<ChainState>> states(grid[0].size());
    ChainState start;
    start.speed = speed;
    {
        double l = std::hypot(path.points[1].x - path.points[0].x, path.points[1].z - path.points[0].z);
        if (l > 1e-9) start.dx = (path.points[1].x - path.points[0].x) / l, start.dz = (path.points[1].z - path.points[0].z) / l;
    }
    for (auto& set : states) set.push_back(start);
    for (std::size_t k = 0; k + 1 < n; ++k) {
        const double dy = path.heights[k + 1] - path.heights[k];
        std::vector<int> kinds;
        if (dy > 0 && dy <= kStepHeight) kinds.push_back(2);
        int full = airtime(dy - kBoundaryShift);
        if (full > 0 && path.flight_headroom[k + 1] > 0) full = std::min(full, hop_period(path.flight_headroom[k + 1]));
        if (full > 0 && periods[k] < full) kinds.push_back(periods[k]);
        if (full > 0) kinds.push_back(full);
        // Moves on this top first (hops, run ticks), in tick order, so later jumps can reach further.
        using Item = std::pair<int, std::pair<std::size_t, std::size_t>>;
        std::priority_queue<Item, std::vector<Item>, std::greater<Item>> queue;
        for (std::size_t i = 0; i < states.size(); ++i)
            for (std::size_t s = 0; s < states[i].size(); ++s) queue.push({states[i][s].ticks, {i, s}});
        int first = std::numeric_limits<int>::max();
        for (const auto& set : states)
            for (const auto& s : set) first = std::min(first, s.ticks);
        while (!queue.empty()) {
            auto [ticks, at] = queue.top();
            queue.pop();
            auto [i, si] = at;
            if (si >= states[i].size() || states[i][si].ticks != ticks) continue;
            const ChainState s = states[i][si];
            if (s.ticks - first > kMaxStepTicks) continue;
            const Point p = grid[k][i];
            for (std::size_t j = 0; j < grid[k].size(); ++j) {
                if (j == i || left[k][j] >= left[k][i]) continue;  // moves on a top go forward along progress
                const Point& q = grid[k][j];
                double used = launch(p, s, q, periods[k]);
                if (used >= 0 && !blocked(p, q, k)) {
                    ChainState hop = land(s, p, q, periods[k], used, left[k][i] - left[k][j]);
                    ++hop.hops;
                    if (offer(states[j], hop)) queue.push({hop.ticks, {j, states[j].size() - 1}});
                }
                // A run tick: ground friction keeps 0.546 of the speed, sprint adds 0.1274 in any direction.
                const double cx = p.x + kGroundKeep * s.speed * s.dx, cz = p.z + kGroundKeep * s.speed * s.dz;
                if (std::hypot(q.x - cx, q.z - cz) <= kSprintAccel + 1e-9) {
                    ChainState run = s;
                    ++run.ticks, ++run.runs;
                    double vx = q.x - p.x, vz = q.z - p.z, l = std::hypot(vx, vz);
                    run.speed = l;
                    if (l > 1e-9) run.dx = vx / l, run.dz = vz / l;
                    if (offer(states[j], run)) queue.push({run.ticks, {j, states[j].size() - 1}});
                }
            }
        }
        std::vector<std::vector<ChainState>> next(grid[k + 1].size());
        for (std::size_t i = 0; i < grid[k].size(); ++i)
            for (const auto& s : states[i])
                for (std::size_t j = 0; j < grid[k + 1].size(); ++j) {
                    const Point &p = grid[k][i], &q = grid[k + 1][j];
                    if (blocked(p, q, k)) continue;
                    for (int ticks : kinds) {
                        double used = launch(p, s, q, ticks);
                        if (used < 0) continue;
                        ChainState l = land(s, p, q, ticks, used, left[k][i] - left[k + 1][j]);
                        l.boosts += ticks == 2 && dy > 0 && dy <= kStepHeight;
                        offer(next[j], l);
                        break;
                    }
                }
        states = std::move(next);
        bool any = false;
        for (const auto& set : states) any = any || !set.empty();
        if (!any) return out;
    }
    const ChainState* best = nullptr;
    for (const auto& set : states)
        for (const auto& s : set)
            if (!best || std::make_tuple(s.ticks, s.lost, -s.speed) < std::make_tuple(best->ticks, best->lost, -best->speed))
                best = &s;
    out.reached = true;
    out.ticks = best->ticks, out.jumps = best->jumps, out.hops = best->hops, out.boosts = best->boosts;
    out.run_ticks = best->runs, out.lost = best->lost, out.score_min = best->score_min, out.speed = best->speed;
    return out;
}

}  // namespace learned_search
