// Legacy: not in the current learned-search flow; frozen, do not modify (README "Legacy").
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

constexpr double kPlayerHeight = 1.8, kJumpPeak = 1.25, kJumpRise = .42;
constexpr double kInside = 1e-3;  // the solver passes obstacle edges within float noise of them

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
    best.ceilings.assign(n, {});
    for (std::size_t k = 0; k < n; ++k) {
        Rect span{1e300, 1e300, -1e300, -1e300};
        for (std::size_t j = k; j <= std::min(k + 1, n - 1); ++j)
            for (const auto& r : regions[j])
                span = {std::min(span.x0, r.x0), std::min(span.z0, r.z0), std::max(span.x1, r.x1), std::max(span.z1, r.z1)};
        for (const auto& b : boxes) {
            if (in_step(b, k) || (k + 1 < n && in_step(b, k + 1))) continue;
            double headroom = b.y0 - height[k];
            if (headroom < kPlayerHeight || headroom >= kPlayerHeight + kJumpPeak) continue;
            if (std::max(b.x0 - span.x1, span.x0 - b.x1) >= 0 || std::max(b.z0 - span.z1, span.z0 - b.z1) >= 0) continue;
            best.ceilings[k].push_back({{b.x0, b.z0, b.x1, b.z1}, headroom});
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
    long serial = 0;
    int trail = -1;  // the last landing, in the chain's trail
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

ChainEstimate natural_chain(const GuidePath& path, double speed, const std::optional<Point>& at,
                            const std::optional<Point>& heading) {
    constexpr double kHalf = .3, kGrid = .125, kStepHeight = .6;
    constexpr double kSprintAccel = .13;  // a sprint 45 ground tick (0.1274 is sprint without strafe)
    constexpr double kAirLimit = .02 * 1.3 / .09;  // the air speed sprint 45 converges to
    constexpr int kMaxStepTicks = 48, kMaxRunUp = 8;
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
    struct Ahead {
        double left;
        Point dir;  // the direction of progress: toward the vertex the distance goes through
    };
    auto dtg = [&](const Point& q) {
        Ahead best{1e300, {0, 1}};
        std::size_t via = 0;
        auto consider = [&](std::size_t i) {
            const double d = std::hypot(q.x - path.points[i].x, q.z - path.points[i].z) + rest[i];
            if (d < best.left) best.left = d, via = i;
        };
        for (std::size_t i = 0; i < path.points.size(); ++i) {
            const Point& v = path.points[i];
            bool clear = true;
            for (std::size_t k = 1; k < n && clear; ++k)
                for (const auto& b : path.blockers[k])
                    if (crosses_interior(q, v, Rect{b.x0, b.z0, b.x1, b.z1})) clear = false;
            if (clear) consider(i);
        }
        // A point that sees no vertex (inside an obstacle's shadow) measures to the nearest one regardless.
        if (best.left == 1e300)
            for (std::size_t i = 0; i < path.points.size(); ++i) consider(i);
        Point to{path.points[via].x - q.x, path.points[via].z - q.z};
        if (std::hypot(to.x, to.z) < 1e-9 && via + 1 < path.points.size())
            to = {path.points[via + 1].x - q.x, path.points[via + 1].z - q.z};
        if (const double l = std::hypot(to.x, to.z); l > 1e-9) best.dir = {to.x / l, to.z / l};
        return best;
    };
    const Point last_dir = [&] {
        const Point &a = path.points[path.points.size() - 2], &b = path.points.back();
        const double l = std::hypot(b.x - a.x, b.z - a.z);
        return l > 1e-9 ? Point{(b.x - a.x) / l, (b.z - a.z) / l} : Point{0, 1};
    }();
    std::vector<std::vector<Point>> grid(n);
    std::vector<std::vector<double>> left(n);
    std::vector<std::vector<Point>> ahead(n);
    for (std::size_t k = 0; k < n; ++k) {
        for (const auto& a0 : path.areas[k]) {
            Area a = widen(a0);
            // Evenly spaced at most kGrid apart, both edges included: routes hug edges.
            const int nx = std::max(1, static_cast<int>(std::ceil((a.x1 - a.x0) / kGrid - 1e-9)));
            const int nz = std::max(1, static_cast<int>(std::ceil((a.z1 - a.z0) / kGrid - 1e-9)));
            for (int ix = 0; ix <= nx; ++ix)
                for (int iz = 0; iz <= nz; ++iz)
                    grid[k].push_back({a.x0 + (a.x1 - a.x0) * ix / nx, a.z0 + (a.z1 - a.z0) * iz / nz});
        }
        // Any point on the last step has arrived; the path ends where it enters that step.
        if (k == 0 && at) grid[k].push_back(*at);
        for (const auto& q : grid[k]) {
            const Ahead a = k + 1 == n ? Ahead{0, last_dir} : dtg(q);
            left[k].push_back(a.left), ahead[k].push_back(a.dir);
        }
    }
    struct Trail {
        int parent;
        ChainLanding landing;
        int total_runs;
    };
    std::vector<Trail> trails;
    auto record = [&](ChainState& s, int parent, std::size_t step, const Point& q) {
        const int before = parent >= 0 ? trails[parent].total_runs : 0;
        trails.push_back({parent, {static_cast<int>(step), q.x, q.z, s.ticks, s.runs - before, s.speed * s.dx, s.speed * s.dz}, s.runs});
        s.trail = static_cast<int>(trails.size()) - 1;
    };
    // The launch speeds (at most s.speed, along the state's heading) that land q: shedding speed lands nearer.
    using Range = std::pair<double, double>;
    auto launch = [&](const Point& p, const ChainState& s, const Point& q, int ticks) -> std::optional<Range> {
        // The closed forms match the solver's jumps to about 3 decimals; a jump at the full reach must count.
        const double r = jump_distance(0, ticks) + 1e-3, c = jump_distance(1, ticks) - jump_distance(0, ticks);
        const double wx = q.x - p.x, wz = q.z - p.z, along = wx * s.dx + wz * s.dz, w2 = wx * wx + wz * wz;
        if (c <= 1e-12) return w2 <= r * r ? std::optional<Range>(Range{s.speed, s.speed}) : std::nullopt;
        double disc = along * along - (w2 - r * r);
        if (disc < 0) return std::nullopt;
        double low = (along - std::sqrt(disc)) / c, high = (along + std::sqrt(disc)) / c;
        low = std::max(low, 0.), high = std::min(high, s.speed);
        return low <= high ? std::optional<Range>(Range{low, high}) : std::nullopt;
    };
    // Where the landing velocity points. A jump's displacement is its launch drift c(t) u plus a free part from the
    // jump tick's boost (up to Db) and the air ticks' sprint (up to Da); its landing velocity is A(t) times the launch
    // speed plus those parts' share (up to Vb and Va), all from the closed forms. Early pushes move the player more,
    // late ones leave more speed, so the air sprint is aimed to leave the most speed along the direction of progress
    // at the landing and the boost makes up the displacement: a hop back can land with speed forward.
    auto landing_velocity = [&](const ChainState& s, const Point& p, const Point& q, int ticks, double used,
                                const Point& d) {
        const double r = jump_distance(0, ticks), c = jump_distance(1, ticks) - r;
        const double A = landing_speed(1, ticks) - landing_speed(0, ticks);
        const double Da = kAirLimit * ((ticks - 2) - (.91 / .09) * (1 - std::pow(.91, ticks - 2)));
        const double Va = kAirLimit * (1 - std::pow(.91, ticks - 1)), Db = r - Da, Vb = landing_speed(0, ticks) - Va;
        const Point f{q.x - p.x - c * used * s.dx, q.z - p.z - c * used * s.dz};
        // The boost's direction is free but its size is not (a sprint jump always adds 0.3274), so a lies on the circle
        // |f - Da a| = Db; the air sprint's ticks can point different ways, so |a| <= 1.
        Point a = d;
        if (Da > 1e-9) {
            const double rho = Db / Da;
            const Point m{f.x / Da, f.z / Da};
            const double L = std::hypot(m.x, m.z);
            if (std::abs(L - rho) > 1 + 1e-3 / Da) return std::optional<Point>();  // the reach's tolerance
            const Point edge{m.x + rho * d.x, m.z + rho * d.z};
            if (std::hypot(edge.x, edge.z) <= 1) {
                a = edge;
            } else {
                // The ends of the circle's arc inside the unit disc.
                const double x = (1 + L * L - rho * rho) / (2 * L), h = std::sqrt(std::max(0., 1 - x * x));
                const Point u{m.x / L, m.z / L}, w{-u.z, u.x};
                const Point a1{x * u.x + h * w.x, x * u.z + h * w.z}, a2{x * u.x - h * w.x, x * u.z - h * w.z};
                a = a1.x * d.x + a1.z * d.z >= a2.x * d.x + a2.z * d.z ? a1 : a2;
            }
        }
        const Point b{Db > 1e-9 ? (f.x - Da * a.x) / Db : 0, Db > 1e-9 ? (f.z - Da * a.z) / Db : 0};
        return std::optional<Point>(Point{A * used * s.dx + Vb * b.x + Va * a.x, A * used * s.dz + Vb * b.z + Va * a.z});
    };
    auto land = [&](const ChainState& s, const Point& p, const Point& q, int ticks, const Range& range, double gained,
                    const Point& d) {
        ChainState next = s;
        // Progress is at most the distance moved; the visibility in DTG can make a single move gain more.
        const double moved = std::hypot(q.x - p.x, q.z - p.z);
        gained = std::max(-moved, std::min(moved, gained));
        const double natural = jump_distance(s.speed, ticks), score = natural > 0 ? gained / natural : 0;
        next.ticks += ticks, ++next.jumps, next.lost += natural - gained, next.score_min = std::min(next.score_min, score);
        // The launch speed that leaves the most speed along progress, over five speeds across the range; none when the
        // boost cannot be spent at any of them.
        Point v{0, 0};
        double best = -1e300;
        for (int i = 0; i <= 4; ++i) {
            const double used = range.first + (range.second - range.first) * i / 4;
            const auto w = landing_velocity(s, p, q, ticks, used, d);
            if (w && w->x * d.x + w->z * d.z > best) best = w->x * d.x + w->z * d.z, v = *w;
        }
        if (best == -1e300) return std::optional<ChainState>();
        next.speed = std::hypot(v.x, v.z);
        if (next.speed > 1e-9) next.dx = v.x / next.speed, next.dz = v.z / next.speed;
        return std::optional<ChainState>(next);
    };
    // Flight of a jump from step k landing dy higher at q (0 when it cannot): the jump's rise, stopped at a ceiling's
    // height on the ticks the player is under it (the player's position along p -> q taken as proportional to the
    // tick). A ceiling hit on the first tick under less than a jump's first rise is a grind (as the annotator).
    struct Flight {
        double floor;
        int full;
        struct Cut {
            Rect w;
            double room, headroom, f0, f1;  // f0..f1: the part of the move where an uncut jump is above the room
        };
        std::vector<Cut> cuts;
    };
    auto flight_of = [&](std::size_t k, double dy) {
        Flight out{dy, airtime(dy), {}};
        if (out.full <= 0) return out;
        for (const auto& c : path.ceilings[k]) {
            const Area w = widen(c.area);
            Flight::Cut cut{{w.x0, w.z0, w.x1, w.z1}, c.headroom - kPlayerHeight, c.headroom, 2, -1};
            double y = 0, vy = kJumpRise;
            for (int t = 1; t <= out.full; ++t) {
                y += vy, vy = (vy - .08) * .98;
                if (y > cut.room) cut.f0 = std::min(cut.f0, double(t) / out.full), cut.f1 = double(t) / out.full;
            }
            if (cut.f0 <= cut.f1) out.cuts.push_back(cut);
        }
        return out;
    };
    auto flight = [&](const Point& p, const Point& q, const Flight& fl) {
        if (fl.full <= 0) return fl.full;
        bool under = false;
        for (const auto& c : fl.cuts) {
            double enter, exit;
            under = under || (clip(p, q, c.w, enter, exit) && enter <= c.f1 && exit >= c.f0);
        }
        if (!under) return fl.full;
        double y = 0, vy = kJumpRise;
        for (int t = 1; t <= fl.full; ++t) {
            double next = y + vy;
            if (vy < 0) {
                if (y < fl.floor) return 0;
                if (next <= fl.floor) return t;
            }
            const double f = static_cast<double>(t) / fl.full, x = p.x + f * (q.x - p.x), z = p.z + f * (q.z - p.z);
            for (const auto& c : fl.cuts) {
                if (next <= c.room || x <= c.w.x0 || x >= c.w.x1 || z <= c.w.z0 || z >= c.w.z1) continue;
                if (t == 1 && c.headroom < kPlayerHeight + kJumpRise) return fl.floor <= 0 ? 2 : 0;
                next = c.room, vy = 0;
            }
            y = next;
            vy = (vy - .08) * .98;
        }
        return fl.full;
    };

    // Run ticks before a jump or hop, toward its landing q, as Minecraft orders them. A state at p with speed s is a
    // landing: p is where the landing tick starts and s its move, the convention of jump_distance and landing_speed.
    // The landing tick moves s; a ground tick then carries 0.91 of the last move (the landing tick's friction is the
    // air's) and every later one 0.546, each plus 0.13 of sprint. After a run tick the state is re-expressed as a
    // landing a tick earlier with move s' = 0.6 w (w the run tick's move), placed so that it reaches where the run
    // tick ended: the same carry (0.91 s' = 0.546 w) and the same position. Every ground tick must start on a top.
    struct RunUp {
        Point at;
        ChainState state;
    };
    std::vector<std::vector<Area>> support(n);
    for (std::size_t k = 0; k < n; ++k)
        for (const auto& a : path.areas[k]) support[k].push_back(widen(a));
    auto supported = [&](const Point& p, std::size_t k) {
        for (const auto& a : support[k])
            if (p.x >= a.x0 - 1e-6 && p.x <= a.x1 + 1e-6 && p.z >= a.z0 - 1e-6 && p.z <= a.z1 + 1e-6) return true;
        return false;
    };
    // One run tick toward `aim`; false when the tick would start off the top.
    auto run_tick = [&](RunUp& r, const Point& aim, std::size_t k) {
        ChainState& s = r.state;
        const Point start{r.at.x + s.speed * s.dx, r.at.z + s.speed * s.dz};
        if (!supported(start, k)) return false;
        double ex = aim.x - start.x, ez = aim.z - start.z, el = std::hypot(ex, ez);
        if (el > 1e-9) ex /= el, ez /= el;
        else ex = s.dx, ez = s.dz;
        const double wx = .91 * s.speed * s.dx + kSprintAccel * ex, wz = .91 * s.speed * s.dz + kSprintAccel * ez;
        const double w = std::hypot(wx, wz);
        r.at = {start.x + .4 * wx, start.z + .4 * wz};
        s.speed = .6 * w;
        if (w > 1e-9) s.dx = wx / w, s.dz = wz / w;
        ++s.ticks, ++s.runs;
        return true;
    };
    // Takeoffs for a move from p to q, fewest run ticks first: running toward q or, when the straight line is
    // blocked, toward an obstacle's corner to get past it (as the solver runs out beside a wall). `attempt` returns
    // whether the move landed.
    auto takeoffs = [&](const ChainState& s, const Point& p, const Point& q, std::size_t k, auto&& attempt) {
        std::vector<Point> aims{q};
        if (blocked(p, q, k))
            for (std::size_t j : {k, k + 1})
                if (j < n)
                    for (const auto& b : path.blockers[j]) {
                        const Area w = widen(b);
                        aims.insert(aims.end(), {{w.x0, w.z0}, {w.x0, w.z1}, {w.x1, w.z0}, {w.x1, w.z1}});
                    }
        std::vector<std::optional<RunUp>> ups(aims.size(), RunUp{p, s});
        for (int runs = 0; runs <= kMaxRunUp; ++runs)
            for (std::size_t a = 0; a < (runs ? aims.size() : 1); ++a) {
                auto& up = ups[a];
                if (!up || (runs && !run_tick(*up, aims[a], k))) {
                    up.reset();
                    continue;
                }
                if (!blocked(up->at, q, k) && attempt(*up, runs)) return;
            }
    };
    // Progress before a jump: from grid point i, or from where a run-up leaves.
    auto progress = [&](std::size_t k, std::size_t i, const RunUp& from, int runs) {
        return runs == 0 ? left[k][i] : dtg(from.at).left;
    };

    std::vector<std::vector<ChainState>> states(grid[0].size());
    ChainState start;
    start.speed = speed;
    if (heading) {
        start.dx = heading->x, start.dz = heading->z;
    } else {
        double l = std::hypot(path.points[1].x - path.points[0].x, path.points[1].z - path.points[0].z);
        if (l > 1e-9) start.dx = (path.points[1].x - path.points[0].x) / l, start.dz = (path.points[1].z - path.points[0].z) / l;
    }
    if (at) states.back().push_back(start);
    else
        for (auto& set : states) set.push_back(start);
    for (std::size_t k = 0; k + 1 < n; ++k) {
        const double dy = path.heights[k + 1] - path.heights[k];
        const bool boost = dy > 0 && dy <= kStepHeight;
        const Flight hop_flight = flight_of(k, 0), jump_flight = flight_of(k, dy);
        // Moves on this top first (hops, run ticks), in tick order, so later jumps can reach further.
        // Each queued state carries a serial; a state that a later offer evicted is skipped when popped.
        using Item = std::tuple<int, long, std::size_t>;
        std::priority_queue<Item, std::vector<Item>, std::greater<Item>> queue;
        long serial = 0;
        for (std::size_t i = 0; i < states.size(); ++i)
            for (auto& s : states[i]) s.serial = ++serial, queue.push({s.ticks, s.serial, i});
        auto live = [&](std::size_t i, long id) -> const ChainState* {
            for (const auto& s : states[i])
                if (s.serial == id) return &s;
            return nullptr;
        };
        auto push = [&](std::size_t j, ChainState next) {
            next.serial = ++serial;
            if (offer(states[j], next)) queue.push({next.ticks, next.serial, j});
        };
        int first = std::numeric_limits<int>::max();
        for (const auto& set : states)
            for (const auto& s : set) first = std::min(first, s.ticks);
        while (!queue.empty()) {
            const auto [ticks, id, i] = queue.top();
            queue.pop();
            const ChainState* found = live(i, id);
            if (!found) continue;
            const ChainState s = *found;
            if (s.ticks - first > kMaxStepTicks) continue;
            const Point p = grid[k][i];
            for (std::size_t j = 0; j < grid[k].size(); ++j) {
                // A hop may land where it started: hopping in place builds speed (boost back, air sprint forward).
                const Point& q = grid[k][j];
                takeoffs(s, p, q, k, [&](const RunUp& from, int runs) {
                    const int period = flight(from.at, q, hop_flight);
                    const auto range = launch(from.at, from.state, q, period);
                    if (!range) return false;
                    auto landed =
                        land(from.state, from.at, q, period, *range, progress(k, i, from, runs) - left[k][j], ahead[k][j]);
                    if (!landed) return false;
                    ChainState hop = *landed;
                    ++hop.hops;
                    record(hop, s.trail, k, q);
                    push(j, hop);
                    return true;
                });
            }
        }
        std::vector<std::vector<ChainState>> next(grid[k + 1].size());
        for (std::size_t i = 0; i < grid[k].size(); ++i)
            for (const auto& s : states[i])
                for (std::size_t j = 0; j < grid[k + 1].size(); ++j) {
                    const Point &p = grid[k][i], &q = grid[k + 1][j];
                    takeoffs(s, p, q, k, [&](const RunUp& from, int runs) {
                        const int full = flight(from.at, q, jump_flight);
                        for (int ticks : {boost ? 2 : 0, full}) {
                            if (ticks <= 0) continue;
                            const auto range = launch(from.at, from.state, q, ticks);
                            if (!range) continue;
                            auto landed = land(from.state, from.at, q, ticks, *range,
                                               progress(k, i, from, runs) - left[k + 1][j], ahead[k + 1][j]);
                            if (!landed) continue;
                            ChainState l = *landed;
                            l.boosts += ticks == 2 && boost;
                            record(l, s.trail, k + 1, q);
                            offer(next[j], l);
                            return true;
                        }
                        return false;
                    });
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
    for (int t = best->trail; t >= 0; t = trails[t].parent) out.landings.push_back(trails[t].landing);
    std::reverse(out.landings.begin(), out.landings.end());
    return out;
}

}  // namespace learned_search
