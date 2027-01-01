// The tick-by-tick solver of the disk relaxation.
//
// With p, v, a, f, m for position, velocity, push, friction and radius: p[t+1] = p[t] + v[t] + a[t], v[t+1] = f[t]
// (v[t] + a[t]) per axis, limits on p[t], |a[t]| <= m[t], maximize aim . (p[n] + coast v[n]) plus a pull on each a[t].
// A cut limits one a[t], the level the value at the end. Every Newton system
// couples a tick only to its neighbours, so one backward and one forward sweep solve it (a Riccati recursion over
// [px, vx, pz, vz]) without a matrix.
#include "pkc/numerics/tick_solver.hpp"

#include <algorithm>
#include <cmath>
#include <utility>

namespace pkc {
namespace {

constexpr double kOpen = TickProblem::kOpen;
constexpr int kMostRounds = 60;
constexpr double kSure = 1e-10;  // a proof of no answer clears rounding by this share of its terms

// The problem with its tick count, and a zero aim for no goal.
struct Task {
    explicit Task(const TickProblem& p)
        : n(static_cast<int>(p.radius.size())), velocity(p.velocity), radius(p.radius), friction(p.friction),
          low(p.low), high(p.high), pull(p.pull), cuts(p.cuts), level(p.level), stops(p.stops), gap_wanted(p.gap_wanted) {
        if (p.goal) aim = p.goal->aim, coast = p.goal->coast;
        if (stops.empty()) return;
        for (std::vector<const TickProblem::Stop*>& at : stop_at) at.assign(p.radius.size(), nullptr);
        for (const TickProblem::Stop& s : stops) stop_at[s.axis][s.tick] = &s;
    }
    const TickProblem::Stop* stop(int axis, int tick) const { return stops.empty() ? nullptr : stop_at[axis][tick]; }
    bool maximizes() const { return aim[0] != 0. || aim[1] != 0. || !pull.empty(); }
    int n;
    const std::array<double, 2>& velocity;
    const std::vector<double>&radius, &friction;
    const std::array<std::vector<double>, 2>&low, &high;
    const std::vector<std::array<double, 2>>& pull;
    const std::vector<TickProblem::Cut>& cuts;
    const std::optional<TickProblem::Level>& level;
    const std::vector<TickProblem::Stop>& stops;
    double gap_wanted;
    std::array<double, 2> aim{};
    double coast = 0.;
    std::array<std::vector<const TickProblem::Stop*>, 2> stop_at;  // per axis and tick; empty without stops
};

// The stops' part of a sweep. Behind a stop its axis starts over from the wall at rest, so nothing after it depends on
// what came before on that axis. What does is only the limit that the move reaches the wall, on the position it would
// have had without it.
struct Stops {
    bool any = false;
    std::array<std::vector<char>, 2> at;                 // per axis and tick
    std::array<std::vector<double>, 2> weight, load;     // of that limit, quadratic and linear
};

// The shared sweeps: minimize sum of 1/2 a'Ha + g'a + 1/2 D p^2 + d p, plus a linear end term on [p, v].
class Sweep {
public:
    void size(int n) {
        n_ = n;
        inverse.resize(n);
        gain.resize(n);
        first.resize(n);
    }

    // H: per tick xx, xz, zz (a tick with free[t] false keeps its push at zero); D: per axis and state.
    void factor(const std::vector<double>& f, const std::vector<std::array<double, 3>>& H,
                const std::array<std::vector<double>, 2>& D, const std::vector<char>& free,
                const std::array<double, 4>& E, const Stops& stops) {  // E: the end term 1/2 (E . (px, vx, pz, vz))^2
        // The value's matrix: xx block (pp, pv, vv), zz block, and the xz block (pp, pv, vp, vv).
        double a = D[0][n_] + E[0] * E[0], b = E[0] * E[1], c = E[1] * E[1];
        double d = D[1][n_] + E[2] * E[2], e = E[2] * E[3], g = E[3] * E[3];
        double h = E[0] * E[2], i = E[0] * E[3], j = E[1] * E[2], k = E[1] * E[3];
        for (int t = n_ - 1; t >= 0; --t) {
            if (stops.any) {
                if (stops.at[0][t]) a = stops.weight[0][t], b = c = h = i = j = k = 0.;
                if (stops.at[1][t]) d = stops.weight[1][t], e = g = h = i = j = k = 0.;
            }
            const double q = f[t];
            const double b1 = a + q * b, c1 = a + 2 * q * b + q * q * c;
            const double e1 = d + q * e, g1 = d + 2 * q * e + q * q * g;
            const double i1 = h + q * i, j1 = h + q * j, k1 = h + q * (i + j) + q * q * k;
            b = b1, c = c1, e = e1, g = g1, i = i1, j = j1, k = k1;
            if (free[t]) {
                const double xx = H[t][0] + c, xz = H[t][1] + k, zz = H[t][2] + g;
                const double det = 1. / (xx * zz - xz * xz);
                const double ixx = zz * det, ixz = -xz * det, izz = xx * det;
                inverse[t] = {ixx, ixz, izz};
                // d2/d(push)d(px, vx, pz, vz)
                const std::array<double, 4> X{b, c, j, k}, Z{i, k, e, g};
                std::array<double, 8>& G = gain[t];
                for (int s = 0; s < 4; ++s) {
                    G[s] = ixx * X[s] + ixz * Z[s];
                    G[4 + s] = ixz * X[s] + izz * Z[s];
                }
                a -= X[0] * G[0] + Z[0] * G[4];
                b -= X[0] * G[1] + Z[0] * G[5];
                c -= X[1] * G[1] + Z[1] * G[5];
                d -= X[2] * G[2] + Z[2] * G[6];
                e -= X[2] * G[3] + Z[2] * G[7];
                g -= X[3] * G[3] + Z[3] * G[7];
                h -= X[0] * G[2] + Z[0] * G[6];
                i -= X[0] * G[3] + Z[0] * G[7];
                j -= X[1] * G[2] + Z[1] * G[6];
                k -= X[1] * G[3] + Z[1] * G[7];
            }
            a += D[0][t];
            d += D[1][t];
        }
    }

    // The minimizing pushes from p[0] = v[0] = 0; `end` is the linear end term on (px, vx, pz, vz).
    void solve(const std::vector<double>& f, const std::vector<std::array<double, 2>>& g,
               const std::array<std::vector<double>, 2>& d, const std::array<double, 4>& end,
               const std::vector<char>& free, std::vector<std::array<double, 2>>& push, const Stops& stops) {
        double px = end[0] + d[0][n_], vx = end[1], pz = end[2] + d[1][n_], vz = end[3];
        for (int t = n_ - 1; t >= 0; --t) {
            if (stops.any) {
                if (stops.at[0][t]) px = stops.load[0][t], vx = 0.;
                if (stops.at[1][t]) pz = stops.load[1][t], vz = 0.;
            }
            vx = px + f[t] * vx;
            vz = pz + f[t] * vz;
            if (free[t]) {
                const double rx = g[t][0] + vx, rz = g[t][1] + vz;
                const auto& I = inverse[t];
                first[t] = {I[0] * rx + I[1] * rz, I[1] * rx + I[2] * rz};
                const auto& G = gain[t];
                px -= G[0] * rx + G[4] * rz;
                vx -= G[1] * rx + G[5] * rz;
                pz -= G[2] * rx + G[6] * rz;
                vz -= G[3] * rx + G[7] * rz;
            }
            px += d[0][t];
            pz += d[1][t];
        }
        double x = 0, u = 0, z = 0, w = 0;
        for (int t = 0; t < n_; ++t) {
            double ax = 0, az = 0;
            if (free[t]) {
                const auto& G = gain[t];
                ax = -first[t][0] - ((G[0] * x + G[1] * u) + (G[2] * z + G[3] * w));
                az = -first[t][1] - ((G[4] * x + G[5] * u) + (G[6] * z + G[7] * w));
            }
            push[t] = {ax, az};
            const double mx = u + ax, mz = w + az;
            x += mx;
            z += mz;
            u = f[t] * mx;
            w = f[t] * mz;
            if (stops.any) {
                if (stops.at[0][t]) x = u = 0.;
                if (stops.at[1][t]) z = w = 0.;
            }
        }
    }

private:
    int n_ = 0;
    std::vector<std::array<double, 3>> inverse;
    std::vector<std::array<double, 8>> gain;
    std::vector<std::array<double, 2>> first;
};

// A limit on the path relative to the push-free one. Position: sign * p[axis][state] <= bound. Cut: along . push[state]
// <= bound. Level: along . (px, vx, pz, vz) <= bound at the end.
struct Limit {
    int axis, state;
    double sign, bound;
    TickLimit kind = TickLimit::position;
    std::array<double, 4> along{};
};

// The positions without any push. `reached`: per stop, where its move would have ended without the wall.
std::array<std::vector<double>, 2> coast_path(const Task& task, std::array<std::vector<double>, 2>* reached = nullptr) {
    std::array<std::vector<double>, 2> out;
    for (int axis = 0; axis < 2; ++axis) {
        out[axis].assign(task.n + 1, 0.);
        if (reached) (*reached)[axis].assign(task.n, 0.);
        double v = task.velocity[axis];
        for (int t = 0; t < task.n; ++t) {
            out[axis][t + 1] = out[axis][t] + v;
            v *= task.friction[t];
            if (const TickProblem::Stop* s = task.stop(axis, t)) {
                if (reached) (*reached)[axis][t] = out[axis][t + 1];
                out[axis][t + 1] = s->plane, v = 0.;
            }
        }
    }
    return out;
}

// A goal's value without any push.
double coast_value(const Task& task, const TickProblem::Goal& goal, const std::array<std::vector<double>, 2>& path) {
    double out = 0;
    for (int axis = 0; axis < 2; ++axis) {
        double v = task.velocity[axis];
        for (int t = 0; t < task.n; ++t) v = task.stop(axis, t) ? 0. : v * task.friction[t];
        out += goal.aim[axis] * (path[axis][task.n] + goal.coast * v);
    }
    return out;
}

// Two interior-point methods with Nesterov-Todd scaling and Mehrotra's corrector, their linear systems solved by the
// sweep. With a goal, `best`: a homogeneous self-dual method, with the certificates of a general conic solver such as
// Clarabel. Without one, `most_room`.
class InteriorPoint {
public:
    TickAnswer solve(const Task& task) {
        TickAnswer out;
        if (!gather(task, out)) return out;
        return task.maximizes() ? best(task) : most_room(task);
    }

private:
    // Near impossible limits the scaling spans so many magnitudes that rounding stalls the rounds. Those few problems
    // are solved again with every linear solve refined, which costs 40% more. A smaller gap than kTickGapWanted is only
    // worth trying for, not a second solve.
    TickAnswer best(const Task& task) {
        refine_ = false;
        TickAnswer plain = rounds(task);
        if (plain.verdict == TickVerdict::infeasible ||
            (plain.verdict == TickVerdict::feasible && plain.gap < std::max(task.gap_wanted, kTickGapWanted)))
            return plain;
        refine_ = true;
        TickAnswer refined = rounds(task);
        const std::int64_t both = plain.rounds + refined.rounds;
        const bool better = plain.verdict == TickVerdict::undecided ||
                            (refined.verdict == TickVerdict::feasible && refined.gap < plain.gap);
        TickAnswer& out = better ? refined : plain;
        out.rounds = both;
        return std::move(out);
    }

    // Whether some push inside the disks meets every limit, decided by the sign of the most room every limit can keep:
    // maximize r with sign * p + r <= bound for every limit, and r <= kMostRoom so that a best r exists. Any pushes
    // inside the disks with a small enough r are inside this problem and any weights summing to 1 are inside its dual,
    // so it starts from a valid point of both, stays valid after every step and needs no homogeneous embedding. Method:
    // upstream's PlanEdgeCone (research/upstream-plan-search/README.md).
    TickAnswer most_room(const Task& task) {
        TickAnswer out;
        const int n = task.n, m = static_cast<int>(limits_.size());
        x_.assign(n, {0, 0});
        if (m == 0) return accept(out);
        // Each push starts at half its disk, in the direction that helps the limits an unpushed path is closest to.
        open_room();
        pull(task);
        for (int t = 0; t < n; ++t) {
            const double size = std::hypot(Z_[t][1], Z_[t][2]);
            if (!free_[t] || size == 0) continue;
            for (int k = 0; k < 2; ++k) x_[t][k] = -.5 * task.radius[t] / size * Z_[t][1 + k];
        }
        positions(task, x_, {});
        double r = open_room();
        pull(task);
        double top = kMostRoom - r, topz = 1;  // the slack and weight of r <= kMostRoom
        for (int i = 0; i < m; ++i) topz -= z_[i];
        const double even = top * topz;
        for (int t = 0; t < n; ++t) {
            S_[t] = {task.radius[t], x_[t][0], x_[t][1]};
            if (free_[t]) Z_[t][0] = std::max(even / task.radius[t], 1.1 * std::hypot(Z_[t][1], Z_[t][2]));
        }
        int cones = m + 1, stuck = 0;
        for (int t = 0; t < n; ++t) cones += free_[t];
        double least = kOpen;  // the smallest product so far

        for (int round = 0; round < kMostRounds; ++round) {
            out.rounds = round;
            double tightest = kOpen, none = 0, weight = 0;
            for (int i = 0; i < m; ++i) {
                tightest = std::min(tightest, limits_[i].bound - gx_[i]);
                none += limits_[i].bound * z_[i];
                weight += (1 + std::abs(limits_[i].bound)) * z_[i];
            }
            const double gap = product(top, topz);
            if (!std::isfinite(gap)) break;
            if (tightest >= -kTickLimitTolerance) return accept(out);
            for (int t = 0; t < n; ++t)
                if (free_[t]) none += task.radius[t] * length(Z_[t][1], Z_[t][2]);
            if (none < -kSure * weight) return refuse(out, weights());

            // Rounding ends the progress of a problem whose most room is within 1e-7 of zero.
            stuck = gap < least ? 0 : stuck + 1;
            least = std::min(least, gap);
            if (stuck == 4 || !(gap > 0)) break;
            auto after = [&](double in, double part) {  // the product after a step
                double sum = (top + in * dtop_) * (topz + part * dtopz_);
                for (int i = 0; i < m; ++i) sum += (s_[i] + in * ds_[i]) * (z_[i] + part * dz_[i]);
                for (int t = 0; t < n; ++t) {
                    if (!free_[t]) continue;
                    const Vec &s = S_[t], &ds = dS_[t], &z = Z_[t], &dz = dZ_[t];
                    sum += inner({s[0] + in * ds[0], s[1] + in * ds[1], s[2] + in * ds[2]},
                                 {z[0] + part * dz[0], z[1] + part * dz[1], z[2] + part * dz[2]});
                }
                return sum;
            };
            scale(task);
            sweep_.factor(task.friction, H_, D_, free_, E_, stops_);
            // The pushes' response to one unit of r, which every direction uses.
            clear_loads();
            double steep = topz / top;
            for (int i = 0; i < m; ++i) {
                q_[i] = z_[i] / s_[i];
                load(limits_[i], q_[i]);
                steep += q_[i];
            }
            sweep_.solve(task.friction, on_push_, d_, on_end_, free_, x1_, stops_);
            positions(task, x1_, {});
            z1_ = gx_;
            for (int i = 0; i < m; ++i) steep += q_[i] * z1_[i];
            // The Newton step toward zero products: its loads cancel, so the pushes move along x1_ alone.
            auto plain = [&] {
                const double dr = 1 / steep;
                for (int t = 0; t < n; ++t) {
                    if (!free_[t]) continue;
                    dS_[t] = {0, dr * x1_[t][0], dr * x1_[t][1]};
                    const Vec y = inverse_square(t, dS_[t]);
                    for (int k = 0; k < 3; ++k) dZ_[t][k] = -Z_[t][k] - y[k];
                }
                for (int i = 0; i < m; ++i) {
                    ds_[i] = -dr * z1_[i] - dr;
                    dz_[i] = -z_[i] - q_[i] * ds_[i];
                }
                dtop_ = -dr;
                dtopz_ = -topz - topz / top * dtop_;
            };
            // The corrected step; rz_, topq and Q_ hold what each weight, and each disk's slack, should move toward.
            double topq = 0;
            auto corrected = [&] {
                clear_loads();
                double lift = 1 - topq;
                for (int i = 0; i < m; ++i) {
                    load(limits_[i], rz_[i]);
                    lift -= rz_[i];
                }
                for (int t = 0; t < n; ++t) {
                    if (!free_[t]) continue;
                    const Vec y = inverse_square(t, Q_[t]);
                    for (int k = 0; k < 2; ++k) on_push_[t][k] += y[1 + k] - Z_[t][1 + k];
                }
                sweep_.solve(task.friction, on_push_, d_, on_end_, free_, dx_, stops_);
                positions(task, dx_, {});
                for (int i = 0; i < m; ++i) lift -= q_[i] * gx_[i];
                const double dr = lift / steep;
                for (int t = 0; t < n; ++t) {
                    for (int k = 0; k < 2; ++k) dx_[t][k] += dr * x1_[t][k];
                    if (!free_[t]) continue;
                    dS_[t] = {0, dx_[t][0], dx_[t][1]};
                    dZ_[t] = inverse_square(t, {-Q_[t][0], -Q_[t][1] - dx_[t][0], -Q_[t][2] - dx_[t][1]});
                }
                for (int i = 0; i < m; ++i) {
                    ds_[i] = -gx_[i] - dr * z1_[i] - dr;
                    dz_[i] = rz_[i] - z_[i] - q_[i] * ds_[i];
                }
                dtop_ = -dr;
                dtopz_ = topq - topz - topz / top * dtop_;
                return dr;
            };
            plain();
            double in = std::min(1., slack_step(top, dtop_));
            double part = std::min(1., weight_step(topz, dtopz_));
            const double share = std::max(0., after(in, part) / gap), target = gap / cones * share * share;
            const double close = .95 + .049 * std::min(in, part);
            for (int i = 0; i < m; ++i) rz_[i] = (target - ds_[i] * dz_[i]) / s_[i];
            topq = (target - dtop_ * dtopz_) / top;
            for (int t = 0; t < n; ++t)
                if (free_[t]) Q_[t] = corrector(t, target);
            const double dr = corrected();
            in = std::min(1., close * slack_step(top, dtop_));
            part = std::min(1., close * weight_step(topz, dtopz_));
            if (!(in >= 0) || !(part >= 0) || std::max(in, part) < 1e-10) break;

            r += in * dr;
            top = kMostRoom - r;
            topz += part * dtopz_;
            for (int t = 0; t < n; ++t) {
                for (int k = 0; k < 2; ++k) x_[t][k] += in * dx_[t][k];
                S_[t] = {task.radius[t], x_[t][0], x_[t][1]};
                Z_[t][0] += part * dZ_[t][0];
            }
            positions(task, x_, {});
            for (int i = 0; i < m; ++i) {
                s_[i] = std::max(1e-16, limits_[i].bound - gx_[i] - r);
                z_[i] += part * dz_[i];
            }
            pull(task);
            // Rounding, or a push close to its disk's edge, may leave a disk's weight too close to its own edge.
            const double centred = .3 * product(top, topz) / cones;
            for (int t = 0; t < n; ++t) {
                if (!free_[t]) continue;
                const double size = Z_[t][1] * Z_[t][1] + Z_[t][2] * Z_[t][2];
                Z_[t][0] = std::max(Z_[t][0], std::sqrt(size + centred * centred / minor(S_[t])) * (1 + 1e-14));
            }
        }
        return out;
    }

    // Each limit's slack over an r below every limit's own room, which it returns, and weights in inverse proportion.
    double open_room() {
        double r = kMostRoom;
        for (std::size_t i = 0; i < limits_.size(); ++i) r = std::min(r, limits_[i].bound - gx_[i]);
        r -= .3;
        double sum = 1 / (kMostRoom - r);
        for (std::size_t i = 0; i < limits_.size(); ++i) {
            s_[i] = limits_[i].bound - gx_[i] - r;
            sum += 1 / s_[i];
        }
        for (std::size_t i = 0; i < limits_.size(); ++i) z_[i] = 1 / (sum * s_[i]);
        return r;
    }

    // Each disk's direction from the limits' weights: how much the weighted limits grow with that tick's push.
    void pull(const Task& task) {
        for (Vec& v : Z_) v[1] = v[2] = 0;
        adjoint(task, z_, Z_, {}, 0., rx_);
        for (int t = 0; t < task.n; ++t) Z_[t][1] = rx_[t][0], Z_[t][2] = rx_[t][1];
    }

    // Every slack times its weight: zero at the most room.
    double product(double top, double topz) const {
        double sum = top * topz;
        for (std::size_t i = 0; i < limits_.size(); ++i) sum += s_[i] * z_[i];
        for (std::size_t t = 0; t < S_.size(); ++t)
            if (free_[t]) sum += inner(S_[t], Z_[t]);
        return sum;
    }

    // The task's limits and buffers, or false with a refusal when the limits contradict each other or the start.
    bool gather(const Task& task, TickAnswer& out) {
        const int n = task.n;
        std::array<std::vector<double>, 2> reached;
        const auto path = coast_path(task, &reached);
        limits_.clear();
        stops_.any = !task.stops.empty();
        if (stops_.any)
            for (int axis = 0; axis < 2; ++axis) {
                stops_.at[axis].assign(n, 0);
                stops_.weight[axis].assign(n, 0.), stops_.load[axis].assign(n, 0.), unstopped_[axis].assign(n, 0.);
            }
        for (const TickProblem::Stop& s : task.stops) {
            const int t = static_cast<int>(s.tick);
            stops_.at[s.axis][t] = 1;
            limits_.push_back({s.axis, t, -double(s.direction), s.direction * (reached[s.axis][t] - s.plane) - s.past, TickLimit::stop, {}});
            if (s.most < kOpen) limits_.push_back({s.axis, t, double(s.direction), s.most - s.direction * (reached[s.axis][t] - s.plane), TickLimit::stop, {}});
        }
        for (int axis = 0; axis < 2; ++axis)
            for (int t = 0; t <= n; ++t) {
                const double lo = task.low[axis][t], hi = task.high[axis][t];
                if (t == 0) {
                    if (lo > kTickLimitTolerance) return refuse(out, {{axis, 0, -1., 1.}}), false;
                    if (hi < -kTickLimitTolerance) return refuse(out, {{axis, 0, 1., 1.}}), false;
                    continue;
                }
                if (lo > hi + kTickLimitTolerance) return refuse(out, {{axis, t, 1., 1.}, {axis, t, -1., 1.}}), false;
                if (task.stop(axis, t - 1)) {  // the state is on the wall whatever the pushes
                    if (path[axis][t] > hi + kTickLimitTolerance) return refuse(out, {{axis, t, 1., 1.}}), false;
                    if (path[axis][t] < lo - kTickLimitTolerance) return refuse(out, {{axis, t, -1., 1.}}), false;
                    continue;
                }
                if (hi < kOpen) limits_.push_back({axis, t, 1., hi - path[axis][t]});
                if (lo > -kOpen) limits_.push_back({axis, t, -1., path[axis][t] - lo});
            }
        for (const TickProblem::Cut& cut : task.cuts)
            limits_.push_back({0, static_cast<int>(cut.tick), 1., -cut.least, TickLimit::cut,
                               {-cut.normal[0], -cut.normal[1], 0., 0.}});
        if (task.level) {
            const auto& [aim, coast] = task.level->goal;
            limits_.push_back({0, n, 1., coast_value(task, task.level->goal, path) - task.level->least,
                               TickLimit::level, {-aim[0], -aim[0] * coast, -aim[1], -aim[1] * coast}});
        }
        const int m = static_cast<int>(limits_.size());
        on_push_.assign(n, {0, 0});
        free_.assign(n, 1);
        for (int t = 0; t < n; ++t) free_[t] = task.radius[t] > 1e-12;
        sweep_.size(n);
        for (auto* v : {&dx_, &x1_, &x2_, &xr_, &rx_, &g_}) v->assign(n, {0, 0});
        for (auto* v : {&s_, &z_, &ds_, &dz_, &z1_, &z2_, &zr_, &rz_, &q_, &gx_}) v->assign(m, 0);
        for (auto* v : {&S_, &Z_, &dS_, &dZ_, &Z1_, &Z2_, &Zr_, &Rz_, &Q_}) v->assign(n, {0, 0, 0});
        H_.assign(n, {0, 0, 0}), w_.assign(n, {1, 0, 0});
        for (auto* v : {&eta2_, &s_minor_, &z_minor_}) v->assign(n, 1);
        for (int axis = 0; axis < 2; ++axis) D_[axis].assign(n + 1, 0), d_[axis].assign(n + 1, 0), place_[axis].assign(n + 1, 0);
        return true;
    }

    TickAnswer rounds(const Task& task) {
        TickAnswer out;
        const int n = task.n;
        const int m = static_cast<int>(limits_.size());
        x_.assign(n, {0, 0}), s_.assign(m, 1), z_.assign(m, 1);
        S_.assign(n, {1, 0, 0}), Z_.assign(n, {1, 0, 0});
        const std::array<double, 4> cost{-task.aim[0], -task.aim[0] * task.coast, -task.aim[1],
                                         -task.aim[1] * task.coast};  // minimized
        double tau = 1, kappa = 1;
        int cones = m + 1;
        for (int t = 0; t < n; ++t) cones += free_[t];
        const double base = coast_value(task, {task.aim, task.coast}, coast_path(task));

        for (int round = 0; round < kMostRounds; ++round) {
            out.rounds = round;
            // Residuals.
            const double cx = positions(task, x_, cost);
            double hz = 0, sz = tau * kappa, broken = 0;  // broken: the pushes' worst violation, times tau
            for (int i = 0; i < m; ++i) {
                rz_[i] = s_[i] + gx_[i] - limits_[i].bound * tau;
                hz += limits_[i].bound * z_[i];
                sz += s_[i] * z_[i];
                broken = std::max(broken, rz_[i] - s_[i]);
            }
            for (int t = 0; t < n; ++t) {
                if (!free_[t]) continue;
                Rz_[t] = {S_[t][0] - task.radius[t] * tau, S_[t][1] - x_[t][0], S_[t][2] - x_[t][1]};
                hz += task.radius[t] * Z_[t][0];
                for (int k = 0; k < 3; ++k) sz += S_[t][k] * Z_[t][k];
                broken = std::max(broken, std::sqrt(x_[t][0] * x_[t][0] + x_[t][1] * x_[t][1]) - task.radius[t] * tau);
            }
            adjoint(task, z_, Z_, cost, tau, rx_);
            adjoint(task, z_, Z_, cost, 0., g_);
            // Weak duality with the disks taken whole: any z >= 0 bounds what pushes inside the disks can reach, so
            // both proofs hold without a converged dual.
            double none = 0, bound = 0, weight = 0;
            for (int i = 0; i < m; ++i) {
                none += limits_[i].bound * z_[i];
                weight += (1 + std::abs(limits_[i].bound)) * z_[i];
            }
            bound = none;
            for (int t = 0; t < n; ++t) {
                if (!free_[t]) continue;
                none += task.radius[t] * length(g_[t][0] + Z_[t][1], g_[t][1] + Z_[t][2]);
                bound += task.radius[t] * length(rx_[t][0] + Z_[t][1], rx_[t][1] + Z_[t][2]);
            }
            const bool found = out.verdict == TickVerdict::feasible;
            if (!found && none < -kSure * weight) return refuse(out, weights());
            const double rt = kappa + cx + hz;
            const double gap = (bound + cx) / tau;  // minimum >= -bound / tau
            // The point proven closest to the best so far; the answer if the rounds stall short of gap_wanted.
            if (std::isfinite(cx) && broken < kTickLimitTolerance * tau && (!found || gap < out.gap)) {
                accept(out, tau);
                out.value = base - cx / tau;
                out.gap = gap;
                if (gap < task.gap_wanted) return out;
            }
            const double mu = sz / cones;
            if (!(mu > 0) || !std::isfinite(mu)) break;

            scale(task);
            sweep_.factor(task.friction, H_, D_, free_, E_, stops_);
            // Both constant and affine right-hand sides, then the corrected one.
            for (int i = 0; i < m; ++i) q_[i] = limits_[i].bound;
            for (int t = 0; t < n; ++t) Q_[t] = {task.radius[t], 0, 0};
            for (auto& r : g_) r = {0, 0};
            system(task, g_, cost, 1., x1_, z1_, Z1_);
            const double h1 = dot(task, x1_, z1_, Z1_, cost);
            const double below = h1 - kappa / tau;
            auto direction = [&](double keep, double dk) {
                for (int t = 0; t < n; ++t) g_[t] = {keep * rx_[t][0], keep * rx_[t][1]};
                system(task, g_, cost, 0., x2_, z2_, Z2_);
                const double dt = (-keep * rt + dk / tau - dot(task, x2_, z2_, Z2_, cost)) / below;
                for (int t = 0; t < n; ++t)
                    for (int k = 0; k < 2; ++k) dx_[t][k] = x2_[t][k] + dt * x1_[t][k];
                positions(task, dx_, cost);
                for (int i = 0; i < m; ++i) {
                    dz_[i] = z2_[i] + dt * z1_[i];
                    ds_[i] = -keep * rz_[i] - gx_[i] + limits_[i].bound * dt;
                }
                for (int t = 0; t < n; ++t) {
                    if (!free_[t]) continue;
                    for (int k = 0; k < 3; ++k) dZ_[t][k] = Z2_[t][k] + dt * Z1_[t][k];
                    dS_[t] = {-keep * Rz_[t][0] + task.radius[t] * dt, -keep * Rz_[t][1] + dx_[t][0],
                              -keep * Rz_[t][2] + dx_[t][1]};
                }
                return dt;
            };
            for (int i = 0; i < m; ++i) q_[i] = -rz_[i] + s_[i];
            for (int t = 0; t < n; ++t)
                for (int k = 0; k < 3; ++k) Q_[t][k] = -Rz_[t][k] + S_[t][k];
            double dt = direction(1., kappa * tau);
            double dk = -kappa - kappa * dt / tau;
            const double a = step(tau, dt, kappa, dk);
            const double sigma = std::pow(1 - a, 3), keep = 1 - sigma;
            for (int i = 0; i < m; ++i) q_[i] = -keep * rz_[i] + s_[i] + (ds_[i] * dz_[i] - sigma * mu) / z_[i];
            for (int t = 0; t < n; ++t) {
                if (!free_[t]) continue;
                const Vec u = corrector(t, sigma * mu);
                for (int k = 0; k < 3; ++k) Q_[t][k] = -keep * Rz_[t][k] + u[k];
            }
            const double both = kappa * tau + dt * dk - sigma * mu;
            dt = direction(keep, both);
            dk = (-both - kappa * dt) / tau;
            const double size = std::min(1., 0.99 * step(tau, dt, kappa, dk));
            if (!(size > 1e-10)) break;
            for (int t = 0; t < n; ++t) {
                for (int k = 0; k < 2; ++k) x_[t][k] += size * dx_[t][k];
                if (free_[t])
                    for (int k = 0; k < 3; ++k) S_[t][k] += size * dS_[t][k], Z_[t][k] += size * dZ_[t][k];
            }
            for (int i = 0; i < m; ++i) s_[i] += size * ds_[i], z_[i] += size * dz_[i];
            tau += size * dt;
            kappa += size * dk;
        }
        return out;
    }

    using Vec = std::array<double, 3>;
    static constexpr double kMostRoom = .05;

    static TickAnswer& refuse(TickAnswer& out, std::vector<TickProofTerm> proof) {
        out.verdict = TickVerdict::infeasible;
        out.proof = std::move(proof);
        return out;
    }

    TickAnswer& accept(TickAnswer& out, double tau = 1.) const {  // the pushes x_ / tau
        out.verdict = TickVerdict::feasible;
        out.pushes.resize(x_.size());
        for (std::size_t t = 0; t < x_.size(); ++t) out.pushes[t] = {x_[t][0] / tau, x_[t][1] / tau};
        return out;
    }

    std::vector<TickProofTerm> weights() const {
        std::vector<TickProofTerm> out;
        for (std::size_t i = 0; i < limits_.size(); ++i)
            if (z_[i] > 0)
                out.push_back({limits_[i].axis, limits_[i].state, limits_[i].sign, z_[i], limits_[i].kind});
        return out;
    }

    // Each limit's sign * position under the pushes alone, and the end cost.
    double positions(const Task& task, const std::vector<std::array<double, 2>>& push, const std::array<double, 4>& cost) {
        // Both axes in one pass: each is a chain of dependent operations, and the two overlap.
        double x = 0, u = 0, z = 0, w = 0;
        for (int t = 0; t < task.n; ++t) {
            const double mx = u + push[t][0], mz = w + push[t][1], f = task.friction[t];
            x += mx, z += mz;
            u = f * mx, w = f * mz;
            if (stops_.any) {
                if (stops_.at[0][t]) unstopped_[0][t] = x, x = u = 0.;
                if (stops_.at[1][t]) unstopped_[1][t] = z, z = w = 0.;
            }
            place_[0][t + 1] = x, place_[1][t + 1] = z;
        }
        for (std::size_t i = 0; i < limits_.size(); ++i)
            switch (const Limit& l = limits_[i]; l.kind) {
            case TickLimit::position: gx_[i] = l.sign * place_[l.axis][l.state]; break;
            case TickLimit::cut: gx_[i] = l.along[0] * push[l.state][0] + l.along[1] * push[l.state][1]; break;
            case TickLimit::stop: gx_[i] = l.sign * unstopped_[l.axis][l.state]; break;
            case TickLimit::level:
                gx_[i] = l.along[0] * x + l.along[1] * u + l.along[2] * z + l.along[3] * w;
            }
        double out = cost[0] * x + cost[1] * u + cost[2] * z + cost[3] * w;
        for (std::size_t t = 0; t < task.pull.size(); ++t)
            out -= task.pull[t][0] * push[t][0] + task.pull[t][1] * push[t][1];
        return out;
    }

    // A linear term per limit, gathered on the states, the pushes and the end.
    void clear_loads() {
        for (int axis = 0; axis < 2; ++axis) std::fill(d_[axis].begin(), d_[axis].end(), 0.);
        if (stops_.any)
            for (std::vector<double>& l : stops_.load) std::fill(l.begin(), l.end(), 0.);
        for (auto& p : on_push_) p = {0, 0};
        on_end_ = {};
    }
    void load(const Limit& l, double by) {
        switch (l.kind) {
        case TickLimit::position: d_[l.axis][l.state] += l.sign * by; break;
        case TickLimit::stop: stops_.load[l.axis][l.state] += l.sign * by; break;
        case TickLimit::cut:
            for (int k = 0; k < 2; ++k) on_push_[l.state][k] += l.along[k] * by;
            break;
        case TickLimit::level:
            for (int k = 0; k < 4; ++k) on_end_[k] += l.along[k] * by;
        }
    }

    // G'z + scale * c, in push space.
    void adjoint(const Task& task, const std::vector<double>& z, const std::vector<Vec>& Z,
                 const std::array<double, 4>& cost, double scale, std::vector<std::array<double, 2>>& out) {
        clear_loads();
        for (std::size_t i = 0; i < limits_.size(); ++i) load(limits_[i], z[i]);
        for (std::size_t t = 0; t < task.pull.size(); ++t)
            for (int k = 0; k < 2; ++k) on_push_[t][k] -= scale * task.pull[t][k];
        double px = scale * cost[0] + on_end_[0] + d_[0][task.n], vx = scale * cost[1] + on_end_[1];
        double pz = scale * cost[2] + on_end_[2] + d_[1][task.n], vz = scale * cost[3] + on_end_[3];
        for (int t = task.n - 1; t >= 0; --t) {
            if (stops_.any) {
                if (stops_.at[0][t]) px = stops_.load[0][t], vx = 0.;
                if (stops_.at[1][t]) pz = stops_.load[1][t], vz = 0.;
            }
            vx = px + task.friction[t] * vx, vz = pz + task.friction[t] * vz;
            out[t] = {vx + on_push_[t][0] - (free_[t] ? Z[t][1] : 0.), vz + on_push_[t][1] - (free_[t] ? Z[t][2] : 0.)};
            px += d_[0][t], pz += d_[1][t];
        }
    }

    // NT scaling of every cone and the sweep's weights.
    void scale(const Task& task) {
        for (int axis = 0; axis < 2; ++axis) std::fill(D_[axis].begin(), D_[axis].end(), 0.);
        E_ = {};
        if (stops_.any)
            for (std::vector<double>& w : stops_.weight) std::fill(w.begin(), w.end(), 0.);
        for (std::size_t i = 0; i < limits_.size(); ++i) {
            const Limit& l = limits_[i];
            if (l.kind == TickLimit::position) D_[l.axis][l.state] += z_[i] / s_[i];
            if (l.kind == TickLimit::stop) stops_.weight[l.axis][l.state] += z_[i] / s_[i];
            if (l.kind == TickLimit::level)
                for (int k = 0; k < 4; ++k) E_[k] = std::sqrt(z_[i] / s_[i]) * l.along[k];
        }
        for (int t = 0; t < task.n; ++t) {
            if (!free_[t]) continue;
            const Vec &s = S_[t], &z = Z_[t];
            s_minor_[t] = minor(s), z_minor_[t] = minor(z);
            const double sj = std::sqrt(s_minor_[t]), zj = std::sqrt(z_minor_[t]);
            const double si = 1 / sj, zi = 1 / zj;
            const double x = 1 / std::sqrt(2 * (1 + inner(s, z) * si * zi));
            w_[t] = {x * (s[0] * si + z[0] * zi), x * (s[1] * si - z[1] * zi), x * (s[2] * si - z[2] * zi)};
            eta2_[t] = sj * zi;
            const double e = zj * si, a = w_[t][1], b = w_[t][2];
            H_[t] = {e * (1 + 2 * a * a), e * 2 * a * b, e * (1 + 2 * b * b)};
        }
        for (std::size_t i = 0; i < limits_.size(); ++i) {
            const Limit& l = limits_[i];
            if (l.kind != TickLimit::cut) continue;
            const double w = z_[i] / s_[i];
            H_[l.state][0] += w * l.along[0] * l.along[0];
            H_[l.state][1] += w * l.along[0] * l.along[1];
            H_[l.state][2] += w * l.along[1] * l.along[1];
        }
    }

    static double inner(const Vec& a, const Vec& b) { return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]; }

    static double length(double x, double z) { return std::sqrt(x * x + z * z); }

    static double minor(const Vec& v) {
        const double r = length(v[1], v[2]);
        return std::max((v[0] - r) * (v[0] + r), 1e-300);
    }

    Vec inverse_square(int t, const Vec& v) const {  // W^-2 v
        const Vec& w = w_[t];
        const double p = 2 * (w[0] * v[0] - w[1] * v[1] - w[2] * v[2]), e = 1 / eta2_[t];
        return {e * (p * w[0] - v[0]), e * (-p * w[1] + v[1]), e * (-p * w[2] + v[2])};
    }

    Vec times(int t, const Vec& v, bool inverse) const {  // W v or W^-1 v
        const double s = inverse ? -1 : 1, e = inverse ? 1 / std::sqrt(eta2_[t]) : std::sqrt(eta2_[t]);
        const Vec& w = w_[t];
        const double p = s * (w[1] * v[1] + w[2] * v[2]);
        const double q = v[0] + p / (1 + w[0]);
        return {e * (w[0] * v[0] + p), e * (v[1] + s * q * w[1]), e * (v[2] + s * q * w[2])};
    }

    // W (lambda \ (lambda o lambda + (W^-1 ds) o (W dz) - target e)).
    Vec corrector(int t, double target) const {
        const Vec l = times(t, Z_[t], false), a = times(t, dS_[t], true), b = times(t, dZ_[t], false);
        const Vec d{l[0] * l[0] + l[1] * l[1] + l[2] * l[2] + a[0] * b[0] + a[1] * b[1] + a[2] * b[2] - target,
                    2 * l[0] * l[1] + a[0] * b[1] + b[0] * a[1], 2 * l[0] * l[2] + a[0] * b[2] + b[0] * a[2]};
        const double p = (l[0] * d[0] - l[1] * d[1] - l[2] * d[2]) / minor(l);
        return times(t, {p, (d[1] - p * l[1]) / l[0], (d[2] - p * l[2]) / l[0]}, false);
    }

    // G'z = -linear - scale c and G x - W^2 z = q; with refine_ solved again for what rounding left over.
    void system(const Task& task, std::vector<std::array<double, 2>>& linear, const std::array<double, 4>& cost,
                double scale, std::vector<std::array<double, 2>>& x, std::vector<double>& z, std::vector<Vec>& Z) {
        if (!refine_) return reduced(task, linear, cost, scale, x, z, Z);
        linear0_ = linear, q0_ = q_, Q0_ = Q_;
        reduced(task, linear, cost, scale, x, z, Z);  // leaves gx_ at x
        for (std::size_t i = 0; i < limits_.size(); ++i) q_[i] = q0_[i] - (gx_[i] - s_[i] / z_[i] * z[i]);
        for (int t = 0; t < task.n; ++t) {
            if (!free_[t]) continue;
            const Vec w = times(t, times(t, Z[t], false), false);  // W^2 Z
            Q_[t] = {Q0_[t][0] + w[0], Q0_[t][1] + x[t][0] + w[1], Q0_[t][2] + x[t][1] + w[2]};
        }
        adjoint(task, z, Z, cost, scale, linear);
        for (int t = 0; t < task.n; ++t)
            for (int k = 0; k < 2; ++k) linear[t][k] = free_[t] ? linear[t][k] + linear0_[t][k] : 0.;
        reduced(task, linear, cost, 0., xr_, zr_, Zr_);
        for (int t = 0; t < task.n; ++t) {
            if (!free_[t]) continue;
            for (int k = 0; k < 2; ++k) x[t][k] += xr_[t][k];
            for (int k = 0; k < 3; ++k) Z[t][k] += Zr_[t][k];
        }
        for (std::size_t i = 0; i < limits_.size(); ++i) z[i] += zr_[i];
        q_ = q0_, Q_ = Q0_;
    }

    // One solve of `system`: the cones' unknowns eliminated, the pushes from the sweep.
    void reduced(const Task& task, std::vector<std::array<double, 2>>& linear, const std::array<double, 4>& cost,
                 double scale, std::vector<std::array<double, 2>>& x, std::vector<double>& z, std::vector<Vec>& Z) {
        clear_loads();
        for (std::size_t i = 0; i < limits_.size(); ++i) load(limits_[i], -q_[i] * z_[i] / s_[i]);
        for (std::size_t t = 0; t < task.pull.size(); ++t)
            for (int k = 0; k < 2; ++k) on_push_[t][k] -= scale * task.pull[t][k];
        for (int t = 0; t < task.n; ++t)
            for (int k = 0; k < 2; ++k) linear[t][k] += on_push_[t][k];
        for (int t = 0; t < task.n; ++t) {
            if (!free_[t]) continue;
            const Vec y = inverse_square(t, Q_[t]);
            linear[t][0] += y[1];
            linear[t][1] += y[2];
        }
        std::array<double, 4> end = on_end_;
        for (int k = 0; k < 4; ++k) end[k] += scale * cost[k];
        sweep_.solve(task.friction, linear, d_, end, free_, x, stops_);
        positions(task, x, cost);
        for (std::size_t i = 0; i < limits_.size(); ++i) z[i] = (gx_[i] - q_[i]) * z_[i] / s_[i];
        for (int t = 0; t < task.n; ++t)
            if (free_[t]) Z[t] = inverse_square(t, {-Q_[t][0], -x[t][0] - Q_[t][1], -x[t][1] - Q_[t][2]});
    }

    double dot(const Task& task, const std::vector<std::array<double, 2>>& x, const std::vector<double>& z,
               const std::vector<Vec>& Z, const std::array<double, 4>& cost) {
        double out = positions(task, x, cost);
        for (std::size_t i = 0; i < limits_.size(); ++i) out += limits_[i].bound * z[i];
        for (int t = 0; t < task.n; ++t)
            if (free_[t]) out += task.radius[t] * Z[t][0];
        return out;
    }

    // The largest steps that keep every slack, or every weight, and the extra v + step dv in its cone; after `scale`.
    double slack_step(double v, double dv) const { return reach(v, dv, s_, ds_, S_, dS_, s_minor_); }
    double weight_step(double v, double dv) const { return reach(v, dv, z_, dz_, Z_, dZ_, z_minor_); }

    // Works on 1 / step, so no sign needs a branch: which value limits the step is unpredictable. For a disk that is
    // the root of c / step^2 + 2 b / step + a = 0, written so that nothing cancels.
    double reach(double v, double dv, const std::vector<double>& a, const std::vector<double>& da,
                 const std::vector<Vec>& A, const std::vector<Vec>& dA, const std::vector<double>& minors) const {
        double most = std::max(1e-10, -dv / v);
        for (std::size_t i = 0; i < a.size(); ++i) most = std::max(most, -da[i] / a[i]);
        for (std::size_t t = 0; t < A.size(); ++t) {
            if (!free_[t]) continue;
            const Vec &p = A[t], &d = dA[t];
            const double aa = d[0] * d[0] - d[1] * d[1] - d[2] * d[2], b = p[0] * d[0] - p[1] * d[1] - p[2] * d[2];
            const double c = minors[t], r = std::sqrt(std::max(0., b * b - aa * c));
            most = std::max(most, (b > 0 ? -aa : r - b) / (b > 0 ? b + r : c));
        }
        return 1 / most;
    }

    double step(double tau, double dt, double kappa, double dk) const {
        return std::min({1., slack_step(tau, dt), weight_step(kappa, dk)});
    }

    bool refine_ = false;
    double dtop_ = 0, dtopz_ = 0;
    Sweep sweep_;
    std::vector<Limit> limits_;
    std::vector<char> free_;
    std::vector<std::array<double, 2>> x_, dx_, x1_, x2_, xr_, rx_, g_, linear0_;
    std::vector<double> s_, z_, ds_, dz_, z1_, z2_, zr_, rz_, q_, q0_, gx_;
    std::vector<Vec> S_, Z_, dS_, dZ_, Z1_, Z2_, Zr_, Rz_, Q_, Q0_, w_;
    std::vector<double> eta2_, s_minor_, z_minor_;
    std::vector<std::array<double, 3>> H_;
    std::array<std::vector<double>, 2> D_, d_, place_;
    Stops stops_;
    std::array<std::vector<double>, 2> unstopped_;  // per tick with a stop: the position its move would have reached
    std::vector<std::array<double, 2>> on_push_;
    std::array<double, 4> on_end_{}, E_{};
};

}  // namespace

TickAnswer solve_ticks(const TickProblem& problem) {
    static thread_local InteriorPoint solver;  // keeps its buffers between solves
    return solver.solve(Task(problem));
}

bool proves_impossible(const TickProblem& problem, const std::vector<TickProofTerm>& proof) {
    const Task task(problem);
    const auto n = static_cast<std::size_t>(task.n);
    // The weights on each state's position and on where a stopped tick would have ended.
    static thread_local std::array<std::vector<double>, 2> on_state, on_reach, on_push;
    for (std::size_t a = 0; a < 2; ++a) on_state[a].assign(n + 1, 0.), on_reach[a].assign(n, 0.), on_push[a].assign(n, 0.);
    double over = 0., size = 0.;  // the least the weighted sum can be over what the limits allow; all its terms
    const auto add = [&](double term) { over += term, size += std::abs(term); };
    for (const TickProofTerm& term : proof) {
        const auto a = static_cast<std::size_t>(term.axis), s = static_cast<std::size_t>(term.state);
        if (term.limit == TickLimit::position && s <= n) {
            const double limit = (term.sign > 0 ? task.high : task.low)[a][s];
            if (std::isinf(limit)) continue;
            on_state[a][s] += term.weight * term.sign;
            add(-term.weight * term.sign * limit);
        } else if (term.limit == TickLimit::stop && s < n) {
            const TickProblem::Stop* stop = task.stop(term.axis, static_cast<int>(s));
            if (!stop) continue;
            const bool least = (stop->direction > 0) == (term.sign < 0);
            if (!least && std::isinf(stop->most)) continue;
            on_reach[a][s] += term.weight * term.sign;
            add(-term.weight * term.sign * (stop->plane + stop->direction * (least ? stop->past : stop->most)));
        }
    }
    // Backward over the ticks: what a unit of position and of speed there is worth to the sum.
    for (std::size_t a = 0; a < 2; ++a) {
        double position = on_state[a][n], speed = 0.;
        for (std::size_t t = n; t-- > 0;) {
            if (const TickProblem::Stop* stop = task.stop(static_cast<int>(a), static_cast<int>(t))) {
                add(position * stop->plane);  // from the wall on, at rest
                position = on_reach[a][t], speed = 0.;
            }
            speed = position + task.friction[t] * speed;
            on_push[a][t] = speed;
            position += on_state[a][t];
        }
        add(speed * task.velocity[a]);
    }
    for (std::size_t t = 0; t < n; ++t) add(-task.radius[t] * std::hypot(on_push[0][t], on_push[1][t]));
    return over > kSure * size;
}

}  // namespace pkc
