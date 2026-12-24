// The tick-by-tick solver of the disk relaxation.
//
// With p, v, a, f, m for position, velocity, push, friction and radius: p[t+1] = p[t] + v[t] + a[t], v[t+1] = f[t]
// (v[t] + a[t]) per axis, limits on p[t], |a[t]| <= m[t], maximize aim . (p[n] + coast v[n]). Every Newton system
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

// The problem with its tick count, and a zero aim for no goal.
struct Task {
    explicit Task(const TickProblem& p)
        : n(static_cast<int>(p.radius.size())), velocity(p.velocity), radius(p.radius), friction(p.friction),
          low(p.low), high(p.high) {
        if (p.goal) aim = p.goal->aim, coast = p.goal->coast;
    }
    int n;
    const std::array<double, 2>& velocity;
    const std::vector<double>&radius, &friction;
    const std::array<std::vector<double>, 2>&low, &high;
    std::array<double, 2> aim{};
    double coast = 0.;
};

// The shared sweeps: minimize sum of 1/2 a'Ha + g'a + 1/2 D p^2 + d p, plus a linear end term on [p, v].
class Sweep {
public:
    void size(int n) {
        n_ = n;
        inverse.resize(n);
        cross.resize(n);
        gain.resize(n);
        first.resize(n);
    }

    // H: per tick xx, xz, zz (a tick with free[t] false keeps its push at zero); D: per axis and state.
    void factor(const std::vector<double>& f, const std::vector<std::array<double, 3>>& H,
                const std::array<std::vector<double>, 2>& D, const std::vector<char>& free) {
        // The value's matrix: xx block (pp, pv, vv), zz block, and the xz block (pp, pv, vp, vv).
        double a = D[0][n_], b = 0, c = 0, d = D[1][n_], e = 0, g = 0, h = 0, i = 0, j = 0, k = 0;
        for (int t = n_ - 1; t >= 0; --t) {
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
                cross[t] = {X[0], X[1], X[2], X[3], Z[0], Z[1], Z[2], Z[3]};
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
               const std::vector<char>& free, std::vector<std::array<double, 2>>& push) {
        double px = end[0] + d[0][n_], vx = end[1], pz = end[2] + d[1][n_], vz = end[3];
        for (int t = n_ - 1; t >= 0; --t) {
            vx = px + f[t] * vx;
            vz = pz + f[t] * vz;
            if (free[t]) {
                const double rx = g[t][0] + vx, rz = g[t][1] + vz;
                const auto& I = inverse[t];
                const double kx = I[0] * rx + I[1] * rz, kz = I[1] * rx + I[2] * rz;
                first[t] = {kx, kz};
                const auto& S = cross[t];
                px -= S[0] * kx + S[4] * kz;
                vx -= S[1] * kx + S[5] * kz;
                pz -= S[2] * kx + S[6] * kz;
                vz -= S[3] * kx + S[7] * kz;
            }
            px += d[0][t];
            pz += d[1][t];
        }
        double x = 0, u = 0, z = 0, w = 0;
        for (int t = 0; t < n_; ++t) {
            double ax = 0, az = 0;
            if (free[t]) {
                const auto& G = gain[t];
                ax = -first[t][0] - G[0] * x - G[1] * u - G[2] * z - G[3] * w;
                az = -first[t][1] - G[4] * x - G[5] * u - G[6] * z - G[7] * w;
            }
            push[t] = {ax, az};
            const double mx = u + ax, mz = w + az;
            x += mx;
            z += mz;
            u = f[t] * mx;
            w = f[t] * mz;
        }
    }

private:
    int n_ = 0;
    std::vector<std::array<double, 3>> inverse;
    std::vector<std::array<double, 8>> cross, gain;
    std::vector<std::array<double, 2>> first;
};

struct Limit {  // sign * p[axis][state] <= bound, relative to the push-free path
    int axis, state;
    double sign, bound;
};

// The positions without any push.
std::array<std::vector<double>, 2> coast_path(const Task& task) {
    std::array<std::vector<double>, 2> out;
    for (int axis = 0; axis < 2; ++axis) {
        out[axis].assign(task.n + 1, 0.);
        double v = task.velocity[axis];
        for (int t = 0; t < task.n; ++t) {
            out[axis][t + 1] = out[axis][t] + v;
            v *= task.friction[t];
        }
    }
    return out;
}

// The goal's value without any push.
double coast_value(const Task& task, const std::array<std::vector<double>, 2>& path) {
    double out = 0;
    for (int axis = 0; axis < 2; ++axis) {
        double v = task.velocity[axis];
        for (int t = 0; t < task.n; ++t) v *= task.friction[t];
        out += task.aim[axis] * (path[axis][task.n] + task.coast * v);
    }
    return out;
}

// A homogeneous self-dual interior-point method with Nesterov-Todd scaling and Mehrotra's corrector: the method and
// the certificates of a general conic solver such as Clarabel, its linear systems solved by the sweep.
class InteriorPoint {
public:
    // Near impossible limits the scaling spans so many magnitudes that rounding stalls the rounds. Those few problems
    // are solved again with every linear solve refined, which costs 40% more.
    TickAnswer solve(const Task& task) {
        refine_ = false;
        TickAnswer plain = rounds(task);
        if (plain.verdict == TickVerdict::infeasible ||
            (plain.verdict == TickVerdict::feasible && plain.gap < kTickGapWanted))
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

private:
    TickAnswer rounds(const Task& task) {
        TickAnswer out;
        const int n = task.n;
        const bool goal = task.aim[0] != 0. || task.aim[1] != 0.;
        const auto path = coast_path(task);
        limits_.clear();
        for (int axis = 0; axis < 2; ++axis)
            for (int t = 0; t <= n; ++t) {
                const double lo = task.low[axis][t], hi = task.high[axis][t];
                if (t == 0) {
                    if (lo > kTickLimitTolerance) return refuse(out, {{axis, 0, -1., 1.}});
                    if (hi < -kTickLimitTolerance) return refuse(out, {{axis, 0, 1., 1.}});
                    continue;
                }
                if (lo > hi + kTickLimitTolerance) return refuse(out, {{axis, t, 1., 1.}, {axis, t, -1., 1.}});
                if (hi < kOpen) limits_.push_back({axis, t, 1., hi - path[axis][t]});
                if (lo > -kOpen) limits_.push_back({axis, t, -1., path[axis][t] - lo});
            }
        const int m = static_cast<int>(limits_.size());
        free_.assign(n, 1);
        for (int t = 0; t < n; ++t) free_[t] = task.radius[t] > 1e-12;
        sweep_.size(n);
        x_.assign(n, {0, 0}), s_.assign(m, 1), z_.assign(m, 1);
        S_.assign(n, {1, 0, 0}), Z_.assign(n, {1, 0, 0});
        for (auto* v : {&dx_, &x1_, &x2_, &xr_, &rx_, &g_}) v->assign(n, {0, 0});
        for (auto* v : {&ds_, &dz_, &z1_, &z2_, &zr_, &rz_, &q_, &gx_}) v->assign(m, 0);
        for (auto* v : {&dS_, &dZ_, &Z1_, &Z2_, &Zr_, &Rz_, &Q_}) v->assign(n, {0, 0, 0});
        H_.assign(n, {0, 0, 0}), w_.assign(n, {1, 0, 0}), eta2_.assign(n, 1);
        for (int axis = 0; axis < 2; ++axis) D_[axis].assign(n + 1, 0), d_[axis].assign(n + 1, 0);
        const std::array<double, 4> cost{-task.aim[0], -task.aim[0] * task.coast, -task.aim[1],
                                         -task.aim[1] * task.coast};  // minimized
        double tau = 1, kappa = 1;
        int cones = m + 1;
        for (int t = 0; t < n; ++t) cones += free_[t];
        const double base = coast_value(task, path);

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
                none += task.radius[t] * std::hypot(g_[t][0] + Z_[t][1], g_[t][1] + Z_[t][2]);
                bound += task.radius[t] * std::hypot(rx_[t][0] + Z_[t][1], rx_[t][1] + Z_[t][2]);
            }
            const bool found = out.verdict == TickVerdict::feasible;
            if (!found && none < -kSure * weight) {
                std::vector<TickProofTerm> proof;
                for (int i = 0; i < m; ++i)
                    if (z_[i] > 0) proof.push_back({limits_[i].axis, limits_[i].state, limits_[i].sign, z_[i]});
                return refuse(out, std::move(proof));
            }
            const double rt = kappa + cx + hz;
            const double gap = goal ? (bound + cx) / tau : 0.;  // minimum >= -bound / tau
            // The point proven closest to the best so far; the answer if the rounds stall short of kTickGapWanted.
            if (std::isfinite(cx) && broken < kTickLimitTolerance * tau && (!found || gap < out.gap)) {
                out.verdict = TickVerdict::feasible;
                out.pushes.resize(n);
                for (int t = 0; t < n; ++t) out.pushes[t] = {x_[t][0] / tau, x_[t][1] / tau};
                out.value = base - cx / tau;
                out.gap = gap;
                if (gap < kTickGapWanted) return out;
            }
            const double mu = sz / cones;
            if (!(mu > 0) || !std::isfinite(mu)) break;

            scale(task);
            sweep_.factor(task.friction, H_, D_, free_);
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
    static constexpr double kSure = 1e-10;  // a proof of no answer clears rounding by this share of its terms

    static TickAnswer refuse(TickAnswer& out, std::vector<TickProofTerm> proof) {
        out.verdict = TickVerdict::infeasible;
        out.proof = std::move(proof);
        return out;
    }

    // Each limit's sign * position under the pushes alone, and the end cost.
    double positions(const Task& task, const std::vector<std::array<double, 2>>& push, const std::array<double, 4>& cost) {
        double end[2][2];
        for (int axis = 0; axis < 2; ++axis) {
            place_[axis].resize(task.n + 1);
            double p = 0, v = 0;
            place_[axis][0] = 0;
            for (int t = 0; t < task.n; ++t) {
                const double move = v + push[t][axis];
                p += move;
                v = task.friction[t] * move;
                place_[axis][t + 1] = p;
            }
            end[axis][0] = p, end[axis][1] = v;
        }
        for (std::size_t i = 0; i < limits_.size(); ++i)
            gx_[i] = limits_[i].sign * place_[limits_[i].axis][limits_[i].state];
        return cost[0] * end[0][0] + cost[1] * end[0][1] + cost[2] * end[1][0] + cost[3] * end[1][1];
    }

    // G'z + scale * c, in push space.
    void adjoint(const Task& task, const std::vector<double>& z, const std::vector<Vec>& Z,
                 const std::array<double, 4>& cost, double scale, std::vector<std::array<double, 2>>& out) {
        for (int axis = 0; axis < 2; ++axis) std::fill(d_[axis].begin(), d_[axis].end(), 0.);
        for (std::size_t i = 0; i < limits_.size(); ++i) d_[limits_[i].axis][limits_[i].state] += limits_[i].sign * z[i];
        for (int axis = 0; axis < 2; ++axis) {
            double p = scale * cost[2 * axis] + d_[axis][task.n], v = scale * cost[2 * axis + 1];
            for (int t = task.n - 1; t >= 0; --t) {
                v = p + task.friction[t] * v;
                out[t][axis] = v - (free_[t] ? Z[t][1 + axis] : 0.);
                p += d_[axis][t];
            }
        }
    }

    // NT scaling of every cone and the sweep's weights.
    void scale(const Task& task) {
        for (int axis = 0; axis < 2; ++axis) std::fill(D_[axis].begin(), D_[axis].end(), 0.);
        for (std::size_t i = 0; i < limits_.size(); ++i) D_[limits_[i].axis][limits_[i].state] += z_[i] / s_[i];
        for (int t = 0; t < task.n; ++t) {
            if (!free_[t]) continue;
            const Vec &s = S_[t], &z = Z_[t];
            const double sj = std::sqrt(minor(s)), zj = std::sqrt(minor(z));
            const double g = std::sqrt((1 + (s[0] * z[0] + s[1] * z[1] + s[2] * z[2]) / (sj * zj)) / 2);
            const double x = 1 / (2 * g);
            w_[t] = {x * (s[0] / sj + z[0] / zj), x * (s[1] / sj - z[1] / zj), x * (s[2] / sj - z[2] / zj)};
            eta2_[t] = sj / zj;
            const double e = 1 / eta2_[t], a = w_[t][1], b = w_[t][2];
            H_[t] = {e * (1 + 2 * a * a), e * 2 * a * b, e * (1 + 2 * b * b)};
        }
    }

    static double minor(const Vec& v) {
        const double r = std::sqrt(v[1] * v[1] + v[2] * v[2]);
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
        for (int axis = 0; axis < 2; ++axis) std::fill(d_[axis].begin(), d_[axis].end(), 0.);
        for (std::size_t i = 0; i < limits_.size(); ++i)
            d_[limits_[i].axis][limits_[i].state] -= limits_[i].sign * q_[i] * z_[i] / s_[i];
        for (int t = 0; t < task.n; ++t) {
            if (!free_[t]) continue;
            const Vec y = inverse_square(t, Q_[t]);
            linear[t][0] += y[1];
            linear[t][1] += y[2];
        }
        const std::array<double, 4> end{scale * cost[0], scale * cost[1], scale * cost[2], scale * cost[3]};
        sweep_.solve(task.friction, linear, d_, end, free_, x);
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

    static double room(const Vec& v, const Vec& d) {  // the largest step keeping v + step d in the cone
        const double a = d[0] * d[0] - d[1] * d[1] - d[2] * d[2], b = v[0] * d[0] - v[1] * d[1] - v[2] * d[2];
        const double c = minor(v);
        double out = d[0] < 0 ? -v[0] / d[0] : 1e10;
        const double disc = b * b - a * c;
        if (disc < 0 || (a > 0 && b > 0)) return out;
        const double r = std::sqrt(disc), q = b >= 0 ? -(b + r) : -b + r;
        for (double root : {a != 0 ? q / a : 1e10, q != 0 ? c / q : 1e10})
            if (root > 0) out = std::min(out, root);
        return out;
    }

    double step(double tau, double dt, double kappa, double dk) const {
        double out = 1e10;
        if (dt < 0) out = std::min(out, -tau / dt);
        if (dk < 0) out = std::min(out, -kappa / dk);
        for (std::size_t i = 0; i < s_.size(); ++i) {
            if (ds_[i] < 0) out = std::min(out, -s_[i] / ds_[i]);
            if (dz_[i] < 0) out = std::min(out, -z_[i] / dz_[i]);
        }
        for (std::size_t t = 0; t < S_.size(); ++t)
            if (free_[t]) out = std::min({out, room(S_[t], dS_[t]), room(Z_[t], dZ_[t])});
        return std::min(out, 1.);
    }

    bool refine_ = false;
    Sweep sweep_;
    std::vector<Limit> limits_;
    std::vector<char> free_;
    std::vector<std::array<double, 2>> x_, dx_, x1_, x2_, xr_, rx_, g_, linear0_;
    std::vector<double> s_, z_, ds_, dz_, z1_, z2_, zr_, rz_, q_, q0_, gx_;
    std::vector<Vec> S_, Z_, dS_, dZ_, Z1_, Z2_, Zr_, Rz_, Q_, Q0_, w_;
    std::vector<double> eta2_;
    std::vector<std::array<double, 3>> H_;
    std::array<std::vector<double>, 2> D_, d_, place_;
};

}  // namespace

TickAnswer solve_ticks(const TickProblem& problem) {
    static thread_local InteriorPoint solver;  // keeps its buffers between solves
    return solver.solve(Task(problem));
}

}  // namespace pkc
