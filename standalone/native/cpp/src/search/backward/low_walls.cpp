// Whether the game keeps the plain move at a low wall, and the pushes with which it does.
#include "low_walls.hpp"

#include <algorithm>
#include <cmath>
#include <utility>

namespace pkc::backward {
namespace {

constexpr int kMostSolves = 40;     // of one list: what isn't settled by then stays open
constexpr double kRound = 1e-7;     // the rule holds with this much to spare, against rounding
constexpr double kSameShare = 1e-3, kSameRatio = 1e-6;  // ranges this small aren't cut any more

// A sum over the pushes.
struct Linear {
    Pushes by;
    double plus = 0.;
    double at(const Pushes& p) const {
        double out = plus;
        for (std::size_t t = 0; t < p.size(); ++t) out += by[t][0] * p[t][0] + by[t][1] * p[t][1];
        return out;
    }
};
Linear mix(const Linear& x, double u, const Linear& y, double v) {
    Linear out{x.by, u * x.plus + v * y.plus};
    for (std::size_t t = 0; t < out.by.size(); ++t)
        for (std::size_t a = 0; a < 2; ++a) out.by[t][a] = u * x.by[t][a] + v * y.by[t][a];
    return out;
}
Linear past(const Linear& x, double plane, double direction) {
    Linear out = mix(x, direction, x, 0.);
    out.plus -= direction * plane;
    return out;
}

// Where the player is on an axis at a state, counted from the origin. `past_the_wall`: as if the tick right before it met none.
Linear place_at(const TickProblem& p, std::size_t axis, std::size_t state, bool past_the_wall) {
    Linear out{Pushes(p.radius.size(), {0., 0.}), 0.};
    std::size_t from = 0;  // what came before the last wall met doesn't count
    for (const TickProblem::Stop& s : p.stops) {
        const auto behind = static_cast<std::size_t>(s.tick) + 1;
        if (s.axis == static_cast<int>(axis) && behind <= state - (past_the_wall ? 1 : 0) && behind > from) from = behind, out.plus = s.plane;
    }
    double moves = 0.;  // how far a push on tick t has moved the player by then
    for (std::size_t t = state; t-- > from;) {
        moves = 1. + (t + 1 < state ? p.friction[t] * moves : 0.);
        out.by[t][axis] = moves;
    }
    return out;
}

// The game keeps the plain move where past_tall * sum_z >= past_low * sum_x (z: the axis along the low wall).
struct Rule {
    Linear past_tall, past_low, sum_z, sum_x;
    struct At {
        double past_tall, past_low, sum_z, sum_x;
        double spare() const { return past_tall * sum_z - past_low * sum_x; }
    };
    At at(const Pushes& p) const { return {past_tall.at(p), past_low.at(p), sum_z.at(p), sum_x.at(p)}; }
    // How `spare` changes with the pushes around there.
    Linear up(const At& f) const { return mix(mix(past_tall, f.sum_z, sum_z, f.past_tall), 1., mix(past_low, f.sum_x, sum_x, f.past_low), -1.); }
};

Rule rule_of(const TickProblem& p, const std::array<double, 2>& origin, const PlaceMove::Hit& h, const PlaceMove::Hit::Lifted& lifted, std::size_t tick) {
    const auto a = static_cast<std::size_t>(h.axis), b = 1 - a;
    const double way = h.direction, along = lifted.direction;
    const double low = h.plane - origin[a], tall = lifted.beside - origin[b];
    const Linear before = place_at(p, a, tick, false);
    const Linear wanted = lifted.behind ? Linear{Pushes(p.radius.size(), {0., 0.}), *lifted.behind - origin[a]} : place_at(p, a, tick + 1, true);
    const Linear beside = place_at(p, b, tick, false), ends = place_at(p, b, tick + 1, false);
    Rule out;
    out.past_tall = past(ends, tall, along);
    out.past_low = past(wanted, low, way);
    out.sum_z = past(mix(ends, 1., beside, -2.), -tall, along);
    out.sum_x = past(mix(wanted, 1., before, -2.), -low, way);
    return out;
}

// From `p` on the way to `q`, where the rule has the most to spare.
Pushes best_between(const Rule& rule, const Pushes& p, const Pushes& q) {
    const Rule::At x = rule.at(p), y = rule.at(q);
    const double tall = y.past_tall - x.past_tall, low = y.past_low - x.past_low, z = y.sum_z - x.sum_z, w = y.sum_x - x.sum_x;
    const double square = tall * z - low * w, slope = x.past_tall * z + x.sum_z * tall - x.past_low * w - x.sum_x * low;
    const auto gains = [&](double share) { return (square * share + slope) * share; };
    double best = gains(1.) > 0. ? 1. : 0.;
    if (square < 0.)
        if (const double top = std::clamp(-slope / (2. * square), 0., 1.); gains(top) > gains(best)) best = top;
    Pushes out = p;
    for (std::size_t t = 0; t < out.size(); ++t)
        for (std::size_t a = 0; a < 2; ++a) out[t][a] += best * (q[t][a] - p[t][a]);
    return out;
}

class Settling {
public:
    Settling(ListProblem problem, const Arrival& arrival, std::vector<Rule> rules) : problem_(std::move(problem)), arrival_(arrival), rules_(std::move(rules)) {}

    Unstepped run(Pushes pushes) {
        if (keeps(pushes)) return {std::move(pushes), false, 0};
        for (const Rule& rule : rules_) {
            if (rule.at(pushes).spare() >= kRound) continue;
            if (Unstepped out = over_all_ratios(rule, pushes); out.pushes || out.none) return out;
        }
        return {std::nullopt, false, solves_};
    }

private:
    bool keeps(const Pushes& p) const {
        return std::all_of(rules_.begin(), rules_.end(), [&](const Rule& r) { return r.at(p).spare() >= kRound; });
    }

    // The most `of` can be, or more, and the pushes that bring it there. No pushes: not solved.
    struct Most {
        double value = kOpen;
        Pushes pushes;
    };
    Most most(const Linear& of) {
        ++solves_;
        problem_.ticks.pull = of.by;
        TickAnswer answer = solve_list(problem_, arrival_);
        if (answer.verdict == TickVerdict::infeasible) return {-kOpen, {}};
        if (answer.verdict != TickVerdict::feasible) return {};
        return {of.at(answer.pushes) + answer.gap, std::move(answer.pushes)};
    }

    // Pushes that meet both of what every ratio from `a` to `b` asks for.
    struct Met {
        std::optional<Pushes> pushes;
        bool none = false;  // proven
    };
    Met meets_both(const Rule& rule, double a, double b) {
        const Linear first = mix(rule.past_tall, 1., rule.past_low, -a), second = std::isinf(b) ? rule.sum_z : mix(rule.sum_z, b, rule.sum_x, -1.);
        // One of the two holds everywhere at the ends of the ratios, so there the other alone is asked.
        double low = 0., high = 1., share = std::isinf(b) ? 1. : a == 0. ? 0. : .5;  // of `first` in the mix
        std::optional<Pushes> with_second, with_first;
        for (; solves_ < kMostSolves && high - low >= kSameShare; share = (low + high) / 2.) {
            const Most mixed = most(mix(first, share, second, 1. - share));
            if (mixed.value < 0.) return {std::nullopt, true};
            if (mixed.pushes.empty()) break;
            const double one = first.at(mixed.pushes), two = second.at(mixed.pushes);
            if ((one >= 0. && two >= 0.) || keeps(mixed.pushes)) return {mixed.pushes};
            (one < 0. ? with_second : with_first) = mixed.pushes;
            (one < 0. ? low : high) = share;
            if (!with_second || !with_first) continue;
            // On the way between the two, where the first begins to hold, the second may still.
            const double from = first.at(*with_second), to = first.at(*with_first), at = to > from ? -from / (to - from) : 0.;
            Pushes between = *with_second;
            for (std::size_t t = 0; t < between.size(); ++t)
                for (std::size_t k = 0; k < 2; ++k) between[t][k] += at * ((*with_first)[t][k] - between[t][k]);
            if (second.at(between) >= 0.) return {std::move(between)};
        }
        return {};
    }

    Unstepped over_all_ratios(const Rule& rule, const Pushes& first) {
        std::vector<std::array<double, 2>> ranges{{0., kOpen}};
        bool whole = true;
        while (!ranges.empty()) {
            const auto [a, b] = ranges.back();
            ranges.pop_back();
            Met met = whole ? Met{first} : meets_both(rule, a, b);
            whole = false;
            if (met.none) continue;
            if (!met.pushes) return {std::nullopt, false, solves_};
            if (keeps(*met.pushes)) return {std::move(met.pushes), false, solves_};
            for (int k = 0; k < 2 && solves_ < kMostSolves; ++k) {  // from there to where the rule has more to spare
                const Rule::At here = rule.at(*met.pushes);
                const Pushes to = most(rule.up(here)).pushes;
                if (to.empty()) break;
                Pushes next = best_between(rule, *met.pushes, to);
                if (rule.at(next).spare() < here.spare() + 1e-9) break;
                met.pushes = std::move(next);
                if (keeps(*met.pushes)) return {std::move(met.pushes), false, solves_};
            }
            if (solves_ >= kMostSolves || b - a < kSameRatio) return {std::nullopt, false, solves_};
            // Between what this path has (past_tall / past_low) and what it would need (sum_x / sum_z), so neither half allows it.
            const Rule::At f = rule.at(*met.pushes);
            double cut = std::sqrt(std::max(f.past_tall, 1e-9) / std::max(f.past_low, 1e-9) * std::max(f.sum_x, 1e-9) / std::max(f.sum_z, 1e-9));
            if (!(cut > a && cut < b)) cut = std::isinf(b) ? 2. * a + 1. : (a + b) / 2.;
            ranges.push_back({cut, b}), ranges.push_back({a, cut});
        }
        return {std::nullopt, true, solves_};
    }

    ListProblem problem_;
    const Arrival& arrival_;
    const std::vector<Rule> rules_;
    int solves_ = 0;
};

}  // namespace

Unstepped unstepped(const PlaceMoves& all, const std::vector<int>& moves, ListProblem problem, const Arrival& arrival, Pushes pushes) {
    std::vector<Rule> rules;
    std::size_t start = kMadeUp;
    for (const int id : moves) {
        for (const PlaceMove::Hit& h : all.move(id).hits)
            for (const PlaceMove::Hit::Lifted& lifted : h.lifted) rules.push_back(rule_of(problem.ticks, problem.origin, h, lifted, start + static_cast<std::size_t>(h.tick)));
        start += static_cast<std::size_t>(all.move(id).ticks);
    }
    if (rules.empty()) return {std::move(pushes), false, 0};
    return Settling(std::move(problem), arrival, std::move(rules)).run(std::move(pushes));
}

}  // namespace pkc::backward
