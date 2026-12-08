#include "pkc/frame/sweep.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <utility>

namespace pkc::frame {
namespace {

constexpr double kTau = 2 * M_PI;
constexpr double kStep = M_PI / 36;  // 5 degrees
constexpr int kSamples = 18;         // to 90 degrees
constexpr int kBisections = 3;

using Point = std::array<double, 2>;

struct Option {
    double turn;
    NaturalJump jump;
    std::optional<SweepHit> hit;  // the callback's result

    bool hits() const { return hit && hit->face; }
    bool clear() const { return !hits(); }
    bool lands() const { return clear() && jump.fit == 1.; }
    const Point& state(std::size_t tick) const { return jump.positions.at(tick); }
    std::size_t last() const { return jump.positions.size() - 1; }

    SweepOption value() const {
        SweepOption out{turn, jump.heading, jump.fit, jump.fit_tick, jump.distance, std::nullopt, std::nullopt};
        if (hits())
            out.hit = hit;
        else if (hit)
            out.scene_reason = hit->reason;
        return out;
    }
};

// The squared distance from `c` to the segment a..b.
double segment_distance(const Point& a, const Point& b, const Point& c) {
    const double dx = b[0] - a[0], dz = b[1] - a[1], length = dx * dx + dz * dz;
    const double s = length > 0. ? std::clamp(((c[0] - a[0]) * dx + (c[1] - a[1]) * dz) / length, 0., 1.) : 0.;
    const double x = a[0] + s * dx - c[0], z = a[1] + s * dz - c[1];
    return x * x + z * z;
}

}  // namespace

Sweep sweep(const JumpStart& start, const Model& coefficients, std::array<double, 2> target,
            const std::vector<ConstraintRow>& rows,
            const std::function<std::optional<SweepHit>(const NaturalJump& jump)>& hit) {
    const NaturalJump aimed_jump = natural_jump(start, coefficients, target, rows);
    const double h0 = aimed_jump.heading;
    auto option = [&](double turn) {
        double heading = std::fmod(h0 + turn, kTau);
        if (heading < 0) heading += kTau;
        Option o{turn, turn == 0. ? aimed_jump : natural_jump_at(start, coefficients, heading, target, rows), {}};
        o.hit = hit(o.jump);
        return o;
    };
    // 3 bisection steps between a bad and a good option; the good end, and the last bad one.
    auto refine = [&](Option bad, Option good, const std::function<bool(const Option&)>& is_good) {
        for (int i = 0; i < kBisections; ++i) {
            Option middle = option((bad.turn + good.turn) / 2);
            (is_good(middle) ? good : bad) = std::move(middle);
        }
        return std::make_pair(std::move(good), std::move(bad));
    };
    auto corner = [](const Option& o, const std::optional<std::int64_t>& tick) {
        return o.state(tick ? static_cast<std::size_t>(*tick) : o.last());
    };
    const Option aimed = option(0.);
    Sweep out;
    out.aimed = aimed.value();
    for (auto [side, sign] : {std::pair{&out.left, 1.}, std::pair{&out.right, -1.}}) {
        std::vector<Option> sampled;
        Option previous = aimed;
        bool done = aimed.lands();
        for (int k = 1; k <= kSamples; ++k) {
            Option sample = option(sign * k * kStep);
            side->samples.push_back(sample.value());
            sampled.push_back(sample);
            if (done) continue;
            if (previous.hits() && sample.clear()) {
                auto [stop, blocked] = refine(previous, sample, [](const Option& o) { return o.clear(); });
                const SweepHit& h = *blocked.hit;
                // The corner it goes around: the one nearest where the last hitting heading, which barely hits,
                // clips the obstacle (the cleared path itself can run along a whole face, level with two corners).
                const auto t = static_cast<std::size_t>(h.tick.value());
                const Point* nearest = nullptr;
                double best = std::numeric_limits<double>::infinity();
                for (const Point& c : h.corners) {
                    const double distance = segment_distance(blocked.state(t), blocked.state(t + 1), c);
                    if (distance < best) best = distance, nearest = &c;
                }
                // Every corner the cleared path passes within the refinement's own error (its reach times the tangent
                // of the last bisection step): a path flush along a face touches both of its ends.
                double reach = 0.;
                for (std::size_t s = 1; s <= stop.last(); ++s)
                    reach = std::max(reach, std::hypot(stop.state(s)[0] - stop.state(0)[0],
                                                       stop.state(s)[1] - stop.state(0)[1]));
                const double tolerance = reach * std::tan(kStep / (1 << kBisections));
                std::vector<Point> touched;
                for (const Point& c : h.corners) {
                    double closest = std::numeric_limits<double>::infinity();
                    for (std::size_t s = 0; s < stop.last(); ++s)
                        closest = std::min(closest, segment_distance(stop.state(s), stop.state(s + 1), c));
                    if (std::sqrt(closest) <= tolerance) touched.push_back(c);
                }
                SweepStop value{stop.value(), SweepTrigger::obstacle, std::nullopt, h.face, std::move(touched)};
                if (nearest) value.corner = *nearest;
                side->stops.push_back(std::move(value));
                done = stop.lands();
                previous = std::move(stop);
            }
            if (!done && previous.clear() && previous.jump.fit < 1. && sample.lands()) {
                auto [stop, unfit] = refine(previous, sample, [](const Option& o) { return o.lands(); });
                side->stops.push_back(
                    {stop.value(), SweepTrigger::landing, corner(stop, unfit.jump.fit_tick), std::nullopt, std::nullopt});
                done = true;
            }
            previous = std::move(sample);
        }
        if (!done) {
            const Option* best = nullptr;
            for (const Option& s : sampled)
                if (s.clear() && (!best || s.jump.fit > best->jump.fit)) best = &s;
            // Not again when a stop already sits at that heading.
            const bool repeated = best && std::any_of(side->stops.begin(), side->stops.end(), [&](const SweepStop& s) {
                return s.option.turn == best->turn;
            });
            if (best && !repeated)
                side->stops.push_back({best->value(), SweepTrigger::best_fit, corner(*best, best->jump.fit_tick),
                                       std::nullopt, std::nullopt});
        }
    }
    return out;
}

}  // namespace pkc::frame
