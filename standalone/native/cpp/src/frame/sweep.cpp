#include "pkc/frame/sweep.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <string>
#include <utility>
#include <vector>

#include "pkc/frame/natural_jump.hpp"
#include "../schema.hpp"
#include "../value_ops.hpp"

namespace pkc::frame {
namespace {

constexpr double kTau = 2 * M_PI;
constexpr double kStep = M_PI / 36;  // 5 degrees
constexpr int kSamples = 18;         // to 90 degrees
constexpr int kBisections = 3;

double d(const Value& v) { return num(v).value; }

struct Option {
    double turn;
    Value jump, hit;  // hit: the callback's result

    bool hits() const { return !is_null(hit) && get(fields(hit), "solid"); }
    bool clear() const { return !hits(); }
    double fit() const { return d(at(fields(jump), "fit")); }
    bool lands() const { return clear() && fit() == 1.; }
    std::array<double, 2> state(std::size_t tick) const {
        const Array& p = items(items(at(fields(jump), "positions")).at(tick));
        return {d(p[0]), d(p[1])};
    }
    std::size_t last() const { return items(at(fields(jump), "positions")).size() - 1; }

    Object value() const {
        const Object& j = fields(jump);
        Object out{{"turn", real(turn)},
                   {"heading", at(j, "heading")},
                   {"fit", at(j, "fit")},
                   {"fitTick", at(j, "fitTick")},
                   {"distance", at(j, "distance")}};
        if (hits()) {
            const Object& h = fields(hit);
            out.emplace_back("hit", object({{"solid", at(h, "solid")}, {"tick", at(h, "tick")}, {"axis", at(h, "axis")},
                                            {"reason", at(h, "reason")}}));
        } else {
            out.emplace_back("hit", kNull);
            if (!is_null(hit)) out.emplace_back("sceneReason", at(fields(hit), "reason"));
        }
        return out;
    }
};

// The squared distance from `c` to the segment a..b.
double segment_distance(const std::array<double, 2>& a, const std::array<double, 2>& b, const std::array<double, 2>& c) {
    const double dx = b[0] - a[0], dz = b[1] - a[1], length = dx * dx + dz * dz;
    const double s = length > 0. ? std::clamp(((c[0] - a[0]) * dx + (c[1] - a[1]) * dz) / length, 0., 1.) : 0.;
    const double x = a[0] + s * dx - c[0], z = a[1] + s * dz - c[1];
    return x * x + z * z;
}

}  // namespace

Value sweep(const Value& start, const Value& coefficients, const Value& target, const Value& rows,
            const std::function<Value(const Value& jump)>& hit) {
    const Value aimed_jump = natural_jump(start, coefficients, target, rows);
    const double h0 = d(at(fields(aimed_jump), "heading"));
    auto option = [&](double turn) {
        double heading = std::fmod(h0 + turn, kTau);
        if (heading < 0) heading += kTau;
        Option o{turn, turn == 0. ? aimed_jump : natural_jump_at(start, coefficients, heading, target, rows), kNull};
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
    auto corner = [](const Option& o, const Value& tick) {
        const auto s = o.state(is_null(tick) ? o.last() : static_cast<std::size_t>(as_int(tick)));
        return array({real(s[0]), real(s[1])});
    };
    const Option aimed = option(0.);
    Object out{{"aimed", object(aimed.value())}};
    for (const auto& [name, sign] : {std::pair{"left", 1.}, std::pair{"right", -1.}}) {
        Array samples, stops;
        std::vector<Option> sampled;
        Option previous = aimed;
        bool done = aimed.lands();
        for (int k = 1; k <= kSamples; ++k) {
            Option sample = option(sign * k * kStep);
            samples.push_back(object(sample.value()));
            sampled.push_back(sample);
            if (done) continue;
            if (previous.hits() && sample.clear()) {
                auto [stop, blocked] = refine(previous, sample, [](const Option& o) { return o.clear(); });
                const Object& h = fields(blocked.hit);
                // The corner it goes around: the one nearest where the last hitting heading, which barely hits,
                // clips the obstacle (the cleared path itself can run along a whole face, level with two corners).
                const auto t = static_cast<std::size_t>(as_int(at(h, "tick")));
                const Value* nearest = nullptr;
                double best = std::numeric_limits<double>::infinity();
                for (const Value& c : items(at(h, "corners"))) {
                    const double distance =
                        segment_distance(blocked.state(t), blocked.state(t + 1), {d(items(c)[0]), d(items(c)[1])});
                    if (distance < best) best = distance, nearest = &c;
                }
                // Every corner the cleared path passes within the refinement's own error (its reach times the tangent
                // of the last bisection step): a path flush along a face touches both of its ends.
                double reach = 0.;
                for (std::size_t s = 1; s <= stop.last(); ++s)
                    reach = std::max(reach, std::hypot(stop.state(s)[0] - stop.state(0)[0], stop.state(s)[1] - stop.state(0)[1]));
                const double tolerance = reach * std::tan(kStep / (1 << kBisections));
                Array touched;
                for (const Value& c : items(at(h, "corners"))) {
                    double closest = std::numeric_limits<double>::infinity();
                    for (std::size_t s = 0; s < stop.last(); ++s)
                        closest = std::min(closest, segment_distance(stop.state(s), stop.state(s + 1), {d(items(c)[0]), d(items(c)[1])}));
                    if (std::sqrt(closest) <= tolerance) touched.push_back(c);
                }
                Object value = stop.value();
                value.emplace_back("trigger", text("obstacle"));
                value.emplace_back("cleared", at(h, "solid"));
                value.emplace_back("corner", nearest ? *nearest : kNull);
                value.emplace_back("touched", array(std::move(touched)));
                stops.push_back(object(std::move(value)));
                done = stop.lands();
                previous = std::move(stop);
            }
            if (!done && previous.clear() && previous.fit() < 1. && sample.lands()) {
                auto [stop, unfit] = refine(previous, sample, [](const Option& o) { return o.lands(); });
                Object value = stop.value();
                value.emplace_back("trigger", text("landing"));
                value.emplace_back("corner", corner(stop, at(fields(unfit.jump), "fitTick")));
                stops.push_back(object(std::move(value)));
                done = true;
            }
            previous = std::move(sample);
        }
        if (!done) {
            const Option* best = nullptr;
            for (const Option& s : sampled)
                if (s.clear() && (!best || s.fit() > best->fit())) best = &s;
            // Not again when a stop already sits at that heading.
            const bool repeated = best && std::any_of(stops.begin(), stops.end(), [&](const Value& s) {
                return d(at(fields(s), "turn")) == best->turn;
            });
            if (best && !repeated) {
                Object value = best->value();
                value.emplace_back("trigger", text("best_fit"));
                value.emplace_back("corner", corner(*best, at(fields(best->jump), "fitTick")));
                stops.push_back(object(std::move(value)));
            }
        }
        out.emplace_back(name, object({{"stops", array(std::move(stops))}, {"samples", array(std::move(samples))}}));
    }
    return object(std::move(out));
}

}  // namespace pkc::frame
